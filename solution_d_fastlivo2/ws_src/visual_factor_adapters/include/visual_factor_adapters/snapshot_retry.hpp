#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace visual_factor_adapters {

// ROS-independent bounded retry bookkeeping for snapshots that arrive before
// the host pose history reaches their image stamp. The caller owns the actual
// immutable payload and performs expensive export outside the queue lock.
// All methods must be serialized by the caller (the exporter uses
// history_mutex_). Time is supplied by the caller for deterministic tests.
class SnapshotRetryQueue {
 public:
  struct Key {
    double stamp{0.0};
    uint64_t sequence{0};
    bool operator==(const Key& other) const {
      return stamp == other.stamp && sequence == other.sequence;
    }
  };

  struct KeyHash {
    std::size_t operator()(const Key& key) const;
  };

  struct Limits {
    std::size_t capacity{8};
    double max_wait_s{1.0};
    std::size_t max_attempts{12};
    std::size_t max_completed_keys{256};
  };

  enum class ScheduleResult { kQueued, kDisabled, kDuplicate, kInvalid };
  enum class FinishResult {
    kScheduled,
    kCompleted,
    kExpired,
    kDuplicate,
    kReset,
    kStale
  };

  struct Terminal {
    Key key;
    FinishResult result{FinishResult::kExpired};
    std::size_t attempts{0};
    std::size_t queue_size{0};
    uint64_t generation{0};
    bool scheduled{false};
    bool evicted{false};
  };

  struct Counters {
    uint64_t scheduled{0};
    uint64_t first_attempts{0};
    uint64_t duplicate{0};
    uint64_t expired{0};
    uint64_t capacity_evicted{0};
    uint64_t reset_cleared{0};
    uint64_t completed{0};
    uint64_t stale{0};
    uint64_t retry_published{0};
  };

  struct Claimed {
    Key key;
    double first_wait_s{0.0};
    // Attempt count before this claim. For beginFirstAttempt it is zero;
    // legacy schedule starts at one because the initial callback already ran.
    // Together with key+generation it identifies one exact claim epoch.
    std::size_t attempts{0};
    uint64_t generation{0};
  };

  explicit SnapshotRetryQueue(Limits limits);

  // Enqueue a key before its first timer attempt. Production first attempts
  // should use beginFirstAttempt so callbacks cannot bypass in-flight state.
  // If terminals is supplied, duplicate and eviction events are appended.
  ScheduleResult schedule(const Key& key, double now_s,
                           std::vector<Terminal>* terminals = nullptr);

  // Register a synchronous first attempt before expensive processing. The
  // returned claim is completed exactly like a timer claim. This closes the
  // duplicate-callback window before the first attempt finishes. If terminals
  // is supplied, a rejected duplicate gets a kDuplicate event with the
  // original entry's generation and attempt count.
  std::optional<Claimed> beginFirstAttempt(
      const Key& key, double now_s,
      std::vector<Terminal>* terminals = nullptr);

  std::vector<Terminal> expire(double now_s);

  std::vector<Claimed> claim(std::size_t max_batch);

  enum class ProcessResult { kPublished, kNotReady, kFailed, kStaleGeneration };
  std::vector<Terminal> completeProcessing(const Claimed& claimed,
                                           ProcessResult result, double now_s);

  // Clears waiting and in-flight keys and advances the generation. A later
  // completion for a claimed old-generation key yields no terminal event and
  // is not counted again.
  std::vector<Terminal> reset();
  bool isCurrentGeneration(uint64_t generation) const;
  bool isClaimActive(const Claimed& claimed) const;
  std::vector<Terminal> flush() { return reset(); }

  // size() is the number of waiting entries; inFlightSize() is the number of
  // claimed entries whose processing has not completed yet.
  std::size_t size() const;
  std::size_t inFlightSize() const;
  std::size_t terminalKeyCount() const;
  std::size_t trackedKeyCount() const;
  bool contains(const Key& key) const;
  uint64_t generation() const { return generation_; }
  const Counters& counters() const { return counters_; }
  const Limits& limits() const { return limits_; }

  static const char* finishResultName(FinishResult result);

 private:
  struct Entry {
    Key key;
    double first_wait_s{0.0};
    double last_attempt_s{0.0};
    // Number of attempts completed for this entry.
    std::size_t attempts{0};
    uint64_t generation{0};
  };

  Terminal terminal(const Entry& entry, FinishResult result) const;
  std::optional<Terminal> finishEntry(const Entry& entry, FinishResult result,
                                      bool count_reset,
                                      bool capacity_eviction = false);
  std::optional<Terminal> duplicateTerminal(const Key& key) const;
  std::vector<Terminal> evictForCapacity();

  Limits limits_;
  std::deque<Entry> pending_;
  std::deque<Key> terminal_order_;
  std::vector<Entry> in_flight_;
  std::unordered_set<Key, KeyHash> seen_;
  std::unordered_map<Key, Entry, KeyHash> terminal_entries_;
  uint64_t generation_{0};
  Counters counters_;
};

// Payload ownership companion to SnapshotRetryQueue. Caller serializes this
// with the queue (exporter: history_mutex_). Only kScheduled retains a value;
// every terminal event removes the matching key+generation. Generation checks
// prevent a late old-reset event from deleting a same-key new-generation
// payload. The payload type may be shared_ptr to avoid deep copies.
template <typename Payload>
class SnapshotPayloadStore {
 public:
  using Queue = SnapshotRetryQueue;
  using Key = Queue::Key;
  using Claimed = Queue::Claimed;
  using Terminal = Queue::Terminal;

  void put(const Key& key, uint64_t generation, Payload payload) {
    entries_[key] = Entry{generation, std::move(payload)};
  }

  void put(const Claimed& claim, Payload payload) {
    put(claim.key, claim.generation, std::move(payload));
  }

  std::optional<Payload> acquire(const Claimed& claim) const {
    const auto it = entries_.find(claim.key);
    if (it == entries_.end() || it->second.generation != claim.generation) {
      return std::nullopt;
    }
    return it->second.payload;
  }

  bool contains(const Key& key, uint64_t generation) const {
    const auto it = entries_.find(key);
    return it != entries_.end() && it->second.generation == generation;
  }

  void finalize(const Terminal& event) {
    if (event.result == Queue::FinishResult::kScheduled ||
        event.result == Queue::FinishResult::kDuplicate) {
      return;
    }
    const auto it = entries_.find(event.key);
    if (it != entries_.end() && it->second.generation == event.generation) {
      entries_.erase(it);
    }
  }

  void finalize(const std::vector<Terminal>& events) {
    for (const auto& event : events) finalize(event);
  }

  void clear() { entries_.clear(); }
  std::size_t size() const { return entries_.size(); }

 private:
  struct Entry {
    uint64_t generation{0};
    Payload payload;
  };
  std::unordered_map<Key, Entry, Queue::KeyHash> entries_;
};

}  // namespace visual_factor_adapters
