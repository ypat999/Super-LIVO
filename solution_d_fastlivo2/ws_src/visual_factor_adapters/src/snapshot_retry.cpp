#include "visual_factor_adapters/snapshot_retry.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

namespace visual_factor_adapters {

std::size_t SnapshotRetryQueue::KeyHash::operator()(const Key& key) const {
  const std::size_t h0 = std::hash<double>{}(key.stamp);
  const std::size_t h1 = std::hash<uint64_t>{}(key.sequence);
  return h0 ^ (h1 + 0x9e3779b97f4a7c15ULL + (h0 << 6U) + (h0 >> 2U));
}

SnapshotRetryQueue::SnapshotRetryQueue(Limits limits) : limits_(limits) {
  if (limits_.max_attempts == 0) limits_.max_attempts = 1;
}

const char* SnapshotRetryQueue::finishResultName(FinishResult result) {
  switch (result) {
    case FinishResult::kScheduled:
      return "scheduled";
    case FinishResult::kCompleted:
      return "completed";
    case FinishResult::kExpired:
      return "expired";
    case FinishResult::kStale:
      return "stale";
    case FinishResult::kDuplicate:
      return "duplicate";
    case FinishResult::kReset:
      return "reset";
  }
  return "unknown";
}

SnapshotRetryQueue::Terminal SnapshotRetryQueue::terminal(
    const Entry& entry, FinishResult result) const {
  Terminal event;
  event.key = entry.key;
  event.result = result;
  event.attempts = entry.attempts;
  event.queue_size = pending_.size();
  event.generation = entry.generation;
  event.scheduled = result == FinishResult::kScheduled;
  return event;
}

std::optional<SnapshotRetryQueue::Terminal>
SnapshotRetryQueue::duplicateTerminal(const Key& key) const {
  for (const auto& entry : pending_) {
    if (entry.key == key) return terminal(entry, FinishResult::kDuplicate);
  }
  for (const auto& entry : in_flight_) {
    if (entry.key == key) return terminal(entry, FinishResult::kDuplicate);
  }
  const auto it = terminal_entries_.find(key);
  if (it != terminal_entries_.end()) {
    return terminal(it->second, FinishResult::kDuplicate);
  }
  return std::nullopt;
}

std::optional<SnapshotRetryQueue::Terminal>
SnapshotRetryQueue::finishEntry(const Entry& entry, FinishResult result,
                                bool count_reset, bool capacity_eviction) {
  const bool retain_terminal =
      entry.generation == generation_ &&
      (result == FinishResult::kCompleted ||
       result == FinishResult::kExpired || result == FinishResult::kStale);
  if (retain_terminal) {
    // Keep terminal keys in seen_ for bounded duplicate suppression. Waiting,
    // in-flight and terminal entries share this set until the FIFO history
    // window evicts them. Reset clears the whole generation window.
    switch (result) {
      case FinishResult::kCompleted:
        ++counters_.completed;
        break;
      case FinishResult::kExpired:
        if (capacity_eviction) {
          ++counters_.capacity_evicted;
        } else {
          ++counters_.expired;
        }
        break;
      case FinishResult::kStale:
        ++counters_.stale;
        break;
      default:
        break;
    }
    terminal_order_.push_back(entry.key);
    terminal_entries_[entry.key] = entry;
    while (terminal_order_.size() > limits_.max_completed_keys) {
      const Key& oldest = terminal_order_.front();
      seen_.erase(oldest);
      terminal_entries_.erase(oldest);
      terminal_order_.pop_front();
    }
  } else if (result == FinishResult::kReset) {
    seen_.erase(entry.key);
    if (count_reset) ++counters_.reset_cleared;
  } else if (result != FinishResult::kScheduled) {
    seen_.erase(entry.key);
  }
  Terminal event = terminal(entry, result);
  event.evicted = capacity_eviction;
  return event;
}

std::vector<SnapshotRetryQueue::Terminal>
SnapshotRetryQueue::evictForCapacity() {
  std::vector<Terminal> events;
  while (pending_.size() >= limits_.capacity) {
    const Entry oldest = pending_.front();
    pending_.pop_front();
    events.push_back(
        finishEntry(oldest, FinishResult::kExpired, false, true).value());
  }
  return events;
}

SnapshotRetryQueue::ScheduleResult SnapshotRetryQueue::schedule(
    const Key& key, double now_s, std::vector<Terminal>* terminals) {
  if (limits_.capacity == 0 || limits_.max_wait_s < 0.0 ||
      !std::isfinite(key.stamp) || key.sequence == 0) {
    return limits_.capacity == 0 ? ScheduleResult::kDisabled
                                 : ScheduleResult::kInvalid;
  }
  if (!std::isfinite(now_s)) return ScheduleResult::kInvalid;
  if (seen_.find(key) != seen_.end()) {
    ++counters_.duplicate;
    if (terminals) {
      if (auto event = duplicateTerminal(key)) terminals->push_back(*event);
    }
    return ScheduleResult::kDuplicate;
  }
  if (terminals) {
    auto evicted = evictForCapacity();
    terminals->insert(terminals->end(), evicted.begin(), evicted.end());
  } else {
    (void)evictForCapacity();
  }
  Entry entry;
  entry.key = key;
  entry.first_wait_s = now_s;
  entry.last_attempt_s = now_s;
  // Legacy direct scheduling represents the already-completed initial
  // onSnapshot callback. New first attempts use beginFirstAttempt()/
  // completeProcessing(), whose claimed attempts start at zero.
  entry.attempts = 1;
  entry.generation = generation_;
  pending_.push_back(entry);
  seen_.insert(key);
  ++counters_.scheduled;
  return ScheduleResult::kQueued;
}

std::optional<SnapshotRetryQueue::Claimed>
SnapshotRetryQueue::beginFirstAttempt(
    const Key& key, double now_s, std::vector<Terminal>* terminals) {
  const bool valid = limits_.capacity != 0 && std::isfinite(now_s) &&
                     std::isfinite(key.stamp) && key.sequence != 0;
  if (!valid) return std::nullopt;
  if (seen_.find(key) != seen_.end()) {
    ++counters_.duplicate;
    if (terminals) {
      if (auto event = duplicateTerminal(key)) terminals->push_back(*event);
    }
    return std::nullopt;
  }
  Entry entry;
  entry.key = key;
  entry.first_wait_s = now_s;
  entry.last_attempt_s = now_s;
  entry.attempts = 0;
  entry.generation = generation_;
  seen_.insert(key);
  in_flight_.push_back(entry);
  ++counters_.first_attempts;
  return Claimed{key, entry.first_wait_s, entry.attempts, entry.generation};
}

std::vector<SnapshotRetryQueue::Terminal> SnapshotRetryQueue::expire(
    double now_s) {
  std::vector<Terminal> events;
  if (!std::isfinite(now_s)) return events;
  for (auto it = pending_.begin(); it != pending_.end();) {
    const bool old = now_s >= it->first_wait_s + limits_.max_wait_s;
    const bool attempts = it->attempts >= limits_.max_attempts;
    if (!old && !attempts) {
      ++it;
      continue;
    }
    const Entry expired = *it;
    it = pending_.erase(it);
    events.push_back(
        finishEntry(expired, FinishResult::kExpired, false).value());
  }
  return events;
}

std::vector<SnapshotRetryQueue::Claimed> SnapshotRetryQueue::claim(
    std::size_t max_batch) {
  std::vector<Claimed> claimed;
  const std::size_t n = std::min(max_batch, pending_.size());
  claimed.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const Entry entry = pending_.front();
    claimed.push_back(Claimed{entry.key, entry.first_wait_s, entry.attempts,
                              entry.generation});
    in_flight_.push_back(entry);
    pending_.pop_front();
  }
  return claimed;
}

bool SnapshotRetryQueue::isClaimActive(const Claimed& claimed) const {
  return std::any_of(in_flight_.begin(), in_flight_.end(),
                     [&claimed](const Entry& entry) {
                       return entry.key == claimed.key &&
                              entry.generation == claimed.generation &&
                              entry.attempts == claimed.attempts;
                     });
}

std::vector<SnapshotRetryQueue::Terminal>
SnapshotRetryQueue::completeProcessing(const Claimed& claimed,
                                      ProcessResult result, double now_s) {
  std::vector<Terminal> events;
  auto it = std::find_if(in_flight_.begin(), in_flight_.end(),
                         [&claimed](const Entry& entry) {
                           return entry.key == claimed.key &&
                                  entry.generation == claimed.generation &&
                                  entry.attempts == claimed.attempts;
                         });
  if (it == in_flight_.end()) {
    // Duplicate completion, unknown claim, or a late completion after reset.
    // reset() already emitted the old generation's terminal event exactly
    // once, so this path must not requeue, count, or emit another terminal.
    return events;
  }

  Entry entry = *it;
  in_flight_.erase(it);
  entry.attempts = claimed.attempts + 1;

  if (claimed.generation != generation_) {
    return events;
  }
  if (result == ProcessResult::kStaleGeneration) {
    events.push_back(
        finishEntry(entry, FinishResult::kStale, false).value());
    return events;
  }
  if (result == ProcessResult::kPublished) {
    if (claimed.attempts > 0) ++counters_.retry_published;
    events.push_back(
        finishEntry(entry, FinishResult::kCompleted, false).value());
    return events;
  }
  if (result == ProcessResult::kFailed) {
    events.push_back(
        finishEntry(entry, FinishResult::kCompleted, false).value());
    return events;
  }

  const bool expired = std::isfinite(now_s) &&
                       now_s >= claimed.first_wait_s + limits_.max_wait_s;
  if (expired || entry.attempts >= limits_.max_attempts) {
    events.push_back(
        finishEntry(entry, FinishResult::kExpired, false).value());
    return events;
  }

  entry.last_attempt_s = std::isfinite(now_s) ? now_s : entry.last_attempt_s;
  auto evicted = evictForCapacity();
  events.insert(events.end(), evicted.begin(), evicted.end());
  pending_.push_back(entry);
  seen_.insert(entry.key);
  ++counters_.scheduled;
  Terminal scheduled_event = terminal(entry, FinishResult::kScheduled);
  scheduled_event.queue_size = pending_.size();
  events.push_back(scheduled_event);
  return events;
}

std::vector<SnapshotRetryQueue::Terminal> SnapshotRetryQueue::reset() {
  ++generation_;
  std::vector<Terminal> events;
  events.reserve(pending_.size() + in_flight_.size());
  for (const auto& entry : pending_) {
    events.push_back(finishEntry(entry, FinishResult::kReset, true).value());
  }
  for (const auto& entry : in_flight_) {
    events.push_back(finishEntry(entry, FinishResult::kReset, true).value());
  }
  pending_.clear();
  in_flight_.clear();
  terminal_order_.clear();
  terminal_entries_.clear();
  seen_.clear();
  for (auto& event : events) event.queue_size = 0;
  return events;
}

bool SnapshotRetryQueue::isCurrentGeneration(uint64_t generation) const {
  return generation == generation_;
}

std::size_t SnapshotRetryQueue::size() const { return pending_.size(); }

std::size_t SnapshotRetryQueue::inFlightSize() const {
  return in_flight_.size();
}

std::size_t SnapshotRetryQueue::terminalKeyCount() const {
  return terminal_entries_.size();
}

std::size_t SnapshotRetryQueue::trackedKeyCount() const { return seen_.size(); }

bool SnapshotRetryQueue::contains(const Key& key) const {
  return seen_.find(key) != seen_.end();
}

}  // namespace visual_factor_adapters
