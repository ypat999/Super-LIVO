#include "visual_factor_adapters/snapshot_retry.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using visual_factor_adapters::SnapshotPayloadStore;
using visual_factor_adapters::SnapshotRetryQueue;
using Key = SnapshotRetryQueue::Key;
using Result = SnapshotRetryQueue::ScheduleResult;
using Process = SnapshotRetryQueue::ProcessResult;
using Finish = SnapshotRetryQueue::FinishResult;
using Terminal = SnapshotRetryQueue::Terminal;
using Claimed = SnapshotRetryQueue::Claimed;
using PayloadStore = SnapshotPayloadStore<std::shared_ptr<int>>;

namespace {

int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

Key key(double stamp, uint64_t seq) { return Key{stamp, seq}; }

std::shared_ptr<int> payload(int value) { return std::make_shared<int>(value); }

bool onlyResult(const std::vector<Terminal>& events, Finish result) {
  return events.size() == 1 && events[0].result == result;
}

void checkEvent(const Terminal& event, Finish result, const Key& k,
                uint64_t generation, std::size_t attempts,
                const std::string& message) {
  check(event.result == result, message + ": result");
  check(event.key == k, message + ": key");
  check(event.generation == generation, message + ": generation");
  check(event.attempts == attempts, message + ": attempts");
  check(SnapshotRetryQueue::finishResultName(event.result) != nullptr,
        message + ": named result");
}

void reconcile(const SnapshotRetryQueue& queue, const PayloadStore& payloads,
               const std::string& message) {
  check(payloads.size() <= queue.size() + queue.inFlightSize(),
        message + ": payload <= waiting + in-flight");
  check(queue.trackedKeyCount() ==
            queue.size() + queue.inFlightSize() + queue.terminalKeyCount(),
        message + ": seen keys reconcile");
}

void testCatchUpAndSinglePublish() {
  SnapshotRetryQueue queue({4, 1.0, 4});
  PayloadStore payloads;
  std::vector<Terminal> terminals;
  check(queue.schedule(key(10.0, 1), 9.9, &terminals) == Result::kQueued,
        "first future snapshot queued");
  check(queue.schedule(key(10.0, 1), 9.91, &terminals) == Result::kDuplicate,
        "duplicate waiting seq rejected");
  check(terminals.size() == 1 &&
            terminals[0].result == Finish::kDuplicate &&
            terminals[0].generation == 0,
        "duplicate carries original generation");

  auto claimed = queue.claim(4);
  check(claimed.size() == 1 && claimed[0].attempts == 1,
        "legacy scheduled initial attempt count retained");
  check(queue.isClaimActive(claimed[0]), "claimed entry is active");
  auto done = queue.completeProcessing(claimed[0], Process::kNotReady, 9.95);
  check(done.size() == 1 && done[0].result == Finish::kScheduled &&
            done[0].scheduled && done[0].attempts == 2 &&
            queue.size() == 1 && queue.inFlightSize() == 0,
        "not-ready snapshot requeued with scheduled event");
  payloads.finalize(done);
  check(queue.schedule(key(10.0, 1), 9.96) == Result::kDuplicate,
        "requeued seq still duplicate");

  done = queue.completeProcessing(claimed[0], Process::kPublished, 9.96);
  check(done.empty(), "stale completion of same claim cannot requeue");
  check(queue.size() == 1 && queue.counters().retry_published == 0,
        "duplicate completion does not count publication");

  claimed = queue.claim(4);
  done = queue.completeProcessing(claimed[0], Process::kPublished, 10.0);
  check(onlyResult(done, Finish::kCompleted) && done[0].attempts == 3,
        "published terminal returned");
  payloads.finalize(done);
  check(queue.counters().retry_published == 1, "retry publication counted");
  check(queue.schedule(key(10.0, 1), 10.01) == Result::kDuplicate,
        "completed seq cannot be published twice in same generation");
  check(queue.counters().completed == 1, "completed counted once");
  reconcile(queue, payloads, "catch-up");
}

void testFirstAttemptDuplicateAndTerminalMatrix() {
  SnapshotRetryQueue queue({8, 5.0, 8});
  PayloadStore payloads;
  const Key k = key(30.0, 10);
  std::vector<Terminal> duplicates;
  auto first = queue.beginFirstAttempt(k, 1.0, &duplicates);
  check(first.has_value() && first->attempts == 0 &&
            queue.inFlightSize() == 1,
        "first attempt registered in flight at zero attempts");
  auto second = queue.beginFirstAttempt(k, 1.1, &duplicates);
  check(!second.has_value() && duplicates.size() == 1 &&
            duplicates[0].result == Finish::kDuplicate &&
            duplicates[0].attempts == 0,
        "callback during first attempt rejected as duplicate");
  check(queue.counters().first_attempts == 1 &&
            queue.counters().duplicate == 1,
        "first/duplicate counters separate");

  auto scheduled = queue.completeProcessing(*first, Process::kNotReady, 1.2);
  check(onlyResult(scheduled, Finish::kScheduled) &&
            scheduled[0].attempts == 1 && scheduled[0].generation == 0 &&
            scheduled[0].queue_size == 1,
        "first not-ready completion schedules attempt one");
  payloads.put(*first, payload(10));
  payloads.finalize(scheduled);
  check(payloads.size() == 1, "scheduled retains payload");
  check(!queue.beginFirstAttempt(k, 1.3),
        "callback after requeue cannot bypass timer");

  auto claimed = queue.claim(1);
  check(claimed.size() == 1 && claimed[0].attempts == 1,
        "timer claim starts at one completed attempt");
  check(!queue.beginFirstAttempt(k, 1.4),
        "callback during timer claim rejected");
  auto published = queue.completeProcessing(claimed[0], Process::kPublished, 1.5);
  check(onlyResult(published, Finish::kCompleted) &&
            published[0].attempts == 2,
        "published terminal reflects completed attempt");
  payloads.finalize(published);
  check(payloads.size() == 0, "published releases payload");
  check(queue.counters().retry_published == 1,
        "timer publication counted as retry");
  auto late = queue.completeProcessing(claimed[0], Process::kPublished, 1.6);
  check(late.empty() && queue.counters().retry_published == 1 &&
            queue.counters().completed == 1,
        "repeated published completion has no effect");
  check(!queue.beginFirstAttempt(k, 1.7),
        "published key remains duplicate in generation");
  check(queue.inFlightSize() == 0 && queue.size() == 0,
        "published key leaves all active states");
  reconcile(queue, payloads, "first published");

  const Key failed_key = key(31.0, 11);
  auto failed_claim = queue.beginFirstAttempt(failed_key, 2.0);
  check(failed_claim.has_value(), "failed-matrix first claim");
  auto failed = queue.completeProcessing(*failed_claim, Process::kFailed, 2.1);
  check(onlyResult(failed, Finish::kCompleted), "failed terminates");
  payloads.put(*failed_claim, payload(11));
  payloads.finalize(failed);
  check(!queue.beginFirstAttempt(failed_key, 2.2) && payloads.size() == 0,
        "failed key duplicate and payload released");

  const Key expired_key = key(32.0, 12);
  auto expired_claim = queue.beginFirstAttempt(expired_key, 3.0);
  auto expired = queue.completeProcessing(*expired_claim, Process::kNotReady, 9.0);
  check(onlyResult(expired, Finish::kExpired), "expired first attempt terminates");
  payloads.put(*expired_claim, payload(12));
  payloads.finalize(expired);
  check(!queue.beginFirstAttempt(expired_key, 9.1) && payloads.size() == 0,
        "expired key duplicate and payload released");
  check(queue.counters().expired == 1, "expired counted once");
  reconcile(queue, payloads, "terminal matrix");
}

void testExpiryAndAttempts() {
  SnapshotRetryQueue time_queue({4, 0.5, 10});
  PayloadStore time_payloads;
  (void)time_queue.schedule(key(20.0, 2), 10.0);
  time_payloads.put(key(20.0, 2), 0, payload(2));
  auto expired = time_queue.expire(10.49);
  check(expired.empty(), "snapshot lives before max wait");
  expired = time_queue.expire(10.5);
  check(expired.size() == 1 && expired[0].result == Finish::kExpired &&
            expired[0].generation == 0 && time_queue.size() == 0,
        "snapshot expires once at max wait");
  time_payloads.finalize(expired);
  check(time_payloads.size() == 0, "expire releases payload");
  check(time_queue.expire(11.0).empty(), "expired snapshot not returned twice");

  SnapshotRetryQueue attempt_queue({4, 5.0, 2});
  (void)attempt_queue.schedule(key(21.0, 3), 10.0);
  auto claimed = attempt_queue.claim(1);
  auto done = attempt_queue.completeProcessing(claimed[0], Process::kNotReady, 10.1);
  check(done.size() == 1 && done[0].result == Finish::kExpired &&
            done[0].attempts == 2,
        "max attempts terminates snapshot");

  SnapshotRetryQueue first_attempt_queue({4, 5.0, 2});
  auto first = first_attempt_queue.beginFirstAttempt(key(21.5, 4), 10.0);
  done = first_attempt_queue.completeProcessing(*first, Process::kNotReady, 10.1);
  check(onlyResult(done, Finish::kScheduled) && done[0].attempts == 1,
        "new first attempt is not prematurely terminated at one");
  claimed = first_attempt_queue.claim(1);
  done = first_attempt_queue.completeProcessing(claimed[0], Process::kNotReady, 10.2);
  check(onlyResult(done, Finish::kExpired) && done[0].attempts == 2,
        "second completed attempt reaches max attempts exactly");
}

void testCapacityAndBoundedPayloads() {
  SnapshotRetryQueue queue({2, 100.0, 8, 8});
  PayloadStore payloads;
  std::vector<Terminal> events;
  for (uint64_t seq = 1; seq <= 32; ++seq) {
    const Key k = key(static_cast<double>(seq), seq);
    check(queue.schedule(k, 0.0, &events) == Result::kQueued,
          "capacity input accepted");
    payloads.put(k, queue.generation(), payload(static_cast<int>(seq)));
    payloads.finalize(events);
    check(queue.size() <= 2, "waiting queue bounded");
    check(payloads.size() <= queue.size(), "payload bounded by waiting queue");
  }
  std::size_t evicted = 0;
  for (const auto& event : events) {
    if (event.evicted) {
      ++evicted;
      check(event.result == Finish::kExpired,
            "eviction preserves legacy expired result");
      check(event.generation == 0, "eviction carries enqueue generation");
    }
  }
  check(evicted == 30 && queue.counters().capacity_evicted == 30,
        "every over-capacity key evicted exactly once");
  check(events.front().key.sequence == 1 && events.front().evicted,
        "capacity event identifies oldest evicted key");
  check(!queue.contains(key(1.0, 1)) && queue.contains(key(32.0, 32)),
        "evicted key may be accepted again; newest retained");

  // Duplicates never add payloads or active entries.
  for (int i = 0; i < 20; ++i) {
    check(queue.schedule(key(32.0, 32), 0.0, &events) == Result::kDuplicate,
          "duplicate newest rejected under capacity");
    payloads.finalize(events);
  }
  check(queue.size() == 2 && payloads.size() == 2,
        "duplicate flood leaves queue and payload bounded");

  // Expire all and ensure every payload is released.
  auto expired = queue.expire(101.0);
  payloads.finalize(expired);
  check(expired.size() == 2 && payloads.size() == 0 && queue.size() == 0,
        "expiry drains all remaining payloads");
  reconcile(queue, payloads, "capacity");
}

void testEvictionDuringRequeue() {
  SnapshotRetryQueue queue({1, 100.0, 8});
  PayloadStore payloads;
  (void)queue.schedule(key(1.0, 1), 0.0);
  payloads.put(key(1.0, 1), 0, payload(1));
  auto old_claim = queue.claim(1);

  (void)queue.schedule(key(2.0, 2), 0.0);
  payloads.put(key(2.0, 2), 0, payload(2));
  auto events = queue.completeProcessing(old_claim[0], Process::kNotReady, 0.1);
  check(events.size() == 2 && events[0].result == Finish::kExpired &&
            events[0].evicted && events[0].key == key(2.0, 2) &&
            events[1].result == Finish::kScheduled &&
            events[1].key == key(1.0, 1),
        "requeue evicts identified other key before reinsertion");
  payloads.finalize(events);
  check(!payloads.contains(key(2.0, 2), 0) &&
            payloads.contains(key(1.0, 1), 0),
        "requeue eviction releases only evicted payload");
}

void testResetStaleAndGenerationSafePayloads() {
  SnapshotRetryQueue queue({4, 5.0, 8});
  PayloadStore payloads;
  (void)queue.schedule(key(1.0, 1), 0.0);
  payloads.put(key(1.0, 1), 0, payload(1));
  auto claimed = queue.claim(1);
  (void)queue.schedule(key(2.0, 2), 0.0);
  payloads.put(key(2.0, 2), 0, payload(2));
  const uint64_t old_generation = claimed[0].generation;
  auto reset_events = queue.reset();
  payloads.finalize(reset_events);
  check(reset_events.size() == 2 &&
            reset_events[0].result == Finish::kReset &&
            reset_events[0].generation == old_generation &&
            reset_events[1].generation == old_generation &&
            queue.size() == 0 && queue.inFlightSize() == 0,
        "reset clears waiting and in-flight keys with old generation");
  check(payloads.size() == 0, "reset releases all payloads");
  check(!queue.isCurrentGeneration(old_generation), "old claim generation stale");
  auto late = queue.completeProcessing(claimed[0], Process::kPublished, 1.0);
  check(late.empty() && queue.counters().retry_published == 0 &&
            queue.counters().completed == 0,
        "late stale claim cannot count or emit another terminal");
  const auto scheduled_before_late = queue.counters().scheduled;
  auto late_not_ready =
      queue.completeProcessing(claimed[0], Process::kNotReady, 1.0);
  check(late_not_ready.empty() && queue.size() == 0 &&
            queue.inFlightSize() == 0 &&
            queue.counters().scheduled == scheduled_before_late,
        "late old-generation not-ready cannot requeue into new generation");

  // A same-key new generation payload must survive a delayed old event.
  auto new_claim = queue.beginFirstAttempt(key(1.0, 1), 1.0);
  check(new_claim && new_claim->generation == old_generation + 1,
        "same physical key accepted in explicit new generation");
  payloads.put(*new_claim, payload(3));
  Terminal delayed_old{key(1.0, 1), Finish::kReset, 1, 0, old_generation};
  payloads.finalize(delayed_old);
  check(payloads.contains(key(1.0, 1), new_claim->generation),
        "old generation event cannot erase new payload");
  auto stale = queue.completeProcessing(*new_claim, Process::kStaleGeneration, 1.1);
  check(onlyResult(stale, Finish::kStale) &&
            stale[0].generation == new_claim->generation,
        "stale result terminates current claim once");
  payloads.finalize(stale);
  check(payloads.size() == 0 && queue.inFlightSize() == 0,
        "stale terminal releases claim and payload");
  check(queue.counters().stale == 1, "stale counted once");
  auto duplicate_stale =
      queue.completeProcessing(*new_claim, Process::kStaleGeneration, 1.2);
  check(duplicate_stale.empty() && queue.counters().stale == 1,
        "duplicate stale completion ignored");

  auto second_reset = queue.reset();
  payloads.finalize(second_reset);
  check(second_reset.size() == 0 && queue.counters().reset_cleared == 2,
        "empty reset does not duplicate old counts");
}

void testMissingPayloadCompletion() {
  SnapshotRetryQueue queue({2, 5.0, 8});
  PayloadStore payloads;
  auto first = queue.beginFirstAttempt(key(40.0, 1), 0.0);
  check(first.has_value(), "missing-payload claim registered");
  check(!payloads.acquire(*first).has_value(), "payload intentionally absent");
  auto events = queue.completeProcessing(*first, Process::kFailed, 0.1);
  check(onlyResult(events, Finish::kCompleted),
        "missing payload terminates as failed");
  payloads.finalize(events);
  check(queue.inFlightSize() == 0 && queue.size() == 0,
        "missing payload does not leave claim in flight");
  check(!queue.beginFirstAttempt(key(40.0, 1), 0.2),
        "missing payload terminal remains duplicate suppressed");
  auto duplicate = queue.completeProcessing(*first, Process::kFailed, 0.3);
  check(duplicate.empty() && queue.counters().completed == 1,
        "missing payload completion counted once");
}

void testInvalidAndDisabled() {
  SnapshotRetryQueue disabled({0, 1.0, 4});
  check(disabled.schedule(key(1.0, 1), 0.0) == Result::kDisabled,
        "zero capacity preserves legacy no-retry path");
  check(!disabled.beginFirstAttempt(key(1.0, 1), 0.0),
        "disabled first attempt has no retry claim");
  SnapshotRetryQueue queue({2, 1.0, 4});
  check(queue.schedule(key(std::nan(""), 1), 0.0) == Result::kInvalid,
        "non-finite stamp rejected");
  check(queue.schedule(key(1.0, 0), 0.0) == Result::kInvalid,
        "zero sequence rejected");
  check(queue.schedule(key(1.0, 2), std::nan("")) == Result::kInvalid,
        "non-finite time rejected");
  check(!queue.beginFirstAttempt(key(1.0, 3), std::nan("")),
        "invalid first attempt rejected");
  for (int i = 0; i <= static_cast<int>(Finish::kReset); ++i) {
    const auto result = static_cast<Finish>(i);
    check(std::string(SnapshotRetryQueue::finishResultName(result)) != "unknown",
          "every finish enum has a trace name");
  }
}

}  // namespace

int main() {
  testCatchUpAndSinglePublish();
  testFirstAttemptDuplicateAndTerminalMatrix();
  testExpiryAndAttempts();
  testCapacityAndBoundedPayloads();
  testEvictionDuringRequeue();
  testResetStaleAndGenerationSafePayloads();
  testMissingPayloadCompletion();
  testInvalidAndDisabled();
  if (failures != 0) {
    std::cerr << failures << " snapshot retry checks failed\n";
    return 1;
  }
  std::cout << "snapshot retry queue checks passed\n";
  return 0;
}
