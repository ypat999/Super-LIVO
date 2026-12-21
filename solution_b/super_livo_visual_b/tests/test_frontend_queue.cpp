#include "super_livo_visual_b/image_frontend.hpp"

#include <cstdint>
#include <cstdlib>
#include <iostream>

namespace {

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      std::cerr << "CHECK failed at line " << __LINE__ << ": " #condition "\n"; \
      std::exit(1);                                                            \
    }                                                                          \
  } while (false)

using superlivo_b::ImageFrame;
using superlivo_b::ImageFrontend;

ImageFrame frame(std::uint64_t id, double exposure) {
  ImageFrame f;
  f.id = id;
  f.header_stamp = exposure - 0.1;
  f.exposure_stamp = exposure;
  return f;
}

void testFutureCandidateDoesNotBlockOlderEligibleFrame() {
  ImageFrontend frontend;
  frontend.push(frame(1, 9.95));
  frontend.push(frame(2, 10.10));
  ImageFrame selected;
  CHECK(frontend.latestBefore(10.0, 0.25, selected));
  CHECK(selected.id == 1);
  const auto stats = frontend.queueStats();
  CHECK(stats.selected == 1);
  CHECK(stats.future_candidates_skipped == 1);
  CHECK(stats.no_eligible == 0);
  CHECK(stats.last_queue_wait_s >= 0.0);
}

void testAgeRejectionIsNotOverflowOrExpiredQueueClaim() {
  ImageFrontend frontend;
  frontend.push(frame(1, 9.0));
  ImageFrame selected;
  CHECK(!frontend.latestBefore(10.0, 0.25, selected));
  const auto stats = frontend.queueStats();
  CHECK(stats.rejected_age == 1);
  CHECK(stats.no_eligible == 1);
  CHECK(stats.selected == 0);
  CHECK(stats.dropped_overflow == 0);
}

void testConstraintLifecycleIsSeparateFromDequeOverflow() {
  ImageFrontend frontend;
  frontend.push(frame(1, 9.95));
  ImageFrame selected;
  CHECK(frontend.latestBefore(10.0, 0.25, selected));
  CHECK(frontend.claim(selected.id));
  CHECK(!frontend.claim(selected.id));
  auto stats = frontend.queueStats();
  CHECK(stats.claims == 1);
  CHECK(stats.duplicate_selected == 1);
  CHECK(stats.dropped_overflow == 0);

  frontend.recordConstraintResult("APPLIED", true, true, true, false, false);
  frontend.recordConstraintResult("COST_REJECTED", true, false, false, true,
                                   false);
  frontend.recordConstraintResult("JOINT_NIS_ABOVE_THRESHOLD", false, false,
                                  false, false, false);
  stats = frontend.queueStats();
  CHECK(stats.applied == 1);
  CHECK(stats.accepted == 1);
  CHECK(stats.rolled_back == 1);
  CHECK(stats.update_rejected == 1);
  CHECK(stats.pose_rejected == 1);
  CHECK(stats.time_rejected == 0);
}

void testEmptyAndBoundedOverflowCounters() {
  ImageFrontend empty_frontend;
  ImageFrame selected;
  CHECK(!empty_frontend.latestBefore(10.0, 0.25, selected));
  CHECK(empty_frontend.queueStats().rejected_empty == 1);

  ImageFrontend frontend;
  for (std::uint64_t id = 1; id <= 10; ++id) {
    frontend.push(frame(id, 9.0 + 0.01 * static_cast<double>(id)));
  }
  const auto stats = frontend.queueStats();
  CHECK(stats.pushed == 10);
  CHECK(stats.dropped_overflow == 2);
  CHECK(frontend.latestBefore(10.0, 2.0, selected));
  CHECK(selected.id == 10);
}

}  // namespace

int main() {
  testFutureCandidateDoesNotBlockOlderEligibleFrame();
  testAgeRejectionIsNotOverflowOrExpiredQueueClaim();
  testConstraintLifecycleIsSeparateFromDequeOverflow();
  testEmptyAndBoundedOverflowCounters();
  return 0;
}
