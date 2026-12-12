#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "super_livo_visual_a/pipeline/future_pose_buffer.hpp"

namespace {

using superlivo_a::FuturePoseBuffer;

Eigen::Matrix4d pose(double x, double yaw = 0.0) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  const Eigen::AngleAxisd R(yaw, Eigen::Vector3d::UnitZ());
  T.block<3, 3>(0, 0) = R.toRotationMatrix();
  T(0, 3) = x;
  return T;
}

bool nearMatrix(const Eigen::Matrix4d& a, const Eigen::Matrix4d& b,
                double eps = 1e-9) {
  return (a - b).norm() <= eps;
}

int failures = 0;
void check(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

}  // namespace

int main() {
  FuturePoseBuffer buffer;
  Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
  check(buffer.lookup(100.0, out) == FuturePoseBuffer::Lookup::kPosterior,
        "uninitialized buffer must leave history to LIO cache");
  check(!buffer.add(100.1, pose(1.0)), "sample without posterior accepted");

  buffer.setPosterior(100.0, pose(0.0));
  check(!buffer.add(100.0, pose(0.0)), "posterior timestamp must not duplicate IMU");
  check(!buffer.add(99.9, pose(-1.0)), "old IMU sample must not extend history");
  check(buffer.lookup(100.0, out) == FuturePoseBuffer::Lookup::kPosterior,
        "posterior time must use posterior path");
  check(buffer.lookup(100.05, out) == FuturePoseBuffer::Lookup::kNoSegment,
        "missing propagation must remain missing");

  check(buffer.add(100.1, pose(1.0, 0.1)), "first future sample rejected");
  check(buffer.add(100.2, pose(2.0, 0.2)), "second future sample rejected");
  check(buffer.lookup(100.15, out, 0.25) == FuturePoseBuffer::Lookup::kOk,
        "in-range future interpolation failed");
  check(std::abs(out(0, 3) - 1.5) < 1e-12, "translation interpolation mismatch");
  check(std::abs(std::atan2(out(1, 0), out(0, 0)) - 0.15) < 1e-9,
        "rotation interpolation mismatch");
  check(buffer.lookup(100.21, out) == FuturePoseBuffer::Lookup::kTooNew,
        "future beyond newest sample must wait");
  check(buffer.lookup(100.3, out) == FuturePoseBuffer::Lookup::kTooNew,
        "newer image must not clamp to newest propagation");

  check(!buffer.add(100.2, pose(9.0)), "duplicate timestamp accepted");
  check(!buffer.add(100.15, pose(8.0)), "reordered timestamp accepted");
  check(buffer.newestStamp() == 100.2, "reordered sample lowered newest watermark");
  check(buffer.stats().duplicate == 1 && buffer.stats().reordered == 1,
        "duplicate/reorder counters mismatch");

  check(buffer.add(100.4, pose(4.0)), "gap sample should be accepted");
  check(buffer.lookup(100.3, out, 0.1) == FuturePoseBuffer::Lookup::kGap,
        "interpolation across oversized gap must fail");

  // setPosterior itself must ignore stale/duplicate posterior delivery so no
  // caller can lower the watermark or clear the newer propagation segment.
  buffer.setPosterior(99.9, pose(2.0));
  check(buffer.posteriorStamp() == 100.0, "stale posterior lowered watermark");
  check(buffer.size() == 3, "stale posterior cleared newer propagation");
  buffer.setPosterior(100.5, pose(5.0));
  check(buffer.size() == 0, "new posterior did not clear propagation");
  check(buffer.lookup(100.4, out) == FuturePoseBuffer::Lookup::kPosterior,
        "pre-posterior query must return to LIO history");
  check(buffer.lookup(100.55, out) == FuturePoseBuffer::Lookup::kNoSegment,
        "old future samples survived posterior reset");

  Eigen::Matrix4d invalid = pose(6.0);
  invalid(1, 1) = std::numeric_limits<double>::quiet_NaN();
  check(!buffer.add(100.6, invalid), "non-finite pose accepted");
  check(buffer.stats().invalid == 1, "invalid counter mismatch");

  if (failures != 0) {
    std::cerr << failures << " future pose assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_future_pose_buffer PASS\n";
  return EXIT_SUCCESS;
}
