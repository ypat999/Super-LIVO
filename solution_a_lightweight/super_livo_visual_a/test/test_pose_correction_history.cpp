#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>

#include "super_livo_visual_a/pipeline/pose_correction_history.hpp"

namespace {
int failures = 0;

void check(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

Eigen::Matrix4d translation(double x) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T(0, 3) = x;
  return T;
}

void expect_x(const Eigen::Matrix4d& T, double expected, const char* message) {
  check(std::abs(T(0, 3) - expected) < 1e-12, message);
}
}  // namespace

int main() {
  using superlivo_a::interpolatePoseCorrection;
  using superlivo_a::rememberPoseCorrectionSample;
  using colorizer::PoseSample;

  std::vector<PoseSample> cache;
  Eigen::Matrix4d d = Eigen::Matrix4d::Zero();
  check(interpolatePoseCorrection(cache, 10.0, d), "empty cache must be identity");
  expect_x(d, 0.0, "empty cache translation");

  rememberPoseCorrectionSample(cache, 20.0, translation(2.0), 10);
  check(interpolatePoseCorrection(cache, 19.9, d), "before first lookup failed");
  expect_x(d, 0.0, "before first correction must remain identity");
  check(interpolatePoseCorrection(cache, 20.0, d), "first sample lookup failed");
  expect_x(d, 2.0, "exact first correction");

  // Insert out of order and replace an existing timestamp.
  rememberPoseCorrectionSample(cache, 10.0, translation(1.0), 10);
  rememberPoseCorrectionSample(cache, 20.0, translation(4.0), 10);
  check(cache.size() == 2 && cache[0].stamp == 10.0 && cache[1].stamp == 20.0,
        "cache must be sorted and timestamp replaced");
  check(interpolatePoseCorrection(cache, 15.0, d), "midpoint lookup failed");
  expect_x(d, 2.5, "translation midpoint interpolation");

  // A0 intentionally has no maximum correction gap or expiry.
  check(interpolatePoseCorrection(cache, 1000.0, d), "hold-last lookup failed");
  expect_x(d, 4.0, "last correction must be held indefinitely in A0");
  check(interpolatePoseCorrection(cache, 25.0, d), "outside segment lookup failed");
  expect_x(d, 4.0, "post-last value must not decay");

  // Bounded history removes the oldest sample; identity before the new first
  // sample is then relative to that retained correction node.
  rememberPoseCorrectionSample(cache, 30.0, translation(6.0), 2);
  check(cache.size() == 2 && cache.front().stamp == 20.0,
        "max sample cap must evict oldest");
  check(interpolatePoseCorrection(cache, 15.0, d), "pre-front lookup after eviction");
  expect_x(d, 0.0, "identity before retained first correction");

  // Non-finite insertion is rejected, and non-finite stored values do not get
  // silently converted into a valid pose.
  const auto before = cache.size();
  Eigen::Matrix4d bad = translation(1.0);
  bad(1, 1) = std::numeric_limits<double>::quiet_NaN();
  rememberPoseCorrectionSample(cache, 40.0, bad, 10);
  check(cache.size() == before, "non-finite correction inserted");

  std::vector<PoseSample> invalid{{1.0, translation(1.0)}, {2.0, bad}};
  check(!interpolatePoseCorrection(invalid, 2.0, d),
        "non-finite exact correction must fail");

  if (failures) {
    std::cerr << failures << " pose correction history assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_pose_correction_history PASS\n";
  return EXIT_SUCCESS;
}
