#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>

#include "super_livo_visual_a/pipeline/color_pose_lookup.hpp"

int main() {
  using superlivo_a::ColorPoseSample;
  using superlivo_a::lookupExactColorPose;

  Eigen::Matrix4d corrected = Eigen::Matrix4d::Identity();
  corrected(0, 3) = 0.125;
  std::vector<ColorPoseSample> samples{{100.0, Eigen::Matrix4d::Identity()},
                                        {100.1, corrected}};
  Eigen::Matrix4d out = Eigen::Matrix4d::Zero();
  if (lookupExactColorPose(samples, 100.1000001, out) != true ||
      std::abs(out(0, 3) - 0.125) > 1e-12) {
    std::cerr << "exact corrected pose was not selected\n";
    return EXIT_FAILURE;
  }
  if (lookupExactColorPose(samples, 100.15, out)) {
    std::cerr << "neighbor correction must not be borrowed for an unpublished stamp\n";
    return EXIT_FAILURE;
  }
  if (lookupExactColorPose(samples, 99.95, out)) {
    std::cerr << "future neighbor pose must not be extrapolated\n";
    return EXIT_FAILURE;
  }
  auto invalid = corrected;
  invalid(1, 1) = std::numeric_limits<double>::quiet_NaN();
  samples.push_back({100.2, invalid});
  if (lookupExactColorPose(samples, 100.2, out)) {
    std::cerr << "non-finite pose was accepted\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_color_pose_lookup PASS\n";
  return EXIT_SUCCESS;
}
