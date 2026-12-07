#include <cstdlib>
#include <iostream>

#include "fast_livo_split/factor_adapter.hpp"
#include "lio/ESKF.h"
// The test target receives the same Super-LIO include root as the bridge.

int main() {
  using namespace fast_livo_split;
  LI2Sup::ESKF::Options options;
  LI2Sup::ESKF eskf(options);
  // Uninitialized ESKF must not be updated by a disabled/empty factor path.
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
  fast_livo_split_msgs::msg::VisualFactor factor;
  factor.kind = factor.KIND_POSE_6D;
  factor.stamp = 10.0;
  factor.max_age_s = 0.2;
  factor.pose_wb = toMsg(T);
  for (int i = 0; i < 6; ++i) factor.h[i * 6 + i] = 100.0;
  const auto obs = poseObservation(factor, T, 10.05);
  if (!obs.valid || obs.residual.norm() > 1e-12) {
    std::cerr << "pose adapter zero-residual test failed\n";
    return EXIT_FAILURE;
  }
  if (eskf.IsInitialized()) {
    std::cerr << "new ESKF unexpectedly initialized\n";
    return EXIT_FAILURE;
  }
  std::cout << "ESKF pose adapter checks passed\n";
  return EXIT_SUCCESS;
}
