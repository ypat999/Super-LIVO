#pragma once

#include <cmath>
#include <vector>

#include <Eigen/Core>

namespace superlivo_a {

struct ColorPoseSample {
  double stamp{0.0};
  Eigen::Matrix4d T_wl{Eigen::Matrix4d::Identity()};
};

/// Exact per-image feature-pose lookup. false means "not published yet;
/// retry later", not "silently use LIO". Neighbor corrections must never be
/// interpolated or extrapolated for this mode.
inline bool lookupExactColorPose(const std::vector<ColorPoseSample>& samples,
                                 double stamp, Eigen::Matrix4d& T_wl) {
  for (const auto& sample : samples) {
    if (std::abs(sample.stamp - stamp) <= 1e-5) {
      if (!sample.T_wl.allFinite()) return false;
      T_wl = sample.T_wl;
      return true;
    }
  }
  return false;
}

}  // namespace superlivo_a
