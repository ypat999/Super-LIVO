#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "pointcloud_colorizer/pose_interpolation.hpp"

namespace superlivo_a {

/// A0 semantics for the correction history relative to raw LIO:
/// - identity before the first correction;
/// - translation linear / rotation slerp between correction samples;
/// - hold the last sample after the final correction;
/// - no maximum interpolation gap or expiry. Callers that need stale-history
///   protection must add it explicitly as a separately validated behavior.
inline bool interpolatePoseCorrection(
    const std::vector<colorizer::PoseSample>& correction_cache,
    double stamp, Eigen::Matrix4d& T_delta) {
  T_delta = Eigen::Matrix4d::Identity();
  if (correction_cache.empty()) {
    return true;
  }
  if (stamp < correction_cache.front().stamp) {
    return true;
  }
  if (stamp >= correction_cache.back().stamp) {
    T_delta = correction_cache.back().T_wl;
    return T_delta.allFinite();
  }
  for (std::size_t i = 1; i < correction_cache.size(); ++i) {
    if (stamp <= correction_cache[i].stamp) {
      const double t0 = correction_cache[i - 1].stamp;
      const double t1 = correction_cache[i].stamp;
      const double a = std::clamp((stamp - t0) / std::max(1e-9, t1 - t0),
                                  0.0, 1.0);
      const Eigen::Matrix4d& A = correction_cache[i - 1].T_wl;
      const Eigen::Matrix4d& B = correction_cache[i].T_wl;
      T_delta.block<3, 3>(0, 0) =
          Eigen::Quaterniond(A.block<3, 3>(0, 0))
              .slerp(a, Eigen::Quaterniond(B.block<3, 3>(0, 0)))
              .toRotationMatrix();
      T_delta.block<3, 1>(0, 3) =
          (1.0 - a) * A.block<3, 1>(0, 3) + a * B.block<3, 1>(0, 3);
      return T_delta.allFinite();
    }
  }
  return false;
}

/// Insert/replace by timestamp, keep ascending order and bound the history.
/// This is intentionally the A0 replacement policy; no quality-based rejection
/// is hidden here.
inline void rememberPoseCorrectionSample(
    std::vector<colorizer::PoseSample>& correction_cache, double stamp,
    const Eigen::Matrix4d& T_delta, std::size_t max_samples) {
  if (!T_delta.allFinite()) {
    return;
  }
  for (auto& sample : correction_cache) {
    if (std::abs(sample.stamp - stamp) < 1e-6) {
      sample.T_wl = T_delta;
      return;
    }
  }
  correction_cache.push_back(colorizer::PoseSample{stamp, T_delta});
  std::sort(correction_cache.begin(), correction_cache.end(),
            [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
  if (correction_cache.size() > max_samples) {
    correction_cache.erase(correction_cache.begin());
  }
}

}  // namespace superlivo_a
