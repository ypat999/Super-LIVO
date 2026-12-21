#pragma once

#include <vector>

#include "super_livo_visual_a/combo/factor_snapshot_types.hpp"
#include "visual_factor_adapters/adapters.hpp"

namespace visual_factor_adapters {

// A's snapshot contains only blocks that passed its own reprojection gate.
// Preserve that selection and every per-observation measurement field.
inline std::vector<WorldObservation> fromA(
    const superlivo_a::FactorSnapshot& snapshot) {
  std::vector<WorldObservation> out;
  out.reserve(snapshot.observations.size());
  for (const auto& in : snapshot.observations) {
    WorldObservation o;
    o.id = static_cast<uint64_t>(in.feature_id);
    o.host_stamp = snapshot.exposure_stamp;
    o.p_w = in.p_world;
    o.uv = in.uv;
    o.variance = in.variance;
    o.weight = in.weight;
    // These are current-frame LiDAR/map associations, not independently
    // verified older anchors. Keep age neutral and do not enable B inflation.
    o.anchor_stamp = snapshot.exposure_stamp;
    o.valid = snapshot.valid && in.valid;
    out.push_back(o);
  }
  return out;
}

// Build the actual A-world message while keeping the two sequence namespaces
// explicit: factor.sequence is publication order, lio_sequence is the latest
// LIO scan id, and the A snapshot id is not substituted for either one.
inline fast_livo_split_msgs::msg::VisualFactor factorFromA(
    const superlivo_a::FactorSnapshot& snapshot, uint64_t lio_sequence,
    double host_pose_time, uint64_t factor_sequence, double quality = 1.0,
    double max_age_s = 0.2, uint32_t min_observations = 8) {
  Eigen::Isometry3d T_wl;
  T_wl.matrix() = snapshot.T_wl_raw;
  Eigen::Isometry3d T_lc;
  T_lc.matrix() = snapshot.T_lc;
  auto factor = fromWorldObservations(
      snapshot.exposure_stamp, fromA(snapshot), T_wl, T_lc,
      snapshot.fx, snapshot.fy, snapshot.cx, snapshot.cy, quality,
      max_age_s, min_observations, factor_sequence, "a-world-points");
  factor.image_capture_time = snapshot.exposure_stamp;
  factor.image_header_stamp = snapshot.stamp;
  factor.host_pose_time = host_pose_time;
  factor.lio_sequence = lio_sequence;
  const auto stamp_ns = static_cast<int64_t>(
      snapshot.exposure_stamp * 1e9);
  factor.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  factor.header.stamp.nanosec = static_cast<uint32_t>(
      stamp_ns % 1000000000LL);
  return factor;
}

}  // namespace visual_factor_adapters
