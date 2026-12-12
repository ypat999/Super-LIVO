#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "super_livo_visual_c/factor/reprojection_factor.hpp"

namespace super_livo_c_split {

// Convert C's host-camera rays to fixed world points using ONLY the supplied
// host LIO history. The independent C VIO world is never aligned to the host.
inline bool makeHostRayFactor(
    const superlivo_c::FactorSnapshot& snapshot,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const std::vector<std::pair<double, Eigen::Isometry3d>>& host_history,
    double fx, double fy, double cx, double cy, double max_age_s,
    uint32_t min_observations, fast_livo_split_msgs::msg::VisualFactor& out,
    const std::string& body_frame = "imu") {
  out = fast_livo_split_msgs::msg::VisualFactor{};
  out.schema_version = out.SCHEMA_VERSION;
  out.sequence = snapshot.sequence;
  out.source = "c-host-rays";
  out.stamp = snapshot.stamp;
  out.kind = out.KIND_REPROJECTION_M;
  if (body_frame != "imu" && body_frame != "lidar") return false;
  out.body_frame = body_frame;
  out.pose_wb = fast_livo_split::toMsg(T_wb);
  out.pose_bc = fast_livo_split::toMsg(T_bc);
  out.fx = fx;
  out.fy = fy;
  out.cx = cx;
  out.cy = cy;
  out.max_age_s = max_age_s;
  out.min_observations = min_observations;
  out.quality = 1.0;
  out.header.stamp = fast_livo_split::stampSeconds(snapshot.stamp);

  if (host_history.size() < 2 || snapshot.observations.empty() ||
      !snapshot.tracking_valid || !snapshot.scale_valid ||
      !T_wb.matrix().allFinite() || !T_bc.matrix().allFinite() ||
      !(fx > 0.0) || !(fy > 0.0) || !std::isfinite(cx) || !std::isfinite(cy)) {
    return false;
  }

  double earliest_host = std::numeric_limits<double>::infinity();
  for (const auto& in : snapshot.observations) {
    if (!in.scale_valid || !in.depth_valid || !(in.rho > 1e-6) ||
        !in.bearing.allFinite() || !std::isfinite(in.host_stamp) ||
        !std::isfinite(in.quality)) {
      continue;
    }
    earliest_host = std::min(earliest_host, in.host_stamp);
  }
  if (!std::isfinite(earliest_host) || earliest_host < host_history.front().first) {
    return false;
  }

  size_t accepted = 0;
  for (const auto& in : snapshot.observations) {
    if (!in.scale_valid || !in.depth_valid || !(in.rho > 1e-6) ||
        !in.bearing.allFinite() || !std::isfinite(in.host_stamp) ||
        !std::isfinite(in.quality)) {
      continue;
    }
    const Eigen::Isometry3d* left = nullptr;
    const Eigen::Isometry3d* right = nullptr;
    double t0 = 0.0;
    double t1 = 0.0;
    for (size_t i = 1; i < host_history.size(); ++i) {
      if (in.host_stamp <= host_history[i].first) {
        left = &host_history[i - 1].second;
        right = &host_history[i].second;
        t0 = host_history[i - 1].first;
        t1 = host_history[i].first;
        break;
      }
    }
    if (!left || !right || in.host_stamp < t0 || in.host_stamp > t1 ||
        !(t1 - t0 > 0.0) || t1 - t0 > 10.0 * max_age_s) {
      continue;
    }
    const Eigen::Isometry3d T_host = fast_livo_split::interpolatePose(
        *left, t0, *right, t1, in.host_stamp);
    const Eigen::Vector3d p_c = in.bearing.normalized() / in.rho;
    const Eigen::Vector3d p_w = T_host * T_bc * p_c;
    // C quality < 0 means "not evaluated", not zero confidence.
    const bool quality_known = in.quality >= 0.0;
    const double quality = quality_known ? std::clamp(in.quality, 0.0, 1.0) : 1.0;
    if (!p_w.allFinite() || (quality_known && quality <= 0.0)) continue;

    fast_livo_split_msgs::msg::VisualObservation obs;
    obs.point_id = static_cast<uint64_t>(in.landmark_id);
    obs.stamp = snapshot.stamp;
    obs.host_stamp = in.host_stamp;
    obs.point_w.x = p_w.x();
    obs.point_w.y = p_w.y();
    obs.point_w.z = p_w.z();
    obs.u = in.uv.x();
    obs.v = in.uv.y();
    obs.variance = 1.0;
    obs.weight = quality;
    obs.valid = true;
    out.observations.push_back(obs);
    ++accepted;
  }
  return accepted >= min_observations;
}

}  // namespace super_livo_c_split
