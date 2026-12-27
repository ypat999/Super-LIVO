#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "super_livo_common/degeneracy_signature.hpp"

namespace visual_factor_adapters {

inline bool frameExtrinsicIl(const fast_livo_split_msgs::msg::LioFrame& frame,
                             Eigen::Isometry3d& T_il, std::string& error) {
  if (!frame.state.has_extrinsic_il || frame.state.extrinsic_il.size() != 16) {
    error = "frame_missing_T_il";
    return false;
  }
  T_il = Eigen::Isometry3d::Identity();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      T_il.matrix()(r, c) = frame.state.extrinsic_il[r * 4 + c];
    }
  }
  if (!T_il.matrix().allFinite()) {
    error = "non_finite_T_il";
    return false;
  }
  return true;
}

inline bool frameLidarPose(const fast_livo_split_msgs::msg::LioFrame& frame,
                           Eigen::Isometry3d& T_wl, std::string& error) {
  T_wl = fast_livo_split::fromMsg(frame.state.lidar_pose);
  if (T_wl.matrix().allFinite()) return true;

  // Older producers may leave lidar_pose unset. In that case derive it from
  // an explicit T_wi and T_il; never substitute an identity pose.
  Eigen::Isometry3d T_il;
  if (!frameExtrinsicIl(frame, T_il, error)) return false;
  const Eigen::Isometry3d T_wi = fast_livo_split::frameImuPose(frame);
  if (!T_wi.matrix().allFinite()) {
    error = "non_finite_T_wi_and_T_wl";
    return false;
  }
  T_wl = T_wi * T_il;
  return T_wl.matrix().allFinite();
}

inline std::size_t decodeWorldPoints(
    const fast_livo_split_msgs::msg::LioFrame& frame,
    std::vector<Eigen::Vector3d>& points, std::string& error) {
  points.clear();
  if (!frame.has_world_cloud) return 0;
  fast_livo_split::CloudI cloud;
  if (!fast_livo_split::fromCloudMsg(frame.world_cloud, cloud, &error)) return 0;
  points.reserve(cloud.size());
  for (const auto& p : cloud.points) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      points.emplace_back(p.x, p.y, p.z);
    }
  }
  return points.size();
}

inline std::size_t decodeBodyPoints(
    const sensor_msgs::msg::PointCloud2& msg,
    std::vector<Eigen::Vector3f>& points, std::string& error) {
  points.clear();
  fast_livo_split::CloudI cloud;
  if (!fast_livo_split::fromCloudMsg(msg, cloud, &error)) return 0;
  points.reserve(cloud.size());
  for (const auto& p : cloud.points) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      points.emplace_back(p.x, p.y, p.z);
    }
  }
  return points.size();
}

inline superlivo_common::DegeneracySignature degeneracyFromFrame(
    const fast_livo_split_msgs::msg::LioFrame& frame) {
  superlivo_common::DegeneracySignature sig;
  if (!frame.has_degeneracy) return sig;
  sig.cond_t = frame.degeneracy_cond_t;
  sig.cond6 = frame.degeneracy_cond;
  sig.axes = frame.degeneracy_axes;
  sig.active = frame.degeneracy_active;
  sig.dir = Eigen::Vector3d(frame.degeneracy_dir_w.x,
                            frame.degeneracy_dir_w.y,
                            frame.degeneracy_dir_w.z);
  return sig;
}

}  // namespace visual_factor_adapters
