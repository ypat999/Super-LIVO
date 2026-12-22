#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace fast_livo_split {

// Image-time pose linearization and scan-time point geometry are different.
// Strict mode keeps an interpolated/reused scan's points at their original
// reference pose; exact cuts have identical image and scan poses.
inline Eigen::Isometry3d vioPointGeometryPose(
    const Eigen::Isometry3d& T_wi_image,
    const Eigen::Isometry3d& T_wi_scan,
    bool preserve_scan_geometry) {
  return preserve_scan_geometry ? T_wi_scan : T_wi_image;
}

struct VioScanGeometry {
  Eigen::Vector3d point_w{Eigen::Vector3d::Zero()};
  Eigen::Vector3d point_i{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d point_crossmat{Eigen::Matrix3d::Zero()};
  Eigen::Vector3d normal_w{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d var_nostate{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d body_var_i{Eigen::Matrix3d::Zero()};
};

// Pure scan geometry shared by the VIO adapter and regression tests. T_wi_scan
// is the reference pose of the already-deskewed body point, T_msg_wl is the
// source world-normal pose, and T_il maps LiDAR body to IMU. image pose affects
// the result only in legacy mode; strict mode keeps physical scan geometry.
inline VioScanGeometry vioScanGeometry(
    const Eigen::Vector3d& point_b, const Eigen::Vector3d& source_normal_w,
    bool has_normal, const Eigen::Matrix3d& body_var_lidar,
    const Eigen::Isometry3d& T_wi_image,
    const Eigen::Isometry3d& T_msg_wl,
    const Eigen::Isometry3d& T_wi_scan,
    const Eigen::Isometry3d& T_il, bool preserve_scan_geometry) {
  const Eigen::Isometry3d T_wi_geometry = vioPointGeometryPose(
      T_wi_image, T_wi_scan, preserve_scan_geometry);
  const Eigen::Matrix3d R_wl = T_wi_geometry.linear() * T_il.linear();
  const Eigen::Vector3d t_wl = T_wi_geometry * T_il.translation();
  VioScanGeometry out;
  out.point_w = R_wl * point_b + t_wl;
  out.point_i = T_il * point_b;
  out.point_crossmat << Eigen::Matrix3d::Zero();
  const Eigen::Vector3d& p = out.point_i;
  out.point_crossmat << 0.0, -p.z(), p.y(),
                        p.z(), 0.0, -p.x(),
                       -p.y(), p.x(), 0.0;
  if (has_normal && source_normal_w.allFinite() && source_normal_w.norm() > 1e-9) {
    const Eigen::Matrix3d R_normal_delta =
        R_wl * T_msg_wl.linear().transpose();
    out.normal_w = R_normal_delta * source_normal_w;
    out.normal_w.normalize();
  }
  out.var_nostate = R_wl * body_var_lidar * R_wl.transpose();
  out.body_var_i = T_il.linear() * body_var_lidar * T_il.linear().transpose();
  return out;
}

struct VioPoseMatch {
  bool ok{false};
  bool wait_for_future{false};
  std::string mode{"reject"};
  std::size_t left_index{0};
  std::size_t right_index{0};
  double left_gap{0.0};
  double right_gap{0.0};
  std::string reason;
};

// FL2 image-cut matching. Exact cuts keep their original behavior. Missing
// cuts may use only a complete bracket whose duration is <= max_gap_s.
inline VioPoseMatch matchFl2ImageCut(
    const std::vector<double>& image_times, double image_time,
    double tolerance_s, double max_gap_s, bool allow_interpolation) {
  VioPoseMatch result;
  if (image_times.empty() || !std::isfinite(image_time)) {
    result.reason = "invalid_input";
    return result;
  }
  for (std::size_t i = 0; i < image_times.size(); ++i) {
    if (!std::isfinite(image_times[i])) {
      result.reason = "invalid_history_time";
      return result;
    }
    if (i > 0 && image_times[i] <= image_times[i - 1]) {
      result.reason = i > 0 && image_times[i] == image_times[i - 1]
                          ? "duplicate_history_time"
                          : "non_monotonic_history";
      return result;
    }
  }
  std::size_t nearest = 0;
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < image_times.size(); ++i) {
    const double dt = std::abs(image_times[i] - image_time);
    if (dt < best) { best = dt; nearest = i; }
  }
  if (best <= std::min(0.005, tolerance_s)) {
    result.ok = true;
    result.mode = "exact";
    result.left_index = result.right_index = nearest;
    result.reason = "exact_image_cut";
    return result;
  }
  if (image_time < image_times.front()) {
    result.reason = "before_history";
    return result;
  }
  if (image_time > image_times.back()) {
    result.wait_for_future = true;
    result.reason = "after_history_wait";
    return result;
  }
  std::size_t next = image_times.size();
  for (std::size_t i = 0; i < image_times.size(); ++i) {
    if (image_times[i] > image_time) { next = i; break; }
  }
  if (next == 0 || next == image_times.size()) {
    result.reason = "missing_bracket";
    return result;
  }
  const std::size_t prev = next - 1;
  const double t0 = image_times[prev];
  const double t1 = image_times[next];
  result.left_index = prev;
  result.right_index = next;
  result.left_gap = image_time - t0;
  result.right_gap = t1 - image_time;
  if (!allow_interpolation) {
    result.reason = "interpolation_disabled";
    return result;
  }
  if (!std::isfinite(t0) || !std::isfinite(t1) || t1 <= t0 ||
      t1 - t0 > max_gap_s) {
    result.reason = "bracket_gap_too_large";
    return result;
  }
  result.ok = true;
  result.mode = "interpolated_pose";
  result.reason = "bracketed_image_cut";
  return result;
}

// Bounded fallback for an image whose own LIO image-cut was not produced.
// It selects an existing previous scan and allows each scan to be donated at
// most once. The caller separately checks pose validity.
struct VioReuseCandidate {
  bool valid{false};
  std::size_t index{0};
  double scan_time{0.0};
  double image_dt{0.0};
  double translation_m{0.0};
  double rotation_rad{0.0};
  const char* reason{"none"};
};

struct VioReuseLimits {
  double max_scan_age_s{0.10};
  double max_pose_translation_m{0.10};
  double max_pose_rotation_rad{0.02};
};

inline VioReuseCandidate selectVioReuseCandidate(
    const std::vector<double>& scan_times,
    const std::vector<Eigen::Isometry3d>& poses, double image_time,
    const std::vector<bool>& scan_used, const Eigen::Isometry3d& T_image,
    const VioReuseLimits& limits) {
  VioReuseCandidate best;
  if (!std::isfinite(image_time) || scan_times.size() != poses.size() ||
      scan_used.size() != scan_times.size() ||
      limits.max_scan_age_s < 0.0 ||
      limits.max_pose_translation_m < 0.0 ||
      limits.max_pose_rotation_rad < 0.0 || !T_image.matrix().allFinite()) {
    best.reason = "invalid_input";
    return best;
  }
  double best_abs_dt = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < scan_times.size(); ++i) {
    const double dt = image_time - scan_times[i];
    if (!std::isfinite(dt) || dt < -1e-6 || dt > limits.max_scan_age_s) {
      continue;
    }
    if (scan_used[i] || !poses[i].matrix().allFinite()) continue;
    const Eigen::Isometry3d T_delta = T_image * poses[i].inverse();
    const double dp = T_delta.translation().norm();
    const double dr = Eigen::AngleAxisd(T_delta.linear()).angle();
    if (!std::isfinite(dp) || !std::isfinite(dr) ||
        dp > limits.max_pose_translation_m ||
        dr > limits.max_pose_rotation_rad) {
      continue;
    }
    if (dt < best_abs_dt) {
      best_abs_dt = dt;
      best.valid = true;
      best.index = i;
      best.scan_time = scan_times[i];
      best.image_dt = dt;
      best.translation_m = dp;
      best.rotation_rad = dr;
      best.reason = "ok";
    }
  }
  if (!best.valid) best.reason = "no_bounded_unused_scan";
  return best;
}

}  // namespace fast_livo_split
