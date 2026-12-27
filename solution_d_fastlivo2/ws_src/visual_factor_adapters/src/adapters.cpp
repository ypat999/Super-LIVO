#include "visual_factor_adapters/adapters.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "fast_livo_split/depth_service.hpp"
#include "fast_livo_split/pose_utils.hpp"

namespace visual_factor_adapters {

using Msg = fast_livo_split_msgs::msg::VisualFactor;

Msg fromPoseDelta(double stamp, const Eigen::Isometry3d& T_delta,
                  double sigma_rot, double sigma_pos, double max_age_s,
                  double quality, uint64_t sequence) {
  Msg msg;
  msg.schema_version = Msg::SCHEMA_VERSION;
  msg.sequence = sequence;
  msg.source = "a-pose-delta";
  msg.stamp = stamp;
  msg.image_capture_time = stamp;
  msg.factor_create_wall_time = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  msg.update_level = "post-update-pose6";
  msg.depth_source = "none";
  msg.kind = Msg::KIND_POSE_6D;
  msg.body_frame = "lidar";  // A corrections are T_wl_out*T_wl_solve^-1.
  msg.pose_wb = fast_livo_split::toMsg(T_delta);  // interpreted as delta by consumer
  msg.factor_convention = "T_target=T_delta*T_current";
  msg.max_age_s = max_age_s;
  msg.quality = quality;
  const double sr2 = std::max(1e-12, sigma_rot * sigma_rot);
  const double sp2 = std::max(1e-12, sigma_pos * sigma_pos);
  for (int i = 0; i < 6; ++i) {
    msg.h[i * 6 + i] = 1.0 / (i < 3 ? sr2 : sp2);
  }
  return msg;
}

Msg fromWorldObservations(double stamp,
                          const std::vector<WorldObservation>& observations,
                          const Eigen::Isometry3d& T_wb,
                          const Eigen::Isometry3d& T_bc, double fx, double fy,
                          double cx, double cy, double quality,
                          double max_age_s, uint32_t min_observations,
                          uint64_t sequence, const std::string& source) {
  Msg msg;
  msg.schema_version = Msg::SCHEMA_VERSION;
  msg.sequence = sequence;
  msg.source = source;
  msg.stamp = stamp;
  msg.image_capture_time = stamp;
  msg.factor_create_wall_time = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  msg.update_level = "iterative-reproj-6";
  msg.depth_source = "lio_map";
  msg.kind = Msg::KIND_REPROJECTION_M;
  msg.body_frame = "lidar";  // B supplies R_wb/T_lc from its LiDAR-body pipeline.
  msg.pose_wb = fast_livo_split::toMsg(T_wb);
  msg.pose_bc = fast_livo_split::toMsg(T_bc);
  msg.fx = fx;
  msg.fy = fy;
  msg.cx = cx;
  msg.cy = cy;
  msg.quality = quality;
  msg.max_age_s = max_age_s;
  msg.min_observations = min_observations;
  msg.observations.reserve(observations.size());
  for (const auto& in : observations) {
    fast_livo_split_msgs::msg::VisualObservation out;
    out.point_id = in.id;
    // World observations use stamp for the fixed anchor's last support time;
    // factor-level freshness uses msg.stamp. Zero keeps legacy neutral age.
    out.stamp = in.anchor_stamp > 0.0 ? in.anchor_stamp : stamp;
    out.host_stamp = in.host_stamp;
    out.point_w.x = in.p_w.x();
    out.point_w.y = in.p_w.y();
    out.point_w.z = in.p_w.z();
    out.u = in.uv.x();
    out.v = in.uv.y();
    out.variance = in.variance;
    out.weight = in.weight;
    out.valid = in.valid && in.p_w.allFinite() && in.uv.allFinite();
    msg.observations.push_back(out);
  }
  return msg;
}

bool fromHostRays(double stamp,
                  const std::vector<HostRayObservation>& observations,
                  const Eigen::Isometry3d& T_wb,
                  const Eigen::Isometry3d& T_bc,
                  const std::vector<std::pair<double, Eigen::Isometry3d>>& history,
                  double fx, double fy, double cx, double cy, Msg& out,
                  double max_age_s, uint32_t min_observations,
                  uint64_t sequence, bool allow_vio_depth) {
  out = Msg{};
  out.schema_version = Msg::SCHEMA_VERSION;
  out.sequence = sequence;
  out.source = "c-host-rays";
  out.stamp = stamp;
  out.kind = Msg::KIND_REPROJECTION_M;
  out.body_frame = "imu";  // C supplies T_wi/T_ic host-ray geometry.
  out.pose_wb = fast_livo_split::toMsg(T_wb);
  out.pose_bc = fast_livo_split::toMsg(T_bc);
  out.fx = fx;
  out.fy = fy;
  out.cx = cx;
  out.cy = cy;
  out.max_age_s = max_age_s;
  out.min_observations = min_observations;
  out.quality = 1.0;
  out.stamp = stamp;
  out.image_capture_time = stamp;
  out.factor_create_wall_time = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  out.update_level = "iterative-reproj-6";
  bool any_lio_depth = false;
  for (const auto& observation : observations) any_lio_depth |= observation.depth_valid;
  out.depth_source = any_lio_depth ? "lio_scan"
                                   : (allow_vio_depth ? "vio_unverified" : "none");

  if (history.size() < 2 || observations.empty()) return false;
  // Do not accept valid host observations older than the first available
  // pose; silently clamping to the oldest pose would be implicit extrapolation.
  // Invalid points are skipped later and must not block the valid ones. Check
  // the minimum stamp because snapshots need not be time-sorted.
  double earliest_host = std::numeric_limits<double>::infinity();
  for (const auto& in : observations) {
    const bool geometry_ready =
        in.depth_valid || in.metric_rho_valid ||
        (allow_vio_depth && in.rho > 1e-6);
    if (!in.valid || !geometry_ready || !in.bearing_c.allFinite() ||
        !std::isfinite(in.quality) || !std::isfinite(in.host_stamp)) {
      continue;
    }
    earliest_host = std::min(earliest_host, in.host_stamp);
  }
  if (!std::isfinite(earliest_host) || earliest_host < history.front().first) {
    return false;
  }
  if (!T_wb.matrix().allFinite() || !T_bc.matrix().allFinite() ||
      !(fx > 0.0) || !(fy > 0.0) || !std::isfinite(cx) ||
      !std::isfinite(cy)) {
    return false;
  }
  size_t accepted = 0;
  for (const auto& in : observations) {
    const bool geometry_ready =
        in.depth_valid || in.metric_rho_valid ||
        (allow_vio_depth && in.rho > 1e-6);
    if (!in.valid || !geometry_ready || !in.bearing_c.allFinite() ||
        !std::isfinite(in.quality)) continue;
    const Eigen::Isometry3d* left = nullptr;
    const Eigen::Isometry3d* right = nullptr;
    double t0 = 0, t1 = 0;
    for (size_t i = 1; i < history.size(); ++i) {
      if (in.host_stamp <= history[i].first) {
        left = &history[i - 1].second;
        right = &history[i].second;
        t0 = history[i - 1].first;
        t1 = history[i].first;
        break;
      }
    }
    if (!left || !right || in.host_stamp < t0 || in.host_stamp > t1 ||
        t1 - t0 <= 0.0 || t1 - t0 > 10.0 * max_age_s) continue;
    const Eigen::Isometry3d T_host = fast_livo_split::interpolatePose(
        *left, t0, *right, t1, in.host_stamp);
    Eigen::Vector3d p_w;
    if (in.depth_valid) {
      if (!fast_livo_split::worldPointFromBearingAndCameraZ(
              T_host * T_bc, in.bearing_c, in.depth, p_w)) {
        continue;
      }
    } else if (in.metric_rho_valid || allow_vio_depth) {
      // Metric rho was verified against LIO host geometry; legacy VIO rho is
      // accepted only through its separate explicit diagnostic switch.
      if (!(in.rho > 1e-9) || !std::isfinite(in.rho)) continue;
      const Eigen::Vector3d p_c = in.bearing_c.normalized() / in.rho;
      if (!(p_c.z() > 0.0) || !p_c.allFinite()) continue;
      p_w = T_host * T_bc * p_c;
    } else {
      continue;
    }
    // C uses quality<0 to mean "not evaluated". That is not a zero-score
    // observation: retain neutral weight, while an explicit 0 remains rejected.
    const bool quality_known = in.quality >= 0.0;
    const double quality = quality_known
                               ? std::clamp(in.quality, 0.0, 1.0)
                               : 1.0;

    fast_livo_split_msgs::msg::VisualObservation obs;
    obs.point_id = in.id;
    obs.stamp = stamp;
    obs.host_stamp = in.host_stamp;
    obs.point_w.x = p_w.x();
    obs.point_w.y = p_w.y();
    obs.point_w.z = p_w.z();
    obs.u = in.uv.x();
    obs.v = in.uv.y();
    obs.variance = 1.0;
    obs.weight = quality;
    obs.depth_valid = in.depth_valid;
    obs.depth = in.depth;
    obs.depth_variance = in.depth_variance;
    obs.depth_stamp = in.depth_stamp;
    obs.depth_host_stamp = in.host_stamp;
    obs.depth_source = in.depth_valid
                           ? in.depth_source
                           : (in.metric_rho_valid
                                  ? "metric_stereo"
                                  : (allow_vio_depth ? "vio_unverified"
                                                    : "none"));
    obs.ray_camera.x = in.bearing_c.x();
    obs.ray_camera.y = in.bearing_c.y();
    obs.ray_camera.z = in.bearing_c.z();
    obs.valid = p_w.allFinite() && (!quality_known || quality > 0.0);
    if (!obs.valid) continue;
    out.observations.push_back(obs);
    ++accepted;
  }
  return accepted >= min_observations;
}

bool imuFactorToLidar(const Eigen::Isometry3d& T_il,
                      fast_livo_split_msgs::msg::VisualFactor& factor) {
  if (!T_il.matrix().allFinite() || factor.body_frame != "imu") return false;
  const Eigen::Isometry3d T_ic = fast_livo_split::fromMsg(factor.pose_bc);
  if (!T_ic.matrix().allFinite()) return false;

  // Pose_wb in the message is a snapshot hint. For fixed-world-point factors
  // the consumer re-linearizes at its current T_wl; keep the equivalent T_wl
  // hint rather than leaving T_wi mislabeled as LiDAR.
  const Eigen::Isometry3d T_wi = fast_livo_split::fromMsg(factor.pose_wb);
  const Eigen::Isometry3d T_lc = T_il.inverse() * T_ic;
  if (!T_wi.matrix().allFinite() || !T_lc.matrix().allFinite()) return false;
  factor.pose_wb = fast_livo_split::toMsg(T_wi * T_il);
  factor.pose_bc = fast_livo_split::toMsg(T_lc);
  factor.body_frame = "lidar";
  return true;
}

}  // namespace visual_factor_adapters
