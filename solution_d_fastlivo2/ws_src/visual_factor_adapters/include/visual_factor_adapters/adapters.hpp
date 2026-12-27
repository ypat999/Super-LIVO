#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

#include "fast_livo_split_msgs/msg/visual_factor.hpp"

#ifdef VFA_HAS_C
#include "super_livo_visual_c/factor/reprojection_factor.hpp"
#endif
#ifdef VFA_HAS_B
#include "super_livo_visual_b/bridge/visual_factor_snapshot.hpp"
#endif

namespace visual_factor_adapters {

// A: T_delta = T_corrected * T_lio^-1 (world-left). The target at the current
// LIO pose is T_delta * T_current; no lever-arm conversion for this delta.
// Information is diagonal in rot(rad)/pos(m).
fast_livo_split_msgs::msg::VisualFactor fromPoseDelta(
    double stamp, const Eigen::Isometry3d& T_delta, double sigma_rot,
    double sigma_pos, double max_age_s = 0.15, double quality = 1.0,
    uint64_t sequence = 0);

struct WorldObservation {
  uint64_t id{0};
  double host_stamp{0.0};
  Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  double variance{1.0};
  double weight{1.0};
  double anchor_stamp{0.0};
  bool valid{true};
};

// B: fixed world points + measured pixels. T_wb/T_bc and K must be supplied by
// the source snapshot. No coordinate conversion is hidden here.
fast_livo_split_msgs::msg::VisualFactor fromWorldObservations(
    double stamp, const std::vector<WorldObservation>& observations,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    double fx, double fy, double cx, double cy, double quality = 1.0,
    double max_age_s = 0.2, uint32_t min_observations = 8,
    uint64_t sequence = 0, const std::string& source = "b-world-points");

struct HostRayObservation {
  uint64_t id{0};
  double host_stamp{0.0};
  Eigen::Vector3d bearing_c{Eigen::Vector3d::UnitZ()};
  double rho{0.0};
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  double quality{1.0};
  bool valid{false};
  // Optional host LIO metric optical-axis depth. When depth_valid=true, rho is
  // deliberately ignored by fromHostRays.
  bool depth_valid{false};
  // True only when C's rho was initialized and verified in a metric LIO-host
  // frame. This is distinct from legacy arbitrary-scale VIO inverse depth.
  bool metric_rho_valid{false};
  double depth{0.0};
  double depth_variance{1.0};
  double depth_stamp{0.0};
  std::string depth_source{"lio_scan"};
};

// C: host camera rays + metric camera-z depth are converted to fixed world
// points via the interpolated host body pose and T_bc. No VIO-world Sim3 is
// used. The legacy VIO inverse-depth path is disabled unless the caller
// explicitly sets allow_vio_depth=true; it is always marked vio_unverified.
bool fromHostRays(
    double stamp, const std::vector<HostRayObservation>& observations,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const std::vector<std::pair<double, Eigen::Isometry3d>>& host_history,
    double fx, double fy, double cx, double cy,
    fast_livo_split_msgs::msg::VisualFactor& out,
    double max_age_s = 0.2, uint32_t min_observations = 8,
    uint64_t sequence = 0, bool allow_vio_depth = false);

// Re-express fixed world points and camera extrinsics for a LiDAR-body host.
// T_wl=T_wi*T_il and T_lc=T_il^-1*T_ic. The points themselves are unchanged.
// The input factor must contain valid world points and T_ic; only the body
// convention and pose_bc are rewritten.
bool imuFactorToLidar(const Eigen::Isometry3d& T_il,
                      fast_livo_split_msgs::msg::VisualFactor& factor);

#ifdef VFA_HAS_C
inline std::vector<HostRayObservation> fromC(
    const superlivo_c::FactorSnapshot& snapshot) {
  std::vector<HostRayObservation> out;
  out.reserve(snapshot.observations.size());
  for (const auto& in : snapshot.observations) {
    HostRayObservation o;
    o.id = static_cast<uint64_t>(in.landmark_id);
    o.host_stamp = in.host_stamp;
    o.bearing_c = in.bearing;
    o.rho = in.rho;
    o.metric_rho_valid = snapshot.metric_anchored && in.scale_valid &&
                         in.depth_valid && in.rho > 1e-9 &&
                         std::isfinite(in.rho);
    if (o.metric_rho_valid) o.depth_source = "metric_stereo";
    if (!in.depth_source.empty() && in.depth_source != "lio_or_metric_stereo") {
      o.depth_source = in.depth_source;
    }
    o.uv = in.uv;
    o.quality = in.quality;
    // Do not gate host LIO metric depth on C's independent VIO scale or rho
    // depth state. The D exporter may replace it with host LIO depth. The
    // conversion still rejects every ray if no metric depth is available and
    // unverified VIO inverse depth is not explicitly enabled.
    o.valid = snapshot.tracking_valid && in.bearing.allFinite() &&
              std::isfinite(in.host_stamp) && std::isfinite(in.quality);
    out.push_back(o);
  }
  return out;
}
#endif

#ifdef VFA_HAS_B
inline std::vector<WorldObservation> fromB(
    const superlivo_b::VisualFactorSnapshot& snapshot) {
  std::vector<WorldObservation> out;
  out.reserve(snapshot.observations.size());
  for (const auto& in : snapshot.observations) {
    WorldObservation o;
    o.id = static_cast<uint64_t>(in.feature_id);
    o.host_stamp = snapshot.stamp;
    o.p_w = in.p_world;
    o.uv = in.uv_observed;
    o.variance = std::max(0.25, in.variance);
    // B currently reports anchor_age_s, not an absolute anchor timestamp. The
    // exporter converts this to an absolute last-observation stamp below.
    o.anchor_stamp = snapshot.stamp - std::max(0.0, in.anchor_age_s);
    // snapshot.quality is carried by the outer factor. Keep in.weight here
    // so fromWorldObservations does not apply the same quality twice.
    o.weight = snapshot.valid && in.valid ? in.weight : 0.0;
    o.valid = snapshot.valid && in.valid;
    out.push_back(o);
  }
  return out;
}
#endif

}  // namespace visual_factor_adapters
