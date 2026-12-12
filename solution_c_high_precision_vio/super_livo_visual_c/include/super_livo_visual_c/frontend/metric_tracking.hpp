// ============================================================================
// C in LIO-anchored metric mode.
//
// C supplies image measurements and direct-photometric outlier rejection;
// LIO supplies metric body/camera poses and optical-axis depth. This module
// deliberately does not run monocular BA or reuse an arbitrary-scale VO world.
// Each point owns its host image and metric camera pose, so marginalization of
// an old backend KF can never invalidate the point's host timestamp.
// ============================================================================
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/factor/reprojection_factor.hpp"
#include "super_livo_visual_c/frontend/direct_tracker.hpp"
#include "super_livo_visual_c/frontend/point_selector.hpp"
#include "super_livo_visual_c/keyframe/keyframe_selector.hpp"
#include "super_livo_visual_c/map/stereo_depth.hpp"

namespace superlivo_c {

class MetricFrontendTestAccess;

struct MetricPose {
  double stamp{0.0};
  std::uint64_t generation{0};
  Eigen::Isometry3d T_w_i{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_i_c{Eigen::Isometry3d::Identity()};
};

using MetricPoseCallback = std::function<bool(double stamp, MetricPose& out)>;

struct MetricTrackingOptions {
  double max_pose_gap_s{0.30};
  double min_host_interval_s{0.15};
  double min_ref_baseline_m{0.06};
  double max_ref_baseline_m{6.0};
  double preferred_ref_baseline_m{1.0};
  double max_ref_age_s{10.0};
  double max_visual_rot_deg{1.0};
  double max_visual_speed_mps{2.5};
  double visual_gate_position_bias_m{0.15};
  int retire_after_consecutive_failures{30};
  int reset_after_consecutive_tracking_failures{3};
  int min_active_points{40};
  int target_coverage{180};
  int max_references{4};
  double max_point_age_s{10.0};
  // Old reference patches become viewpoint-dependent after large translation
  // even when their photometric residual remains small. <=0 disables the
  // geometric eligibility check; it does not alter tracker thresholds.
  double max_track_baseline_m{4.0};
  double duplicate_radius_px{4.0};
  // Same default scale as the legacy IMU rotation prior: w/sigma^2 with
  // sigma=0.01 rad. Zero disables it. This regularizes optimization only;
  // photometric residuals still determine the visual pose and observations.
  double rotation_prior_weight{100.0};
  bool use_external_depth{true};
};

struct MetricFrameReport {
  bool pose_valid{false};
  bool processed{false};
  bool tracking_valid{false};
  bool geometry_gated{false};
  bool new_host{false};
  std::string reason;
  double stamp{0.0};
  std::uint64_t lio_generation{0};
  std::uint64_t map_generation{0};
  Eigen::Isometry3d T_w_i{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_i_c{Eigen::Isometry3d::Identity()};
  int candidates{0};
  int out_of_view{0};
  int stale_baseline{0};
  int inliers{0};
  int active_points{0};
  int hosts{0};
  int selected{0};
  int depth_queries{0};
  int depth_hits{0};
  int new_points{0};
  int retired_points{0};
  bool map_reset{false};
  FactorSnapshot snapshot;
};

// Pure time/geometry helper shared with the D exporter. No nearest-pose
// clamping and no extrapolation outside [front, back].
bool interpolateMetricPoseHistory(
    const std::vector<std::pair<double, Eigen::Isometry3d>>& history,
    double stamp, double max_gap_s, Eigen::Isometry3d& T_wi);

class MetricFrontend {
 public:
  MetricFrontend(const Pinhole& cam, const Eigen::Isometry3d& T_i_c,
                 const TrackerOptions& tracker_opt,
                 const SelectorOptions& selector_opt,
                 const KeyframeOptions& kf_opt,
                 const StereoDepthOptions& stereo_opt,
                 const MetricTrackingOptions& metric_opt);

  void setPoseCallback(MetricPoseCallback cb) { pose_cb_ = std::move(cb); }
  void setDepthCallback(ExternalDepthCallback cb) { depth_cb_ = std::move(cb); }

  MetricFrameReport processFrame(double stamp, const PyramidPtr& pyr);
  std::uint64_t mapGeneration() const { return map_generation_; }
  std::size_t activePointCount() const { return points_.size(); }

 private:
  friend class MetricFrontendTestAccess;

  struct Host {
    double stamp{0.0};
    std::uint64_t lio_generation{0};
    Eigen::Isometry3d T_w_c{Eigen::Isometry3d::Identity()};
    PyramidPtr pyr;
  };

  enum class PointDepthSource { kLioScan, kMetricStereo };

  struct Point {
    std::int64_t id{0};
    PointDepthSource depth_source{PointDepthSource::kMetricStereo};
    std::shared_ptr<Host> host;
    Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
    Eigen::Vector3d bearing{Eigen::Vector3d::UnitZ()};
    double rho{0.0};
    float color[kPatternSize]{};
    int consecutive_failures{0};
  };

  void resetMap(std::uint64_t lio_generation, const char* reason);
  struct HostReference {
    std::shared_ptr<Host> host;
    double baseline{0.0};
  };
  std::vector<HostReference> selectHostReferences(
      double stamp, const Eigen::Isometry3d& T_wc,
      std::uint64_t generation) const;
  bool poseIsConsistent(const Eigen::Isometry3d& T_wc_anchor,
                        const Eigen::Isometry3d& T_wc_visual, double dt,
                        double& rotation_deg, double& position_delta) const;
  int createHostAndPoints(double stamp, const PyramidPtr& pyr,
                          const Eigen::Isometry3d& T_wc,
                          std::uint64_t generation, MetricFrameReport& report);

  const Pinhole& cam_;
  Eigen::Isometry3d T_i_c_;
  TrackerOptions tracker_opt_;
  PointSelector selector_;
  KeyframeSelector kf_selector_;
  StereoDepthOptions stereo_opt_;
  MetricTrackingOptions opt_;
  std::unique_ptr<DirectTracker> tracker_;
  MetricPoseCallback pose_cb_;
  ExternalDepthCallback depth_cb_;

  std::vector<std::shared_ptr<Host>> hosts_;
  std::vector<Point> points_;
  std::int64_t next_point_id_{0};
  std::uint64_t lio_generation_{0};
  std::uint64_t map_generation_{0};
  bool has_lio_generation_{false};
  double last_pose_stamp_{0.0};
  double last_host_stamp_{0.0};
  int last_host_reference_points_{0};
  int consecutive_tracking_failures_{0};
  double last_a_{1.0};
  double last_b_{0.0};
};

}  // namespace superlivo_c
