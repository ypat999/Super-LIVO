#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"
#include "super_livo_mapping_e/data/dataset_reader.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace super_livo_mapping_e {

// Conservative training-view LiDAR depth association. The defaults reproduce
// the r317/r319 frozen-snapshot rule. Spatial indexes here are used only for
// descriptor/depth lookup; they never filter or downsample exported PCD rows.
struct MetricDepthPriorOptions {
  double pixel_radius_px{3.0};
  int neighbor_count{16};
  int min_local_points{3};
  double depth_cluster_abs_m{0.10};
  double depth_cluster_rel{0.04};
  double multiview_abs_m{0.30};
  double multiview_rel{0.05};
  double sigma_floor_m{0.50};
  double sigma_rel{0.05};
  double min_camera_depth_m{0.2};
  double max_camera_depth_m{100.0};
  double min_lidar_range_m{0.8};
  double max_lidar_range_m{100.0};
};

struct MetricDepthViewAudit {
  KfId kf{kInvalidId};
  double depth_m{0.0};
  int support{0};
  double median_pixel_distance_px{0.0};
};

struct MetricDepthLandmarkAudit {
  LandmarkId landmark_id{0};
  KfId reference_kf{kInvalidId};
  double depth_m{0.0};
  double sigma_m{0.0};
  int view_count{0};
  std::vector<MetricDepthViewAudit> views;
  Vector3d initial_p_w{Vector3d::Zero()};
  Vector3d consensus_p_w{Vector3d::Zero()};
  double initial_to_consensus_m{0.0};
};

struct MetricDepthPriorReport {
  MetricDepthPriorOptions options;
  std::size_t source_scans{0};
  std::size_t source_points{0};
  std::size_t range_rejected_points{0};
  std::size_t trajectory_rejected_points{0};
  std::size_t trajectory_before_start_points{0};
  std::size_t trajectory_after_end_points{0};
  std::size_t trajectory_gap_points{0};
  std::size_t trajectory_other_failure_points{0};
  std::size_t nonfinite_rejected_points{0};
  std::size_t projected_points{0};
  std::size_t keyframe_clouds{0};
  std::size_t preexisting_priors_replaced{0};
  std::size_t candidate_landmarks{0};
  std::size_t candidate_training_observations{0};
  std::size_t supported_observations{0};
  std::size_t rejected_missing_state{0};
  std::size_t rejected_no_neighbors{0};
  std::size_t rejected_low_cluster_support{0};
  std::size_t rejected_fewer_than_two_views{0};
  std::size_t rejected_multiview{0};
  std::size_t accepted_nonparticipating_landmarks{0};
  std::size_t accepted_landmarks{0};
  std::size_t attached_priors{0};
  double first_scan_stamp{0.0};
  double last_scan_stamp{0.0};
  std::string bag_path;
  std::vector<MetricDepthLandmarkAudit> landmarks;
};

// Rewrites only has_metric_depth_prior/metric_depth_kf/depth/sigma. Landmark
// p_w and all visual observations remain unchanged (the r319 keep-initial
// isolation semantics). Holdout observations are never queried. Existing
// prior fields are cleared first so a replay cannot mix two association runs.
MetricDepthPriorReport attachMetricDepthPriors(
    BaInput* input, const Dataset& dataset,
    const TrajectoryEvaluator& initial_trajectory, const Calibration& cal,
    const MetricDepthPriorOptions& options = {});

nlohmann::json metricDepthPriorJson(const MetricDepthPriorReport& report,
                                    bool include_landmarks = true);

}  // namespace super_livo_mapping_e
