#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace superlivo_a {

// Lightweight snapshot types shared by the pipeline, D adapters and tests.
// Keep this header free of OpenCV/PCL/ROS dependencies.
struct FactorObservation {
  int feature_id{0};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  double weight{1.0};
  double variance{1.0};
  bool valid{false};
};

struct FactorDiagnostics {
  // -1 means that the stage did not run / was not measured. In particular,
  // an empty block vector after the min-constraints early return does not
  // prove that every feature lacked depth.
  int pose_ok{-1};
  int pose_clamped{-1};
  double pose_oldest{std::numeric_limits<double>::quiet_NaN()};
  double pose_newest{std::numeric_limits<double>::quiet_NaN()};
  double pose_history_gap_limit{std::numeric_limits<double>::quiet_NaN()};
  int tracked{-1};
  int constraint_count{-1};
  int detected{-1};
  int klt_rejected_fb{-1};
  int depth_valid{-1};
  int depth_local_map{-1};
  int depth_sweep{-1};
  int depth_recent_anchor{-1};
  int reprojection_candidates{-1};
  int reprojection_rejected_pixel{-1};
  int reprojection_blocks{-1};
  int gate_mode{-1};
  std::string gate_reason;
  double gate_weight{std::numeric_limits<double>::quiet_NaN()};
  double spread{std::numeric_limits<double>::quiet_NaN()};
  double rmse{std::numeric_limits<double>::quiet_NaN()};
  double bias_px{std::numeric_limits<double>::quiet_NaN()};
  double condition{std::numeric_limits<double>::quiet_NaN()};
  double degeneracy{std::numeric_limits<double>::quiet_NaN()};
  int degeneracy_valid{-1};
  int update_accepted{-1};
  double update_dx_rot{std::numeric_limits<double>::quiet_NaN()};
  double update_dx_pos{std::numeric_limits<double>::quiet_NaN()};
  // Optional ESKF-injection candidate evidence. NaN/-1 means not measured.
  double pose_stamp{std::numeric_limits<double>::quiet_NaN()};
  double image_exposure_stamp{std::numeric_limits<double>::quiet_NaN()};
  double dx_rot_rad{std::numeric_limits<double>::quiet_NaN()};
  double dx_pos_m{std::numeric_limits<double>::quiet_NaN()};
  double solved_dx_norm{std::numeric_limits<double>::quiet_NaN()};
  std::string update_rejection_reason;
  int navigation_apply_allowed{-1};
  int holdout_count{-1};
  double holdout_before_rmse{std::numeric_limits<double>::quiet_NaN()};
  double holdout_after_rmse{std::numeric_limits<double>::quiet_NaN()};
  int holdout_passed{-1};
  std::string holdout_reason;
  int geometric_holdout_count{-1};
  double geometric_holdout_before_rmse_px{std::numeric_limits<double>::quiet_NaN()};
  double geometric_holdout_after_rmse_px{std::numeric_limits<double>::quiet_NaN()};
  double geometric_holdout_improved_frac{std::numeric_limits<double>::quiet_NaN()};
  double geometric_holdout_median_gain_px{std::numeric_limits<double>::quiet_NaN()};
  // Stage 3 append-only diagnostics. NaN / -1 means not measured, never zero.
  int pose_source{-1};  // 0=posterior history, 1=IMU future interpolation
  int imu_lookup{-1};   // FuturePoseBuffer::Lookup when queried; -1=not queried
  double pose_newest_propagated{std::numeric_limits<double>::quiet_NaN()};
  double image_queue_wait_ms{std::numeric_limits<double>::quiet_NaN()};
  double image_process_ms{std::numeric_limits<double>::quiet_NaN()};
  int depth_missing{-1};
  int behind_camera{-1};
  int pixel_outlier_local_map{-1};
  int pixel_outlier_sweep{-1};
  int pixel_outlier_recent_anchor{-1};
  double H_norm{std::numeric_limits<double>::quiet_NaN()};
  double H_eig_min{std::numeric_limits<double>::quiet_NaN()};
  double H_eig_max{std::numeric_limits<double>::quiet_NaN()};
  int holdout_grid_cells{-1};
  int solve_grid_cells{-1};
  double holdout_grid_max_frac{std::numeric_limits<double>::quiet_NaN()};
  double holdout_grid_entropy{std::numeric_limits<double>::quiet_NaN()};
  double b_norm{std::numeric_limits<double>::quiet_NaN()};
  double predicted_dx_rot{std::numeric_limits<double>::quiet_NaN()};
  double predicted_dx_pos{std::numeric_limits<double>::quiet_NaN()};
  // R4-I2 append-only depth provenance. Counts are per processed image frame;
  // -1 means that source was not attempted/measured. Ages are A image-frame
  // ages, not LIO sequence numbers. LiDAR normal/covariance are not transported.
  int local_map_queries{-1};
  int sweep_queries{-1};
  int recent_lookups{-1};
  int candidates_local_map{-1};
  int candidates_sweep{-1};
  int consistency_rejected_local_map{-1};
  int consistency_rejected_sweep{-1};
  int recent_cache_miss{-1};
  int recent_stale{-1};
  int recent_out_of_depth{-1};
  int returned_blocks_local_map{-1};
  int returned_blocks_sweep{-1};
  int returned_blocks_recent_anchor{-1};
  int variance_samples_local_map{-1};
  int variance_samples_sweep{-1};
  int variance_samples_recent_anchor{-1};
  double variance_mean_local_map{std::numeric_limits<double>::quiet_NaN()};
  double variance_mean_sweep{std::numeric_limits<double>::quiet_NaN()};
  double variance_mean_recent_anchor{std::numeric_limits<double>::quiet_NaN()};
  double anchor_age_median_recent{std::numeric_limits<double>::quiet_NaN()};
  long depth_association_frame{-1};
  double anchor_frame_median_recent{std::numeric_limits<double>::quiet_NaN()};
  double anchor_exposure_stamp_median_recent{std::numeric_limits<double>::quiet_NaN()};
  double anchor_age_s_median_recent{std::numeric_limits<double>::quiet_NaN()};
  int lidar_normal_available{-1};
  int lidar_covariance_available{-1};
};

struct FactorSnapshot {
  /// Image header time and actual exposure time (the latter includes offset).
  double stamp{0.0};
  double exposure_stamp{0.0};
  uint64_t sequence{0};
  bool valid{false};
  double quality{0.0};
  /// Raw exposure-time LIO interpolation and the reprojection solve baseline.
  Eigen::Matrix4d T_wl_raw{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_wl{Eigen::Matrix4d::Identity()};
  /// Final limited visual target; equals T_wl when the update is rejected.
  /// This is candidate evidence and does not imply ESKF state was changed.
  Eigen::Matrix4d T_wl_corrected{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_lc{Eigen::Matrix4d::Identity()};
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  FactorDiagnostics diagnostics;
  std::vector<FactorObservation> observations;
};

}  // namespace superlivo_a
