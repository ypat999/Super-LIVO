#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct CameraModel {
  int width{0};
  int height{0};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  // OpenCV order: k1,k2,p1,p2[,k3]. Real bag images are remapped once before
  // tracking/coloring; projection remains an ideal pinhole model afterwards.
  std::vector<double> distortion;
  bool images_undistorted{false};
  bool intrinsics_known{false};

  bool valid() const;
  Vector2d project(const Vector3d& p_c, bool* valid = nullptr) const;
  Vector3d unproject(const Vector2d& uv) const;
  cv::Mat undistortMap1() const;
  cv::Mat undistortMap2() const;
};

struct Calibration {
  std::string id{"unknown"};
  // T_il maps LiDAR points into IMU; T_cl maps LiDAR points into camera.
  Pose3d T_il{Pose3d::Identity()};
  Pose3d T_cl{Pose3d::Identity()};
  // Derived: T_ic = T_il * T_cl.inverse(), maps camera into IMU.
  Pose3d T_ic{Pose3d::Identity()};
  CameraModel camera;

  void updateDerived();
  Pose3d T_li() const { return T_il.inverse(); }
  Pose3d T_lc() const { return T_cl.inverse(); }
};

struct TimeConfig {
  // Unified sensor time = raw header + each configured offset.
  double lidar_offset_s{0.0};
  double imu_offset_s{0.0};
  // Multiplier from bag linear_acceleration units to m/s^2. Default 1 preserves
  // standard sensor_msgs/Imu semantics; datasets recorded in g must set 9.8066.
  // This is deliberately explicit rather than auto-detected from magnitude.
  double imu_acc_scale{1.0};
  // FL2 semantics: image measurement time = raw header + image_offset_s.
  double image_offset_s{0.0};
  // If true and exposure duration is known, replace header/start-stamp reference
  // by exposure midpoint. Otherwise image_offset_s is used as the complete correction.
  bool use_exposure_midpoint{false};
  double default_exposure_s{0.0};
  bool exposure_known{false};
  // Header stamp is the first point for the supported Livox driver.
  bool lidar_header_is_first_point{true};
  // Some PointCloud2 drivers store absolute per-point timestamps.
  bool point_time_is_absolute{false};
  double max_imu_gap_s{0.05};
};

struct TopicConfig {
  std::string lidar{"/livox/lidar"};
  std::string imu{"/livox/imu"};
  std::string camera{"/left_camera/image"};
  std::string lidar_type{"livox_custom"};  // livox_custom | pointcloud2 | auto
};

struct OptimizationConfig {
  int max_iterations{30};
  int num_threads{1};
  // Huber threshold in meters for the raw LiDAR plane residual. Factors
  // normalize residuals by per-observation sigma, so the solver converts this
  // metric threshold with delta_norm = huber_lidar_sigma / sigma.
  double huber_lidar_sigma{0.05};
  double huber_reprojection_px{3.0};
  double huber_photometric{12.0};
  // Deprecated: this key was not used to construct plane residuals. Keep it
  // parseable for old configs, but never reinterpret its metric value as a
  // dimensionless weight scale.
  double lidar_sigma_m{0.02};
  // Multiplier for the range/distance-adaptive plane sigma. 1.0 preserves
  // the original association uncertainty; larger values downweight correlated
  // lidar residuals without discarding their observations.
  double lidar_sigma_scale{1.0};
  double reprojection_sigma_px{1.0};
  // Optional one-dimensional metric-depth priors attached to visual landmarks.
  // Disabled by default; the frozen replay CLI enables them explicitly.
  bool use_metric_depth_prior{false};
  // Experimental gate for ill-conditioned triangulations whose ray-depth
  // standard deviation under 1 px measurement noise exceeds this value.
  // Disabled by default after the Bright r22 experiment showed no pose or
  // holdout benefit. <=0 disables it; excluded landmarks remain in evaluation.
  double max_landmark_depth_sigma_m{0.0};
  double imu_gyro_noise{0.01};
  double imu_acc_noise{0.1};
  double imu_gyro_bias_noise{1e-4};
  double imu_acc_bias_noise{1e-3};
  double max_keyframe_interval_s{1.0};
  double keyframe_distance_m{0.2};
  double keyframe_rotation_deg{5.0};
  int window_keyframes{15};
  int plane_min_points{12};
  // KNN support size when plane_neighborhood_voxels>0. In the historical
  // query-voxel mode it is unused and retained for config compatibility.
  int plane_neighbors{20};
  // Half-width in voxels of the reference neighborhood: 0 = query voxel only
  // (historical behavior), 1 = 3x3x3, etc. This is a computational neighborhood
  // for plane fitting, never a delivery point-cloud downsampling operation.
  int plane_neighborhood_voxels{0};
  // Minimum source-point range for plane association. Kept separate from the
  // reconstruction/PCD range so historical BA behavior remains reproducible.
  double plane_min_range_m{0.5};
  // Experimental: exclude all reference points assigned to the query KF from
  // plane fitting. This tests same-KF correlated self-reference, not spatial
  // filtering or PCD downsampling.
  bool plane_exclude_same_kf_references{false};
  // Experimental diagnostic: preserve supplied LIO rotations and optimize only
  // world translations for non-fixed KFs. Disabled by default.
  bool lidar_translation_only{false};
  int lidar_point_stride{2};
  double plane_max_normal_sigma{0.1};
  double plane_max_distance_m{0.15};
  bool use_imu{true};
  bool use_lidar{true};
  bool use_visual{true};
  bool use_photometric{false};
  bool fix_first_pose{true};
  // EXPERIMENTAL: interpolate world-left keyframe corrections at each point
  // timestamp for LiDAR plane factors instead of rigidly assigning the point
  // to its nearest keyframe. Disabled by default for historical reproducibility.
  bool continuous_lidar_correction{false};
  // Optional gate: skip visual factors for a keyframe with fewer than this
  // many accepted training observations. Zero disables the gate. LiDAR/IMU
  // factors and trajectory/holdout reporting are unaffected.
  int min_visual_kf_observations{0};
  // Optional coverage gate for LiDAR-only pose updates: keyframes with fewer
  // than this many train observations remain at their initial pose. Zero
  // disables the gate. Constants/IMU/visual factors are not synthesized.
  int min_lidar_kf_observations{0};
  // Experimental weak world-left pose prior around the supplied initial KF.
  // 0 disables it. This is regularization toward external odometry, not a new
  // independent sensor and not evidence of origin-independent accuracy.
  double initial_pose_prior_sigma_m{0.0};
  // Experimental scan-level generalization split. -1 uses all scans for both
  // reference mapping and training. 0/1 restricts reference mapping and Ceres
  // training to scan_id%2==parity; other scans remain train=false evaluation
  // observations and never contribute planes or pose gradients.
  int lidar_train_scan_parity{-1};
  // Optional independent reference-map parity. -1 keeps the historical rule
  // (reference parity follows training parity); 0/1 selects only that parity
  // for map building without changing which queries produce training factors.
  int lidar_reference_scan_parity{-1};
  // With an extended scan context, only scans whose header lies between the
  // first and last optimized KF stamps produce training factors. Scans outside
  // that span still contribute reference-map points. Default false preserves
  // all-scan behavior.
  bool lidar_train_only_keyframe_span{false};
  // Hold every keyframe pose fixed, for example when using an externally
  // estimated trajectory and refining only landmarks/map points. This is
  // independent of fix_first_pose and defaults to the original BA behavior.
  bool fix_keyframe_poses{false};
  bool optimize_visual_landmarks{true};
  bool optimize_plane_landmarks{false};
  // Every calibration degree of freedom is closed by default.
  bool refine_camera_imu_extrinsic{false};
  bool refine_lidar_imu_extrinsic{false};
  bool refine_image_time{false};
  bool refine_lidar_time{false};
};

struct ReconstructionConfig {
  double max_range_m{120.0};
  double min_range_m{0.3};
  bool color{true};
  bool keep_duplicate_source_points{true};
  // Hard safety contract for this repository: all three remain disabled/zero.
  double rgb_voxel_size{0.0};
  double voxel_downsample{0.0};
  bool spatial_dedup{false};
  // best: highest view score; nearest: closest image/point timestamps;
  // medoid: multi-view medoid; medoid_conflict: preserve the best view unless
  // at least color_consensus_min_views disagree beyond the RGB distance gate.
  std::string color_selection{"medoid_conflict"};
  int color_max_views{12};
  int color_consensus_min_views{3};
  double color_conflict_distance_rgb{45.0};
  // Optional temporal candidate prefilter for long sequences. <=0 considers
  // every loaded image. It changes only color candidate selection, never the
  // source point set or geometry. No occlusion claim is implied.
  double color_candidate_time_window_s{0.0};
  // Optional second pass restricted to points still uncolored after the primary
  // pass. <=0 disables it. Existing primary RGB is never overwritten.
  double color_fill_candidate_time_window_s{0.0};
  double color_image_pre_context_s{0.0};
  double color_image_post_context_s{0.0};
  double color_max_depth_m{80.0};
  double color_incidence_min_cos{0.15};
  double color_depth_edge_px{2.0};
  // Experimental local-LiDAR visibility gate. Zero disables it. A candidate is
  // rejected only when its pixel has local depth support and z exceeds the
  // foreground buffer by more than this margin. It is not perfect occlusion
  // truth on moving/transparent objects.
  double color_occlusion_margin_m{0.0};
  double color_occlusion_local_window_s{0.25};
  bool color_occlusion_check{false};
  bool enable_surfel{false};
  bool enable_mesh{false};
};

struct MappingConfig {
  std::string profile{"defaults"};
  // Actual --config file passed to loadConfig, retained for run provenance.
  std::string source_path;
  // Full argv for this invocation, excluding no environment/secrets.
  std::vector<std::string> command_line;
  std::string calibration_yaml;
  std::string intrinsics_yaml;
  std::string extrinsic_yaml;
  // "first" is deterministic for multi-dataset calibration dumps. A dedicated
  // single-group YAML is preferred for all new experiments.
  std::string calibration_group{"first"};
  std::string extrinsic_format{"fl2_rcl_pcl"};
  // Set false only for inputs already rectified with this exact K/D model.
  bool undistort_images{true};
  TopicConfig topics;
  TimeConfig time;
  OptimizationConfig optimization;
  ReconstructionConfig reconstruction;
};

MappingConfig loadConfig(const std::string& path);
Calibration loadCalibration(const MappingConfig& config);
Calibration loadFl2Calibration(const std::string& path);
// Remaps every loaded image once using K/D and the same K after rectification.
// Returns the number of changed images. Throws if enabled with an invalid map.
std::size_t undistortDatasetImages(std::vector<CameraFrame>* cameras,
                                   Calibration* calibration, bool enabled);
void saveConfigSnapshot(const MappingConfig& config, const std::string& path);

}  // namespace super_livo_mapping_e
