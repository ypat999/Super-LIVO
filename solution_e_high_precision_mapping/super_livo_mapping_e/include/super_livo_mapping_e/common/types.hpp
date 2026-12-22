#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace super_livo_mapping_e {

using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Pose3d = Eigen::Isometry3d;
using Timestamp = double;
using KfId = std::int64_t;
using LandmarkId = std::int64_t;

constexpr KfId kInvalidId = -1;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct ImuSample {
  Timestamp stamp{0.0};       // unified sensor time, seconds
  Timestamp raw_stamp{0.0};   // original header time, seconds
  Vector3d gyro{Vector3d::Zero()};
  Vector3d acc{Vector3d::Zero()};
  std::uint64_t bag_index{0};
};

struct LidarPoint {
  Vector3d p_l{Vector3d::Zero()};  // original point in LiDAR frame, metres
  Timestamp stamp{0.0};             // unified actual point measurement time
  double offset_time{0.0};          // original offset from scan header, seconds
  float intensity{0.0F};
  std::uint16_t ring{0};
  std::uint32_t point_index{0};     // original order in the scan message
};

struct RawScan {
  std::uint64_t scan_id{0};
  std::uint64_t bag_index{0};
  Timestamp header_stamp{0.0};      // unified header time
  Timestamp raw_header_stamp{0.0};
  std::uint64_t timebase{0};
  std::int64_t clock_domain{0};
  std::string calibration_id{"unknown"};
  std::vector<LidarPoint> points;
};

struct CameraFrame {
  std::uint64_t frame_id{0};
  std::uint64_t bag_index{0};
  Timestamp stamp{0.0};             // configured exposure measurement time
  Timestamp raw_header_stamp{0.0};
  double exposure_s{0.0};
  bool exposure_known{false};
  std::string encoding;
  int width{0};
  int height{0};
  // False only for image-only pre/post context added around a requested
  // reconstruction window. Such images may be used by the fill color pass,
  // but not by the primary pass.
  bool in_requested_time_window{true};
  // Optional loaded pixels. Metadata-only reads leave this empty.
  cv::Mat image;
};

struct Dataset {
  std::string bag_path;
  std::string clock_summary{"unknown"};
  std::vector<RawScan> scans;
  std::vector<ImuSample> imu;
  std::vector<CameraFrame> cameras;
};

struct KeyFrameState {
  KfId id{0};
  Timestamp stamp{0.0};
  Pose3d T_wi{Pose3d::Identity()};
  Vector3d v{Vector3d::Zero()};
  Vector3d bg{Vector3d::Zero()};
  Vector3d ba{Vector3d::Zero()};
  bool fixed{false};
  bool valid{true};
};

struct VisualObservation {
  KfId kf{0};
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  bool train{true};
  double weight{1.0};
  // Actual camera measurement time. When has_stamp is false, evaluators use
  // the pose of the keyframe identified by kf.
  Timestamp stamp{0.0};
  bool has_stamp{false};
  // True for a non-BA image frame whose observation was excluded from both
  // triangulation and optimization. KLT propagation may still have used the
  // intervening image sequence; this is not an independent dataset split.
  bool held_out_frame{false};
  int track_age{0};
};

struct VisualLandmark {
  LandmarkId id{0};
  Vector3d p_w{Vector3d::Zero()};
  bool optimize_position{true};
  // False for ill-conditioned triangulations retained for diagnostics and
  // holdout evaluation but excluded from visual/photometric factors.
  bool participate_in_ba{true};
  double depth_sigma_1px_m{std::numeric_limits<double>::quiet_NaN()};
  double triangulation_baseline_m{std::numeric_limits<double>::quiet_NaN()};
  double triangulation_angle_deg{std::numeric_limits<double>::quiet_NaN()};
  bool valid{true};
  // Optional metric depth support from the full LiDAR cloud, expressed in a
  // reference camera frame. This constrains depth only, not pixel coordinates.
  bool has_metric_depth_prior{false};
  KfId metric_depth_kf{kInvalidId};
  double metric_depth_m{0.0};
  double metric_depth_sigma_m{1.0};
  std::vector<VisualObservation> observations;
};

struct PlaneLandmark {
  LandmarkId id{0};
  // n_w . p_w + d_w = 0, ||n_w|| = 1.
  Vector3d normal{Vector3d::UnitZ()};
  double d{0.0};
  Matrix3d covariance{Matrix3d::Identity() * 1e-4};
  double support_scale{0.2};
  int observation_count{0};
  std::vector<std::uint64_t> source_scan_ids;
  bool fixed{true};
  bool valid{true};
};

struct LidarObservation {
  KfId kf{0};
  std::uint64_t scan_id{0};
  std::uint32_t point_index{0};
  double point_stamp{0.0};
  Vector3d p_l{Vector3d::Zero()};
  // LiDAR point transformed into the keyframe IMU frame using the frozen
  // initial intra-scan motion. Empty/Zero + flag false means use T_il*p_l.
  Vector3d p_i_reference{Vector3d::Zero()};
  bool has_reference_motion{false};
  LandmarkId plane_id{kInvalidId};
  // Fixed reference plane linearized at association time: n_w . (p_w-q_w)=0.
  Vector3d plane_normal{Vector3d::UnitZ()};
  Vector3d plane_point{Vector3d::Zero()};
  double sigma{0.02};
  double weight{1.0};
  bool train{true};
};

struct LoopConstraint {
  KfId from{0};
  KfId to{0};
  Pose3d T_from_to{Pose3d::Identity()};
  Matrix3d rotation_information{Matrix3d::Identity() * 100.0};
  Matrix3d translation_information{Matrix3d::Identity() * 100.0};
  double fitness{0.0};
  bool geometrically_verified{false};
};

struct FactorStats {
  std::string name;
  std::uint64_t attempted{0};
  std::uint64_t accepted{0};
  std::uint64_t rejected{0};
  double initial_cost{0.0};
  double final_cost{0.0};
};

struct PcdValidation {
  std::string path;
  std::uint64_t declared_points{0};
  std::uint64_t read_points{0};
  std::uint64_t finite_xyz{0};
  std::uint64_t colored_points{0};
  std::uint64_t source_points{0};
  bool has_scan_id{false};
  bool has_point_id{false};
  bool has_timestamp{false};
  bool ok{false};
  std::string error;
};

}  // namespace super_livo_mapping_e
