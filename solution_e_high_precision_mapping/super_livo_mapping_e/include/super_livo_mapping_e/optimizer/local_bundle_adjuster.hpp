#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct BaReport {
  bool ok{false};
  std::string message;
  int iterations{0};
  int num_parameters{0};
  int num_residual_blocks{0};
  int lidar_residuals{0};
  int continuous_lidar_residuals{0};
  bool continuous_lidar_enabled{false};
  int visual_residuals{0};
  int visual_kf_observation_gate{0};
  int min_visual_kf_observations{0};
  int min_lidar_kf_observations{0};
  std::vector<KfId> coverage_fixed_lidar_kfs;
  int metric_depth_residuals{0};
  int imu_residuals{0};
  int photometric_residuals{0};
  int constant_blocks_excluded{0};
  double initial_cost{0.0};
  double final_cost{0.0};
  double final_gradient_norm{0.0};
  double solve_time_s{0.0};
  nlohmann::json imu_initialization = nlohmann::json::object();
  nlohmann::json imu_bias_linearization = nlohmann::json::object();
  nlohmann::json covariance = nlohmann::json::object();
  std::vector<double> iteration_cost;
  std::vector<FactorStats> factor_stats;
  nlohmann::json imu_intervals = nlohmann::json::array();
};

struct PhotometricObservation {
  KfId reference_kf{0};
  KfId target_kf{0};
  LandmarkId landmark_id{0};
  Vector2d reference_center{Vector2d::Zero()};
  std::array<double, 64> reference_gray{};
  cv::Mat target_image;
  bool train{true};
};

struct BaInput {
  std::vector<KeyFrameState> states;
  std::vector<VisualLandmark> landmarks;
  std::vector<LidarObservation> lidar_observations;
  std::vector<ImuSample> imu_samples;
  std::vector<PhotometricObservation> photometric_observations;
  // Optional initial trajectory prior. Empty by default; never synthesize a
  // high-confidence LIO measurement from the same observations.
  bool add_weak_pose_prior{false};
  double pose_prior_translation_sigma{1.0};
  double pose_prior_rotation_sigma{0.1};
};

class LocalBundleAdjuster {
 public:
  BaReport optimize(const MappingConfig& config, const Calibration& calibration,
                    BaInput* input) const;
};

// Writes initial/optimized trajectories and numeric diagnostics in a run dir.
bool writeBaOutputs(const std::string& output_dir, const BaInput& initial,
                    const BaInput& optimized, const BaReport& report,
                    const Calibration& calibration, std::string* error = nullptr);

}  // namespace super_livo_mapping_e
