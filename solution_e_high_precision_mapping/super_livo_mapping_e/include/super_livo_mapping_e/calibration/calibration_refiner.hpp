#pragma once

#include <string>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"

namespace super_livo_mapping_e {

struct CalibrationRefinementReport {
  bool attempted{false};
  bool allowed{false};
  bool numerical_solve_ok{false};
  bool adopted_for_future_reconstruction{false};
  std::string mode{"fixed"};
  std::string reason;
  Pose3d T_ic_initial{Pose3d::Identity()};
  Pose3d T_ic_final{Pose3d::Identity()};
  Pose3d T_il_initial{Pose3d::Identity()};
  Pose3d T_il_final{Pose3d::Identity()};
  double image_time_initial_s{0.0};
  double image_time_final_s{0.0};
  int training_residuals{0};
  int holdout_observations{0};  // Always zero until dense-trajectory evaluation is wired.
  double initial_cost{0.0};
  double final_cost{0.0};
  double min_hessian_eigenvalue{0.0};
  double max_hessian_eigenvalue{0.0};
  double condition_number{0.0};
  double rotation_step_norm_rad{0.0};
  double translation_step_norm_m{0.0};
  double training_initial_rmse_px{0.0};
  double training_final_rmse_px{0.0};
  nlohmann::json correlation = nlohmann::json::array();
};

// Single-block, fixed-pose numerical calibration refinement. Held-out visual
// observations are never used by Ceres. `allowed` additionally requires
// observability, bounded steps and non-worsening holdout reprojection.
// Image/LiDAR time and combined modes remain explicitly unsupported here.
CalibrationRefinementReport refineCalibration(
    const MappingConfig& config, const Calibration& calibration,
    const BaInput& optimized_input);

bool writeCalibrationReport(const std::string& path,
                            const CalibrationRefinementReport& report);

}  // namespace super_livo_mapping_e
