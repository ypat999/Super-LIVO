#include "super_livo_mapping_e/calibration/calibration_refiner.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <unordered_map>

#include <ceres/ceres.h>
#include <Eigen/Eigenvalues>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/factors/extrinsic_calibration_factor.hpp"

namespace super_livo_mapping_e {
namespace {

using Vector6d = Eigen::Matrix<double, 6, 1>;

Vector6d poseStep(const Pose3d& initial, const Pose3d& final) {
  Vector6d step;
  step.head<3>() = logSO3(final.linear() * initial.linear().transpose());
  step.tail<3>() = final.translation() - initial.translation();
  return step;
}

Pose3d applyStep(const Pose3d& T, const Vector6d& step) {
  // Same world-left rotation/translation chart as poseStep.
  return makePose(expSO3(step.head<3>()) * T.linear(),
                  T.translation() + step.tail<3>());
}

void parameters(const Pose3d& T, double* p) {
  const Eigen::Quaterniond q(T.linear());
  p[0] = q.w(); p[1] = q.x(); p[2] = q.y(); p[3] = q.z();
  p[4] = T.translation().x(); p[5] = T.translation().y(); p[6] = T.translation().z();
}

Pose3d fromParameters(const double* p) {
  return makePose(Eigen::Quaterniond(p[0], p[1], p[2], p[3]).normalized().toRotationMatrix(),
                  Vector3d(p[4], p[5], p[6]));
}

double trainingReprojectionRmse(const BaInput& input, const Calibration& cal) {
  std::unordered_map<KfId, const KeyFrameState*> states;
  for (const auto& s : input.states) states[s.id] = &s;
  double sum = 0.0;
  int count = 0;
  for (const auto& lm : input.landmarks) {
    for (const auto& o : lm.observations) {
      if (!o.train || o.held_out_frame) continue;
      const auto it = states.find(o.kf);
      if (it == states.end()) continue;
      const Vector3d p_c = (it->second->T_wi * cal.T_ic).inverse() * lm.p_w;
      bool valid = false;
      const Vector2d uv = cal.camera.project(p_c, &valid);
      if (!valid) continue;
      const double e2 = (uv - o.uv).squaredNorm();
      if (std::isfinite(e2)) { sum += e2; ++count; }
    }
  }
  return count ? std::sqrt(sum / count) : 0.0;
}

}  // namespace

CalibrationRefinementReport refineCalibration(
    const MappingConfig& config, const Calibration& calibration,
    const BaInput& input) {
  CalibrationRefinementReport r;
  r.T_ic_initial = r.T_ic_final = calibration.T_ic;
  r.T_il_initial = r.T_il_final = calibration.T_il;
  r.image_time_initial_s = r.image_time_final_s = config.time.image_offset_s;
  const int camera_mode = config.optimization.refine_camera_imu_extrinsic;
  const int lidar_mode = config.optimization.refine_lidar_imu_extrinsic;
  const int image_time = config.optimization.refine_image_time;
  const int lidar_time = config.optimization.refine_lidar_time;
  const int enabled = camera_mode + lidar_mode + image_time + lidar_time;
  if (enabled == 0) {
    r.reason = "All calibration degrees of freedom fixed by configuration";
    return r;
  }
  r.attempted = true;
  if (enabled > 1) {
    r.reason = "Combined calibration refinement requires separate observability evidence; kept fixed";
    return r;
  }
  if (image_time || lidar_time) {
    r.mode = image_time ? "image_time" : "lidar_time";
    r.reason = "Time refinement requires continuous timestamp interpolation and independent holdout; not activated in this fixed-keyframe report";
    return r;
  }
  r.mode = camera_mode ? "T_ic" : "T_il";
  std::unordered_map<KfId, const KeyFrameState*> states;
  for (const auto& s : input.states) states[s.id] = &s;
  std::unordered_map<LandmarkId, const VisualLandmark*> landmarks;
  for (const auto& lm : input.landmarks) landmarks[lm.id] = &lm;

  const Pose3d& initial = camera_mode ? calibration.T_ic : calibration.T_il;
  double x[7];
  parameters(initial, x);
  ceres::Problem problem;
  problem.AddParameterBlock(x, 7, new WorldPoseParameterization());
  int residuals = 0;
  if (camera_mode) {
    if (!calibration.camera.valid()) {
      r.reason = "Camera intrinsics invalid; kept fixed";
      return r;
    }
    for (const auto& lm : input.landmarks) {
      if (!lm.valid) continue;
      for (const auto& o : lm.observations) {
        if (!o.train || o.held_out_frame) continue;
        const auto it = states.find(o.kf);
        if (it == states.end()) continue;
        problem.AddResidualBlock(CameraExtrinsicReprojectionFactor::Create(
            it->second->T_wi, lm.p_w, o.uv, calibration.camera,
            config.optimization.reprojection_sigma_px),
            new ceres::HuberLoss(config.optimization.huber_reprojection_px), x);
        ++residuals;
      }
    }
  } else {
    for (const auto& o : input.lidar_observations) {
      if (!o.train || o.has_reference_motion || !o.p_l.allFinite()) continue;
      const auto it = states.find(o.kf);
      if (it == states.end()) continue;
      const double sigma_m =
          std::max(1e-3, o.sigma * std::sqrt(std::max(o.weight, 1e-6)));
      // Residuals are normalized by sigma_m; convert the metric Huber
      // threshold into normalized-residual units.
      problem.AddResidualBlock(LidarExtrinsicPlaneFactor::Create(
          it->second->T_wi, o.p_l, o.plane_normal, o.plane_point, sigma_m),
          new ceres::HuberLoss(config.optimization.huber_lidar_sigma / sigma_m), x);
      ++residuals;
    }
  }
  r.training_residuals = residuals;
  if (residuals < (camera_mode ? 30 : 60)) {
    r.reason = "Insufficient independent calibration residuals; kept fixed";
    return r;
  }
  double initial_cost = 0.0, final_cost = 0.0;
  ceres::Problem::EvaluateOptions eval;
  eval.apply_loss_function = true;
  problem.Evaluate(eval, &initial_cost, nullptr, nullptr, nullptr);
  r.initial_cost = initial_cost;
  ceres::Solver::Options options;
  options.max_num_iterations = std::max(20, config.optimization.max_iterations);
  options.linear_solver_type = ceres::DENSE_QR;
  options.num_threads = 1;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  r.numerical_solve_ok = summary.termination_type == ceres::CONVERGENCE ||
                         summary.termination_type == ceres::USER_SUCCESS;
  final_cost = summary.final_cost;
  r.final_cost = final_cost;

  // Numerical 6x6 information in the same local chart as poseStep:
  // [rotation xyz, translation xyz]. Each cost has one 7-parameter block.
  std::vector<ceres::ResidualBlockId> ids;
  problem.GetResidualBlocks(&ids);
  std::vector<ceres::CostFunction*> costs;
  for (auto id : ids) {
    const ceres::CostFunction* cost = problem.GetCostFunctionForResidualBlock(id);
    if (cost) costs.push_back(const_cast<ceres::CostFunction*>(cost));
  }
  const int residual_dim = camera_mode ? 2 : 1;
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(residuals * residual_dim, 6);
  const double h = 1e-5;
  for (int axis = 0; axis < 6; ++axis) {
    Vector6d d = Vector6d::Zero();
    d[axis] = h;
    double rp[7], rm[7];
    parameters(applyStep(initial, d), rp);
    d[axis] = -h;
    parameters(applyStep(initial, d), rm);
    int row = 0;
    for (auto* cost : costs) {
      std::vector<double> plus(residual_dim), minus(residual_dim);
      double* pp[1] = {rp};
      double* pm[1] = {rm};
      if (!cost->Evaluate(pp, plus.data(), nullptr) ||
          !cost->Evaluate(pm, minus.data(), nullptr)) {
        row += residual_dim;
        continue;
      }
      for (int k = 0; k < residual_dim; ++k)
        J(row + k, axis) = (plus[k] - minus[k]) / (2 * h);
      row += residual_dim;
    }
  }
  const Eigen::Matrix<double, 6, 6> H = J.transpose() * J;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(H);
  if (es.info() == Eigen::Success) {
    const double lo = es.eigenvalues().minCoeff();
    const double hi = es.eigenvalues().maxCoeff();
    r.min_hessian_eigenvalue = lo;
    r.max_hessian_eigenvalue = hi;
    r.condition_number = lo > 1e-12 ? hi / lo : std::numeric_limits<double>::infinity();
    for (int i = 0; i < 6; ++i) {
      nlohmann::json row = nlohmann::json::array();
      for (int k = 0; k < 6; ++k)
        row.push_back(H(i, k) / std::sqrt(std::max(H(i, i) * H(k, k), 1e-30)));
      r.correlation.push_back(std::move(row));
    }
  }
  const Pose3d final_pose = fromParameters(x);
  const Vector6d step = poseStep(initial, final_pose);
  r.rotation_step_norm_rad = step.head<3>().norm();
  r.translation_step_norm_m = step.tail<3>().norm();
  if (camera_mode) r.T_ic_final = final_pose;
  else r.T_il_final = final_pose;

  Calibration final_cal = calibration;
  if (camera_mode) final_cal.T_ic = final_pose;
  else {
    final_cal.T_il = final_pose;
    final_cal.updateDerived();
  }
  r.training_initial_rmse_px = trainingReprojectionRmse(input, calibration);
  r.training_final_rmse_px = trainingReprojectionRmse(input, final_cal);
  r.holdout_observations = 0;  // Timestamped holdouts need dense trajectory; see reason.

  const bool observable = r.min_hessian_eigenvalue > 1e-8 &&
                          std::isfinite(r.condition_number) && r.condition_number < 1e10;
  const bool bounded = r.rotation_step_norm_rad < 0.05 &&
                       r.translation_step_norm_m < 0.10;
  if (!r.numerical_solve_ok) {
    r.reason = "Numerical extrinsic solve did not converge; kept fixed";
  } else if (!observable) {
    r.reason = "Weak/ill-conditioned extrinsic information; result diagnostic only and not adopted";
  } else if (!bounded) {
    r.reason = "Extrinsic step exceeded conservative bounds; result diagnostic only and not adopted";
  } else {
    r.allowed = false;
    r.reason = "Local information and step gates passed, but timestamped independent "
               "holdout is NOT_EVALUATED_REQUIRES_DENSE_TRAJECTORY; diagnostic only, no write-back";
  }
  return r;
}

bool writeCalibrationReport(const std::string& path,
                            const CalibrationRefinementReport& r) {
  nlohmann::json j;
  j["attempted"] = r.attempted;
  j["allowed"] = r.allowed;
  j["numerical_solve_ok"] = r.numerical_solve_ok;
  j["adopted_for_future_reconstruction"] = false;
  j["mode"] = r.mode;
  j["reason"] = r.reason;
  j["image_time_initial_s"] = r.image_time_initial_s;
  j["image_time_final_s"] = r.image_time_final_s;
  j["training_residuals"] = r.training_residuals;
  j["training_initial_rmse_px"] = r.training_initial_rmse_px;
  j["training_final_rmse_px"] = r.training_final_rmse_px;
  j["timestamped_holdout_observations"] = 0;
  j["independent_holdout_status"] = "NOT_EVALUATED_REQUIRES_DENSE_TRAJECTORY";
  j["initial_cost"] = r.initial_cost;
  j["final_cost"] = r.final_cost;
  j["hessian_min_eigenvalue"] = r.min_hessian_eigenvalue;
  j["hessian_max_eigenvalue"] = r.max_hessian_eigenvalue;
  j["condition_number"] = r.condition_number;
  j["rotation_step_norm_rad"] = r.rotation_step_norm_rad;
  j["translation_step_norm_m"] = r.translation_step_norm_m;
  j["correlation"] = r.correlation;
  const auto pose = [](const Pose3d& T) {
    nlohmann::json rotation = nlohmann::json::array();
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) rotation.push_back(T.linear()(row, col));
    return nlohmann::json{{"translation", std::vector<double>{
                               T.translation().x(), T.translation().y(), T.translation().z()}},
                          {"rotation_row_major", rotation}};
  };
  j["T_ic_initial"] = pose(r.T_ic_initial);
  j["T_ic_final"] = pose(r.T_ic_final);
  j["T_il_initial"] = pose(r.T_il_initial);
  j["T_il_final"] = pose(r.T_il_final);
  std::ofstream out(path);
  if (!out) return false;
  out << j.dump(2) << '\n';
  return true;
}

}  // namespace super_livo_mapping_e
