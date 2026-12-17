#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <unordered_map>
#include <sys/stat.h>

#include <ceres/ceres.h>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/factors/continuous_lidar_plane_factor.hpp"
#include "super_livo_mapping_e/factors/imu_factor.hpp"
#include "super_livo_mapping_e/factors/lidar_plane_factor.hpp"
#include "super_livo_mapping_e/factors/metric_depth_factor.hpp"
#include "super_livo_mapping_e/factors/photometric_patch.hpp"
#include "super_livo_mapping_e/factors/reprojection_factor.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace super_livo_mapping_e {
namespace {

void ensureDir(const std::string& path) {
  if (path.empty()) return;
  ::mkdir(path.c_str(), 0755);
}

class IterationRecorder : public ceres::IterationCallback {
 public:
  explicit IterationRecorder(std::vector<double>* costs) : costs_(costs) {}
  ceres::CallbackReturnType operator()(const ceres::IterationSummary& summary) override {
    if (summary.cost >= 0.0 && std::isfinite(summary.cost)) costs_->push_back(summary.cost);
    return ceres::SOLVER_CONTINUE;
  }
 private:
  std::vector<double>* costs_;
};

struct PosePriorFactor {
  PosePriorFactor(const Pose3d& T_ref, double rot_sigma, double trans_sigma)
      : T_ref_(T_ref), ri_(1.0 / rot_sigma), ti_(1.0 / trans_sigma) {}
  template <typename T>
  bool operator()(const T* const pose, T* r) const {
    const T qw = pose[0], qx = pose[1], qy = pose[2], qz = pose[3];
    const Eigen::Quaterniond qref_d(T_ref_.linear());
    const T rw = T(qref_d.w()), rx = T(-qref_d.x()), ry = T(-qref_d.y()), rz = T(-qref_d.z());
    const T ew = qw * rw - qx * rx - qy * ry - qz * rz;
    const T ex = qw * rx + qx * rw + qy * rz - qz * ry;
    const T ey = qw * ry - qx * rz + qy * rw + qz * rx;
    const T ez = qw * rz + qx * ry - qy * rx + qz * rw;
    (void)ew;
    r[0] = T(ri_) * T(2) * ex;
    r[1] = T(ri_) * T(2) * ey;
    r[2] = T(ri_) * T(2) * ez;
    r[3] = T(ti_) * (pose[4] - T(T_ref_.translation().x()));
    r[4] = T(ti_) * (pose[5] - T(T_ref_.translation().y()));
    r[5] = T(ti_) * (pose[6] - T(T_ref_.translation().z()));
    return true;
  }
  static ceres::CostFunction* Create(const Pose3d& T, double rs, double ts) {
    return new ceres::AutoDiffCostFunction<PosePriorFactor, 6, 7>(
        new PosePriorFactor(T, rs, ts));
  }
  Pose3d T_ref_;
  double ri_, ti_;
};

}  // namespace

BaReport LocalBundleAdjuster::optimize(const MappingConfig& config,
                                       const Calibration& calibration,
                                       BaInput* input) const {
  BaReport report;
  if (input == nullptr || input->states.size() < 2) {
    report.message = "At least two keyframe states are required";
    return report;
  }
  if (config.optimization.lidar_translation_only &&
      (config.optimization.use_imu || config.optimization.use_visual ||
       config.optimization.use_photometric || config.optimization.use_metric_depth_prior)) {
    report.message =
        "lidar_translation_only is a pure geometric experiment and cannot be "
        "combined with IMU/visual/photometric/metric-depth factors";
    return report;
  }
  if (!calibration.camera.valid() && config.optimization.use_visual) {
    // LiDAR-only optimization remains valid; visual factors are simply omitted.
    report.message = "Camera intrinsics unavailable; visual factors disabled for this run. ";
  }
  const auto started = std::chrono::steady_clock::now();
  ceres::Problem::Options problem_options;
  problem_options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  problem_options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem(problem_options);

  std::map<KfId, int> lidar_train_by_kf;
  if (config.optimization.min_lidar_kf_observations > 0) {
    for (const auto& obs : input->lidar_observations) {
      if (obs.train) ++lidar_train_by_kf[obs.kf];
    }
  }
  std::vector<std::array<double, 7>> pose_params(input->states.size());
  std::vector<WorldPoseParameterization*> pose_params_impl;
  bool all_poses_constant = config.optimization.fix_keyframe_poses;
  std::vector<KfId> coverage_fixed_kfs;
  for (std::size_t k = 0; k < input->states.size(); ++k) {
    poseToParameters(input->states[k].T_wi, pose_params[k].data());
    ceres::LocalParameterization* parameterization =
        config.optimization.lidar_translation_only
            ? static_cast<ceres::LocalParameterization*>(new TranslationOnlyPoseParameterization())
            : static_cast<ceres::LocalParameterization*>(new WorldPoseParameterization());
    if (auto* world = dynamic_cast<WorldPoseParameterization*>(parameterization))
      pose_params_impl.push_back(world);
    problem.AddParameterBlock(pose_params[k].data(), 7, parameterization);
    const bool low_lidar_coverage =
        config.optimization.min_lidar_kf_observations > 0 &&
        lidar_train_by_kf[input->states[k].id] < config.optimization.min_lidar_kf_observations;
    if (low_lidar_coverage) coverage_fixed_kfs.push_back(input->states[k].id);
    if (config.optimization.fix_keyframe_poses || input->states[k].fixed || low_lidar_coverage ||
        (config.optimization.fix_first_pose && k == 0)) {
      problem.SetParameterBlockConstant(pose_params[k].data());
    } else {
      all_poses_constant = false;
    }
  }
  report.coverage_fixed_lidar_kfs = coverage_fixed_kfs;
  report.min_lidar_kf_observations = config.optimization.min_lidar_kf_observations;

  std::map<LandmarkId, std::array<double, 3>> lm_params;
  for (const auto& lm : input->landmarks) {
    if (!lm.valid || !lm.participate_in_ba) continue;
    auto& p = lm_params[lm.id];
    p = {lm.p_w.x(), lm.p_w.y(), lm.p_w.z()};
    problem.AddParameterBlock(p.data(), 3);
    if (!config.optimization.optimize_visual_landmarks || !lm.optimize_position) {
      problem.SetParameterBlockConstant(p.data());
    }
  }

  std::map<KfId, int> state_index;
  for (std::size_t k = 0; k < input->states.size(); ++k) state_index[input->states[k].id] = static_cast<int>(k);

  std::vector<std::array<double, 3>> velocities(input->states.size());
  std::vector<std::array<double, 3>> bias_g(input->states.size());
  std::vector<std::array<double, 3>> bias_a(input->states.size());
  for (std::size_t k = 0; k < input->states.size(); ++k) {
    for (int j = 0; j < 3; ++j) {
      velocities[k][j] = input->states[k].v[j];
      bias_g[k][j] = input->states[k].bg[j];
      bias_a[k][j] = input->states[k].ba[j];
    }
    problem.AddParameterBlock(velocities[k].data(), 3);
    problem.AddParameterBlock(bias_g[k].data(), 3);
    problem.AddParameterBlock(bias_a[k].data(), 3);
    if (k == 0) {
      problem.SetParameterBlockConstant(velocities[k].data());
      problem.SetParameterBlockConstant(bias_g[k].data());
      problem.SetParameterBlockConstant(bias_a[k].data());
    }
  }

  ceres::HuberLoss visual_loss(config.optimization.huber_reprojection_px);
  ceres::HuberLoss metric_depth_loss(2.0);
  // LidarPlaneFactor residuals are already normalized by the per-observation
  // sigma, whereas huber_lidar_sigma is a metric plane-residual threshold.
  // Convert it into normalized-residual units per observation; applying the
  // metric value directly would threshold at ~1 mm and turn every LiDAR factor
  // into a heavily down-weighted linear loss.
  std::vector<std::unique_ptr<ceres::HuberLoss>> lidar_losses;
  lidar_losses.reserve(input->lidar_observations.size());
  std::vector<std::unique_ptr<ceres::CostFunction>> owned_costs;
  int lidar_count = 0, continuous_lidar_count = 0;
  int visual_count = 0, visual_kf_observation_gate = 0;
  std::map<KfId, int> visual_train_by_kf;
  if (config.optimization.min_visual_kf_observations > 0) {
    for (const auto& lm : input->landmarks) {
      if (!lm.valid || !lm.participate_in_ba) continue;
      for (const auto& obs : lm.observations) {
        if (obs.train && obs.weight > 0.0) ++visual_train_by_kf[obs.kf];
      }
    }
  }
  int metric_depth_count = 0, imu_count = 0;

  if (config.optimization.use_imu && !input->imu_samples.empty()) {
    PreintParams preint_params(config);
    report.imu_initialization["source"] =
        "first 0.5 s mean (specific force - initial ba) + initial attitude; fixed 9.81 magnitude";
    report.imu_initialization["velocity_source"] =
        "finite differences of supplied keyframe translations before optimization; first v fixed at supplied value";
    report.imu_initialization["bias_source"] =
        "supplied keyframe bg/ba; first-frame biases fixed";
    report.imu_initialization["first_velocity_m_s"] = {
        input->states.front().v.x(), input->states.front().v.y(), input->states.front().v.z()};
    Vector3d gravity_w(0, 0, -9.81);
    // Estimate the gravity direction from the first 0.5 s of specific force
    // and the initial attitude. The magnitude stays fixed to standard gravity.
    Vector3d mean_f_body = Vector3d::Zero();
    Vector3d mean_gyro = Vector3d::Zero();
    double acc_var_sum = 0.0;
    double gyro_var_sum = 0.0;
    int acc_count = 0;
    const double gravity_window_end = input->states.front().stamp + 0.5;
    for (const auto& imu : input->imu_samples) {
      if (imu.stamp >= input->states.front().stamp && imu.stamp <= gravity_window_end) {
        mean_f_body += imu.acc - input->states.front().ba;
        mean_gyro += imu.gyro - input->states.front().bg;
        ++acc_count;
      }
    }
    bool gravity_static_gate = false;
    if (acc_count >= 10) {
      mean_f_body /= static_cast<double>(acc_count);
      mean_gyro /= static_cast<double>(acc_count);
      for (const auto& imu : input->imu_samples) {
        if (imu.stamp >= input->states.front().stamp && imu.stamp <= gravity_window_end) {
          acc_var_sum += (imu.acc - input->states.front().ba - mean_f_body).squaredNorm();
          gyro_var_sum += (imu.gyro - input->states.front().bg - mean_gyro).squaredNorm();
        }
      }
      const double acc_std = std::sqrt(acc_var_sum / acc_count);
      const double gyro_std = std::sqrt(gyro_var_sum / acc_count);
      gravity_static_gate = acc_std < 0.25 && gyro_std < 0.03 &&
                            std::abs(mean_f_body.norm() - 9.81) < 0.5;
      report.imu_initialization["gravity_window_acc_std_m_s2"] = acc_std;
      report.imu_initialization["gravity_window_gyro_std_rad_s"] = gyro_std;
      report.imu_initialization["gravity_static_gate"] = gravity_static_gate;
    }
    if (gravity_static_gate) {
      const Vector3d f_w = input->states.front().T_wi.linear() * mean_f_body;
      if (f_w.norm() > 1.0) gravity_w = -9.81 * f_w.normalized();
    }
    report.imu_initialization["gravity_w_m_s2"] = {
        gravity_w.x(), gravity_w.y(), gravity_w.z()};
    report.imu_initialization["gravity_sample_count"] = acc_count;
    report.imu_initialization["gravity_estimated_from_specific_force"] = gravity_static_gate;
    report.imu_initialization["gravity_fallback"] = gravity_static_gate
        ? std::string()
        : std::string("non-static or insufficient initial window; using world (0,0,-9.81) rather than averaging motion acceleration");
    report.message += "imu_gravity_w=" + std::to_string(gravity_w.x()) + "," +
                      std::to_string(gravity_w.y()) + "," + std::to_string(gravity_w.z()) + "; ";
    for (std::size_t k = 1; k < input->states.size(); ++k) {
      auto preint = std::make_shared<Preintegration>(
          preint_params, input->states[k - 1].bg, input->states[k - 1].ba);
      const bool integrated = preint->integrateRange(
          input->imu_samples, input->states[k - 1].stamp, input->states[k].stamp);
      nlohmann::json interval;
      interval["from_kf"] = input->states[k - 1].id;
      interval["to_kf"] = input->states[k].id;
      interval["start_s"] = input->states[k - 1].stamp;
      interval["end_s"] = input->states[k].stamp;
      interval["ok"] = integrated;
      interval["status"] = static_cast<int>(preint->status());
      interval["error"] = preint->error();
      interval["duration_s"] = preint->duration();
      report.imu_intervals.push_back(std::move(interval));
      if (!integrated) continue;
      auto* cost = ImuFactor::Create(preint, gravity_w, true);
      problem.AddResidualBlock(cost, nullptr,
                               pose_params[k - 1].data(), velocities[k - 1].data(),
                               bias_g[k - 1].data(), bias_a[k - 1].data(),
                               pose_params[k].data(), velocities[k].data(),
                               bias_g[k].data(), bias_a[k].data());
      ++imu_count;
    }
  }

  if (config.optimization.use_lidar) {
    for (const auto& obs : input->lidar_observations) {
      if (!obs.train || !obs.p_l.allFinite() || !obs.plane_normal.allFinite()) continue;
      const auto it = state_index.find(obs.kf);
      if (it == state_index.end()) continue;
      ++lidar_count;
      if (all_poses_constant) {
        // A lidar plane factor depends only on its pose block. When every pose
        // is fixed it is a constant residual; including a large constant cost
        // in Ceres' relative function tolerance can stop landmark refinement
        // after only a tiny fraction of the visual cost has been reduced.
        ++report.constant_blocks_excluded;
        continue;
      }
      const Vector3d p_i = obs.has_reference_motion ? obs.p_i_reference
                                                    : calibration.T_il * obs.p_l;
      const double lidar_sigma = obs.sigma * std::max(obs.weight, 1e-6);
      const double lidar_huber_delta =
          std::max(config.optimization.huber_lidar_sigma /
                       std::max(lidar_sigma, 1e-4),
                   1e-6);
      lidar_losses.push_back(std::make_unique<ceres::HuberLoss>(lidar_huber_delta));

      const Vector3d p_w0 = input->states[it->second].T_wi * p_i;
      int first_index = it->second;
      int second_index = it->second;
      double alpha = 0.0;
      bool continuous = false;
      bool endpoint_reexpression = false;
      if (config.optimization.continuous_lidar_correction && input->states.size() > 1) {
        endpoint_reexpression = true;
        // Locate the bracketing keyframes by timestamp. Outside the KF span,
        // clamp to the nearest endpoint rather than extrapolating a correction.
        auto upper = std::lower_bound(
            input->states.begin(), input->states.end(), obs.point_stamp,
            [](const KeyFrameState& s, double t) { return s.stamp < t; });
        if (upper == input->states.begin()) {
          first_index = second_index = 0;
        } else if (upper == input->states.end()) {
          first_index = second_index = static_cast<int>(input->states.size()) - 1;
        } else {
          const int b = static_cast<int>(upper - input->states.begin());
          const int a = b - 1;
          const double dt = input->states[b].stamp - input->states[a].stamp;
          if (dt > 1e-6) {
            alpha = std::clamp((obs.point_stamp - input->states[a].stamp) / dt, 0.0, 1.0);
            if (alpha <= 1e-9) {
              first_index = second_index = a;
            } else if (alpha >= 1.0 - 1e-9) {
              first_index = second_index = b;
            } else {
              first_index = a;
              second_index = b;
              continuous = true;
            }
          }
        }
      }

      if (continuous) {
        const Vector3d q_a0 = input->states[first_index].T_wi.inverse() * p_w0;
        const Vector3d q_b0 = input->states[second_index].T_wi.inverse() * p_w0;
        auto* cost = ContinuousLidarPlaneFactor::Create(
            q_a0, q_b0, obs.plane_normal, obs.plane_point, lidar_sigma, alpha);
        problem.AddResidualBlock(cost, lidar_losses.back().get(),
                                 pose_params[first_index].data(),
                                 pose_params[second_index].data());
        ++continuous_lidar_count;
      } else {
        // At/outside a keyframe timestamp, use that KF's exact body coordinates.
        const Vector3d q_endpoint = endpoint_reexpression
            ? input->states[first_index].T_wi.inverse() * p_w0
            : p_i;
        auto* cost = LidarPlaneFactor::Create(q_endpoint, obs.plane_normal,
                                              obs.plane_point, lidar_sigma);
        problem.AddResidualBlock(cost, lidar_losses.back().get(),
                                 pose_params[first_index].data());
      }
    }
  }

  if (config.optimization.use_visual && calibration.camera.valid()) {
    for (const auto& lm : input->landmarks) {
      if (!lm.valid || !lm.participate_in_ba) continue;
      auto p_it = lm_params.find(lm.id);
      if (p_it == lm_params.end()) continue;
      for (const auto& obs : lm.observations) {
        if (!obs.train || !(obs.weight > 0.0)) continue;
        const auto it = state_index.find(obs.kf);
        if (it == state_index.end()) continue;
        if (config.optimization.min_visual_kf_observations > 0) {
          const int kf_count = visual_train_by_kf[obs.kf];
          if (kf_count < config.optimization.min_visual_kf_observations) {
            ++visual_kf_observation_gate;
            continue;
          }
        }
        auto* cost = ReprojectionFactor::Create(obs.uv, calibration.T_ic,
                                                 calibration.camera,
                                                 config.optimization.reprojection_sigma_px /
                                                     std::max(obs.weight, 1e-6));
        problem.AddResidualBlock(cost, &visual_loss, pose_params[it->second].data(),
                                 p_it->second.data());
        ++visual_count;
      }
    }
  }

  if (config.optimization.use_visual &&
      config.optimization.use_metric_depth_prior) {
    for (const auto& lm : input->landmarks) {
      if (!lm.valid || !lm.participate_in_ba || !lm.has_metric_depth_prior) continue;
      const auto p_it = lm_params.find(lm.id);
      const auto pose_it = state_index.find(lm.metric_depth_kf);
      if (p_it == lm_params.end() || pose_it == state_index.end()) continue;
      if (!(lm.metric_depth_m > 0.0) || !(lm.metric_depth_sigma_m > 0.0)) continue;
      auto* cost = MetricDepthFactor::Create(calibration.T_ic, lm.metric_depth_m,
                                             lm.metric_depth_sigma_m);
      problem.AddResidualBlock(cost, &metric_depth_loss,
                               pose_params[pose_it->second].data(),
                               p_it->second.data());
      ++metric_depth_count;
    }
  }

  int photometric_count = 0;
  if (config.optimization.use_photometric && calibration.camera.valid()) {
    for (const auto& obs : input->photometric_observations) {
      if (!obs.train || obs.target_image.empty()) continue;
      // lm_params contains only landmarks admitted to BA, so excluded
      // landmarks cannot constrain poses through photometric factors.
      const auto ref = state_index.find(obs.reference_kf);
      const auto target = state_index.find(obs.target_kf);
      const auto lm = lm_params.find(obs.landmark_id);
      if (ref == state_index.end() || target == state_index.end() || lm == lm_params.end()) continue;
      PhotometricPatchData<8, 8> data;
      data.T_wi_ref = input->states[ref->second].T_wi;
      data.ref_center = obs.reference_center;
      data.T_ic = calibration.T_ic;
      data.camera = calibration.camera;
      for (int row = 0; row < 8; ++row) {
        for (int col = 0; col < 8; ++col) {
          const int k = row * 8 + col;
          data.ref_pixels[k] = obs.reference_center + Vector2d(col - 3.5, row - 3.5);
          data.reference_gray[k] = obs.reference_gray[k];
        }
      }
      data.settings.fixed_gain = 1.0;
      data.settings.fixed_bias = 0.0;
      auto* cost = PhotometricPatchFactorT<8, 8>::Create(data, obs.target_image);
      problem.AddResidualBlock(cost, new ceres::HuberLoss(config.optimization.huber_photometric),
                               pose_params[target->second].data(), lm->second.data());
      ++photometric_count;
    }
  }

  if (input->add_weak_pose_prior && !all_poses_constant) {
    for (std::size_t k = 1; k < input->states.size(); ++k) {
      auto* cost = PosePriorFactor::Create(input->states[k].T_wi,
                                           input->pose_prior_rotation_sigma,
                                           input->pose_prior_translation_sigma);
      problem.AddResidualBlock(cost, nullptr, pose_params[k].data());
    }
  }

  if (lidar_count + visual_count + imu_count + photometric_count == 0 &&
      !input->add_weak_pose_prior) {
    report.message += "No trainable LiDAR/visual residuals; refusing a meaningless optimization";
    return report;
  }

  ceres::Solver::Options options;
  options.max_num_iterations = config.optimization.max_iterations;
  options.num_threads = std::max(1, config.optimization.num_threads);
  const bool has_landmark_parameters = !lm_params.empty();
  options.linear_solver_type = has_landmark_parameters ? ceres::SPARSE_SCHUR
                                                        : ceres::SPARSE_NORMAL_CHOLESKY;
  options.use_nonmonotonic_steps = true;
  options.minimizer_progress_to_stdout = false;
  options.logging_type = ceres::SILENT;
  IterationRecorder recorder(&report.iteration_cost);
  options.callbacks.push_back(&recorder);
  options.update_state_every_iteration = true;

  const auto initial_bias_g = bias_g;
  const auto initial_bias_a = bias_a;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  report.ok = summary.termination_type == ceres::CONVERGENCE ||
              summary.termination_type == ceres::USER_SUCCESS;
  report.message += summary.message;
  report.iterations = static_cast<int>(summary.iterations.size());
  report.num_parameters = problem.NumParameters();
  report.lidar_residuals = lidar_count;
  report.continuous_lidar_residuals = continuous_lidar_count;
  report.continuous_lidar_enabled = config.optimization.continuous_lidar_correction;
  report.visual_residuals = visual_count;
  report.visual_kf_observation_gate = visual_kf_observation_gate;
  report.min_visual_kf_observations = config.optimization.min_visual_kf_observations;
  report.metric_depth_residuals = metric_depth_count;
  report.imu_residuals = imu_count;
  report.photometric_residuals = photometric_count;
  report.num_residual_blocks = problem.NumResidualBlocks();
  report.initial_cost = summary.initial_cost;
  report.final_cost = summary.final_cost;
  report.final_gradient_norm = summary.iterations.empty()
                                   ? std::numeric_limits<double>::quiet_NaN()
                                   : summary.iterations.back().gradient_norm;

  report.covariance["definition"] = config.optimization.lidar_translation_only
      ? "Translation-only experiment: rotation degrees of freedom are fixed; "
        "six-dimensional covariance export is unavailable and not reported"
      : "Ceres marginal inverse of the normal matrix for six-dimensional pose "
        "tangent blocks in local order [rotation, translation]; fixed blocks excluded";
  report.covariance["accuracy_meaning"] =
      "Optimization uncertainty under modeled noise, not independent ATE or proof of correctness";
  constexpr std::size_t kMaxCovariancePoses = 12;
  std::vector<std::pair<const double*, const double*>> covariance_blocks;
  std::vector<std::size_t> covariance_indices;
  for (std::size_t k = 0; k < pose_params.size(); ++k) {
    if (problem.IsParameterBlockConstant(pose_params[k].data())) continue;
    covariance_blocks.push_back({pose_params[k].data(), pose_params[k].data()});
    covariance_indices.push_back(k);
  }
  if (config.optimization.lidar_translation_only) {
    report.covariance["computed"] = false;
    report.covariance["status"] = "skipped_translation_only_fixed_rotation";
  } else if (covariance_indices.empty()) {
    report.covariance["computed"] = false;
    report.covariance["status"] = "all_pose_blocks_fixed";
  } else if (covariance_indices.size() > kMaxCovariancePoses) {
    report.covariance["computed"] = false;
    report.covariance["status"] = "skipped_large_window";
    report.covariance["limit_poses"] = kMaxCovariancePoses;
    report.covariance["active_poses"] = covariance_indices.size();
  } else {
    ceres::Covariance::Options covariance_options;
    covariance_options.algorithm_type = ceres::DENSE_SVD;
    covariance_options.min_reciprocal_condition_number = 1e-14;
    covariance_options.null_space_rank = -1;
    ceres::Covariance covariance(covariance_options);
    if (!covariance.Compute(covariance_blocks, &problem)) {
      report.covariance["computed"] = false;
      report.covariance["status"] = "compute_failed_rank_deficient_or_solver_error";
    } else {
      nlohmann::json poses_json = nlohmann::json::object();
      bool all_finite = true;
      for (const std::size_t k : covariance_indices) {
        double values[36] = {};
        if (!covariance.GetCovarianceBlockInTangentSpace(
                pose_params[k].data(), pose_params[k].data(), values)) {
          all_finite = false;
          break;
        }
        nlohmann::json matrix = nlohmann::json::array();
        for (int r = 0; r < 6; ++r) {
          nlohmann::json row = nlohmann::json::array();
          for (int c = 0; c < 6; ++c) {
            const double value = values[r * 6 + c];
            if (!std::isfinite(value)) all_finite = false;
            row.push_back(value);
          }
          matrix.push_back(std::move(row));
        }
        poses_json[std::to_string(input->states[k].id)] = std::move(matrix);
      }
      report.covariance["computed"] = all_finite;
      report.covariance["status"] = all_finite ? "computed" : "nonfinite_or_missing_block";
      report.covariance["poses"] = std::move(poses_json);
    }
  }

  for (std::size_t k = 0; k < input->states.size(); ++k) {
    input->states[k].T_wi = poseFromParameters(pose_params[k].data());
  }
  for (std::size_t k = 0; k < input->states.size(); ++k) {
    for (int j = 0; j < 3; ++j) {
      input->states[k].v[j] = velocities[k][j];
      input->states[k].bg[j] = bias_g[k][j];
      input->states[k].ba[j] = bias_a[k][j];
    }
  }
  if (config.optimization.use_imu && !input->imu_samples.empty()) {
    double max_dbg = 0.0, max_dba = 0.0;
    int reintegration_required = 0;
    for (const auto& interval : report.imu_intervals) {
      if (!interval.value("ok", false)) continue;
      const KfId from_id = interval.value("from_kf", kInvalidId);
      const auto state_it = state_index.find(from_id);
      if (state_it == state_index.end()) continue;
      const std::size_t k = static_cast<std::size_t>(state_it->second);
      const Vector3d bg_initial(initial_bias_g[k].data());
      const Vector3d ba_initial(initial_bias_a[k].data());
      const Vector3d bg_final = input->states[k].bg;
      const Vector3d ba_final = input->states[k].ba;
      max_dbg = std::max(max_dbg, (bg_final - bg_initial).norm());
      max_dba = std::max(max_dba, (ba_final - ba_initial).norm());
      // The stored preintegration was linearized at the initial biases. The
      // factor applies first-order corrections during this solve; exceeding
      // these thresholds means a future re-solve should reintegrate exactly.
      if ((bg_final - bg_initial).norm() > 0.5 ||
          (ba_final - ba_initial).norm() > 0.5) {
        ++reintegration_required;
      }
    }
    report.imu_bias_linearization = {
        {"max_initial_to_final_dbg_rad_s", max_dbg},
        {"max_initial_to_final_dba_m_s2", max_dba},
        {"intervals_exceeding_reintegration_threshold", reintegration_required},
        {"threshold_rad_s_or_m_s2", 0.5},
        {"semantics", "Diagnostic only; first-order bias corrections are active in ImuFactor. Exact reintegration and a second solve are not automatic."},
    };
  }
  for (auto& lm : input->landmarks) {
    const auto it = lm_params.find(lm.id);
    if (it != lm_params.end()) lm.p_w = Vector3d(it->second[0], it->second[1], it->second[2]);
  }
  FactorStats lidar_stats, visual_stats;
  lidar_stats.name = "lidar_point_plane";
  lidar_stats.attempted = lidar_stats.accepted = lidar_count;
  visual_stats.name = "visual_reprojection";
  visual_stats.attempted = visual_stats.accepted = visual_count;
  report.factor_stats = {lidar_stats, visual_stats};
  report.solve_time_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  return report;
}

bool writeBaOutputs(const std::string& output_dir, const BaInput& initial,
                    const BaInput& optimized, const BaReport& report,
                    const Calibration& calibration, std::string* error) {
  ensureDir(output_dir);
  const std::string traj_dir = output_dir + "/trajectory";
  const std::string opt_dir = output_dir + "/optimization";
  ensureDir(traj_dir);
  ensureDir(opt_dir);
  if (!writeTum(traj_dir + "/initial.tum", initial.states) ||
      !writeTum(traj_dir + "/optimized.tum", optimized.states)) {
    if (error) *error = "Failed to write TUM trajectories";
    return false;
  }
  if (!writeTum(traj_dir + "/initial_lidar.tum", initial.states, true, calibration.T_il) ||
      !writeTum(traj_dir + "/optimized_lidar.tum", optimized.states, true, calibration.T_il)) {
    if (error) *error = "Failed to write LiDAR-origin TUM trajectories";
    return false;
  }
  {
    std::ofstream out(opt_dir + "/cost_history.csv");
    out << "iteration,cost\n" << std::setprecision(17);
    for (std::size_t i = 0; i < report.iteration_cost.size(); ++i)
      out << i << ',' << report.iteration_cost[i] << '\n';
  }
  {
    std::ofstream out(opt_dir + "/factor_stats.csv");
    out << "factor,attempted,accepted,rejected\n";
    for (const auto& f : report.factor_stats)
      out << f.name << ',' << f.attempted << ',' << f.accepted << ',' << f.rejected << '\n';
  }
  nlohmann::json j;
  j["ok"] = report.ok;
  j["message"] = report.message;
  j["iterations"] = report.iterations;
  j["num_parameters"] = report.num_parameters;
  j["num_residual_blocks"] = report.num_residual_blocks;
  j["lidar_residuals"] = report.lidar_residuals;
  j["continuous_lidar_residuals"] = report.continuous_lidar_residuals;
  j["continuous_lidar_enabled"] = report.continuous_lidar_enabled;
  j["continuous_lidar_model"] = report.continuous_lidar_enabled
      ? "world-left correction blend at point timestamp; frozen initial p_w0; not full SE3 spline"
      : "nearest-keyframe rigid correction";
  j["visual_residuals"] = report.visual_residuals;
  j["visual_kf_observation_gate"] = report.visual_kf_observation_gate;
  j["min_visual_kf_observations"] = report.min_visual_kf_observations;
  j["min_lidar_kf_observations"] = report.min_lidar_kf_observations;
  j["coverage_fixed_lidar_kfs"] = report.coverage_fixed_lidar_kfs;
  j["metric_depth_residuals"] = report.metric_depth_residuals;
  j["imu_residuals"] = report.imu_residuals;
  j["imu_intervals"] = report.imu_intervals;
  j["imu_initialization"] = report.imu_initialization;
  j["imu_bias_linearization"] = report.imu_bias_linearization;
  j["covariance"] = report.covariance;
  j["photometric_residuals"] = report.photometric_residuals;
  j["constant_blocks_excluded"] = report.constant_blocks_excluded;
  j["constant_block_semantics"] =
      "Fixed-pose diagnostics exclude pose-only lidar blocks and weak pose priors "
      "from Ceres; constant_blocks_excluded counts lidar blocks only; "
      "lidar_residuals still counts associated observations";
  j["initial_cost"] = report.initial_cost;
  j["final_cost"] = report.final_cost;
  j["final_gradient_norm"] = std::isfinite(report.final_gradient_norm)
                                 ? nlohmann::json(report.final_gradient_norm)
                                 : nlohmann::json(nullptr);
  j["solve_time_s"] = report.solve_time_s;
  j["calibration_id"] = calibration.id;
  std::ofstream out(opt_dir + "/optimization_summary.json");
  out << j.dump(2) << '\n';
  nlohmann::json landmarks = nlohmann::json::array();
  std::unordered_map<LandmarkId, const VisualLandmark*> optimized_by_id;
  for (const auto& lm : optimized.landmarks) optimized_by_id[lm.id] = &lm;
  for (const auto& lm : initial.landmarks) {
    const auto it = optimized_by_id.find(lm.id);
    nlohmann::json item;
    item["id"] = lm.id;
    item["p_w_initial"] = lm.p_w;
    item["participate_in_ba"] = lm.participate_in_ba;
    item["depth_sigma_1px_m"] = lm.depth_sigma_1px_m;
    item["triangulation_baseline_m"] = lm.triangulation_baseline_m;
    item["triangulation_angle_deg"] = lm.triangulation_angle_deg;
    item["exclusion_reason"] = lm.participate_in_ba
                                   ? std::string()
                                   : std::string("depth_sigma_above_gate");
    if (it != optimized_by_id.end()) item["p_w_optimized"] = it->second->p_w;
    item["observations"] = nlohmann::json::array();
    for (const auto& obs : lm.observations) {
      item["observations"].push_back({{"kf", obs.kf}, {"stamp", obs.stamp},
                                      {"u", obs.uv.x()}, {"v", obs.uv.y()},
                                      {"train", obs.train},
                                      {"held_out_frame", obs.held_out_frame},
                                      {"track_age", obs.track_age}});
    }
    landmarks.push_back(std::move(item));
  }
  std::ofstream lm_out(opt_dir + "/visual_landmarks.json");
  lm_out << landmarks.dump(2) << '\n';
  return true;
}

}  // namespace super_livo_mapping_e
