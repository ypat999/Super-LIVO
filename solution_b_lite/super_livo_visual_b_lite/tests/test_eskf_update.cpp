#include "super_livo_b_lite/patch_map_builder.hpp"
#include "super_livo_b_lite/visual_update.hpp"

#include "lio/ESKF.h"

#include <Eigen/Eigenvalues>

#include <cmath>
#include <iostream>

using namespace superlivo_b_lite;

namespace {
int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

Eigen::Matrix3d expR(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(angle, w.normalized()).toRotationMatrix();
}

double angleDeg(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle() * 180.0 / M_PI;
}

ObservationSet makeSet(const BodyPose& target, const BodyPose& source,
                       const BodyCameraExtrinsic& bc,
                       const CameraIntrinsics& cam, int point_count = 20) {
  ObservationSet set;
  set.image_id = 100;
  set.lio_frame = 7;
  set.map_epoch = 3;
  set.time = {100.0, 0.1, 100.1, 100.1, 100.2};
  set.extrinsic = bc;
  set.intrinsics = cam;
  set.has_relative_motion = true;
  set.relative_motion = RelativeMotion::fromPoses(target, source);

  for (int i = 0; i < point_count; ++i) {
    const int row = i / 5;
    const int col = i % 5;
    const Eigen::Vector3d p_c(-1.2 + 0.6 * col, -0.8 + 0.5 * row,
                              3.5 + 0.35 * row + 0.08 * col);
    const Eigen::Vector3d p_b = bc.R_bc * p_c + bc.t_bc;
    ReprojectionObservation obs;
    obs.anchor_id = i + 1;
    obs.observation_id = i + 1;
    obs.p_w = target.R_wb * p_b + target.p_wb;
    const auto projection =
        projectWorldPoint(source, bc, obs.p_w, cam, 1e-3, 0);
    if (projection.valid) obs.uv_observed = projection.uv;
    obs.sigma_world = 0.01 * 0.01 * Eigen::Matrix3d::Identity();
    obs.map_covariance_declared = true;
    obs.sigma_track_px = 1.0;
    obs.sigma_association_px = 0.25;
    set.observations.push_back(obs);
  }
  return set;
}

void initializeEscf(LI2Sup::ESKF& eskf, const BodyPose& pose,
                    double prior_variance = 0.02) {
  eskf.SetX(LI2Sup::SysState(
      100.2, BASIC::SO3(pose.R_wb.cast<float>()), pose.p_wb.cast<float>()));
  eskf.SetCov(prior_variance * LI2Sup::ESKF::COV::Identity());
}

LI2Sup::ESKF::Options eskfOptions() {
  LI2Sup::ESKF::Options options;
  options.num_iterations_ = 8;
  return options;
}

double finalCost(const ObservationSet& set, const BodyPose& host) {
  double cost = 0.0;
  const RelativeMotion* rel =
      set.has_relative_motion ? &set.relative_motion : nullptr;
  for (const auto& obs : set.observations) {
    auto linearized = linearizeReprojection(
        obs, host, set.extrinsic, set.intrinsics, rel, 1e-3, 0);
    if (linearized.valid) cost += linearized.r.squaredNorm();
  }
  return cost;
}

}  // namespace

int main() {
  CameraIntrinsics cam;
  cam.fx = 700.0;
  cam.fy = 710.0;
  cam.cx = 640.0;
  cam.cy = 512.0;
  cam.width = 1280;
  cam.height = 1024;

  BodyCameraExtrinsic bc;
  bc.R_bc = expR({0.025, -0.015, 0.06});
  bc.t_bc = {0.05, -0.025, 0.03};

  BodyPose target;
  target.R_wb = expR({0.10, -0.06, 0.18});
  target.p_wb = {0.8, -0.5, 0.3};
  BodyPose source;
  source.R_wb = expR({0.06, -0.02, 0.13});
  source.p_wb = {0.95, -0.43, 0.36};

  ObservationSet set = makeSet(target, source, bc, cam);
  UpdateOptions options;
  options.min_observations = 12;
  options.min_pose_rank = 6;
  options.max_observation_nis = 1e12;  // Deliberate: large initial perturbation.
  options.max_host_age_s = 0.2;

  BodyPose perturbed;
  perturbed.R_wb = target.R_wb * expR({0.010, -0.007, 0.005});
  perturbed.p_wb = target.p_wb + Eigen::Vector3d(0.03, -0.02, 0.015);

  {
    LI2Sup::ESKF eskf(eskfOptions());
    initializeEscf(eskf, perturbed, 1.0);
    const auto before = eskf.GetSysState();
    const auto P_before = eskf.GetCov();
    const double cost_before = finalCost(set, perturbed);

    UpdateOptions shadow_options = options;
    shadow_options.shadow = true;
    const auto shadow = EskfVisualUpdater::apply(eskf, set, 3, shadow_options);
    check(shadow.accepted && !shadow.applied && shadow.shadow,
          "shadow prepares valid observations without applying update");
    check((eskf.GetSysState().p - before.p).norm() == 0.0,
          "shadow does not change position");
    check((eskf.GetSysState().R.R_ - before.R.R_).norm() == 0.0,
          "shadow does not change rotation");
    check((eskf.GetCov() - P_before).norm() == 0.0,
          "shadow does not change covariance");
    check(cost_before > 100.0, "perturbed setup starts with substantial residual");

    const auto result = EskfVisualUpdater::apply(eskf, set, 3, options);
    const auto after_pose = eskf.GetSE3();
    const BodyPose after{after_pose.R().cast<double>(),
                         after_pose.t().cast<double>()};
    const double pos_error = (after.p_wb - target.p_wb).norm();
    const double rot_error = angleDeg(after.R_wb, target.R_wb);
    const double cost_after = finalCost(set, after);
    const auto P_after = eskf.GetCov();

    check(result.applied && result.accepted, "real ESKF applies visual update");
    check(result.accepted_observations >= 12, "enough fixed observations used");
    check(result.H_pose.allFinite() && result.b_pose.allFinite(),
          "6-DOF visual information and gradient are finite");
    check(result.information6_computed &&
              (result.H_pose - result.information6.geometric -
               result.information6.photometric).norm() <=
                  1e-12 * std::max(1.0, result.H_pose.norm()),
          "production H_pose closes to geometric plus photometric information");
    check(pos_error < 0.005, "known translation perturbation recovered");
    check(rot_error < 0.10, "known rotation perturbation recovered");
    check(cost_after < cost_before * 1e-3, "reprojection NIS drops after update");
    check(P_after.allFinite(), "posterior covariance finite");
    check(P_after.trace() < P_before.trace(), "posterior covariance trace decreases");
    Eigen::SelfAdjointEigenSolver<LI2Sup::ESKF::COV> eig(P_after);
    check(eig.info() == Eigen::Success && eig.eigenvalues().minCoeff() > -1e-7,
          "posterior covariance remains PSD within tolerance");

    std::cout << "recovery pos_error_m=" << pos_error
              << " rot_error_deg=" << rot_error
              << " cost_before=" << cost_before
              << " cost_after=" << cost_after
              << " iterations=" << result.eskf_iterations << '\n';
  }

  {
    LI2Sup::ESKF eskf(eskfOptions());
    initializeEscf(eskf, perturbed, 1.0);
    auto stale = set;
    stale.time.host_stamp = stale.time.exposure_stamp + 0.5;
    const auto before = eskf.GetSysState();
    const auto result = EskfVisualUpdater::apply(eskf, stale, 3, options);
    check(!result.applied && result.reason == "IMAGE_TOO_OLD",
          "stale image rejected before update");
    check((eskf.GetSysState().p - before.p).norm() == 0.0,
          "stale rejection leaves state unchanged");

    auto wrong_epoch = set;
    wrong_epoch.map_epoch = 2;
    const auto epoch_result =
        EskfVisualUpdater::apply(eskf, wrong_epoch, 3, options);
    check(!epoch_result.applied && epoch_result.reason == "MAP_EPOCH_MISMATCH",
          "map epoch mismatch rejected before update");

    auto wrong_host = set;
    wrong_host.time = {101.0, 0.1, 101.1, 101.1, 101.2};
    const auto host_result =
        EskfVisualUpdater::apply(eskf, wrong_host, 3, options);
    check(!host_result.applied &&
              host_result.reason == "HOST_STAMP_DOES_NOT_MATCH_ESKF_TIME",
          "observation from another host-time frame is rejected");
  }

  {
    LI2Sup::ESKF eskf(eskfOptions());
    initializeEscf(eskf, perturbed, 1.0);
    FrameUpdateController controller(options);
    const auto first = controller.onExternalObserve(eskf, set, 3);
    check(first.reason == "BEFORE_TRUST_CALL_SKIPPED",
          "controller skips pre-trust call");
    const auto second = controller.onExternalObserve(eskf, set, 3);
    check(second.applied, "controller applies on second call");
    const auto pose_after_second = eskf.GetSE3();
    const auto P_after_second = eskf.GetCov();
    const auto third = controller.onExternalObserve(eskf, set, 3);
    check(!third.applied &&
              third.reason == "DUPLICATE_OR_UNEXPECTED_EXTERNAL_CALL",
          "third callback cannot apply the frame twice");
    check((eskf.GetSE3().t() - pose_after_second.t()).norm() == 0.0,
          "third callback leaves position unchanged");
    check((eskf.GetCov() - P_after_second).norm() == 0.0,
          "third callback leaves covariance unchanged");
  }

  {
    ObservationSet disabled = set;
    disabled.photometric_enabled = false;
    disabled.photometric_observations.resize(3);
    disabled.gray = cv::Mat(10, 10, CV_8UC1);
    UpdateOptions shadow_options = options;
    shadow_options.shadow = true;
    LI2Sup::ESKF eskf_a(eskfOptions());
    LI2Sup::ESKF eskf_b(eskfOptions());
    initializeEscf(eskf_a, perturbed, 0.02);
    initializeEscf(eskf_b, perturbed, 0.02);
    const auto with_photometry_disabled =
        EskfVisualUpdater::apply(eskf_a, disabled, 3, shadow_options);
    disabled.photometric_observations.clear();
    const auto without_photometry =
        EskfVisualUpdater::apply(eskf_b, disabled, 3, shadow_options);
    check(with_photometry_disabled.accepted && without_photometry.accepted,
          "both geometric-only configurations accepted");
    check(with_photometry_disabled.H_pose.isApprox(without_photometry.H_pose, 1e-12) &&
              with_photometry_disabled.b_pose.isApprox(without_photometry.b_pose, 1e-12),
          "photometric switch-off reproduces original geometry information");
    check(with_photometry_disabled.initial_photometric_cost == 0.0 &&
              with_photometry_disabled.photometric_candidate_patches == 0,
          "disabled photometry creates no photometric factors");
    check(with_photometry_disabled.information6_computed &&
              with_photometry_disabled.information6.photometric.norm() == 0.0 &&
              with_photometry_disabled.information6.geometric.isApprox(
                  without_photometry.information6.geometric, 1e-12),
          "photo-off decomposition has exactly zero photo information");
  }

  {
    // Photometry-only update: fixed historical patches, no KLT geometry.
    cv::Mat gray(1024, 1280, CV_8UC1);
    for (int y = 0; y < gray.rows; ++y) {
      for (int x = 0; x < gray.cols; ++x) {
        gray.at<std::uint8_t>(y, x) = static_cast<std::uint8_t>(
            110 + 60 * std::sin(x * 0.09) + 30 * std::cos(y * 0.13));
      }
    }
    ObservationSet photo = set;
    photo.observations.clear();
    photo.photometric_enabled = true;
    photo.gray = gray;
    photo.exposure.gain = 1.0;
    photo.exposure.bias = 0.0;
    photo.exposure.frozen = true;
    photo.photometric_max_rms = 100.0;
    PatchMapBuildOptions build;
    build.patch_radius = 2;
    build.min_mean_gradient = 3.0;
    for (int i = 0; i < 48; ++i) {
      const int row = i / 8;
      const int col = i % 8;
      const Eigen::Vector3d p_c(-1.8 + 0.48 * col, -0.8 + 0.32 * row,
                                4.0 + 0.06 * row);
      const Eigen::Vector3d p_b = bc.R_bc * p_c + bc.t_bc;
      const Eigen::Vector3d p_w = source.R_wb * p_b + source.p_wb;
      PhotometricObservation item;
      if (makePhotometricMapItem(gray, cv::Mat(), source, bc, cam, p_w,
                                 4 + (i % 5), 100.1, 3, i + 100, build, item)) {
        photo.photometric_observations.push_back(item);
      }
    }
    UpdateOptions photo_options = options;
    photo_options.min_observations = 100000;
    photo_options.min_photometric_patches = 4;
    photo_options.max_observation_nis = 1e12;
    photo_options.photometric_max_patch_nis = 1e12;

    BodyPose photo_start = source;
    photo_start.R_wb = source.R_wb * expR({0.001, -0.0007, 0.0005});
    photo_start.p_wb += Eigen::Vector3d(0.006, -0.004, 0.003);
    photo.has_relative_motion = false;
    LI2Sup::ESKF eskf(eskfOptions());
    initializeEscf(eskf, photo_start, 0.0001);
    const auto result = EskfVisualUpdater::apply(eskf, photo, 3, photo_options);
    const auto after_se3 = eskf.GetSE3();
    const BodyPose after{after_se3.R().cast<double>(),
                         after_se3.t().cast<double>()};
    check(result.applied && result.photometric_accepted_patches >= 4,
          "photometry-only frame applies to ESKF");
    check(result.information6_computed &&
              result.information6.geometric.norm() == 0.0 &&
              result.information6.photometric.norm() > 0.0 &&
              result.H_pose.isApprox(result.information6.photometric, 1e-12),
          "photometry-only decomposition has zero geometry and nonzero photo");
    check(result.initial_photometric_cost > 0.0 &&
              result.final_photometric_cost < result.initial_photometric_cost,
          "photometric cost decreases after ESKF update");
    double expected_initial_weighted_cost = 0.0;
    for (const auto& patch : result.initial_photometric_patches) {
      for (const auto& sample : patch.samples) {
        expected_initial_weighted_cost += sample.r * sample.r / sample.variance;
      }
    }
    double expected_initial_geometry_weighted = 0.0;
    for (const auto& obs : result.initial_observations) {
      expected_initial_geometry_weighted += obs.mahalanobis_sq;
    }
    check(result.initial_geometric_cost == 0.0 &&
              std::abs(result.initial_total_cost -
                       expected_initial_geometry_weighted -
                       expected_initial_weighted_cost) < 1e-8,
          "total cost combines geometry and photometry in weighted units");
    check((after.p_wb - source.p_wb).norm() <
              (photo_start.p_wb - source.p_wb).norm(),
          "photometry-only translation moves toward reference");
    check(angleDeg(after.R_wb, source.R_wb) <
              angleDeg(photo_start.R_wb, source.R_wb),
          "photometry-only rotation moves toward reference");
    std::cout << "photo patches=" << result.photometric_accepted_patches
              << " cost " << result.initial_photometric_cost << " -> "
              << result.final_photometric_cost << '\n';

    auto automatic_exposure = photo;
    automatic_exposure.exposure = ExposureParameters{};
    automatic_exposure.photometric_split.enabled = true;
    automatic_exposure.photometric_split.source_frame_modulus = 5;
    automatic_exposure.photometric_split.holdout_remainder = 0;
    LI2Sup::ESKF auto_eskf(eskfOptions());
    initializeEscf(auto_eskf, photo_start, 0.0001);
    const auto auto_result =
        EskfVisualUpdater::apply(auto_eskf, automatic_exposure, 3,
                                 photo_options);
    check(auto_result.applied && auto_result.photometric_accepted_patches > 0,
          "automatic exposure with source holdout still updates from training patches");
    check(auto_result.holdout.enabled && auto_result.holdout.candidates > 0,
          "holdout candidates are counted");
    check(auto_result.holdout.before_valid > 0 &&
              auto_result.holdout.after_evaluated &&
              auto_result.holdout.paired == auto_result.holdout.before_valid,
          "valid holdout patches receive paired before/after evaluation");
    check(auto_result.holdout.source_frames > 0,
          "holdout reports source-frame coverage");
    check(!auto_result.iteration_exposure_gain.empty(),
          "automatic exposure is recorded for each ESKF iteration");
    bool exposure_frozen = true;
    for (double gain : auto_result.iteration_exposure_gain) {
      exposure_frozen &= std::abs(gain - auto_result.exposure.gain) < 1e-15;
    }
    for (double bias : auto_result.iteration_exposure_bias) {
      exposure_frozen &= std::abs(bias - auto_result.exposure.bias) < 1e-12;
    }
    check(exposure_frozen, "gain/bias fitted once and frozen across iterations");

    auto corrupted_holdout = automatic_exposure;
    for (auto& item : corrupted_holdout.photometric_observations) {
      if (!corrupted_holdout.photometric_split.isHoldout(item.source_frame)) {
        continue;
      }
      for (auto& value : item.patch.intensities) value = 255.0 - value;
    }
    LI2Sup::ESKF corrupted_eskf(eskfOptions());
    initializeEscf(corrupted_eskf, photo_start, 0.0001);
    const auto corrupted_result =
        EskfVisualUpdater::apply(corrupted_eskf, corrupted_holdout, 3,
                                 photo_options);
    check(corrupted_result.applied && auto_result.applied,
          "training update is not aborted by held-out patch residuals");
    check(corrupted_result.H_pose.isApprox(auto_result.H_pose, 1e-10) &&
              corrupted_result.b_pose.isApprox(auto_result.b_pose, 1e-10) &&
              std::abs(corrupted_result.initial_total_cost -
                        auto_result.initial_total_cost) < 1e-8,
          "held-out patches do not enter H, b, exposure or training cost");

    auto all_holdout = photo;
    all_holdout.observations.clear();
    all_holdout.photometric_split.enabled = true;
    all_holdout.photometric_split.source_frame_modulus = 1;
    all_holdout.photometric_split.holdout_remainder = 0;
    UpdateOptions few_options = photo_options;
    few_options.min_photometric_patches = 1;
    LI2Sup::ESKF all_eskf(eskfOptions());
    initializeEscf(all_eskf, photo_start, 0.0001);
    const auto all_result =
        EskfVisualUpdater::apply(all_eskf, all_holdout, 3, few_options);
    UpdateOptions rollback_options = photo_options;
    rollback_options.max_final_cost = 0.0;
    LI2Sup::ESKF rollback_eskf(eskfOptions());
    initializeEscf(rollback_eskf, photo_start, 0.0001);
    const auto rollback_result = EskfVisualUpdater::apply(
        rollback_eskf, automatic_exposure, 3, rollback_options);
    check(!rollback_result.applied && rollback_result.rolled_back &&
              rollback_result.candidate_total_cost >= 0.0 &&
              std::abs(rollback_result.final_total_cost -
                       rollback_result.initial_total_cost) < 1e-8 &&
              rollback_result.final_cost_at_restored_state,
          "rollback final cost is recomputed at restored state; candidate cost retained");
    check(rollback_result.holdout.after_evaluated &&
              rollback_result.holdout.paired > 0 &&
              rollback_result.holdout.improved == 0 &&
              rollback_result.holdout.worsened == 0 &&
              rollback_result.holdout.unchanged ==
                  rollback_result.holdout.paired &&
              std::abs(rollback_result.holdout.before_sse -
                       rollback_result.holdout.after_sse) < 1e-8,
          "rollback holdout after describes restored state, not rejected candidate");
    std::size_t restored_holdout_samples = 0;
    for (const auto& patch : rollback_result.holdout.patches) {
      for (const auto& before : patch.before_samples) {
        for (const auto& after : patch.after_samples) {
          if (after.sample_index != before.sample_index) continue;
          check(after.after_state == "restored_host_before",
                "holdout sample after is labelled restored host");
          check(after.after.uv.allFinite() == before.before.uv.allFinite() &&
                    (after.after.uv - before.before.uv).norm() < 1e-12,
                "restored holdout sample uv equals before uv");
          check(after.after.depth == before.before.depth &&
                    after.after.current == before.before.current &&
                    after.after.residual == before.before.residual &&
                    after.after.valid == before.before.valid &&
                    after.after.rejection_reason ==
                        before.before.rejection_reason,
                "restored holdout sample depth/residual/valid/reason equal before");
          ++restored_holdout_samples;
        }
      }
    }
    check(restored_holdout_samples > 0,
          "rollback test exercises per-sample holdout audit");
    std::size_t restored_training_samples = 0;
    for (const auto& sample : rollback_result.photometric_sample_audit) {
      if (sample.after_state != "restored_host_before") continue;
      check((sample.after.uv - sample.before.uv).norm() < 1e-12 ||
                (!sample.after.uv.allFinite() && !sample.before.uv.allFinite()),
            "training sample after rollback equals before geometry");
      ++restored_training_samples;
    }
    check(restored_training_samples > 0,
          "training per-sample after is overwritten at restored state");

    check(!all_result.applied &&
              all_result.reason == "TOO_FEW_VALID_OBSERVATIONS" &&
              all_result.photometric_candidate_patches == 0 &&
              all_result.holdout.candidates > 0,
          "all-held-out map cannot satisfy minimum training patch count");

    UpdateOptions budget_options = photo_options;
    budget_options.min_photometric_patches = 2;
    budget_options.max_photometric_patches_per_frame = 1;
    const StateMatrix P = 0.0001 * StateMatrix::Identity();
    const PreparedVisualFrame budget_prepared = prepareVisualFrame(
        photo, photo_start, P, 3, budget_options);
    check(!budget_prepared.valid &&
              budget_prepared.rejection_reason ==
                  "TOO_FEW_VALID_OBSERVATIONS" &&
              budget_prepared.photometric_accepted_patches == 1 &&
              budget_prepared.photometric_budget_skipped > 0 &&
              budget_prepared.photometric_candidate_patches ==
                  budget_prepared.photometric_accepted_patches +
                      budget_prepared.photometric_rejected_patches +
                      budget_prepared.photometric_budget_skipped,
          "failed preparation retains closed accepted/rejected/budget counts");
  }

  {
    LI2Sup::ESKF eskf(eskfOptions());
    initializeEscf(eskf, perturbed, 0.0001);
    auto outlier_set = set;
    outlier_set.observations.front().uv_observed +=
        Eigen::Vector2d(300.0, -200.0);
    UpdateOptions gate = options;
    gate.max_observation_nis = 25.0;
    const auto result = EskfVisualUpdater::apply(eskf, outlier_set, 3, gate);
    check(result.applied && result.accepted,
          "frame remains applicable after one initial outlier is rejected");
    check(result.accepted_observations == 19,
          "exactly the high-NIS outlier is excluded");
    check(!result.iteration_observation_counts.empty() &&
              *std::min_element(result.iteration_observation_counts.begin(),
                                result.iteration_observation_counts.end()) ==
                  19 &&
              *std::max_element(result.iteration_observation_counts.begin(),
                                result.iteration_observation_counts.end()) ==
                  19,
          "rejected outlier cannot reappear in later ESKF iterations");
  }

  {
    LI2Sup::ESKF eskf(eskfOptions());
    initializeEscf(eskf, perturbed, 1.0);
    const auto before_state = eskf.GetSysState();
    const auto before_P = eskf.GetCov();
    const Eigen::Vector3f before_g = eskf.GetGravity();
    UpdateOptions forced_rollback = options;
    forced_rollback.max_final_cost = 0.0;
    const auto result =
        EskfVisualUpdater::apply(eskf, set, 3, forced_rollback);
    const auto after_state = eskf.GetSysState();
    check(!result.applied && result.rolled_back &&
              result.reason == "FINAL_COST_CEILING_EXCEEDED_ROLLED_BACK",
          "forced post-update failure invokes rollback");
    check((after_state.p - before_state.p).norm() == 0.0 &&
              (after_state.R.R_ - before_state.R.R_).norm() == 0.0,
          "rollback restores nominal pose");
    check((result.state_after.segment<3>(3) -
           before_state.p.cast<double>()).norm() == 0.0 &&
              (result.state_after.segment<3>(0) -
               before_state.R.log_vee().cast<double>()).norm() == 0.0 &&
              (result.P_after - before_P.cast<double>()).norm() == 0.0 &&
              result.covariance_trace_after == before_P.trace(),
          "rollback audit snapshots describe restored rather than rejected state");
    check((eskf.GetCov() - before_P).norm() == 0.0,
          "rollback restores prior covariance");
    check((eskf.GetGravity() - before_g).norm() == 0.0,
          "rollback restores gravity");

    eskf.RollbackToState(before_state, before_P,
                         Eigen::Vector3f(0.0f, 0.0f, -9.0f));
    check((eskf.GetGravity() - Eigen::Vector3f(0, 0, -9)).norm() < 1e-6,
          "explicit gravity restore overload is effective");
  }

  if (failures) {
    std::cerr << failures << " ESKF update failures\n";
    return 1;
  }
  std::cout << "test_eskf_update PASS\n";
  return 0;
}
