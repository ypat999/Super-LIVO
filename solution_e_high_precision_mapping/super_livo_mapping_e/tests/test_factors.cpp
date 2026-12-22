#include <cmath>

#include <ceres/ceres.h>
#include <gtest/gtest.h>

#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/factors/continuous_lidar_plane_factor.hpp"
#include "super_livo_mapping_e/factors/lidar_plane_factor.hpp"
#include "super_livo_mapping_e/factors/metric_depth_factor.hpp"
#include "super_livo_mapping_e/factors/reprojection_factor.hpp"
#include "super_livo_mapping_e/frontend/visual_tracker.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"

using namespace super_livo_mapping_e;

namespace {

void numericalPoseJacobian(const std::function<double(const Pose3d&)>& f,
                           const Pose3d& T, Eigen::Matrix<double, 1, 6>* J) {
  for (int i = 0; i < 6; ++i) {
    const double h = 1e-6;
    Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
    d[i] = h;
    const double plus = f(applyWorldPerturbation(T, d));
    d[i] = -h;
    const double minus = f(applyWorldPerturbation(T, d));
    (*J)[i] = (plus - minus) / (2 * h);
  }
}

}  // namespace

TEST(LidarPlaneFactor, AnalyticWorldJacobianFiniteDifference) {
  const Pose3d T = makePose(expSO3(Vector3d(0.1, -0.2, 0.05)), Vector3d(1, 2, 3));
  const Vector3d p_i(0.4, -0.3, 2.0);
  const Vector3d n(0.2, 0.1, -1.0);
  const Vector3d q(0.0, 0.0, 5.0);
  Eigen::Matrix<double, 1, 6> Jn;
  numericalPoseJacobian([&](const Pose3d& U) {
    return LidarPlaneFactor::Evaluate(U, p_i, n.normalized(), q);
  }, T, &Jn);
  double x[7];
  poseToParameters(T, x);
  LidarPlaneFactor factor(p_i, n, q, 0.02);
  double residual;
  double* jacobians[1];
  double jac[7];
  jacobians[0] = jac;
  factor(x, &residual);
  // AutoDiff through Ceres cost is tested by optimization below. Verify the
  // mathematical world-left block independently with the expected formula.
  const Vector3d p_w = T * p_i;
  const Vector3d n_unit = n.normalized();
  Eigen::Matrix<double, 1, 6> expected;
  expected.head<3>() = n_unit.transpose() * (-hat(T.linear() * p_i));
  expected.tail<3>() = n_unit.transpose();
  EXPECT_TRUE(expected.isApprox(Jn, 1e-5)) << "numeric=" << Jn << " analytic=" << expected;
  (void)jacobians;
}

TEST(LidarPlaneFactor, RecoversPoseFromKnownPlane) {
  const Vector3d n(0, 0, -1), q(0, 0, 6);
  const Pose3d truth = makePose(expSO3(Vector3d(0.02, -0.03, 0.01)), Vector3d(0.2, -0.1, 0.05));
  const Pose3d initial = applyWorldPerturbation(truth,
      (Eigen::Matrix<double, 6, 1>() << 0.01, -0.02, 0.015, 0.08, -0.06, 0.04).finished());
  double x[7];
  poseToParameters(initial, x);
  ceres::Problem problem;
  auto* param = new WorldPoseParameterization();
  problem.AddParameterBlock(x, 7, param);
  for (int i = 0; i < 120; ++i) {
    const double a = -2.0 + 4.0 * (i % 12) / 11.0;
    const double b = -1.5 + 3.0 * (i / 12) / 9.0;
    // Three orthogonal planes make all six pose directions observable.
    Vector3d p_w, normal, point;
    if (i % 3 == 0) { p_w = Vector3d(a, b, 6.0); normal = Vector3d(0, 0, -1); point = q; }
    else if (i % 3 == 1) { p_w = Vector3d(0.0, a, b + 2.0); normal = Vector3d(-1, 0, 0); point = Vector3d::Zero(); }
    else { p_w = Vector3d(a, 0.0, b + 2.0); normal = Vector3d(0, -1, 0); point = Vector3d::Zero(); }
    const Vector3d p_i = truth.inverse() * p_w;
    problem.AddResidualBlock(LidarPlaneFactor::Create(p_i, normal, point, 0.01), nullptr, x);
  }
  ceres::Solver::Options options;
  options.max_num_iterations = 30;
  options.linear_solver_type = ceres::DENSE_QR;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  std::cerr << "LIDAR_SUMMARY " << summary.BriefReport() << "\n";
  const Pose3d result = poseFromParameters(x);
  EXPECT_LT((result.translation() - truth.translation()).norm(), 2e-3);
  EXPECT_LT(logSO3(result.linear() * truth.linear().transpose()).norm(), 2e-3);
}

TEST(ContinuousLidarPlaneFactor, EndpointsAndInterpolationAreConsistent) {
  const Pose3d Ta0 = makePose(expSO3(Vector3d(0.2, -0.1, 0.05)),
                              Vector3d(1.0, -2.0, 0.5));
  const Pose3d Tb0 = makePose(expSO3(Vector3d(-0.1, 0.15, 0.08)),
                              Vector3d(1.4, -1.7, 0.6));
  const Vector3d p_w0(0.3, -0.2, 5.0);
  const Vector3d qa = Ta0.inverse() * p_w0;
  const Vector3d qb = Tb0.inverse() * p_w0;
  const Vector3d n = Vector3d(0.1, -0.2, 1.0).normalized();
  const Vector3d q(0.0, 0.0, 4.8);

  double xa[7], xb[7];
  poseToParameters(Ta0, xa);
  poseToParameters(Tb0, xb);
  for (const double alpha : {0.0, 0.35, 1.0}) {
    ContinuousLidarPlaneFactor factor(qa, qb, n, q, 0.02, alpha);
    double r[1];
    ASSERT_TRUE(factor(xa, xb, r));
    const double expected = n.dot(p_w0 - q) / 0.02;
    EXPECT_NEAR(r[0], expected, 1e-9);

    const Pose3d Ta = applyWorldPerturbation(
        Ta0, (Eigen::Matrix<double, 6, 1>() << 0.01, -0.02, 0.005,
              0.03, -0.01, 0.02).finished());
    const Pose3d Tb = applyWorldPerturbation(
        Tb0, (Eigen::Matrix<double, 6, 1>() << -0.015, 0.01, 0.01,
              -0.02, 0.04, -0.01).finished());
    poseToParameters(Ta, xa);
    poseToParameters(Tb, xb);
    ASSERT_TRUE(factor(xa, xb, r));
    const Vector3d p_expected = (1.0 - alpha) * (Ta * qa) + alpha * (Tb * qb);
    EXPECT_NEAR(r[0], n.dot(p_expected - q) / 0.02, 1e-9);
    poseToParameters(Ta0, xa);
    poseToParameters(Tb0, xb);
  }
}

TEST(ContinuousLidarPlaneFactor, OptimizerUsesBothBracketingPosesAndImproves) {
  BaInput input;
  for (int k = 0; k < 2; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = 100.0 + k;
    state.T_wi = Pose3d::Identity();
    state.T_wi.translation() = Vector3d(0.2 * k, 0.0, 0.0);
    state.fixed = (k == 0);
    input.states.push_back(state);
  }
  LidarObservation obs;
  obs.kf = 0;
  obs.p_l = Vector3d(0.0, 0.0, 5.0);
  obs.p_i_reference = obs.p_l;
  obs.has_reference_motion = true;
  obs.point_stamp = 100.5;
  obs.plane_normal = Vector3d::UnitZ();
  obs.plane_point = Vector3d(0.0, 0.0, 5.08);
  obs.sigma = 0.02;
  obs.weight = 1.0;
  obs.train = true;
  input.lidar_observations.push_back(obs);
  // One plane leaves five unobservable pose directions in this tiny test.
  // A weak prior removes that gauge only here; NTU ablations do not add it.
  input.add_weak_pose_prior = true;

  MappingConfig config;
  config.optimization.use_visual = false;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = true;
  config.optimization.fix_first_pose = true;
  config.optimization.continuous_lidar_correction = true;
  config.optimization.max_iterations = 30;
  Calibration cal;
  cal.T_il = Pose3d::Identity();
  LocalBundleAdjuster adjuster;
  const BaReport report = adjuster.optimize(config, cal, &input);
  EXPECT_TRUE(report.ok) << report.message;
  EXPECT_EQ(report.continuous_lidar_residuals, 1);
  EXPECT_GT(report.initial_cost, report.final_cost);
  // First pose fixed, so only the second bracket can reduce the blended error.
  EXPECT_GT(input.states[1].T_wi.translation().z(), 0.01);
}

TEST(MetricDepthFactor, ResidualAndPointFiniteDifferenceJacobian) {
  const Pose3d T_ic = makePose(expSO3(Vector3d(0.1, -0.2, 0.05)),
                               Vector3d(0.03, -0.02, 0.08));
  const Pose3d T_wi = makePose(expSO3(Vector3d(0.2, 0.1, -0.1)),
                               Vector3d(1.0, -0.5, 0.2));
  const Vector3d p_c(0.4, -0.2, 7.5);
  const Vector3d p_w = T_wi * T_ic * p_c;
  double pose[7], point[3] = {p_w.x(), p_w.y(), p_w.z()};
  poseToParameters(T_wi, pose);
  MetricDepthFactor factor(T_ic, p_c.z(), 0.25);
  double residual;
  ASSERT_TRUE(factor(pose, point, &residual));
  EXPECT_NEAR(residual, 0.0, 1e-10);
  auto* cost = MetricDepthFactor::Create(T_ic, 7.0, 0.25);
  double* params[2] = {pose, point};
  double point_jac[3] = {0.0, 0.0, 0.0};
  double* jacobians[2] = {nullptr, point_jac};
  EXPECT_TRUE(cost->Evaluate(params, &residual, jacobians));
  EXPECT_NEAR(residual, 2.0, 1e-9);
  for (int k = 0; k < 3; ++k) {
    const double h = 1e-6;
    double plus[3] = {p_w.x(), p_w.y(), p_w.z()};
    double minus[3] = {p_w.x(), p_w.y(), p_w.z()};
    plus[k] += h;
    minus[k] -= h;
    double rp, rm;
    ASSERT_TRUE(factor(pose, plus, &rp));
    ASSERT_TRUE(factor(pose, minus, &rm));
    EXPECT_NEAR(point_jac[k], (rp - rm) / (2 * h), 1e-6);
  }
  delete cost;
}

TEST(MetricDepthFactor, OptimizerWiringCountsAndUsesSavedPrior) {
  Calibration cal;
  cal.T_ic = Pose3d::Identity();
  cal.T_il = Pose3d::Identity();
  cal.camera.fx = 500.0;
  cal.camera.fy = 500.0;
  cal.camera.cx = 320.0;
  cal.camera.cy = 240.0;
  cal.camera.width = 640;
  cal.camera.height = 480;
  cal.camera.intrinsics_known = true;

  BaInput input;
  for (int k = 0; k < 2; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = 100.0 + k;
    state.T_wi = Pose3d::Identity();
    state.T_wi.translation().x() = 0.2 * k;
    state.fixed = true;
    input.states.push_back(state);
  }
  VisualLandmark lm;
  lm.id = 1;
  lm.p_w = Vector3d(0.0, 0.0, 6.0);
  lm.has_metric_depth_prior = true;
  lm.metric_depth_kf = 0;
  lm.metric_depth_m = 6.0;
  lm.metric_depth_sigma_m = 0.5;
  lm.observations.push_back({0, Vector2d(320, 240), true, 1.0,
                             100.0, true, false, 0});
  lm.observations.push_back({1, Vector2d(303.3333333333, 240), true, 1.0,
                             101.0, true, false, 0});
  input.landmarks.push_back(lm);

  MappingConfig config;
  config.optimization.use_lidar = false;
  config.optimization.use_imu = false;
  config.optimization.use_visual = true;
  config.optimization.use_metric_depth_prior = true;
  config.optimization.fix_keyframe_poses = true;
  config.optimization.max_iterations = 5;
  LocalBundleAdjuster adjuster;
  const BaReport report = adjuster.optimize(config, cal, &input);
  EXPECT_EQ(report.metric_depth_residuals, 1);
  EXPECT_EQ(report.visual_residuals, 2);
  EXPECT_FALSE(report.covariance.value("computed", true));
  EXPECT_EQ(report.covariance["status"], "all_pose_blocks_fixed");
  EXPECT_TRUE(report.ok) << report.message;
}

TEST(ReprojectionFactor, MatchesAnalyticProjectionAtLargeRotation) {
  CameraModel camera;
  camera.fx = 700; camera.fy = 680; camera.cx = 320; camera.cy = 240;
  camera.width = 640; camera.height = 480; camera.intrinsics_known = true;
  const Pose3d T_ic = makePose(expSO3(Vector3d(0.2, -0.1, 0.15)), Vector3d(0.04, -0.02, 0.03));
  const Pose3d T_wi = makePose(expSO3(Vector3d(0.8, -0.6, 0.4)), Vector3d(2.0, -1.0, 0.5));
  const Vector3d p_c_expected(0.2, -0.1, 5.0);
  const Vector3d p_w = T_wi * T_ic * p_c_expected;
  const Vector3d p_c = (T_wi * T_ic).inverse() * p_w;
  bool valid = false;
  const Vector2d uv = camera.project(p_c, &valid);
  ASSERT_TRUE(valid);
  double pose[7], point[3] = {p_w.x(), p_w.y(), p_w.z()};
  poseToParameters(T_wi, pose);
  Eigen::Quaterniond q_unit(pose[0], pose[1], pose[2], pose[3]);
  q_unit.normalize();
  pose[0] = q_unit.w(); pose[1] = q_unit.x(); pose[2] = q_unit.y(); pose[3] = q_unit.z();
  ReprojectionFactor factor(uv, T_ic, camera, 1.0);
  double residual[2];
  ASSERT_TRUE(factor(pose, point, residual));
  EXPECT_NEAR(residual[0], 0.0, 1e-8);
  EXPECT_NEAR(residual[1], 0.0, 1e-8);
}

TEST(ReprojectionFactor, SyntheticPoseAndLandmarkOptimization) {
  CameraModel camera;
  camera.fx = camera.fy = 500;
  camera.cx = 320; camera.cy = 240;
  camera.width = 640; camera.height = 480;
  camera.intrinsics_known = true;
  const Pose3d T_ic = Pose3d::Identity();
  const Vector3d p_w(0.3, -0.2, 5.0);
  const Pose3d truth = makePose(expSO3(Vector3d(0.03, 0.02, 0.0)), Vector3d(0.1, 0.2, 0.0));
  bool valid = false;
  const Vector2d uv = camera.project(truth.inverse() * p_w, &valid);
  ASSERT_TRUE(valid);
  const Pose3d initial = applyWorldPerturbation(truth,
      (Eigen::Matrix<double, 6, 1>() << 0.005, 0.005, 0, 0.05, 0.03, 0).finished());
  double pose[7], point[3] = {p_w.x(), p_w.y(), p_w.z()};
  poseToParameters(initial, pose);
  ceres::Problem problem;
  problem.AddParameterBlock(pose, 7, new WorldPoseParameterization());
  problem.AddParameterBlock(point, 3);
  problem.SetParameterBlockConstant(point);
  // A single point cannot observe 6-DoF. Use a fixed planar point grid so the
  // test exercises all pose Jacobian directions.
  for (int iy = 0; iy < 5; ++iy) {
    for (int ix = 0; ix < 5; ++ix) {
      const Vector3d pw(-1.0 + 0.5 * ix, -0.8 + 0.4 * iy, 5.0);
      bool ok = false;
      const Vector2d observed = camera.project(truth.inverse() * pw, &ok);
      if (!ok) continue;
      auto* p = new double[3]{pw.x(), pw.y(), pw.z()};
      problem.AddParameterBlock(p, 3);
      problem.SetParameterBlockConstant(p);
      problem.AddResidualBlock(ReprojectionFactor::Create(observed, T_ic, camera, 1.0),
                               nullptr, pose, p);
    }
  }
  (void)uv;
  (void)p_w;
  ceres::Solver::Options options;
  options.max_num_iterations = 30;
  options.linear_solver_type = ceres::DENSE_QR;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  EXPECT_LT((poseFromParameters(pose).translation() - truth.translation()).norm(), 1e-4);
}

namespace {

CameraModel makeGateTestCamera() {
  CameraModel camera;
  camera.fx = camera.fy = 1000.0;
  camera.cx = 640.0;
  camera.cy = 512.0;
  camera.width = 1280;
  camera.height = 1024;
  camera.intrinsics_known = true;
  return camera;
}

VisualLandmark makeGateTestLandmark(LandmarkId id, const CameraModel& camera,
                                    double baseline, bool participate) {
  const Vector3d p_w(0.0, 0.0, 5.0);
  VisualLandmark lm;
  lm.id = id;
  lm.p_w = p_w;
  lm.participate_in_ba = participate;
  for (int k = 0; k < 2; ++k) {
    const double x = k == 0 ? 0.0 : baseline;
    const Pose3d T_wi = makePose(Matrix3d::Identity(), Vector3d(x, 0.0, 0.0));
    bool valid = false;
    const Vector2d uv = camera.project(T_wi.inverse() * p_w, &valid);
    EXPECT_TRUE(valid);
    VisualObservation obs;
    obs.kf = k;
    obs.stamp = k;
    obs.has_stamp = true;
    obs.uv = uv + Vector2d(0.7, -0.4);
    lm.observations.push_back(obs);
  }
  return lm;
}

}  // namespace

TEST(WorldPoseParameterization, JacobianMatchesLeftMultiplicationAtArbitraryPose) {
  WorldPoseParameterization parameterization;
  const Pose3d pose = makePose(
      (Eigen::AngleAxisd(0.7, Vector3d(0.3, -0.5, 0.8).normalized()) *
       Eigen::AngleAxisd(-0.2, Vector3d::UnitX())).toRotationMatrix(),
      Vector3d(2.0, -1.0, 4.0));
  std::array<double, 7> x{};
  poseToParameters(pose, x.data());
  std::array<double, 42> analytic{};
  ASSERT_TRUE(parameterization.ComputeJacobian(x.data(), analytic.data()));
  constexpr double h = 1e-7;
  for (int col = 0; col < 6; ++col) {
    std::array<double, 6> delta_plus{};
    std::array<double, 6> delta_minus{};
    delta_plus[col] = h;
    delta_minus[col] = -h;
    std::array<double, 7> plus{}, minus{};
    ASSERT_TRUE(parameterization.Plus(x.data(), delta_plus.data(), plus.data()));
    ASSERT_TRUE(parameterization.Plus(x.data(), delta_minus.data(), minus.data()));
    for (int row = 0; row < 7; ++row) {
      const double numerical = (plus[row] - minus[row]) / (2.0 * h);
      // Quaternion normalization introduces only a second-order radial term.
      EXPECT_NEAR(analytic[row * 6 + col], numerical, 2e-6)
          << "row=" << row << " col=" << col;
    }
  }
}

TEST(TriangulationGeometry, SmallBaselineIsIllConditionedAndLargeBaselineIsNot) {
  const CameraModel camera = makeGateTestCamera();
  const Pose3d T_ic = Pose3d::Identity();
  const Vector3d p_w(0.0, 0.0, 5.0);
  std::vector<Pose3d> small{
      makePose(Matrix3d::Identity(), Vector3d(0.0, 0.0, 0.0)),
      makePose(Matrix3d::Identity(), Vector3d(0.15, 0.0, 0.0))};
  std::vector<Pose3d> large{
      makePose(Matrix3d::Identity(), Vector3d(0.0, 0.0, 0.0)),
      makePose(Matrix3d::Identity(), Vector3d(1.5, 0.0, 0.0))};
  TriangulationGeometry g_small, g_large;
  ASSERT_TRUE(analyzeTriangulationGeometry(small, T_ic, camera, p_w, &g_small));
  ASSERT_TRUE(analyzeTriangulationGeometry(large, T_ic, camera, p_w, &g_large));
  EXPECT_GT(g_small.depth_sigma_1px_m, 0.10);
  EXPECT_LT(g_large.depth_sigma_1px_m, 0.03);
  EXPECT_LT(g_small.angle_deg, 3.0);
  EXPECT_GT(g_large.angle_deg, 15.0);

  const std::vector<Pose3d> zero{small.front(), small.front()};
  ASSERT_TRUE(analyzeTriangulationGeometry(zero, T_ic, camera, p_w, &g_small));
  EXPECT_TRUE(std::isinf(g_small.depth_sigma_1px_m));
}

TEST(LocalBundleAdjuster, ExcludedLandmarkHasNoPoseOrPointResidualEffect) {
  BaInput excluded;
  excluded.states.resize(2);
  for (int k = 0; k < 2; ++k) {
    excluded.states[k].id = k;
    excluded.states[k].stamp = k;
    excluded.states[k].T_wi = makePose(Matrix3d::Identity(), Vector3d(0.05 * k, 0, 0));
    excluded.states[k].fixed = k == 0;
  }
  excluded.landmarks.push_back(makeGateTestLandmark(7, makeGateTestCamera(), 0.15, false));
  BaInput included = excluded;
  included.landmarks[0].participate_in_ba = true;

  MappingConfig config;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = false;
  config.optimization.use_visual = true;
  config.optimization.use_photometric = false;
  config.optimization.fix_first_pose = true;
  config.optimization.max_iterations = 20;
  Calibration calibration;
  calibration.camera = makeGateTestCamera();
  const Vector3d original_p = excluded.landmarks[0].p_w;

  LocalBundleAdjuster adjuster;
  BaReport report_excluded = adjuster.optimize(config, calibration, &excluded);
  EXPECT_EQ(report_excluded.visual_residuals, 0);
  EXPECT_NEAR((excluded.states[1].T_wi.translation() - excluded.states[0].T_wi.translation()).norm(),
              0.05, 1e-12);
  EXPECT_LT((excluded.landmarks[0].p_w - original_p).norm(), 1e-12);

  BaReport report_included = adjuster.optimize(config, calibration, &included);
  EXPECT_EQ(report_included.visual_residuals, 2);
  EXPECT_TRUE(report_included.ok);
  EXPECT_GT((included.landmarks[0].p_w - original_p).norm(), 1e-6);
}

TEST(LocalBundleAdjuster, FixedKeyframePosesOnlyRefineLandmarks) {
  BaInput input;
  for (int k = 0; k < 3; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = k;
    state.T_wi = makePose(Matrix3d::Identity(), Vector3d(0.1 * k, 0.0, 0.0));
    input.states.push_back(state);
  }
  VisualLandmark lm;
  lm.id = 91;
  lm.p_w = Vector3d(0.04, -0.03, 5.0);
  const Vector3d true_point(0.0, 0.0, 5.0);
  const CameraModel camera = makeGateTestCamera();
  for (int k = 0; k < 3; ++k) {
    bool valid = false;
    const Vector2d uv = camera.project(input.states[k].T_wi.inverse() * true_point, &valid);
    ASSERT_TRUE(valid);
    VisualObservation obs;
    obs.kf = k;
    obs.stamp = k;
    obs.has_stamp = true;
    obs.uv = uv;
    lm.observations.push_back(obs);
  }
  input.landmarks.push_back(lm);
  const auto original_states = input.states;

  MappingConfig config;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = false;
  config.optimization.use_visual = true;
  config.optimization.use_photometric = false;
  config.optimization.fix_keyframe_poses = true;
  config.optimization.max_iterations = 30;
  config.optimization.num_threads = 1;
  Calibration calibration;
  calibration.camera = camera;
  LocalBundleAdjuster adjuster;
  BaReport report = adjuster.optimize(config, calibration, &input);
  ASSERT_TRUE(report.ok) << report.message;
  for (int k = 0; k < 3; ++k) {
    const Eigen::Matrix4d delta =
        (input.states[k].T_wi * original_states[k].T_wi.inverse()).matrix() -
        Eigen::Matrix4d::Identity();
    EXPECT_LT(delta.norm(), 1e-12);
  }
  EXPECT_LT((input.landmarks[0].p_w - true_point).norm(), 1e-6);
}

TEST(LocalBundleAdjuster, FixedPosesIgnoreConstantLidarCostForConvergence) {
  BaInput input;
  for (int k = 0; k < 3; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = k;
    state.T_wi = makePose(Matrix3d::Identity(), Vector3d(0.1 * k, 0.0, 0.0));
    input.states.push_back(state);
  }
  VisualLandmark lm;
  lm.id = 92;
  lm.p_w = Vector3d(0.04, -0.03, 5.0);
  const Vector3d true_point(0.0, 0.0, 5.0);
  const CameraModel camera = makeGateTestCamera();
  for (int k = 0; k < 3; ++k) {
    bool valid = false;
    const Vector2d uv = camera.project(input.states[k].T_wi.inverse() * true_point, &valid);
    ASSERT_TRUE(valid);
    VisualObservation obs;
    obs.kf = k;
    obs.stamp = k;
    obs.has_stamp = true;
    obs.uv = uv;
    lm.observations.push_back(obs);
    LidarObservation lidar;
    lidar.kf = k;
    lidar.p_l = Vector3d(0.0, 0.0, 1.0);
    lidar.plane_normal = Vector3d::UnitZ();
    // Deliberately inconsistent with the fixed pose: its huge constant cost
    // must not trigger relative-cost convergence for the visual subproblem.
    lidar.plane_point = Vector3d(0.0, 0.0, 1000.0);
    lidar.sigma = 1.0;
    input.lidar_observations.push_back(lidar);
  }
  input.landmarks.push_back(lm);

  MappingConfig config;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = true;
  config.optimization.use_visual = true;
  config.optimization.use_photometric = false;
  config.optimization.fix_keyframe_poses = true;
  config.optimization.max_iterations = 30;
  config.optimization.num_threads = 1;
  Calibration calibration;
  calibration.camera = camera;
  LocalBundleAdjuster adjuster;
  BaReport report = adjuster.optimize(config, calibration, &input);
  ASSERT_TRUE(report.ok) << report.message;
  EXPECT_EQ(report.lidar_residuals, 3);
  EXPECT_EQ(report.constant_blocks_excluded, 3);
  EXPECT_EQ(report.num_residual_blocks, 3);
  EXPECT_LT((input.landmarks[0].p_w - true_point).norm(), 1e-6);
}

TEST(LocalBundleAdjuster, LidarHuberDeltaUsesMetricResidualUnits) {
  // Pose 1 translation z is pulled toward 0 by a LiDAR plane (sigma 0.02 m)
  // and toward 0.04 m by a metric depth prior on a fixed landmark at z=5 m
  // (equiv. depth prior 4.96 m, sigma 0.02 m). Both normalized residuals are
  // quadratic near the optimum, so the equal-sigma balance is z=0.02. If the
  // metric 0.05 m Huber threshold were applied directly to the normalized
  // LiDAR residual (threshold 1 mm), LiDAR would be truncated to a weak
  // linear term and the optimum would collapse to z ~= 0.039.
  BaInput input;
  for (int k = 0; k < 2; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = k;
    state.T_wi = makePose(Matrix3d::Identity(),
                          Vector3d(0.0, 0.0, k == 0 ? 0.0 : 0.025));
    state.fixed = k == 0;
    input.states.push_back(state);
  }
  LidarObservation lidar;
  lidar.kf = 1;
  lidar.p_l = Vector3d::Zero();
  lidar.plane_normal = Vector3d::UnitZ();
  lidar.plane_point = Vector3d::Zero();
  lidar.sigma = 0.02;
  lidar.weight = 1.0;
  lidar.train = true;
  input.lidar_observations.push_back(lidar);

  VisualLandmark lm;
  lm.id = 93;
  lm.p_w = Vector3d(0.0, 0.0, 5.0);
  lm.optimize_position = false;
  lm.participate_in_ba = true;
  lm.has_metric_depth_prior = true;
  lm.metric_depth_kf = 1;
  lm.metric_depth_m = 4.96;
  lm.metric_depth_sigma_m = 0.02;
  input.landmarks.push_back(lm);

  MappingConfig config;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = true;
  config.optimization.use_visual = true;
  config.optimization.use_metric_depth_prior = true;
  config.optimization.use_photometric = false;
  config.optimization.fix_first_pose = false;
  config.optimization.max_iterations = 60;
  config.optimization.num_threads = 1;
  Calibration calibration;
  calibration.T_ic = makePose(Matrix3d::Identity(), Vector3d::Zero());
  LocalBundleAdjuster adjuster;
  BaReport report = adjuster.optimize(config, calibration, &input);
  ASSERT_TRUE(report.ok) << report.message;
  EXPECT_EQ(report.lidar_residuals, 1);
  EXPECT_EQ(report.metric_depth_residuals, 1);
  const double z = input.states[1].T_wi.translation().z();
  EXPECT_NEAR(z, 0.02, 1e-4)
      << "z=" << z << " initial_cost=" << report.initial_cost
      << " final_cost=" << report.final_cost << " message=" << report.message;
}

TEST(LocalBundleAdjuster, MultiCameraMultiLandmarkNoiseFreeBaRecoversTruth) {
  constexpr int kCameras = 6;
  constexpr int kLandmarks = 12;
  const CameraModel camera = makeGateTestCamera();
  const Pose3d T_ic = makePose(
      Eigen::AngleAxisd(0.08, Vector3d::UnitY()).toRotationMatrix(),
      Vector3d(0.06, -0.03, 0.04));
  std::vector<Pose3d> truth;
  for (int k = 0; k < kCameras; ++k) {
    const double t = 0.35 * k;
    const Matrix3d R = Eigen::AngleAxisd(0.025 * k, Vector3d::UnitY()).toRotationMatrix();
    truth.push_back(makePose(R, Vector3d(t, 0.05 * std::sin(t), 0.02 * k)));
  }
  std::vector<Vector3d> points;
  for (int j = 0; j < kLandmarks; ++j) {
    points.emplace_back(-1.5 + 0.27 * j, 0.35 * std::sin(0.8 * j), 5.0 + 0.15 * (j % 4));
  }

  BaInput input;
  for (int k = 0; k < kCameras; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = k;
    state.T_wi = truth[k];
    // Fix the first two metric camera poses to remove the similarity-scale
    // gauge of camera-only BA; fixing only camera zero leaves scale free.
    state.fixed = k == 1;
    if (k > 1) {
      const Matrix3d perturb = (Eigen::AngleAxisd(0.004 * k, Vector3d::UnitZ()) *
                                Eigen::AngleAxisd(0.002, Vector3d::UnitX())).toRotationMatrix();
      state.T_wi = makePose(truth[k].linear() * perturb,
                            truth[k].translation() + Vector3d(0.01 * k, -0.006 * k, 0.004));
    }
    input.states.push_back(state);
  }
  for (int j = 0; j < kLandmarks; ++j) {
    VisualLandmark lm;
    lm.id = j;
    lm.p_w = points[j] + Vector3d(0.015 * (j % 3), -0.01, 0.02 * (j % 2));
    for (int k = 0; k < kCameras; ++k) {
      bool valid = false;
      const Vector2d uv = camera.project((truth[k] * T_ic).inverse() * points[j], &valid);
      ASSERT_TRUE(valid);
      VisualObservation obs;
      obs.kf = k;
      obs.stamp = k;
      obs.has_stamp = true;
      obs.train = true;
      obs.uv = uv;
      lm.observations.push_back(obs);
    }
    input.landmarks.push_back(lm);
  }

  MappingConfig config;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = false;
  config.optimization.use_visual = true;
  config.optimization.use_photometric = false;
  config.optimization.fix_first_pose = true;
  config.optimization.max_iterations = 60;
  config.optimization.num_threads = 1;
  Calibration calibration;
  calibration.camera = camera;
  calibration.T_ic = T_ic;
  LocalBundleAdjuster adjuster;
  BaReport report = adjuster.optimize(config, calibration, &input);
  ASSERT_TRUE(report.ok) << report.message;
  EXPECT_EQ(report.visual_residuals, kCameras * kLandmarks);
  for (int k = 1; k < kCameras; ++k) {
    EXPECT_LT((input.states[k].T_wi.translation() - truth[k].translation()).norm(), 2e-4)
        << "camera " << k;
    const double angle = Eigen::AngleAxisd(
        input.states[k].T_wi.linear().transpose() * truth[k].linear()).angle();
    EXPECT_LT(std::abs(angle), 2e-4) << "camera " << k;
  }
  for (int j = 0; j < kLandmarks; ++j) {
    EXPECT_LT((input.landmarks[j].p_w - points[j]).norm(), 5e-4) << "landmark " << j;
  }
}
