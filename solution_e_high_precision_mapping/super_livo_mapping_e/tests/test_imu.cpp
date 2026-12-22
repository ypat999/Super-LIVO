#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/factors/imu_factor.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"

namespace super_livo_mapping_e {
namespace {

constexpr double kPi = 3.14159265358979323846;

PreintParams testParams() {
  PreintParams p;
  p.gyro_noise = 0.01;
  p.acc_noise = 0.1;
  p.bias_gyro_noise = 1e-4;
  p.bias_acc_noise = 1e-3;
  p.max_imu_gap_s = 0.05;
  return p;
}

ImuSample sampleAt(double t, const Vector3d& gyro, const Vector3d& acc) {
  ImuSample s;
  s.stamp = t;
  s.raw_stamp = t;
  s.gyro = gyro;
  s.acc = acc;
  return s;
}

std::vector<ImuSample> constantSamples(double dt, double duration,
                                       const Vector3d& gyro,
                                       const Vector3d& acc) {
  std::vector<ImuSample> samples;
  const int steps = static_cast<int>(std::llround(duration / dt));
  samples.reserve(static_cast<std::size_t>(steps + 1));
  for (int k = 0; k <= steps; ++k) {
    samples.push_back(sampleAt(static_cast<double>(k) * dt, gyro, acc));
  }
  return samples;
}

Vector3d robustLogSO3(const Matrix3d& R) {
  Eigen::Quaterniond q(R);
  q.normalize();
  if (q.w() < 0.0) q.coeffs() = -q.coeffs();
  const double n = q.vec().norm();
  if (n < 1e-12) return 2.0 * q.vec() / q.w();
  return q.vec() * (2.0 * std::atan2(n, q.w()) / n);
}

double rotationError(const Matrix3d& expected, const Matrix3d& actual) {
  return robustLogSO3(expected.transpose() * actual).norm();
}

struct ConsistentTrajectory {
  std::vector<ImuSample> samples;
  KeyFrameState state_i;
  KeyFrameState state_j;
};

ConsistentTrajectory makeConsistentTrajectory(
    double dt = 0.005, double duration = 0.5,
    const Vector3d& omega = Vector3d(0.25, -0.1, 0.08),
    const Vector3d& a_world = Vector3d(0.4, -0.2, 0.1),
    const Vector3d& bg = Vector3d(0.01, -0.02, 0.015),
    const Vector3d& ba = Vector3d(0.05, 0.02, -0.03),
    const Vector3d& gravity = Vector3d(0.0, 0.0, -9.81),
    const Matrix3d& R0 = expSO3(Vector3d(0.3, -0.2, 0.1)),
    const Vector3d& p0 = Vector3d(0.2, -0.4, 1.2),
    const Vector3d& v0 = Vector3d(0.3, 0.1, -0.1)) {
  ConsistentTrajectory out;
  const int steps = static_cast<int>(std::llround(duration / dt));
  Matrix3d R = R0;
  Vector3d p = p0;
  Vector3d v = v0;
  out.samples.reserve(static_cast<std::size_t>(steps + 1));
  for (int k = 0; k < steps; ++k) {
    const double t = static_cast<double>(k) * dt;
    const Vector3d specific = R.transpose() * (a_world - gravity);
    out.samples.push_back(sampleAt(t, omega + bg, specific + ba));

    const Matrix3d R_prev = R;
    const Vector3d world_acc = R_prev * (specific + ba - ba) + gravity;
    p += v * dt + 0.5 * world_acc * dt * dt;
    v += world_acc * dt;
    R = R_prev * expSO3(omega * dt);
  }
  out.samples.push_back(
      sampleAt(duration, omega + bg, R.transpose() * (a_world - gravity) + ba));

  out.state_i.stamp = 0.0;
  out.state_i.T_wi = makePose(R0, p0);
  out.state_i.v = v0;
  out.state_i.bg = bg;
  out.state_i.ba = ba;
  out.state_j.stamp = duration;
  out.state_j.T_wi = makePose(R, p);
  out.state_j.v = v;
  out.state_j.bg = bg;
  out.state_j.ba = ba;
  return out;
}

TEST(ImuPreintegration, StaticAndConfigMapping) {
  const Vector3d bg(0.01, -0.02, 0.015);
  const Vector3d ba(0.05, 0.02, -0.03);
  const Vector3d gravity(0.0, 0.0, -9.81);
  const Matrix3d R0 = expSO3(Vector3d(0.3, -0.2, 0.1));

  OptimizationConfig optimization;
  optimization.imu_gyro_noise = 0.002;
  optimization.imu_acc_noise = 0.03;
  optimization.imu_gyro_bias_noise = 4e-5;
  optimization.imu_acc_bias_noise = 5e-4;
  PreintParams from_opt(optimization);
  EXPECT_DOUBLE_EQ(from_opt.gyro_noise, 0.002);
  EXPECT_DOUBLE_EQ(from_opt.acc_noise, 0.03);
  EXPECT_DOUBLE_EQ(from_opt.bias_gyro_noise, 4e-5);
  EXPECT_DOUBLE_EQ(from_opt.bias_acc_noise, 5e-4);

  MappingConfig mapping;
  mapping.optimization = optimization;
  mapping.time.max_imu_gap_s = 0.025;
  PreintParams from_mapping(mapping);
  EXPECT_DOUBLE_EQ(from_mapping.max_imu_gap_s, 0.025);

  PreintParams params = testParams();
  params.max_imu_gap_s = 0.0;
  Preintegration pre(params, bg, ba);
  auto samples = constantSamples(0.005, 1.0, bg, ba - R0.transpose() * gravity);
  ASSERT_TRUE(pre.integrate(samples)) << pre.error();
  EXPECT_NEAR(pre.duration(), 1.0, 1e-12);
  EXPECT_LT(rotationError(Matrix3d::Identity(), pre.dR), 1e-12);
  EXPECT_LT((pre.dv - R0.transpose() * (-gravity)).norm(), 1e-10);
  EXPECT_LT((pre.dp - 0.5 * R0.transpose() * (-gravity)).norm(), 1e-10);
  EXPECT_TRUE(pre.cov.allFinite());
  EXPECT_GT(pre.cov.diagonal().head<3>().minCoeff(), 0.0);

  KeyFrameState si;
  si.T_wi = makePose(R0, Vector3d(1.0, 2.0, 3.0));
  si.bg = bg;
  si.ba = ba;
  KeyFrameState sj = si;
  sj.stamp = 1.0;
  auto pre_ptr = std::make_shared<const Preintegration>(pre);
  ImuFactor factor(pre_ptr, gravity);
  double raw[15];
  ASSERT_TRUE(factor.EvaluateRaw(si, sj, raw));
  for (int k = 0; k < 15; ++k) EXPECT_NEAR(raw[k], 0.0, 1e-9) << k;
}

TEST(ImuPreintegration, ConstantRotationAndDtInvariance) {
  const Vector3d omega(0.4, -0.15, 0.2);
  const Vector3d acc(0.3, -0.2, 0.8);
  PreintParams p = testParams();
  p.max_imu_gap_s = 0.0;

  Preintegration coarse(p);
  ASSERT_TRUE(coarse.integrate(constantSamples(0.01, 0.6, omega, acc)));
  Preintegration fine(p);
  ASSERT_TRUE(fine.integrate(constantSamples(0.0025, 0.6, omega, acc)));

  EXPECT_NEAR(coarse.duration(), 0.6, 1e-12);
  EXPECT_NEAR(fine.duration(), 0.6, 1e-12);
  EXPECT_LT(rotationError(expSO3(omega * 0.6), coarse.dR), 1e-10);
  Matrix3d expected_R = Matrix3d::Identity();
  Vector3d expected_v = Vector3d::Zero();
  Vector3d expected_p = Vector3d::Zero();
  const int coarse_steps = static_cast<int>(std::llround(0.6 / 0.01));
  for (int k = 0; k < coarse_steps; ++k) {
    expected_p += expected_v * 0.01 + 0.5 * expected_R * acc * 0.01 * 0.01;
    expected_v += expected_R * acc * 0.01;
    expected_R = expected_R * expSO3(omega * 0.01);
  }
  EXPECT_LT((coarse.dv - expected_v).norm(), 1e-10);
  EXPECT_LT((coarse.dp - expected_p).norm(), 1e-10);
  // Constant body rotation means the specific-force direction changes in i;
  // dt refinement must converge to the same continuous integral.
  EXPECT_LT(rotationError(fine.dR, coarse.dR), 1e-10);
  EXPECT_LT((fine.dv - coarse.dv).norm(), 1e-3);
  EXPECT_LT((fine.dp - coarse.dp).norm(), 5e-4);
}

TEST(ImuPreintegration, RangeInterpolationCoverageAndBadInput) {
  PreintParams p = testParams();
  p.max_imu_gap_s = 0.0;
  const Vector3d omega(0.1, 0.0, 0.0);
  const Vector3d acc(0.2, 0.0, 0.0);
  const auto source = constantSamples(0.1, 1.0, omega, acc);

  Preintegration pre(p);
  ASSERT_TRUE(pre.integrateRange(source, 0.15, 0.65)) << pre.error();
  EXPECT_NEAR(pre.tStart(), 0.15, 1e-12);
  EXPECT_NEAR(pre.tEnd(), 0.65, 1e-12);
  EXPECT_NEAR(pre.duration(), 0.5, 1e-12);
  EXPECT_NEAR(pre.dv.x(), 0.1, 1e-12);
  EXPECT_NEAR(pre.dp.x(), 0.025, 1e-12);

  EXPECT_FALSE(pre.integrateRange(source, 0.05, 1.1));
  EXPECT_EQ(pre.status(), PreintegrationStatus::kMissingCoverage);
  EXPECT_FALSE(pre.integrateRange(source, 0.4, 0.4));
  EXPECT_EQ(pre.status(), PreintegrationStatus::kInvalidInterval);

  auto duplicate = source;
  duplicate[2].stamp = duplicate[1].stamp;
  EXPECT_FALSE(pre.integrate(duplicate));
  EXPECT_EQ(pre.status(), PreintegrationStatus::kNonPositiveDt);

  auto nan_sample = source;
  nan_sample[3].gyro.x() = kNaN;
  EXPECT_FALSE(pre.integrate(nan_sample));
  EXPECT_EQ(pre.status(), PreintegrationStatus::kNonFinite);

  auto gap = constantSamples(0.01, 0.2, Vector3d::Zero(), Vector3d::Zero());
  gap.erase(gap.begin() + 5, gap.begin() + 12);  // 80 ms hole, > 50 ms.
  Preintegration gap_pre(testParams());
  EXPECT_FALSE(gap_pre.integrate(gap));
  EXPECT_EQ(gap_pre.status(), PreintegrationStatus::kGap);

  EXPECT_FALSE(pre.integrate({}));
  EXPECT_EQ(pre.status(), PreintegrationStatus::kEmpty);
  EXPECT_FALSE(pre.integrate(std::vector<ImuSample>{source.front()}));
  EXPECT_EQ(pre.status(), PreintegrationStatus::kTooFewSamples);
}

TEST(ImuPreintegration, BiasJacobiansCorrectionAndReintegrate) {
  const double dt = 0.005;
  const double duration = 0.5;
  const Vector3d bg0(0.01, -0.02, 0.03);
  const Vector3d ba0(0.1, -0.05, 0.08);
  std::vector<ImuSample> samples;
  const int steps = static_cast<int>(duration / dt);
  for (int k = 0; k <= steps; ++k) {
    const double t = k * dt;
    const Vector3d gyro =
        bg0 + Vector3d(0.3 * std::sin(t), -0.2 + 0.1 * std::cos(2.0 * t),
                       0.15 * std::sin(3.0 * t));
    const Vector3d acc =
        ba0 + Vector3d(0.6 * std::sin(2.0 * t), -0.4 * std::cos(t), 0.25);
    samples.push_back(sampleAt(t, gyro, acc));
  }

  PreintParams p = testParams();
  Preintegration base(p, bg0, ba0);
  ASSERT_TRUE(base.integrate(samples)) << base.error();
  const double eps = 1e-5;
  for (int d = 0; d < 3; ++d) {
    Vector3d bgp = bg0, bgm = bg0, bap = ba0, bam = ba0;
    bgp[d] += eps;
    bgm[d] -= eps;
    bap[d] += eps;
    bam[d] -= eps;
    Preintegration pp(p, bgp, ba0), pm(p, bgm, ba0);
    ASSERT_TRUE(pp.integrate(samples));
    ASSERT_TRUE(pm.integrate(samples));
    const Vector3d jr_num =
        (robustLogSO3(base.dR.transpose() * pp.dR) -
         robustLogSO3(base.dR.transpose() * pm.dR)) /
        (2.0 * eps);
    EXPECT_LT((jr_num - base.Jr_bg.col(d)).norm(), 2e-4)
        << "Jr_bg " << d << " numeric " << jr_num.transpose()
        << " analytic " << base.Jr_bg.col(d).transpose();

    Preintegration vp(p, bg0, bap), vm(p, bg0, bam);
    ASSERT_TRUE(vp.integrate(samples));
    ASSERT_TRUE(vm.integrate(samples));
    const Vector3d jvba_num = (vp.dv - vm.dv) / (2.0 * eps);
    const Vector3d jpba_num = (vp.dp - vm.dp) / (2.0 * eps);
    EXPECT_LT((jvba_num - base.Jv_ba.col(d)).norm(), 2e-4) << "Jv_ba " << d;
    EXPECT_LT((jpba_num - base.Jp_ba.col(d)).norm(), 2e-4) << "Jp_ba " << d;

    Preintegration pgp(p, bgp, ba0), pgm(p, bgm, ba0);
    ASSERT_TRUE(pgp.integrate(samples));
    ASSERT_TRUE(pgm.integrate(samples));
    const Vector3d jpbg_num = (pgp.dp - pgm.dp) / (2.0 * eps);
    EXPECT_LT((jpbg_num - base.Jp_bg.col(d)).norm(), 5e-4) << "Jp_bg " << d;
  }

  const Vector3d dbg(0.002, -0.001, 0.0015);
  const Vector3d dba(0.003, 0.002, -0.002);
  const Vector3d bg1 = bg0 + dbg;
  const Vector3d ba1 = ba0 + dba;
  Preintegration corrected = base;
  ASSERT_TRUE(corrected.applyBiasUpdate(bg1, ba1));
  EXPECT_FALSE(corrected.needsReintegration());
  Preintegration exact(p, bg1, ba1);
  ASSERT_TRUE(exact.integrate(samples));
  EXPECT_LT(rotationError(exact.dR, corrected.dR), 2e-5);
  EXPECT_LT((exact.dv - corrected.dv).norm(), 2e-4);
  EXPECT_LT((exact.dp - corrected.dp).norm(), 2e-4);
  EXPECT_TRUE(corrected.needsReintegration(bg0 + Vector3d(0.6, 0.0, 0.0), ba0));

  ASSERT_TRUE(corrected.reintegrate(bg1, ba1));
  EXPECT_LT(rotationError(exact.dR, corrected.dR), 1e-12);
  EXPECT_LT((exact.dv - corrected.dv).norm(), 1e-12);
  EXPECT_LT((exact.dp - corrected.dp).norm(), 1e-12);
  EXPECT_NEAR((corrected.linearizedBiasGyro() - bg1).norm(), 0.0, 1e-15);
}

TEST(ImuFactor, ConsistentTrajectoryZeroResidualAndWhitening) {
  const Vector3d gravity(0.0, 0.0, -9.7946);
  auto trajectory = makeConsistentTrajectory(0.005, 0.5,
      Vector3d(0.25, -0.1, 0.08), Vector3d(0.4, -0.2, 0.1),
      Vector3d(0.01, -0.02, 0.015), Vector3d(0.05, 0.02, -0.03), gravity);
  PreintParams params = testParams();
  auto pre = std::make_shared<Preintegration>(
      params, trajectory.state_i.bg, trajectory.state_i.ba);
  ASSERT_TRUE(pre->integrate(trajectory.samples)) << pre->error();

  ImuFactor factor(pre, gravity);
  double raw[15];
  ASSERT_TRUE(factor.EvaluateRaw(trajectory.state_i, trajectory.state_j, raw));
  EXPECT_LT(Eigen::Map<const Vector3d>(raw).norm(), 1e-8);
  EXPECT_LT(Eigen::Map<const Vector3d>(raw + 3).norm(), 1e-8);
  EXPECT_LT(Eigen::Map<const Vector3d>(raw + 6).norm(), 1e-8);
  EXPECT_LT(Eigen::Map<const Vector3d>(raw + 9).norm(), 1e-12);
  EXPECT_LT(Eigen::Map<const Vector3d>(raw + 12).norm(), 1e-12);

  double white[15];
  ASSERT_TRUE(factor.Evaluate(trajectory.state_i, trajectory.state_j, white));
  const double white_norm = Eigen::Map<const Eigen::Matrix<double, 15, 1>>(white).norm();
  EXPECT_LT(white_norm, 1e-6);

  const double dt = pre->duration();
  EXPECT_DOUBLE_EQ(factor.squareRootInformation()(9, 9),
                   1.0 / (params.bias_gyro_noise * std::sqrt(dt)));
  EXPECT_DOUBLE_EQ(factor.squareRootInformation()(12, 12),
                   1.0 / (params.bias_acc_noise * std::sqrt(dt)));

  Eigen::Matrix<double, 9, 9> normalized =
      factor.squareRootInformation().topLeftCorner<9, 9>() * pre->cov *
      factor.squareRootInformation().topLeftCorner<9, 9>().transpose();
  EXPECT_LT((normalized - Eigen::Matrix<double, 9, 9>::Identity()).norm(), 1e-8);

  KeyFrameState biased = trajectory.state_i;
  biased.bg.x() += 0.01;
  double bg_residual[15];
  ASSERT_TRUE(factor.Evaluate(biased, trajectory.state_j, bg_residual));
  EXPECT_NEAR(bg_residual[9], -0.01 / (params.bias_gyro_noise * std::sqrt(dt)),
              1e-8);
}

TEST(ImuFactor, CeresRecoversAdjacentKeyframeState) {
  const Vector3d gravity(0.0, 0.0, -9.81);
  auto truth = makeConsistentTrajectory(0.005, 0.5);
  PreintParams params = testParams();
  auto pre = std::make_shared<Preintegration>(
      params, truth.state_i.bg, truth.state_i.ba);
  ASSERT_TRUE(pre->integrate(truth.samples));

  KeyFrameState initial_i = truth.state_i;
  KeyFrameState initial_j = truth.state_j;
  const Eigen::Matrix<double, 6, 1> perturbation =
      (Eigen::Matrix<double, 6, 1>() << 0.04, -0.03, 0.02,
       0.12, -0.08, 0.06).finished();
  initial_j.T_wi = applyWorldPerturbation(initial_j.T_wi, perturbation);
  initial_j.v += Vector3d(0.08, -0.05, 0.04);
  initial_j.bg += Vector3d(0.008, -0.006, 0.004);
  initial_j.ba += Vector3d(-0.02, 0.015, 0.01);

  double pose_i[7], pose_j[7];
  poseToParameters(initial_i.T_wi, pose_i);
  poseToParameters(initial_j.T_wi, pose_j);
  double* vi = initial_i.v.data();
  double* bgi = initial_i.bg.data();
  double* bai = initial_i.ba.data();
  double* vj = initial_j.v.data();
  double* bgj = initial_j.bg.data();
  double* baj = initial_j.ba.data();

  ceres::Problem problem;
  ceres::CostFunction* cost = ImuFactor::Create(pre, gravity, true);
  problem.AddResidualBlock(cost, nullptr, pose_i, vi, bgi, bai,
                           pose_j, vj, bgj, baj);
  problem.SetParameterization(pose_i, new WorldPoseParameterization());
  problem.SetParameterization(pose_j, new WorldPoseParameterization());
  problem.SetParameterBlockConstant(pose_i);
  problem.SetParameterBlockConstant(vi);
  problem.SetParameterBlockConstant(bgi);
  problem.SetParameterBlockConstant(bai);

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.max_num_iterations = 60;
  options.num_threads = 1;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  ASSERT_TRUE(summary.IsSolutionUsable()) << summary.FullReport();

  const Pose3d optimized_j = poseFromParameters(pose_j);
  EXPECT_LT(rotationError(truth.state_j.T_wi.linear(), optimized_j.linear()), 2e-6);
  EXPECT_LT((truth.state_j.T_wi.translation() - optimized_j.translation()).norm(), 2e-5);
  EXPECT_LT((truth.state_j.v - initial_j.v).norm(), 2e-5);
  EXPECT_LT((truth.state_j.bg - initial_j.bg).norm(), 2e-6);
  EXPECT_LT((truth.state_j.ba - initial_j.ba).norm(), 2e-5);
}

TEST(ImuBaIntegration, OptimizerWiresRangeFactorsAndDiagnostics) {
  const Vector3d gravity(0.0, 0.0, -9.81);
  auto truth = makeConsistentTrajectory(
      0.005, 0.5, Vector3d::Zero(), Vector3d::Zero());
  BaInput input;
  input.states = {truth.state_i, truth.state_j};
  input.states[1].T_wi = applyWorldPerturbation(
      input.states[1].T_wi,
      (Eigen::Matrix<double, 6, 1>() << 0.01, -0.01, 0.005,
       0.04, -0.03, 0.02).finished());
  input.states[1].v += Vector3d(0.03, -0.02, 0.02);
  input.imu_samples = truth.samples;

  MappingConfig config;
  config.optimization.use_imu = true;
  config.optimization.use_lidar = false;
  config.optimization.use_visual = false;
  config.optimization.use_photometric = false;
  config.optimization.fix_first_pose = true;
  config.optimization.max_iterations = 60;
  config.optimization.num_threads = 1;
  config.time.max_imu_gap_s = 0.05;
  Calibration calibration;
  LocalBundleAdjuster adjuster;
  BaReport report = adjuster.optimize(config, calibration, &input);
  ASSERT_TRUE(report.ok) << report.message;
  EXPECT_EQ(report.imu_residuals, 1);
  ASSERT_EQ(report.imu_intervals.size(), 1u);
  EXPECT_TRUE(report.imu_intervals[0]["ok"].get<bool>());
  EXPECT_EQ(report.imu_initialization["gravity_sample_count"].get<int>(), 101);
  EXPECT_NEAR(report.imu_initialization["gravity_w_m_s2"][2].get<double>(),
              -9.81, 1e-12);
  EXPECT_TRUE(report.imu_bias_linearization.contains("max_initial_to_final_dbg_rad_s"));
  EXPECT_TRUE(report.imu_bias_linearization.contains("max_initial_to_final_dba_m_s2"));
  EXPECT_LT((input.states[1].T_wi.translation() - truth.state_j.T_wi.translation()).norm(),
            2e-5);
  EXPECT_LT((input.states[1].v - truth.state_j.v).norm(), 2e-5);

  // A missing endpoint must be reported as an uncovered/failed interval and
  // must not silently create an IMU constraint.
  BaInput missing = input;
  missing.states = {truth.state_i, truth.state_j};
  missing.imu_samples.pop_back();
  BaReport missing_report = adjuster.optimize(config, calibration, &missing);
  EXPECT_EQ(missing_report.imu_residuals, 0);
  ASSERT_EQ(missing_report.imu_intervals.size(), 1u);
  EXPECT_FALSE(missing_report.imu_intervals[0]["ok"].get<bool>());
  EXPECT_EQ(missing_report.imu_intervals[0]["status"].get<int>(),
            static_cast<int>(PreintegrationStatus::kMissingCoverage));
}

TEST(ImuFactor, SeparateBiasRandomWalkDoesNotDuplicateRows) {
  const double dt = 0.5;
  const double bg_noise = 2e-4;
  const double ba_noise = 3e-3;
  BiasRandomWalkFactor6 factor(dt, bg_noise, ba_noise);
  const Vector3d bgi(0.1, 0.2, -0.1);
  const Vector3d bai(0.3, -0.2, 0.4);
  const Vector3d bgj = bgi + Vector3d(0.01, -0.02, 0.03);
  const Vector3d baj = bai + Vector3d(-0.04, 0.05, 0.02);
  double residual[6];
  ASSERT_TRUE(factor(bgi.data(), bai.data(), bgj.data(), baj.data(), residual));
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(residual[k], (bgj[k] - bgi[k]) / (bg_noise * std::sqrt(dt)), 1e-12);
    EXPECT_NEAR(residual[3 + k], (baj[k] - bai[k]) / (ba_noise * std::sqrt(dt)), 1e-12);
  }

  auto trajectory = makeConsistentTrajectory();
  PreintParams params = testParams();
  auto pre = std::make_shared<Preintegration>(
      params, trajectory.state_i.bg, trajectory.state_i.ba);
  ASSERT_TRUE(pre->integrate(trajectory.samples));
  ImuFactor motion_only(pre, Vector3d(0, 0, -9.81), false);
  const double bg_info_norm =
      motion_only.squareRootInformation().block<3, 3>(9, 9).norm();
  const double ba_info_norm =
      motion_only.squareRootInformation().block<3, 3>(12, 12).norm();
  EXPECT_EQ(bg_info_norm, 0.0);
  EXPECT_EQ(ba_info_norm, 0.0);
}

}  // namespace
}  // namespace super_livo_mapping_e
