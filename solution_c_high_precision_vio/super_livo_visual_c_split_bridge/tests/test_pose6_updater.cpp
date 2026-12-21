#include <gtest/gtest.h>

#include "super_livo_visual_c_split_bridge/fl2_pose6_updater.hpp"

using super_livo_c_split::Fl2Pose6Options;
using super_livo_c_split::Fl2Pose6State;
using super_livo_c_split::applyFl2Pose6Factor;
using Msg = fast_livo_split_msgs::msg::VisualFactor;

namespace {

Msg makePoseFactor(double stamp = 10.0) {
  Msg f;
  f.schema_version = Msg::SCHEMA_VERSION;
  f.sequence = 1;
  f.source = "test";
  f.stamp = stamp;
  f.kind = Msg::KIND_POSE_6D;
  f.body_frame = "imu";
  f.pose_wb = fast_livo_split::toMsg(Eigen::Isometry3d::Identity());
  f.factor_convention = "T_target=T_delta*T_current";
  f.max_age_s = 0.2;
  for (int i = 0; i < 6; ++i) f.h[i * 6 + i] = i < 3 ? 400.0 : 100.0;
  return f;
}

Fl2Pose6State makeState() {
  Fl2Pose6State s;
  s.T_wi.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
  s.velocity = Eigen::Vector3d(0.2, -0.1, 0.05);
  s.bias_gyro = Eigen::Vector3d(0.01, 0.02, -0.01);
  s.bias_accel = Eigen::Vector3d(0.1, -0.2, 0.3);
  s.gravity = Eigen::Vector3d(0, 0, -9.8);
  s.exposure = 1.25;
  for (int i = 0; i < 19; ++i) {
    for (int j = 0; j < 19; ++j) {
      s.cov(i, j) = (i == j) ? (i < 6 ? 0.01 : 0.002) : 0.0001 * (i + j + 1);
    }
  }
  s.cov = 0.5 * (s.cov + s.cov.transpose());
  return s;
}

void expectNonPoseUnchanged(const Fl2Pose6State& before, const Fl2Pose6State& after) {
  EXPECT_TRUE(before.velocity.isApprox(after.velocity));
  EXPECT_TRUE(before.bias_gyro.isApprox(after.bias_gyro));
  EXPECT_TRUE(before.bias_accel.isApprox(after.bias_accel));
  EXPECT_TRUE(before.gravity.isApprox(after.gravity));
  EXPECT_DOUBLE_EQ(before.exposure, after.exposure);
}

}  // namespace

TEST(Fl2Pose6Updater, ZeroResidualDoesNotWriteStateOrCovariance) {
  auto state = makeState();
  const auto before = state;
  auto factor = makePoseFactor();
  auto result = applyFl2Pose6Factor(factor, 10.0, state);
  EXPECT_FALSE(result.applied);
  EXPECT_EQ(result.reason, "zero_residual");
  EXPECT_TRUE(state.T_wi.matrix().isApprox(before.T_wi.matrix()));
  EXPECT_TRUE(state.cov.isApprox(before.cov));
  expectNonPoseUnchanged(before, state);
}

TEST(Fl2Pose6Updater, TranslationCorrectionReducesErrorAndKeepsOtherStates) {
  auto state = makeState();
  const auto before = state;
  auto factor = makePoseFactor();
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
  delta.translation() = Eigen::Vector3d(0.02, -0.01, 0.005);
  factor.pose_wb = fast_livo_split::toMsg(delta);
  auto result = applyFl2Pose6Factor(factor, 10.0, state);
  ASSERT_TRUE(result.applied) << result.reason;
  const Eigen::Vector3d target = before.T_wi.translation() + delta.translation();
  const double e0 = (before.T_wi.translation() - target).norm();
  const double e1 = (state.T_wi.translation() - target).norm();
  EXPECT_LT(e1, e0);
  EXPECT_GT(result.dx.tail<3>().norm(), 0.0);
  EXPECT_TRUE(state.cov.allFinite());
  EXPECT_TRUE(state.cov.isApprox(state.cov.transpose(), 1e-10));
  expectNonPoseUnchanged(before, state);
}

TEST(Fl2Pose6Updater, RotationCorrectionUsesRightPerturbation) {
  auto state = makeState();
  const auto before = state;
  auto factor = makePoseFactor();
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
  delta.linear() = Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  factor.pose_wb = fast_livo_split::toMsg(delta);
  auto result = applyFl2Pose6Factor(factor, 10.0, state);
  ASSERT_TRUE(result.applied) << result.reason;
  EXPECT_GT(result.dx.head<3>().z(), 0.0);
  const Eigen::Matrix3d expected =
      before.T_wi.linear() * super_livo_c_split::expRotation(result.dx.head<3>());
  EXPECT_TRUE(state.T_wi.linear().isApprox(expected, 1e-12));
  expectNonPoseUnchanged(before, state);
}

TEST(Fl2Pose6Updater, ReprojectionCorrectionReducesPixelResidual) {
  auto state = makeState();
  state.T_wi = Eigen::Isometry3d::Identity();
  state.cov = super_livo_c_split::Cov19::Identity() * 0.01;
  auto factor = makePoseFactor();
  factor.kind = Msg::KIND_REPROJECTION_M;
  factor.quality = 1.0;
  factor.pose_bc = fast_livo_split::toMsg(Eigen::Isometry3d::Identity());
  factor.fx = factor.fy = 500.0;
  factor.cx = 320.0;
  factor.cy = 256.0;
  factor.min_observations = 4;  // gate counts residual rows: 8 points -> 16 rows
  factor.observations.clear();

  // Eight fixed world points. Measurements correspond to identity; starting
  // at x=-2cm should move toward identity and reduce pixel residual.
  const Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3d p_w(0.15 * (i % 4) - 0.25,
                              0.08 * (i / 4) - 0.04, 5.0 + 0.2 * (i % 3));
    const Eigen::Vector3d pc = T_true.inverse() * p_w;
    fast_livo_split_msgs::msg::VisualObservation obs;
    obs.point_w.x = p_w.x();
    obs.point_w.y = p_w.y();
    obs.point_w.z = p_w.z();
    obs.u = 500.0 * pc.x() / pc.z() + 320.0;
    obs.v = 500.0 * pc.y() / pc.z() + 256.0;
    obs.stamp = factor.stamp;
    obs.host_stamp = factor.stamp;
    obs.weight = 1.0;
    obs.variance = 0.25;
    obs.valid = true;
    factor.observations.push_back(obs);
  }
  state.T_wi.translation().x() = -0.02;
  // Observations above already correspond to the desired identity pose.
  const double e0 = state.T_wi.translation().x();
  auto result = applyFl2Pose6Factor(factor, 10.0, state);
  ASSERT_TRUE(result.applied) << result.reason;
  EXPECT_GT(state.T_wi.translation().x(), e0);
  EXPECT_LT(std::abs(state.T_wi.translation().x()), 0.02);
}

TEST(Fl2Pose6Updater, RepeatedSequenceIsIdempotentAtHostBoundary) {
  auto state = makeState();
  auto factor = makePoseFactor();
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
  delta.translation() = Eigen::Vector3d(0.02, -0.01, 0.005);
  factor.pose_wb = fast_livo_split::toMsg(delta);

  super_livo_c_split::Fl2SequenceGate gate;
  auto consume = [&](const Msg& msg, Fl2Pose6State& host_state) {
    if (gate.duplicate(msg.sequence)) return false;
    auto result = applyFl2Pose6Factor(msg, 10.0, host_state);
    if (result.reason != "future_stamp") gate.consume(msg.sequence);
    return result.applied;
  };

  ASSERT_TRUE(consume(factor, state));
  const auto after_first = state;
  EXPECT_FALSE(consume(factor, state));
  EXPECT_EQ(gate.last_consumed(), factor.sequence);
  EXPECT_TRUE(state.T_wi.matrix().isApprox(after_first.T_wi.matrix()));
  EXPECT_TRUE(state.cov.isApprox(after_first.cov));

  auto future = makePoseFactor(10.1);
  EXPECT_FALSE(consume(future, state));
  EXPECT_EQ(gate.last_consumed(), factor.sequence);
  gate.consume(future.sequence);
  EXPECT_TRUE(gate.duplicate(future.sequence));
}

TEST(Fl2Pose6Updater, RejectsStaleWrongFrameNaNAndLargeCorrection) {
  const auto original = makeState();
  auto factor = makePoseFactor();
  factor.pose_wb.position.x = 0.2;

  auto state = original;
  EXPECT_EQ(applyFl2Pose6Factor(factor, 10.5, state).reason, "stale_or_clock");
  EXPECT_TRUE(state.T_wi.matrix().isApprox(original.T_wi.matrix()));

  state = original;
  factor = makePoseFactor();
  factor.body_frame = "lidar";
  EXPECT_EQ(applyFl2Pose6Factor(factor, 10.0, state).reason, "body_frame_mismatch");

  state = original;
  factor = makePoseFactor();
  factor.h[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(applyFl2Pose6Factor(factor, 10.0, state).applied);
  EXPECT_TRUE(state.cov.isApprox(original.cov));

  state = original;
  factor = makePoseFactor();
  factor.pose_wb.position.x = 1.0;
  EXPECT_EQ(applyFl2Pose6Factor(factor, 10.0, state).reason,
            "update_limit_exceeded");
  EXPECT_TRUE(state.T_wi.matrix().isApprox(original.T_wi.matrix()));
  EXPECT_TRUE(state.cov.isApprox(original.cov));
}
