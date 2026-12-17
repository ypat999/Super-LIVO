#include <cmath>
#include <cstdio>

#include <gtest/gtest.h>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

using namespace super_livo_mapping_e;

TEST(SE3, ExpLogRoundTripAndInverse) {
  Eigen::Matrix<double, 6, 1> xi;
  xi << 0.2, -0.1, 0.05, 0.4, -0.2, 0.7;
  const Pose3d T = expSE3(xi);
  EXPECT_TRUE(logSO3(expSO3(Vector3d(0.2, -0.1, 0.05))).isApprox(
      Vector3d(0.2, -0.1, 0.05), 1e-10));
  const Pose3d TT = expSE3(logSE3(T));
  EXPECT_LT((T.matrix() - TT.matrix()).norm(), 1e-10);
  EXPECT_NEAR((T * T.inverse()).matrix().norm(), 2.0, 1e-12);
  EXPECT_TRUE((T * T.inverse()).matrix().isApprox(Pose3d::Identity().matrix(), 1e-12));
}

TEST(SE3, WorldPerturbationTranslationOnly) {
  const Pose3d T = expSE3((Eigen::Matrix<double, 6, 1>() << 0.2, 0.1, 0, 1, 2, 3).finished());
  Eigen::Matrix<double, 6, 1> dx = Eigen::Matrix<double, 6, 1>::Zero();
  dx.tail<3>() = Vector3d(0.3, -0.2, 0.1);
  const Pose3d U = applyWorldPerturbation(T, dx);
  EXPECT_TRUE(U.linear().isApprox(T.linear(), 1e-12));
  EXPECT_TRUE(U.translation().isApprox(T.translation() + dx.tail<3>(), 1e-12));
}

TEST(Trajectory, InterpolatesKnownMotionAndRejectsGap) {
  std::vector<KeyFrameState> states(2);
  states[0].id = 0; states[0].stamp = 0;
  states[1].id = 1; states[1].stamp = 10;
  states[0].T_wi = Pose3d::Identity();
  states[1].T_wi = makePose(Matrix3d::Identity(), Vector3d(10, 0, 0));
  TrajectoryEvaluator traj(states);
  Pose3d T;
  TrajectoryQueryOptions normal_options;
  normal_options.max_interpolation_gap_s = 20.0;
  ASSERT_EQ(traj.query(5, &T, normal_options), TrajectoryQueryStatus::kOk);
  EXPECT_NEAR(T.translation().x(), 5.0, 1e-9);
  TrajectoryQueryOptions options;
  options.max_interpolation_gap_s = 1.0;
  EXPECT_EQ(traj.query(5, &T, options), TrajectoryQueryStatus::kGap);
  EXPECT_EQ(traj.query(-1, &T), TrajectoryQueryStatus::kBeforeStart);
  EXPECT_EQ(traj.query(11, &T), TrajectoryQueryStatus::kAfterEnd);
}

TEST(Trajectory, TumRoundTripAndLidarOrigin) {
  const std::string path = "/tmp/e_tum_roundtrip.txt";
  std::vector<KeyFrameState> states(1);
  states[0].stamp = 1.25;
  states[0].T_wi = makePose(expSO3(Vector3d(0, 0, 0.2)), Vector3d(1, 2, 3));
  const Pose3d T_il = makePose(Matrix3d::Identity(), Vector3d(0.1, 0.2, 0.3));
  ASSERT_TRUE(writeTum(path, states, true, T_il));
  std::vector<KeyFrameState> loaded;
  TumIoOptions opt;
  opt.input_is_lidar_origin = true;
  opt.T_il = T_il;
  ASSERT_TRUE(readTum(path, &loaded, nullptr, opt));
  ASSERT_EQ(loaded.size(), 1u);
  EXPECT_TRUE(loaded[0].T_wi.matrix().isApprox(states[0].T_wi.matrix(), 1e-10));
  std::remove(path.c_str());
}

TEST(PoseParameterization, PlusMatchesWorldLeft) {
  double x[7], xp[7];
  const Pose3d T = makePose(expSO3(Vector3d(0.1, 0.2, -0.1)), Vector3d(1, 2, 3));
  poseToParameters(T, x);
  WorldPoseParameterization param;
  double delta[6] = {0.01, -0.02, 0.03, 0.4, 0.5, -0.2};
  ASSERT_TRUE(param.Plus(x, delta, xp));
  const Pose3d actual = poseFromParameters(xp);
  const Pose3d expected = applyWorldPerturbation(T, Eigen::Map<Eigen::Matrix<double, 6, 1>>(delta));
  EXPECT_TRUE(actual.matrix().isApprox(expected.matrix(), 1e-10));
}

TEST(PoseParameterization, TranslationOnlyPreservesQuaternionAndUpdatesPosition) {
  double x[7], xp[7];
  const Pose3d T = makePose(expSO3(Vector3d(0.1, 0.2, -0.1)), Vector3d(1, 2, 3));
  poseToParameters(T, x);
  TranslationOnlyPoseParameterization param;
  const double delta[3] = {0.4, 0.5, -0.2};
  ASSERT_TRUE(param.Plus(x, delta, xp));
  for (int i = 0; i < 4; ++i) EXPECT_EQ(xp[i], x[i]);
  EXPECT_NEAR(xp[4], 1.4, 1e-12);
  EXPECT_NEAR(xp[5], 2.5, 1e-12);
  EXPECT_NEAR(xp[6], 2.8, 1e-12);
  EXPECT_EQ(param.LocalSize(), 3);
  Eigen::Matrix<double, 7, 3, Eigen::RowMajor> J;
  ASSERT_TRUE(param.ComputeJacobian(x, J.data()));
  const Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
  EXPECT_TRUE((J.block<3, 3>(4, 0).isApprox(expected)));
  EXPECT_EQ(J.topRows<4>().norm(), 0.0);
}
