#include <cmath>
#include <memory>

#include <gtest/gtest.h>

#include "lio/ESKF.h"
#include "super_livo_visual_c/bridge/lio_factor_bridge.hpp"

namespace {

LI2Sup::SysState makeState(double stamp) {
  return LI2Sup::SysState(stamp);
}

superlivo_c::ReprojectionObservation makeObsForBridge() {
  superlivo_c::ReprojectionObservation obs;
  obs.stamp = 100.0;
  obs.host_stamp = 99.0;
  obs.bearing = Eigen::Vector3d::UnitZ();
  obs.rho = 0.2;
  obs.quality = 1.0;
  obs.scale_valid = true;
  return obs;
}

TEST(CVisualEskfUpdate, ZeroResidualDoesNotChangePose) {
  LI2Sup::ESKF::Options options;
  options.num_iterations_ = 2;
  LI2Sup::ESKF eskf(options);
  eskf.SetInitialConditions(options, BASIC::V3::Zero(), BASIC::V3::Zero());
  eskf.SetX(makeState(100.0));

  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(40, 18);
  Eigen::VectorXd r = Eigen::VectorXd::Zero(40);
  Eigen::MatrixXd Rm = Eigen::MatrixXd::Identity(40, 40);
  const bool ok = eskf.UpdateObserveFull(
      [&](const LI2Sup::ESKF::KFState&, Eigen::MatrixXd& Ho,
          Eigen::VectorXd& ro, Eigen::MatrixXd& Ro) {
        Ho = H;
        ro = r;
        Ro = Rm;
      });
  ASSERT_TRUE(ok);
  const auto pose = eskf.GetSE3();
  EXPECT_LT(pose.t_.cast<double>().norm(), 1e-12);
  EXPECT_LT(Eigen::Quaterniond(pose.R_.cast<double>()).angularDistance(
                Eigen::Quaterniond::Identity()),
            1e-10);
}

TEST(CVisualEskfUpdate, TranslationResidualMovesInReducingDirection) {
  LI2Sup::ESKF::Options options;
  options.num_iterations_ = 4;
  options.quit_eps_ = 1e-9;
  LI2Sup::ESKF eskf(options);
  eskf.SetInitialConditions(options, BASIC::V3::Zero(), BASIC::V3::Zero());
  eskf.SetX(makeState(100.0));

  // One point straight ahead at 5m. Measured u is 20px to the right of the
  // predicted center, so z-h=-20px and the filter should translate left in
  // camera x to reduce u.
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 18);
  H(0, 3) = 646.0 / 5.0;  // p_world.x: state position columns 3,4,5; R=I
  Eigen::VectorXd r(2);
  r << -20.0, 0.0;
  Eigen::MatrixXd Rm = Eigen::MatrixXd::Identity(2, 2) * 4.0;
  ASSERT_TRUE(eskf.UpdateObserveFull(
      [&](const LI2Sup::ESKF::KFState&, Eigen::MatrixXd& Ho,
          Eigen::VectorXd& ro, Eigen::MatrixXd& Ro) {
        Ho = H;
        ro = r;
        Ro = Rm;
      }));
  const auto p = eskf.GetSE3().t_.cast<double>();
  EXPECT_LT(p.x(), 0.0);
  EXPECT_LT(std::abs(p.y()), 1e-9);
  EXPECT_LT(std::abs(p.z()), 1e-9);
}

TEST(CVisualEskfUpdate, RotationResidualMovesInReducingDirection) {
  LI2Sup::ESKF::Options options;
  options.num_iterations_ = 4;
  options.quit_eps_ = 1e-9;
  LI2Sup::ESKF eskf(options);
  eskf.SetInitialConditions(options, BASIC::V3::Zero(), BASIC::V3::Zero());
  eskf.SetX(makeState(100.0));

  superlivo_c::LioPoseHistory history;
  history.add(99.0, Eigen::Isometry3d::Identity());
  history.add(100.0, Eigen::Isometry3d::Identity());
  superlivo_c::FactorSnapshot snapshot;
  snapshot.stamp = 100.0;
  snapshot.tracking_valid = true;
  snapshot.scale_valid = true;
  for (int i = 0; i < 20; ++i) {
    auto obs = makeObsForBridge();
    obs.stamp = 100.0;
    obs.host_stamp = 99.0;
    obs.bearing = Eigen::Vector3d(0.0, 0.2, 1.0).normalized();
    // Measured 10 px below the prediction for every point.
    const double y = 5.0 * obs.bearing.y() / obs.bearing.z();
    obs.uv = Eigen::Vector2d(320.0, 256.0 + 646.0 * y / 5.0 + 10.0);
    snapshot.observations.push_back(obs);
  }
  superlivo_c::LioBridgeOptions bo;
  bo.enabled = true;
  bo.min_observations = 20;
  bo.max_factors_per_update = 20;
  auto factor = superlivo_c::buildLioVisualFactor(
      snapshot, history, Eigen::Isometry3d::Identity(), 100.0,
      Eigen::Isometry3d::Identity(), 646, 646, 320, 256, bo);
  ASSERT_TRUE(factor.valid);
  ASSERT_EQ(factor.items.size(), 20u);

  ASSERT_TRUE(eskf.UpdateObserveFull(
      [&](const LI2Sup::ESKF::KFState& kf, Eigen::MatrixXd& H,
          Eigen::VectorXd& r, Eigen::MatrixXd& Rm) {
        const int m = static_cast<int>(factor.items.size()) * 2;
        H.resize(m, 18);
        r.resize(m);
        Rm = Eigen::MatrixXd::Identity(m, m);
        H.setZero();
        for (int i = 0; i < static_cast<int>(factor.items.size()); ++i) {
          // At the identity, use the already validated analytic Jacobian and
          // z-h=-residual. This isolates ESKF sign/state layout from gating.
          const auto& item = factor.items[i];
          Eigen::Vector2d uv;
          Eigen::Matrix<double, 2, 6> J;
          Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();
          T_current.linear() = kf.pose.R_.cast<double>();
          T_current.translation() = kf.pose.t_.cast<double>();
          ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
              T_current, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
              item.observation.bearing, item.observation.rho,
              646, 646, 320, 256, uv, &J));
          H.block<2, 3>(2 * i, 0) = J.block<2, 3>(0, 0);
          H.block<2, 3>(2 * i, 3) = J.block<2, 3>(0, 3);
          r.segment<2>(2 * i) = -(uv - item.observation.uv) * item.sqrt_information;
          H.middleRows<2>(2 * i) *= item.sqrt_information;
        }
      }));
  const Eigen::Quaterniond q(eskf.GetSE3().R_.cast<double>());
  const Eigen::AngleAxisd aa(q);
  const Eigen::Vector3d rot = aa.axis() * aa.angle();
  EXPECT_GT(rot.x(), 0.0);
  EXPECT_LT(std::abs(rot.y()), 1e-6);
  EXPECT_LT(std::abs(rot.z()), 1e-6);
}

}  // namespace
