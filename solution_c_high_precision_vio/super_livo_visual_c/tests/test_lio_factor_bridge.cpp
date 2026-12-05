#include <gtest/gtest.h>

#include "super_livo_visual_c/bridge/lio_factor_bridge.hpp"

namespace {

using Eigen::Isometry3d;

Isometry3d identity() { return Isometry3d::Identity(); }

superlivo_c::ReprojectionObservation makeObs(double stamp, double host_stamp,
                                             const Eigen::Vector2d& uv) {
  superlivo_c::ReprojectionObservation o;
  o.stamp = stamp;
  o.host_stamp = host_stamp;
  o.uv = uv;
  o.bearing = Eigen::Vector3d(0, 0, 1);
  o.rho = 0.2;  // 5 m
  o.quality = 1.0;
  o.scale_valid = true;
  return o;
}

TEST(LioFactorBridgeTest, HostInterpolationRejectsOutOfRangeAndOutOfOrder) {
  superlivo_c::LioPoseHistory history(10.0);
  history.add(1.0, identity());
  Eigen::Isometry3d T = identity();
  EXPECT_FALSE(history.interpolate(1.0, T));  // need two bracketing samples
  history.add(2.0, identity());
  EXPECT_TRUE(history.interpolate(1.5, T));
  EXPECT_FALSE(history.interpolate(0.5, T));
  EXPECT_FALSE(history.interpolate(2.5, T));
  EXPECT_TRUE(history.interpolate(2.5, T, true));
  EXPECT_TRUE(history.interpolate(0.5, T, true));
  history.add(1.8, identity());
  EXPECT_EQ(history.outOfOrder(), 1u);
}

TEST(LioFactorBridgeTest, DisabledOrTooFewObservationsProducesZeroUpdate) {
  superlivo_c::LioPoseHistory history;
  history.add(0.0, identity());
  history.add(1.0, identity());
  superlivo_c::FactorSnapshot snapshot;
  snapshot.stamp = 0.5;
  snapshot.tracking_valid = true;
  snapshot.scale_valid = true;
  snapshot.observations.push_back(makeObs(0.5, 0.0, {320, 256}));

  superlivo_c::LioBridgeOptions opt;
  opt.enabled = false;
  auto factor = superlivo_c::buildLioVisualFactor(
      snapshot, history, identity(), 0.5, identity(),
      646, 646, 320, 256, opt);
  EXPECT_FALSE(factor.valid);
  EXPECT_EQ(factor.used, 0);
  EXPECT_TRUE(factor.H.isZero(0.0));
  EXPECT_TRUE(factor.b.isZero(0.0));

  opt.enabled = true;
  opt.min_observations = 20;
  factor = superlivo_c::buildLioVisualFactor(
      snapshot, history, identity(), 0.5, identity(),
      646, 646, 320, 256, opt);
  EXPECT_FALSE(factor.valid);
  EXPECT_EQ(factor.used, 0);
}

TEST(LioFactorBridgeTest, ExternalDepthMissIsRejectedWithoutVioFallback) {
  superlivo_c::LioPoseHistory history;
  history.add(0.0, identity());
  history.add(1.0, identity());
  superlivo_c::FactorSnapshot snapshot;
  snapshot.stamp = 0.5;
  snapshot.tracking_valid = true;
  snapshot.scale_valid = true;
  auto obs = makeObs(0.5, 0.0, {320, 256});
  obs.depth_valid = false;
  snapshot.observations.push_back(obs);
  superlivo_c::LioBridgeOptions opt;
  opt.enabled = true;
  opt.min_observations = 1;
  opt.use_external_host_depth = true;
  auto factor = superlivo_c::buildLioVisualFactor(
      snapshot, history, identity(), 0.5, identity(),
      646, 646, 320, 256, opt);
  EXPECT_FALSE(factor.valid);
  EXPECT_EQ(factor.stats.count("metric_depth_unavailable"), 1u);
  EXPECT_EQ(factor.used, 0);

  // External metric depth does not depend on VIO alignment state.
  auto hit = snapshot.observations.front();
  hit.depth_valid = true;
  hit.uv = {320, 256};
  snapshot.observations[0] = hit;
  snapshot.scale_valid = false;
  factor = superlivo_c::buildLioVisualFactor(
      snapshot, history, identity(), 0.5, identity(),
      646, 646, 320, 256, opt);
  EXPECT_EQ(factor.stats.count("scale_invalid"), 0u);
}

TEST(LioFactorBridgeTest, ZeroResidualHasZeroGradientAndValidInformation) {
  superlivo_c::LioPoseHistory history;
  history.add(0.0, identity());
  history.add(1.0, identity());
  superlivo_c::FactorSnapshot snapshot;
  snapshot.stamp = 0.5;
  snapshot.tracking_valid = true;
  snapshot.scale_valid = true;
  for (int i = 0; i < 20; ++i) {
    auto obs = makeObs(0.5, 0.0, {320 + i * 3, 256});
    obs.bearing = Eigen::Vector3d((i - 10) * 0.01, 0, 1).normalized();
    // All points share depth 5m, so measured uv must equal the projection at
    // the identity current/host pose for each bearing.
    const double x = obs.bearing.x() / obs.bearing.z() * 5.0;
    const double u = 646.0 * x / 5.0 + 320.0;
    obs.uv = Eigen::Vector2d(u, 256);
    snapshot.observations.push_back(obs);
  }
  superlivo_c::LioBridgeOptions opt;
  opt.enabled = true;
  opt.min_observations = 20;
  opt.max_factors_per_update = 20;
  auto factor = superlivo_c::buildLioVisualFactor(
      snapshot, history, identity(), 0.5, identity(),
      646, 646, 320, 256, opt);
  ASSERT_TRUE(factor.valid);
  EXPECT_EQ(factor.used, 20);
  EXPECT_TRUE(factor.b.allFinite());
  EXPECT_LT(factor.b.norm(), 1e-9);
  const double h_norm = factor.H.block<6, 6>(0, 0).norm();
  EXPECT_GT(h_norm, 0.0);
  // Other ESKF state columns must remain untouched.
  EXPECT_TRUE((factor.H.block(0, 6, 18, 12).isZero(0.0)));
  EXPECT_TRUE((factor.H.block(6, 0, 12, 18).isZero(0.0)));
}

}  // namespace
