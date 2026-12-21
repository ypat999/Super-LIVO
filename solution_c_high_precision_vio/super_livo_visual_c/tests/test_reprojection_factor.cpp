#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "super_livo_visual_c/factor/reprojection_factor.hpp"

namespace {

using Eigen::Isometry3d;

Eigen::Isometry3d pose(const Eigen::Vector3d& p, const Eigen::Vector3d& rot_deg) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = p;
  T.linear() = (Eigen::AngleAxisd(rot_deg.z() * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(rot_deg.y() * M_PI / 180.0, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(rot_deg.x() * M_PI / 180.0, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  return T;
}

Eigen::Isometry3d extrinsic() {
  // Non-identity camera->IMU transform to exercise the lever-arm chain.
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(37.0 * M_PI / 180.0, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(11.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  T.translation() = Eigen::Vector3d(0.067, 0.041, 0.076);
  return T;
}

struct Fixture {
  Eigen::Isometry3d T_wi;
  Eigen::Isometry3d T_host;
  Eigen::Isometry3d T_ic;
  Eigen::Vector3d bearing;
  double rho;
};

std::vector<Fixture> fixtures() {
  return {
      {pose({0.2, -0.1, 0.0}, {5, -3, 12}), pose({0, 0, 0}, {0, 0, 0}), extrinsic(),
       Eigen::Vector3d(0.15, -0.10, 1.0).normalized(), 0.5},
      {pose({1.3, 0.4, -0.2}, {-12, 8, 35}), pose({0.2, 0.1, 0}, {2, 1, -4}), extrinsic(),
       Eigen::Vector3d(-0.3, 0.2, 1.0).normalized(), 0.125},
      {pose({-2.0, 1.1, 0.5}, {25, 15, -40}), pose({-0.5, 0.2, 0.1}, {-8, 4, 10}), extrinsic(),
       Eigen::Vector3d(0.05, 0.25, 1.0).normalized(), 0.05},
  };
}

void perturbPose(Eigen::Isometry3d& T, const Eigen::Matrix<double, 6, 1>& dx) {
  Eigen::AngleAxisd aa(dx.head<3>().norm(),
                       dx.head<3>().norm() < 1e-12 ? Eigen::Vector3d::UnitX()
                                                   : dx.head<3>().normalized());
  T.linear() = T.linear() * aa.toRotationMatrix();
  T.translation() += T.linear() * dx.tail<3>();
}

TEST(ReprojectionFactorTest, JacobianMatchesCentralDifferences) {
  int case_index = 0;
  for (const auto& f : fixtures()) {
    Eigen::Vector2d uv;
    Eigen::Matrix<double, 2, 6> J;
    ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
        f.T_wi, f.T_host, f.T_ic, f.bearing, f.rho,
        646.0, 646.0, 320.0, 256.0, uv, &J));

    for (int k = 0; k < 6; ++k) {
      const double h = 1e-6;
      Eigen::Matrix<double, 6, 1> dx = Eigen::Matrix<double, 6, 1>::Zero();
      dx(k) = h;
      Eigen::Isometry3d T_plus = f.T_wi;
      Eigen::Isometry3d T_minus = f.T_wi;
      perturbPose(T_plus, dx);
      dx(k) = -h;
      perturbPose(T_minus, dx);
      Eigen::Vector2d up, um;
      ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
          T_plus, f.T_host, f.T_ic, f.bearing, f.rho,
          646.0, 646.0, 320.0, 256.0, up));
      ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
          T_minus, f.T_host, f.T_ic, f.bearing, f.rho,
          646.0, 646.0, 320.0, 256.0, um));
      const Eigen::Vector2d numerical = (up - um) / (2.0 * h);
      for (int row = 0; row < 2; ++row) {
        const double exact = J(row, k);
        const double approx = numerical(row);
        const double abs_err = std::abs(exact - approx);
        const double rel_err = abs_err / std::max(1e-12, std::abs(exact));
        EXPECT_TRUE(abs_err <= 1e-6 || rel_err <= 1e-3)
            << "case=" << case_index << " row=" << row << " col=" << k
            << " analytic=" << exact << " numerical=" << approx
            << " abs_err=" << abs_err << " rel_err=" << rel_err;
      }
    }
    ++case_index;
  }
}

TEST(ReprojectionFactorTest, RejectsInvalidRayAndInverseDepthAtEveryEntry) {
  const auto f = fixtures().front();
  Eigen::Vector2d uv;
  Eigen::Vector3d p_c;
  for (const double rho : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(superlivo_c::evaluateHostAnchoredReprojection(
        f.T_wi, f.T_host, f.T_ic, f.bearing, rho, 646.0, 646.0, 320.0, 256.0,
        uv, nullptr, &p_c)) << "rho=" << rho;
  }
  const std::vector<Eigen::Vector3d> invalid_bearings = {
      Eigen::Vector3d::Zero(),
      Eigen::Vector3d::UnitZ() * std::numeric_limits<double>::quiet_NaN(),
      Eigen::Vector3d(1.0, 0.0, 0.0),
      Eigen::Vector3d(0.0, 1.0, -1.0)};
  for (const auto& bearing : invalid_bearings) {
    EXPECT_FALSE(superlivo_c::evaluateHostAnchoredReprojection(
        f.T_wi, f.T_host, f.T_ic, bearing, f.rho, 646.0, 646.0, 320.0, 256.0,
        uv, nullptr, &p_c));
  }

  superlivo_c::ReprojectionGateOptions opt;
  superlivo_c::ReprojectionGateStats stats;
  superlivo_c::ReprojectionObservation obs;
  obs.stamp = 100.0;
  obs.host_stamp = 99.9;
  obs.uv = Eigen::Vector2d(320.0, 256.0);
  obs.bearing = Eigen::Vector3d(0.1, -0.2, 1.0).normalized();
  obs.rho = f.rho;
  obs.scale_valid = true;
  ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
      f.T_wi, f.T_host, f.T_ic, obs.bearing, obs.rho, 646.0, 646.0, 320.0,
      256.0, obs.uv));
  for (const double rho : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
    auto bad = obs;
    bad.rho = rho;
    const auto result = superlivo_c::gateAndLinearizeReprojection(
        bad, f.T_wi, f.T_host, true, f.T_ic, 100.0, 646.0, 646.0, 320.0,
        256.0, opt, &stats);
    EXPECT_FALSE(result.accepted) << "rho=" << rho;
    EXPECT_TRUE(result.reason == "nan_or_nonfinite" ||
                result.reason == "invalid_scale_or_depth")
        << "rho=" << rho << " reason=" << result.reason;
  }
  for (const auto& bearing : {Eigen::Vector3d(1.0, 0.0, 0.0),
                              Eigen::Vector3d(0.0, 1.0, -1.0)}) {

    auto bad = obs;
    bad.bearing = bearing;
    EXPECT_EQ(superlivo_c::gateAndLinearizeReprojection(
                  bad, f.T_wi, f.T_host, true, f.T_ic, 100.0, 646.0, 646.0,
                  320.0, 256.0, opt, &stats)
                  .reason,
              "invalid_scale_or_depth");
  }
}

TEST(ReprojectionFactorTest, SynchronizedMetricScaleLeavesPixelsInvariant) {
  auto f = fixtures().front();
  f.T_host = Eigen::Isometry3d::Identity();
  f.T_ic = Eigen::Isometry3d::Identity();
  f.T_wi = Eigen::Isometry3d::Identity();
  f.T_wi.translation() = Eigen::Vector3d(0.3, -0.1, 0.05);
  const Eigen::Vector3d p_i(0.2, -0.15, 1.0);
  f.bearing = p_i.normalized();
  const double base_rho = 1.0 / p_i.norm();

  for (const double scale : {0.5, 2.0, 7.5}) {
    Eigen::Isometry3d scaled_current = f.T_wi;
    scaled_current.translation() *= scale;
    const double scaled_rho = base_rho / scale;
    Eigen::Vector2d base_uv, scaled_uv;
    Eigen::Vector3d base_p_c, scaled_p_c;
    ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
        f.T_wi, f.T_host, f.T_ic, f.bearing, base_rho, 646.0, 646.0, 320.0,
        256.0, base_uv, nullptr, &base_p_c));
    ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
        scaled_current, f.T_host, f.T_ic, f.bearing, scaled_rho, 646.0, 646.0,
        320.0, 256.0, scaled_uv, nullptr, &scaled_p_c));
    EXPECT_NEAR((scaled_uv - base_uv).norm(), 0.0, 1e-9);
    EXPECT_NEAR(scaled_p_c.norm(), scale * base_p_c.norm(), 1e-10);
    const double base_depth = f.bearing.normalized().z() / base_rho;
    const double scaled_depth = f.bearing.normalized().z() / scaled_rho;
    EXPECT_NEAR(scaled_depth, scale * base_depth, 1e-12);
  }
}

TEST(ReprojectionFactorTest, RejectsInvalidAndStaleObservationsWithCounts) {
  const auto f = fixtures().front();
  superlivo_c::ReprojectionGateOptions opt;
  opt.max_residual_px = 80.0;
  superlivo_c::ReprojectionGateStats stats;
  const double now = 100.0;

  superlivo_c::ReprojectionObservation obs;
  obs.stamp = now;
  obs.host_stamp = 99.0;
  obs.uv = Eigen::Vector2d(320, 256);
  obs.bearing = f.bearing;
  obs.rho = f.rho;
  obs.scale_valid = true;

  // Use the predicted projection as measurement so the baseline is accepted.
  Eigen::Vector2d predicted;
  ASSERT_TRUE(superlivo_c::evaluateHostAnchoredReprojection(
      f.T_wi, f.T_host, f.T_ic, f.bearing, f.rho,
      646.0, 646.0, 320.0, 256.0, predicted));
  obs.uv = predicted;

  auto run = [&](const superlivo_c::ReprojectionObservation& o,
                 bool host_ok = true, double stamp = 0.0) {
    if (stamp == 0.0) stamp = now;
    return superlivo_c::gateAndLinearizeReprojection(
        o, f.T_wi, f.T_host, host_ok, f.T_ic, stamp,
        646.0, 646.0, 320.0, 256.0, opt, &stats);
  };

  EXPECT_TRUE(run(obs).accepted);
  auto bad = obs;
  bad.quality = -1.0;  // unavailable per-point quality: do not fabricate pass
  EXPECT_TRUE(run(bad).accepted);
  bad = obs;
  bad.stamp = now - 1.0;
  EXPECT_EQ(run(bad).reason, "stale");
  bad = obs;
  bad.stamp = now + 1.0;
  EXPECT_EQ(run(bad).reason, "future_or_out_of_order");
  bad = obs;
  bad.uv.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(run(bad).reason, "nan_or_nonfinite");
  bad = obs;
  bad.scale_valid = false;
  EXPECT_EQ(run(bad).reason, "scale_invalid");
  bad = obs;
  bad.rho = 1.0 / 100.0;
  EXPECT_EQ(run(bad).reason, "invalid_scale_or_depth");
  bad = obs;
  bad.quality = 0.0;
  EXPECT_EQ(run(bad).reason, "low_quality");
  bad = obs;
  bad.uv.x() += 500.0;
  EXPECT_EQ(run(bad).reason, "large_residual");
  EXPECT_EQ(run(obs, false).reason, "host_pose_unavailable");

  auto behind = f;
  behind.T_wi = pose({0, 0, 4.0}, {0, 0, 0});
  behind.T_host = Eigen::Isometry3d::Identity();
  superlivo_c::ReprojectionObservation behind_obs = obs;
  behind_obs.uv = Eigen::Vector2d(320, 256);
  EXPECT_EQ(superlivo_c::gateAndLinearizeReprojection(
                behind_obs, behind.T_wi, behind.T_host, true, behind.T_ic, now,
                646, 646, 320, 256, opt, &stats).reason,
            "behind_or_too_close_camera");

  EXPECT_EQ(stats.count("stale"), 1);
  EXPECT_EQ(stats.count("future_or_out_of_order"), 1);
  EXPECT_EQ(stats.count("nan_or_nonfinite"), 1);
  EXPECT_EQ(stats.count("invalid_scale_or_depth"), 1);
  EXPECT_EQ(stats.count("scale_invalid"), 1);
  EXPECT_EQ(stats.count("large_residual"), 1);
  EXPECT_EQ(stats.accepted, 2);  // baseline + unavailable-quality case
  EXPECT_GE(stats.total, 10u);
}

}  // namespace
