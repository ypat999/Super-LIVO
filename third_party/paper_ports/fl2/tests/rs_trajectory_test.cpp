#include "rs_augmented.h"
#include "rs_diagnostics.h"
#include "rs_trajectory.h"

#include <Eigen/Dense>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

using namespace paper_ports::fl2;

namespace {

int failures = 0;
#define CHECK_TRUE(x)                                                          \
  do {                                                                         \
    if (!(x)) {                                                                \
      std::cerr << "CHECK_TRUE failed at " << __FILE__ << ':' << __LINE__      \
                << ": " #x "\n";                                               \
      ++failures;                                                              \
    }                                                                          \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                  \
  do {                                                                         \
    const double va = static_cast<double>(a);                                  \
    const double vb = static_cast<double>(b);                                 \
    if (!std::isfinite(va) || std::abs(va - vb) > (tol)) {                     \
      std::cerr << "CHECK_NEAR failed at " << __FILE__ << ':' << __LINE__      \
                << ": " << va << " vs " << vb << " tol=" << (tol) << '\n';    \
      ++failures;                                                              \
    }                                                                          \
  } while (0)

Mat3 rotX(double a) {
  Mat3 R = Mat3::Identity();
  R(1, 1) = std::cos(a);
  R(1, 2) = -std::sin(a);
  R(2, 1) = std::sin(a);
  R(2, 2) = std::cos(a);
  return R;
}

Trajectory makeTestTrajectory(int intervals = 4) {
  KnotBudget budget;
  budget.kmax = intervals;
  budget.theta_tol_rad = 1e-6;
  budget.d_tol_m = 1e-5;
  budget.dt_min_sec = 0.0;
  MotionSample motion;
  motion.omega_wi_body = Vec3(0.1, -0.05, 0.03);
  motion.accel_world = Vec3(0.2, -0.1, 0.05);
  return makeLocalMotionTrajectory(10.0, 10.04, 10.02, 0.5, rotX(0.3),
                                   Vec3(1.0, 2.0, 3.0), Vec3(0.4, -0.2, 0.1),
                                   motion, 100.0, budget);
}

void testAdaptiveKnots() {
  KnotBudget b;
  b.kmax = 4;
  b.theta_tol_rad = 0.01;
  b.d_tol_m = 0.02;
  b.dt_min_sec = 0.002;
  KnotBuildStats stats;

  auto times = adaptiveKnotTimes(1.0, 1.1, 0.0, 0.0, b, &stats);
  CHECK_TRUE(times.size() >= 2);
  CHECK_NEAR(times.front(), 1.0, 1e-12);
  CHECK_NEAR(times.back(), 1.1, 1e-12);
  CHECK_TRUE(stats.intervals <= b.kmax);
  CHECK_TRUE(!stats.budget_capped);

  b.kmax = 3;
  times = adaptiveKnotTimes(0.0, 1.0, 1000.0, 1000.0, b, &stats);
  CHECK_TRUE(times.size() == 4);
  CHECK_TRUE(stats.budget_capped);
  CHECK_NEAR(times[1] - times[0], 1.0 / 3.0, 1e-12);
  for (size_t i = 1; i < times.size(); ++i) CHECK_TRUE(times[i] > times[i - 1]);

  times = adaptiveKnotTimes(2.0, 2.0, 0.0, 0.0, b, &stats);
  CHECK_TRUE(times.size() == 2);
  times = adaptiveKnotTimes(2.0, 1.0, 0.0, 0.0, b, &stats);
  CHECK_TRUE(times.empty());
}

void testInterpolationAndSegments() {
  auto tr = makeTestTrajectory(4);
  CHECK_TRUE(tr.valid);
  CHECK_TRUE(tr.intervals() == 4);
  PoseSample a, b, mid, end;
  CHECK_TRUE(poseAtS(tr, 0.0, &a));
  CHECK_TRUE(poseAtS(tr, 0.125, &mid));
  CHECK_TRUE(poseAtS(tr, 1.0, &end));
  CHECK_NEAR(a.s, 0.0, 1e-12);
  CHECK_NEAR(a.lambda, 0.0, 1e-12);
  CHECK_NEAR(mid.lambda, 0.5, 1e-12);
  CHECK_NEAR(end.lambda, 1.0, 1e-12);
  CHECK_TRUE(end.p_wi.isApprox(tr.knots.back().p_wi, 1e-12));
  CHECK_TRUE(end.R_wi.isApprox(tr.knots.back().R_wi, 1e-12));

  int segment = -1;
  double lambda = -1.0;
  CHECK_TRUE(locateSegment(tr, 0.25, &segment, &lambda));
  CHECK_TRUE(segment == 1);
  CHECK_NEAR(lambda, 0.0, 1e-10);
  CHECK_TRUE(locateSegment(tr, 0.250001, &segment, &lambda));
  CHECK_TRUE(segment == 1);
  CHECK_TRUE(!locateSegment(tr, 1.1, &segment, &lambda));

  const Mat3 R0 = tr.knots[0].R_wi;
  const Mat3 R1 = tr.knots[1].R_wi;
  CHECK_TRUE(slerpEndpointRotationJacobian(R0, R1, 0.0, false)
                 .isApprox(Mat3::Identity(), 1e-10));
  CHECK_TRUE(slerpEndpointRotationJacobian(R0, R1, 0.0, true).isZero(1e-10));
  CHECK_TRUE(slerpEndpointRotationJacobian(R0, R1, 1.0, false).isZero(1e-10));
  CHECK_TRUE(slerpEndpointRotationJacobian(R0, R1, 1.0, true)
                 .isApprox(Mat3::Identity(), 1e-10));

  for (double s : {0.25, 0.5, 0.75}) {
    const Mat3 D = R0.transpose() * R1;
    const Mat3 R = R0 * so3Exp(s * so3Log(D));
    for (int endpoint = 0; endpoint < 2; ++endpoint) {
      Mat3 numerical = Mat3::Zero();
      const double h = 1e-6;
      for (int col = 0; col < 3; ++col) {
        Vec3 delta = Vec3::Zero();
        delta[col] = h;
        const Mat3 R0p = endpoint == 0 ? R0 * so3Exp(delta) : R0;
        const Mat3 R1p = endpoint == 1 ? R1 * so3Exp(delta) : R1;
        const Mat3 R0m = endpoint == 0 ? R0 * so3Exp(-delta) : R0;
        const Mat3 R1m = endpoint == 1 ? R1 * so3Exp(-delta) : R1;
        const Mat3 Fp = R0p * so3Exp(s * so3Log(R0p.transpose() * R1p));
        const Mat3 Fm = R0m * so3Exp(s * so3Log(R0m.transpose() * R1m));
        numerical.col(col) = so3Log(R.transpose() * Fp) / (2.0 * h) -
                             so3Log(R.transpose() * Fm) / (2.0 * h);
      }
      const Mat3 analytic = slerpEndpointRotationJacobian(
          R0, R1, s, endpoint == 1);
      CHECK_TRUE((numerical - analytic).cwiseAbs().maxCoeff() < 2e-7);
    }
  }

  const Mat3 identity = so3Exp(Vec3::Zero());
  CHECK_TRUE(identity.isApprox(Mat3::Identity(), 1e-12));
  const Vec3 phi(0.1, -0.2, 0.3);
  CHECK_TRUE(so3Exp(so3Log(so3Exp(phi))).isApprox(so3Exp(phi), 1e-10));
}

void testProjectionAndJacobian() {
  auto tr = makeTestTrajectory(4);
  CameraExtrinsic ext;
  ext.R_ci = rotX(-0.08);
  ext.p_ci = Vec3(0.03, -0.02, 0.05);
  CameraIntrinsics K;
  K.fx = K.fy = 400.0;
  K.cx = 320.0;
  K.cy = 240.0;

  const Vec3 p_world(1.25, 2.35, 7.0);
  RowProjectionOptions options;
  options.image_width = 640;
  options.image_height = 480;
  options.border = 0;
  options.max_iterations = 12;
  options.convergence_px = 1e-5;
  auto project = [&](const PoseSample &pose, Vec3 *pc, Vec2 *uv) {
    return projectPinhole(p_world, pose, ext, K, pc, uv);
  };
  RowProjection rp = solveRowProjection(p_world, tr, ext, options, project);
  if (!rp.valid)
    std::cerr << "projection failure=" << toString(rp.failure)
              << " iterations=" << rp.iterations << " uv=" << rp.pixel.transpose()
              << " s=" << rp.pose.s << " p_cam=" << rp.p_cam.transpose() << '\n';
  CHECK_TRUE(rp.valid);
  CHECK_TRUE(rp.iterations > 0);
  CHECK_TRUE(rp.pixel.allFinite());

  // The converged pixel must back-project to the world point along the ray
  // of the exact interpolated row pose, not merely some nearby frame pose.
  const Vec3 ray_cam((rp.pixel.x() - K.cx) / K.fx,
                     (rp.pixel.y() - K.cy) / K.fy, 1.0);
  const Vec3 ray_imu = ext.R_ci.transpose() * ray_cam.normalized();
  const Vec3 ray_world = (rp.pose.R_wi * ray_imu).normalized();
  const Vec3 camera_center =
      rp.pose.p_wi - rp.pose.R_wi * ext.R_ci.transpose() * ext.p_ci;
  const Vec3 bearing_world = (p_world - camera_center).normalized();
  CHECK_TRUE(ray_world.isApprox(bearing_world, 2e-5));
  const Vec3 p_cam_reconstructed = ext.R_ci * rp.pose.R_wi.transpose() *
                                      (p_world - rp.pose.p_wi) +
                                  ext.p_ci;
  CHECK_TRUE((p_cam_reconstructed - rp.p_cam).norm() < 1e-10);

  // Synthetic image patch: a smooth nonconstant intensity field.  Its exact
  // gradient lets the existing projection FD check also cover the scalar
  // photometric chain dI/du * du/dknot, not only pixel geometry.
  auto intensity = [](const Vec2 &uv) {
    return 120.0 + 0.7 * uv.x() + 1.3 * uv.y() +
           0.02 * uv.x() * uv.x() - 0.01 * uv.y() * uv.y();
  };
  const Vec2 intensity_grad(0.7 + 0.04 * rp.pixel.x(),
                             1.3 - 0.02 * rp.pixel.y());

  const Mat26 J = rowImuJacobian(p_world, rp, ext, K);
  CHECK_TRUE(J.allFinite());
  const double eps = 1e-6;
  for (int col = 0; col < 6; ++col) {
    Vec3 delta = Vec3::Zero();
    if (col < 3) delta[col] = eps;
    PoseSample shifted = rp.pose;
    Vec3 p_world_shift = p_world;
    if (col < 3) {
      shifted.R_wi = shifted.R_wi * so3Exp(delta);
    } else {
      delta[col - 3] = eps;
      shifted.p_wi += delta;
    }
    Vec3 pc;
    Vec2 uv_plus, uv_minus;
    CHECK_TRUE(projectPinhole(p_world, shifted, ext, K, &pc, &uv_plus));
    if (col < 3) {
      shifted.R_wi = rp.pose.R_wi * so3Exp(-delta);
    } else {
      shifted.p_wi = rp.pose.p_wi - delta;
    }
    CHECK_TRUE(projectPinhole(p_world, shifted, ext, K, &pc, &uv_minus));
    const Vec2 fd = (uv_plus - uv_minus) / (2.0 * eps);
    const Vec2 analytic = J.col(col);
    CHECK_TRUE(fd.isApprox(analytic, 2e-4));
    if (!fd.isApprox(analytic, 2e-4)) {
      std::cerr << "col " << col << " fd=" << fd.transpose()
                << " analytic=" << analytic.transpose() << '\n';
    }
  }

  auto endpoints = distributeRowJacobian(J, rp.pose.segment, rp.pose.lambda);
  CHECK_TRUE((endpoints.j0 + endpoints.j1).isApprox(J, 1e-12));
  CHECK_TRUE(reduceEndpointJacobiansToBase(endpoints).isApprox(J, 1e-12));
  CHECK_TRUE(endpoints.j0.isApprox((1.0 - rp.pose.lambda) * J, 1e-12));
  CHECK_TRUE(endpoints.j1.isApprox(rp.pose.lambda * J, 1e-12));

  const auto knot_jac = endpointKnotJacobians(
      p_world, rp, tr, ext, K);
  CHECK_TRUE(knot_jac.j0.allFinite() && knot_jac.j1.allFinite());
  const int m = rp.pose.segment;
  const double s = rp.pose.lambda;
  Eigen::Quaterniond q0(tr.knots[m].R_wi);
  Eigen::Quaterniond q1(tr.knots[m + 1].R_wi);
  if (q0.dot(q1) < 0.0) q1.coeffs() = -q1.coeffs();
  for (int endpoint = 0; endpoint < 2; ++endpoint) {
    for (int col = 0; col < 6; ++col) {
      const double h = 1e-5;
      Vec3 delta = Vec3::Zero();
      delta[col < 3 ? col : col - 3] = h;
      Eigen::Quaterniond qa = q0, qb = q1;
      Vec3 pa = tr.knots[m].p_wi;
      Vec3 pb = tr.knots[m + 1].p_wi;
      if (col < 3) {
        Eigen::Quaterniond dq(so3Exp(endpoint == 0 ? delta : delta));
        if (endpoint == 0) qa = q0 * dq;
        else qb = q1 * dq;
      } else {
        if (endpoint == 0) pa += delta;
        else pb += delta;
      }
      PoseSample plus = rp.pose;
      plus.R_wi = qa.slerp(s, qb).normalized().toRotationMatrix();
      plus.p_wi = (1.0 - s) * pa + s * pb;

      qa = q0; qb = q1;
      if (col < 3) {
        Eigen::Quaterniond dq(so3Exp(-delta));
        if (endpoint == 0) qa = q0 * dq;
        else qb = q1 * dq;
      } else {
        if (endpoint == 0) pa -= 2.0 * delta;
        else pb -= 2.0 * delta;
      }
      PoseSample minus = rp.pose;
      minus.R_wi = qa.slerp(s, qb).normalized().toRotationMatrix();
      minus.p_wi = (1.0 - s) * pa + s * pb;
      Vec3 pc;
      Vec2 uvp, uvm;
      CHECK_TRUE(projectPinhole(p_world, plus, ext, K, &pc, &uvp));
      CHECK_TRUE(projectPinhole(p_world, minus, ext, K, &pc, &uvm));
      const Vec2 fd = (uvp - uvm) / (2.0 * h);
      const Mat26 &block = endpoint == 0 ? knot_jac.j0 : knot_jac.j1;
      const Vec2 analytic = block.col(col);
      CHECK_TRUE(fd.isApprox(analytic, 5e-4));
      const double photo_fd =
          (intensity(uvp) - intensity(uvm)) / (2.0 * h);
      const double photo_analytic = intensity_grad.dot(analytic);
      if (std::abs(photo_fd - photo_analytic) > 2e-2) {
        std::cerr << "photo endpoint=" << endpoint << " col=" << col
                  << " fd=" << photo_fd << " analytic=" << photo_analytic
                  << '\n';
        ++failures;
      }
      if (!fd.isApprox(analytic, 5e-4)) {
        std::cerr << "endpoint=" << endpoint << " col=" << col
                  << " fd=" << fd.transpose()
                  << " analytic=" << analytic.transpose() << '\n';
      }
    }
  }

  const Mat26 base_jac = reduceEndpointJacobiansToBase(
      knot_jac, tr, tr.knots[0].R_wi);
  CHECK_TRUE(base_jac.allFinite());
  const Mat3 B_row = tr.knots[0].R_wi.transpose() * rp.pose.R_wi;
  CHECK_TRUE((base_jac.block<2, 3>(0, 0).isApprox(
      J.block<2, 3>(0, 0) * B_row.transpose(), 2e-4)));
  CHECK_TRUE((base_jac.block<2, 3>(0, 3).isApprox(
      J.block<2, 3>(0, 3), 1e-12)));

  // Use a callback tied to the actual outside point.
  auto outside = solveRowProjection(
      Vec3(20.0, 10.0, 3.0), tr, ext, options,
      [&](const PoseSample &pose, Vec3 *pc, Vec2 *uv) {
        return projectPinhole(Vec3(20.0, 10.0, 3.0), pose, ext, K, pc, uv);
      });
  CHECK_TRUE(!outside.valid);
  CHECK_TRUE(outside.failure == RowFailure::OutsideImage ||
             outside.failure == RowFailure::NonConverged ||
             outside.failure == RowFailure::BehindCamera);

  auto behind = solveRowProjection(
      p_world, tr, ext, options,
      [&](const PoseSample &, Vec3 *pc, Vec2 *) {
        *pc = Vec3(0.0, 0.0, -1.0);
        return false;
      });
  CHECK_TRUE(!behind.valid);
  CHECK_TRUE(behind.failure == RowFailure::BehindCamera);
}

void testConfigAndStats() {
  RsConfig c;
  c.kmax = 999;
  c.dt_min_sec = -1.0;
  c.augmented = true;
  c.readout_time_sec = -2.0;
  const auto v = validateRsConfig(c);
  CHECK_TRUE(v.value.kmax == kHardMaxIntervals);
  CHECK_TRUE(v.value.dt_min_sec > 0.0);
  CHECK_TRUE(v.value.readout_time_sec == 0.0);
  CHECK_TRUE(v.augmented_blocked);
  CHECK_TRUE(!v.value.augmented);
  CHECK_TRUE(augmentedIntegrationBlocker().empty());
  RsConfig valid_aug;
  valid_aug.row_enable = true;
  valid_aug.residual_enable = true;
  valid_aug.augmented = true;
  valid_aug.readout_time_sec = 0.01;
  const auto av = validateRsConfig(valid_aug);
  CHECK_TRUE(!av.augmented_blocked);
  CHECK_TRUE(av.value.augmented);

  FrameRsStats stats;
  RowProjection rp;
  rp.valid = true;
  rp.iterations = 3;
  rp.pose.segment = 1;
  stats.add(rp);
  rp.valid = false;
  rp.failure = RowFailure::NonConverged;
  rp.iterations = 5;
  stats.add(rp);
  CHECK_TRUE(stats.converged == 1);
  CHECK_TRUE(stats.rejected_nonconverged == 1);
  CHECK_TRUE(stats.segment_usage[1] == 1);
  CHECK_TRUE(stats.max_iterations_observed == 5);
}

void testAugmentedCovariance() {
  constexpr int n = 19;
  Eigen::MatrixXd P = Eigen::MatrixXd::Identity(n, n) * 0.01;
  P(0, 3) = P(3, 0) = 0.002;
  const Eigen::MatrixXd Pa = appendPoseCloneCovariance(P, n);
  CHECK_TRUE(Pa.rows() == n + 6 && Pa.cols() == n + 6);
  CHECK_TRUE(Pa.topLeftCorner(n, n).isApprox(P));
  CHECK_TRUE(Pa.topRightCorner(n, 6).isApprox(P.leftCols(6)));
  CHECK_TRUE(isSymmetricFinite(Pa));

  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(n, n);
  F.block<3, 3>(3, 7) = Eigen::Matrix3d::Identity() * 0.01;
  Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(n, n) * 1e-5;
  Eigen::MatrixXd propagated;
  CHECK_TRUE(propagateFrozenClones(Pa, F, Q, n, &propagated));
  CHECK_TRUE(propagated.bottomRightCorner(6, 6).isApprox(
      Pa.bottomRightCorner(6, 6), 1e-12));
  CHECK_TRUE(propagated.topRightCorner(n, 6).isApprox(
      F * Pa.topRightCorner(n, 6), 1e-12));
  CHECK_TRUE(isSymmetricFinite(propagated));

  constexpr int m = 2;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, n + 6);
  H(0, 0) = 1.0;
  H(1, n + 3) = 1.0;
  Eigen::MatrixXd R = Eigen::MatrixXd::Identity(m, m) * 0.02;
  Eigen::MatrixXd updated;
  CHECK_TRUE(jointCovarianceUpdate(propagated, H, R, n, &updated));
  CHECK_TRUE(isSymmetricFinite(updated));
  CHECK_TRUE(updated(0, 0) < propagated(0, 0));
  CHECK_TRUE(updated(n + 3, n + 3) < propagated(n + 3, n + 3));
  CHECK_TRUE(marginalizeClones(updated, n).isApprox(updated.topLeftCorner(n, n)));

  Eigen::MatrixXd bad;
  CHECK_TRUE(!propagateFrozenClones(P, F, Q, n + 1, &bad));
}

void testCsv() {
  const std::string dir = "/tmp/fl2_rs_math_test_csv";
  RsFrameLogger logger;
  std::string error;
  CHECK_TRUE(logger.open(dir, &error));
  Trajectory tr = makeTestTrajectory(2);
  FrameRsStats stats;
  RowProjection rp;
  rp.valid = true;
  rp.iterations = 2;
  rp.pose.segment = 0;
  stats.add(rp);
  logger.writeFrame(7, 1.0, 0.98, 1.02, tr, stats, stats, 2, 1,
                    4.2, 0.01, 3, 100, 3, 90, 2, 4,
                    1.0, 2.0, 3.0, 4.0, true, false);
  logger.flush();
  CHECK_TRUE(logger.path().find("fl2_rs_frame_") != std::string::npos);
}

}  // namespace

int main() {
  testAdaptiveKnots();
  testInterpolationAndSegments();
  testProjectionAndJacobian();
  testConfigAndStats();
  testAugmentedCovariance();
  testCsv();
  if (failures) {
    std::cerr << failures << " RS test checks failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "All FL2 RS trajectory/covariance tests passed\n";
  return EXIT_SUCCESS;
}
