#include "rs_lidar.h"

#include <Eigen/Geometry>

#include <cmath>
#include <iostream>

using namespace paper_ports::fl2;

namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::cerr << "FAIL line " << __LINE__ << ": " #x "\n"; ++failures; } } while (0)

Trajectory makeTrajectory() {
  Trajectory tr;
  tr.valid = true;
  tr.t_start = 10.0;
  tr.t_end = 10.04;
  for (int i = 0; i <= 4; ++i) {
    Knot k;
    k.t = tr.t_start + 0.01 * i;
    k.s = i / 4.0;
    const Eigen::Vector3d w(0.03 * i, -0.02 * i, 0.015 * i);
    k.R_wi = so3Exp(w);
    k.p_wi = Eigen::Vector3d(0.2 * i, -0.03 * i, 0.01 * i * i);
    tr.knots.push_back(k);
  }
  return tr;
}

Eigen::Matrix3d rotateAt(const Trajectory &tr, int m, double lambda) {
  Eigen::Quaterniond q0(tr.knots[m].R_wi);
  Eigen::Quaterniond q1(tr.knots[m + 1].R_wi);
  if (q0.dot(q1) < 0) q1.coeffs() = -q1.coeffs();
  return q0.slerp(lambda, q1).normalized().toRotationMatrix();
}

Eigen::Vector3d pointAt(const Trajectory &tr, int m, double lambda,
                       const Eigen::Vector3d &p_imu) {
  const Eigen::Vector3d p = (1 - lambda) * tr.knots[m].p_wi +
                            lambda * tr.knots[m + 1].p_wi;
  return rotateAt(tr, m, lambda) * p_imu + p;
}

double residualAt(const Trajectory &tr, int m, double lambda,
                  const Eigen::Vector3d &p_imu, const Eigen::Vector3d &n,
                  const Eigen::Vector3d &q) {
  return n.dot(pointAt(tr, m, lambda, p_imu) - q);
}
}  // namespace

int main() {
  Trajectory tr = makeTrajectory();
  int m = -1;
  double lambda = -1.0;
  CHECK(!locateLidarRowTime(tr, 9.999, &m, &lambda));
  CHECK(!locateLidarRowTime(tr, 10.041, &m, &lambda));
  CHECK(locateLidarRowTime(tr, 10.0, &m, &lambda));
  CHECK(m == 0 && std::abs(lambda) < 1e-12);
  CHECK(locateLidarRowTime(tr, 10.005, &m, &lambda));
  CHECK(m == 0 && std::abs(lambda - 0.5) < 1e-12);
  CHECK(locateLidarRowTime(tr, 10.01, &m, &lambda));
  CHECK(m == 0 && std::abs(lambda - 1.0) < 1e-12);
  CHECK(locateLidarRowTime(tr, 10.04, &m, &lambda));
  CHECK(m == 3 && std::abs(lambda - 1.0) < 1e-12);

  m = 1;
  lambda = 0.37;
  const Eigen::Vector3d p_imu(0.4, -0.2, 0.7);
  const Eigen::Vector3d n = Eigen::Vector3d(0.2, 0.5, -0.84).normalized();
  const Eigen::Vector3d q(2.0, 0.3, 1.1);
  LidarEndpointJacobians j = lidarEndpointJacobians(p_imu, n, tr, m, lambda);
  CHECK(j.first_state == 25);  // clone1
  CHECK(j.second_state == 31); // clone2
  const LidarEndpointJacobians scaled_n =
      lidarEndpointJacobians(p_imu, 2.5 * n, tr, m, lambda);
  CHECK(scaled_n.j0.isApprox(2.5 * j.j0, 1e-12));
  CHECK(scaled_n.j1.isApprox(2.5 * j.j1, 1e-12));
  const LidarEndpointJacobians last =
      lidarEndpointJacobians(p_imu, n, tr, 3, 0.6);
  CHECK(last.first_state == 37);
  CHECK(last.second_state == 0);  // terminal base

  const double h = 1e-6;
  double max_error = 0.0;
  for (int endpoint = 0; endpoint < 2; ++endpoint) {
    for (int axis = 0; axis < 3; ++axis) {
      Trajectory plus = tr;
      Trajectory minus = tr;
      const int knot = m + endpoint;
      Eigen::Vector3d d = Eigen::Vector3d::Zero();
      d[axis] = h;
      if (axis < 3) {
        plus.knots[knot].R_wi = plus.knots[knot].R_wi * so3Exp(d);
        minus.knots[knot].R_wi = minus.knots[knot].R_wi * so3Exp(-d);
      }
      const double rp = residualAt(plus, m, lambda, p_imu, n, q);
      const double rm = residualAt(minus, m, lambda, p_imu, n, q);
      const double fd = (rp - rm) / (2 * h);
      const double analytic = endpoint == 0 ? j.j0(0, axis) : j.j1(0, axis);
      const double error = std::abs(fd - analytic);
      max_error = std::max(max_error, error);
      if (error > 2e-6) {
        std::cerr << "rot endpoint=" << endpoint << " axis=" << axis
                  << " fd=" << fd << " analytic=" << analytic << "\n";
        ++failures;
      }

      plus = tr;
      minus = tr;
      d.setZero();
      d[axis] = h;
      plus.knots[knot].p_wi += d;
      minus.knots[knot].p_wi -= d;
      const double fdp =
          (residualAt(plus, m, lambda, p_imu, n, q) -
           residualAt(minus, m, lambda, p_imu, n, q)) / (2 * h);
      const double ap = endpoint == 0 ? j.j0(0, axis + 3) : j.j1(0, axis + 3);
      const double pe = std::abs(fdp - ap);
      max_error = std::max(max_error, pe);
      if (pe > 1e-9) {
        std::cerr << "pos endpoint=" << endpoint << " axis=" << axis
                  << " fd=" << fdp << " analytic=" << ap << "\n";
        ++failures;
      }
    }
  }

  // Outside-window observations have no endpoint allocation.
  LidarRowObservation obs;
  obs.row_coupled = false;
  CHECK(lidarEndpointJacobians(obs, n, tr).j0.isZero());

  std::vector<Vec3> xyz = {
      Vec3(0.01, 0.02, 0.03), Vec3(0.04, 0.05, 0.06),
      Vec3(1.20, 0.10, 0.20), Vec3(-0.20, 0.10, 0.20)};
  std::vector<LidarRowObservation> meta(4);
  for (size_t i = 0; i < meta.size(); ++i) meta[i].t_sec = 20.0 + i;
  std::vector<size_t> selected;
  CHECK(selectLidarRepresentatives(xyz, meta, 1.0, &selected));
  CHECK(selected.size() == 3);
  if (selected.size() == 3) {
    CHECK(selected[0] == 3);  // negative x cell sorts before x=0
    CHECK(selected[1] == 0);
    CHECK(selected[2] == 2);
    CHECK(meta[selected[1]].t_sec == 20.0);
  }
  CHECK(!selectLidarRepresentatives(xyz, {}, 1.0, &selected));
  CHECK(!selectLidarRepresentatives(xyz, meta, 0.0, &selected));

  // One actual point-to-plane endpoint row through the full augmented MAP
  // solver.  Compare dx and P against the direct 31D Kalman reference.
  constexpr int kClones = 2;
  RsAugmentedState aug(19, kClones);
  Eigen::MatrixXd P = Eigen::MatrixXd::Identity(31, 31) * 0.002;
  P.block<6, 6>(19, 25) = Eigen::MatrixXd::Identity(6, 6) * 0.0004;
  P.block<6, 6>(25, 19) = P.block<6, 6>(19, 25).transpose();
  P.block<6, 6>(0, 19) = Eigen::MatrixXd::Identity(6, 6) * 0.0002;
  P.block<6, 6>(19, 0) = P.block<6, 6>(0, 19).transpose();
  CHECK(aug.initialize(P.topLeftCorner(19, 19)));
  for (int c = 0; c < kClones; ++c) {
    PoseClone pc;
    pc.valid = true;
    pc.knot_index = c;
    pc.t_sec = 10.0 + c;
    pc.R_wi = tr.knots[c].R_wi;
    pc.p_wi = tr.knots[c].p_wi;
    pc.prior_R_wi = pc.R_wi;
    pc.prior_p_wi = pc.p_wi;
    CHECK(aug.appendClone(pc, P.topLeftCorner(19, 19)));
  }
  aug.setP(P);
  CHECK(aug.P().isApprox(P, 1e-12));
  const int sm = 0;
  const double sl = 0.4;
  const auto sj = lidarEndpointJacobians(p_imu, n, tr, sm, sl);
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 31);
  H.block<1, 6>(0, sj.first_state) = sj.j0;
  H.block<1, 6>(0, sj.second_state) += sj.j1;
  Eigen::VectorXd z(1);
  z[0] = 0.05;
  Eigen::VectorXd w(1);
  w[0] = 100.0;
  Eigen::VectorXd dx;
  Eigen::MatrixXd Ppost;
  const bool solved31 =
      aug.solveUpdate(H, z, w, Eigen::VectorXd::Zero(31), &dx, &Ppost);
  CHECK(solved31);
  if (!solved31) {
    std::cerr << "31D solve failed: " << aug.lastError() << "\n";
    return 1;
  }
  const Eigen::MatrixXd Ph = P * H.transpose();
  const double S = H.row(0).dot(Ph.col(0)) + 0.01;
  const Eigen::VectorXd K = Ph / S;
  CHECK((dx - K * (-z[0])).norm() < 1e-9);
  const Eigen::MatrixXd refP = P - K * H * P;
  CHECK((Ppost - refP).norm() < 1e-9);
  CHECK(dx.segment<6>(sj.first_state).norm() > 1e-8);
  CHECK(dx.segment<6>(sj.second_state).norm() > 1e-8);

  if (failures == 0)
    std::cout << "rs_lidar_row_test passed; max FD error=" << max_error << "\n";
  else
    std::cerr << failures << " checks failed\n";
  return failures == 0 ? 0 : 1;
}
