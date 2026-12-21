#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "super_livo_visual_a/update/eskf_pose_observation.hpp"

#include "lio/ESKF.h"

namespace {
int failures = 0;
void check(bool ok, const char* msg) {
  if (!ok) { std::cerr << "FAIL: " << msg << '\n'; ++failures; }
}

double angleDeg(const Eigen::Matrix3d& A, const Eigen::Matrix3d& B) {
  return Eigen::AngleAxisd(A.transpose()*B).angle()*180.0/M_PI;
}

Eigen::Matrix3d expR(const Eigen::Vector3d& w) {
  return Eigen::AngleAxisd(w.norm(), w.norm() < 1e-12 ? Eigen::Vector3d::UnitX()
                                                     : w.normalized()).toRotationMatrix();
}

Eigen::Matrix<double, 6, 1> residualAt(superlivo_a::EskfPoseObservation& obs,
                                        const Eigen::Matrix3d& R,
                                        const Eigen::Vector3d& p) {
  Eigen::Matrix<double, 6, 1> r;
  Eigen::Matrix<double, 6, 6> H;
  obs.observe(R, p, r, H, true);
  return r;
}
}  // namespace

int main() {
  using superlivo_a::EskfPoseObservation;
  const Eigen::Vector3d w0(0.12, -0.07, 0.05);
  const Eigen::Matrix3d R0 = expR(w0);
  const Eigen::Vector3d p0(2.0, -3.0, 1.2);
  const Eigen::Vector3d wd(0.006, -0.004, 0.003);  // ~0.5 deg
  const Eigen::Matrix3d Rd = expR(wd);
  const Eigen::Vector3d td(0.03, -0.02, 0.015);

  EskfPoseObservation obs;
  obs.reset(Rd, td);
  Eigen::Matrix<double, 6, 1> r0;
  Eigen::Matrix<double, 6, 6> A0;
  obs.observe(R0, p0, r0, A0);
  check(obs.ready(), "first observation must fix target");
  check(angleDeg(obs.R_target(), Rd*R0) < 1e-10, "fixed rotation target");
  check((obs.p_target()-(Rd*p0+td)).norm() < 1e-12, "fixed position target");
  check(r0.head<3>().norm() > 0.005, "nonzero rotation residual");

  // Finite-difference -dr/d(delta) for right-multiplied rotation and world p.
  constexpr double eps = 1e-6;
  double max_rel = 0.0;
  int mi = -1, mj = -1;
  double ma = 0., mf = 0.;
  for (int j = 0; j < 6; ++j) {
    Eigen::Vector3d dphi = Eigen::Vector3d::Zero();
    Eigen::Vector3d dp = Eigen::Vector3d::Zero();
    if (j < 3) dphi[j] = eps; else dp[j-3] = eps;
    const auto rp = residualAt(obs, R0*expR(dphi), p0+dp);
    const auto rm = residualAt(obs, R0*expR(-dphi), p0-dp);
    const Eigen::Matrix<double, 6, 1> fd = -(rp-rm)/(2*eps);
    for (int i = 0; i < 6; ++i) {
      const double scale = std::max(1.0, std::abs(fd[i]));
      const double rel = std::abs(fd[i]-A0(i,j))/scale;
      if (rel > max_rel) {
        max_rel = rel; mi = i; mj = j; ma = A0(i,j); mf = fd[i];
      }
    }
  }
  check(max_rel < 1e-4, "rotation/position Jacobian matches finite differences");
  std::cout << "jacobian max scaled error " << max_rel << " at " << mi << ',' << mj
            << " analytic " << ma << " fd " << mf << '\n';

  check(EskfPoseObservation::timeAllowed(10.0, 10.1, .2), "time inside window");
  check(!EskfPoseObservation::timeAllowed(10.0, 10.31, .2), "stale observation rejected");
  check(!EskfPoseObservation::timeAllowed(10.0, 10.1, -1.0), "negative window invalid");
  check(!EskfPoseObservation::timeAllowed(std::numeric_limits<double>::quiet_NaN(),
                                          10.0, .2), "NaN stamp invalid");

  // Run the real ESKF update with a strong but finite prior. 4/8 iterations
  // must converge to the same fixed target without repeated delta application.
  for (int iterations : {4, 8}) {
    LI2Sup::ESKF::Options opt;
    opt.num_iterations_ = iterations;
    LI2Sup::ESKF eskf(opt);
    eskf.SetX(LI2Sup::SysState(10.0, BASIC::SO3(R0.cast<float>()), p0.cast<float>()));
    LI2Sup::ESKF::COV P = LI2Sup::ESKF::COV::Identity();
    eskf.SetCov(P*1e4);  // weak prior: observation may approach the fixed target
    EskfPoseObservation adapter;
    adapter.reset(Rd, td);
    const double sr2 = 0.01*0.01;
    const double sp2 = 0.02*0.02;
    BASIC::M6 V = BASIC::M6::Zero();
    V.block<3,3>(0,0) = BASIC::M3::Identity()*sr2;
    V.block<3,3>(3,3) = BASIC::M3::Identity()*sp2;
    const BASIC::M6 Vinv = V.inverse();
    eskf.UpdateObserve([&](const LI2Sup::ESKF::KFState& state,
                           BASIC::M6& HTVH, BASIC::V6& HTVr) {
      Eigen::Matrix<double, 6, 1> r;
      Eigen::Matrix<double, 6, 6> A;
      adapter.observe(state.pose.R().cast<double>(), state.pose.t().cast<double>(), r, A);
      const Eigen::Matrix<double, 6, 6> Vd = Vinv.cast<double>();
      HTVH = (A.transpose()*Vd*A).cast<float>();
      HTVr = (A.transpose()*Vd*r).cast<float>();
    });
    const auto pose = eskf.GetSE3();
    const double ep = (pose.t().cast<double>()-obs.p_target()).norm();
    const double er = angleDeg(pose.R().cast<double>(), obs.R_target());
    std::cout << "iters " << iterations << " pos_err_m " << ep
              << " rot_err_deg " << er << " used " << eskf.GetLastIters() << '\n';
    check(ep <= .002, "ESKF fixed-target position error <=2 mm");
    check(er <= .2, "ESKF fixed-target rotation error <=0.2 deg");
    check(eskf.GetCov().allFinite(), "posterior covariance finite");
  }

  if (failures) {
    std::cerr << failures << " ESKF observation assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_eskf_pose_observation PASS\n";
  return EXIT_SUCCESS;
}
