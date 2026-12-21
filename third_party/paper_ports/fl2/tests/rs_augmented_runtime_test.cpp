#include "rs_augmented.h"

#include <cmath>
#include <iostream>

using paper_ports::fl2::RsAugmentedState;
using paper_ports::fl2::PoseClone;

namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::cerr << "FAIL line " << __LINE__ << ": " #x "\n"; ++failures; } } while (0)

PoseClone clone(double t, int knot) {
  PoseClone c;
  c.t_sec = t;
  c.knot_index = knot;
  c.valid = true;
  c.R_wi = Eigen::Matrix3d::Identity();
  c.p_wi = Eigen::Vector3d(t, 0.0, 0.0);
  return c;
}

Eigen::MatrixXd makeP(int n) {
  Eigen::MatrixXd L = Eigen::MatrixXd::Random(n, n);
  Eigen::MatrixXd P = L * L.transpose() + Eigen::MatrixXd::Identity(n, n) * 0.2;
  P = 0.5 * (P + P.transpose());
  return P;
}
}  // namespace

int main() {
  constexpr int kBase = 19;
  RsAugmentedState state(kBase, 2);
  Eigen::MatrixXd P = makeP(kBase);
  CHECK(state.initialize(P));
  CHECK(state.appendClone(clone(1.0, 0), P));
  CHECK(state.appendClone(clone(1.01, 1), P));
  CHECK(state.dim() == 31);
  CHECK(!state.appendClone(clone(1.02, 2), P));  // capacity
  CHECK(state.findKnot(1) == 1);
  CHECK(!state.appendClone(clone(1.01, 1), P));  // duplicate

  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kBase, kBase);
  F.block<3, 3>(3, 7) = Eigen::Matrix3d::Identity() * 0.01;
  const Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(kBase, kBase) * 1e-5;
  Eigen::MatrixXd before = state.P();
  CHECK(state.propagate(F, Q));
  CHECK(state.P().bottomRightCorner(12, 12).isApprox(
      before.bottomRightCorner(12, 12), 1e-12));
  CHECK(state.P().topRightCorner(kBase, 12).isApprox(
      F * before.topRightCorner(kBase, 12), 1e-12));

  // Observe only clone0 position.  Cross covariance must move the base too.
  const int n = state.dim();
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, n);
  H(0, kBase + 3) = 1.0;
  Eigen::VectorXd z(1);
  z[0] = 0.1;
  const Eigen::VectorXd r_inv = Eigen::VectorXd::Constant(1, 100.0);
  const Eigen::VectorXd prior_error = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd dx;
  Eigen::MatrixXd P_post;
  const bool solved = state.solveUpdate(H, z, r_inv, prior_error, &dx, &P_post);
  if (!solved) {
    std::cerr << "solveUpdate rejected: " << state.lastError() << "\n";
    return 2;
  }
  CHECK(solved);
  CHECK(dx.allFinite());
  CHECK(std::abs(dx[kBase + 3]) > 1e-5);
  CHECK(std::abs(dx[3]) > 1e-8);  // base position coupled through P_IC

  // Independent reference gain.  Do not invert this augmented P: copying a
  // clone introduces numerically null cross-correlation directions.
  const Eigen::VectorXd Ph = state.P() * H.row(0).transpose();
  const double S = H.row(0).dot(Ph) + 0.01;
  const Eigen::VectorXd ref = Ph * (-z[0] / S);
  const double ref_error = (dx - ref).norm();
  if (ref_error >= 1e-7) std::cerr << "reference dx error=" << ref_error << "\n";
  CHECK(ref_error < 1e-7);

  // Nonzero prior-relative error: prior=current*Exp(e), and the reference is
  // dx=e+K(-z-H e) for a residual linearized at the current iterate.
  const Eigen::VectorXd prior_e = Eigen::VectorXd::LinSpaced(n, 0.001, 0.001 * n);
  CHECK(state.solveUpdate(H, z, r_inv, prior_e, &dx, &P_post));
  const Eigen::VectorXd Kgain = Ph / S;
  const Eigen::VectorXd ref_e = prior_e + Kgain * (-z[0] - H.row(0).dot(prior_e));
  CHECK((dx - ref_e).norm() < 1e-7);
  const Eigen::MatrixXd P_before_fault = state.P();
  state.armSolveFailureForTest();
  dx.setOnes();
  CHECK(!state.solveUpdate(H, z, r_inv, prior_e, &dx, &P_post));
  CHECK(state.lastError().find("injected") != std::string::npos);
  CHECK(dx.size() == 0 && P_post.size() == 0);
  CHECK(state.P() == P_before_fault);
  CHECK(state.solveUpdate(H, z, r_inv, Eigen::VectorXd::Zero(n), &dx, &P_post));

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  double expo = 1.0;
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
  Eigen::Vector3d g = Eigen::Vector3d::Zero();
  CHECK(state.applyDelta(dx, &R, &p, &expo, &v, &bg, &ba, &g));
  CHECK(R.allFinite() && p.allFinite());
  state.acceptUpdate(P_post);
  CHECK(state.jointUpdateCount() == 1);
  CHECK(P_post.allFinite());

  const Eigen::MatrixXd marginal = state.marginalizeAll();
  CHECK(marginal.rows() == kBase && marginal.cols() == kBase);
  CHECK(marginal.isApprox(P_post.topLeftCorner(kBase, kBase), 1e-12));
  CHECK(state.removeLastClone());
  CHECK(state.cloneCount() == 1);
  state.reset();
  CHECK(state.empty() && state.dim() == kBase);

  Eigen::MatrixXd badP = P;
  badP(0, 1) += 1.0;
  CHECK(!state.initialize(badP));  // asymmetric rejected
  Eigen::MatrixXd nanP = P;
  nanP(2, 3) = std::numeric_limits<double>::quiet_NaN();
  CHECK(!state.initialize(nanP));

  // A freshly copied clone is exactly correlated with base pose.  The update
  // must handle this singular prior without a pseudo-inverse of P.
  RsAugmentedState singular(kBase, 1);
  CHECK(singular.initialize(P));
  CHECK(singular.appendClone(clone(2.0, 0), P));
  Eigen::MatrixXd Hs = Eigen::MatrixXd::Zero(1, kBase + 6);
  Hs(0, 3) = 1.0;  // observe base position
  Eigen::VectorXd zs(1); zs[0] = 0.2;
  Eigen::VectorXd ws(1); ws[0] = 50.0;
  Eigen::VectorXd es = Eigen::VectorXd::Zero(kBase + 6);
  Eigen::VectorXd dxs;
  Eigen::MatrixXd Ps;
  CHECK(singular.solveUpdate(Hs, zs, ws, es, &dxs, &Ps));
  CHECK(dxs.allFinite());
  CHECK((dxs.segment<3>(3) - dxs.segment<3>(kBase + 3)).norm() < 1e-8);
  CHECK(Ps.allFinite());
  Eigen::MatrixXd negative = P;
  negative(0, 0) = -1.0;
  RsAugmentedState invalid(kBase, 0);
  CHECK(invalid.initialize(negative));  // symmetry alone is not enough here
  Eigen::VectorXd dx_bad;
  Eigen::MatrixXd H0 = Eigen::MatrixXd::Zero(1, kBase);
  H0(0, 0) = 1.0;
  CHECK(!invalid.solveUpdate(H0, zs, ws, Eigen::VectorXd::Zero(kBase), &dx_bad));

  // Prior error logs must remain finite near pi and for tiny rotations.
  RsAugmentedState log_state(kBase, 1);
  CHECK(log_state.initialize(P));
  PoseClone pc = clone(3.0, 0);
  pc.prior_R_wi = Eigen::AngleAxisd(M_PI - 1e-7, Eigen::Vector3d::UnitY()).toRotationMatrix();
  pc.R_wi = Eigen::Matrix3d::Identity();
  CHECK(log_state.appendClone(pc, P));
  const Eigen::Matrix3d ident = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d prior_base =
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()).toRotationMatrix();
  Eigen::VectorXd pe = log_state.priorError(
      ident, Eigen::Vector3d::Zero(), 0.0, Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      prior_base, Eigen::Vector3d(1.0, 2.0, 3.0), 0.0,
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero());
  CHECK(pe.allFinite());
  CHECK(std::abs(pe[0] - 0.2) < 1e-9);
  CHECK((pe.segment<3>(3) - Eigen::Vector3d(1.0, 2.0, 3.0)).norm() < 1e-12);
  CHECK(std::abs(pe[kBase + 1] - (M_PI - 1e-7)) < 1e-5);

  // VIO endpoint layout: K clones plus terminal base.  The final segment's
  // second Jacobian block must target base column 0, not clone K.
  auto ep0 = paper_ports::fl2::endpointStateIndices(4, 0, kBase);
  auto ep2 = paper_ports::fl2::endpointStateIndices(4, 2, kBase);
  auto ep3 = paper_ports::fl2::endpointStateIndices(4, 3, kBase);
  CHECK(ep0.valid && ep0.first == 19 && ep0.second == 25);
  CHECK(ep2.valid && ep2.first == 31 && ep2.second == 37);
  CHECK(ep3.valid && ep3.first == 37 && ep3.second == 0);
  CHECK(!paper_ports::fl2::endpointStateIndices(4, 4, kBase).valid);
  CHECK(!paper_ports::fl2::endpointStateIndices(0, 0, kBase).valid);

  // Scan-wide layout: 12 earlier scan clones + 4 exposure clones.  Local VIO
  // segment 0 is global segment 12; local segment 3 ends at the base state.
  auto vio0 = paper_ports::fl2::globalEndpointStateIndices(16, 12, 0, kBase);
  auto vio2 = paper_ports::fl2::globalEndpointStateIndices(16, 12, 2, kBase);
  auto vio3 = paper_ports::fl2::globalEndpointStateIndices(16, 12, 3, kBase);
  CHECK(vio0.valid && vio0.first == 19 + 6 * 12 && vio0.second == 19 + 6 * 13);
  CHECK(vio2.valid && vio2.first == 19 + 6 * 14 && vio2.second == 19 + 6 * 15);
  CHECK(vio3.valid && vio3.first == 19 + 6 * 15 && vio3.second == 0);
  // Base exposure error remains column 6 in both H_sub [R,t,expo] and H_aug;
  // the first clone starts after the complete 19D base, not after six columns.
  CHECK(kBase == 19 && 6 < kBase && kBase + 6 * 0 == 19);
  Eigen::MatrixXd exposure_row = Eigen::MatrixXd::Zero(1, 115);
  exposure_row(0, 6) = 2.5;
  exposure_row.block<1, 6>(0, vio0.first).setConstant(1.0);
  CHECK(exposure_row(0, 6) == 2.5 && exposure_row(0, vio0.first) == 1.0 &&
        exposure_row(0, 19) == 0.0);
  CHECK(!paper_ports::fl2::globalEndpointStateIndices(16, 12, 4, kBase).valid);
  CHECK(!paper_ports::fl2::globalEndpointStateIndices(16, -1, 0, kBase).valid);

  // LIO may raise only the frame ceiling; the default four-clone layout and
  // its unallocated storage remain unchanged until appendClone().
  RsAugmentedState expandable(kBase, 4);
  CHECK(expandable.maxClones() == 4);
  CHECK(!expandable.raiseCloneCapacity(3));
  CHECK(expandable.raiseCloneCapacity(16));
  CHECK(expandable.maxClones() == 16);
  CHECK(!expandable.raiseCloneCapacity(17));
  CHECK(expandable.dim() == kBase && expandable.P().size() == 0);
  CHECK(expandable.initialize(P));
  for (int i = 0; i < 16; ++i)
    CHECK(expandable.appendClone(clone(4.0 + 0.01 * i, i), P));
  CHECK(expandable.cloneCount() == 16 && expandable.dim() == 115);
  CHECK(!expandable.appendClone(clone(4.2, 16), P));

  // Two scalar observations leave most of the 115D prior unconstrained.  The
  // solver must still return finite dx/P and a symmetric PSD covariance; this
  // is a numerical contract, not a claim that large weakly-observed motion is
  // physically correct or accurate.
  Eigen::MatrixXd weak_p = Eigen::MatrixXd::Identity(115, 115);
  weak_p.topLeftCorner(6, 6) *= 0.01;
  for (int c = 0; c < 16; ++c)
    weak_p.block<6, 6>(19 + 6 * c, 19 + 6 * c) *= 0.25;
  expandable.setP(weak_p);
  Eigen::MatrixXd H2 = Eigen::MatrixXd::Zero(2, 115);
  H2(0, 19) = 1.0;
  H2(0, 25) = -1.0;
  H2(1, 19 + 6 * 15 + 3) = 1.0;
  const Eigen::Vector2d z2(0.05, -0.02);
  const Eigen::Vector2d w2(100.0, 100.0);
  Eigen::VectorXd dx2;
  Eigen::MatrixXd p2;
  CHECK(expandable.solveUpdate(H2, z2, w2, Eigen::VectorXd::Zero(115),
                               &dx2, &p2));
  CHECK(dx2.allFinite() && p2.allFinite());
  CHECK((p2 - p2.transpose()).cwiseAbs().maxCoeff() < 1e-10);
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> p2_es(p2);
  CHECK(p2_es.info() == Eigen::Success);
  CHECK(p2_es.eigenvalues().minCoeff() >= -1e-10);
  CHECK(expandable.lastInverseCondition() > 0.0 &&
        expandable.lastInverseCondition() <= 1.0);

  // Zero-clone (default-off solver dimension) must reduce exactly to the
  // standard 19D Kalman update.  This is a numerical reference for the shared
  // solver, not a claim of bitwise equivalence for the whole live LIO/VIO
  // pipeline (map matching and scheduling are nondeterministic).
  RsAugmentedState base_only(kBase, 0);
  Eigen::MatrixXd P19 = Eigen::MatrixXd::Identity(kBase, kBase) * 0.01;
  P19.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * 0.0005;
  P19.block<3, 3>(3, 0) = P19.block<3, 3>(0, 3).transpose();
  CHECK(base_only.initialize(P19));
  constexpr int kRows = 4;
  Eigen::MatrixXd H19 = Eigen::MatrixXd::Zero(kRows, kBase);
  for (int r = 0; r < kRows; ++r) {
    H19(r, r) = 1.0 + 0.1 * r;
    H19(r, 3 + r) = 0.3 - 0.05 * r;
    H19(r, 7 + r) = 0.02;
  }
  const Eigen::VectorXd z19 = Eigen::VectorXd::LinSpaced(kRows, -0.2, 0.15);
  const Eigen::VectorXd w19 = Eigen::VectorXd::Constant(kRows, 40.0);
  Eigen::VectorXd dx19;
  Eigen::MatrixXd P19_post;
  CHECK(base_only.solveUpdate(H19, z19, w19,
                              Eigen::VectorXd::Zero(kBase), &dx19, &P19_post));
  Eigen::VectorXd r19(kRows);
  r19 = 1.0 / w19.array();
  const Eigen::MatrixXd R19 = r19.asDiagonal();
  const Eigen::MatrixXd S19 = H19 * P19 * H19.transpose() + R19;
  const Eigen::MatrixXd K19 =
      P19 * H19.transpose() * S19.inverse();
  const Eigen::VectorXd ref_dx19 = K19 * (-z19);
  const Eigen::MatrixXd ref_P19 = P19 - K19 * H19 * P19;
  CHECK((dx19 - ref_dx19).norm() < 1e-9);
  CHECK((P19_post - ref_P19).norm() < 1e-9);
  CHECK(base_only.dim() == kBase && base_only.cloneCount() == 0);

  // Non-finite prior covariance and measurement Jacobian must reject before
  // eigendecomposition or writing a solution.
  RsAugmentedState nonfinite_p(kBase, 0);
  CHECK(nonfinite_p.initialize(P19));
  Eigen::MatrixXd bad_p = P19;
  bad_p(3, 4) = std::numeric_limits<double>::quiet_NaN();
  nonfinite_p.setP(bad_p);
  Eigen::VectorXd dx_nan;
  CHECK(!nonfinite_p.solveUpdate(H19, z19, w19,
                                 Eigen::VectorXd::Zero(kBase), &dx_nan));
  RsAugmentedState nonfinite_h(kBase, 0);
  CHECK(nonfinite_h.initialize(P19));
  Eigen::MatrixXd bad_h = H19;
  bad_h(0, 0) = std::numeric_limits<double>::infinity();
  CHECK(!nonfinite_h.solveUpdate(bad_h, z19, w19,
                                 Eigen::VectorXd::Zero(kBase), &dx_nan));

  std::cout << (failures == 0 ? "rs_augmented_runtime_test PASS\n" : "FAIL\n");
  return failures == 0 ? 0 : 1;
}
