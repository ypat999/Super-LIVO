#include "rs_augmented.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace paper_ports {
namespace fl2 {
namespace {

bool finiteMatrix(const Eigen::MatrixXd &M) { return M.allFinite(); }

Eigen::MatrixXd symmetrize(const Eigen::MatrixXd &P) {
  return 0.5 * (P + P.transpose());
}

}  // namespace

RsAugmentedState::RsAugmentedState(int base_dim, int max_clones)
    : base_dim_(std::max(kPoseErrorDim, base_dim)),
      max_clones_(std::max(0, std::min(kHardMaxClones, max_clones))) {}

bool RsAugmentedState::raiseCloneCapacity(int max_clones) {
  if (max_clones < max_clones_ || max_clones > kHardMaxClones) return false;
  max_clones_ = max_clones;
  return true;
}

void RsAugmentedState::reset() {
  P_.resize(0, 0);
  clones_.clear();
  last_error_.clear();
  propagation_count_ = 0;
  joint_update_count_ = 0;
  rejected_update_count_ = 0;
}

PoseClone *RsAugmentedState::mutableClone(int index) {
  if (index < 0 || index >= cloneCount()) return nullptr;
  return &clones_[index];
}

bool RsAugmentedState::restoreClones(const std::vector<PoseClone> &clones) {
  if (clones.size() != clones_.size()) return false;
  clones_ = clones;
  return true;
}

bool RsAugmentedState::applyCloneDelta(
    int index, const Eigen::Matrix<double, 6, 1> &dx) {
  if (index < 0 || index >= cloneCount() || !dx.allFinite()) return false;
  PoseClone &c = clones_[index];
  const Eigen::Vector3d w = dx.head<3>();
  const double t2 = w.squaredNorm();
  Eigen::Matrix3d X;
  X << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
  Eigen::Matrix3d dR;
  if (t2 < 1e-12) {
    dR = Eigen::Matrix3d::Identity() + X + 0.5 * X * X;
  } else {
    const double t = std::sqrt(t2);
    dR = Eigen::Matrix3d::Identity() + std::sin(t) / t * X +
         (1.0 - std::cos(t)) / t2 * X * X;
  }
  c.R_wi = c.R_wi * dR;
  c.p_wi += dx.tail<3>();
  return c.R_wi.allFinite() && c.p_wi.allFinite();
}

void RsAugmentedState::commitClonePriorsToCurrent() {
  for (PoseClone &c : clones_) {
    c.prior_R_wi = c.R_wi;
    c.prior_p_wi = c.p_wi;
  }
}

bool RsAugmentedState::validDimensions() const {
  return base_dim_ >= kPoseErrorDim &&
         P_.rows() == dim() && P_.cols() == dim() &&
         static_cast<int>(clones_.size()) <= max_clones_;
}

bool RsAugmentedState::checkP(const Eigen::MatrixXd &P, int expected_dim) const {
  const int n = expected_dim >= 0 ? expected_dim : dim();
  if (P.rows() != P.cols() || P.rows() != n || !finiteMatrix(P)) {
    return false;
  }
  if ((P - P.transpose()).norm() > 1e-8 * std::max(1.0, P.norm())) {
    return false;
  }
  return true;
}

bool RsAugmentedState::initialize(const Eigen::MatrixXd &base_P) {
  if (base_P.rows() != base_dim_ || base_P.cols() != base_dim_ ||
      !finiteMatrix(base_P)) {
    last_error_ = "invalid base covariance dimensions or non-finite values";
    return false;
  }
  if (!checkP(base_P, base_dim_)) {
    last_error_ = "asymmetric augmented covariance";
    return false;
  }
  clones_.clear();
  P_ = symmetrize(base_P);
  propagation_count_ = 0;
  joint_update_count_ = 0;
  rejected_update_count_ = 0;
  return true;
}

bool RsAugmentedState::setBaseCovariance(const Eigen::MatrixXd &base_P) {
  if (base_P.rows() != base_dim_ || base_P.cols() != base_dim_ ||
      !finiteMatrix(base_P)) {
    return false;
  }
  if (clones_.empty()) {
    P_ = symmetrize(base_P);
    return true;
  }
  P_.topLeftCorner(base_dim_, base_dim_) = symmetrize(base_P);
  return checkP(P_);
}

int RsAugmentedState::findKnot(int knot_index) const {
  for (int i = 0; i < cloneCount(); ++i) {
    if (clones_[i].knot_index == knot_index) return i;
  }
  return -1;
}

bool RsAugmentedState::appendClone(const PoseClone &clone,
                                   const Eigen::MatrixXd &base_P) {
  if (!clone.valid || !clone.R_wi.allFinite() || !clone.p_wi.allFinite() ||
      !std::isfinite(clone.t_sec)) {
    last_error_ = "invalid clone nominal";
    return false;
  }
  if (findKnot(clone.knot_index) >= 0) {
    last_error_ = "duplicate knot clone";
    return false;
  }
  if (cloneCount() >= max_clones_) {
    last_error_ = "clone capacity reached";
    return false;
  }
  if (base_P.rows() != base_dim_ || base_P.cols() != base_dim_ ||
      !finiteMatrix(base_P)) {
    last_error_ = "invalid base covariance for clone initialization";
    return false;
  }

  const int old_n = dim();
  const int new_n = old_n + kPoseErrorDim;
  Eigen::MatrixXd P_new = Eigen::MatrixXd::Zero(new_n, new_n);
  if (old_n > 0 && P_.rows() == old_n && P_.cols() == old_n) {
    P_new.topLeftCorner(old_n, old_n) = P_;
  } else {
    P_new.topLeftCorner(base_dim_, base_dim_) = base_P;
  }
  // A newly captured historical pose is perfectly correlated with the current
  // base pose block at capture time.  Later IMU propagation decorrelates P_IC.
  const Eigen::MatrixXd pose = base_P.topLeftCorner<6, 6>();
  P_new.topRightCorner(old_n, 6).setZero();
  P_new.topRightCorner(base_dim_, 6) = base_P.leftCols<6>();
  if (old_n > base_dim_) {
    // P ordering is [base; clones].  Existing clone rows are the bottom-left
    // block, not bottomRightCorner (which would exclude the base columns).
    const Eigen::MatrixXd old_clone_to_base =
        P_.bottomLeftCorner(old_n - base_dim_, base_dim_);
    P_new.block(base_dim_, old_n, old_n - base_dim_, 6) =
        old_clone_to_base.leftCols<6>();
  }
  P_new.bottomLeftCorner(6, old_n) =
      P_new.topRightCorner(old_n, 6).transpose();
  P_new.bottomRightCorner<6, 6>() = pose;
  P_new = symmetrize(P_new);
  if (!checkP(P_new, new_n)) {
    last_error_ = "non-finite or asymmetric augmented covariance";
    return false;
  }
  P_ = std::move(P_new);
  clones_.push_back(clone);
  return true;
}

bool RsAugmentedState::propagate(const Eigen::MatrixXd &F,
                                 const Eigen::MatrixXd &Q) {
  if (clones_.empty()) return true;
  if (F.rows() != base_dim_ || F.cols() != base_dim_ ||
      Q.rows() != base_dim_ || Q.cols() != base_dim_ ||
      !finiteMatrix(F) || !finiteMatrix(Q) || !validDimensions()) {
    ++rejected_update_count_;
    last_error_ = "invalid F/Q or augmented dimensions";
    return false;
  }
  Eigen::MatrixXd out = P_;
  const Eigen::MatrixXd P_II = P_.topLeftCorner(base_dim_, base_dim_);
  out.topLeftCorner(base_dim_, base_dim_) =
      F * P_II * F.transpose() + Q;
  const int c = dim() - base_dim_;
  if (c > 0) {
    out.topRightCorner(base_dim_, c) =
        F * P_.topRightCorner(base_dim_, c);
    out.bottomLeftCorner(c, base_dim_) =
        out.topRightCorner(base_dim_, c).transpose();
  }
  out = symmetrize(out);
  if (!checkP(out)) {
    ++rejected_update_count_;
    last_error_ = "non-finite covariance after propagation";
    return false;
  }
  P_ = std::move(out);
  ++propagation_count_;
  return true;
}

bool spdSolve(const Eigen::MatrixXd &A, const Eigen::VectorXd &b,
              Eigen::VectorXd *x, double *inverse_condition) {
  if (!x || A.rows() != A.cols() || A.rows() != b.size() ||
      !finiteMatrix(A) || !b.allFinite()) return false;
  Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
  if (ldlt.info() != Eigen::Success) return false;
  *x = ldlt.solve(b);
  if (!x->allFinite()) return false;
  if (inverse_condition) {
    const Eigen::VectorXd d = ldlt.vectorD();
    double lo = std::numeric_limits<double>::infinity();
    double hi = 0.0;
    for (int i = 0; i < d.size(); ++i) {
      if (!std::isfinite(d[i]) || d[i] <= 0.0) return false;
      lo = std::min(lo, d[i]);
      hi = std::max(hi, d[i]);
    }
    *inverse_condition = lo / std::max(hi, 1e-300);
  }
  return true;
}

bool RsAugmentedState::solveUpdate(
    const Eigen::MatrixXd &H, const Eigen::VectorXd &z,
    const Eigen::VectorXd &r_inv_diag, const Eigen::VectorXd &prior_error,
    Eigen::VectorXd *dx, Eigen::MatrixXd *P_post) const {
  if (fail_next_solve_for_test_) {
    fail_next_solve_for_test_ = false;
    last_error_ = "injected solve failure for rollback test";
    if (dx) dx->resize(0);
    if (P_post) P_post->resize(0, 0);
    return false;
  }
  if (!dx || !validDimensions() || H.cols() != dim() ||
      H.rows() != z.size() || r_inv_diag.size() != H.rows() ||
      !finiteMatrix(P_) || !finiteMatrix(H) || !z.allFinite() ||
      !r_inv_diag.allFinite() ||
      prior_error.size() != dim() || !prior_error.allFinite() ||
      (r_inv_diag.array() < 0.0).any()) {
    last_error_ = "invalid joint update: H=" + std::to_string(H.rows()) + "x" +
                  std::to_string(H.cols()) + " dim=" + std::to_string(dim()) +
                  " z=" + std::to_string(z.size()) +
                  " w=" + std::to_string(r_inv_diag.size()) +
                  " e=" + std::to_string(prior_error.size()) +
                  " finiteH=" + (finiteMatrix(H) ? "1" : "0") +
                  " finiteZ=" + (z.allFinite() ? "1" : "0") +
                  " finiteW=" + (r_inv_diag.allFinite() ? "1" : "0") +
                  " finiteE=" + (prior_error.allFinite() ? "1" : "0") +
                  " minW=" + std::to_string(r_inv_diag.size() ? r_inv_diag.minCoeff() : 0.0);
    return false;
  }

  const int n = dim();
  // Square-root/range-space MAP update.  P=W W^T with W n x r from the
  // positive eigenspace.  This permits exactly correlated newly-added clones
  // and avoids both P^-1 and an m x m measurement matrix.
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(P_);
  if (es.info() != Eigen::Success) {
    last_error_ = "prior eigendecomposition failed";
    return false;
  }
  const double pmax = std::max(1.0, es.eigenvalues().cwiseAbs().maxCoeff());
  const double eig_tol = 1e-12 * pmax;
  int rank = 0;
  for (int i = 0; i < n; ++i) {
    const double lambda = es.eigenvalues()[i];
    if (lambda < -eig_tol) {
      last_error_ = "negative eigenvalue in augmented prior: " +
                    std::to_string(lambda) + " < -" + std::to_string(eig_tol);
      return false;
    }
    if (lambda > eig_tol) ++rank;
  }
  Eigen::MatrixXd W(n, rank);
  int col = 0;
  for (int i = 0; i < n; ++i) {
    const double lambda = es.eigenvalues()[i];
    if (lambda > eig_tol) {
      W.col(col++) = std::sqrt(lambda) * es.eigenvectors().col(i);
    }
  }

  // In whitened coordinates dx=prior_error+W y, the prior term is 0.5|y|^2,
  // hence the identity in the normal matrix plus measurement information.
  Eigen::MatrixXd M = Eigen::MatrixXd::Identity(rank, rank);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(rank);
  for (int row = 0; row < H.rows(); ++row) {
    const double weight = r_inv_diag[row];
    if (weight <= 0.0) continue;
    std::vector<std::pair<int, double>> nz;
    for (int j = 0; j < n; ++j) {
      if (std::abs(H(row, j)) > 1e-15) nz.emplace_back(j, H(row, j));
    }
    if (nz.empty()) continue;
    Eigen::VectorXd a = Eigen::VectorXd::Zero(rank);
    double h_e = 0.0;
    for (const auto &entry : nz) {
      a.noalias() += entry.second * W.row(entry.first).transpose();
      h_e += entry.second * prior_error[entry.first];
    }
    M.noalias() += weight * a * a.transpose();
    // dx is the increment to apply at the CURRENT mean and
    // e=prior-minus-current.  The prior residual after the increment is
    // dx-e, while the linearized measurement residual is z+H dx.  Eliminating
    // the total posterior correction u=dx-e gives RHS -z-H e for u, then
    // dx=e+u below.  At the first iteration e=0 and this reduces to -z.
    b.noalias() += weight * a * (-z[row] - h_e);
  }
  Eigen::VectorXd y;
  last_inverse_condition_ = 1.0;
  if (rank == 0) {
    y.resize(0);
  } else if (!spdSolve(M, b, &y, &last_inverse_condition_)) {
    last_error_ = "reduced normal equation solve failed";
    return false;
  }
  *dx = prior_error + W * y;
  if (P_post) {
    if (rank == 0) {
      *P_post = P_;
    } else {
      Eigen::LDLT<Eigen::MatrixXd> ldlt(M);
      if (ldlt.info() != Eigen::Success) return false;
      const Eigen::MatrixXd M_inv =
          ldlt.solve(Eigen::MatrixXd::Identity(rank, rank));
      *P_post = W * M_inv * W.transpose();
      *P_post = symmetrize(*P_post);
    }
  }
  if (!dx->allFinite() || (P_post && !P_post->allFinite())) {
    last_error_ = "non-finite joint solution";
    return false;
  }
  return true;
}

Eigen::VectorXd RsAugmentedState::priorError(
    const Eigen::Matrix3d &base_R, const Eigen::Vector3d &base_p,
    double base_expo, const Eigen::Vector3d &base_v,
    const Eigen::Vector3d &base_bg, const Eigen::Vector3d &base_ba,
    const Eigen::Vector3d &base_g, const Eigen::Matrix3d &prior_R,
    const Eigen::Vector3d &prior_p, double prior_expo,
    const Eigen::Vector3d &prior_v, const Eigen::Vector3d &prior_bg,
    const Eigen::Vector3d &prior_ba, const Eigen::Vector3d &prior_g) const {
  Eigen::VectorXd e = Eigen::VectorXd::Zero(dim());
  auto log_so3 = [](const Eigen::Matrix3d &R) -> Eigen::Vector3d {
    // Quaternion log is stable at both identity and pi.  Normalize to remove
    // small orthonormality drift accumulated by Exp() products.
    if (!R.allFinite()) return Eigen::Vector3d::Constant(
        std::numeric_limits<double>::quiet_NaN()).eval();
    Eigen::Quaterniond q(R);
    q.normalize();
    if (q.w() < 0.0) q.coeffs() = -q.coeffs();
    const double vnorm = q.vec().norm();
    const double w = std::max(-1.0, std::min(1.0, q.w()));
    if (vnorm < 1e-12) return Eigen::Vector3d::Zero().eval();
    const double angle = 2.0 * std::atan2(vnorm, w);
    return (angle / vnorm) * q.vec();
  };
  // Right-perturbation convention: prior_R = base_R * Exp(e_r), so
  // e_r = Log(base_R^T prior_R).  This matches StatesGroup::operator-.
  const Eigen::Matrix3d base_err_R = base_R.transpose() * prior_R;
  e.head<3>() = log_so3(base_err_R);
  if (!e.allFinite()) {
    fprintf(stderr,
            "[RS-AUG] nonfinite base prior log trace=%.9f det=%.9f\n",
            base_err_R.trace(), base_err_R.determinant());
  }
  e.segment<3>(3) = prior_p - base_p;
  e[6] = prior_expo - base_expo;
  e.segment<3>(7) = prior_v - base_v;
  e.segment<3>(10) = prior_bg - base_bg;
  e.segment<3>(13) = prior_ba - base_ba;
  e.segment<3>(16) = prior_g - base_g;
  for (int i = 0; i < cloneCount(); ++i) {
    const PoseClone &c = clones_[i];
    const int off = base_dim_ + 6 * i;
    const Eigen::Matrix3d clone_err_R = c.R_wi.transpose() * c.prior_R_wi;
    e.segment<3>(off) = log_so3(clone_err_R);
    e.segment<3>(off + 3) = c.prior_p_wi - c.p_wi;
    if (!e.segment<6>(off).allFinite()) {
      fprintf(stderr,
              "[RS-AUG] nonfinite clone %d prior log trace=%.9f det=%.9f\n",
              i, clone_err_R.trace(), clone_err_R.determinant());
    }
  }
  return e;
}

bool RsAugmentedState::applyDelta(
    const Eigen::VectorXd &dx, Eigen::Matrix3d *base_R,
    Eigen::Vector3d *base_p, double *base_expo, Eigen::Vector3d *base_v,
    Eigen::Vector3d *base_bg, Eigen::Vector3d *base_ba,
    Eigen::Vector3d *base_g) {
  if (dx.size() != dim() || !dx.allFinite() || !base_R || !base_p ||
      !base_expo || !base_v || !base_bg || !base_ba || !base_g) {
    return false;
  }
  // Keep this local Exp implementation independent from ROS headers.
  auto exp_so3 = [](const Eigen::Vector3d &w) -> Eigen::Matrix3d {
    const double t2 = w.squaredNorm();
    Eigen::Matrix3d X;
    X << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
    if (t2 < 1e-12) return Eigen::Matrix3d::Identity() + X + 0.5 * X * X;
    const double t = std::sqrt(t2);
    return Eigen::Matrix3d::Identity() + std::sin(t) / t * X +
           (1.0 - std::cos(t)) / t2 * X * X;
  };

  *base_R = *base_R * exp_so3(dx.head<3>());
  *base_p += dx.segment<3>(3);
  *base_expo += dx[6];
  *base_v += dx.segment<3>(7);
  *base_bg += dx.segment<3>(10);
  *base_ba += dx.segment<3>(13);
  *base_g += dx.segment<3>(16);
  for (int i = 0; i < cloneCount(); ++i) {
    PoseClone &c = clones_[i];
    const int off = base_dim_ + 6 * i;
    c.R_wi = c.R_wi * exp_so3(dx.segment<3>(off));
    c.p_wi += dx.segment<3>(off + 3);
  }
  return true;
}

void RsAugmentedState::acceptUpdate(const Eigen::MatrixXd &P_post) {
  if (P_post.rows() == dim() && P_post.cols() == dim() && P_post.allFinite()) {
    P_ = symmetrize(P_post);
    ++joint_update_count_;
  } else {
    ++rejected_update_count_;
  }
}

Eigen::MatrixXd RsAugmentedState::marginalizeAll() const {
  if (P_.rows() < base_dim_ || P_.cols() < base_dim_) return {};
  return P_.topLeftCorner(base_dim_, base_dim_);
}

bool RsAugmentedState::removeLastClone() {
  if (clones_.empty()) return false;
  const int c = dim() - kPoseErrorDim;
  if (c < base_dim_ || P_.rows() != dim()) return false;
  Eigen::MatrixXd keep(c, c);
  keep = P_.topLeftCorner(c, c);
  P_ = std::move(keep);
  clones_.pop_back();
  return true;
}

Eigen::MatrixXd appendPoseCloneCovariance(const Eigen::MatrixXd &P,
                                          int base_state_dim) {
  if (base_state_dim < kPoseErrorDim || P.rows() != base_state_dim ||
      P.cols() != base_state_dim || !P.allFinite()) return {};
  Eigen::MatrixXd out(base_state_dim + 6, base_state_dim + 6);
  out.setZero();
  out.topLeftCorner(base_state_dim, base_state_dim) = P;
  const Eigen::MatrixXd pose = P.topLeftCorner<6, 6>();
  out.topRightCorner(base_state_dim, 6) = P.leftCols<6>();
  out.bottomLeftCorner(6, base_state_dim) =
      out.topRightCorner(base_state_dim, 6).transpose();
  out.bottomRightCorner<6, 6>() = pose;
  return out;
}

bool propagateFrozenClones(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &F,
                           const Eigen::MatrixXd &Q,
                           int base_state_dim, Eigen::MatrixXd *P_out) {
  if (!P_out || base_state_dim < 6 || P.rows() < base_state_dim ||
      P.cols() != P.rows() || F.rows() != base_state_dim ||
      F.cols() != base_state_dim || Q.rows() != base_state_dim ||
      Q.cols() != base_state_dim ||
      !P.topLeftCorner(base_state_dim, base_state_dim).allFinite() ||
      !F.allFinite() || !Q.allFinite()) return false;
  const int n = static_cast<int>(P.rows());
  const int c = n - base_state_dim;
  if (c < 0 || c % 6 != 0) return false;
  Eigen::MatrixXd out = P;
  out.topLeftCorner(base_state_dim, base_state_dim) =
      F * P.topLeftCorner(base_state_dim, base_state_dim) * F.transpose() + Q;
  if (c > 0) {
    out.topRightCorner(base_state_dim, c) =
        F * P.topRightCorner(base_state_dim, c);
    out.bottomLeftCorner(c, base_state_dim) =
        out.topRightCorner(base_state_dim, c).transpose();
  }
  if (!out.allFinite()) return false;
  *P_out = symmetrize(out);
  return true;
}

bool jointCovarianceUpdate(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &H,
                           const Eigen::MatrixXd &R, int,
                           Eigen::MatrixXd *P_out) {
  if (!P_out || P.rows() != P.cols() || H.cols() != P.rows() ||
      R.rows() != R.cols() || H.rows() != R.rows() || !P.allFinite() ||
      !H.allFinite() || !R.allFinite()) return false;
  const int n = static_cast<int>(P.rows());
  const Eigen::MatrixXd S = H * P * H.transpose() + R;
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success) return false;
  const Eigen::MatrixXd K = ldlt.solve(H * P).transpose();
  const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n) - K * H;
  Eigen::MatrixXd out = A * P * A.transpose() + K * R * K.transpose();
  if (!out.allFinite()) return false;
  *P_out = symmetrize(out);
  return true;
}

Eigen::MatrixXd marginalizeClones(const Eigen::MatrixXd &P,
                                  int base_state_dim) {
  if (base_state_dim < 0 || P.rows() < base_state_dim ||
      P.cols() != P.rows()) return {};
  return P.topLeftCorner(base_state_dim, base_state_dim);
}

bool isSymmetricFinite(const Eigen::MatrixXd &P, double tolerance) {
  if (P.rows() != P.cols() || !P.allFinite()) return false;
  return (P - P.transpose()).norm() <=
         tolerance * std::max(1.0, P.norm());
}

std::string augmentedIntegrationBlocker() { return {}; }

}  // namespace fl2
}  // namespace paper_ports
