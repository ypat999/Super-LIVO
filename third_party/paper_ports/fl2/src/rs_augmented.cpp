#include "rs_augmented.h"

#include <cmath>

namespace paper_ports {
namespace fl2 {

Eigen::MatrixXd appendPoseCloneCovariance(const Eigen::MatrixXd &P,
                                          int base_state_dim) {
  if (base_state_dim < kPoseErrorDim || P.rows() != base_state_dim ||
      P.cols() != base_state_dim || !P.allFinite()) {
    return {};
  }
  Eigen::MatrixXd out(base_state_dim + kPoseErrorDim,
                      base_state_dim + kPoseErrorDim);
  out.setZero();
  out.topLeftCorner(base_state_dim, base_state_dim) = P;
  const auto pose = P.topLeftCorner<kPoseErrorDim, kPoseErrorDim>();
  out.topRightCorner(base_state_dim, kPoseErrorDim) =
      P.leftCols(kPoseErrorDim);
  out.bottomLeftCorner(kPoseErrorDim, base_state_dim) =
      out.topRightCorner(base_state_dim, kPoseErrorDim).transpose();
  out.bottomRightCorner<kPoseErrorDim, kPoseErrorDim>() = pose;
  return out;
}

bool propagateFrozenClones(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &F,
                           const Eigen::MatrixXd &Q,
                           int base_state_dim,
                           Eigen::MatrixXd *P_out) {
  if (!P_out || base_state_dim < kPoseErrorDim ||
      P.rows() < base_state_dim || P.cols() != P.rows() ||
      F.rows() != base_state_dim || F.cols() != base_state_dim ||
      Q.rows() != base_state_dim || Q.cols() != base_state_dim ||
      P.topLeftCorner(base_state_dim, base_state_dim).allFinite() == false ||
      F.allFinite() == false || Q.allFinite() == false) {
    return false;
  }
  const int n = static_cast<int>(P.rows());
  const int c = n - base_state_dim;
  if (c < 0 || c % kPoseErrorDim != 0) return false;

  Eigen::MatrixXd out = P;
  out.topLeftCorner(base_state_dim, base_state_dim) =
      F * P.topLeftCorner(base_state_dim, base_state_dim) * F.transpose() + Q;
  if (c > 0) {
    out.topRightCorner(base_state_dim, c) =
        F * P.topRightCorner(base_state_dim, c);
    out.bottomLeftCorner(c, base_state_dim) =
        out.topRightCorner(base_state_dim, c).transpose();
    // bottomRightCorner(c,c) intentionally remains unchanged.
  }
  if (!out.allFinite()) return false;
  *P_out = std::move(out);
  return true;
}

bool jointCovarianceUpdate(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &H,
                           const Eigen::MatrixXd &R,
                           int base_state_dim,
                           Eigen::MatrixXd *P_out) {
  if (!P_out || P.rows() != P.cols() || H.cols() != P.rows() ||
      R.rows() != R.cols() || H.rows() != R.rows() ||
      base_state_dim < kPoseErrorDim || base_state_dim > P.rows() ||
      !P.allFinite() || !H.allFinite() || !R.allFinite()) {
    return false;
  }
  const int n = static_cast<int>(P.rows());
  const int m = static_cast<int>(H.rows());
  const Eigen::MatrixXd S = H * P * H.transpose() + R;
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success) return false;
  const Eigen::MatrixXd K = ldlt.solve(H * P).transpose();  // n x m
  if (!K.allFinite()) return false;
  const Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n) - K * H;
  Eigen::MatrixXd out = A * P * A.transpose() + K * R * K.transpose();
  out = 0.5 * (out + out.transpose());
  if (!out.allFinite()) return false;
  *P_out = std::move(out);
  return true;
}

Eigen::MatrixXd marginalizeClones(const Eigen::MatrixXd &P,
                                  int base_state_dim) {
  if (base_state_dim < 0 || P.rows() < base_state_dim ||
      P.cols() != P.rows()) {
    return {};
  }
  return P.topLeftCorner(base_state_dim, base_state_dim);
}

bool isSymmetricFinite(const Eigen::MatrixXd &P, double tolerance) {
  if (P.rows() != P.cols() || !P.allFinite()) return false;
  return (P - P.transpose()).norm() <=
         tolerance * std::max(1.0, P.norm());
}

std::string augmentedIntegrationBlocker() {
  return
      "BLOCKED: StatesGroup is a fixed 19D SO(3)+R16 manifold and "
      "ImuProcess::UndistortPcl overwrites its 19x19 covariance at every IMU "
      "step; LIO and VIO construct 19x19 H_T_H/K/G and mutate only that base "
      "state. There is no exposure-time clone insertion hook before image "
      "propagation, no variable-dimension state correction, no LiDAR prior "
      "gain into clone columns, and no frame-end clone ownership/reset. "
      "Wiring only the six pose columns into H would update neither nominal "
      "clone poses nor P cross-blocks. A safe implementation requires an "
      "explicit augmented state/covariance type threaded through IMU "
      "propagation, ESKF updates and marginalization, not a local VIO-only "
      "constant-motion approximation.";
}

}  // namespace fl2
}  // namespace paper_ports
