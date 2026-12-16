#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

inline Matrix3d hat(const Vector3d& w) {
  Matrix3d W;
  W << 0.0, -w.z(), w.y(),
       w.z(), 0.0, -w.x(),
       -w.y(), w.x(), 0.0;
  return W;
}

inline Vector3d vee(const Matrix3d& W) {
  return Vector3d(W(2, 1) - W(1, 2),
                  W(0, 2) - W(2, 0),
                  W(1, 0) - W(0, 1)) * 0.5;
}

inline Matrix3d expSO3(const Vector3d& w) {
  const double theta2 = w.squaredNorm();
  const Matrix3d W = hat(w);
  if (theta2 < 1e-16) return Matrix3d::Identity() + W + 0.5 * W * W;
  const double theta = std::sqrt(theta2);
  return Matrix3d::Identity() + std::sin(theta) / theta * W +
         (1.0 - std::cos(theta)) / theta2 * W * W;
}

inline Vector3d logSO3(const Matrix3d& R) {
  const double cos_theta = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  const Vector3d v = vee(R - R.transpose());
  if (theta < 1e-8) return 0.5 * v;
  if (M_PI - theta < 1e-6) {
    // Stable near pi: recover the axis from the symmetric part.
    Matrix3d A = 0.5 * (R + Matrix3d::Identity());
    Vector3d axis = Vector3d(std::max(0.0, A(0, 0)),
                             std::max(0.0, A(1, 1)),
                             std::max(0.0, A(2, 2))).cwiseSqrt();
    int idx;
    axis.maxCoeff(&idx);
    const Vector3d col = A.col(idx);
    if (idx != 0) axis.x() = col.x() / axis.x();
    if (idx != 1) axis.y() = col.y() / axis.y();
    if (idx != 2) axis.z() = col.z() / axis.z();
    axis.normalize();
    if (v.dot(axis) < 0.0) axis = -axis;
    return axis * theta;
  }
  return 0.5 * v * (theta / std::sin(theta));
}

inline Matrix3d rightJacobianSO3(const Vector3d& w) {
  const double theta2 = w.squaredNorm();
  const Matrix3d W = hat(w);
  if (theta2 < 1e-12) return Matrix3d::Identity() - 0.5 * W + W * W / 6.0;
  const double theta = std::sqrt(theta2);
  return Matrix3d::Identity() - (1.0 - std::cos(theta)) / theta2 * W +
         (theta - std::sin(theta)) / (theta2 * theta) * W * W;
}

inline Matrix3d leftJacobianSO3(const Vector3d& w) {
  return rightJacobianSO3(-w);
}

inline Pose3d makePose(const Matrix3d& R, const Vector3d& p) {
  Pose3d T = Pose3d::Identity();
  T.linear() = R;
  T.translation() = p;
  return T;
}

inline Pose3d expSE3(const Eigen::Matrix<double, 6, 1>& xi) {
  const Vector3d w = xi.head<3>();
  const Vector3d v = xi.tail<3>();
  const double theta2 = w.squaredNorm();
  const Matrix3d W = hat(w);
  Matrix3d V;
  if (theta2 < 1e-12) {
    V = Matrix3d::Identity() + 0.5 * W + W * W / 6.0;
  } else {
    const double theta = std::sqrt(theta2);
    V = Matrix3d::Identity() + (1.0 - std::cos(theta)) / theta2 * W +
        (theta - std::sin(theta)) / (theta2 * theta) * W * W;
  }
  return makePose(expSO3(w), V * v);
}

inline Eigen::Matrix<double, 6, 1> logSE3(const Pose3d& T) {
  Eigen::Matrix<double, 6, 1> xi;
  const Vector3d w = logSO3(T.linear());
  const double theta2 = w.squaredNorm();
  Matrix3d Vinv;
  if (theta2 < 1e-12) {
    Vinv = Matrix3d::Identity() - 0.5 * hat(w);
  } else {
    const double theta = std::sqrt(theta2);
    const Matrix3d W = hat(w);
    const double a = (1.0 - 0.5 * theta / std::tan(0.5 * theta)) / theta2;
    Vinv = Matrix3d::Identity() - 0.5 * W + a * W * W;
  }
  xi.head<3>() = w;
  xi.tail<3>() = Vinv * T.translation();
  return xi;
}

// World/left perturbation used throughout E:
// T' = Exp([dtheta, dp]) * T; R' = Exp(dtheta) R, p' = p + dp + O(dtheta).
inline Pose3d applyWorldPerturbation(const Pose3d& T,
                                    const Eigen::Matrix<double, 6, 1>& dx) {
  // Local chart: R' = Exp(dtheta) R, p' = p + dp. This is not the SE3
  // exponential's V*dp translation; it makes the world-left Jacobians explicit.
  return makePose(expSO3(dx.head<3>()) * T.linear(), T.translation() + dx.tail<3>());
}

inline Pose3d interpolateSE3(const Pose3d& T0, const Pose3d& T1, double alpha) {
  alpha = std::clamp(alpha, 0.0, 1.0);
  const Pose3d delta = T0.inverse() * T1;
  return T0 * expSE3(logSE3(delta) * alpha);
}

}  // namespace super_livo_mapping_e
