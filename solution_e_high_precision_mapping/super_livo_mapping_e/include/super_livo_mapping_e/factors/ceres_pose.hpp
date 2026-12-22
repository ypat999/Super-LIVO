#pragma once

#include <ceres/ceres.h>

#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {

// Ceres stores quaternion [w,x,y,z] followed by world position [x,y,z].
// World-left update: q' = Exp(dtheta) * q, p' = p + dp.
class WorldPoseParameterization : public ceres::LocalParameterization {
 public:
  bool Plus(const double* x, const double* delta, double* x_plus_delta) const override {
    const Eigen::Quaterniond q(x[0], x[1], x[2], x[3]);
    const Vector3d p(x[4], x[5], x[6]);
    const Vector3d dtheta(delta[0], delta[1], delta[2]);
    const Vector3d dp(delta[3], delta[4], delta[5]);
    const Eigen::Quaterniond dq = Eigen::Quaterniond(expSO3(dtheta));
    const Eigen::Quaterniond q2 = (dq * q).normalized();
    x_plus_delta[0] = q2.w();
    x_plus_delta[1] = q2.x();
    x_plus_delta[2] = q2.y();
    x_plus_delta[3] = q2.z();
    x_plus_delta[4] = p.x() + dp.x();
    x_plus_delta[5] = p.y() + dp.y();
    x_plus_delta[6] = p.z() + dp.z();
    return true;
  }

  bool ComputeJacobian(const double* x, double* jacobian) const override {
    // Ambient quaternion derivative for left multiplication at identity:
    // dq = 0.5 * [0, dtheta] * q. Position uses identity.
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> J(jacobian);
    J.setZero();
    const double w = x[0], qx = x[1], qy = x[2], qz = x[3];
    J(0, 0) = -0.5 * qx; J(0, 1) = -0.5 * qy; J(0, 2) = -0.5 * qz;
    J(1, 0) = 0.5 * w;   J(1, 1) = 0.5 * qz;  J(1, 2) = -0.5 * qy;
    J(2, 0) = -0.5 * qz; J(2, 1) = 0.5 * w;   J(2, 2) = 0.5 * qx;
    J(3, 0) = 0.5 * qy;  J(3, 1) = -0.5 * qx; J(3, 2) = 0.5 * w;
    // Rows above implement q' = [1, 0.5 dtheta] * q, matching Plus.
    J.block<3, 3>(4, 3).setIdentity();
    return true;
  }

  int GlobalSize() const override { return 7; }
  int LocalSize() const override { return 6; }
};

// Translation-only control. The stored quaternion is exactly preserved while
// Ceres optimizes three translational degrees of freedom.
class TranslationOnlyPoseParameterization : public ceres::LocalParameterization {
 public:
  bool Plus(const double* x, const double* delta, double* x_plus_delta) const override {
    for (int i = 0; i < 4; ++i) x_plus_delta[i] = x[i];
    for (int i = 0; i < 3; ++i) x_plus_delta[4 + i] = x[4 + i] + delta[i];
    return true;
  }

  bool ComputeJacobian(const double*, double* jacobian) const override {
    Eigen::Map<Eigen::Matrix<double, 7, 3, Eigen::RowMajor>> J(jacobian);
    J.setZero();
    J.block<3, 3>(4, 0).setIdentity();
    return true;
  }

  int GlobalSize() const override { return 7; }
  int LocalSize() const override { return 3; }
};

inline Pose3d poseFromParameters(const double* x) {
  const Eigen::Quaterniond q(x[0], x[1], x[2], x[3]);
  return makePose(q.normalized().toRotationMatrix(), Vector3d(x[4], x[5], x[6]));
}

inline void poseToParameters(const Pose3d& T, double* x) {
  const Eigen::Quaterniond q(T.linear());
  x[0] = q.w(); x[1] = q.x(); x[2] = q.y(); x[3] = q.z();
  x[4] = T.translation().x();
  x[5] = T.translation().y();
  x[6] = T.translation().z();
}

template <typename T>
void worldPosePlus(const T* x, const T* delta, T* x_plus) {
  // Jet-compatible small-angle SO3 exponential. Ceres AutoDiff cost functions
  // use this only for local inverse composition, not for parameterization.
  const T theta2 = delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2];
  const T half = T(0.5);
  T dw = T(1.0) - theta2 / T(8.0);
  T dx = half * delta[0];
  T dy = half * delta[1];
  T dz = half * delta[2];
  const T qw = x[0], qx = x[1], qy = x[2], qz = x[3];
  x_plus[0] = dw * qw - dx * qx - dy * qy - dz * qz;
  x_plus[1] = dw * qx + dx * qw + dy * qz - dz * qy;
  x_plus[2] = dw * qy - dx * qz + dy * qw + dz * qx;
  x_plus[3] = dw * qz + dx * qy - dy * qx + dz * qw;
  x_plus[4] = x[4] + delta[3];
  x_plus[5] = x[5] + delta[4];
  x_plus[6] = x[6] + delta[5];
}

}  // namespace super_livo_mapping_e
