#pragma once

#include <ceres/ceres.h>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

// Experimental continuous-time world-left correction for one LiDAR point.
//
// p_w0 is the point at the initial trajectory. q_a0 = T_a0^-1 p_w0 and
// q_b0 = T_b0^-1 p_w0 are fixed coordinates in the two initial keyframe
// frames. At evaluation, T_a q_a0 = C_a p_w0 and T_b q_b0 = C_b p_w0, where
// C_a/C_b are the current world-left corrections. The residual uses a linear
// blend of the two corrected world points:
//
//   r = n_w^T [(1-alpha) T_a q_a0 + alpha T_b q_b0 - q_w] / sigma.
//
// alpha=0/1 therefore reduces exactly to the single-keyframe LidarPlaneFactor.
// Intermediate alpha is an explicit first-order correction-blend model, not a
// claim of full SE3 spline interpolation or continuous-time deskew inside BA.
class ContinuousLidarPlaneFactor {
 public:
  ContinuousLidarPlaneFactor(const Vector3d& q_a0, const Vector3d& q_b0,
                             const Vector3d& normal_w, const Vector3d& q_w,
                             double sigma, double alpha)
      : q_a0_(q_a0), q_b0_(q_b0), n_(normal_w.normalized()), q_(q_w),
        inv_sigma_(1.0 / std::max(sigma, 1e-4)), alpha_(alpha) {}

  template <typename T>
  bool operator()(const T* const pose_a, const T* const pose_b, T* residual) const {
    const T p_w[3] = {
        T(1.0 - alpha_) * transformedX(pose_a, q_a0_) +
            T(alpha_) * transformedX(pose_b, q_b0_),
        T(1.0 - alpha_) * transformedY(pose_a, q_a0_) +
            T(alpha_) * transformedY(pose_b, q_b0_),
        T(1.0 - alpha_) * transformedZ(pose_a, q_a0_) +
            T(alpha_) * transformedZ(pose_b, q_b0_)};
    const T wx = p_w[0] - T(q_.x());
    const T wy = p_w[1] - T(q_.y());
    const T wz = p_w[2] - T(q_.z());
    residual[0] = T(inv_sigma_) *
                  (T(n_.x()) * wx + T(n_.y()) * wy + T(n_.z()) * wz);
    return true;
  }

  static ceres::CostFunction* Create(const Vector3d& q_a0, const Vector3d& q_b0,
                                     const Vector3d& n, const Vector3d& q,
                                     double sigma, double alpha) {
    return new ceres::AutoDiffCostFunction<ContinuousLidarPlaneFactor, 1, 7, 7>(
        new ContinuousLidarPlaneFactor(q_a0, q_b0, n, q, sigma, alpha));
  }

 private:
  template <typename T>
  static T transformedX(const T* pose, const Vector3d& p) {
    const T qw = pose[0], qx = pose[1], qy = pose[2], qz = pose[3];
    const T x = T(p.x()), y = T(p.y()), z = T(p.z());
    return (T(1) - T(2) * (qy * qy + qz * qz)) * x +
           T(2) * (qx * qy - qz * qw) * y +
           T(2) * (qx * qz + qy * qw) * z + pose[4];
  }

  template <typename T>
  static T transformedY(const T* pose, const Vector3d& p) {
    const T qw = pose[0], qx = pose[1], qy = pose[2], qz = pose[3];
    const T x = T(p.x()), y = T(p.y()), z = T(p.z());
    return T(2) * (qx * qy + qz * qw) * x +
           (T(1) - T(2) * (qx * qx + qz * qz)) * y +
           T(2) * (qy * qz - qx * qw) * z + pose[5];
  }

  template <typename T>
  static T transformedZ(const T* pose, const Vector3d& p) {
    const T qw = pose[0], qx = pose[1], qy = pose[2], qz = pose[3];
    const T x = T(p.x()), y = T(p.y()), z = T(p.z());
    return T(2) * (qx * qz - qy * qw) * x +
           T(2) * (qy * qz + qx * qw) * y +
           (T(1) - T(2) * (qx * qx + qy * qy)) * z + pose[6];
  }

  Vector3d q_a0_, q_b0_;
  Vector3d n_, q_;
  double inv_sigma_;
  double alpha_;
};

}  // namespace super_livo_mapping_e
