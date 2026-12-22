#pragma once

#include <ceres/ceres.h>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

// r = n_w^T (R_wi p_i + p_wi - q_w) / sigma, p_i = T_il p_l.
// The plane is a fixed reference from other scans. World-left pose update
// gives dr/dtheta = n^T (-R_wi [p_i]x), dr/dp = n^T.
class LidarPlaneFactor {
 public:
  LidarPlaneFactor(const Vector3d& p_i, const Vector3d& normal_w,
                   const Vector3d& q_w, double sigma)
      : p_i_(p_i), n_(normal_w.normalized()), q_(q_w),
        inv_sigma_(1.0 / std::max(sigma, 1e-4)) {}

  template <typename T>
  bool operator()(const T* const pose, T* residual) const {
    const T qw = pose[0], qx = pose[1], qy = pose[2], qz = pose[3];
    const T px = pose[4], py = pose[5], pz = pose[6];
    const T x = T(p_i_.x()), y = T(p_i_.y()), z = T(p_i_.z());
    const T rx = (T(1) - T(2) * (qy * qy + qz * qz)) * x +
                 T(2) * (qx * qy - qz * qw) * y +
                 T(2) * (qx * qz + qy * qw) * z;
    const T ry = T(2) * (qx * qy + qz * qw) * x +
                 (T(1) - T(2) * (qx * qx + qz * qz)) * y +
                 T(2) * (qy * qz - qx * qw) * z;
    const T rz = T(2) * (qx * qz - qy * qw) * x +
                 T(2) * (qy * qz + qx * qw) * y +
                 (T(1) - T(2) * (qx * qx + qy * qy)) * z;
    const T wx = rx + px - T(q_.x());
    const T wy = ry + py - T(q_.y());
    const T wz = rz + pz - T(q_.z());
    residual[0] = T(inv_sigma_) *
                  (T(n_.x()) * wx + T(n_.y()) * wy + T(n_.z()) * wz);
    return true;
  }

  static ceres::CostFunction* Create(const Vector3d& p_i, const Vector3d& n,
                                     const Vector3d& q, double sigma) {
    return new ceres::AutoDiffCostFunction<LidarPlaneFactor, 1, 7>(
        new LidarPlaneFactor(p_i, n, q, sigma));
  }

  static double Evaluate(const Pose3d& T_wi, const Vector3d& p_i,
                         const Vector3d& n, const Vector3d& q) {
    return n.dot(T_wi * p_i - q);
  }

 private:
  Vector3d p_i_;
  Vector3d n_;
  Vector3d q_;
  double inv_sigma_;
};

}  // namespace super_livo_mapping_e
