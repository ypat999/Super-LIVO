#pragma once

#include <ceres/ceres.h>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

// r = pi(T_ci (R_wi^T(p_w-p_wi))) - z.
// Optimizes world-left IMU pose and world XYZ landmark. Camera-IMU extrinsic
// is fixed in the primary BA; a separate calibration parameter block can wrap
// the same projection once enabled.
class ReprojectionFactor {
 public:
  ReprojectionFactor(const Vector2d& measured, const Pose3d& T_ic,
                     const CameraModel& camera, double sigma = 1.0)
      : uv_(measured), T_ic_(T_ic), camera_(camera), inv_sigma_(1.0 / std::max(sigma, 0.1)) {}

  template <typename T>
  bool operator()(const T* const pose, const T* const p_w, T* residual) const {
    const T qw = pose[0], qx = pose[1], qy = pose[2], qz = pose[3];
    const T px = pose[4], py = pose[5], pz = pose[6];
    T dx = T(p_w[0]) - px;
    T dy = T(p_w[1]) - py;
    T dz = T(p_w[2]) - pz;
    Eigen::Quaternion<T> q(qw, qx, qy, qz);
    q.normalize();
    Eigen::Matrix<T, 3, 1> delta_w;
    delta_w << dx, dy, dz;
    const Eigen::Matrix<T, 3, 3> R_wi = q.toRotationMatrix();
    const Eigen::Matrix<T, 3, 1> v_i = R_wi.transpose() * delta_w;
    const T vix = v_i.x(), viy = v_i.y(), viz = v_i.z();

    // T_ic maps camera into IMU, hence p_c = T_ic^{-1} p_i.
    const Pose3d T_ci = T_ic_.inverse();
    const Eigen::Matrix3d& R_ci = T_ci.linear();
    const Eigen::Vector3d& t_ci = T_ci.translation();
    const T cx = T(R_ci(0, 0)) * vix + T(R_ci(0, 1)) * viy + T(R_ci(0, 2)) * viz + T(t_ci.x());
    const T cy = T(R_ci(1, 0)) * vix + T(R_ci(1, 1)) * viy + T(R_ci(1, 2)) * viz + T(t_ci.y());
    const T cz = T(R_ci(2, 0)) * vix + T(R_ci(2, 1)) * viy + T(R_ci(2, 2)) * viz + T(t_ci.z());
    if (cz <= T(1e-4)) {
      // Keep evaluation finite during aggressive initial steps. Returning
      // false from AutoDiff aborts the whole Ceres solve; a large residual
      // lets the robust kernel and line search reject the invalid region.
      residual[0] = T(1e4);
      residual[1] = T(1e4);
      return true;
    }
    residual[0] = T(inv_sigma_) * (T(camera_.fx) * cx / cz + T(camera_.cx) - T(uv_.x()));
    residual[1] = T(inv_sigma_) * (T(camera_.fy) * cy / cz + T(camera_.cy) - T(uv_.y()));
    return ceres::IsFinite(residual[0]) && ceres::IsFinite(residual[1]);
  }

  static ceres::CostFunction* Create(const Vector2d& uv, const Pose3d& T_ic,
                                     const CameraModel& camera, double sigma = 1.0) {
    return new ceres::AutoDiffCostFunction<ReprojectionFactor, 2, 7, 3>(
        new ReprojectionFactor(uv, T_ic, camera, sigma));
  }

 private:
  Vector2d uv_;
  Pose3d T_ic_;
  CameraModel camera_;
  double inv_sigma_;
};

}  // namespace super_livo_mapping_e
