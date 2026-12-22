#pragma once

#include <algorithm>
#include <ceres/ceres.h>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {

// Optimizes T_ic (camera -> IMU) with all poses and landmarks fixed.
class CameraExtrinsicReprojectionFactor {
 public:
  CameraExtrinsicReprojectionFactor(const Pose3d& T_wi, const Vector3d& p_w,
                                    const Vector2d& uv, const CameraModel& camera,
                                    double sigma_px = 1.0)
      : T_wi_(T_wi), p_w_(p_w), uv_(uv), camera_(camera),
        inv_sigma_(1.0 / std::max(sigma_px, 0.1)) {}

  template <typename T>
  bool operator()(const T* const extrinsic, T* residual) const {
    const Eigen::Quaternion<T> q(extrinsic[0], extrinsic[1], extrinsic[2], extrinsic[3]);
    const Eigen::Matrix<T, 3, 3> R_ic = q.normalized().toRotationMatrix();
    Eigen::Matrix<T, 3, 1> delta;
    delta << T(p_w_.x()) - T(T_wi_.translation().x()),
             T(p_w_.y()) - T(T_wi_.translation().y()),
             T(p_w_.z()) - T(T_wi_.translation().z());
    const Eigen::Matrix<T, 3, 1> p_i = T_wi_.linear().transpose().template cast<T>() * delta;
    Eigen::Matrix<T, 3, 1> t_ic;
    t_ic << extrinsic[4], extrinsic[5], extrinsic[6];
    const Eigen::Matrix<T, 3, 1> p_c = R_ic.transpose() * (p_i - t_ic);
    if (p_c.z() <= T(1e-4)) {
      residual[0] = T(1e4); residual[1] = T(1e4); return true;
    }
    residual[0] = T(inv_sigma_) * (T(camera_.fx) * p_c.x() / p_c.z() +
                                   T(camera_.cx) - T(uv_.x()));
    residual[1] = T(inv_sigma_) * (T(camera_.fy) * p_c.y() / p_c.z() +
                                   T(camera_.cy) - T(uv_.y()));
    return ceres::IsFinite(residual[0]) && ceres::IsFinite(residual[1]);
  }

  static ceres::CostFunction* Create(const Pose3d& T_wi, const Vector3d& p_w,
                                     const Vector2d& uv, const CameraModel& camera,
                                     double sigma_px = 1.0) {
    return new ceres::AutoDiffCostFunction<CameraExtrinsicReprojectionFactor, 2, 7>(
        new CameraExtrinsicReprojectionFactor(T_wi, p_w, uv, camera, sigma_px));
  }

 private:
  Pose3d T_wi_;
  Vector3d p_w_;
  Vector2d uv_;
  CameraModel camera_;
  double inv_sigma_;
};

// Optimizes T_il (LiDAR -> IMU) against a fixed reference plane. Observations
// already deskewed into IMU coordinates are intentionally not accepted here.
class LidarExtrinsicPlaneFactor {
 public:
  LidarExtrinsicPlaneFactor(const Pose3d& T_wi, const Vector3d& p_l,
                            const Vector3d& normal_w, const Vector3d& plane_point,
                            double sigma_m)
      : T_wi_(T_wi), p_l_(p_l), n_w_(normal_w), q_w_(plane_point),
        inv_sigma_(1.0 / std::max(sigma_m, 1e-4)) {}

  template <typename T>
  bool operator()(const T* const extrinsic, T* residual) const {
    const Eigen::Quaternion<T> q(extrinsic[0], extrinsic[1], extrinsic[2], extrinsic[3]);
    const Eigen::Matrix<T, 3, 3> R_il = q.normalized().toRotationMatrix();
    Eigen::Matrix<T, 3, 1> p_i = R_il * p_l_.template cast<T>() +
                                 Eigen::Matrix<T, 3, 1>(extrinsic[4], extrinsic[5], extrinsic[6]);
    Eigen::Matrix<T, 3, 1> p_w = T_wi_.linear().template cast<T>() * p_i +
                                  T_wi_.translation().template cast<T>();
    residual[0] = T(inv_sigma_) *
                  (n_w_.template cast<T>().dot(p_w - q_w_.template cast<T>()));
    return ceres::IsFinite(residual[0]);
  }

  static ceres::CostFunction* Create(const Pose3d& T_wi, const Vector3d& p_l,
                                     const Vector3d& normal_w,
                                     const Vector3d& plane_point, double sigma_m) {
    return new ceres::AutoDiffCostFunction<LidarExtrinsicPlaneFactor, 1, 7>(
        new LidarExtrinsicPlaneFactor(T_wi, p_l, normal_w, plane_point, sigma_m));
  }

 private:
  Pose3d T_wi_;
  Vector3d p_l_;
  Vector3d n_w_;
  Vector3d q_w_;
  double inv_sigma_;
};

}  // namespace super_livo_mapping_e
