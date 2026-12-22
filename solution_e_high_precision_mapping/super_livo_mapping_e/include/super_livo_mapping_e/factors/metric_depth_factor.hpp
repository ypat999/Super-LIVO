#pragma once

#include <algorithm>

#include <ceres/ceres.h>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

// One-dimensional LiDAR metric-depth support for a reference keyframe camera.
// The residual is (p_c.z - z_prior) / sigma. It leaves pixel coordinates and
// lateral landmark position to the reprojection factors.
class MetricDepthFactor {
 public:
  MetricDepthFactor(const Pose3d& T_ic, double depth_m, double sigma_m)
      : T_ic_(T_ic), depth_m_(depth_m),
        inv_sigma_(1.0 / std::max(sigma_m, 1e-3)) {}

  template <typename T>
  bool operator()(const T* const pose, const T* const p_w, T* residual) const {
    const Eigen::Quaternion<T> q(pose[0], pose[1], pose[2], pose[3]);
    const Eigen::Matrix<T, 3, 3> R_wi = q.normalized().toRotationMatrix();
    Eigen::Matrix<T, 3, 1> v_i;
    v_i << T(p_w[0]) - pose[4], T(p_w[1]) - pose[5], T(p_w[2]) - pose[6];
    const Eigen::Matrix<T, 3, 1> v_c =
        T_ic_.linear().transpose().template cast<T>() * R_wi.transpose() * v_i -
        T_ic_.linear().transpose().template cast<T>() * T_ic_.translation().template cast<T>();
    residual[0] = (v_c.z() - T(depth_m_)) * T(inv_sigma_);
    return ceres::IsFinite(residual[0]);
  }

  static ceres::CostFunction* Create(const Pose3d& T_ic, double depth_m,
                                     double sigma_m) {
    return new ceres::AutoDiffCostFunction<MetricDepthFactor, 1, 7, 3>(
        new MetricDepthFactor(T_ic, depth_m, sigma_m));
  }

 private:
  Pose3d T_ic_;
  double depth_m_;
  double inv_sigma_;
};

}  // namespace super_livo_mapping_e
