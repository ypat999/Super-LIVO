#pragma once

#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace fast_livo_split {

// FL2's calcBodyCov convention: range noise is metres and beam noise is
// degrees. The returned matrix is in the LiDAR frame, before state uncertainty.
inline Eigen::Matrix3d lidarMeasurementCovariance(const Eigen::Vector3d& p_b,
                                                  double dept_err,
                                                  double beam_err_deg) {
  const double range = p_b.norm();
  if (!(range > 1e-9) || !std::isfinite(range)) {
    return Eigen::Matrix3d::Identity() * 0.01;
  }
  const Eigen::Vector3d direction = p_b / range;
  const double beam_sin = std::sin(beam_err_deg * M_PI / 180.0);
  const double range_var = dept_err * dept_err;
  const double beam_var = std::pow(beam_sin * range, 2);
  Eigen::Matrix3d direction_cov =
      Eigen::Matrix3d::Identity() - direction * direction.transpose();
  return range_var * direction * direction.transpose() + beam_var * direction_cov;
}

struct PoseCovariance6 {
  Eigen::Matrix3d rotation{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d position{Eigen::Matrix3d::Zero()};
  // Cross block Cov(rotation, position), i.e. P(0:3, 3:6).
  Eigen::Matrix3d rotation_position{Eigen::Matrix3d::Zero()};
};

inline Eigen::Matrix3d worldPointCovariance(
    const Eigen::Vector3d& p_i, const Eigen::Matrix3d& R_wi,
    const Eigen::Matrix3d& body_var, const PoseCovariance6& pose_cov,
    bool include_cross_covariance = true) {
  Eigen::Matrix3d p_hat;
  p_hat << 0.0, -p_i.z(), p_i.y(),
           p_i.z(), 0.0, -p_i.x(),
           -p_i.y(), p_i.x(), 0.0;
  // p_w=R_wi*p_i+t_wi and both Super and FL2 use right-multiplied IMU
  // rotation error, hence J_r=-R_wi*[p_i]x and J_t=I.
  const Eigen::Matrix3d J_r = -R_wi * p_hat;
  Eigen::Matrix3d var = R_wi * body_var * R_wi.transpose() +
                        J_r * pose_cov.rotation * J_r.transpose() +
                        pose_cov.position;
  if (include_cross_covariance) {
    var += J_r * pose_cov.rotation_position +
           pose_cov.rotation_position.transpose() * J_r.transpose();
  }
  return 0.5 * (var + var.transpose());
}

}  // namespace fast_livo_split
