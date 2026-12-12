#pragma once

#include <cmath>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace visual_factor_adapters {

// Native FL2 publishes IMU-body poses on /LIVO2/imu_propagate, while A's
// pose cache and LioFrame.state.lidar_pose use T_wl = T_wi * T_il.
inline Eigen::Matrix4d propagatedLidarPose(const Eigen::Matrix4d& T_wi,
                                           const Eigen::Matrix4d& T_il,
                                           const std::string& body) {
  if (body == "lidar") return T_wi;
  return T_wi * T_il;
}

}  // namespace visual_factor_adapters
