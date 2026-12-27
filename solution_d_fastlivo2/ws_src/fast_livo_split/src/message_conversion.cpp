#include "fast_livo_split/message_conversion.hpp"

#include <cmath>

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/time.hpp>

namespace fast_livo_split {

builtin_interfaces::msg::Time stampSeconds(double seconds) {
  builtin_interfaces::msg::Time stamp;
  if (!std::isfinite(seconds) || seconds < 0.0) return stamp;
  stamp.sec = static_cast<int32_t>(std::floor(seconds));
  stamp.nanosec = static_cast<uint32_t>(
      std::llround((seconds - std::floor(seconds)) * 1e9));
  if (stamp.nanosec >= 1000000000U) {
    ++stamp.sec;
    stamp.nanosec = 0;
  }
  return stamp;
}

double secondsFromStamp(const builtin_interfaces::msg::Time& stamp) {
  return rclcpp::Time(stamp).seconds();
}

sensor_msgs::msg::PointCloud2 toCloudMsg(const CloudI& cloud, double stamp,
                                         const std::string& frame_id) {
  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.stamp = stampSeconds(stamp);
  msg.header.frame_id = frame_id;
  return msg;
}

bool fromCloudMsg(const sensor_msgs::msg::PointCloud2& msg, CloudI& cloud,
                  std::string* error) {
  try {
    pcl::fromROSMsg(msg, cloud);
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
  return true;
}

void fillState(fast_livo_split_msgs::msg::LioState& state,
               const Eigen::Isometry3d& T_wi, double stamp,
               const Eigen::Isometry3d& T_wl,
               const Eigen::Isometry3d& T_wl_prop, bool has_prop,
               const Eigen::Vector3d& v_w, const Eigen::Vector3d& bg,
               const Eigen::Vector3d& ba, const Eigen::Vector3d& gravity,
               double inv_expo, const Eigen::MatrixXd& covariance,
               const std::string& state_kind) {
  state.schema_version = fast_livo_split_msgs::msg::LioState::SCHEMA_VERSION;
  state.odom.header.stamp = stampSeconds(stamp);
  state.odom.header.frame_id = "camera_init";
  state.odom.child_frame_id = "imu";
  state.odom.pose.pose = toMsg(T_wi);
  state.odom.twist.twist.linear.x = v_w.x();
  state.odom.twist.twist.linear.y = v_w.y();
  state.odom.twist.twist.linear.z = v_w.z();
  state.lidar_pose = toMsg(T_wl);
  state.propagated_pose = toMsg(T_wl_prop);
  state.has_propagated_state = has_prop;
  state.bias_gyro = {bg.x(), bg.y(), bg.z()};
  state.bias_accel = {ba.x(), ba.y(), ba.z()};
  state.gravity_world = {gravity.x(), gravity.y(), gravity.z()};
  state.inv_expo_time = inv_expo;
  state.state_kind = state_kind;
  state.covariance.clear();
  state.covariance_dim = 0;
  state.has_full_state = false;
  const bool full_size = (covariance.rows() == 18 || covariance.rows() == 19) &&
                         covariance.cols() == covariance.rows();
  const auto serialize = [&](int dim) {
    state.covariance_dim = static_cast<uint32_t>(dim);
    state.covariance.reserve(static_cast<size_t>(dim * dim));
    for (int r = 0; r < dim; ++r) {
      for (int c = 0; c < dim; ++c) {
        state.covariance.push_back(covariance(r, c));
      }
    }
  };
  if (full_size && covariance.allFinite()) {
    serialize(static_cast<int>(covariance.rows()));
    // has_full_state is set by producers after filling verified velocity,
    // bias and gravity fields. A complete covariance alone does not make
    // placeholder zeros a valid full navigation state.
  } else if (covariance.rows() >= 6 && covariance.cols() >= 6 &&
             covariance.topLeftCorner<6, 6>().allFinite()) {
    // Super's velocity/bias/gravity blocks may be unavailable or numerically
    // invalid. Preserve the independently useful pose block without claiming
    // that the full state covariance is valid.
    serialize(6);
  }
}

bool validateFrame(const fast_livo_split_msgs::msg::LioFrame& frame,
                   std::string& error) {
  if (frame.schema_version < 1 ||
      frame.schema_version > fast_livo_split_msgs::msg::LioFrame::SCHEMA_VERSION) {
    error = "unsupported LioFrame schema_version";
    return false;
  }
  const double stamp = framePoseTime(frame);
  if (!std::isfinite(stamp) || stamp <= 0.0) {
    error = "non-finite or missing pose time";
    return false;
  }
  if (frame.schema_version >= 3 &&
      (!std::isfinite(frame.pose_time) || frame.pose_time <= 0.0)) {
    error = "v3 frame requires explicit pose_time";
    return false;
  }
  if (!frame.state.has_full_state && frame.map_mode == frame.MAP_FULL_VOXEL) {
    error = "full-voxel map requires full state";
    return false;
  }
  if (frame.map_mode > frame.MAP_FULL_VOXEL) {
    error = "unknown map_mode";
    return false;
  }
  return true;
}

}  // namespace fast_livo_split
