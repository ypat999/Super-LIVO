#include "super_livo_visual_a/combo/fl2_pose_bridge_msg.hpp"

#include <cmath>
#include <limits>

#include <rclcpp/time.hpp>

namespace superlivo_a::combo {
namespace {

constexpr double kMinimumQuaternionNorm = 1e-12;

void copyVector3(const geometry_msgs::msg::Vector3& src, Eigen::Vector3d& dst) {
  dst = Eigen::Vector3d(src.x, src.y, src.z);
}

void copyVector3(const std::array<double, 3>& src, Eigen::Vector3d& dst) {
  dst = Eigen::Vector3d(src[0], src[1], src[2]);
}

}  // namespace

Eigen::Isometry3d fl2PoseFromRos(const geometry_msgs::msg::Pose& pose) {
  const Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x,
                              pose.orientation.y, pose.orientation.z);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  if (!q.coeffs().allFinite() || q.norm() < kMinimumQuaternionNorm) {
    T.matrix().setConstant(std::numeric_limits<double>::quiet_NaN());
    return T;
  }
  T.linear() = q.normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(pose.position.x, pose.position.y,
                                    pose.position.z);
  if (!T.matrix().allFinite()) {
    T.matrix().setConstant(std::numeric_limits<double>::quiet_NaN());
  }
  return T;
}

geometry_msgs::msg::Pose fl2PoseToRos(const Eigen::Isometry3d& T) {
  geometry_msgs::msg::Pose pose;
  const Eigen::Quaterniond q(T.rotation());
  pose.position.x = T.translation().x();
  pose.position.y = T.translation().y();
  pose.position.z = T.translation().z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

PoseFrame toFl2PoseFrame(const Fl2LioFrameMsg& msg) {
  PoseFrame frame;
  frame.schema_version = msg.schema_version;
  frame.sequence = msg.sequence;
  frame.source = msg.source;
  frame.header_stamp = rclcpp::Time(msg.header.stamp).seconds();
  frame.scan_beg_time = msg.scan_beg_time;
  frame.scan_end_time = msg.scan_end_time;
  frame.image_time = msg.image_time;
  frame.img_time_offset = msg.img_time_offset;
  frame.lidar_time_offset = msg.lidar_time_offset;
  frame.has_extrinsic_il = msg.state.has_extrinsic_il;
  frame.has_propagated_state = msg.state.has_propagated_state;
  frame.has_full_state = msg.state.has_full_state;
  frame.covariance_dim = msg.state.covariance_dim;
  frame.state_kind = msg.state.state_kind;
  frame.inv_expo_time = msg.state.inv_expo_time;
  frame.covariance = msg.state.covariance;
  if (msg.state.extrinsic_il.size() == 16) {
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        frame.T_il.matrix()(r, c) = msg.state.extrinsic_il[r * 4 + c];
      }
    }
  } else if (frame.has_extrinsic_il) {
    frame.T_il.matrix().setConstant(std::numeric_limits<double>::quiet_NaN());
  }
  frame.T_wi = fl2PoseFromRos(msg.state.odom.pose.pose);
  frame.T_wl = fl2PoseFromRos(msg.state.lidar_pose);
  frame.T_wl_propagated = fl2PoseFromRos(msg.state.propagated_pose);
  copyVector3(msg.state.odom.twist.twist.linear, frame.velocity_w);
  copyVector3(msg.state.odom.twist.twist.angular, frame.velocity_body);
  copyVector3(msg.state.bias_gyro, frame.bias_gyro);
  copyVector3(msg.state.bias_accel, frame.bias_accel);
  copyVector3(msg.state.gravity_world, frame.gravity_world);
  return frame;
}

PoseFactor toFl2PoseFactor(const Fl2VisualFactorMsg& msg) {
  PoseFactor factor;
  factor.schema_version = msg.schema_version;
  factor.sequence = msg.sequence;
  factor.source = msg.source;
  factor.stamp = msg.stamp;
  factor.max_age_s = msg.max_age_s;
  factor.kind = msg.kind;
  factor.body_frame = msg.body_frame;
  factor.factor_convention = msg.factor_convention;
  factor.T_delta = fl2PoseFromRos(msg.pose_wb);
  return factor;
}

void writeFl2CorrectedPoses(const PoseFrame& corrected, Fl2LioFrameMsg& msg) {
  msg.state.lidar_pose = fl2PoseToRos(corrected.T_wl);
  msg.state.propagated_pose = fl2PoseToRos(corrected.T_wl_propagated);
  msg.state.odom.pose.pose = fl2PoseToRos(corrected.T_wi);
  // Deliberately do not touch header, image_time, covariance, twists, biases,
  // gravity, inv_expo_time, clouds, points, source or has_* flags.
}

}  // namespace superlivo_a::combo
