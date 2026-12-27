#pragma once

#include "super_livo_visual_a/combo/fl2_pose_bridge.hpp"

#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"

namespace superlivo_a::combo {

using Fl2LioFrameMsg = fast_livo_split_msgs::msg::LioFrame;
using Fl2VisualFactorMsg = fast_livo_split_msgs::msg::VisualFactor;

// 四元数退化/非有限时返回全 NaN 变换，调用方必须拒绝，绝不回退单位阵。
Eigen::Isometry3d fl2PoseFromRos(const geometry_msgs::msg::Pose& pose);
geometry_msgs::msg::Pose fl2PoseToRos(const Eigen::Isometry3d& T);

PoseFrame toFl2PoseFrame(const Fl2LioFrameMsg& msg);
PoseFactor toFl2PoseFactor(const Fl2VisualFactorMsg& msg);

// 调用方负责先复制整条原始消息；这里只改三个 pose 字段。
void writeFl2CorrectedPoses(const PoseFrame& corrected, Fl2LioFrameMsg& msg);

}  // namespace superlivo_a::combo
