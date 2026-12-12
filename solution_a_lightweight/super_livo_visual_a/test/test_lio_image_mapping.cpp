#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "super_livo_visual_a/combo/fl2_pose_bridge_msg.hpp"

int main() {
  using superlivo_a::combo::Fl2LioFrameMsg;
  using superlivo_a::combo::fl2PoseFromRos;
  using superlivo_a::combo::toFl2PoseFrame;

  Fl2LioFrameMsg msg;
  msg.schema_version = 1;
  msg.sequence = 7;
  msg.source = "fl2";
  msg.header.stamp.sec = 100;
  msg.header.stamp.nanosec = 250000000;
  msg.scan_end_time = 100.25;
  msg.image_time = 100.1;
  msg.state.has_extrinsic_il = true;
  msg.state.extrinsic_il = {1, 0, 0, 0.04, 0, 1, 0, 0.02,
                            0, 0, 1, -0.03, 0, 0, 0, 1};
  msg.state.lidar_pose.position.x = 4.0;
  msg.state.lidar_pose.position.y = -2.0;
  msg.state.lidar_pose.position.z = 1.5;
  msg.state.lidar_pose.orientation.w = 1.0;
  msg.state.odom.pose.pose = msg.state.lidar_pose;

  const auto frame = toFl2PoseFrame(msg);
  if (std::abs(frame.header_stamp - 100.25) > 1e-12 ||
      std::abs(frame.scan_end_time - 100.25) > 1e-12 ||
      std::abs(frame.image_time - 100.1) > 1e-12 ||
      !frame.T_wl.matrix().allFinite() ||
      !frame.T_il.matrix().allFinite()) {
    std::cerr << "valid LioFrame mapping failed\n";
    return EXIT_FAILURE;
  }

  double selected = 0.0;
  if (!superlivo_a::combo::selectFl2FrameStamp(
          frame, superlivo_a::combo::Fl2FrameStampSource::kImageTime,
          selected) ||
      std::abs(selected - 100.1) > 1e-12) {
    std::cerr << "image_time selection failed\n";
    return EXIT_FAILURE;
  }
  if (!superlivo_a::combo::selectFl2FrameStamp(
          frame, superlivo_a::combo::Fl2FrameStampSource::kHeaderOrScanEnd,
          selected) ||
      std::abs(selected - 100.25) > 1e-12) {
    std::cerr << "header selection failed\n";
    return EXIT_FAILURE;
  }
  auto zero_header = frame;
  zero_header.header_stamp = 0.0;
  if (!superlivo_a::combo::selectFl2FrameStamp(
          zero_header,
          superlivo_a::combo::Fl2FrameStampSource::kHeaderOrScanEnd,
          selected) ||
      std::abs(selected - 100.25) > 1e-12) {
    std::cerr << "zero-header scan_end fallback failed\n";
    return EXIT_FAILURE;
  }
  if (superlivo_a::combo::selectFl2FrameStamp(
          zero_header, superlivo_a::combo::Fl2FrameStampSource::kHeader,
          selected)) {
    std::cerr << "strict header selection accepted zero timestamp\n";
    return EXIT_FAILURE;
  }

  auto bad = msg;
  bad.state.lidar_pose.orientation.w = 0.0;
  bad.state.lidar_pose.orientation.x = 0.0;
  const auto invalid = toFl2PoseFrame(bad);
  if (invalid.T_wl.matrix().allFinite()) {
    std::cerr << "degenerate quaternion must produce NaN, not identity\n";
    return EXIT_FAILURE;
  }

  auto nan_position = msg;
  nan_position.state.lidar_pose.position.x =
      std::numeric_limits<double>::quiet_NaN();
  if (fl2PoseFromRos(nan_position.state.lidar_pose).matrix().allFinite()) {
    std::cerr << "NaN position accepted\n";
    return EXIT_FAILURE;
  }

  std::cout << "test_lio_image_mapping PASS\n";
  return EXIT_SUCCESS;
}
