// Deterministic VisualFactor publisher for bridge fault/regression tests.
// It subscribes LioFrame and emits one requested factor at a matching stamp.

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "visual_factor_adapters/adapters.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("factor_injection_probe");
  const std::string frame_topic = node->declare_parameter(
      "probe.frame_topic", "/lio/superlio/frame");
  const std::string factor_topic = node->declare_parameter(
      "split.factor_topic", "/lio/visual_factor");
  const std::string mode = node->declare_parameter("probe.mode", "zero-pose");
  const uint64_t target_seq = static_cast<uint64_t>(
      node->declare_parameter<int64_t>("probe.target_frame", 30));
  const int repeat = node->declare_parameter("probe.repeat", 1);
  const std::string body_frame = node->declare_parameter(
      "probe.body_frame", "lidar");

  auto pub = node->create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
      factor_topic, rclcpp::QoS(20).best_effort());
  rclcpp::Subscription<fast_livo_split_msgs::msg::LioFrame>::SharedPtr sub;
  int sent = 0;
  sub = node->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
      frame_topic, rclcpp::QoS(20).best_effort(),
      [&](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr frame) {
        if (frame->sequence < target_seq || sent >= repeat) return;
        const double stamp = fast_livo_split::frameStamp(*frame);
        Eigen::Isometry3d T = fast_livo_split::frameImuPose(*frame);
        auto factor = visual_factor_adapters::fromPoseDelta(
            stamp, Eigen::Isometry3d::Identity(), 0.0017, 0.005, 0.2, 1.0,
            frame->sequence);
        factor.source = "probe";
        factor.body_frame = body_frame;
        if (mode == "translation-pose") {
          T.translation().x() += 0.01;
          factor.pose_wb = fast_livo_split::toMsg(
              T * fast_livo_split::frameImuPose(*frame).inverse());
        } else if (mode == "wrong-frame") {
          factor.body_frame = body_frame == "lidar" ? "imu" : "lidar";
        } else if (mode == "nonfinite") {
          factor.h[0] = std::numeric_limits<double>::quiet_NaN();
        } else if (mode == "stale") {
          factor.stamp = stamp - 10.0;
        } else if (mode != "zero-pose") {
          RCLCPP_ERROR(node->get_logger(), "unknown probe.mode=%s", mode.c_str());
          rclcpp::shutdown();
          return;
        }
        for (int i = 0; i < repeat; ++i) pub->publish(factor);
        sent += repeat;
        RCLCPP_INFO(node->get_logger(),
                    "published probe factor seq=%lu stamp=%.6f mode=%s repeat=%d",
                    static_cast<unsigned long>(factor.sequence), stamp,
                    mode.c_str(), repeat);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
