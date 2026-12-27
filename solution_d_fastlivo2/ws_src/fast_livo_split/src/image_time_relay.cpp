// Lightweight image-header -> corrected image-time relay.
// It intentionally never decodes images. Keeping it separate from fl2_vio_node
// means VIO stoppage/restart does not starve FL2 LIO's image-cut scheduling.

#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64.hpp>

#include "fast_livo_split/message_conversion.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("fl2_image_time_relay");
  const std::string image_topic =
      node->declare_parameter<std::string>("split.image_topic", "/left_camera/image");
  const std::string output_topic = node->declare_parameter<std::string>(
      "split.image_time_topic", "/lio/fl2/image_time");
  const double offset = node->declare_parameter<double>(
      "time_offset.img_time_offset", 0.0);
  auto pub = node->create_publisher<std_msgs::msg::Float64>(
      output_topic, rclcpp::QoS(100).best_effort());
  auto sub = node->create_subscription<sensor_msgs::msg::Image>(
      image_topic, rclcpp::QoS(20).best_effort(),
      [&](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        const double raw = fast_livo_split::secondsFromStamp(msg->header.stamp);
        if (!std::isfinite(raw)) return;
        std_msgs::msg::Float64 out;
        out.data = raw + offset;
        pub->publish(out);
      });
  (void)sub;
  RCLCPP_INFO(node->get_logger(),
              "image-time relay: %s -> %s, offset=%.9f (no image decode)",
              image_topic.c_str(), output_topic.c_str(), offset);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
