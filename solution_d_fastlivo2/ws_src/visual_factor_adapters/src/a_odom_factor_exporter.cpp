// A corrected-odometry -> 6D delta factor exporter (D-side only).
// It does not link or modify solution_a_lightweight. The reference and corrected
// poses must share frame convention and timestamp; otherwise the pair is rejected.

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "visual_factor_adapters/adapters.hpp"

namespace {

class AOdomExporter : public rclcpp::Node {
 public:
  AOdomExporter() : Node("a_odom_factor_exporter") {
    reference_topic_ = declare_parameter<std::string>("a.reference_odom", "/lio/imu/odom");
    corrected_topic_ = declare_parameter<std::string>(
        "a.corrected_odom", "/super_livo_visual_a/odom");
    output_topic_ = declare_parameter<std::string>("split.factor_topic", "/lio/visual_factor");
    pose_is_ = declare_parameter<std::string>("a.pose_is", "imu");
    max_pair_gap_ = declare_parameter<double>("a.max_pair_gap_s", 0.03);
    max_reference_age_ = declare_parameter<double>("a.max_reference_age_s", 0.20);
    sigma_rot_ = declare_parameter<double>("a.sigma_rot_rad", 0.0017);
    sigma_pos_ = declare_parameter<double>("a.sigma_pos_m", 0.005);
    quality_ = declare_parameter<double>("a.quality", 1.0);
    min_motion_rot_ = declare_parameter<double>("a.publish_min_rot_rad", 0.0);
    min_motion_pos_ = declare_parameter<double>("a.publish_min_pos_m", 0.0);

    if (pose_is_ != "lidar" && pose_is_ != "imu") {
      throw std::runtime_error("a.pose_is must be lidar or imu");
    }
    pub_ = create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
        output_topic_, rclcpp::QoS(20).best_effort());
    ref_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        reference_topic_, rclcpp::QoS(50).best_effort(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onReference(m); });
    corr_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        corrected_topic_, rclcpp::QoS(50).best_effort(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onCorrected(m); });
    report_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() { report(); });
    RCLCPP_INFO(get_logger(), "A factor export: %s + %s -> %s (%s)",
                reference_topic_.c_str(), corrected_topic_.c_str(),
                output_topic_.c_str(), pose_is_.c_str());
  }

 private:
  struct PoseAt {
    double stamp{0.0};
    Eigen::Isometry3d T{Eigen::Isometry3d::Identity()};
  };

  void onReference(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    const auto T = fast_livo_split::fromMsg(msg->pose.pose);
    if (!std::isfinite(stamp) || !T.matrix().allFinite()) {
      ++invalid_;
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!reference_.empty() && stamp < reference_.back().stamp) {
      reference_.clear();  // bag restart / clock reset; never pair across runs
    }
    reference_.push_back({stamp, T});
    while (reference_.size() > 400) reference_.pop_front();
  }

  bool nearestReference(double stamp, PoseAt& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (reference_.empty()) return false;
    auto it = std::lower_bound(reference_.begin(), reference_.end(), stamp,
                               [](const PoseAt& p, double t) { return p.stamp < t; });
    if (it == reference_.end()) --it;
    auto best = it;
    double best_dt = std::abs(best->stamp - stamp);
    if (it != reference_.begin()) {
      auto prev = std::prev(it);
      const double dt = std::abs(prev->stamp - stamp);
      if (dt < best_dt) { best = prev; best_dt = dt; }
    }
    if (best_dt > max_pair_gap_ || best_dt > max_reference_age_) return false;
    out = *best;
    return true;
  }

  void onCorrected(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    const auto T_out = fast_livo_split::fromMsg(msg->pose.pose);
    if (!std::isfinite(stamp) || !T_out.matrix().allFinite()) {
      ++invalid_;
      return;
    }
    PoseAt ref;
    if (!nearestReference(stamp, ref)) {
      ++unpaired_;
      return;
    }
    // A's accepted delta is T_out * T_solve^-1 (world-left-multiplied). Its
    // published output already includes the persistent offset; the reference
    // odom is only used to recover that same-stamp correction, never to
    // interpolate a different image/scan time.
    if (std::abs(ref.stamp - stamp) > max_pair_gap_) {
      ++unpaired_;
      return;
    }
    const Eigen::Isometry3d T_delta = T_out * ref.T.inverse();
    const Eigen::AngleAxisd aa(T_delta.linear());
    const double dr = std::isfinite(aa.angle())
                          ? std::abs(aa.angle())
                          : std::numeric_limits<double>::infinity();
    const double dp = T_delta.translation().norm();
    if (!T_delta.matrix().allFinite() || !std::isfinite(dr)) {
      ++invalid_;
      return;
    }
    if (dr < min_motion_rot_ && dp < min_motion_pos_) {
      ++unchanged_;
      return;
    }
    auto factor = visual_factor_adapters::fromPoseDelta(
        stamp, T_delta, sigma_rot_, sigma_pos_, max_reference_age_, quality_,
        ++sequence_);
    factor.source = "a-odom-delta";
    // fromPoseDelta defaults to lidar; this exporter's reference/corrected
    // odometry convention is explicit and must override that default.
    factor.body_frame = pose_is_;
    factor.pose_wb = fast_livo_split::toMsg(T_delta);
    pub_->publish(factor);
    ++published_;
    last_dr_ = dr;
    last_dp_ = dp;
  }

  void report() {
    RCLCPP_INFO(get_logger(),
                "[a-export] published=%lu unpaired=%lu unchanged=%lu invalid=%lu "
                "last_dr=%.6g last_dp=%.6g",
                static_cast<unsigned long>(published_),
                static_cast<unsigned long>(unpaired_),
                static_cast<unsigned long>(unchanged_),
                static_cast<unsigned long>(invalid_), last_dr_, last_dp_);
  }

  std::string reference_topic_, corrected_topic_, output_topic_, pose_is_;
  double max_pair_gap_{0.03}, max_reference_age_{0.20};
  double sigma_rot_{0.0017}, sigma_pos_{0.005}, quality_{1.0};
  double min_motion_rot_{0.0}, min_motion_pos_{0.0};
  rclcpp::Publisher<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ref_sub_, corr_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::mutex mutex_;
  std::deque<PoseAt> reference_;
  uint64_t sequence_{0}, published_{0}, unpaired_{0}, unchanged_{0}, invalid_{0};
  double last_dr_{0.0}, last_dp_{0.0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AOdomExporter>());
  rclcpp::shutdown();
  return 0;
}
