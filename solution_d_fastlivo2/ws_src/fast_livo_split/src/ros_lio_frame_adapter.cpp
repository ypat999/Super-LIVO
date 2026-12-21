// Generic ROS LIO -> fast_livo_split_msgs/LioFrame adapter.
// Intentionally does not link Super-LIO: works with /lio/odom and pointclouds.

#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"

namespace {

class RosLioAdapter : public rclcpp::Node {
 public:
  RosLioAdapter() : Node("ros_lio_frame_adapter") {
    odom_topic_ = declare_parameter<std::string>("topics.odom", "/lio/odom");
    world_topic_ = declare_parameter<std::string>("topics.world_cloud", "/lio/cloud_world");
    body_topic_ = declare_parameter<std::string>("topics.body_cloud", "/lio/cloud_body_dense");
    degen_topic_ = declare_parameter<std::string>("topics.degeneracy", "/lio/degeneracy");
    output_topic_ = declare_parameter<std::string>("output_topic", "/lio/external/frame");
    pose_is_ = declare_parameter<std::string>("pose_is", "imu");
    max_cloud_dt_ = declare_parameter<double>("max_cloud_dt_s", 0.20);
    max_frames_ = static_cast<size_t>(declare_parameter<int>("cloud_history", 20));

    std::vector<double> til = declare_parameter<std::vector<double>>(
        "extrinsic.T_il", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
    std::vector<double> tri = declare_parameter<std::vector<double>>(
        "extrinsic.T_robo_imu", {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1});
    if (til.size() != 16 || tri.size() != 16)
      throw std::runtime_error("extrinsic matrices must have 16 row-major values");
    T_il_ = Eigen::Isometry3d::Identity();
    T_ri_ = Eigen::Isometry3d::Identity();
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        T_il_.matrix()(r, c) = til[r * 4 + c];
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        T_ri_.matrix()(r, c) = tri[r * 4 + c];

    pub_ = create_publisher<Msg>(output_topic_, rclcpp::QoS(10).best_effort());
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(20).best_effort(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdom(m); });
    world_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        world_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { cacheCloud(m, true); });
    body_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        body_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { cacheCloud(m, false); });
    degen_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        degen_topic_, rclcpp::QoS(10),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (m->data.size() >= 3) {
            degen_.cond = m->data[0];
            degen_.cond_t = m->data.size() > 3 ? m->data[3] : m->data[0];
            degen_.axes = static_cast<int>(m->data[1]);
            degen_.active = m->data[2] != 0.0;
            degen_.has = true;
          }
        });
    RCLCPP_INFO(get_logger(), "ROS LIO adapter: %s -> %s (pose_is=%s, T_wi output)",
                odom_topic_.c_str(), output_topic_.c_str(), pose_is_.c_str());
  }

 private:
  using Msg = fast_livo_split_msgs::msg::LioFrame;
  struct CloudStamp {
    double stamp;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr msg;
  };
  struct Degeneration {
    bool has{false};
    double cond{0}, cond_t{0};
    int axes{0};
    bool active{false};
  };

  void cacheCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
                  bool world) {
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    std::lock_guard<std::mutex> lock(mutex_);
    auto& queue = world ? world_clouds_ : body_clouds_;
    if (!queue.empty() && stamp < queue.back().stamp) return;
    queue.push_back({stamp, msg});
    while (queue.size() > max_frames_) queue.pop_front();
  }

  sensor_msgs::msg::PointCloud2::ConstSharedPtr nearestCloud(
      const std::deque<CloudStamp>& queue, double stamp) const {
    sensor_msgs::msg::PointCloud2::ConstSharedPtr best;
    double best_dt = max_cloud_dt_;
    for (const auto& c : queue) {
      const double dt = std::abs(c.stamp - stamp);
      if (dt <= best_dt) {
        best_dt = dt;
        best = c.msg;
      }
    }
    return best;
  }

  void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    const Eigen::Isometry3d T_wl_input = fast_livo_split::fromMsg(msg->pose.pose);
    if (!T_wl_input.matrix().allFinite() || !std::isfinite(stamp)) {
      ++invalid_odom_;
      return;
    }
    Eigen::Isometry3d T_wi;
    Eigen::Isometry3d T_wl;
    if (pose_is_ == "lidar") {
      T_wl = T_wl_input;
      T_wi = fast_livo_split::lidarPoseToImu(T_wl, T_il_);
    } else if (pose_is_ == "imu") {
      T_wi = T_wl_input;
      T_wl = fast_livo_split::imuPoseToLidar(T_wi, T_il_);
    } else if (pose_is_ == "robo") {
      // /lio/odom: T_wr = T_wi * T_ri (ROSWrapper g_odom_robo).
      T_wi = T_wl_input * T_ri_.inverse();
      T_wl = fast_livo_split::imuPoseToLidar(T_wi, T_il_);
    } else {
      throw std::runtime_error("pose_is must be 'imu', 'lidar' or 'robo'");
    }

    Msg out;
    out.schema_version = Msg::SCHEMA_VERSION;
    out.sequence = ++sequence_;
    out.source = "ros-lio";
    out.header = msg->header;
    out.header.frame_id = "camera_init";
    out.scan_end_time = stamp;
    out.pose_time = stamp;
    out.image_cut_time = stamp;
    out.image_time = stamp;
    out.pose_time_source = "ros_odom:" + pose_is_;
    out.wall_pub_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    out.state.schema_version = out.state.SCHEMA_VERSION;
    out.state.odom = *msg;
    out.state.odom.header.frame_id = "camera_init";
    out.state.odom.child_frame_id = "imu";
    out.state.odom.pose.pose = fast_livo_split::toMsg(T_wi);
    out.state.lidar_pose = fast_livo_split::toMsg(T_wl);
    out.state.state_kind = "ros-lio-6dof";
    out.state.has_full_state = false;
    out.state.covariance_dim = 0;
    // Gravity is not supplied by nav_msgs/Odometry; leave it empty/zero but
    // do not claim an estimated FL2 gravity vector.
    out.state.gravity_world = {};
    out.state.extrinsic_il = {T_il_(0,0), T_il_(0,1), T_il_(0,2), T_il_(0,3),
                              T_il_(1,0), T_il_(1,1), T_il_(1,2), T_il_(1,3),
                              T_il_(2,0), T_il_(2,1), T_il_(2,2), T_il_(2,3),
                              0.0, 0.0, 0.0, 1.0};
    out.state.has_extrinsic_il = true;

    std::lock_guard<std::mutex> lock(mutex_);
    const auto world = nearestCloud(world_clouds_, stamp);
    const auto body = nearestCloud(body_clouds_, stamp);
    if (world) {
      out.world_cloud = *world;
      out.has_world_cloud = true;
      out.map_mode = Msg::MAP_CLOUD_PROXY;
    } else {
      out.map_mode = Msg::MAP_NONE;
    }
    if (body) out.body_cloud = *body;
    if (degen_.has) {
      out.has_degeneracy = true;
      out.degeneracy_cond = degen_.cond;
      out.degeneracy_cond_t = degen_.cond_t;
      out.degeneracy_axes = degen_.axes;
      out.degeneracy_active = degen_.active;
    }
    pub_->publish(out);
    if (out.has_world_cloud) ++with_cloud_;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "[lio-adapter] seq=%lu stamp=%.6f world=%s degen=%s",
                         static_cast<unsigned long>(out.sequence), stamp,
                         out.has_world_cloud ? "yes" : "no",
                         out.has_degeneracy ? "yes" : "no");
  }

  std::string odom_topic_, world_topic_, body_topic_, degen_topic_, output_topic_, pose_is_;
  double max_cloud_dt_{0.2};
  size_t max_frames_{20};
  Eigen::Isometry3d T_il_, T_ri_;
  rclcpp::Publisher<Msg>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr world_sub_, body_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr degen_sub_;
  mutable std::mutex mutex_;
  std::deque<CloudStamp> world_clouds_, body_clouds_;
  Degeneration degen_;
  uint64_t sequence_{0}, invalid_odom_{0}, with_cloud_{0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RosLioAdapter>());
  rclcpp::shutdown();
  return 0;
}
