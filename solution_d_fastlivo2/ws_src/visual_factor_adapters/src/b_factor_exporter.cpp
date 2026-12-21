// Independent B pipeline -> VisualFactor exporter.
// Reuses B's public ROS-free VisualPipeline without changing its app. LIO input
// comes from fast_livo_split_msgs/LioFrame, whose pose is explicitly T_wl.

#ifdef VFA_HAS_B

#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_b/bridge/visual_factor_snapshot.hpp"
#include "super_livo_visual_b/pipeline/visual_pipeline.hpp"
#include "visual_factor_adapters/adapters.hpp"
#include "lio_frame_input.hpp"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

class RosParams : public superlivo_b::ParamSource {
 public:
  RosParams(rclcpp::Node& node, superlivo_common::CalibrationData calib)
      : node_(node), calib_(std::move(calib)) {}

  bool getBool(const std::string& n, bool d) override {
    return param<bool>(node_, prefix(n), d);
  }
  int getInt(const std::string& n, int d) override {
    if (calib_.has_intrinsics && n == "cam_width" && calib_.width > 0) return calib_.width;
    if (calib_.has_intrinsics && n == "cam_height" && calib_.height > 0) return calib_.height;
    return param<int>(node_, prefix(n), d);
  }
  double getDouble(const std::string& n, double d) override {
    if (calib_.has_intrinsics && n == "cam_fx") return calib_.fx;
    if (calib_.has_intrinsics && n == "cam_fy") return calib_.fy;
    if (calib_.has_intrinsics && n == "cam_cx") return calib_.cx;
    if (calib_.has_intrinsics && n == "cam_cy") return calib_.cy;
    return param<double>(node_, prefix(n), d);
  }
  float getFloat(const std::string& n, float d) override {
    return static_cast<float>(getDouble(n, static_cast<double>(d)));
  }
  std::string getString(const std::string& n, const std::string& d) override {
    return param<std::string>(node_, prefix(n), d);
  }
  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    if (n == "cam_d" && param<bool>(node_, "calib.zero_distortion", false))
      return {0.0, 0.0, 0.0, 0.0};
    if (calib_.has_intrinsics && n == "cam_d" && !calib_.distortion.empty())
      return calib_.distortion;
    if (calib_.has_extrinsics && n == "Rcl" && calib_.Rcl.size() == 9)
      return calib_.Rcl;
    if (calib_.has_extrinsics && n == "Pcl" && calib_.Pcl.size() == 3)
      return calib_.Pcl;
    return param<std::vector<double>>(node_, prefix(n), d);
  }

 private:
  static std::string prefix(const std::string& n) {
    return n.rfind("split.", 0) == 0 ? n : "super_livo_visual." + n;
  }
  rclcpp::Node& node_;
  superlivo_common::CalibrationData calib_;
};

class BExporter {
 public:
  explicit BExporter(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    const std::string intrinsic = param<std::string>(
        *node_, "calib.camera_intrinsic_yaml", "");
    const std::string fast_calib = param<std::string>(
        *node_, "calib.fast_calib_result", "");
    std::string err;
    if (!intrinsic.empty()) {
      superlivo_common::loadCameraIntrinsic(intrinsic, calib_, err);
    }
    if (!fast_calib.empty()) {
      superlivo_common::CalibrationData fast;
      if (superlivo_common::loadFastCalib(fast_calib, fast, err)) {
        if (!calib_.has_intrinsics && fast.has_intrinsics) {
          calib_.has_intrinsics = true;
          calib_.fx = fast.fx; calib_.fy = fast.fy;
          calib_.cx = fast.cx; calib_.cy = fast.cy;
          calib_.distortion = fast.distortion;
          calib_.width = fast.width; calib_.height = fast.height;
        }
        calib_.has_extrinsics = fast.has_extrinsics;
        calib_.Rcl = fast.Rcl; calib_.Pcl = fast.Pcl;
      }
    }
    const int yaml_width = param<int>(
        *node_, "super_livo_visual.cam_width", 0);
    const int yaml_height = param<int>(
        *node_, "super_livo_visual.cam_height", 0);
    const double scale =
        (yaml_width > 0 && calib_.width > 0 && yaml_width == calib_.width)
            ? 1.0
            : param<double>(*node_, "super_livo_visual.scale", 0.5);
    if (calib_.has_intrinsics && scale > 0.0 && scale != 1.0) {
      calib_.fx *= scale; calib_.fy *= scale;
      calib_.cx *= scale; calib_.cy *= scale;
      calib_.width = static_cast<int>(calib_.width * scale);
      calib_.height = static_cast<int>(calib_.height * scale);
    } else if (yaml_width > 0 && yaml_height > 0) {
      calib_.width = yaml_width;
      calib_.height = yaml_height;
    }
    RCLCPP_INFO(node_->get_logger(),
                "B intrinsics scale=%.3f %dx%d fx=%.3f cx=%.3f",
                scale, calib_.width, calib_.height, calib_.fx, calib_.cx);
    params_ = std::make_unique<RosParams>(*node_, calib_);
    enable_body_color_ = param<bool>(*node_, "split.enable_body_color", false);
    body_point_pose_mode_ =
        param<std::string>(*node_, "split.body_point_pose_mode", "raw");
    if (body_point_pose_mode_ != "raw" &&
        body_point_pose_mode_ != "super_delta") {
      throw std::runtime_error(
          "split.body_point_pose_mode must be raw or super_delta");
    }
    const std::string body_pose_trace = param<std::string>(
        *node_, "split.body_pose_trace_csv", "");
    if (!body_pose_trace.empty()) {
      body_pose_trace_.open(body_pose_trace, std::ios::out | std::ios::trunc);
      if (body_pose_trace_) {
        body_pose_trace_ << std::setprecision(17)
                         << "stamp,sequence,mode,has_propagated,dr_rad,dp_m,"
                            "applied,body_points\n";
      }
    }
    RCLCPP_INFO(node_->get_logger(),
                "B body-point pose adaptation: %s (B body cloud and color)",
                body_point_pose_mode_.c_str());
    const std::string pcd_dir = params_->getString("pcd.save_dir", "");
    const int pcd_interval_frames = params_->getInt("pcd.save_interval_frames", 0);
    const int pcd_max_points = params_->getInt("pcd.max_points", 0);
    RCLCPP_INFO(node_->get_logger(),
                "B color/pcd config: body_cloud=%d save_dir=%s "
                "interval_frames=%d max_points=%d median_voxel=%.4f "
                "min_quality=%.3f depth_edges=%d depth_tol=%.3f",
                enable_body_color_ ? 1 : 0, pcd_dir.c_str(), pcd_interval_frames,
                pcd_max_points, params_->getDouble("pcd.median_voxel_size", 0.0),
                params_->getDouble("color.min_quality", 0.2),
                params_->getBool("color.check_depth_edges", true) ? 1 : 0,
                params_->getDouble("color.depth_tolerance", 0.1));
    mailbox_ = std::make_shared<superlivo_b::VisualFactorMailbox>();
    pipeline_ = std::make_shared<superlivo_b::VisualPipeline>(*params_, mailbox_);
    pipeline_->setLogCallback([this](auto level, const std::string& msg) {
      if (level == superlivo_b::VisualPipeline::LogLevel::kError)
        RCLCPP_ERROR(node_->get_logger(), "B-pipeline: %s", msg.c_str());
      else if (level == superlivo_b::VisualPipeline::LogLevel::kWarn)
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "B-pipeline: %s", msg.c_str());
      else if (msg.rfind("[PROBE-", 0) == 0)
        RCLCPP_INFO(node_->get_logger(), "B-pipeline: %s", msg.c_str());
      else
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "B-pipeline: %s", msg.c_str());
    });
    pipeline_->setColoredCloudCallback(
        [this](const std::vector<colorizer::ColoredPoint>& points, double) {
          size_t valid = 0;
          for (const auto& point : points) {
            if (point.quality > 0.0F) ++valid;
          }
          ++color_frames_;
          color_input_points_ += points.size();
          color_valid_points_ += valid;
          last_color_input_ = points.size();
          last_color_valid_ = valid;
        });

    factor_pub_ = node_->create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
        param<std::string>(*node_, "split.factor_topic", "/lio/visual_factor"),
        rclcpp::QoS(20).best_effort());
    image_topic_ = param<std::string>(*node_, "split.image_topic", "/left_camera/image");
    imu_topic_ = param<std::string>(*node_, "split.imu_topic", "/livox/imu");
    frame_topic_ = param<std::string>(*node_, "split.frame_topic", "/lio/superlio/frame");
    cam_pose_topic_ = param<std::string>(*node_, "split.cam_pose_topic", "");
    cam_pose_is_lidar_ = param<bool>(*node_, "split.cam_pose_is_lidar", false);
    factor_pose_topic_ = param<std::string>(
        *node_, "split.b_factor_pose_topic", "");
    factor_pose_is_lidar_ = param<bool>(
        *node_, "split.b_factor_pose_is_lidar", false);
    max_age_ = param<double>(*node_, "split.max_factor_age_s", 0.20);
    min_obs_ = static_cast<uint32_t>(param<int>(*node_, "split.min_observations", 8));
    image_offset_ = param<double>(*node_, "super_livo_visual.img_time_offset", 0.1);
    image_max_lag_ = param<double>(*node_, "split.b_image_max_lag_s", 0.0);
    const std::string trace_path = param<std::string>(
        *node_, "split.export_trace_csv",
        param<std::string>(*node_, "b_split.export_trace_csv", ""));
    if (!trace_path.empty()) {
      export_trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (export_trace_) {
        export_trace_ << std::setprecision(17)
                      << "stamp,sequence,result,observations,lio_sequence,"
                         "host_pose_time,depth_source,quality_injected,"
                         "quality_coverage,quality_diagnostic\n";
      }
    }

    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::QoS(20).best_effort(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) { onImage(m); });
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(m); });
    frame_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(20).best_effort(),
        [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr m) { onFrame(m); });
    if (!cam_pose_topic_.empty()) {
      cam_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
          cam_pose_topic_, rclcpp::QoS(20).best_effort(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onCamPose(m); });
      RCLCPP_INFO(node_->get_logger(),
                  "B color-only camera pose source: %s (lidar_pose=%d, map geometry stays LIO)",
                  cam_pose_topic_.c_str(), cam_pose_is_lidar_ ? 1 : 0);
    }
    if (!factor_pose_topic_.empty()) {
      factor_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
          factor_pose_topic_, rclcpp::QoS(100).best_effort(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
            onFactorPose(m);
          });
      RCLCPP_INFO(node_->get_logger(),
                  "B factor pose source override: %s (lidar_pose=%d); "
                  "frame poses are not mixed into factor history",
                  factor_pose_topic_.c_str(), factor_pose_is_lidar_ ? 1 : 0);
    }
    degen_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/lio/degeneracy", rclcpp::QoS(10).best_effort(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
          superlivo_common::DegeneracySignature sig;
          if (sig.fromArray(m->data)) pipeline_->submitDegeneracy(sig);
        });
    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      report();
    });
    export_thread_ = std::thread([this]() { exportLoop(); });
    RCLCPP_INFO(node_->get_logger(),
                "B factor exporter: image=%s imu=%s frames=%s (independent pipeline)",
                image_topic_.c_str(), imu_topic_.c_str(), frame_topic_.c_str());
  }

  ~BExporter() {
    running_ = false;
    if (export_thread_.joinable()) export_thread_.join();
  }

  void shutdownAndSave() {
    if (pipeline_) {
      pipeline_->shutdownAndSave();
      RCLCPP_INFO(node_->get_logger(), "B pipeline final: %s",
                  pipeline_->statsString().c_str());
    }
  }

 private:
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (image_max_lag_ > 0.0) {
      const double header = fast_livo_split::secondsFromStamp(msg->header.stamp);
      std::lock_guard<std::mutex> lock(frame_history_mutex_);
      if (!frame_history_.empty()) {
        const double lag = frame_history_.back().stamp - header;
        if (lag > image_max_lag_) {
          ++dropped_late_images_;
          return;
        }
      }
    }
    try {
      if (msg->encoding == "bgr8") {
        cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                     CV_8UC3, const_cast<uint8_t*>(msg->data.data()), msg->step);
        // B's processVisualFrame adds super_livo_visual.img_time_offset once.
        // Submit the raw header exactly as visual_b_app does; adding it here
        // would apply the clock correction twice.
        pipeline_->submitImage(view,
            fast_livo_split::secondsFromStamp(msg->header.stamp), msg);
      } else {
        auto cv = cv_bridge::toCvCopy(msg, "bgr8");
        pipeline_->submitImage(cv->image,
            fast_livo_split::secondsFromStamp(msg->header.stamp));
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "image decode: %s", e.what());
    }
  }

  void onCamPose(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    Eigen::Isometry3d T_wl = Eigen::Isometry3d::Identity();
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    T_wl.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    T_wl.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    if (!T_wl.matrix().allFinite()) {
      ++cam_pose_failures_;
      return;
    }
    // Proxy-VIO odometry is T_wi. B's body points are LiDAR, so convert with
    // the latest frame extrinsic. This enters only cam_pose_cache_; onFrame
    // still supplies the independent map T_wl.
    if (!cam_pose_is_lidar_) {
      std::lock_guard<std::mutex> lock(frame_history_mutex_);
      if (has_latest_t_il_) {
        T_wl = T_wl * latest_t_il_;
      } else {
        ++cam_pose_failures_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "cam pose ignored: no valid frame T_il yet");
        return;
      }
    }
    pipeline_->submitCamOdom(
        T_wl.matrix(), fast_livo_split::secondsFromStamp(msg->header.stamp));
    ++cam_poses_;
  }

  void onFactorPose(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    Eigen::Isometry3d T_wl = Eigen::Isometry3d::Identity();
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    T_wl.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    T_wl.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    if (!T_wl.matrix().allFinite()) {
      ++factor_pose_failures_;
      return;
    }
    if (!factor_pose_is_lidar_) {
      std::lock_guard<std::mutex> lock(frame_history_mutex_);
      if (!has_latest_t_il_) {
        ++factor_pose_failures_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "factor pose ignored: no valid frame T_il yet");
        return;
      }
      T_wl = T_wl * latest_t_il_;
    }
    pipeline_->submitOdom(
        T_wl.matrix(), fast_livo_split::secondsFromStamp(msg->header.stamp));
    ++factor_poses_;
    if (factor_poses_ % 200 == 0) {
      RCLCPP_INFO(node_->get_logger(),
                  "[b-factor-pose] received=%lu invalid/no_T_il=%lu",
                  static_cast<unsigned long>(factor_poses_.load()),
                  static_cast<unsigned long>(factor_pose_failures_.load()));
    }
  }

  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
    pipeline_->submitImu(
        Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y,
                        msg->linear_acceleration.z),
        Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y,
                        msg->angular_velocity.z),
        fast_livo_split::secondsFromStamp(msg->header.stamp));
  }

  void onFrame(const fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr& msg) {
    std::string error;
    if (!fast_livo_split::validateFrame(*msg, error)) {
      ++invalid_frames_;
      return;
    }
    const double stamp = fast_livo_split::framePoseTime(*msg);
    {
      std::lock_guard<std::mutex> lock(frame_history_mutex_);
      Eigen::Isometry3d T_il;
      std::string il_error;
      if (visual_factor_adapters::frameExtrinsicIl(*msg, T_il, il_error)) {
        latest_t_il_ = T_il;
        has_latest_t_il_ = true;
      }
      frame_history_.push_back({stamp, msg->sequence});
      while (frame_history_.size() > 600) frame_history_.pop_front();
    }
    Eigen::Isometry3d T_wl;
    if (!visual_factor_adapters::frameLidarPose(*msg, T_wl, error)) {
      ++invalid_frames_;
      return;
    }
    if (factor_pose_topic_.empty()) {
      pipeline_->submitOdom(T_wl.matrix(), stamp);
    }
    if (enable_body_color_ && !msg->body_cloud.data.empty()) {
      std::vector<Eigen::Vector3f> body_points;
      std::size_t n = visual_factor_adapters::decodeBodyPoints(
          msg->body_cloud, body_points, error);
      double dr = 0.0;
      double dp = 0.0;
      bool has_prop = msg->state.has_propagated_state;
      bool applied = false;
      if (n > 0 && body_point_pose_mode_ == "super_delta") {
        // Super-LIO DenseThread applies dR = R_post^T R_prop and
        // dp = R_post^T (t_prop - t_post) to the predicted-body cloud before
        // publishing cloud_body_dense. FL2's feats_undistort is likewise in
        // the propagated-end LiDAR frame. Match that convention here; only
        // these color points change, while factors and world points do not.
        Eigen::Isometry3d T_wl_prop = Eigen::Isometry3d::Identity();
        const auto& pp = msg->state.propagated_pose;
        const auto& p = pp.position;
        const auto& q = pp.orientation;
        T_wl_prop.translation() = Eigen::Vector3d(p.x, p.y, p.z);
        T_wl_prop.linear() =
            Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
        if (has_prop && T_wl_prop.matrix().allFinite()) {
          const Eigen::Matrix3d dR =
              T_wl.linear().transpose() * T_wl_prop.linear();
          const Eigen::Vector3d dp_v = T_wl.linear().transpose() *
              (T_wl_prop.translation() - T_wl.translation());
          dr = Eigen::AngleAxisd(dR).angle();
          dp = dp_v.norm();
          for (auto& point : body_points) {
            const Eigen::Vector3d corrected =
                dR * point.cast<double>() + dp_v;
            point = corrected.cast<float>();
          }
          applied = true;
        } else {
          ++body_cloud_failures_;
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 5000,
              "super_delta requested but propagated_pose is invalid; "
              "keeping raw body cloud seq=%lu",
              static_cast<unsigned long>(msg->sequence));
        }
      }
      if (n > 0) {
        pipeline_->submitBodyCloud(body_points, stamp);
        ++body_clouds_;
        last_body_points_ = n;
        if (body_pose_trace_) {
          body_pose_trace_ << stamp << ',' << msg->sequence << ','
                           << body_point_pose_mode_ << ','
                           << (has_prop ? 1 : 0) << ',' << dr << ',' << dp
                           << ',' << (applied ? 1 : 0) << ',' << n << '\n'
                           << std::flush;
        }
      } else {
        ++body_cloud_failures_;
      }
    }
    if (msg->has_world_cloud) {
      std::vector<Eigen::Vector3d> points;
      const std::size_t n = visual_factor_adapters::decodeWorldPoints(
          *msg, points, error);
      if (n > 0) {
        pipeline_->submitWorldCloud(points);
        ++world_clouds_;
        last_world_points_ = n;
      } else {
        ++world_cloud_failures_;
      }
    }
    if (msg->has_degeneracy) {
      const auto sig = visual_factor_adapters::degeneracyFromFrame(*msg);
      if (sig.valid()) pipeline_->submitDegeneracy(sig);
    }
    ++frames_;
  }

  void exportLoop() {
    uint64_t last = 0;
    while (running_ && rclcpp::ok()) {
      superlivo_b::VisualFactorSnapshot snapshot;
      if (!mailbox_->takeLatest(last, snapshot)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      try {
        uint64_t lio_sequence = 0;
        {
          std::lock_guard<std::mutex> lock(frame_history_mutex_);
          for (auto it = frame_history_.rbegin(); it != frame_history_.rend(); ++it) {
            if (it->stamp <= snapshot.stamp + 1e-6) {
              lio_sequence = it->sequence;
              break;
            }
          }
        }
        const double host_pose_time = snapshot.stamp;  // interpolated T_wl time
        auto observations = visual_factor_adapters::fromB(snapshot);
        Eigen::Isometry3d T_wb = Eigen::Isometry3d::Identity();
        T_wb.linear() = snapshot.R_wb;
        T_wb.translation() = snapshot.p_wb;
        Eigen::Isometry3d T_bc = Eigen::Isometry3d::Identity();
        T_bc.linear() = snapshot.R_bc;
        T_bc.translation() = snapshot.t_bc;
        auto factor = visual_factor_adapters::fromWorldObservations(
            snapshot.stamp, observations, T_wb, T_bc, snapshot.fx, snapshot.fy,
            snapshot.cx, snapshot.cy, snapshot.quality, max_age_, min_obs_,
            snapshot.sequence);
        factor.header.stamp = fast_livo_split::stampSeconds(snapshot.stamp);
        factor.image_capture_time = snapshot.stamp;
        factor.image_header_stamp = snapshot.stamp - image_offset_;
        factor.host_pose_time = host_pose_time;
        factor.lio_sequence = lio_sequence;
        if (static_cast<uint32_t>(factor.observations.size()) < min_obs_) {
          ++rejected_;
          traceExport(snapshot, "too_few", factor.observations.size(),
                      lio_sequence, host_pose_time, factor.depth_source);
          continue;
        }
        factor_pub_->publish(factor);
        ++published_;
        last_observations_ = factor.observations.size();
        traceExport(snapshot, "published", factor.observations.size(),
                    lio_sequence, host_pose_time, factor.depth_source);
      } catch (const std::exception& e) {
        ++rejected_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "B conversion: %s", e.what());
      }
    }
  }

  void traceExport(const superlivo_b::VisualFactorSnapshot& snapshot,
                   const char* result, size_t observations,
                   uint64_t lio_sequence, double host_pose_time,
                   const std::string& depth_source) {
    if (!export_trace_) return;
    export_trace_ << snapshot.stamp << ',' << snapshot.sequence << ',' << result
                  << ',' << observations << ',' << lio_sequence << ','
                  << host_pose_time << ',' << depth_source << ','
                  << snapshot.quality << ',' << snapshot.quality_coverage << ','
                  << snapshot.quality_diagnostic << '\n';
    export_trace_.flush();
  }

  void report() {
    RCLCPP_INFO(node_->get_logger(),
                "[b-export] published=%lu rejected=%lu frames=%lu invalid_frames=%lu "
                "world_clouds=%lu world_cloud_fail=%lu last_world=%zu "
                "body_clouds=%lu body_cloud_fail=%lu last_body=%zu "
                "color_frames=%lu color_input=%lu color_valid=%lu "
                "last_color=%zu/%zu cam_poses=%lu cam_pose_fail=%lu "
                "factor_poses=%lu factor_pose_fail=%lu "
                "dropped_late_images=%lu last_obs=%zu mailbox_pushed=%lu",
                static_cast<unsigned long>(published_),
                static_cast<unsigned long>(rejected_),
                static_cast<unsigned long>(frames_),
                static_cast<unsigned long>(invalid_frames_),
                static_cast<unsigned long>(world_clouds_),
                static_cast<unsigned long>(world_cloud_failures_),
                last_world_points_.load(),
                static_cast<unsigned long>(body_clouds_),
                static_cast<unsigned long>(body_cloud_failures_),
                last_body_points_.load(),
                static_cast<unsigned long>(color_frames_),
                static_cast<unsigned long>(color_input_points_),
                static_cast<unsigned long>(color_valid_points_),
                last_color_valid_.load(), last_color_input_.load(),
                static_cast<unsigned long>(cam_poses_),
                static_cast<unsigned long>(cam_pose_failures_),
                static_cast<unsigned long>(factor_poses_),
                static_cast<unsigned long>(factor_pose_failures_),
                static_cast<unsigned long>(dropped_late_images_),
                last_observations_.load(),
                static_cast<unsigned long>(mailbox_->stats().pushed));
  }

  rclcpp::Node::SharedPtr node_;
  superlivo_common::CalibrationData calib_;
  std::unique_ptr<superlivo_b::ParamSource> params_;
  std::shared_ptr<superlivo_b::VisualFactorMailbox> mailbox_;
  std::shared_ptr<superlivo_b::VisualPipeline> pipeline_;
  rclcpp::Publisher<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr factor_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<fast_livo_split_msgs::msg::LioFrame>::SharedPtr frame_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr degen_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::thread export_thread_;
  std::atomic<bool> running_{true};
  std::ofstream export_trace_;
  std::ofstream body_pose_trace_;
  std::string body_point_pose_mode_{"raw"};
  struct HostFrameStamp { double stamp; uint64_t sequence; };
  std::mutex frame_history_mutex_;
  std::deque<HostFrameStamp> frame_history_;
  Eigen::Isometry3d latest_t_il_{Eigen::Isometry3d::Identity()};
  bool has_latest_t_il_{false};
  double image_offset_{0.1};
  double image_max_lag_{0.0};
  bool enable_body_color_{false};
  double max_age_{0.2};
  uint32_t min_obs_{8};
  std::string image_topic_, imu_topic_, frame_topic_, cam_pose_topic_;
  std::string factor_pose_topic_;
  bool cam_pose_is_lidar_{false};
  bool factor_pose_is_lidar_{false};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr cam_pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr factor_pose_sub_;
  std::atomic<uint64_t> factor_poses_{0}, factor_pose_failures_{0};
  std::atomic<uint64_t> published_{0}, rejected_{0}, frames_{0},
      invalid_frames_{0}, world_clouds_{0}, world_cloud_failures_{0},
      body_clouds_{0}, body_cloud_failures_{0}, color_frames_{0},
      color_input_points_{0}, color_valid_points_{0}, cam_poses_{0},
      cam_pose_failures_{0}, dropped_late_images_{0};
  std::atomic<size_t> last_observations_{0}, last_world_points_{0},
      last_body_points_{0}, last_color_input_{0}, last_color_valid_{0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("b_factor_exporter");
  BExporter app(node);
  rclcpp::spin(node);
  app.shutdownAndSave();
  rclcpp::shutdown();
  return 0;
}

#else
#include <cstdio>
int main() {
  std::fprintf(stderr, "visual_factor_adapters built without B snapshot support\n");
  return 2;
}
#endif
