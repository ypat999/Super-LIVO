// Color-only consumer for FL2 LIO scans and their post-factor trajectories.
// It deliberately does not run the proxy/native VIO photometric pipeline and
// does not publish visual pose factors. Each scan's lidar points are projected
// with the post-update T_wi, so a C pose6 correction affects this scan's map.

#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <unordered_map>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "fast_livo_split/rgb_map_accumulator.hpp"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

struct StampedPose {
  double stamp{0.0};
  Eigen::Isometry3d T_wi{Eigen::Isometry3d::Identity()};
};

class LioRgbNode {
 public:
  explicit LioRgbNode(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    frame_topic_ = param<std::string>(*node_, "split.frame_topic", "/lio/fl2/frame");
    image_topic_ = param<std::string>(*node_, "split.image_topic", "/left_camera/image");
    pose_topic_ = param<std::string>(*node_, "split.rgb_pose_topic",
                                     "/lio/fl2/post_visual_odom");
    pose_source_ = param<std::string>(*node_, "split.rgb_pose_source", "odom");
    if (pose_source_ != "odom" && pose_source_ != "frame") {
      throw std::runtime_error("split.rgb_pose_source must be odom or frame");
    }
    output_path_ = param<std::string>(*node_, "split.rgb_pcd_path", "");
    if (output_path_.empty()) {
      throw std::runtime_error("split.rgb_pcd_path must be non-empty");
    }
    native_world_ = param<bool>(*node_, "split.rgb_native_world", false);
    image_offset_ = param<double>(*node_, "time_offset.img_time_offset", 0.1);
    undistort_ = param<bool>(*node_, "split.rgb_undistort", true);
    image_frame_tol_ = param<double>(*node_, "split.rgb_image_frame_tol_s", 0.01);
    pose_tol_ = param<double>(*node_, "split.rgb_pose_tol_s", 0.003);
    dense_cloud_topic_ = param<std::string>(*node_, "split.rgb_dense_cloud_topic", "");
    dense_tol_ = param<double>(*node_, "split.rgb_dense_match_tol_s", 0.02);
    dense_wait_s_ = param<double>(*node_, "split.rgb_dense_wait_s", 1.0);
    pose_wait_s_ = param<double>(*node_, "split.rgb_pose_wait_s",
                                 native_world_ ? 2.0 : 0.0);
    max_frames_ = static_cast<size_t>(
        param<int>(*node_, "split.rgb_history_frames", 400));
    image_queue_capacity_ = static_cast<size_t>(
        param<int>(*node_, "split.rgb_image_queue", 100));
    image_qos_depth_ = static_cast<size_t>(
        param<int>(*node_, "split.rgb_image_qos_depth", 20));
    image_reliable_ = param<bool>(*node_, "split.rgb_image_reliable", false);
    frame_qos_depth_ = static_cast<size_t>(
        param<int>(*node_, "split.rgb_frame_qos_depth", 20));
    pose_qos_depth_ = static_cast<size_t>(
        param<int>(*node_, "split.rgb_pose_qos_depth", 50));
    dense_qos_depth_ = static_cast<size_t>(
        param<int>(*node_, "split.rgb_dense_qos_depth", 20));
    if (image_queue_capacity_ == 0 || image_qos_depth_ == 0 ||
        frame_qos_depth_ == 0 || pose_qos_depth_ == 0 || dense_qos_depth_ == 0) {
      throw std::runtime_error("RGB queue capacities must be positive");
    }

    Eigen::Matrix3d R_il = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_il = Eigen::Vector3d::Zero();
    auto R_values = param<std::vector<double>>(
        *node_, "extrin_calib.extrinsic_R",
        {1, 0, 0, 0, 1, 0, 0, 0, 1});
    auto t_values = param<std::vector<double>>(
        *node_, "extrin_calib.extrinsic_T", {0, 0, 0});
    if (R_values.size() != 9 || t_values.size() != 3) {
      throw std::runtime_error("extrin_calib extrinsic_R/T has invalid size");
    }
    for (int r = 0; r < 3; ++r) {
      t_il[r] = t_values[r];
      for (int c = 0; c < 3; ++c) R_il(r, c) = R_values[r * 3 + c];
    }
    T_il_.linear() = R_il;
    T_il_.translation() = t_il;

    Eigen::Matrix3d R_cl = Eigen::Matrix3d::Identity();
    Eigen::Vector3d P_cl = Eigen::Vector3d::Zero();
    R_values = param<std::vector<double>>(
        *node_, "extrin_calib.Rcl", {1, 0, 0, 0, 1, 0, 0, 0, 1});
    t_values = param<std::vector<double>>(
        *node_, "extrin_calib.Pcl", {0, 0, 0});
    if (R_values.size() != 9 || t_values.size() != 3) {
      throw std::runtime_error("extrin_calib Rcl/Pcl has invalid size");
    }
    for (int r = 0; r < 3; ++r) {
      P_cl[r] = t_values[r];
      for (int c = 0; c < 3; ++c) R_cl(r, c) = R_values[r * 3 + c];
    }
    R_cl_ = R_cl;
    P_cl_ = P_cl;
    T_ic_ = fast_livo_split::cameraFromImuExtrinsic(
        T_il_.linear(), T_il_.translation(), R_cl_, P_cl_);

    const std::string native_pose_trace = param<std::string>(
        *node_, "split.rgb_native_pose_trace", "");
    if (native_world_ && !native_pose_trace.empty()) {
      native_pose_trace_.open(native_pose_trace, std::ios::out | std::ios::trunc);
      if (native_pose_trace_) {
        native_pose_trace_ << std::setprecision(17)
            << "image_time,frame_cut,host_stamp,sequence,pose_source,pose_dt_s,"
               "T_wi_tx,T_wi_ty,T_wi_tz\n";
      }
    }

    loadCamera();

    fast_livo_split::RgbMapAccumulator::RgbMapOptions options;
    options.voxel_size = param<double>(*node_, "split.rgb_voxel_size", 0.0);
    options.max_depth_m = param<double>(*node_, "split.rgb_max_depth_m", 80.0);
    options.average_colors = param<bool>(*node_, "split.rgb_average_colors", true);
    options.native_world = native_world_;
    options.color_crop_ratio = param<double>(
        *node_, "split.rgb_color_crop_ratio", 1.0);
    options.min_pixel_margin = param<int>(
        *node_, "split.rgb_min_pixel_margin", native_world_ ? 3 : 1);
    if (!(options.color_crop_ratio > 0.0 &&
          options.color_crop_ratio <= 1.0)) {
      throw std::runtime_error("rgb_color_crop_ratio must be in (0,1]");
    }
    if (!std::isfinite(options.voxel_size) || options.voxel_size < 0.0 ||
        !std::isfinite(options.max_depth_m) || options.max_depth_m < 0.0) {
      throw std::runtime_error(
          "RGB voxel/depth must be finite and nonnegative; 0 disables the gate");
    }
    voxel_size_ = options.voxel_size;
    rgb_map_ = std::make_unique<fast_livo_split::RgbMapAccumulator>(options);
    rgb_map_->setCamera(fx_, fy_, cx_, cy_, T_ic_.linear(), T_ic_.translation(),
                        expected_width_, expected_height_);
    if (!undistort_) {
      if (dist_coeffs_.empty() || dist_coeffs_.total() < 4) {
        throw std::runtime_error(
            "rgb_undistort=false requires raw camera coefficients");
      }
      std::vector<double> distortion(dist_coeffs_.total());
      for (size_t i = 0; i < distortion.size(); ++i)
        distortion[i] = dist_coeffs_.at<double>(static_cast<int>(i));
      rgb_map_->setDistortion(distortion);
    }

    frame_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(frame_qos_depth_).best_effort(),
        [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr msg) {
          onFrame(msg);
        });
    if (pose_source_ == "odom") {
      pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
          pose_topic_, rclcpp::QoS(pose_qos_depth_).best_effort(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { onPose(msg); });
    }
    rclcpp::QoS image_qos(image_qos_depth_);
    if (image_reliable_) image_qos.reliable();
    else image_qos.best_effort();
    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, image_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(msg); });
    if (!dense_cloud_topic_.empty()) {
      dense_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
          dense_cloud_topic_, rclcpp::QoS(dense_qos_depth_).best_effort(),
          [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
            onDenseCloud(msg);
          });
    }
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                      [this]() { processImage(); });
    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      RCLCPP_INFO(node_->get_logger(),
                  "[lio-rgb] frames=%lu poses=%lu images=%lu colored=%lu "
                  "voxels=%zu no_frame=%lu no_pose=%lu time_mismatch=%lu bad_cloud=%lu "
                  "image_queue_drop=%lu dense_used=%lu dense_fallback=%lu",
                  static_cast<unsigned long>(frames_received_.load()),
                  static_cast<unsigned long>(poses_received_.load()),
                  static_cast<unsigned long>(images_received_.load()),
                  static_cast<unsigned long>(projected_points_.load()),
                  rgb_map_->size(),
                  static_cast<unsigned long>(no_frame_.load()),
                  static_cast<unsigned long>(no_pose_.load()),
                  static_cast<unsigned long>(time_mismatch_.load()),
                  static_cast<unsigned long>(bad_cloud_.load()),
                  static_cast<unsigned long>(image_queue_drops_.load()),
                  static_cast<unsigned long>(dense_used_.load()),
                  static_cast<unsigned long>(dense_fallback_.load()));
    });
    RCLCPP_INFO(node_->get_logger(),
                "[lio-rgb] color-only mode: frame=%s pose=%s output=%s "
                "offset=%.6f K=(%.3f,%.3f,%.3f,%.3f) expected=%dx%d "
                "undistort=%d dist_n=%zu T_il=(%.5f,%.5f,%.5f) voxel=%.4f; "
                "no VIO processFrame/factor",
                frame_topic_.c_str(), pose_topic_.c_str(), output_path_.c_str(),
                image_offset_, fx_, fy_, cx_, cy_, expected_width_, expected_height_,
                undistort_ ? 1 : 0, dist_coeffs_.total(),
                t_il.x(), t_il.y(), t_il.z(), voxel_size_);
  }

  void finish() { savePcd(); }

 private:
  void loadCamera() {
    const std::string intrinsic = param<std::string>(
        *node_, "split.rgb_camera_intrinsic_yaml", "");
    double scale = param<double>(*node_, "split.rgb_camera_scale", -1.0);
    if (!intrinsic.empty()) {
      // Accept both OpenCV FileStorage (%YAML, camera_matrix/dist_coeffs)
      // and ROS parameter YAML (cam_fx/cam_width/cam_d0 or fx/image_width).
      cv::FileStorage fs;
      bool opened = false;
      try {
        opened = fs.open(intrinsic, cv::FileStorage::READ);
      } catch (const cv::Exception&) {
        // ROS parameter YAML without the %YAML header makes OpenCV throw.
        opened = false;
      }
      if (opened) {
        fs["fx"] >> fx_;
        fs["fy"] >> fy_;
        fs["cx"] >> cx_;
        fs["cy"] >> cy_;
        fs["image_width"] >> expected_width_;
        fs["image_height"] >> expected_height_;
        fs["dist_coeffs"] >> dist_coeffs_;
        if (dist_coeffs_.empty()) {
          double k1 = 0.0, k2 = 0.0, p1 = 0.0, p2 = 0.0;
          fs["k1"] >> k1;
          fs["k2"] >> k2;
          fs["p1"] >> p1;
          fs["p2"] >> p2;
          fs["cam_d0"] >> k1;
          fs["cam_d1"] >> k2;
          fs["cam_d2"] >> p1;
          fs["cam_d3"] >> p2;
          dist_coeffs_ = (cv::Mat_<double>(1, 4) << k1, k2, p1, p2);
        }
        cv::Mat K;
        fs["camera_matrix"] >> K;
        if (K.total() == 9) {
          fx_ = K.at<double>(0, 0);
          fy_ = K.at<double>(1, 1);
          cx_ = K.at<double>(0, 2);
          cy_ = K.at<double>(1, 2);
        }
        fs["cam_fx"] >> fx_;
        fs["cam_fy"] >> fy_;
        fs["cam_cx"] >> cx_;
        fs["cam_cy"] >> cy_;
        fs["cam_width"] >> expected_width_;
        fs["cam_height"] >> expected_height_;
        if (!(scale > 0.0)) fs["scale"] >> scale;
      } else {
        // ROS YAML has a root mapping that OpenCV cannot parse. Read the
        // scalar values through the already-loaded node parameters instead:
        // launch loads this same file as a parameter file in the supported
        // Super/FL2 camera configurations.
        fx_ = param<double>(*node_, "cam_fx", 0.0);
        fy_ = param<double>(*node_, "cam_fy", 0.0);
        cx_ = param<double>(*node_, "cam_cx", 0.0);
        cy_ = param<double>(*node_, "cam_cy", 0.0);
        expected_width_ = param<int>(*node_, "cam_width", 0);
        expected_height_ = param<int>(*node_, "cam_height", 0);
        const double d0 = param<double>(*node_, "cam_d0", 0.0);
        const double d1 = param<double>(*node_, "cam_d1", 0.0);
        const double d2 = param<double>(*node_, "cam_d2", 0.0);
        const double d3 = param<double>(*node_, "cam_d3", 0.0);
        dist_coeffs_ = (cv::Mat_<double>(1, 4) << d0, d1, d2, d3);
        if (!(scale > 0.0)) scale = param<double>(*node_, "scale", 0.5);
      }
      if (!(fx_ > 0.0) || !(fy_ > 0.0)) {
        fx_ = param<double>(*node_, "cam_fx", fx_);
        fy_ = param<double>(*node_, "cam_fy", fy_);
        cx_ = param<double>(*node_, "cam_cx", cx_);
        cy_ = param<double>(*node_, "cam_cy", cy_);
        expected_width_ = param<int>(*node_, "cam_width", expected_width_);
        expected_height_ = param<int>(*node_, "cam_height", expected_height_);
        if (dist_coeffs_.empty()) {
          const std::vector<double> node_dist =
              param<std::vector<double>>(*node_, "camera.dist_coeffs", {});
          if (node_dist.size() >= 4) {
            dist_coeffs_ = cv::Mat(1, static_cast<int>(node_dist.size()), CV_64F,
                                   const_cast<double*>(node_dist.data())).clone();
          } else {
            dist_coeffs_ = (cv::Mat_<double>(1, 4)
                << param<double>(*node_, "cam_d0", 0.0),
                   param<double>(*node_, "cam_d1", 0.0),
                   param<double>(*node_, "cam_d2", 0.0),
                   param<double>(*node_, "cam_d3", 0.0));
          }
        }
        if (!(scale > 0.0)) scale = param<double>(*node_, "scale", 0.5);
      }
      if (!(scale > 0.0)) {
        throw std::runtime_error(
            "split.rgb_camera_scale must be >0 for camera intrinsic YAML");
      }
    } else {
      fx_ = param<double>(*node_, "cam_fx", 646.78472);
      fy_ = param<double>(*node_, "cam_fy", 646.65775);
      cx_ = param<double>(*node_, "cam_cx", 313.456795);
      cy_ = param<double>(*node_, "cam_cy", 261.399612);
      expected_width_ = param<int>(*node_, "cam_width", 1280);
      expected_height_ = param<int>(*node_, "cam_height", 1024);
      if (!(scale > 0.0)) scale = param<double>(*node_, "scale", 1.0);
    }
    if (!(fx_ > 0.0) || !(fy_ > 0.0) || !(scale > 0.0) ||
        !std::isfinite(cx_) || !std::isfinite(cy_)) {
      throw std::runtime_error("invalid RGB camera intrinsics/scale");
    }
    if (undistort_ && (dist_coeffs_.empty() || dist_coeffs_.total() < 4)) {
      throw std::runtime_error(
          "rgb_undistort=true requires at least k1,k2,p1,p2/dist_coeffs");
    }
    if (!dist_coeffs_.empty()) {
      dist_coeffs_.convertTo(dist_coeffs_, CV_64F);
      // Accept 1xN, Nx1 and multi-channel matrices; the sampler expects the
      // OpenCV/VIKit coefficient order in one contiguous row.
      dist_coeffs_ = dist_coeffs_.clone().reshape(1, 1);
    }
    fx_ *= scale;
    fy_ *= scale;
    cx_ *= scale;
    cy_ *= scale;
    if (expected_width_ > 0) expected_width_ = static_cast<int>(expected_width_ * scale);
    if (expected_height_ > 0) expected_height_ = static_cast<int>(expected_height_ * scale);
  }

  void onFrame(const fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr& msg) {
    std::string error;
    if (!fast_livo_split::validateFrame(*msg, error)) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[lio-rgb] reject frame: %s", error.c_str());
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double cut = fast_livo_split::frameImageCutTime(*msg);
    if (!frames_.empty() && cut <= frames_.back().cut) return;
    frames_.push_back({cut, *msg});
    while (frames_.size() > max_frames_) frames_.pop_front();
    ++frames_received_;
  }

  void onPose(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    Eigen::Isometry3d T = fast_livo_split::fromMsg(msg->pose.pose);
    if (!std::isfinite(stamp) || !T.matrix().allFinite()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!poses_.empty() && stamp <= poses_.back().stamp) return;
    poses_.push_back({stamp, T});
    while (poses_.size() > max_frames_) poses_.pop_front();
    ++poses_received_;
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    std::lock_guard<std::mutex> lock(image_mutex_);
    if (images_.size() >= image_queue_capacity_) {
      images_.pop_front();
      ++image_queue_drops_;
    }
    images_.push_back(msg);
    ++images_received_;
  }

  void onDenseCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    fast_livo_split::CloudI cloud;
    std::string error;
    if (!fast_livo_split::fromCloudMsg(*msg, cloud, &error)) {
      ++bad_cloud_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[lio-rgb] dense cloud decode failed: %s", error.c_str());
      return;
    }
    for (auto it = cloud.points.begin(); it != cloud.points.end();) {
      if (!std::isfinite(it->x) || !std::isfinite(it->y) || !std::isfinite(it->z)) {
        it = cloud.points.erase(it);
      } else {
        ++it;
      }
    }
    cloud.width = static_cast<uint32_t>(cloud.size());
    cloud.height = 1;
    dense_cache_.put(fast_livo_split::secondsFromStamp(msg->header.stamp),
                     std::move(cloud));
  }

  bool findFrame(double image_time, fast_livo_split_msgs::msg::LioFrame& frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (frames_.empty()) return false;
    if (image_time > frames_.back().cut + image_frame_tol_) return false;  // future
    auto nearest = frames_.begin();
    double best = std::numeric_limits<double>::infinity();
    for (auto it = frames_.begin(); it != frames_.end(); ++it) {
      const double dt = std::abs(it->cut - image_time);
      if (dt < best) {
        best = dt;
        nearest = it;
      }
    }
    if (best > image_frame_tol_) {
      ++time_mismatch_;
      return false;
    }
    frame = nearest->msg;
    return true;
  }

  bool findPose(double stamp, Eigen::Isometry3d& T_wi) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (poses_.empty()) return false;
    auto nearest = poses_.begin();
    double best = std::numeric_limits<double>::infinity();
    for (auto it = poses_.begin(); it != poses_.end(); ++it) {
      const double dt = std::abs(it->stamp - stamp);
      if (dt < best) {
        best = dt;
        nearest = it;
      }
    }
    if (best > pose_tol_) return false;
    T_wi = nearest->T_wi;
    return true;
  }

  void processImage() {
    sensor_msgs::msg::Image::ConstSharedPtr msg;
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (images_.empty()) return;
      msg = images_.front();
    }
    const double raw_stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    const double image_time = raw_stamp + image_offset_;
    fast_livo_split_msgs::msg::LioFrame frame;
    if (!findFrame(image_time, frame)) {
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (images_.empty()) return;
      // Keep future images at the front until LIO catches up. Distinguish them
      // from permanent timestamp mismatches by checking the latest cut again.
      std::lock_guard<std::mutex> data_lock(mutex_);
      if (!frames_.empty() && image_time > frames_.back().cut + image_frame_tol_) return;
      images_.pop_front();
      ++no_frame_;
      return;
    }

    const double pose_time = fast_livo_split::framePoseTime(frame);
    const auto image_dequeued_at = std::chrono::steady_clock::now();
    auto wait_it = dense_wait_started_.find(frame.sequence);
    if (wait_it == dense_wait_started_.end()) {
      wait_it = dense_wait_started_.emplace(frame.sequence, image_dequeued_at).first;
    }
    const bool dense_available = dense_cloud_topic_.empty() ||
        dense_cache_.hasNearest(pose_time, dense_tol_);
    if (!dense_available &&
        std::chrono::duration<double>(image_dequeued_at - wait_it->second).count() <
            dense_wait_s_) {
      return;  // Keep the image at the queue front for a late dense scan.
    }
    dense_wait_started_.erase(wait_it);
    Eigen::Isometry3d T_wi_post = fast_livo_split::frameImuPose(frame);
    if (!T_wi_post.matrix().allFinite()) {
      ++no_pose_;
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
      return;
    }
    int native_pose_source = 0;
    double native_pose_dt_s = 0.0;
    if (pose_source_ == "odom") {
      if (native_world_) {
        // FL2's image-cut state and next LIO host often share the same stamp.
        // Accept the supplied image-state stream at either exact timestamp,
        // choosing the nearest instead of forcing frame.image_cut_time.
        std::lock_guard<std::mutex> lock(mutex_);
        const auto candidates = poses_;
        const double cut_time = fast_livo_split::frameImageCutTime(frame);
        bool found = false;
        double best_dt = pose_tol_;
        for (const double candidate_time : {cut_time, pose_time}) {
          for (const auto& p : candidates) {
            const double dt = std::abs(p.stamp - candidate_time);
            if (dt <= best_dt) {
              best_dt = dt;
              T_wi_post = p.T_wi;
              native_pose_source = candidate_time == cut_time ? 1 : 2;
              native_pose_dt_s = dt;
              found = true;
            }
          }
        }
        if (!found) {
          const auto now = std::chrono::steady_clock::now();
          auto wait_it = pose_wait_started_.find(frame.sequence);
          if (wait_it == pose_wait_started_.end()) {
            wait_it = pose_wait_started_.emplace(frame.sequence, now).first;
          }
          if (std::chrono::duration<double>(now - wait_it->second).count() <
              pose_wait_s_) {
            return;
          }
          double nearest_dt = std::numeric_limits<double>::infinity();
          double nearest_stamp = 0.0;
          for (const double candidate_time : {cut_time, pose_time}) {
            for (const auto& p : candidates) {
              const double dt = std::abs(p.stamp - candidate_time);
              if (dt < nearest_dt) {
                nearest_dt = dt;
                nearest_stamp = p.stamp;
              }
            }
          }
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 2000,
              "[native-pose-miss] seq=%lu cut=%.6f host=%.6f nearest_dt_ms=%.3f "
              "nearest=%.6f poses=%zu",
              static_cast<unsigned long>(frame.sequence), cut_time, pose_time,
              nearest_dt * 1000.0, nearest_stamp, candidates.size());
          ++no_pose_;
          pose_wait_started_.erase(frame.sequence);
          std::lock_guard<std::mutex> lock(image_mutex_);
          if (!images_.empty()) images_.pop_front();
          return;
        }
        pose_wait_started_.erase(frame.sequence);
      } else if (!findPose(pose_time, T_wi_post)) {
        ++no_pose_;
        std::lock_guard<std::mutex> lock(image_mutex_);
        if (!images_.empty()) images_.pop_front();
        return;
      }
    }

    cv::Mat image;
    try {
      image = cv_bridge::toCvCopy(msg, "bgr8")->image;
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[lio-rgb] image decode: %s", e.what());
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
      return;
    }
    if (expected_width_ > 0 && expected_height_ > 0 &&
        (image.cols != expected_width_ || image.rows != expected_height_)) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[lio-rgb] scaled calibration %dx%d does not match image %dx%d; "
                   "refusing to project", expected_width_, expected_height_,
                   image.cols, image.rows);
      rclcpp::shutdown();
      return;
    }
    if (undistort_) {
      if (!undistort_maps_ready_) {
        const cv::Mat K = (cv::Mat_<double>(3, 3) << fx_, 0.0, cx_,
                           0.0, fy_, cy_, 0.0, 0.0, 1.0);
        cv::initUndistortRectifyMap(
            K, dist_coeffs_, cv::Mat(), K,
            cv::Size(expected_width_, expected_height_), CV_16SC2, map1_, map2_);
        undistort_maps_ready_ = true;
      }
      cv::Mat undistorted;
      cv::remap(image, undistorted, map1_, map2_, cv::INTER_LINEAR);
      image = std::move(undistorted);
    }

    if (native_world_ && native_pose_trace_) {
      native_pose_trace_ << image_time << ',' << fast_livo_split::frameImageCutTime(frame)
                          << ',' << pose_time << ',' << frame.sequence << ','
                          << native_pose_source << ',' << native_pose_dt_s << ','
                          << T_wi_post.translation().x() << ','
                          << T_wi_post.translation().y() << ','
                          << T_wi_post.translation().z() << '\n';
      native_pose_trace_.flush();
    }

    const Eigen::Isometry3d T_il_frame =
        frame.state.has_extrinsic_il
            ? fast_livo_split::frameExtrinsicIl(frame)
            : T_il_;
    if (!T_il_frame.matrix().allFinite()) {
      ++bad_cloud_;
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
      return;
    }
    std::vector<Eigen::Vector3d> p_world, p_lidar;
    std::vector<bool> has_lidar;
    fast_livo_split::CloudI dense_body;
    const bool dense_ready = !dense_cloud_topic_.empty() &&
        dense_cache_.takeNearest(pose_time, dense_tol_, dense_body);
    if (dense_ready && !dense_body.empty()) {
      p_world.reserve(dense_body.size());
      p_lidar.reserve(dense_body.size());
      has_lidar.reserve(dense_body.size());
      const Eigen::Isometry3d T_wi_scan =
          fast_livo_split::frameImuPose(frame);
      const Eigen::Isometry3d T_wl_scan = T_wi_scan * T_il_frame;
      for (const auto& p : dense_body.points) {
        p_lidar.emplace_back(p.x, p.y, p.z);
        if (native_world_) {
          const Eigen::Vector3d pw = T_wl_scan * Eigen::Vector3d(p.x, p.y, p.z);
          p_world.emplace_back(pw);
        } else {
          p_world.emplace_back(p.x, p.y, p.z);  // unused when has_lidar=true
        }
        has_lidar.push_back(true);
      }
      ++dense_used_;
    } else if (!dense_cloud_topic_.empty()) {
      ++dense_fallback_;
    }
    if (p_lidar.empty()) {
      p_world.reserve(frame.points.size());
      p_lidar.reserve(frame.points.size());
      has_lidar.reserve(frame.points.size());
      for (const auto& p : frame.points) {
        p_world.emplace_back(p.point_w.x, p.point_w.y, p.point_w.z);
        const bool exists = p.point_b.x != 0.0 || p.point_b.y != 0.0 ||
                            p.point_b.z != 0.0;
        p_lidar.emplace_back(p.point_b.x, p.point_b.y, p.point_b.z);
        has_lidar.push_back(exists);
      }
    }
    T_ic_ = fast_livo_split::cameraFromImuExtrinsic(
        T_il_frame.linear(), T_il_frame.translation(), R_cl_, P_cl_);
    rgb_map_->setCamera(fx_, fy_, cx_, cy_, T_ic_.linear(), T_ic_.translation(),
                        expected_width_, expected_height_);
    if (p_lidar.empty() && p_world.empty() && frame.has_world_cloud) {
      fast_livo_split::CloudI cloud;
      std::string error;
      if (fast_livo_split::fromCloudMsg(frame.world_cloud, cloud, &error)) {
        const Eigen::Isometry3d T_iw = fast_livo_split::frameImuPose(frame).inverse();
        const Eigen::Isometry3d T_li = T_il_frame.inverse();
        p_world.reserve(cloud.size());
        p_lidar.reserve(cloud.size());
        has_lidar.reserve(cloud.size());
        for (const auto& p : cloud.points) {
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
          const Eigen::Vector3d pw(p.x, p.y, p.z);
          p_world.push_back(pw);
          p_lidar.push_back(T_li * T_iw * pw);
          has_lidar.push_back(true);
        }
      } else {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[lio-rgb] cloud decode failed: %s", error.c_str());
      }
    }
    if (p_lidar.empty()) {
      ++bad_cloud_;
    } else {
      // When point_b is absent, addFrame recovers p_l from p_w using the
      // scan's own T_wi. Passing Identity here would rotate/translate the
      // cloud as if every scan were at the world origin.
      projected_points_ += rgb_map_->addFrame(
          p_world, p_lidar, has_lidar, fast_livo_split::frameImuPose(frame),
          T_wi_post, T_il_frame, image);
    }
    std::lock_guard<std::mutex> lock(image_mutex_);
    if (!images_.empty()) images_.pop_front();
  }

  void savePcd() {
    if (saved_) return;
    saved_ = true;
    auto cloud = rgb_map_->cloud();
    if (!cloud || cloud->empty()) {
      RCLCPP_ERROR(node_->get_logger(), "[lio-rgb] no colored points; PCD not written");
      return;
    }
    const std::filesystem::path path(output_path_);
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    if (pcl::io::savePCDFileBinary(output_path_, *cloud) != 0) {
      RCLCPP_ERROR(node_->get_logger(), "[lio-rgb] failed to write %s",
                   output_path_.c_str());
      return;
    }
    RCLCPP_INFO(node_->get_logger(),
                "[lio-rgb] saved %s points=%zu projected=%lu frames=%lu "
                "poses=%lu no_frame=%lu no_pose=%lu time_mismatch=%lu "
                "image_queue_drop=%lu dense_used=%lu dense_fallback=%lu",
                output_path_.c_str(), cloud->size(),
                static_cast<unsigned long>(projected_points_.load()),
                static_cast<unsigned long>(frames_received_.load()),
                static_cast<unsigned long>(poses_received_.load()),
                static_cast<unsigned long>(no_frame_.load()),
                static_cast<unsigned long>(no_pose_.load()),
                static_cast<unsigned long>(time_mismatch_.load()),
                static_cast<unsigned long>(image_queue_drops_.load()),
                static_cast<unsigned long>(dense_used_.load()),
                static_cast<unsigned long>(dense_fallback_.load()));
  }

  rclcpp::Node::SharedPtr node_;
  std::string frame_topic_, image_topic_, pose_topic_, pose_source_, output_path_;
  double image_offset_{0.1}, image_frame_tol_{0.01}, pose_tol_{0.003};
  std::string dense_cloud_topic_;
  double dense_tol_{0.02}, dense_wait_s_{1.0}, pose_wait_s_{0.0};
  fast_livo_split::DenseBodyCloudCache dense_cache_;
  std::unordered_map<uint64_t, std::chrono::steady_clock::time_point> dense_wait_started_;
  std::unordered_map<uint64_t, std::chrono::steady_clock::time_point> pose_wait_started_;
  double fx_{646.78472}, fy_{646.65775}, cx_{313.456795}, cy_{261.399612};
  cv::Mat dist_coeffs_, map1_, map2_;
  bool undistort_{true}, undistort_maps_ready_{false};
  bool native_world_{false};
  int expected_width_{1280}, expected_height_{1024};
  double voxel_size_{0.0};
  size_t max_frames_{400};
  Eigen::Isometry3d T_il_{Eigen::Isometry3d::Identity()};
  Eigen::Matrix3d R_cl_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d P_cl_{Eigen::Vector3d::Zero()};
  Eigen::Isometry3d T_ic_{Eigen::Isometry3d::Identity()};
  std::unique_ptr<fast_livo_split::RgbMapAccumulator> rgb_map_;
  rclcpp::Subscription<fast_livo_split_msgs::msg::LioFrame>::SharedPtr frame_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr dense_cloud_sub_;
  rclcpp::TimerBase::SharedPtr timer_, report_timer_;
  std::mutex mutex_, image_mutex_;
  struct FrameEntry {
    double cut;
    fast_livo_split_msgs::msg::LioFrame msg;
  };
  std::deque<FrameEntry> frames_;
  std::deque<StampedPose> poses_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> images_;
  std::atomic<uint64_t> frames_received_{0}, poses_received_{0}, images_received_{0};
  size_t image_queue_capacity_{100}, image_qos_depth_{20};
  bool image_reliable_{false};
  size_t frame_qos_depth_{20}, pose_qos_depth_{50}, dense_qos_depth_{20};
  std::atomic<uint64_t> projected_points_{0}, no_frame_{0}, no_pose_{0};
  std::atomic<uint64_t> time_mismatch_{0}, bad_cloud_{0}, image_queue_drops_{0};
  std::atomic<uint64_t> dense_used_{0}, dense_fallback_{0};
  std::ofstream native_pose_trace_;
  bool saved_{false};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("fl2_lio_rgb");
  try {
    LioRgbNode app(node);
    rclcpp::spin(node);
    app.finish();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "[lio-rgb] fatal: %s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}

#else
#include <cstdio>
int main() {
  std::fprintf(stderr, "fast_livo_split was built without FAST-LIVO2 support\n");
  return 2;
}
#endif
