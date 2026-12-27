#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64.hpp>

#include "fast_livo_split/factor_math.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/point_geometry.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "fast_livo_split/rgb_map_accumulator.hpp"
#include "fast_livo_split/vio_match.hpp"
#include "fast_livo_split/vio_parity_codec.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "LIVMapper.h"
#include "vio.h"

using fast_livo_split::decodeCovariance;
using fast_livo_split::decodePv;
using fast_livo_split::decodeState;
using fast_livo_split::decodeVoxelMap;
using fast_livo_split::encodeCovariance;
using fast_livo_split::encodeState;

namespace {

template <typename T>
T paramIfDeclared(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

class ProxyVioNode {
 public:
  ProxyVioNode(rclcpp::Node::SharedPtr node,
               std::shared_ptr<LIVMapper> mapper)
      : node_(std::move(node)), mapper_(std::move(mapper)) {
    native_parity_ = node_->declare_parameter<bool>("split.native_parity", false);
    if (native_parity_) {
      initializeNativeParity();
      return;
    }
    topic_ = node_->declare_parameter<std::string>("split.vio_frame_topic", "");
    if (topic_.empty()) {
      topic_ = node_->declare_parameter<std::string>("split.frame_topic", "");
    }
    if (topic_.empty()) {
      topic_ = node_->declare_parameter<std::string>("split.lio_frame_topic",
                                                     "/lio/fl2/frame");
    }
    // External LIO states are not FL2's 19-dimensional state. Only accept
    // their velocity/bias/gravity when explicitly enabled and verified.
    allow_external_full_state_ =
        node_->declare_parameter<bool>("split.allow_external_full_state", false);
    use_external_covariance_ =
        node_->declare_parameter<bool>("split.use_external_covariance", true);
    use_fl2_point_covariance_ =
        node_->declare_parameter<bool>("split.use_fl2_point_covariance", true);
    use_pose_cross_covariance_ =
        node_->declare_parameter<bool>("split.use_pose_cross_covariance", true);
    preserve_scan_geometry_ = node_->declare_parameter<bool>(
        "split.vio_preserve_scan_geometry", true);
    enable_plane_map_ =
        node_->declare_parameter<bool>("split.enable_fl2_plane_map", false);
    force_world_pca_ =
        node_->declare_parameter<bool>("split.force_world_pca", false);
    normal_source_ =
        node_->declare_parameter<std::string>("split.normal_source", "super");
    if (normal_source_ != "super" && normal_source_ != "pca_missing" &&
        normal_source_ != "pca_all") {
      RCLCPP_WARN(node_->get_logger(),
                  "Unknown split.normal_source='%s'; using super",
                  normal_source_.c_str());
      normal_source_ = "super";
    }
    pca_neighbors_ = static_cast<size_t>(std::max(
        6, static_cast<int>(node_->declare_parameter<int>(
               "split.pca_normal_neighbors", 12))));
    max_gap_ = node_->declare_parameter<double>("split.max_pose_gap_s", 0.25);
    vio_pose_interpolation_ = node_->declare_parameter<bool>(
        "split.vio_pose_interpolation", true);
    vio_scan_reuse_ =
        node_->declare_parameter<bool>("split.vio_scan_reuse", true);
    vio_reuse_limits_.max_scan_age_s = node_->declare_parameter<double>(
        "split.vio_reuse_max_scan_age_s", 0.10);
    vio_reuse_limits_.max_pose_translation_m = node_->declare_parameter<double>(
        "split.vio_reuse_max_translation_m", 0.10);
    vio_reuse_limits_.max_pose_rotation_rad = node_->declare_parameter<double>(
        "split.vio_reuse_max_rotation_rad", 0.02);
    vio_match_trace_path_ = node_->declare_parameter<std::string>(
        "split.vio_match_trace_path", "");
    if (!vio_match_trace_path_.empty()) {
      vio_match_trace_.open(vio_match_trace_path_, std::ios::out | std::ios::trunc);
      if (vio_match_trace_) {
        vio_match_trace_ << std::setprecision(17)
                         << "image_stamp,raw_stamp,status,mode,scan_sequence,"
                            "scan_time,pose_time,image_dt,left_gap,right_gap,"
                            "dp,dr,reason,T_wi_image_tx,T_wi_image_ty,T_wi_image_tz,"
                            "T_wi_scan_tx,T_wi_scan_ty,T_wi_scan_tz,geometry_mode,"
                            "scan_pose_time,scan_has_extrinsic_il\n";
      }
    }
    max_frames_ = static_cast<size_t>(
        node_->declare_parameter<int>("split.pose_history_frames", 200));
    std::vector<double> til = node_->declare_parameter<std::vector<double>>(
        "split.T_il", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
    if (til.size() == 16) {
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          T_il_.matrix()(r, c) = til[r * 4 + c];
    }
    const std::string visual_odom_topic =
        node_->declare_parameter<std::string>("split.visual_odom_topic",
                                               "/lio/fl2/visual_post_odom");
    visual_odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        visual_odom_topic, rclcpp::QoS(20).best_effort());
    sub_frame_ = node_->create_subscription<Msg>(
        topic_, rclcpp::QoS(20).best_effort(),
        [this](Msg::ConstSharedPtr msg) { onFrame(msg); });
    sub_img_ = node_->create_subscription<sensor_msgs::msg::Image>(
        mapper_->img_topic, rclcpp::QoS(20).best_effort(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(msg); });
    const std::string image_time_topic =
        node_->declare_parameter<std::string>("split.image_time_topic",
                                               "/lio/fl2/image_time");
    publish_image_time_ = node_->declare_parameter<bool>(
        "split.publish_image_time", false);
    if (publish_image_time_) {
      image_time_pub_ = node_->create_publisher<std_msgs::msg::Float64>(
          image_time_topic, rclcpp::QoS(100).best_effort());
    }
    pose_factor_pub_ = node_->create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
        node_->declare_parameter<std::string>("split.factor_topic",
                                              "/lio/visual_factor"),
        rclcpp::QoS(20).best_effort());
    sigma_rot_ = node_->declare_parameter<double>("split.fl2_pose_sigma_rot", 0.02);
    sigma_pos_ = node_->declare_parameter<double>("split.fl2_pose_sigma_pos", 0.10);
    vio_pose_update_en_ =
        node_->declare_parameter<bool>("split.vio_pose_update_en", true);
    pcd_output_path_ = node_->declare_parameter<std::string>("split.vio_pcd_path", "");
    pcd_min_observations_ = static_cast<size_t>(
        node_->declare_parameter<int>("split.vio_pcd_min_observations", 1));
    rgb_pcd_path_ = node_->declare_parameter<std::string>("split.rgb_pcd_path", "");
    rgb_geometry_pose_ = node_->declare_parameter<std::string>(
        "split.rgb_geometry_pose", "lio");
    if (rgb_geometry_pose_ != "lio" && rgb_geometry_pose_ != "vio") {
      throw std::runtime_error("split.rgb_geometry_pose must be lio or vio");
    }
    const std::string rgb_dense_topic = node_->declare_parameter<std::string>(
        "split.rgb_dense_cloud_topic", "");
    rgb_dense_tol_ = node_->declare_parameter<double>(
        "split.rgb_dense_match_tol_s", 0.02);
    if (!rgb_dense_topic.empty()) {
      sub_dense_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
          rgb_dense_topic, rclcpp::QoS(20).best_effort(),
          [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
            fast_livo_split::CloudI cloud;
            std::string error;
            if (!fast_livo_split::fromCloudMsg(*msg, cloud, &error)) return;
            for (auto it = cloud.points.begin(); it != cloud.points.end();) {
              if (!std::isfinite(it->x) || !std::isfinite(it->y) ||
                  !std::isfinite(it->z)) {
                it = cloud.points.erase(it);
              } else {
                ++it;
              }
            }
            cloud.width = static_cast<uint32_t>(cloud.size());
            cloud.height = 1;
            rgb_dense_cache_.put(
                fast_livo_split::secondsFromStamp(msg->header.stamp),
                std::move(cloud));
          });
    }
    if (!rgb_pcd_path_.empty()) {
      fast_livo_split::RgbMapAccumulator::RgbMapOptions opt;
      opt.voxel_size = node_->declare_parameter<double>("split.rgb_voxel_size", 0.0);
      opt.max_depth_m = node_->declare_parameter<double>("split.rgb_max_depth_m", 80.0);
      opt.average_colors = node_->declare_parameter<bool>("split.rgb_average_colors", true);
      if (!std::isfinite(opt.voxel_size) || opt.voxel_size < 0.0 ||
          !std::isfinite(opt.max_depth_m) || opt.max_depth_m < 0.0) {
        throw std::runtime_error(
            "RGB voxel/depth must be finite and nonnegative; 0 disables the gate");
      }
      rgb_voxel_size_ = opt.voxel_size;
      rgb_map_ = std::make_unique<fast_livo_split::RgbMapAccumulator>(opt);
      RCLCPP_INFO(node_->get_logger(), "[rgb-map] output=%s voxel=%.3f",
                  rgb_pcd_path_.c_str(), opt.voxel_size);
    }
    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      RCLCPP_INFO(node_->get_logger(),
                  "[proxy-vio-frames] received=%lu missing_seq=%lu invalid=%lu "
                  "out_of_order=%lu history_cleared=%lu queued=%zu",
                  static_cast<unsigned long>(received_frames_),
                  static_cast<unsigned long>(missing_sequences_),
                  static_cast<unsigned long>(invalid_frames_),
                  static_cast<unsigned long>(out_of_order_),
                  static_cast<unsigned long>(history_cleared_), frames_.size());
      std::string sources;
      for (const auto& [name, count] : covariance_source_counts_) {
        sources += " " + name + "=" + std::to_string(count);
      }
      RCLCPP_INFO(node_->get_logger(), "[proxy-vio-cov]%s", sources.c_str());
      std::string matches;
      uint64_t reused_scans = 0;
      {
        std::lock_guard<std::mutex> lock(match_trace_mutex_);
        for (const auto& [name, count] : match_mode_counts_) {
          matches += " " + name + "=" + std::to_string(count);
        }
        reused_scans = reused_scans_;
      }
      RCLCPP_INFO(node_->get_logger(), "[proxy-vio-match]%s reused=%lu",
                  matches.c_str(), static_cast<unsigned long>(reused_scans));
    });
    RCLCPP_INFO(node_->get_logger(),
                "[proxy-vio] waiting for %s and %s; map_mode=cloud-proxy",
                topic_.c_str(), mapper_->img_topic.c_str());
  }

  void spin(rclcpp::Node::SharedPtr aux) {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_);
    if (mapper_->node && mapper_->node != node_) executor.add_node(mapper_->node);
    if (aux != node_) executor.add_node(aux);
    rclcpp::Rate rate(200);
    while (rclcpp::ok()) {
      executor.spin_some();
      if (!native_parity_) processImages();
      rate.sleep();
    }
  }

  void finish() { saveRgbPcd(); }

 private:
  using Msg = fast_livo_split_msgs::msg::LioFrame;
  using ParitySrv = fast_livo_split_msgs::srv::ProcessVioFrame;

  void initializeNativeParity() {
    vio_ = mapper_->vio_manager.get();
    if (!vio_) throw std::runtime_error("native parity: VIOManager is null");
    parity_service_ = node_->create_service<ParitySrv>(
        "/lio/fl2/process_vio_frame",
        [this](const std::shared_ptr<ParitySrv::Request> request,
               std::shared_ptr<ParitySrv::Response> response) {
          handleParityRequest(*request, *response);
        });
    RCLCPP_INFO(node_->get_logger(),
                "[vio-parity] synchronous service ready: /lio/fl2/process_vio_frame");
  }

  void handleParityRequest(const ParitySrv::Request &req,
                           ParitySrv::Response &res) {
    res.sequence = req.sequence;
    if (req.schema_version != ParitySrv::Request::SCHEMA_VERSION) {
      res.error = "unsupported schema_version";
      return;
    }
    if (parity_process_failed_) {
      res.error = "VIO parity server is stopped after a processFrame failure";
      return;
    }
    if (req.sequence == 0 ||
        req.sequence != expected_parity_sequence_ + 1) {
      res.error = "unexpected VIO sequence=" + std::to_string(req.sequence) +
                  ", expected=" + std::to_string(expected_parity_sequence_ + 1);
      return;
    }
    if (!std::isfinite(req.image_time) || !std::isfinite(req.img_time_offset) ||
        !fast_livo_split::allFiniteValues(req.rs_omega_b) ||
        !fast_livo_split::allFiniteValues(req.rs_accel_w)) {
      res.error = "non-finite image time or rolling-shutter input";
      return;
    }
    if (req.state.size() != 25 || req.state_propagat.size() != 25 ||
        req.covariance.size() != 361 || req.covariance_propagat.size() != 361) {
      res.error = "invalid state/covariance array sizes";
      return;
    }
    std::string error;
    StatesGroup state = *vio_->state;
    StatesGroup propagated = *vio_->state_propagat;
    if (!decodeState(req.state, state, error) ||
        !decodeCovariance(req.covariance, state, error) ||
        !decodeState(req.state_propagat, propagated, error) ||
        !decodeCovariance(req.covariance_propagat, propagated, error)) {
      res.error = error;
      return;
    }
    std::vector<pointWithVar> pv;
    if (!decodePv(req, pv, error) || !decodeVoxelMap(req, parity_voxels_, error)) {
      res.error = error;
      return;
    }
    expected_parity_sequence_ = req.sequence;
    try {
      cv_bridge::CvImageConstPtr cv =
          cv_bridge::toCvCopy(req.image, sensor_msgs::image_encodings::BGR8);
      cv::Mat image = cv->image.clone();
      if (image.empty()) {
        throw std::runtime_error("received empty image");
      }
      if (vio_->width <= 0 || vio_->height <= 0 ||
          !(vio_->image_resize_factor > 0.0)) {
        throw std::runtime_error("VIO camera geometry not initialized");
      }
      *vio_->state = state;
      *vio_->state_propagat = propagated;
      vio_->rs_enable = req.rs_enable;
      vio_->plot_flag = req.plot_flag;
      vio_->rs_omega_b = Eigen::Vector3d(req.rs_omega_b[0], req.rs_omega_b[1],
                                         req.rs_omega_b[2]);
      vio_->rs_accel_w = Eigen::Vector3d(req.rs_accel_w[0], req.rs_accel_w[1],
                                         req.rs_accel_w[2]);
      vio_->parity_img_time_offset = req.img_time_offset;
      vio_->processFrame(image, pv, parity_voxels_, req.image_time);
      encodeState(*vio_->state, res.state);
      encodeState(*vio_->state_propagat, res.state_propagat);
      encodeCovariance(*vio_->state, res.covariance);
      encodeCovariance(*vio_->state_propagat, res.covariance_propagat);
      res.td_step_pending = vio_->td_step_pending;
      res.td_last_grad_sum = vio_->td_last_grad_sum;
      res.td_last_jac_sq_sum = vio_->td_last_jac_sq_sum;
      if (vio_->new_frame_) {
        res.has_camera_pose = true;
        const auto &T = vio_->new_frame_->T_f_w_.matrix();
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) res.camera_t_f_w[r * 4 + c] = T(r, c);
        res.camera_id = vio_->new_frame_->id_;
      }
      res.total_points = vio_->total_points;
      res.visual_map_digest = vio_->parity_visual_digest;
      res.visual_point_count = 0;
      for (const auto &entry : vio_->feat_map) {
        if (entry.second) {
          res.visual_point_count += entry.second->voxel_points.size();
        }
      }
      if (req.restore_native_output) {
        cv_bridge::CvImage output;
        output.encoding = sensor_msgs::image_encodings::BGR8;
        output.image = vio_->img_cp;
        output.toImageMsg(res.output_image);
        cv_bridge::CvImage color_output;
        color_output.encoding = sensor_msgs::image_encodings::BGR8;
        color_output.image = vio_->img_rgb;
        color_output.toImageMsg(res.output_color_image);
      }
      res.ok = true;
    } catch (const std::exception &e) {
      parity_process_failed_ = true;
      res.error = std::string("processFrame exception: ") + e.what();
      RCLCPP_ERROR(node_->get_logger(), "[vio-parity] sequence=%lu failed: %s",
                   static_cast<unsigned long>(req.sequence), res.error.c_str());
    } catch (...) {
      parity_process_failed_ = true;
      res.error = "processFrame threw an unknown exception";
      RCLCPP_ERROR(node_->get_logger(), "[vio-parity] sequence=%lu failed",
                   static_cast<unsigned long>(req.sequence));
    }
  }

  struct FrameData {
    Msg msg;
    Eigen::Isometry3d T_wi;
  };

  struct MatchResult {
    fast_livo_split::PoseLookupStatus status{
        fast_livo_split::PoseLookupStatus::kNoData};
    std::string mode{"none"};
    std::size_t scan_index{0};
    uint64_t scan_sequence{0};
    double scan_time{0.0};
    double pose_time{0.0};
    double image_dt{0.0};
    double left_gap{0.0};
    double right_gap{0.0};
    double reuse_dp{0.0};
    double reuse_dr{0.0};
    Eigen::Vector3d T_wi_image_t{Eigen::Vector3d::Zero()};
    Eigen::Vector3d T_wi_scan_t{Eigen::Vector3d::Zero()};
    double scan_pose_time{0.0};
    bool scan_has_extrinsic_il{false};
    std::string reason;
  };

  void traceMatch(double image_time, double raw_stamp,
                  const MatchResult& match) {
    std::lock_guard<std::mutex> lock(match_trace_mutex_);
    ++match_mode_counts_[match.mode];
    if (!vio_match_trace_) return;
    vio_match_trace_ << image_time << ',' << raw_stamp << ','
                     << fast_livo_split::toString(match.status) << ','
                     << match.mode << ',' << match.scan_sequence << ','
                     << match.scan_time << ','
                     << match.pose_time << ',' << match.image_dt << ','
                     << match.left_gap << ',' << match.right_gap << ','
                     << match.reuse_dp << ',' << match.reuse_dr << ','
                     << match.reason << ','
                     << match.T_wi_image_t.x() << ',' << match.T_wi_image_t.y()
                     << ',' << match.T_wi_image_t.z() << ','
                     << match.T_wi_scan_t.x() << ',' << match.T_wi_scan_t.y()
                     << ',' << match.T_wi_scan_t.z() << ','
                     << (preserve_scan_geometry_ ? "strict_scan" : "legacy_image")
                     << ',' << match.scan_pose_time << ','
                     << (match.scan_has_extrinsic_il ? 1 : 0) << '\n';
    vio_match_trace_.flush();
  }

  void onFrame(const Msg::ConstSharedPtr& msg) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[proxy-vio] frame callback seq=%lu points=%zu",
                         static_cast<unsigned long>(msg->sequence), msg->points.size());
    std::string error;
    if (!fast_livo_split::validateFrame(*msg, error)) {
      ++invalid_frames_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[proxy-vio] reject frame: %s", error.c_str());
      return;
    }
    FrameData data{*msg, fast_livo_split::frameImuPose(*msg)};
    if (!data.T_wi.matrix().allFinite()) {
      ++invalid_frames_;
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double stamp = fast_livo_split::frameStamp(*msg);
    if (!frames_.empty()) {
      const auto& last = frames_.back().msg;
      const bool same_source = last.source == msg->source;
      const bool duplicate_sequence =
          same_source && msg->sequence != 0 && msg->sequence == last.sequence;
      const bool clock_reset = stamp + 1.0 < fast_livo_split::frameStamp(last);
      const bool sequence_restart =
          same_source && msg->sequence != 0 && last.sequence != 0 &&
          msg->sequence + 100 < last.sequence;
      if (duplicate_sequence) {
        ++out_of_order_;
        return;
      }
      if (clock_reset || sequence_restart) {
        RCLCPP_WARN(node_->get_logger(),
                    "[proxy-vio] LIO clock/sequence reset; clearing pose history");
        frames_.clear();
        reused_scan_sequences_.clear();
        ++history_cleared_;
        outage_active_ = false;
      } else if (stamp <= fast_livo_split::frameStamp(last)) {
        ++out_of_order_;
        return;
      }
    }
    frames_.push_back(std::move(data));
    while (frames_.size() > max_frames_) {
      reused_scan_sequences_.erase(frames_.front().msg.sequence);
      frames_.pop_front();
    }
    if (msg->sequence != 0 && last_received_sequence_ != 0 &&
        msg->sequence > last_received_sequence_ + 1) {
      missing_sequences_ += msg->sequence - last_received_sequence_ - 1;
    }
    if (msg->sequence != 0 && msg->sequence > last_received_sequence_) {
      last_received_sequence_ = msg->sequence;
    }
    ++received_frames_;
    if (outage_active_) {
      RCLCPP_INFO(node_->get_logger(),
                  "[proxy-vio] fresh LIO frame seq=%lu image_time=%.6f; "
                  "old images remain rejected until a new image arrives",
                  static_cast<unsigned long>(msg->sequence), stamp);
    }
  }

  MatchResult lookup(double image_time, FrameData& left, FrameData& right,
                     Eigen::Isometry3d& T_wi) {
    std::lock_guard<std::mutex> lock(mutex_);
    MatchResult match;
    if (frames_.empty()) {
      match.status = fast_livo_split::PoseLookupStatus::kNoData;
      match.mode = "no_data";
      match.reason = "empty_history";
      return match;
    }
    if (frames_.back().msg.source == "fl2") {
      std::vector<double> image_times;
      image_times.reserve(frames_.size());
      for (const auto& f : frames_) image_times.push_back(f.msg.image_time);
      // An interpolated pose alone does not supply a point cloud. Missing cuts
      // may proceed only when the bounded nearby-scan donor is also enabled;
      // otherwise using left.msg would silently reuse the previous scan.
      const bool allow_interpolated_scan_match =
          vio_pose_interpolation_ && vio_scan_reuse_;
      const auto pose_match = fast_livo_split::matchFl2ImageCut(
          image_times, image_time, 0.005, max_gap_,
          allow_interpolated_scan_match);
      match.mode = pose_match.mode;
      match.reason = pose_match.reason;
      match.left_gap = pose_match.left_gap;
      match.right_gap = pose_match.right_gap;
      if (!pose_match.ok) {
        match.status = pose_match.wait_for_future
                           ? fast_livo_split::PoseLookupStatus::kOutOfRange
                           : (pose_match.reason == "before_history"
                                  ? fast_livo_split::PoseLookupStatus::kOutOfRange
                                  : fast_livo_split::PoseLookupStatus::kGapTooLarge);
        if (pose_match.left_index < frames_.size()) {
          match.scan_index = pose_match.left_index;
        }
        return match;
      }
      const std::size_t i0 = pose_match.left_index;
      const std::size_t i1 = pose_match.right_index;
      if (!frames_[i0].T_wi.matrix().allFinite() ||
          !frames_[i1].T_wi.matrix().allFinite()) {
        match.status = fast_livo_split::PoseLookupStatus::kInvalidPose;
        match.mode = "reject";
        match.reason = "nonfinite_bracket_pose";
        return match;
      }
      left = frames_[i0];
      right = frames_[i1];
      if (pose_match.mode == "exact") {
        T_wi = frames_[i0].T_wi;
        match.status = fast_livo_split::PoseLookupStatus::kOk;
        match.scan_index = i0;
        match.scan_sequence = frames_[i0].msg.sequence;
        match.scan_time = frames_[i0].msg.image_time;
        match.pose_time = frames_[i0].msg.image_time;
        match.image_dt = image_time - frames_[i0].msg.image_time;
        return match;
      }
      T_wi = fast_livo_split::interpolatePose(
          frames_[i0].T_wi, image_times[i0], frames_[i1].T_wi,
          image_times[i1], image_time);
      match.status = fast_livo_split::PoseLookupStatus::kOk;
      match.scan_index = i0;
      match.pose_time = image_time;
    } else {
      fast_livo_split::PoseHistory history(max_frames_);
      for (const auto& f : frames_)
        history.add(fast_livo_split::framePoseTime(f.msg), f.T_wi);
      match.status = history.lookup(image_time, T_wi, max_gap_, &match.pose_time);
      if (match.status == fast_livo_split::PoseLookupStatus::kOk) {
        left = frames_.front();
        right = frames_.back();
        for (size_t i = 1; i < frames_.size(); ++i) {
          if (image_time <= fast_livo_split::framePoseTime(frames_[i].msg)) {
            left = frames_[i - 1];
            right = frames_[i];
            break;
          }
        }
        match.mode = match.pose_time == image_time ? "interpolated_pose" : "exact";
        match.scan_index = static_cast<std::size_t>(
            std::distance(frames_.begin(),
                          std::find_if(frames_.begin(), frames_.end(),
                                       [&](const FrameData& f) {
                                         return f.msg.sequence == left.msg.sequence;
                                       })));
      } else {
        match.mode = "reject";
        match.reason = "pose_history_lookup";
        return match;
      }
    }

    if (vio_scan_reuse_ && match.mode == "interpolated_pose") {
      std::vector<double> times;
      std::vector<Eigen::Isometry3d> poses;
      std::vector<bool> used;
      times.reserve(frames_.size());
      poses.reserve(frames_.size());
      used.reserve(frames_.size());
      for (const auto& f : frames_) {
        times.push_back(f.msg.image_time);
        poses.push_back(f.T_wi);
        const uint64_t seq = f.msg.sequence;
        used.push_back(reused_scan_sequences_.find(seq) !=
                       reused_scan_sequences_.end());
      }
      const auto reuse = selectVioReuseCandidate(
          times, poses, image_time, used, T_wi, vio_reuse_limits_);
      if (reuse.valid) {
        // Copy under the same lock and identify the scan by sequence. History
        // trimming may invalidate numeric indices after lookup() returns.
        left = frames_[reuse.index];
        match.scan_index = reuse.index;
        match.scan_sequence = left.msg.sequence;
        match.scan_time = reuse.scan_time;
        match.image_dt = reuse.image_dt;
        match.reuse_dp = reuse.translation_m;
        match.reuse_dr = reuse.rotation_rad;
        match.reason = "interpolated_pose+bounded_scan_reuse";
        match.mode = "reused_scan";
        match.status = fast_livo_split::PoseLookupStatus::kOk;
      } else {
        match.status = fast_livo_split::PoseLookupStatus::kGapTooLarge;
        match.mode = "reject";
        match.reason = reuse.reason;
      }
    }
    return match;
  }

  std::vector<pointWithVar> makePoints(const Msg& msg,
                                       const Eigen::Isometry3d& T_wi_image,
                                       const Eigen::Isometry3d& T_msg_wl,
                                       const Eigen::Isometry3d& T_wi_scan) {
    std::vector<pointWithVar> points;
    points.reserve(msg.points.size());
    const Eigen::Isometry3d T_wi_geometry = fast_livo_split::vioPointGeometryPose(
        T_wi_image, T_wi_scan, preserve_scan_geometry_);
    const Eigen::Matrix3d R_wl = T_wi_geometry.linear() * T_il_.linear();
    const Eigen::Vector3d t_wl = T_wi_geometry * T_il_.translation();
    const Eigen::Matrix3d R_body_world = R_wl.transpose();
    const Eigen::Matrix3d R_normal_delta =
        R_wl * T_msg_wl.linear().transpose();
    const auto& P = mapper_->_state.cov;
    const Eigen::Matrix3d P_rot = P.topLeftCorner<3, 3>();
    const Eigen::Matrix3d P_pos = P.block<3, 3>(3, 3);
    const Eigen::Matrix3d P_rp = P.block<3, 3>(0, 3);
    size_t finite_count = 0;
    size_t normal_count = 0;
    size_t covariance_count = 0;
    for (const auto& in : msg.points) {
      pointWithVar pv;
      pv.point_b = {in.point_b.x, in.point_b.y, in.point_b.z};
      if (!pv.point_b.allFinite() || pv.point_b.norm() < 1e-6) {
        // Older messages may only fill point_w. Retain their world position.
        pv.point_w = {in.point_w.x, in.point_w.y, in.point_w.z};
        if (!pv.point_w.allFinite()) continue;
        pv.point_b = R_wl.transpose() * (pv.point_w - t_wl);
      }
      const Eigen::Vector3d source_normal(in.normal.x, in.normal.y, in.normal.z);
      const bool has_source_normal = in.has_normal && source_normal.allFinite() &&
                                     source_normal.norm() > 1e-9;

      Eigen::Matrix3d body_var = Eigen::Matrix3d::Identity() * 0.01;
      bool has_body_var = false;
      if (in.has_body_covariance && in.body_covariance.size() == 9) {
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c)
            body_var(r, c) = in.body_covariance[r * 3 + c];
        has_body_var = body_var.allFinite();
      }
      if (!has_body_var && use_fl2_point_covariance_) {
        calcBodyCov(pv.point_b,
                    static_cast<float>(mapper_->voxelmap_manager->config_setting_.dept_err_),
                    static_cast<float>(mapper_->voxelmap_manager->config_setting_.beam_err_),
                    body_var);
        has_body_var = body_var.allFinite();
      }
      if (!has_body_var && in.has_covariance && in.covariance.size() == 9) {
        Eigen::Matrix3d world_var;
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c)
            world_var(r, c) = in.covariance[r * 3 + c];
        body_var = R_body_world * world_var * R_body_world.transpose();
        has_body_var = body_var.allFinite();
      }
      if (!has_body_var) body_var = Eigen::Matrix3d::Identity() * 0.01;
      const auto geometry = fast_livo_split::vioScanGeometry(
          pv.point_b, source_normal, has_source_normal, body_var,
          T_wi_image, T_msg_wl, T_wi_scan, T_il_, preserve_scan_geometry_);
      pv.point_w = geometry.point_w;
      pv.point_i = geometry.point_i;
      pv.point_crossmat = geometry.point_crossmat;
      pv.normal = geometry.normal_w;
      if (pv.normal.norm() > 1e-9) ++normal_count;
      // var_nostate is the rotated range/bearing measurement noise. var adds
      // the current IMU pose uncertainty using FL2's point_i Jacobian.
      pv.body_var = body_var;
      pv.var_nostate = geometry.var_nostate;
      // worldPointCovariance applies the IMU pose Jacobian to point_i, so its
      // measurement covariance must be expressed in the IMU frame first.
      const Eigen::Matrix3d& body_var_i = geometry.body_var_i;
      fast_livo_split::PoseCovariance6 pose_cov;
      pose_cov.rotation = P_rot;
      pose_cov.position = P_pos;
      pose_cov.rotation_position = P_rp;
      pv.var = fast_livo_split::worldPointCovariance(
          pv.point_i, T_wi_geometry.linear(), body_var_i, pose_cov,
          use_pose_cross_covariance_);
      if (!pv.var.allFinite() || !pv.var_nostate.allFinite()) {
        pv.var_nostate = Eigen::Matrix3d::Identity() * 0.01;
        pv.var = pv.var_nostate;
      } else {
        ++covariance_count;
      }
      ++finite_count;
      points.push_back(pv);
    }
    if (normal_source_ != "super" && points.size() >= pca_neighbors_) {
      // Estimate normals on exactly the same downsampled points and world
      // positions used above. Unlike force_world_pca_, this does not replace
      // the point set, depth covariance, or pose uncertainty.
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
      cloud->reserve(points.size());
      for (const auto& pv : points) {
        pcl::PointXYZI p;
        p.x = static_cast<float>(pv.point_w.x());
        p.y = static_cast<float>(pv.point_w.y());
        p.z = static_cast<float>(pv.point_w.z());
        p.intensity = 0.0f;
        cloud->push_back(p);
      }
      pcl::KdTreeFLANN<pcl::PointXYZI> kdtree;
      kdtree.setInputCloud(cloud);
      normal_count = 0;
      for (size_t i = 0; i < points.size(); ++i) {
        if (normal_source_ == "pca_missing" && points[i].normal.norm() > 1e-9) {
          ++normal_count;
          continue;
        }
        std::vector<int> indices;
        std::vector<float> distances;
        const int n = kdtree.nearestKSearch(
            cloud->points[i], static_cast<int>(pca_neighbors_), indices, distances);
        if (n < 6) {
          points[i].normal.setZero();
          continue;
        }
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (int k = 0; k < n; ++k) mean += points[indices[k]].point_w;
        mean /= n;
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (int k = 0; k < n; ++k) {
          const Eigen::Vector3d d = points[indices[k]].point_w - mean;
          cov += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov / n);
        const double l0 = es.eigenvalues()[0];
        const double l1 = es.eigenvalues()[1];
        if (es.info() != Eigen::Success || !(l0 >= 0.0) || l1 <= 1e-8 ||
            l0 > 0.25 * l1) {
          points[i].normal.setZero();
          continue;
        }
        points[i].normal = es.eigenvectors().col(0).normalized();
        ++normal_count;
      }
    }
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[proxy-vio-points] input=%zu valid=%zu normal=%zu "
                         "cov=%zu fl2_noise=%d normal_source=%s",
                         msg.points.size(), finite_count, normal_count,
                         covariance_count, use_fl2_point_covariance_ ? 1 : 0,
                         normal_source_.c_str());

    // External cloud proxy: estimate world normals by local PCA. This legacy
    // fallback is used only when the frame has no point array at all (old
    // bridges), not merely when some/all points lack a Super plane association.
    if ((msg.points.empty() || force_world_pca_) && msg.has_world_cloud) {
      if (force_world_pca_) points.clear();
      fast_livo_split::CloudI cloud;
      std::string error;
      if (fast_livo_split::fromCloudMsg(msg.world_cloud, cloud, &error)) {
        std::vector<Eigen::Vector3d> xyz;
        xyz.reserve(cloud.size());
        fast_livo_split::CloudI::Ptr valid(new fast_livo_split::CloudI);
        for (const auto& p : cloud.points) {
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
          valid->push_back(p);
          xyz.emplace_back(p.x, p.y, p.z);
        }
        if (valid->size() >= 20) {
          pcl::KdTreeFLANN<pcl::PointXYZI> kdtree;
          kdtree.setInputCloud(valid);
          points.reserve(xyz.size());
          for (size_t i = 0; i < xyz.size(); ++i) {
            std::vector<int> idx(12);
            std::vector<float> dist2(12);
            const int n = kdtree.nearestKSearch(valid->points[i], 12, idx, dist2);
            if (n < 6) continue;
            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (int k = 0; k < n; ++k) mean += xyz[idx[k]];
            mean /= n;
            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (int k = 0; k < n; ++k) {
              const Eigen::Vector3d d = xyz[idx[k]] - mean;
              cov += d * d.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov / n);
            if (es.info() != Eigen::Success) continue;
            const double l0 = es.eigenvalues()[0];
            const double l1 = es.eigenvalues()[1];
            if (!(l0 >= 0.0) || l1 <= 1e-8 || l0 > 0.25 * l1) continue;
            pointWithVar pv;
            pv.point_w = xyz[i];
            pv.point_i = T_wi_geometry.inverse() * pv.point_w;
            pv.point_b = T_il_.inverse() * pv.point_i;
            pv.point_crossmat << SKEW_SYM_MATRX(pv.point_i);
            pv.normal = R_normal_delta * es.eigenvectors().col(0).normalized();
            pv.var = Eigen::Matrix3d::Identity() * 0.01;
            pv.var_nostate = pv.var;
            pv.body_var = Eigen::Matrix3d::Identity() * 0.01;
            points.push_back(pv);
          }
        }
      } else {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[proxy-vio] world cloud decode failed: %s",
                             error.c_str());
      }
    }
    (void)T_wi_image;
    return points;
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[proxy-vio] image received: stamp=%.6f",
                         fast_livo_split::secondsFromStamp(msg->header.stamp));
    std::lock_guard<std::mutex> image_lock(image_mutex_);
    if (images_.size() >= 100) {
      images_.pop_front();
      ++images_dropped_;
    }
    images_.push_back(msg);
  }

  void processImages() {
    sensor_msgs::msg::Image::ConstSharedPtr msg;
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (images_.empty()) return;
      msg = images_.front();
    }

    const double raw_stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
    const double image_time = raw_stamp + mapper_->img_time_offset;
    // Forward the corrected cut time before waiting for a pose. LIO uses the
    // same LIVO scheduling as the original monolith without subscribing to a
    // second full-resolution image stream.
    if (publish_image_time_ && raw_stamp != last_forwarded_raw_stamp_) {
      std_msgs::msg::Float64 time_msg;
      time_msg.data = image_time;
      image_time_pub_->publish(time_msg);
      last_forwarded_raw_stamp_ = raw_stamp;
    }
    FrameData left, right;
    Eigen::Isometry3d T_wi;
    auto match = lookup(image_time, left, right, T_wi);
    if (match.status == fast_livo_split::PoseLookupStatus::kOk &&
        left.msg.sequence != 0) {
      const auto& scan = left.msg;
      // Fill identity from the donor snapshot, not a numeric history index
      // that could be invalidated by trimming after lookup() returns.
      match.scan_sequence = scan.sequence;
      match.scan_time = fast_livo_split::frameImageCutTime(scan);
      match.scan_pose_time = scan.pose_time;
      match.scan_has_extrinsic_il = scan.state.has_extrinsic_il;
      match.T_wi_scan_t = fast_livo_split::frameImuPose(scan).translation();
    }
    match.T_wi_image_t = T_wi.translation();
    traceMatch(image_time, raw_stamp, match);
    const auto lookup_status = match.status;
    if (lookup_status != fast_livo_split::PoseLookupStatus::kOk) {
      bool future = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!frames_.empty()) {
          const auto& latest = frames_.back().msg;
          const double latest_time = latest.source == "fl2"
                                         ? fast_livo_split::frameImageCutTime(latest)
                                         : fast_livo_split::framePoseTime(latest);
          future = image_time > latest_time + 1e-6;
        }
      }
      if (future) return;  // Keep the image at queue front; LIO may catch up.
      if (lookup_status == fast_livo_split::PoseLookupStatus::kOutOfRange) {
        ++out_of_range_;
        // After a VIO outage, queued images are older than the frame history.
        // They must be dropped, never paired with a latest frame by clamping.
        if (!outage_active_) {
          outage_active_ = true;
          RCLCPP_WARN(node_->get_logger(),
                      "[proxy-vio] image older than LIO history; entering stale-frame rejection");
        }
      } else if (lookup_status == fast_livo_split::PoseLookupStatus::kGapTooLarge) {
        ++gap_rejected_;
      }
      ++no_pose_;
      double t_front = 0, t_back = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!frames_.empty()) {
          t_front = frames_.front().msg.image_time;
          t_back = frames_.back().msg.image_time;
        }
      }
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                           "[proxy-vio] no matching LIO pose: reason=%s img=%.6f range=[%.6f, %.6f] raw=%.6f offset=%.6f",
                           fast_livo_split::toString(lookup_status),
                           image_time, t_front, t_back,
                           raw_stamp, mapper_->img_time_offset);
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
      return;
    }

    cv::Mat img;
    try {
      img = cv_bridge::toCvCopy(msg, "bgr8")->image;
    } catch (const std::exception& e) {
      ++bad_images_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[proxy-vio] image conversion failed: %s", e.what());
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
      return;
    }

    // 外部插值状态只作为 VIO 的线性化起点；视觉更新仍由 VIOManager 完成。
    mapper_->_state.rot_end = T_wi.linear();
    mapper_->_state.pos_end = T_wi.translation();
    const bool is_fl2_state = left.msg.source == "fl2" &&
                              left.msg.state.state_kind == "fl2-19";
    const bool verified_external_kind =
        left.msg.state.state_kind == "superlio-19";
    const bool copy_full_state =
        is_fl2_state ||
        (allow_external_full_state_ &&
         (left.msg.state.state_kind == "fl2-19" || verified_external_kind));
    if (!is_fl2_state && !copy_full_state) {
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
                           "[proxy-vio] external state_kind=%s: pose and the "
                           "verified 6x6 pose covariance are used when available; "
                           "velocity/bias/gravity are not copied",
                           left.msg.state.state_kind.c_str());
    }
    if (left.msg.state.has_extrinsic_il && left.msg.state.extrinsic_il.size() == 16) {
      Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          T_il.matrix()(r, c) = left.msg.state.extrinsic_il[r * 4 + c];
      if (!T_il.matrix().allFinite()) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[proxy-vio] ignoring non-finite extrinsic_il");
      } else {
        T_il_ = T_il;
        // VIOManager caches Rli/Pli and Rci/Pci in initializeVIO(). Updating
        // only the local T_il_ leaves projection at the old calibration.
        M3D R_il = M3D::Identity();
        V3D t_il = V3D::Zero();
        for (int r = 0; r < 3; ++r) {
          t_il[r] = T_il_(r, 3);
          for (int c = 0; c < 3; ++c) R_il(r, c) = T_il_(r, c);
        }
        mapper_->vio_manager->setImuToLidarExtrinsic(t_il, R_il);
        mapper_->vio_manager->Rci = mapper_->vio_manager->Rcl * mapper_->vio_manager->Rli;
        mapper_->vio_manager->Pci =
            mapper_->vio_manager->Rcl * mapper_->vio_manager->Pli + mapper_->vio_manager->Pcl;
        const V3D Pic = -mapper_->vio_manager->Rci.transpose() * mapper_->vio_manager->Pci;
        M3D Pic_hat;
        Pic_hat << 0.0, -Pic.z(), Pic.y(),
                   Pic.z(), 0.0, -Pic.x(),
                   -Pic.y(), Pic.x(), 0.0;
        mapper_->vio_manager->Jdphi_dR = mapper_->vio_manager->Rci;
        mapper_->vio_manager->Jdp_dR = -mapper_->vio_manager->Rci * Pic_hat;
      }
    }
    if (copy_full_state &&
        left.msg.state.has_full_state &&
        left.msg.state.bias_gyro.size() == 3 &&
        left.msg.state.bias_accel.size() == 3 &&
        left.msg.state.gravity_world.size() == 3) {
      const auto& s = left.msg.state;
      mapper_->_state.vel_end = Eigen::Vector3d(s.odom.twist.twist.linear.x,
                                                s.odom.twist.twist.linear.y,
                                                s.odom.twist.twist.linear.z);
      mapper_->_state.bias_g = Eigen::Vector3d(s.bias_gyro[0], s.bias_gyro[1], s.bias_gyro[2]);
      mapper_->_state.bias_a = Eigen::Vector3d(s.bias_accel[0], s.bias_accel[1], s.bias_accel[2]);
      mapper_->_state.gravity = Eigen::Vector3d(s.gravity_world[0], s.gravity_world[1], s.gravity_world[2]);
      // FL2's IMU propagation also updates the exposure state. Preserve the
      // proxy's own exposure estimate for non-FL2 sources instead of treating
      // an unverified/zero Super value as a valid measurement.
      if (std::isfinite(s.inv_expo_time) && s.inv_expo_time > 0.0) {
        mapper_->_state.inv_expo_time = s.inv_expo_time;
      }
    }
    bool covariance_copied = false;
    std::string covariance_source = "default_diag";
    const auto& raw_cov = left.msg.state.covariance;
    const uint32_t cov_dim = left.msg.state.covariance_dim;
    if (!use_external_covariance_) {
      covariance_source = "disabled_keep_vio";
    } else if (cov_dim == 0 || raw_cov.empty()) {
      covariance_source = "missing_keep_vio";
    } else if (left.msg.state.state_kind == "fl2-19" && cov_dim == 19 &&
               raw_cov.size() == 19 * 19) {
      Eigen::Matrix<double, 19, 19> P_fl2;
      for (int r = 0; r < 19; ++r)
        for (int c = 0; c < 19; ++c) P_fl2(r, c) = raw_cov[r * 19 + c];
      if (P_fl2.allFinite()) {
        mapper_->_state.cov = P_fl2;
        covariance_copied = true;
        covariance_source = "fl2_19x19";
      } else {
        covariance_source = "nonfinite_fl2_keep_vio";
      }
    } else if ((left.msg.state.state_kind == "superlio-18" ||
                left.msg.state.state_kind == "superlio-19") &&
               (cov_dim == 6 || cov_dim == 18) &&
               raw_cov.size() == static_cast<size_t>(cov_dim * cov_dim)) {
      // The Super covariance is only used for its lidar pose block. Transform
      // T_wl to T_wi=T_wl*T_il^-1 with the adjoint SE(3) Jacobian. Do not
      // reinterpret velocity/bias/gravity or reset FL2's other state blocks.
      const int stride = static_cast<int>(cov_dim);
      Eigen::Matrix<double, 6, 6> P_l;
      for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c) P_l(r, c) = raw_cov[r * stride + c];
      double min_eig_l = 0.0;
      if (!fast_livo_split::validPoseCovariance6(P_l, &min_eig_l)) {
        covariance_source = "invalid_super_pose_keep_vio";
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "[proxy-vio] rejected Super pose covariance: min_eig=%g", min_eig_l);
      } else {
        const Eigen::Matrix<double, 6, 6> A =
            fast_livo_split::lidarImuPoseCovarianceJacobian(T_wi, T_il_);
        const Eigen::Matrix<double, 6, 6> P_i = A * P_l * A.transpose();
        double min_eig_i = 0.0;
        if (!fast_livo_split::validPoseCovariance6(P_i, &min_eig_i)) {
          covariance_source = "invalid_mapped_pose_keep_vio";
        } else {
          auto& P = mapper_->_state.cov;
          // Unknown pose <-> non-pose cross-covariances are zeroed, while the
          // VIO's own velocity/exposure/bias/gravity block is preserved.
          P.topRows<6>().middleCols<13>(6).setZero();
          P.middleRows<13>(6).leftCols<6>().setZero();
          P.topLeftCorner<6, 6>() = P_i;
          P = 0.5 * (P + P.transpose());
          if (P.allFinite()) {
            covariance_copied = true;
            covariance_source = cov_dim == 6 ? "superlio_6x6_mapped"
                                             : "superlio_18x18_pose_mapped";
          } else {
            covariance_source = "nonfinite_after_transform_keep_vio";
          }
        }
      }
    } else {
      covariance_source = "unsupported_layout_keep_vio";
    }
    if (!covariance_copied) {
      auto& P = mapper_->_state.cov;
      if (!P.allFinite()) {
        P = Eigen::Matrix<double, 19, 19>::Identity() * 0.01;
      } else {
        // The nominal pose was replaced by the external LIO anchor, so a stale
        // VIO pose covariance must not be reused. Restore the legacy 0.01 pose
        // prior and clear unknown pose/non-pose correlations; keep the VIO
        // non-pose block instead of resetting velocity/bias/gravity as well.
        P.topRows<6>().middleCols<13>(6).setZero();
        P.middleRows<13>(6).leftCols<6>().setZero();
        P.topLeftCorner<6, 6>() = Eigen::Matrix<double, 6, 6>::Identity() * 0.01;
        P = 0.5 * (P + P.transpose());
      }
      covariance_source += "_pose_diag";
    }
    ++covariance_source_counts_[covariance_source];
    RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "[proxy-vio] covariance source=%s dim=%u rot_diag=(%.3g,%.3g,%.3g) "
        "pos_diag=(%.3g,%.3g,%.3g)",
        covariance_source.c_str(), left.msg.state.covariance_dim,
        mapper_->_state.cov(0, 0), mapper_->_state.cov(1, 1),
        mapper_->_state.cov(2, 2), mapper_->_state.cov(3, 3),
        mapper_->_state.cov(4, 4), mapper_->_state.cov(5, 5));
    if (!first_pose_set_) {
      mapper_->_first_lidar_time = left.msg.scan_beg_time > 0.0
                                       ? left.msg.scan_beg_time
                                       : fast_livo_split::frameStamp(left.msg);
      first_pose_set_ = true;
    }
    // Original handleVIO runs after processImu() sets state_propagat=_state,
    // i.e. the LIO posterior is the linearization/prior anchor. Do not replace
    // it with the pre-update propagated pose; that would undo the LIO correction.
    mapper_->state_propagat = mapper_->_state;
    mapper_->vio_manager->state = &mapper_->_state;
    mapper_->vio_manager->state_propagat = &mapper_->state_propagat;

    // 与原 img_cbk 相同的 K/D 去畸变；map 只在首帧初始化一次。
    if (mapper_->undistort_en && mapper_->cam_dist_coeffs.size() >= 4) {
      static cv::Mat map1, map2;
      if (map1.empty()) {
        const auto& D = mapper_->cam_dist_coeffs;
        const vk::AbstractCamera* cam = mapper_->vio_manager->cam;
        const cv::Mat K = (cv::Mat_<double>(3, 3) << cam->fx(), 0, cam->cx(),
                           0, cam->fy(), cam->cy(), 0, 0, 1);
        const cv::Mat dist = (cv::Mat_<double>(1, 4) << D[0], D[1], D[2], D[3]);
        cv::initUndistortRectifyMap(K, dist, cv::Mat(), K,
                                    cv::Size(cam->width(), cam->height()),
                                    CV_16SC2, map1, map2);
      }
      cv::Mat undistorted;
      cv::remap(img, undistorted, map1, map2, cv::INTER_LINEAR);
      img = std::move(undistorted);
    }

    const Msg* point_msg = &left.msg;
    Eigen::Isometry3d T_msg_wl = T_wi;
    if (point_msg->state.has_extrinsic_il) {
      T_msg_wl = fast_livo_split::fromMsg(point_msg->state.lidar_pose);
    } else {
      T_msg_wl = fast_livo_split::imuPoseToLidar(
          fast_livo_split::fromMsg(point_msg->state.odom.pose.pose), T_il_);
    }
    if (!T_msg_wl.matrix().allFinite()) T_msg_wl = T_wi * T_il_;
    const Eigen::Isometry3d T_wi_scan = fast_livo_split::frameImuPose(*point_msg);
    auto points = makePoints(*point_msg, T_wi, T_msg_wl, T_wi_scan);
    if (points.size() <= 10) {
      ++no_points_;
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
      return;
    }
    if (match.mode == "reused_scan") {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        reused_scan_sequences_.insert(match.scan_sequence);
      }
      std::lock_guard<std::mutex> trace_lock(match_trace_mutex_);
      ++reused_scans_;
    }

    static const std::unordered_map<VOXEL_LOCATION, VoxelOctoTree*> kNoPlanes;
    const auto* plane_map = &kNoPlanes;
    if (enable_plane_map_) {
      auto& voxels = mapper_->voxelmap_manager->voxel_map_;
      mapper_->voxelmap_manager->UpdateVoxelMap(points);
      plane_map = &voxels;
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[proxy-vio-planes] voxels=%zu points=%zu",
                           voxels.size(), points.size());
    }
    const double relative_time = image_time - mapper_->_first_lidar_time;
    Eigen::Isometry3d T_ref = Eigen::Isometry3d::Identity();
    T_ref.linear() = T_wi.linear();
    T_ref.translation() = T_wi.translation();
    if (!vio_pose_update_en_) {
      mapper_->_state.rot_end = T_wi.linear();
      mapper_->_state.pos_end = T_wi.translation();
      mapper_->state_propagat = mapper_->_state;
    }
    mapper_->vio_manager->processFrame(img, points, *plane_map, relative_time);
    if (!vio_pose_update_en_) {
      // Some VIO branches update pose even with zero iterations. The disabled
      // mode is a controlled LIO-prior baseline, so restore the exact anchor.
      mapper_->_state.rot_end = T_wi.linear();
      mapper_->_state.pos_end = T_wi.translation();
    }
    Eigen::Isometry3d T_vio = Eigen::Isometry3d::Identity();
    T_vio.linear() = mapper_->_state.rot_end;
    T_vio.translation() = mapper_->_state.pos_end;
    if (rgb_map_) {
      const FrameData* scan = &left;
      double scan_dt = std::abs(
          fast_livo_split::frameImageCutTime(left.msg) - image_time);
      const double right_dt = std::abs(
          fast_livo_split::frameImageCutTime(right.msg) - image_time);
      if (right_dt < scan_dt) {
        scan = &right;
        scan_dt = right_dt;
      }
      if (scan_dt <= 0.05) {
        // processFrame() converts its in-place input to grayscale. FL2 keeps
        // the pre-conversion BGR image in img_rgb; use it for projection.
        const Eigen::Isometry3d T_scan_lio =
            fast_livo_split::frameImuPose(scan->msg);
        // Native FL2 keeps pcl_w_wait_pub in the LIO world frame; VIO changes
        // the camera pose used for projection/color, not the geometry of every
        // accumulated scan. Applying the image-time VIO delta to a whole scan
        // creates moving double surfaces as that delta changes. `vio` remains
        // available only as an experimental reprojection mode.
        const Eigen::Isometry3d T_scan_out =
            rgb_geometry_pose_ == "vio"
                ? T_vio * T_ref.inverse() * T_scan_lio
                : T_scan_lio;
        accumulateRgb(scan->msg, T_scan_out, mapper_->vio_manager->img_rgb);
      } else {
        ++rgb_scan_miss_;
      }
    }
    const Eigen::Isometry3d T_correction = T_vio * T_ref.inverse();
    const double dr = Eigen::AngleAxisd(T_correction.linear()).angle();
    const double dp = T_correction.translation().norm();
    if (vio_pose_update_en_ && T_correction.matrix().allFinite() &&
        mapper_->vio_manager->total_points > 0) {
      fast_livo_split_msgs::msg::VisualFactor factor;
      factor.schema_version = factor.SCHEMA_VERSION;
      factor.sequence = ++pose_factor_sequence_;
      factor.source = "fl2-vio-pose";
      factor.stamp = image_time;
      factor.image_capture_time = image_time;
      factor.host_pose_time = fast_livo_split::framePoseTime(left.msg);
      factor.lio_sequence = left.msg.sequence;
      factor.update_level = "proxy-photo19d";
      factor.depth_source = "lio_map";
      factor.kind = factor.KIND_POSE_6D;
      factor.body_frame = "imu";
      factor.pose_wb = fast_livo_split::toMsg(T_correction);
      factor.factor_convention = "T_target=T_delta*T_current";
      factor.max_age_s = max_gap_;
      factor.quality = 1.0;
      const double sr2 = std::max(1e-12, sigma_rot_ * sigma_rot_);
      const double sp2 = std::max(1e-12, sigma_pos_ * sigma_pos_);
      for (int i = 0; i < 6; ++i)
        factor.h[i * 6 + i] = 1.0 / (i < 3 ? sr2 : sp2);
      pose_factor_pub_->publish(factor);
    }
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                         "[proxy-vio] update dr=%.5f rad dp=%.4f m points=%d",
                         dr, dp, mapper_->vio_manager->total_points);
    mapper_->euler_cur = RotMtoEuler(mapper_->_state.rot_end);
    mapper_->geoQuat = tf::createQuaternionMsgFromRollPitchYaw(
        mapper_->euler_cur(0), mapper_->euler_cur(1), mapper_->euler_cur(2));
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = fast_livo_split::stampSeconds(image_time);
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = "imu";
    odom.pose.pose.position.x = mapper_->_state.pos_end.x();
    odom.pose.pose.position.y = mapper_->_state.pos_end.y();
    odom.pose.pose.position.z = mapper_->_state.pos_end.z();
    odom.pose.pose.orientation.w = mapper_->geoQuat.w;
    odom.pose.pose.orientation.x = mapper_->geoQuat.x;
    odom.pose.pose.orientation.y = mapper_->geoQuat.y;
    odom.pose.pose.orientation.z = mapper_->geoQuat.z;
    // Do not publish on FL2's /aft_mapped_to_init: fl2_lio_node also uses it,
    // which would mix raw LIO and proxy-VIO trajectories in one recording.
    visual_odom_pub_->publish(odom);
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      if (!images_.empty()) images_.pop_front();
    }
    ++processed_images_;
    if (outage_active_) {
      outage_active_ = false;
      RCLCPP_INFO(node_->get_logger(),
                  "[proxy-vio] recovered: fresh image processed at %.6f", image_time);
    }
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[proxy-vio] processed=%lu no_pose=%lu out_of_range=%lu "
                         "gap=%lu no_points=%lu bad_image=%lu dropped=%lu "
                         "cleared=%lu reused=%lu points=%zu",
                         static_cast<unsigned long>(processed_images_),
                         static_cast<unsigned long>(no_pose_),
                         static_cast<unsigned long>(out_of_range_),
                         static_cast<unsigned long>(gap_rejected_),
                         static_cast<unsigned long>(no_points_),
                         static_cast<unsigned long>(bad_images_),
                         static_cast<unsigned long>(images_dropped_),
                         static_cast<unsigned long>(history_cleared_),
                         static_cast<unsigned long>(reused_scans_), points.size());
  }

  void accumulateRgb(const Msg& msg, const Eigen::Isometry3d& T_wi_vio,
                     const cv::Mat& img) {
    if (!rgb_map_ || img.empty()) return;
    try {
      const auto* cam = mapper_->vio_manager->cam;
      const Eigen::Matrix3d R_ci = mapper_->vio_manager->Rci;
      const Eigen::Vector3d P_ci = mapper_->vio_manager->Pci;
      rgb_map_->setCamera(cam->fx(), cam->fy(), cam->cx(), cam->cy(),
                          R_ci, P_ci, img.cols, img.rows);
      // processFrame() stores img_rgb before its in-place grayscale conversion.
      // When undistortion is enabled, img_rgb is the rectified image and its
      // pixels already follow the pinhole model; otherwise sample with D.
      std::vector<double> raw_distortion = mapper_->cam_dist_coeffs;
      if (raw_distortion.size() < 4) {
        raw_distortion = {
            paramIfDeclared(*node_, "cam_d0", 0.0),
            paramIfDeclared(*node_, "cam_d1", 0.0),
            paramIfDeclared(*node_, "cam_d2", 0.0),
            paramIfDeclared(*node_, "cam_d3", 0.0)};
      }
      rgb_map_->setDistortion(mapper_->undistort_en ? std::vector<double>{}
                                                    : raw_distortion);
      std::vector<Eigen::Vector3d> p_world, p_lidar;
      std::vector<bool> has_lidar;
      fast_livo_split::CloudI dense_body;
      const bool dense_ready = sub_dense_ &&
          rgb_dense_cache_.takeNearest(
              fast_livo_split::framePoseTime(msg), rgb_dense_tol_, dense_body);
      if (dense_ready && !dense_body.empty()) {
        p_world.reserve(dense_body.size());
        p_lidar.reserve(dense_body.size());
        has_lidar.reserve(dense_body.size());
        for (const auto& p : dense_body.points) {
          p_world.emplace_back(p.x, p.y, p.z);
          p_lidar.emplace_back(p.x, p.y, p.z);
          has_lidar.push_back(true);
        }
        ++rgb_dense_used_;
      } else if (sub_dense_) {
        ++rgb_dense_fallback_;
      }
      if (p_lidar.empty()) {
        p_world.reserve(msg.points.size());
        p_lidar.reserve(msg.points.size());
        has_lidar.reserve(msg.points.size());
        for (const auto& p : msg.points) {
          p_world.emplace_back(p.point_w.x, p.point_w.y, p.point_w.z);
          const bool has_b = p.point_b.x != 0.0 || p.point_b.y != 0.0 ||
                             p.point_b.z != 0.0;
          p_lidar.emplace_back(p.point_b.x, p.point_b.y, p.point_b.z);
          has_lidar.push_back(has_b);
        }
      }
      // Super bridge sends the dense scan as world_cloud. Its world frame is
      // the same LIO world as this message's state, so recover lidar points
      // with the pose carried by THIS scan, not the image interpolation pose.
      if (p_lidar.empty() && p_world.empty() && msg.has_world_cloud) {
        fast_livo_split::CloudI cloud;
        std::string decode_error;
        if (fast_livo_split::fromCloudMsg(msg.world_cloud, cloud, &decode_error)) {
          const Eigen::Isometry3d T_iw_scan =
              fast_livo_split::frameImuPose(msg).inverse();
          const Eigen::Isometry3d T_li = T_il_.inverse();
          p_world.reserve(cloud.size());
          p_lidar.reserve(cloud.size());
          has_lidar.reserve(cloud.size());
          for (const auto& p : cloud.points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const Eigen::Vector3d pw(p.x, p.y, p.z);
            const Eigen::Vector3d pl = T_li * T_iw_scan * pw;
            p_world.push_back(pw);
            p_lidar.push_back(pl);
            has_lidar.push_back(true);
          }
        } else {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                               "[rgb-map] cloud decode failed: %s", decode_error.c_str());
        }
      }
      const size_t colored = rgb_map_->addFrame(
          p_world, p_lidar, has_lidar, fast_livo_split::frameImuPose(msg),
          T_wi_vio, T_il_, img);
      ++rgb_frames_;
      rgb_projected_ += colored;
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[rgb-map] frames=%lu projected=%lu voxels=%zu "
                           "dense_used=%lu dense_fallback=%lu",
                           static_cast<unsigned long>(rgb_frames_),
                           static_cast<unsigned long>(rgb_projected_),
                           rgb_map_->size(),
                           static_cast<unsigned long>(rgb_dense_used_),
                           static_cast<unsigned long>(rgb_dense_fallback_));
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[rgb-map] accumulation failed: %s", e.what());
    }
  }

  void saveRgbPcd() {
    if (!rgb_map_ || rgb_pcd_path_.empty() || rgb_saved_) return;
    rgb_saved_ = true;
    try {
      const std::filesystem::path path(rgb_pcd_path_);
      if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
      auto cloud = rgb_map_->cloud();
      if (!cloud || cloud->empty()) {
        RCLCPP_WARN(node_->get_logger(), "[rgb-map] no valid colored points; not saving %s",
                    rgb_pcd_path_.c_str());
        return;
      }
      if (pcl::io::savePCDFileBinary(rgb_pcd_path_, *cloud) != 0) {
        RCLCPP_ERROR(node_->get_logger(), "[rgb-map] failed to write %s",
                     rgb_pcd_path_.c_str());
        return;
      }
      RCLCPP_INFO(node_->get_logger(),
                  "[rgb-map] saved %s points=%zu frames=%lu projected=%lu geometry_pose=%s voxel=%.4f",
                  rgb_pcd_path_.c_str(), cloud->size(),
                  static_cast<unsigned long>(rgb_frames_),
                  static_cast<unsigned long>(rgb_projected_),
                  rgb_geometry_pose_.c_str(), rgb_voxel_size_);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node_->get_logger(), "[rgb-map] save exception: %s", e.what());
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<LIVMapper> mapper_;
  bool native_parity_{false};
  VIOManager *vio_{nullptr};
  rclcpp::Service<ParitySrv>::SharedPtr parity_service_;
  uint64_t expected_parity_sequence_{0};
  bool parity_process_failed_{false};
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> parity_voxels_;
  std::string topic_;
  double max_gap_{0.25};
  bool vio_pose_interpolation_{true};
  bool vio_scan_reuse_{true};
  fast_livo_split::VioReuseLimits vio_reuse_limits_;
  std::ofstream vio_match_trace_;
  std::string vio_match_trace_path_;
  std::mutex match_trace_mutex_;
  std::unordered_map<std::string, uint64_t> match_mode_counts_;
  std::unordered_set<uint64_t> reused_scan_sequences_;
  uint64_t reused_scans_{0};
  bool allow_external_full_state_{false};
  bool use_external_covariance_{true};
  bool use_fl2_point_covariance_{true};
  bool use_pose_cross_covariance_{true};
  bool preserve_scan_geometry_{true};
  bool enable_plane_map_{false};
  bool force_world_pca_{false};
  std::string normal_source_{"super"};
  size_t pca_neighbors_{12};
  bool vio_pose_update_en_{true};
  std::unordered_map<std::string, uint64_t> covariance_source_counts_;
  size_t max_frames_{200};
  Eigen::Isometry3d T_il_{Eigen::Isometry3d::Identity()};
  rclcpp::Subscription<Msg>::SharedPtr sub_frame_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_dense_;
  fast_livo_split::DenseBodyCloudCache rgb_dense_cache_;
  double rgb_dense_tol_{0.02};
  uint64_t rgb_dense_used_{0}, rgb_dense_fallback_{0};
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr image_time_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr visual_odom_pub_;
  rclcpp::Publisher<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr pose_factor_pub_;
  double sigma_rot_{0.02}, sigma_pos_{0.10};
  std::string pcd_output_path_;
  size_t pcd_min_observations_{1};
  std::string rgb_pcd_path_;
  std::string rgb_geometry_pose_{"lio"};
  double rgb_voxel_size_{0.0};
  std::unique_ptr<fast_livo_split::RgbMapAccumulator> rgb_map_;
  uint64_t rgb_frames_{0}, rgb_projected_{0}, rgb_scan_miss_{0};
  bool rgb_saved_{false};
  uint64_t pose_factor_sequence_{0};
  std::mutex mutex_, image_mutex_;
  std::deque<FrameData> frames_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> images_;
  uint64_t received_frames_{0}, missing_sequences_{0}, last_received_sequence_{0},
      invalid_frames_{0}, out_of_order_{0},
      out_of_range_{0}, gap_rejected_{0}, no_pose_{0}, no_points_{0},
      bad_images_{0}, processed_images_{0}, images_dropped_{0}, history_cleared_{0};
  bool first_pose_set_{false};
  bool outage_active_{false};
  bool publish_image_time_{false};
  double last_forwarded_raw_stamp_{std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto aux = std::make_shared<rclcpp::Node>("fl2_vio_aux");
  image_transport::ImageTransport it(aux);
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args"});
  // Reuse all process parameter overrides (including camera YAML) for the
  // internally created laserMapping node, without requiring DDS blackboard.
  options.parameter_overrides(aux->get_node_options().parameter_overrides());
  auto mapper = std::make_shared<LIVMapper>(aux, "laserMapping", options);
  mapper->initializePublishers(aux, it);
  // LIVMapper creates its own parameter node internally, while
  // initializePublishers() is called with aux. Use the same aux node for
  // Proxy subscriptions/parameters; mapper_->node remains the FL2 internal
  // node used by readParameters() and VIO initialization.
  ProxyVioNode app(aux, mapper);
  app.spin(aux);
  app.finish();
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
