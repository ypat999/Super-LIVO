// Independent C VIO -> host-ray VisualFactor exporter.
// Uses C's public VisualCPipeline::setFactorCallback; no C source changes and no
// Super-LIO dependency inside C. The host pose history is supplied by LioFrame.

#ifdef VFA_HAS_C

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <functional>
#include <string>
#include <unordered_map>

#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_livo_split/depth_service.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"
#include "visual_factor_adapters/adapters.hpp"
#include "visual_factor_adapters/snapshot_retry.hpp"
#include "lio_frame_input.hpp"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

class RosParams : public superlivo_c::ParamSource {
 public:
  RosParams(rclcpp::Node& node, superlivo_common::CalibrationData calib)
      : node_(node), calib_(std::move(calib)) {}
  bool getBool(const std::string& n, bool d) override {
    return param<bool>(node_, "super_livo_visual." + n, d);
  }
  int getInt(const std::string& n, int d) override {
    if (calib_.has_intrinsics && n == "cam_width" && calib_.width > 0) return calib_.width;
    if (calib_.has_intrinsics && n == "cam_height" && calib_.height > 0) return calib_.height;
    return param<int>(node_, "super_livo_visual." + n, d);
  }
  double getDouble(const std::string& n, double d) override {
    if (calib_.has_intrinsics && n == "cam_fx") return calib_.fx;
    if (calib_.has_intrinsics && n == "cam_fy") return calib_.fy;
    if (calib_.has_intrinsics && n == "cam_cx") return calib_.cx;
    if (calib_.has_intrinsics && n == "cam_cy") return calib_.cy;
    return param<double>(node_, "super_livo_visual." + n, d);
  }
  std::string getString(const std::string& n, const std::string& d) override {
    return param<std::string>(node_, "super_livo_visual." + n, d);
  }
  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    if (derived_T_ic_ && n == "calib.T_imu_cam") {
      std::vector<double> values(16, 0.0);
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          values[r * 4 + c] = (*derived_T_ic_)(r, c);
      return values;
    }
    if (calib_.has_intrinsics && n == "cam_d" && !calib_.distortion.empty())
      return calib_.distortion;
    return param<std::vector<double>>(node_, "super_livo_visual." + n, d);
  }

  void setDerivedExtrinsic(const Eigen::Isometry3d& T_ic) {
    derived_T_ic_ = T_ic.matrix();
  }

 private:
  rclcpp::Node& node_;
  superlivo_common::CalibrationData calib_;
  std::optional<Eigen::Matrix4d> derived_T_ic_;
};

struct ScanFrame {
  ScanFrame() = default;
  ScanFrame(double stamp_in, double image_time_in,
            std::vector<Eigen::Vector3d>&& points_in)
      : stamp(stamp_in), image_time(image_time_in),
        points(std::move(points_in)) {}

  double stamp{0.0};
  double image_time{0.0};
  std::vector<Eigen::Vector3d> points;
};

using ScanFramePtr = std::shared_ptr<const ScanFrame>;

struct PendingMetricImage {
  double stamp{0.0};
  double enqueue_wall_s{0.0};
  cv::Mat image;
  sensor_msgs::msg::Image::ConstSharedPtr original;
  cv_bridge::CvImageConstPtr converted;
};

class CExporter {
 public:
  explicit CExporter(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    superlivo_common::CalibrationData calib;
    const std::string intrinsic = param<std::string>(
        *node_, "calib.camera_intrinsic_yaml", "");
    const std::string fast_calib = param<std::string>(
        *node_, "calib.fast_calib_result", "");
    std::string calib_err;
    if (!intrinsic.empty()) {
      superlivo_common::loadCameraIntrinsic(intrinsic, calib, calib_err);
    }
    if (!fast_calib.empty()) {
      superlivo_common::CalibrationData fast;
      if (superlivo_common::loadFastCalib(fast_calib, fast, calib_err)) {
        if (!calib.has_intrinsics && fast.has_intrinsics) {
          calib.has_intrinsics = true;
          calib.fx = fast.fx; calib.fy = fast.fy;
          calib.cx = fast.cx; calib.cy = fast.cy;
          calib.distortion = fast.distortion;
          calib.width = fast.width; calib.height = fast.height;
        }
        calib.has_extrinsics = fast.has_extrinsics;
        calib.Rcl = fast.Rcl; calib.Pcl = fast.Pcl;
      } else {
        RCLCPP_WARN(node_->get_logger(), "C fast calibration: %s", calib_err.c_str());
      }
    }
    const double scale = param<double>(*node_, "super_livo_visual.scale", 0.5);
    if (calib.has_intrinsics && scale > 0.0) {
      calib.fx *= scale; calib.fy *= scale; calib.cx *= scale; calib.cy *= scale;
      calib.width = static_cast<int>(calib.width * scale);
      calib.height = static_cast<int>(calib.height * scale);
    }
    // RosParams returns these scaled values to VisualCPipeline whenever a
    // calibration YAML supplied intrinsics. Read the same effective K once;
    // multiplying the YAML values by scale again would halve fx/cx and break
    // both depth lookup and host reprojection.
    fx_ = calib.has_intrinsics
              ? calib.fx : param<double>(*node_, "super_livo_visual.cam_fx", 646.78472);
    fy_ = calib.has_intrinsics
              ? calib.fy : param<double>(*node_, "super_livo_visual.cam_fy", 646.65775);
    cx_ = calib.has_intrinsics
              ? calib.cx : param<double>(*node_, "super_livo_visual.cam_cx", 313.456795);
    cy_ = calib.has_intrinsics
              ? calib.cy : param<double>(*node_, "super_livo_visual.cam_cy", 261.399612);
    if (calib.has_intrinsics && calib.width > 0 && calib.height > 0) {
      image_width_ = calib.width;
      image_height_ = calib.height;
    }
    RCLCPP_INFO(node_->get_logger(),
                "[c-export] scaled image bounds source=%s width=%d height=%d",
                image_width_ ? "calibration" : "unbounded",
                image_width_.value_or(0), image_height_.value_or(0));
    T_il_ = loadMatrix(*node_, "split.T_il");
    // Declare before query: ROS 2 otherwise reports has_parameter()==false
    // even when the YAML supplied lio.extrinsic.lidar_imu, and this host would
    // silently retain the unrelated split.T_il fallback. Super-LIO's 12
    // element layout is translation first, then row-major R.
    const std::vector<double> lidar_imu = param<std::vector<double>>(
        *node_, "lio.extrinsic.lidar_imu", {});
    if (lidar_imu.size() == 12) {
      Eigen::Isometry3d actual = Eigen::Isometry3d::Identity();
      actual.translation() = Eigen::Vector3d(lidar_imu[0], lidar_imu[1], lidar_imu[2]);
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
          actual.linear()(r, c) = lidar_imu[3 + r * 3 + c];
      if (actual.matrix().allFinite()) T_il_ = actual;
    }
    if (calib.has_extrinsics && calib.Rcl.size() == 9 && calib.Pcl.size() == 3) {
      Eigen::Isometry3d T_cl = Eigen::Isometry3d::Identity();
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          T_cl.linear()(r, c) = calib.Rcl[r * 3 + c];
        }
        T_cl.translation()[r] = calib.Pcl[r];
      }
      // fast-calib Rcl/Pcl and FL2 use p_c=Rcl*p_l+Pcl, i.e. T_cl.
      // T_lc=T_cl^-1 and T_ic=T_il*T_lc.
      T_lc_ = T_cl.inverse();
      T_ic_ = T_il_ * T_lc_;
      RCLCPP_INFO(node_->get_logger(),
                  "C extrinsics from fast-calib: T_lc=T_cl^-1, "
                  "T_il=(%.9f,%.9f,%.9f), T_ic=T_il*T_lc",
                  T_il_.translation().x(), T_il_.translation().y(),
                  T_il_.translation().z());
    } else {
      T_ic_ = loadMatrix(*node_, "super_livo_visual.calib.T_imu_cam");
      RCLCPP_WARN(node_->get_logger(),
                  "C fast-calib extrinsics unavailable; using T_imu_cam YAML");
    }
    auto ros_params = std::make_unique<RosParams>(*node_, calib);
    // Must be set before VisualCPipeline construction: it loads T_ic then.
    ros_params->setDerivedExtrinsic(T_ic_);
    params_ = std::move(ros_params);
    pipeline_ = std::make_shared<superlivo_c::VisualCPipeline>(*params_);
    metric_pose_wait_s_ = param<double>(*node_, "c.metric_pose_wait_s", 0.0);
    metric_pose_max_gap_s_ =
        param<double>(*node_, "c.metric_pose_max_gap_s", 0.30);
    metric_depth_ratio_min_ =
        param<double>(*node_, "c.metric_depth_ratio_min", 0.5);
    metric_depth_ratio_max_ =
        param<double>(*node_, "c.metric_depth_ratio_max", 2.0);
    metric_image_queue_capacity_ = static_cast<size_t>(
        std::max(1, param<int>(*node_, "c.metric_image_queue_capacity", 16)));
    metric_image_max_wait_s_ =
        param<double>(*node_, "c.metric_image_max_wait_s", 1.0);
    if (metric_pose_wait_s_ < 0.0 || !std::isfinite(metric_pose_wait_s_) ||
        metric_pose_max_gap_s_ <= 0.0 ||
        !std::isfinite(metric_pose_max_gap_s_)) {
      throw std::runtime_error(
          "c.metric_pose_wait_s must be >=0 and max_gap_s finite and >0");
    }
    if (metric_image_max_wait_s_ <= 0.0 ||
        !std::isfinite(metric_image_max_wait_s_)) {
      throw std::runtime_error(
          "c.metric_image_max_wait_s must be finite and >0");
    }
    if (!(metric_depth_ratio_min_ > 0.0) ||
        !(metric_depth_ratio_max_ >= metric_depth_ratio_min_) ||
        !std::isfinite(metric_depth_ratio_min_) ||
        !std::isfinite(metric_depth_ratio_max_)) {
      throw std::runtime_error(
          "c.metric_depth_ratio_min/max must be finite, positive and ordered");
    }
    pipeline_->setMetricPoseCallback(
        [this](double stamp, superlivo_c::MetricPose& out) {
          return queryMetricPose(stamp, out);
        });
    pipeline_->setLogCallback([this](auto level, const std::string& msg) {
      if (level == superlivo_c::VisualCPipeline::LogLevel::kError)
        RCLCPP_ERROR(node_->get_logger(), "C-pipeline: %s", msg.c_str());
      else if (level == superlivo_c::VisualCPipeline::LogLevel::kWarn)
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "C-pipeline: %s", msg.c_str());
      else
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "C-pipeline: %s", msg.c_str());
    });

    factor_pub_ = node_->create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
        param<std::string>(*node_, "split.factor_topic", "/lio/visual_factor"),
        rclcpp::QoS(20).best_effort());
    frame_topic_ = param<std::string>(*node_, "split.frame_topic", "/lio/superlio/frame");
    image_topic_ = param<std::string>(*node_, "split.image_topic", "/left_camera/image");
    imu_topic_ = param<std::string>(*node_, "split.imu_topic", "/livox/imu");
    img_offset_ = param<double>(*node_, "super_livo_visual.img_time_offset", 0.1);
    max_age_ = param<double>(*node_, "split.max_factor_age_s", 0.20);
    min_obs_ = static_cast<uint32_t>(param<int>(*node_, "split.min_observations", 8));
    depth_source_ = param<std::string>(*node_, "c.depth_source", "lio_scan");
    allow_vio_depth_ = param<bool>(*node_, "c.allow_vio_depth", false);
    depth_radius_ = param<double>(*node_, "c.depth_pixel_radius", 4.0);
    depth_min_m_ = param<double>(*node_, "c.depth_min_m", 0.2);
    depth_max_m_ = param<double>(*node_, "c.depth_max_m", 80.0);
    retry_enabled_ = param<bool>(*node_, "split.snapshot_retry_enabled", true);
    const int retry_capacity =
        param<int>(*node_, "split.snapshot_retry_capacity", 8);
    const int retry_attempts =
        param<int>(*node_, "split.snapshot_retry_max_attempts", 12);
    if (retry_capacity < 0 || retry_attempts < 1) {
      throw std::runtime_error(
          "snapshot retry capacity must be >=0 and max_attempts >=1");
    }
    using RetryQueue = visual_factor_adapters::SnapshotRetryQueue;
    RetryQueue::Limits retry_limits;
    retry_limits.capacity = static_cast<std::size_t>(retry_capacity);
    retry_limits.max_wait_s =
        param<double>(*node_, "split.snapshot_retry_max_wait_s", 1.0);
    retry_limits.max_attempts = static_cast<std::size_t>(retry_attempts);
    if (retry_limits.max_wait_s < 0.0 ||
        !std::isfinite(retry_limits.max_wait_s)) {
      throw std::runtime_error("split.snapshot_retry_max_wait_s must be finite and >= 0");
    }
    if (!retry_enabled_) retry_limits.capacity = 0;
    retry_queue_ = std::make_unique<RetryQueue>(retry_limits);
    if (depth_source_ != "lio_scan" && depth_source_ != "vio_unverified" &&
        depth_source_ != "none") {
      throw std::runtime_error(
          "c.depth_source must be lio_scan, vio_unverified or none");
    }
    if (depth_source_ == "vio_unverified") allow_vio_depth_ = true;
    const std::string trace_path = param<std::string>(
        *node_, "split.export_trace_csv",
        param<std::string>(*node_, "c_split.export_trace_csv", ""));
    external_depth_mode_ = param<std::string>(
        *node_, "c.external_depth_mode", "off");
    const bool lio_metric_enabled =
        param<bool>(*node_, "super_livo_visual.depth.lio_metric", false) ||
        std::getenv("VC_LIO_METRIC") != nullptr;
    lio_metric_enabled_ = lio_metric_enabled;
    if (lio_metric_enabled && external_depth_mode_ == "off") {
      external_depth_mode_ = "init_only";
    }
    if (external_depth_mode_ != "off" &&
        external_depth_mode_ != "init_only") {
      throw std::runtime_error("c.external_depth_mode must be off or init_only");
    }
    external_depth_max_scan_age_s_ = param<double>(
        *node_, "c.external_depth_max_scan_age_s", 0.20);
    external_depth_radius_ = param<double>(
        *node_, "c.external_depth_pixel_radius", 2.0);
    if (external_depth_mode_ == "init_only") {
      pipeline_->setExternalDepthCallback(
          [this](double stamp, const Eigen::Vector2d& uv, double& z,
                 double& variance) {
            return queryExternalMetricDepth(stamp, uv, z, variance);
          });
      RCLCPP_INFO(node_->get_logger(),
                  "C external LIO depth enabled (mode=%s)",
                  lio_metric_enabled ? "lio_metric_host" : "aligned_ref0_init");
    }
    const std::string external_trace_path = param<std::string>(
        *node_, "c.external_depth_trace_csv", trace_path);
    if (!external_trace_path.empty()) {
      external_depth_trace_.open(external_trace_path + ".external_depth.csv",
                                 std::ios::out | std::ios::trunc);
      if (external_depth_trace_) {
        external_depth_trace_ << std::setprecision(17)
                              << "stamp,u,v,valid,z,variance,host_stamp,"
                                 "scan_stamp,reason\n";
      }
    }
    const std::string landmark_trace_path = param<std::string>(
        *node_, "c.landmark_trace_csv",
        trace_path.empty() ? std::string() : trace_path + ".landmarks.csv");
    if (!landmark_trace_path.empty()) {
      landmark_trace_.open(landmark_trace_path, std::ios::out | std::ios::trunc);
      if (landmark_trace_) {
        landmark_trace_ << std::setprecision(17)
                        << "snapshot_stamp,sequence,landmark_id,host_stamp,"
                           "host_age_s,rho,depth_m,quality,scale_valid,"
                           "depth_valid,uv_u,uv_v,bearing_x,bearing_y,bearing_z\n";
      }
    }
    if (!trace_path.empty()) {
      export_trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (export_trace_) {
        export_trace_ << std::setprecision(17)
                      << "stamp,sequence,result,observations,history_size,"
                         "depth_hit,depth_miss,lio_sequence,host_pose_time\n";
      }
      retry_trace_path_ = trace_path + ".retry.csv";
      retry_trace_.open(retry_trace_path_, std::ios::out | std::ios::trunc);
      if (retry_trace_) {
        retry_trace_ << std::setprecision(17)
                     << "stamp,sequence,event,attempts,queue_size,generation\n";
      }
    }

    pipeline_->setFactorCallback([this](const superlivo_c::FactorSnapshot& snapshot) {
      onSnapshot(snapshot);
    });
    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::QoS(20).best_effort(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) { onImage(m); });
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          pipeline_->submitImu(
              Eigen::Vector3d(m->linear_acceleration.x, m->linear_acceleration.y,
                              m->linear_acceleration.z),
              Eigen::Vector3d(m->angular_velocity.x, m->angular_velocity.y,
                              m->angular_velocity.z),
              fast_livo_split::secondsFromStamp(m->header.stamp));
        });
    lio_frame_handler_ = [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr m) {
          std::string validation_error;
          if (!fast_livo_split::validateFrame(*m, validation_error)) {
            ++invalid_frame_;
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "[c-export] invalid frame: %s",
                                 validation_error.c_str());
            return;
          }
          // Pose history and world-cloud transforms use the exact NavState
          // time, not the image-cut alias or scan tail.
          const double stamp = fast_livo_split::framePoseTime(*m);
          const Eigen::Isometry3d T_wi = fast_livo_split::frameImuPose(*m);
          Eigen::Isometry3d frame_T_il;
          std::string error;
          if (!visual_factor_adapters::frameExtrinsicIl(*m, frame_T_il, error)) {
            ++missing_extrinsic_;
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "[c-export] %s; frame rejected", error.c_str());
            return;
          }
          if ((frame_T_il.matrix() - T_il_.matrix()).cwiseAbs().maxCoeff() > 1e-5) {
            ++extrinsic_mismatch_;
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "[c-export] frame/split T_il mismatch; using frame T_il "
                                 "frame_t=(%.9f,%.9f,%.9f) initial_t=(%.9f,%.9f,%.9f)",
                                 frame_T_il.translation().x(),
                                 frame_T_il.translation().y(),
                                 frame_T_il.translation().z(),
                                 T_il_.translation().x(), T_il_.translation().y(),
                                 T_il_.translation().z());
          }
          if (!std::isfinite(stamp) || !T_wi.matrix().allFinite()) {
            ++invalid_frame_;
            return;
          }
          std::vector<Eigen::Vector3d> world_points;
          std::string cloud_error;
          const std::size_t cloud_points =
              visual_factor_adapters::decodeWorldPoints(*m, world_points, cloud_error);
          if (m->has_world_cloud && cloud_points == 0) ++cloud_decode_failed_;
          std::vector<RetryQueue::Terminal> reset_events;
          {
            // Ordinary history updates take only history_mutex_. If a reset
            // is required, first release history and then acquire
            // publish_mutex_ -> history_mutex_, matching the publish path.
            std::unique_lock<std::mutex> publish_lock(
                publish_mutex_, std::defer_lock);
            std::unique_lock<std::mutex> history_lock(history_mutex_);
            bool needs_reset =
                !history_.empty() && stamp < history_.back().first;
            bool skip_frame = false;
            if (needs_reset && reset_in_progress_) {
              skip_frame = true;
            } else if (needs_reset) {
              reset_in_progress_ = true;
              history_lock.unlock();
              publish_lock.lock();
              publish_cv_.wait(publish_lock, [this]() {
                return publish_in_flight_ == 0;
              });
              history_lock.lock();
            }
            if (skip_frame) {
              ++duplicate_frame_;
              return;
            }
            // Preserve the calibrated camera->lidar transform across T_il
            // updates: T_ic=T_il*T_lc. Do not use T_ic_ as both input and output
            // in the update, which would compound the lever arm every frame.
            if (!has_frame_extrinsic_) {
              T_lc_ = T_il_.inverse() * T_ic_;
              has_frame_extrinsic_ = true;
            }
            T_il_ = frame_T_il;
            frame_T_il_ = frame_T_il;
            T_ic_ = frame_T_il * T_lc_;
            latest_frame_sequence_ = m->sequence;
            if (needs_reset) {
              history_.clear();
              scans_.clear();
              ++lio_history_generation_;
              reset_events = retry_queue_->reset();
              retry_snapshots_.clear();
              external_depth_context_.reset();
              metric_image_reset_dropped_ += metric_image_queue_.size();
              metric_image_queue_.clear();
              current_c_map_generation_ = 0;
              ++history_resets_;
            }
            if (!needs_reset && !history_.empty() &&
                stamp < history_.back().first) {
              ++duplicate_frame_;
            } else if (!needs_reset && !history_.empty() &&
                       stamp == history_.back().first) {
              ++duplicate_frame_;
            } else {
              scans_.push_back(std::make_shared<ScanFrame>(
                  stamp, fast_livo_split::frameImageCutTime(*m),
                  std::move(world_points)));
              while (scans_.size() > 120) scans_.pop_front();
              history_.emplace_back(stamp, T_wi);
              while (history_.size() > 600) history_.pop_front();
            }
            if (needs_reset) reset_in_progress_ = false;
            history_cv_.notify_all();
          }
          // Both locks are released before retry trace I/O.
          recordRetryEvents(reset_events);
    };
    frame_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(20).best_effort(),
        [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr m) {
          lio_frame_handler_(std::move(m));
        });
    retry_timer_ = node_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      processPendingMetricImages();
      processRetryBatch(2);
    });
    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      RetryQueue::Counters retry_counters;
      {
        std::lock_guard<std::mutex> lock(history_mutex_);
        retry_counters = retry_queue_->counters();
      }
      RCLCPP_INFO(node_->get_logger(),
                  "[c-export] published=%lu rejected=%lu no_history=%lu no_T_il=%lu "
                  "T_il_mismatch=%lu depth_hit=%lu depth_miss=%lu "
                  "depth_inconsistent=%lu future=%lu "
                  "invalid_frame=%lu cloud_decode_fail=%lu resets=%lu "
                  "dup_frame=%lu retry_dup=%lu retry_scheduled=%lu "
                  "retry_expired=%lu retry_evicted=%lu retry_reset=%lu "
                  "metric_img_queued=%lu released=%lu expired=%lu "
                  "unavailable=%lu overflow=%lu reset_drop=%lu "
                  "pending=%zu last_obs=%zu",
                  static_cast<unsigned long>(published_),
                  static_cast<unsigned long>(rejected_),
                  static_cast<unsigned long>(no_history_),
                  static_cast<unsigned long>(missing_extrinsic_),
                  static_cast<unsigned long>(extrinsic_mismatch_),
                  static_cast<unsigned long>(depth_hit_),
                  static_cast<unsigned long>(depth_miss_),
                  static_cast<unsigned long>(depth_inconsistent_),
                  static_cast<unsigned long>(future_snapshot_),
                  static_cast<unsigned long>(invalid_frame_),
                  static_cast<unsigned long>(cloud_decode_failed_),
                  static_cast<unsigned long>(history_resets_),
                  static_cast<unsigned long>(duplicate_frame_),
                  static_cast<unsigned long>(retry_duplicate_snapshot_),
                  static_cast<unsigned long>(retry_counters.scheduled),
                  static_cast<unsigned long>(retry_counters.expired),
                  static_cast<unsigned long>(retry_counters.capacity_evicted),
                  static_cast<unsigned long>(retry_counters.reset_cleared),
                  static_cast<unsigned long>(metric_image_queued_),
                  static_cast<unsigned long>(metric_image_released_),
                  static_cast<unsigned long>(metric_image_expired_),
                  static_cast<unsigned long>(metric_image_unavailable_),
                  static_cast<unsigned long>(metric_image_overflow_),
                  static_cast<unsigned long>(metric_image_reset_dropped_),
                  metric_image_queue_.size(), last_observations_.load());
    });
    RCLCPP_INFO(node_->get_logger(),
                "C factor exporter: image=%s imu=%s frames=%s offset=%.6f",
                image_topic_.c_str(), imu_topic_.c_str(), frame_topic_.c_str(),
                img_offset_);
  }

  ~CExporter() {
    if (pipeline_) {
      pipeline_->flush();
      pipeline_->shutdownAndSave();
    }
  }

#ifdef VFA_EXPORTER_TESTING
  struct TestState {
    std::size_t history_size;
    std::size_t scans_size;
    std::size_t image_queue_size;
    std::size_t payload_size;
    std::size_t retry_waiting;
    std::size_t retry_in_flight;
    std::size_t publish_in_flight;
    bool reset_in_progress;
    std::uint64_t lio_generation;
    std::uint64_t c_map_generation;
    std::uint64_t resets;
    std::uint64_t c_sequence_restarts;
    std::uint64_t reset_dropped_images;
    std::uint64_t published;
  };

  void onLioFrameForTest(
      const fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr& frame) {
    lio_frame_handler_(frame);
  }

  TestState testState() {
    std::lock_guard<std::mutex> publish_lock(publish_mutex_);
    std::lock_guard<std::mutex> lock(history_mutex_);
    return {history_.size(), scans_.size(), metric_image_queue_.size(),
            retry_snapshots_.size(), retry_queue_->size(),
            retry_queue_->inFlightSize(), publish_in_flight_, reset_in_progress_,
            lio_history_generation_, current_c_map_generation_,
            history_resets_.load(), c_sequence_restarts_.load(),
            metric_image_reset_dropped_, published_.load()};
  }

  void enqueueMetricImageForTest(double stamp) {
    PendingMetricImage pending;
    pending.stamp = stamp;
    pending.enqueue_wall_s = nowWallSeconds();
    metric_image_queue_.push_back(std::move(pending));
    ++metric_image_queued_;
  }

  using TestRetryQueue = visual_factor_adapters::SnapshotRetryQueue;

  void onSnapshotForTest(const superlivo_c::FactorSnapshot& snapshot) {
    onSnapshot(snapshot);
  }

  std::vector<TestRetryQueue::Claimed> claimBatchForTest(std::size_t count) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    return retry_queue_->claim(count);
  }

  std::optional<TestRetryQueue::Claimed> claimForTest(
      const TestRetryQueue::Key& key) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    return retry_queue_->beginFirstAttempt(key, retryNow(), nullptr);
  }

  bool isClaimActiveForTest(const TestRetryQueue::Claimed& claim) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    return retry_queue_->isClaimActive(claim);
  }

  bool payloadMatchesClaimForTest(const TestRetryQueue::Claimed& claim) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    return retry_snapshots_.contains(claim.key, claim.generation);
  }

  bool completeStaleClaimForTest(const TestRetryQueue::Claimed& claim) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    const auto events = retry_queue_->completeProcessing(
        claim, TestRetryQueue::ProcessResult::kStaleGeneration, retryNow());
    for (const auto& event : events) finalizeRetryPayloadLocked(event);
    return !events.empty();
  }

  TestRetryQueue::ProcessResult processForTest(
      const superlivo_c::FactorSnapshot& snapshot) {
    bool publish_reserved = false;
    return processSnapshot(snapshot, nullptr, publish_reserved, nullptr);
  }

  void setCurrentCMapGenerationForTest(std::uint64_t generation) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    current_c_map_generation_ = generation;
  }

  void setPublishInFlightForTest(std::size_t count) {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    publish_in_flight_ = count;
  }

  void releasePublishForTest() { releasePublishReservation(); }

  bool queryMetricPoseForTest(double stamp, superlivo_c::MetricPose& out) {
    return queryMetricPose(stamp, out);
  }
#endif

 private:
  static Eigen::Isometry3d loadMatrix(rclcpp::Node& node,
                                      const std::string& name) {
    const auto values = param<std::vector<double>>(
        node, name, {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1});
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    if (values.size() == 16) {
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) T.matrix()(r, c) = values[r * 4 + c];
    }
    if (!T.matrix().allFinite()) throw std::runtime_error("non-finite " + name);
    return T;
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (msg->width > 0 && msg->height > 0 &&
        (!image_width_ || *image_width_ != static_cast<int>(msg->width) ||
         !image_height_ || *image_height_ != static_cast<int>(msg->height))) {
      image_width_ = static_cast<int>(msg->width);
      image_height_ = static_cast<int>(msg->height);
      RCLCPP_INFO(node_->get_logger(),
                  "[c-export] scaled image bounds source=image width=%d height=%d",
                  *image_width_, *image_height_);
    }
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp) + img_offset_;
    PendingMetricImage pending;
    pending.stamp = stamp;
    pending.original = msg;
    try {
      if (msg->encoding == "mono8" || msg->encoding == "bgr8") {
        const int type = msg->encoding == "mono8" ? CV_8UC1 : CV_8UC3;
        pending.image = cv::Mat(static_cast<int>(msg->height),
                                static_cast<int>(msg->width), type,
                                const_cast<uint8_t*>(msg->data.data()), msg->step);
      } else {
        pending.converted = cv_bridge::toCvCopy(msg, "bgr8");
        pending.image = pending.converted->image;
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "image decode: %s", e.what());
      return;
    }
    if (lio_metric_enabled_) {
      const MetricCoverage coverage = metricImageCoverage(stamp);
      if (coverage == MetricCoverage::Unavailable) {
        ++metric_image_unavailable_;
        return;
      }
      if (coverage == MetricCoverage::Waiting ||
          !metric_image_queue_.empty()) {
        // A covered later image must not overtake a blocked older head. Keep
        // all later frames in the same FIFO; processPendingMetricImages()
        // submits them only after every older entry has been resolved.
        if (metric_image_queue_.size() >= metric_image_queue_capacity_) {
          ++metric_image_overflow_;
          metric_image_queue_.pop_front();
        }
        pending.enqueue_wall_s = nowWallSeconds();
        metric_image_queue_.push_back(std::move(pending));
        ++metric_image_queued_;
        return;
      }
    }
    submitMetricImage(pending);
  }

  static double nowWallSeconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  enum class MetricCoverage { Waiting, Covered, Unavailable };

  MetricCoverage metricImageCoverage(double stamp) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    if (history_.size() < 2 || stamp < history_.front().first) {
      return history_.size() >= 2 && stamp < history_.front().first
                 ? MetricCoverage::Unavailable
                 : MetricCoverage::Waiting;
    }
    if (stamp > history_.back().first) return MetricCoverage::Waiting;
    for (size_t i = 1; i < history_.size(); ++i) {
      if (stamp > history_[i].first) continue;
      return stamp >= history_[i - 1].first &&
                     history_[i].first > history_[i - 1].first &&
                     history_[i].first - history_[i - 1].first <=
                         metric_pose_max_gap_s_
                 ? MetricCoverage::Covered
                 : MetricCoverage::Unavailable;
    }
    return MetricCoverage::Unavailable;
  }

  void submitMetricImage(const PendingMetricImage& pending) {
    if (pending.image.empty()) return;
    if (pending.converted) {
      pipeline_->submitImage(pending.image, pending.stamp, pending.converted);
    } else {
      pipeline_->submitImage(pending.image, pending.stamp, pending.original);
    }
  }

  void processPendingMetricImages() {
    if (!lio_metric_enabled_ || metric_image_queue_.empty()) return;
    const double now = nowWallSeconds();
    while (!metric_image_queue_.empty()) {
      PendingMetricImage& front = metric_image_queue_.front();
      if (now - front.enqueue_wall_s > metric_image_max_wait_s_) {
        ++metric_image_expired_;
        metric_image_queue_.pop_front();
        continue;
      }
      const MetricCoverage coverage = metricImageCoverage(front.stamp);
      if (coverage == MetricCoverage::Unavailable) {
        ++metric_image_unavailable_;
        metric_image_queue_.pop_front();
        continue;
      }
      if (coverage == MetricCoverage::Waiting) {
        // Strict FIFO means later valid images cannot overtake the waiting
        // head. Expired entries behind it can nevertheless be released now;
        // otherwise a blocked head can fill the bounded queue with corpses.
        for (auto it = std::next(metric_image_queue_.begin());
             it != metric_image_queue_.end();) {
          if (now - it->enqueue_wall_s > metric_image_max_wait_s_) {
            ++metric_image_expired_;
            it = metric_image_queue_.erase(it);
          } else {
            ++it;
          }
        }
        break;
      }
      // Copy the task before popping so the message-backed Mat stays alive
      // throughout submitImage. submitImage is synchronous.
      PendingMetricImage ready = std::move(front);
      metric_image_queue_.pop_front();
      ++metric_image_released_;
      submitMetricImage(ready);
    }
  }

  static bool lookupHostPose(
      const std::vector<std::pair<double, Eigen::Isometry3d>>& history,
      double stamp, Eigen::Isometry3d& T_host) {
    if (history.size() < 2 || !std::isfinite(stamp) ||
        stamp < history.front().first || stamp > history.back().first) {
      return false;
    }
    for (size_t i = 1; i < history.size(); ++i) {
      if (stamp <= history[i].first) {
        const double t0 = history[i - 1].first;
        const double t1 = history[i].first;
        if (stamp < t0 || !(t1 > t0)) return false;
        T_host = fast_livo_split::interpolatePose(
            history[i - 1].second, t0, history[i].second, t1, stamp);
        return T_host.matrix().allFinite();
      }
    }
    return false;
  }

  bool queryMetricPose(double stamp, superlivo_c::MetricPose& out) {
    if (!std::isfinite(stamp)) return false;
    std::unique_lock<std::mutex> lock(history_mutex_);
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(std::max(0.0, metric_pose_wait_s_));
    while (true) {
      if (history_.size() >= 2 && stamp >= history_.front().first &&
          stamp <= history_.back().first) {
        break;
      }
      if (history_.size() >= 2 && stamp < history_.front().first) {
        if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 1000,
              "[c-metric-pose] stale request=%.9f front=%.9f back=%.9f n=%zu",
              stamp, history_.front().first, history_.back().first,
              history_.size());
        }
        return false;  // History was trimmed or reset: never clamp backwards.
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 1000,
              "[c-metric-pose] not-ready request=%.9f front=%.9f back=%.9f "
              "n=%zu wait=%.3f",
              stamp, history_.empty() ? 0.0 : history_.front().first,
              history_.empty() ? 0.0 : history_.back().first, history_.size(),
              metric_pose_wait_s_);
        }
        return false;
      }
      history_cv_.wait_until(lock, deadline);
    }
    for (size_t i = 1; i < history_.size(); ++i) {
      const double t0 = history_[i - 1].first;
      const double t1 = history_[i].first;
      if (stamp > t1) continue;
      if (stamp < t0 || !(t1 > t0) || t1 - t0 > metric_pose_max_gap_s_) {
        if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 1000,
              "[c-metric-pose] bracket request=%.9f t0=%.9f t1=%.9f "
              "gap=%.3f max=%.3f",
              stamp, t0, t1, t1 - t0, metric_pose_max_gap_s_);
        }
        return false;
      }
      const double alpha =
          std::clamp((stamp - t0) / (t1 - t0), 0.0, 1.0);
      out.T_w_i = interpolateIsometry(history_[i - 1].second,
                                      history_[i].second, alpha);
      out.T_i_c = T_ic_;
      out.stamp = stamp;
      out.generation = lio_history_generation_;
      if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
        RCLCPP_INFO_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000,
            "[c-metric-pose] request=%.9f bracket=[%.9f,%.9f] alpha=%.4f "
            "T_wi=(%.3f,%.3f,%.3f) T_ic_t=(%.4f,%.4f,%.4f)",
            stamp, t0, t1, alpha, out.T_w_i.translation().x(),
            out.T_w_i.translation().y(), out.T_w_i.translation().z(),
            out.T_i_c.translation().x(), out.T_i_c.translation().y(),
            out.T_i_c.translation().z());
      }
      return out.T_w_i.matrix().allFinite() &&
             out.T_i_c.matrix().allFinite();
    }
    return false;
  }

  void traceExport(const superlivo_c::FactorSnapshot& snapshot,
                   const char* result, int rows, size_t history_size,
                   uint64_t depth_hits, uint64_t depth_misses,
                   double host_pose_time) {
    if (!export_trace_) return;
    std::lock_guard<std::mutex> lock(export_trace_mutex_);
    export_trace_ << snapshot.stamp << ',' << snapshot.sequence << ',' << result
                  << ',' << rows << ',' << history_size << ',' << depth_hits
                  << ',' << depth_misses << ',' << latest_frame_sequence_.load()
                  << ',' << host_pose_time << '\n';
    export_trace_.flush();
  }

  using RetryQueue = visual_factor_adapters::SnapshotRetryQueue;
  using SnapshotKey = RetryQueue::Key;
  using SnapshotClaimed = RetryQueue::Claimed;
  using SnapshotProcess = RetryQueue::ProcessResult;
  using SnapshotPtr = std::shared_ptr<const superlivo_c::FactorSnapshot>;
  using RetryPayloadStore = visual_factor_adapters::SnapshotPayloadStore<SnapshotPtr>;

  static SnapshotKey snapshotKey(const superlivo_c::FactorSnapshot& snapshot) {
    return SnapshotKey{snapshot.stamp, snapshot.sequence};
  }

  double retryNow() const {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  bool retryActive() const {
    return retry_enabled_ && retry_queue_->limits().capacity > 0;
  }

  void traceRetry(const RetryQueue::Terminal& event,
                  const char* event_name) {
    if (!retry_trace_ || event_name == nullptr) return;
    std::lock_guard<std::mutex> lock(retry_trace_mutex_);
    retry_trace_ << event.key.stamp << ',' << event.key.sequence << ','
                 << event_name << ',' << event.attempts << ','
                 << event.queue_size << ',' << event.generation << '\n';
    retry_trace_.flush();
  }

  // Called with history_mutex_ held. A payload belongs to exactly one queue
  // generation, so a late old-generation terminal cannot erase a new payload
  // with the same stamp/sequence after reset.
  void finalizeRetryPayloadLocked(const RetryQueue::Terminal& event) {
    retry_snapshots_.finalize(event);
  }

  void recordRetryEvents(const std::vector<RetryQueue::Terminal>& events,
                         const char* completed_name = nullptr) {
    for (const auto& event : events) {
      const char* name = completed_name;
      if (name == nullptr) {
        name = RetryQueue::finishResultName(event.result);
        if (event.result == RetryQueue::FinishResult::kExpired &&
            event.evicted) {
          name = "evicted";
        } else if (event.result == RetryQueue::FinishResult::kCompleted) {
          name = "completed";
        }
      }
      traceRetry(event, name);
    }
  }

  void traceLandmarks(const superlivo_c::FactorSnapshot& snapshot) {
    if (!landmark_trace_) return;
    std::lock_guard<std::mutex> lock(landmark_trace_mutex_);
    for (const auto& obs : snapshot.observations) {
      landmark_trace_ << snapshot.stamp << ',' << snapshot.sequence << ','
                      << obs.landmark_id << ',' << obs.host_stamp << ','
                      << snapshot.stamp - obs.host_stamp << ',' << obs.rho << ','
                      << (obs.rho > 1e-12
                              ? obs.bearing.z() / obs.rho
                              : 0.0)
                      << ',' << obs.quality << ',' << obs.scale_valid << ','
                      << obs.depth_valid << ',' << obs.uv.x() << ',' << obs.uv.y()
                      << ',' << obs.bearing.x() << ',' << obs.bearing.y() << ','
                      << obs.bearing.z() << '\n';
    }
  }

  struct DepthContext {
    double stamp{0.0};
    std::vector<std::pair<double, Eigen::Isometry3d>> history;
    std::deque<ScanFramePtr> scans;
    Eigen::Isometry3d T_ic;
  };

  bool queryExternalMetricDepth(double stamp, const Eigen::Vector2d& uv,
                                double& z, double& variance) {
    if (external_depth_mode_ != "init_only") return false;
    std::shared_ptr<const DepthContext> context;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      if (external_depth_context_ &&
          std::abs(stamp - external_depth_context_->stamp) < 0.002) {
        context = external_depth_context_;
      } else {
        auto fresh = std::make_shared<DepthContext>();
        fresh->stamp = stamp;
        fresh->history.assign(history_.begin(), history_.end());
        fresh->scans.assign(scans_.begin(), scans_.end());
        fresh->T_ic = T_ic_;
        external_depth_context_ = fresh;
        context = std::move(fresh);
      }
    }
    const auto& history = context->history;
    const auto& scans = context->scans;
    const auto& T_ic = context->T_ic;
    auto fail = [&](const std::string& reason, double host_stamp = 0.0,
                    double scan_stamp = 0.0) {
      traceExternalDepth(stamp, uv, false, 0.0, 0.0, host_stamp, scan_stamp,
                         reason);
      return false;
    };
    if (!std::isfinite(stamp) || !uv.allFinite()) return fail("non_finite");
    const bool strict_metric_host = lio_metric_enabled_;
    double host_stamp = stamp;
    Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
    if (strict_metric_host) {
      if (!lookupHostPose(history, stamp, T_wi)) {
        return fail("metric_host_pose_not_ready", stamp);
      }
    } else {
      const auto selection = fast_livo_split::selectInitHostPose(
          history, stamp, max_age_);
      if (!selection.valid) {
        return fail(selection.reason, selection.host_stamp);
      }
      host_stamp = selection.host_stamp;
      if (selection.used_latest) {
        T_wi = history.back().second;
      } else {
        auto upper = std::lower_bound(
            history.begin(), history.end(), stamp,
            [](const auto& item, double t) { return item.first < t; });
        if (upper != history.end() && upper->first == stamp) {
          T_wi = upper->second;
        } else {
          const auto left = std::prev(upper);
          const double alpha =
              (stamp - left->first) / (upper->first - left->first);
          T_wi = interpolateIsometry(left->second, upper->second, alpha);
        }
      }
    }
    const Eigen::Isometry3d T_wc = T_wi * T_ic;

    const ScanFrame* nearest = nullptr;
    double best_dt = std::numeric_limits<double>::infinity();
    for (const auto& scan : scans) {
      const double scan_image_time =
          scan->image_time > 0.0 ? scan->image_time : scan->stamp;
      const double dt = std::abs(scan_image_time - stamp);
      if (dt <= external_depth_max_scan_age_s_ && dt < best_dt &&
          !scan->points.empty()) {
        best_dt = dt;
        nearest = scan.get();
      }
    }
    if (nearest == nullptr) {
      return fail("no_fresh_lio_scan", host_stamp);
    }

    fast_livo_split::CameraIntrinsics K{fx_, fy_, cx_, cy_};
    fast_livo_split::DepthOptions options;
    options.max_pixel_radius = external_depth_radius_;
    options.min_depth = depth_min_m_;
    options.max_depth = depth_max_m_;
    // Bounds refer to the image actually submitted to C (already scale=0.5
    // for Retail). Nullopt is the explicit unknown/unbounded fallback; never
    // infer width/height from the principal point as cx*2/cy*2.
    options.image_width = image_width_;
    options.image_height = image_height_;
    fast_livo_split::DepthMetadata metadata;
    metadata.stamp = nearest->stamp;
    metadata.host_stamp = host_stamp;
    metadata.source = "lio_scan_init";
    const auto sample = fast_livo_split::depthFromWorldCloud(
        nearest->points, T_wc, uv, K, options, metadata);
    if (!sample.valid) {
      return fail(sample.reason.empty() ? "depth_unavailable" : sample.reason,
                  host_stamp, nearest->stamp);
    }
    z = sample.z;
    variance = 0.0;
    traceExternalDepth(stamp, uv, true, z, variance, host_stamp,
                       nearest->stamp,
                       stamp > host_stamp ? "ok_latest_host_pose" : "ok");
    return true;
  }

  void traceExternalDepth(double stamp, const Eigen::Vector2d& uv, bool valid,
                          double z, double variance, double host_stamp,
                          double scan_stamp, const std::string& reason) {
    if (!external_depth_trace_) return;
    std::lock_guard<std::mutex> lock(external_depth_trace_mutex_);
    external_depth_trace_ << stamp << ',' << uv.x() << ',' << uv.y() << ','
                          << (valid ? 1 : 0) << ',' << z << ',' << variance
                          << ',' << host_stamp << ',' << scan_stamp << ','
                          << reason << '\n';
  }

  static Eigen::Isometry3d interpolateIsometry(
      const Eigen::Isometry3d& T0, const Eigen::Isometry3d& T1, double alpha) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = (1.0 - alpha) * T0.translation() +
                      alpha * T1.translation();
    const Eigen::Quaterniond q0(T0.linear());
    const Eigen::Quaterniond q1(T1.linear());
    T.linear() = q0.slerp(alpha, q1).toRotationMatrix();
    return T;
  }

  struct SnapshotTraceInfo {
    int observations{0};
    std::size_t history_size{0};
    uint64_t depth_hits{0};
    uint64_t depth_misses{0};
    double host_pose_time{0.0};
  };

  // On kPublished, publish_reserved remains set until the caller has completed
  // the queue entry (or immediately for the no-retry path). The actual ROS
  // publish is performed without publish_mutex_ or history_mutex_.
  SnapshotProcess processSnapshot(
      const superlivo_c::FactorSnapshot& snapshot,
      const SnapshotClaimed* claim,
      bool& publish_reserved,
      SnapshotTraceInfo* trace_info) {
    const bool is_retry = claim != nullptr && claim->attempts > 0;
    const double stamp = snapshot.stamp;
    std::vector<std::pair<double, Eigen::Isometry3d>> history;
    std::deque<ScanFramePtr> scans;
    Eigen::Isometry3d T_ic;
    uint64_t lio_sequence = 0;
    uint64_t processing_generation = 0;
    uint64_t lio_history_generation = 0;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      lio_history_generation = lio_history_generation_;
      if (snapshot.metric_anchored && snapshot.generation != 0) {
        if (snapshot.lio_generation != lio_history_generation) {
          traceExport(snapshot, "stale_lio_generation", 0, history_.size(), 0,
                      0, 0.0);
          return SnapshotProcess::kStaleGeneration;
        }
        if (snapshot.generation < current_c_map_generation_) {
          traceExport(snapshot, "stale_c_map_generation", 0, history_.size(),
                      0, 0, 0.0);
          return SnapshotProcess::kStaleGeneration;
        }
      }
      processing_generation = retry_queue_->generation();
      const bool active =
          claim ? retry_queue_->isClaimActive(*claim)
                : retry_queue_->isCurrentGeneration(processing_generation);
      if (!active) return SnapshotProcess::kStaleGeneration;
      history.assign(history_.begin(), history_.end());
      scans.assign(scans_.begin(), scans_.end());
      // Keep the extrinsic that created the snapshot's host rays. A retry
      // may outlive a live extrinsic update; substituting T_ic_ here would
      // combine old bearings/host poses with a new camera convention.
      T_ic = snapshot.metric_anchored ? snapshot.T_i_c : T_ic_;
      if (!T_ic.matrix().allFinite()) {
        traceExport(snapshot, "invalid_snapshot_extrinsic", 0, history_.size(),
                    0, 0, 0.0);
        return SnapshotProcess::kFailed;
      }
      lio_sequence = latest_frame_sequence_.load();
    }
    traceLandmarks(snapshot);
    if (history.size() < 2) {
      if (!is_retry) ++no_history_;
      traceExport(snapshot, is_retry ? "retry_waiting" : "no_history",
                  0, history.size(), 0, 0, 0.0);
      return SnapshotProcess::kNotReady;
    }
    if (stamp > history.back().first + max_age_) {
      if (!is_retry) ++future_snapshot_;
      traceExport(snapshot, is_retry ? "retry_waiting" : "future_snapshot",
                  0, history.size(), 0, 0, 0.0);
      return SnapshotProcess::kNotReady;
    }
    // Legacy snapshots use the latest LIO state at the image time only as the
    // current body prior. Metric snapshots resolve every host ray below.
    Eigen::Isometry3d T_wb = Eigen::Isometry3d::Identity();
    double host_pose_time = 0.0;
    if (!snapshot.metric_anchored) {
      for (auto it = history.rbegin(); it != history.rend(); ++it) {
        if (it->first <= stamp) {
          T_wb = it->second;
          host_pose_time = it->first;
          break;
        }
      }
      if (host_pose_time == 0.0) {
        ++rejected_;
        traceExport(snapshot, "no_host_pose", 0, history.size(), 0, 0, 0.0);
        return SnapshotProcess::kFailed;
      }
    } else {
      host_pose_time = stamp;
      if (!lookupHostPose(history, stamp, T_wb)) {
        traceExport(snapshot, "current_pose_not_ready", 0, history.size(), 0,
                    0, 0.0);
        return SnapshotProcess::kNotReady;
      }
    }
    if (snapshot.metric_anchored &&
        std::getenv("VC_C_METRIC_TRACE") != nullptr) {
      Eigen::Isometry3d T_c_now = Eigen::Isometry3d::Identity();
      if (lookupHostPose(history, snapshot.stamp, T_c_now)) {
        const Eigen::Isometry3d dT = snapshot.T_w_i.inverse() * T_c_now;
        const double dr =
            Eigen::AngleAxisd(dT.linear()).angle() * 180.0 / M_PI;
        std::fprintf(stderr,
                     "[cpose-match] t=%.17g dr_cd=%.5f dp_cd=%.5f "
                     "c_t=(%.5f,%.5f,%.5f) d_t=(%.5f,%.5f,%.5f) n=%zu\n",
                     snapshot.stamp, dr, dT.translation().norm(),
                     snapshot.T_w_i.translation().x(),
                     snapshot.T_w_i.translation().y(),
                     snapshot.T_w_i.translation().z(),
                     T_c_now.translation().x(), T_c_now.translation().y(),
                     T_c_now.translation().z(), snapshot.observations.size());
      }
    }
    auto rays = visual_factor_adapters::fromC(snapshot);
    const double fx = fx_;
    const double fy = fy_;
    const double cx = cx_;
    const double cy = cy_;
    uint64_t snapshot_depth_hits = 0;
    uint64_t snapshot_depth_misses = 0;
    uint64_t snapshot_depth_inconsistent = 0;
    fast_livo_split::CameraIntrinsics depth_K{fx, fy, cx, cy};
    fast_livo_split::DepthOptions depth_options;
    depth_options.max_pixel_radius = depth_radius_;
    depth_options.min_depth = depth_min_m_;
    depth_options.max_depth = depth_max_m_;
    // This per-ray path historically leaves image bounds unset; the query
    // pixel itself and the factor projection gates handle visibility.
    const ScanFrame* indexed_scan = nullptr;
    double indexed_host_stamp = std::numeric_limits<double>::quiet_NaN();
    fast_livo_split::ProjectedDepthIndex depth_index;
    bool depth_index_usable = false;
    if (depth_source_ == "lio_scan" ||
        (depth_source_ == "vio_unverified" && !rays.empty())) {
      // In explicit VIO diagnostic mode still try host depth first; remaining
      // rays may use rho only because allow_vio_depth_ is true.
      for (auto& ray : rays) {
        if (!ray.valid) {
          ++snapshot_depth_misses;
          ray.valid = false;
          continue;
        }
        const ScanFrame* nearest = nullptr;
        double best_dt = std::numeric_limits<double>::infinity();
        for (const auto& scan : scans) {
          if (scan->points.empty()) continue;
          const double scan_image_time =
              scan->image_time > 0.0 ? scan->image_time : scan->stamp;
          const double dt = std::abs(scan_image_time - ray.host_stamp);
          const double allowed_dt = snapshot.metric_anchored
                                        ? external_depth_max_scan_age_s_
                                        : std::max(0.25, max_age_);
          if (dt <= allowed_dt && dt < best_dt) {
            best_dt = dt;
            nearest = scan.get();
          }
        }
        Eigen::Isometry3d T_host = Eigen::Isometry3d::Identity();
        if (!lookupHostPose(history, ray.host_stamp, T_host)) {
          ++snapshot_depth_misses;
          ray.valid = allow_vio_depth_ || ray.metric_rho_valid;
          if (ray.metric_rho_valid) ray.depth_source = "metric_stereo";
          continue;
        }
        if (nearest == nullptr) {
          ++snapshot_depth_misses;
          ray.valid = allow_vio_depth_ || ray.metric_rho_valid;
          if (ray.metric_rho_valid) ray.depth_source = "metric_stereo";
          continue;
        }
        fast_livo_split::DepthMetadata metadata;
        metadata.stamp = nearest->stamp;
        metadata.host_stamp = ray.host_stamp;
        metadata.source = "lio_scan";
        const Eigen::Isometry3d T_wc = T_host * T_ic;
        if (indexed_scan != nearest ||
            indexed_host_stamp != ray.host_stamp) {
          indexed_scan = nearest;
          indexed_host_stamp = ray.host_stamp;
          depth_index_usable = depth_index.build(
              nearest->points, T_wc, depth_K, depth_options);
        }
        auto depth = depth_index_usable
                         ? depth_index.queryRay(ray.bearing_c, metadata)
                         : fast_livo_split::depthFromWorldCloud(
                               nearest->points, T_wc, ray.bearing_c, depth_K,
                               depth_options, metadata);
        if (depth.reason == "unrepresentable_query") {
          depth = fast_livo_split::depthFromWorldCloud(
              nearest->points, T_wc, ray.bearing_c, depth_K, depth_options,
              metadata);
        }
        if (!depth.valid) {
          ++snapshot_depth_misses;
          ray.valid = allow_vio_depth_ || ray.metric_rho_valid;
          if (ray.metric_rho_valid) ray.depth_source = "metric_stereo";
          continue;
        }
        if (snapshot.metric_anchored && ray.metric_rho_valid) {
          const double c_z = ray.bearing_c.z() / ray.rho;
          const double ratio = depth.z / std::max(c_z, 1e-9);
          if (!(ratio >= metric_depth_ratio_min_ &&
                ratio <= metric_depth_ratio_max_)) {
            ++snapshot_depth_inconsistent;
            ray.valid = false;
            ray.depth_valid = false;
            continue;
          }
        }
        ray.depth_valid = true;
        ray.depth = depth.z;
        ray.depth_variance = std::max(0.25, depth.variance);
        ray.depth_stamp = depth.stamp;
        ray.depth_source = depth.source;
        if (std::getenv("VC_C_DEPTH_SCALE_TRACE") != nullptr) {
          std::fprintf(stderr,
                       "[c-depth-scale] stamp=%.17g id=%lu host=%.17g "
                       "rho=%.17g c_z=%.17g lio_z=%.17g ratio=%.17g\n",
                       stamp, static_cast<unsigned long>(ray.id), ray.host_stamp,
                       ray.rho,
                       ray.bearing_c.z() / std::max(ray.rho, 1e-12),
                       depth.z, depth.z * ray.rho / ray.bearing_c.z());
        }
        ++snapshot_depth_hits;
      }
    } else if (depth_source_ == "none") {
      for (auto& ray : rays) ray.valid = false;
      snapshot_depth_misses = rays.size();
    }
    depth_hit_ += snapshot_depth_hits;
    depth_miss_ += snapshot_depth_misses;
    depth_inconsistent_ += snapshot_depth_inconsistent;

    fast_livo_split_msgs::msg::VisualFactor factor;
    if (!visual_factor_adapters::fromHostRays(
            stamp, rays, T_wb, T_ic, history, fx, fy, cx, cy, factor,
            max_age_, min_obs_, snapshot.sequence, allow_vio_depth_)) {
      ++rejected_;
      traceExport(snapshot,
                  is_retry ? "retry_metric_depth_unavailable"
                           : "metric_depth_unavailable",
                  0, history.size(), snapshot_depth_hits, snapshot_depth_misses,
                  host_pose_time);
      return SnapshotProcess::kFailed;
    }
    // Reserve publication under publish_mutex_ -> history_mutex_. A reset
    // waits for this flag only when it needs to clear history. ROS publish
    // itself runs below with neither mutex held.
    {
      std::lock_guard<std::mutex> publish_lock(publish_mutex_);
      std::lock_guard<std::mutex> history_lock(history_mutex_);
      if (claim && !retry_queue_->isClaimActive(*claim)) {
        return SnapshotProcess::kStaleGeneration;
      }
      if (!claim &&
          !retry_queue_->isCurrentGeneration(processing_generation)) {
        return SnapshotProcess::kStaleGeneration;
      }
      ++publish_in_flight_;
      publish_reserved = true;
    }
    factor.update_level = "iterative-reproj-6";
    factor.depth_source =
        allow_vio_depth_ && snapshot_depth_hits < factor.observations.size()
            ? "mixed_lio_vio_unverified"
            : depth_source_;
    factor.image_capture_time = stamp;
    factor.image_header_stamp = stamp - img_offset_;
    factor.host_pose_time = host_pose_time;
    factor.lio_sequence = lio_sequence;
    factor.header.stamp = fast_livo_split::stampSeconds(stamp);
    // No publish/history mutex is held here. publish_in_flight_ prevents a
    // concurrent history reset from advancing the generation before the
    // corresponding queue completion.
    factor_pub_->publish(factor);
    ++published_;
    last_observations_ = factor.observations.size();
    if (trace_info) {
      *trace_info = {static_cast<int>(factor.observations.size()),
                     history.size(), snapshot_depth_hits,
                     snapshot_depth_misses, host_pose_time};
    }
    return SnapshotProcess::kPublished;
  }

  struct AttemptOutcome {
    SnapshotProcess result{SnapshotProcess::kFailed};
    std::vector<RetryQueue::Terminal> events;
    SnapshotTraceInfo trace;
    bool publish_reserved{false};
  };

  void releasePublishReservation() {
    {
      std::lock_guard<std::mutex> lock(publish_mutex_);
      if (publish_in_flight_ > 0) --publish_in_flight_;
    }
    publish_cv_.notify_all();
  }

  AttemptOutcome runClaimedAttempt(
      const SnapshotClaimed& claim, SnapshotPtr snapshot) {
    AttemptOutcome outcome;
    struct ReservationGuard {
      CExporter* exporter;
      AttemptOutcome* outcome;
      ~ReservationGuard() {
        if (outcome->publish_reserved) exporter->releasePublishReservation();
      }
    } reservation_guard{this, &outcome};
    outcome.result = processSnapshot(*snapshot, &claim, outcome.publish_reserved,
                                     &outcome.trace);
    if (outcome.result == SnapshotProcess::kStaleGeneration &&
        !outcome.publish_reserved) {
      std::lock_guard<std::mutex> lock(history_mutex_);
      if (!retry_queue_->isClaimActive(claim)) {
        return outcome;
      }
    }
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      // For kPublished, publish_in_flight_ remains set but no publish mutex is
      // held during completion. completeProcessing validates the exact claim,
      // so a duplicate or reset completion cannot requeue or double-count it.
      outcome.events = retry_queue_->completeProcessing(
          claim, outcome.result, retryNow());
      for (const auto& event : outcome.events) {
        if (event.result == RetryQueue::FinishResult::kScheduled) {
          retry_snapshots_.put(claim, snapshot);
        } else {
          finalizeRetryPayloadLocked(event);
        }
      }
    }
    if (outcome.publish_reserved) {
      releasePublishReservation();
      outcome.publish_reserved = false;
    }
    return outcome;
  }

  void traceAttemptExport(const superlivo_c::FactorSnapshot& snapshot,
                          const SnapshotClaimed* claim,
                          const AttemptOutcome& outcome) {
    const bool is_retry = claim != nullptr && claim->attempts > 0;
    if (outcome.result == SnapshotProcess::kPublished) {
      traceExport(snapshot, is_retry ? "retry_published" : "published",
                  outcome.trace.observations, outcome.trace.history_size,
                  outcome.trace.depth_hits, outcome.trace.depth_misses,
                  outcome.trace.host_pose_time);
    } else if (outcome.result == SnapshotProcess::kStaleGeneration) {
      traceExport(snapshot, "stale_generation", 0, outcome.trace.history_size,
                  0, 0, 0.0);
    }
  }

  void resetCSessionForSequenceRestart(std::vector<RetryQueue::Terminal>& events) {
    events = retry_queue_->reset();
    retry_snapshots_.clear();
    current_c_map_generation_ = 0;
    ++c_sequence_restarts_;
  }

  void onSnapshot(const superlivo_c::FactorSnapshot& snapshot) {
    std::vector<RetryQueue::Terminal> restart_events;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      // A new C process/estimator restarts both sequence and map generation
      // from small values. max(map_generation) alone would reject its first
      // snapshots as stale. Sequence is monotonic within one C session, so a
      // backward step is the restart boundary. Keep the continuous LIO
      // history/scans; only C retry claims, payloads and map high-water reset.
      const bool sequence_regressed =
          has_c_snapshot_sequence_ &&
          snapshot.sequence < last_c_snapshot_sequence_;
      const bool map_regressed =
          snapshot.generation < current_c_map_generation_;
      if (sequence_regressed && map_regressed) {
        resetCSessionForSequenceRestart(restart_events);
        last_c_snapshot_sequence_ = snapshot.sequence;
        has_c_snapshot_sequence_ = true;
      } else if (!has_c_snapshot_sequence_ ||
                 snapshot.sequence > last_c_snapshot_sequence_) {
        last_c_snapshot_sequence_ = snapshot.sequence;
        has_c_snapshot_sequence_ = true;
      }
      if (snapshot.lio_generation == lio_history_generation_) {
        current_c_map_generation_ =
            std::max(current_c_map_generation_, snapshot.generation);
      }
    }
    recordRetryEvents(restart_events);

    if (!retryActive()) {
      bool publish_reserved = false;
      SnapshotTraceInfo trace;
      struct ReservationGuard {
        CExporter* exporter;
        bool* reserved;
        ~ReservationGuard() {
          if (*reserved) exporter->releasePublishReservation();
        }
      } guard{this, &publish_reserved};
      const auto result =
          processSnapshot(snapshot, nullptr, publish_reserved, &trace);
      if (result == SnapshotProcess::kPublished) {
        traceExport(snapshot, "published", trace.observations,
                    trace.history_size, trace.depth_hits, trace.depth_misses,
                    trace.host_pose_time);
      }
      return;
    }

    const double now = retryNow();
    std::vector<RetryQueue::Terminal> expired;
    std::optional<SnapshotClaimed> claim;
    std::vector<RetryQueue::Terminal> duplicates;
    std::size_t history_size = 0;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      expired = retry_queue_->expire(now);
      for (const auto& event : expired) finalizeRetryPayloadLocked(event);
      history_size = history_.size();
      claim = retry_queue_->beginFirstAttempt(snapshotKey(snapshot), now,
                                              &duplicates);
    }
    recordRetryEvents(expired);
    recordRetryEvents(duplicates);
    if (!claim) {
      if (!duplicates.empty() &&
          duplicates.back().result == RetryQueue::FinishResult::kDuplicate) {
        ++retry_duplicate_snapshot_;
        traceExport(snapshot, "retry_duplicate", 0, history_size, 0, 0, 0.0);
      }
      return;
    }

    auto payload = std::make_shared<superlivo_c::FactorSnapshot>(snapshot);
    AttemptOutcome outcome = runClaimedAttempt(*claim, payload);
    traceAttemptExport(snapshot, &*claim, outcome);

    const char* completed_name = nullptr;
    if (outcome.result == SnapshotProcess::kPublished) {
      completed_name = claim->attempts > 0 ? "retry_published" : "published";
    } else if (outcome.result == SnapshotProcess::kFailed) {
      completed_name = "failed";
    }
    recordRetryEvents(outcome.events, completed_name);
  }

  void processRetryBatch(std::size_t max_batch = 2) {
    if (!retryActive()) return;
    std::vector<SnapshotClaimed> claims;
    std::vector<RetryQueue::Terminal> expired;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      expired = retry_queue_->expire(retryNow());
      for (const auto& event : expired) finalizeRetryPayloadLocked(event);
      claims = retry_queue_->claim(max_batch);
    }
    recordRetryEvents(expired);
    for (const auto& claim : claims) {
      SnapshotPtr snapshot;
      {
        std::lock_guard<std::mutex> lock(history_mutex_);
        snapshot = retry_snapshots_.acquire(claim).value_or(nullptr);
      }

      if (!snapshot) {
        std::vector<RetryQueue::Terminal> events;
        {
          std::lock_guard<std::mutex> lock(history_mutex_);
          events = retry_queue_->completeProcessing(
              claim, SnapshotProcess::kFailed, retryNow());
          for (const auto& event : events) finalizeRetryPayloadLocked(event);
        }
        recordRetryEvents(events, "missing_payload");
        continue;
      }

      AttemptOutcome outcome = runClaimedAttempt(claim, snapshot);
      traceAttemptExport(*snapshot, &claim, outcome);
      const char* completed_name = nullptr;
      if (outcome.result == SnapshotProcess::kPublished) {
        completed_name = "retry_published";
      } else if (outcome.result == SnapshotProcess::kFailed) {
        completed_name = "failed";
      }
      recordRetryEvents(outcome.events, completed_name);
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<superlivo_c::ParamSource> params_;
  std::shared_ptr<superlivo_c::VisualCPipeline> pipeline_;
  Eigen::Isometry3d T_ic_, T_lc_, T_il_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d frame_T_il_{Eigen::Isometry3d::Identity()};
  rclcpp::Publisher<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr factor_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<fast_livo_split_msgs::msg::LioFrame>::SharedPtr frame_sub_;
  std::function<void(fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr)>
      lio_frame_handler_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
  // Publication reservation and reset wait use publish_mutex_ ->
  // history_mutex_. Actual ROS publication and trace I/O are lock-free;
  // ordinary history updates take only history_mutex_.
  std::mutex publish_mutex_;
  std::condition_variable publish_cv_;
  std::size_t publish_in_flight_{0};
  bool reset_in_progress_{false};
  std::mutex history_mutex_;
  std::condition_variable history_cv_;
  uint64_t lio_history_generation_{0};
  uint64_t current_c_map_generation_{0};
  uint64_t last_c_snapshot_sequence_{0};
  bool has_c_snapshot_sequence_{false};
  std::atomic<uint64_t> c_sequence_restarts_{0};
  double metric_pose_wait_s_{0.0};
  double metric_pose_max_gap_s_{0.30};
  double metric_depth_ratio_min_{0.5};
  double metric_depth_ratio_max_{2.0};
  size_t metric_image_queue_capacity_{16};
  double metric_image_max_wait_s_{1.0};
  std::deque<PendingMetricImage> metric_image_queue_;
  uint64_t metric_image_queued_{0};
  uint64_t metric_image_released_{0};
  uint64_t metric_image_expired_{0};
  uint64_t metric_image_unavailable_{0};
  uint64_t metric_image_overflow_{0};
  uint64_t metric_image_reset_dropped_{0};
  std::deque<std::pair<double, Eigen::Isometry3d>> history_;
  std::deque<ScanFramePtr> scans_;
  std::unique_ptr<RetryQueue> retry_queue_;
  std::shared_ptr<const DepthContext> external_depth_context_;
  RetryPayloadStore retry_snapshots_;
  std::ofstream export_trace_;
  std::ofstream retry_trace_;
  std::ofstream external_depth_trace_;
  std::ofstream landmark_trace_;
  std::string retry_trace_path_;
  std::mutex export_trace_mutex_, retry_trace_mutex_, external_depth_trace_mutex_,
      landmark_trace_mutex_;
  std::atomic<uint64_t> latest_frame_sequence_{0};
  bool has_frame_extrinsic_{false};
  std::string frame_topic_, image_topic_, imu_topic_;
  std::string depth_source_{"lio_scan"};
  bool allow_vio_depth_{false};
  bool lio_metric_enabled_{false};
  bool retry_enabled_{true};
  std::string external_depth_mode_{"off"};
  double external_depth_max_scan_age_s_{0.20};
  double external_depth_radius_{2.0};
  double depth_radius_{4.0}, depth_min_m_{0.2}, depth_max_m_{80.0};
  double img_offset_{0.1}, max_age_{0.2};
  double fx_{646.78472}, fy_{646.65775}, cx_{313.456795}, cy_{261.399612};
  std::optional<int> image_width_, image_height_;
  uint32_t min_obs_{8};
  std::atomic<uint64_t> published_{0}, rejected_{0}, no_history_{0},
      missing_extrinsic_{0}, extrinsic_mismatch_{0}, depth_hit_{0},
      depth_miss_{0}, depth_inconsistent_{0}, future_snapshot_{0}, invalid_frame_{0},
      cloud_decode_failed_{0}, history_resets_{0}, duplicate_frame_{0},
      retry_duplicate_snapshot_{0};
  std::atomic<size_t> last_observations_{0};
};

}  // namespace

#ifndef VFA_EXPORTER_TESTING
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("c_factor_exporter");
  CExporter app(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
#endif

#else
#include <cstdio>
int main() {
  std::fprintf(stderr, "visual_factor_adapters built without C snapshot support\n");
  return 2;
}
#endif
