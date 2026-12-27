// Independent A visual-pipeline -> pose-delta factor exporter (D-side only).
// Reuses the unmodified superlivo_a::VisualPipeline and feeds it only LioFrame
// poses/world clouds, images and degeneracy signatures. No second LIO is run.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_common/degeneracy_signature.hpp"
#include "super_livo_visual_a/app/visual_pipeline_options.hpp"
#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"
#include "visual_factor_adapters/adapters.hpp"
#include "visual_factor_adapters/adapters_a.hpp"
#include "visual_factor_adapters/imu_pose_mapping.hpp"
#include "lio_frame_input.hpp"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

std::string visualParam(const std::string& name) {
  return "super_livo_visual." + name;
}

std::string defaultPublicationPath(const std::string& diagnostics_path) {
  if (diagnostics_path.empty()) return "";
  const std::size_t slash = diagnostics_path.find_last_of("/\\");
  const std::string directory = slash == std::string::npos
                                    ? std::string()
                                    : diagnostics_path.substr(0, slash + 1);
  return directory + "a_factor_publication.csv";
}

int64_t systemWallNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

class APipelineExporter {
 public:
  explicit APipelineExporter(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    auto opt = loadOptions();
    image_offset_ = opt.img_time_offset;
    pose_history_gap_ = opt.pose_history_max_gap_sec;
    factor_mode_ = param<std::string>(*node_, "a_export.factor_mode", "pose6d");
    if (factor_mode_ != "pose6d" && factor_mode_ != "reprojection") {
      throw std::invalid_argument("a_export.factor_mode must be pose6d or reprojection");
    }
    min_observations_ = static_cast<uint32_t>(std::max(
        1, param<int>(*node_, "a_export.min_observations",
                      opt.reproj.min_constraints)));
    require_a_accepted_ = param<bool>(
        *node_, "a_export.require_a_accepted", true);
    diagnostics_path_ = param<std::string>(
        *node_, "a_export.diagnostics_csv", "");
    factor_dump_path_ = param<std::string>(
        *node_, "a_export.factor_dump_csv", "");
    publication_path_ = param<std::string>(
        *node_, "a_export.publication_csv",
        defaultPublicationPath(diagnostics_path_));
    openDiagnostics();
    RCLCPP_INFO(node_->get_logger(),
                "A effective options: visual_localization=%d exposure_pose=%d "
                "eskf_inject=%d correction_export=%d queue_latency=%.3f "
                "history_gap=%.3f future_gap=%.3f wait_pose=%.3f "
                "debug=%d/%d factor_mode=%s min_obs=%u imu_prop=%d",
                opt.visual_localization_enabled ? 1 : 0,
                opt.use_exposure_pose ? 1 : 0,
                opt.eskf_inject_enabled ? 1 : 0,
                opt.pose_correction_export_enabled ? 1 : 0,
                opt.max_queue_latency, opt.pose_history_max_gap_sec,
                opt.max_future_pose_s, opt.wait_future_pose_s,
                opt.debug_enable ? 1 : 0, opt.debug_visual ? 1 : 0,
                factor_mode_.c_str(), min_observations_,
                opt.use_imu_propagation ? 1 : 0);

    factor_topic_ = param<std::string>(
        *node_, "split.factor_topic", "/lio/visual_factor");
    image_topic_ = param<std::string>(
        *node_, "split.image_topic", "/left_camera/image");
    frame_topic_ = param<std::string>(
        *node_, "split.frame_topic", "/lio/superlio/frame");
    max_age_ = param<double>(*node_, "split.max_factor_age_s", 0.20);
    sigma_rot_ = param<double>(*node_, "a.sigma_rot_rad", 0.0017);
    sigma_pos_ = param<double>(*node_, "a.sigma_pos_m", 0.005);
    quality_ = param<double>(*node_, "a.quality", 1.0);
    enable_body_color_ = param<bool>(*node_, "split.enable_body_color", false);
    enable_factors_ = param<bool>(*node_, "a_export.enable_factors", true);

    pipeline_ = std::make_shared<superlivo_a::VisualPipeline>(opt);
    if (enable_body_color_) {
      pipeline_->setColoredCloudCallback(
          [this](const std::vector<colorizer::ColoredPoint>& points, double) {
            size_t valid = 0;
            for (const auto& point : points) {
              if (point.quality > 0.0F) ++valid;
            }
            ++color_frames_;
            color_input_points_ += points.size();
            color_valid_points_ += valid;
            last_color_input_.store(points.size(), std::memory_order_relaxed);
            last_color_valid_.store(valid, std::memory_order_relaxed);
          });
    }
    pipeline_->setFactorCallback(
        [this](const superlivo_a::VisualPipeline::FactorSnapshot& snapshot) {
          onFactorSnapshot(snapshot);
        });
    pipeline_->setLogCallback([this](superlivo_a::VisualPipeline::LogLevel level,
                                     const std::string& msg) {
      if (level == superlivo_a::VisualPipeline::LogLevel::kError) {
        RCLCPP_ERROR(node_->get_logger(), "A-pipeline: %s", msg.c_str());
      } else if (level == superlivo_a::VisualPipeline::LogLevel::kWarn) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "A-pipeline: %s", msg.c_str());
      } else {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "A-pipeline: %s", msg.c_str());
      }
    });

    factor_pub_ = node_->create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
        factor_topic_, rclcpp::QoS(20).best_effort());
    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::QoS(20).best_effort(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(msg); });
    frame_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(20).best_effort(),
        [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr msg) {
          onFrame(msg);
        });
    degen_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/lio/degeneracy", rclcpp::QoS(20).best_effort(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
          superlivo_common::DegeneracySignature sig;
          if (sig.fromArray(msg->data)) pipeline_->submitDegeneracy(sig);
        });
    if (pipeline_->visualLocalizationEnabled() &&
        param<bool>(*node_, "a_export.use_imu_propagation", false)) {
      imu_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
          imu_propagation_topic_, rclcpp::QoS(imu_qos_depth_).best_effort(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
            onImuPropagation(msg);
          });
    }

    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      report();
    });
    export_thread_ = std::thread([this]() { exportLoop(); });

    RCLCPP_INFO(node_->get_logger(),
                "A pipeline factor exporter: image=%s frames=%s factors=%s "
                "(T_wl, eskf-inject delta mode)",
                image_topic_.c_str(), frame_topic_.c_str(), factor_topic_.c_str());
  }

  ~APipelineExporter() {
    running_.store(false, std::memory_order_relaxed);
    if (export_thread_.joinable()) export_thread_.join();
    if (pipeline_) {
      pipeline_->flush();
      pipeline_->shutdownAndSave();
      RCLCPP_INFO(node_->get_logger(), "A pipeline final: %s",
                  pipeline_->statsString().c_str());
    }
  }

 private:
  superlivo_a::VisualPipelineOptions loadOptions() {
    const bool body_color = param<bool>(*node_, "split.enable_body_color", false);
    const bool factors = param<bool>(*node_, "a_export.enable_factors", true);
    const double image_offset = param<double>(
        *node_, visualParam("img_time_offset"), 0.1);
    superlivo_a::VisualPipelineOptions opt;

    // Same parameter names/defaults as A's loadPipelineOptions, restricted to
    // the visual-localization path. Color/PCD parameters are intentionally
    // not loaded.
    opt.intrinsics.width = param<int>(*node_, visualParam("cam_width"), 640);
    opt.intrinsics.height = param<int>(*node_, visualParam("cam_height"), 512);
    opt.intrinsics.fx = param<double>(*node_, visualParam("cam_fx"), 646.78);
    opt.intrinsics.fy = param<double>(*node_, visualParam("cam_fy"), 646.66);
    opt.intrinsics.cx = param<double>(*node_, visualParam("cam_cx"), 313.46);
    opt.intrinsics.cy = param<double>(*node_, visualParam("cam_cy"), 261.40);
    opt.distortion = param<std::vector<double>>(
        *node_, visualParam("cam_d"),
        {-0.076160, 0.123001, -0.00113, 0.000251});
    opt.Rcl = param<std::vector<double>>(
        *node_, visualParam("Rcl"), {1, 0, 0, 0, 1, 0, 0, 0, 1});
    opt.Pcl = param<std::vector<double>>(
        *node_, visualParam("Pcl"), {0, 0, 0});
    opt.img_time_offset = image_offset;

    opt.klt.max_features = param<int>(*node_, visualParam("klt.max_features"), 150);
    opt.klt.pyramid_levels = param<int>(*node_, visualParam("klt.pyramid_levels"), 3);
    opt.klt.min_distance = param<double>(*node_, visualParam("klt.min_distance"), 10.0);
    opt.klt.fb_error_threshold =
        param<double>(*node_, visualParam("klt.fb_error_threshold"), 1.0);
    opt.klt.use_backward_check =
        param<bool>(*node_, visualParam("klt.use_backward_check"), false);
    opt.klt.min_track_length = param<int>(*node_, visualParam("klt.min_track_length"), 3);
    opt.klt.trace_window = param<int>(*node_, visualParam("klt.trace_window"), 5);
    opt.klt.use_fast = param<bool>(*node_, visualParam("klt.use_fast"), true);
    opt.klt.fast_threshold = param<int>(*node_, visualParam("klt.fast_threshold"), 20);
    opt.klt.quality_level =
        param<double>(*node_, visualParam("klt.quality_level"), 0.01);
    opt.klt.lk_window = param<int>(*node_, visualParam("klt.lk_window"), 21);
    opt.klt.crop_ratio = param<double>(*node_, visualParam("klt.crop_ratio"), 1.0);

    opt.depth.pixel_radius = param<int>(*node_, visualParam("depth.pixel_radius"), 3);
    opt.depth.search_radius =
        param<double>(*node_, visualParam("depth.search_radius"), 0.3);
    opt.depth.min_depth = param<double>(*node_, visualParam("depth.min_depth"), 0.5);
    opt.depth.max_depth = param<double>(*node_, visualParam("depth.max_depth"), 80.0);
    opt.depth.max_neighbors = param<int>(*node_, visualParam("depth.max_neighbors"), 5);
    opt.depth.anchor_window = param<int>(*node_, visualParam("depth.anchor_window"), 5);

    opt.reproj.huber_delta =
        param<double>(*node_, visualParam("reproj.huber_delta"), 1.0);
    opt.reproj.min_constraints =
        param<int>(*node_, visualParam("reproj.min_constraints"), 8);
    opt.reproj.max_pixel_error =
        param<double>(*node_, visualParam("reproj.max_pixel_error"), 8.0);
    opt.reproj.sigma_pix = param<double>(*node_, visualParam("reproj.sigma_pix"), 1.5);
    opt.reproj.sigma_anchor =
        param<double>(*node_, visualParam("reproj.sigma_anchor"), 0.05);

    opt.gate.min_tracked_features =
        param<int>(*node_, visualParam("gate.min_tracked_features"), 30);
    opt.gate.max_reprojection_rmse =
        param<double>(*node_, visualParam("gate.max_reprojection_rmse"), 2.0);
    opt.gate.min_spread = param<double>(*node_, visualParam("gate.min_spread"), 0.15);
    opt.gate.max_condition =
        param<double>(*node_, visualParam("gate.max_condition"), 1.0e3);
    opt.gate.assist_weight =
        param<double>(*node_, visualParam("gate.assist_weight"), 0.3);
    opt.gate.high_weight = param<double>(*node_, visualParam("gate.high_weight"), 0.8);
    opt.gate.assist_degeneracy =
        param<double>(*node_, visualParam("gate.assist_degeneracy"), 0.3);
    opt.gate.high_degeneracy =
        param<double>(*node_, visualParam("gate.high_degeneracy"), 0.7);
    opt.gate_cond_lo = param<double>(
        *node_, visualParam("gate.cond_lo"), superlivo_common::DegeneracyScale{}.cond_lo);
    opt.gate_cond_hi = param<double>(
        *node_, visualParam("gate.cond_hi"), superlivo_common::DegeneracyScale{}.cond_hi);
    opt.degen_timeout = param<double>(
        *node_, visualParam("gate.degen_timeout"),
        superlivo_common::DegeneracyScale{}.timeout_sec);

    opt.update.enable = param<bool>(*node_, visualParam("update.enable"), true);
    opt.update.max_dx_norm =
        param<double>(*node_, visualParam("update.max_dx_norm"), 0.5);
    opt.update.prior_rot_sigma =
        param<double>(*node_, visualParam("update.prior_rot_sigma"), 0.02);
    opt.update.prior_pos_sigma =
        param<double>(*node_, visualParam("update.prior_pos_sigma"), 0.05);
    opt.update.directional_prior_en =
        param<bool>(*node_, visualParam("update.directional_prior_en"), true);
    opt.update.prior_pos_sigma_healthy =
        param<double>(*node_, visualParam("update.prior_pos_sigma_healthy"), 0.005);
    opt.update.prior_pos_sigma_degen =
        param<double>(*node_, visualParam("update.prior_pos_sigma_degen"), 1.0);
    opt.offset_decay_en =
        param<bool>(*node_, visualParam("update.offset_decay_en"), true);
    opt.offset_decay_rate =
        param<double>(*node_, visualParam("update.offset_decay_rate"), 1.0);
    opt.reinject = param<bool>(*node_, visualParam("update.reinject"), false);
    opt.use_exposure_pose =
        param<bool>(*node_, visualParam("visual.use_exposure_pose"), true);
    opt.max_future_pose_s = param<double>(
        *node_, visualParam("visual.max_future_pose_s"), 0.15);
    opt.wait_future_pose_s = param<double>(
        *node_, "a_export.wait_future_pose_s", 0.25);
    opt.max_pending_visual_images = static_cast<std::size_t>(std::max(
        1, param<int>(*node_, "a_export.max_pending_visual_images", 8)));
    opt.use_imu_propagation =
        param<bool>(*node_, "a_export.use_imu_propagation", false);
    imu_propagation_topic_ = param<std::string>(
        *node_, "a_export.imu_propagation_topic", "/LIVO2/imu_propagate");
    imu_propagation_body_ = param<std::string>(
        *node_, "a_export.imu_propagation_body", "imu");
    if (imu_propagation_body_ != "imu" && imu_propagation_body_ != "lidar") {
      throw std::invalid_argument(
          "a_export.imu_propagation_body must be imu or lidar");
    }
    imu_stamp_offset_s_ =
        param<double>(*node_, "a_export.imu_propagation_stamp_offset_s", 0.0);
    imu_max_age_s_ =
        param<double>(*node_, "a_export.imu_propagation_max_age_s", 0.5);
    imu_qos_depth_ = static_cast<std::size_t>(std::max(
        1, param<int>(*node_, "a_export.imu_propagation_qos_depth", 20)));
    opt.debug_enable = param<bool>(*node_, visualParam("debug.enable"), false);
    opt.debug_visual = opt.debug_enable &&
        param<bool>(*node_, visualParam("debug.visual"), false);
    opt.debug_pose = opt.debug_enable &&
        param<bool>(*node_, visualParam("debug.pose"), false);
    opt.debug_timing = opt.debug_enable &&
        param<bool>(*node_, visualParam("debug.timing"), false);
    opt.pose_history_max_gap_sec = param<double>(
        *node_, "a_export.pose_history_max_gap_s", 1.5);
    // The D host consumes the final A decision. Keep standalone callback
    // timing unchanged and record accepted/dx after VisualUpdate.
    opt.factor_snapshot_after_update = true;

    opt.visual_decimate = param<int>(*node_, visualParam("visual.decimate"), 1);
    opt.max_queue_latency =
        param<double>(*node_, visualParam("visual.max_queue_latency"), 0.5);

    applyCalibration(opt);

    // This host publishes each newly accepted incremental correction to the
    // external D-side ESKF. A's persistent-offset/reinject paths must not also
    // accumulate it internally. Color and file outputs are disabled.
    if (body_color) {
      // Reuse A's complete parameter loader so PCD output, quality gates,
      // shard cadence and color diagnostics match standalone A. The factor
      // path can remain active independently; no second LIO is created.
      opt = superlivo_a::ros::loadPipelineOptions(*node_);
      applyCalibration(opt);
      opt.img_time_offset = image_offset;
      opt.runtime_mode = "production";
      opt.visual_localization_enabled = factors;
      opt.update.enable = factors;
      opt.eskf_inject_enabled = false;
      opt.pose_correction_export_enabled = factors;
      opt.external_pose_baseline = true;
      opt.reinject = false;
      opt.pose_history_max_gap_sec = param<double>(
          *node_, "a_export.pose_history_max_gap_s", 1.5);
      opt.max_future_pose_s = param<double>(
          *node_, visualParam("visual.max_future_pose_s"), 0.15);
      opt.wait_future_pose_s = param<double>(
          *node_, "a_export.wait_future_pose_s", 0.25);
      opt.max_pending_visual_images = static_cast<std::size_t>(std::max(
          1, param<int>(*node_, "a_export.max_pending_visual_images", 8)));
      opt.factor_snapshot_after_update = true;
      return opt;
    }

    opt.runtime_mode = "visual-debug";
    opt.visual_localization_enabled = true;
    opt.eskf_inject_enabled = true;
    opt.pose_correction_export_enabled = true;
    opt.external_pose_baseline = true;
    // The move YAML ships update.enable=false for color-only experiments.
    // A factor exporter cannot produce corrections without the visual update.
    // All quality/reprojection gates remain at the selected YAML values.
    opt.update.enable = true;
    opt.reinject = false;
    opt.color_output_enabled = false;
    opt.color_feature_pose_refine = false;
    opt.texture_refine = false;
    opt.pose_output_en = false;
    opt.img_save_en = false;
    opt.timing_en = false;
    opt.save_uncolored = false;
    opt.save_highlight = false;
    opt.save_frame_jpg = false;
    opt.pcd_save_interval_frames = 0;
    opt.pcd_shard_interval_sec = 0.0;
    return opt;
  }

  void applyCalibration(superlivo_a::VisualPipelineOptions& opt) {
    std::string intrinsic_path = param<std::string>(
        *node_, "calib.camera_intrinsic_yaml", "");
    if (intrinsic_path.empty()) {
      intrinsic_path = param<std::string>(
          *node_, visualParam("calib.camera_intrinsic_yaml"), "");
    }
    std::string fast_path = param<std::string>(
        *node_, "calib.fast_calib_result", "");
    if (fast_path.empty()) {
      fast_path = param<std::string>(
          *node_, visualParam("calib.fast_calib_result"), "");
    }

    superlivo_common::CalibrationData intrinsic;
    superlivo_common::CalibrationData fast;
    std::string err;
    if (!intrinsic_path.empty() &&
        !superlivo_common::loadCameraIntrinsic(intrinsic_path, intrinsic, err)) {
      RCLCPP_WARN(node_->get_logger(),
                  "A pipeline intrinsic calibration: %s; using YAML intrinsics",
                  err.c_str());
    }
    if (!fast_path.empty() &&
        !superlivo_common::loadFastCalib(fast_path, fast, err)) {
      RCLCPP_WARN(node_->get_logger(),
                  "A pipeline fast calibration: %s; using YAML extrinsics",
                  err.c_str());
    }

    const auto calib = superlivo_common::mergeCalibration(intrinsic, fast);
    if (calib.has_intrinsics) {
      if (calib.width > 0) opt.intrinsics.width = calib.width;
      if (calib.height > 0) opt.intrinsics.height = calib.height;
      opt.intrinsics.fx = calib.fx;
      opt.intrinsics.fy = calib.fy;
      opt.intrinsics.cx = calib.cx;
      opt.intrinsics.cy = calib.cy;
      if (!calib.distortion.empty()) opt.distortion = calib.distortion;

      // A's YAML stores the actual operating resolution and scaled K. Do not
      // apply a second 0.5 when its cam_width already equals the calibration
      // width (move=1280; Retail=640 while calibration is 1280).
      const int yaml_width = param<int>(*node_, visualParam("cam_width"), 0);
      const int yaml_height = param<int>(*node_, visualParam("cam_height"), 0);
      const double scale =
          (yaml_width > 0 && calib.width > 0 && yaml_width == calib.width)
              ? 1.0
              : param<double>(*node_, visualParam("scale"), 0.5);
      if (scale > 0.0 && scale != 1.0) {
        opt.intrinsics.fx *= scale;
        opt.intrinsics.fy *= scale;
        opt.intrinsics.cx *= scale;
        opt.intrinsics.cy *= scale;
        opt.intrinsics.width = static_cast<int>(calib.width * scale);
        opt.intrinsics.height = static_cast<int>(calib.height * scale);
      } else if (yaml_width > 0 && yaml_height > 0) {
        opt.intrinsics.width = yaml_width;
        opt.intrinsics.height = yaml_height;
      }
      RCLCPP_INFO(node_->get_logger(),
                  "A pipeline intrinsics from calibration (scale=%.3f): "
                  "%dx%d fx=%.3f fy=%.3f cx=%.3f cy=%.3f",
                  scale, opt.intrinsics.width, opt.intrinsics.height,
                  opt.intrinsics.fx, opt.intrinsics.fy,
                  opt.intrinsics.cx, opt.intrinsics.cy);
    }

    if (calib.has_extrinsics && calib.Rcl.size() == 9 && calib.Pcl.size() == 3) {
      opt.Rcl = calib.Rcl;
      opt.Pcl = calib.Pcl;
      RCLCPP_INFO(node_->get_logger(), "A pipeline extrinsics from fast calibration");
    } else if (calib.has_extrinsics) {
      RCLCPP_WARN(node_->get_logger(),
                  "A pipeline calibration has incomplete Rcl/Pcl; using YAML extrinsics");
    }
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    try {
      cv::Mat bgr;
      std::shared_ptr<const void> keepalive;
      if (msg->encoding == sensor_msgs::image_encodings::BGR8) {
        // A adds img_time_offset internally. Submit the raw header stamp and
        // keep the ROS message alive for a zero-copy shallow cv::Mat.
        bgr = cv::Mat(static_cast<int>(msg->height), static_cast<int>(msg->width),
                      CV_8UC3, const_cast<uint8_t*>(msg->data.data()), msg->step);
        keepalive = msg;
      } else {
        auto converted = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        if (!converted || converted->image.empty()) return;
        bgr = converted->image;
      }
      if (bgr.empty()) return;
      const double raw_stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
      pipeline_->submitImage(bgr, raw_stamp, keepalive);
      ++images_;
      last_image_raw_.store(raw_stamp, std::memory_order_relaxed);
      last_image_pose_.store(raw_stamp + image_offset_,
                             std::memory_order_relaxed);
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "A pipeline image decode: %s", e.what());
    }
  }

  void onImuPropagation(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    ++imu_messages_;
    Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
    const auto& q = msg->pose.pose.orientation;
    const auto& p = msg->pose.pose.position;
    T_wi.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    T_wi.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    if (!T_wi.matrix().allFinite()) {
      ++imu_invalid_;
      return;
    }
    Eigen::Matrix4d T_il = Eigen::Matrix4d::Identity();
    {
      std::lock_guard<std::mutex> lock(extrinsic_mutex_);
      if (!have_T_il_) {
        ++imu_missing_extrinsic_;
        return;
      }
      T_il = T_il_;
    }
    const Eigen::Matrix4d T_wl =
        visual_factor_adapters::propagatedLidarPose(
            T_wi.matrix(), T_il, imu_propagation_body_);
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp) +
                         imu_stamp_offset_s_;
    const double latest_lio = latest_frame_stamp_.load(std::memory_order_relaxed);
    if (!std::isfinite(stamp) ||
        (latest_lio > 0.0 && latest_lio - stamp > imu_max_age_s_)) {
      ++imu_stale_;
      return;
    }
    pipeline_->submitImuPropagation(T_wl, stamp);
    last_imu_stamp_.store(stamp, std::memory_order_relaxed);
  }

  void onFrame(const fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr& msg) {
    std::string error;
    if (!fast_livo_split::validateFrame(*msg, error)) {
      ++invalid_frames_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "A pipeline invalid LioFrame: %s", error.c_str());
      return;
    }

    const double stamp = fast_livo_split::framePoseTime(*msg);
    latest_frame_stamp_.store(stamp, std::memory_order_relaxed);
    latest_frame_sequence_.store(msg->sequence, std::memory_order_relaxed);
    if (msg->state.has_extrinsic_il && msg->state.extrinsic_il.size() == 16) {
      Eigen::Matrix4d T_il;
      for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
          T_il(row, col) = msg->state.extrinsic_il[row * 4 + col];
        }
      }
      if (T_il.allFinite()) {
        std::lock_guard<std::mutex> lock(extrinsic_mutex_);
        T_il_ = T_il;
        have_T_il_ = true;
      }
    }
    Eigen::Isometry3d T_wl;
    if (!std::isfinite(stamp) ||
        !visual_factor_adapters::frameLidarPose(*msg, T_wl, error)) {
      ++invalid_frames_;
      return;
    }
    pipeline_->submitOdom(T_wl.matrix(), stamp);
    last_frame_stamp_.store(stamp, std::memory_order_relaxed);

    // #region debug-point A: post-update vs propagated scan-end pose evidence
    if (!diagnostics_path_.empty()) {
      std::string trace_path = diagnostics_path_;
      const std::size_t slash = trace_path.find_last_of("/\\");
      if (slash != std::string::npos) {
        trace_path = trace_path.substr(0, slash + 1) + "a_lio_input_trace.csv";
        std::ofstream trace(trace_path, std::ios::app);
        if (trace.is_open()) {
          static std::size_t input_trace_rows = 0;
          if (input_trace_rows++ == 0) {
            trace << std::setprecision(17)
                  << "sequence,stamp,scan_beg,scan_end,image_time,has_prop,"
                     "post_minus_prop_mm,post_minus_prop_deg,"
                     "tx,ty,tz,prop_tx,prop_ty,prop_tz,post_prop_rvx,post_prop_rvy,"
                     "post_prop_rvz,body_points,world_points,"
                     "wall_body_n,wall_bx,wall_by,wall_bz,"
                     "early_n,early_curv_ms,early_bx,early_by,early_bz,"
                     "late_n,late_curv_ms,late_bx,late_by,late_bz,"
                     "curv_min,curv_max,curv_desc_inversions,curv_rows\n";
          }
          double dp_mm = -1.0, dr_deg = -1.0;
          Eigen::Vector3d dp_world = Eigen::Vector3d::Zero();
          Eigen::Vector3d dr_world = Eigen::Vector3d::Zero();
          Eigen::Isometry3d T_prop = T_wl;
          if (msg->state.has_propagated_state) {
            T_prop = fast_livo_split::fromMsg(msg->state.propagated_pose);
            if (T_prop.matrix().allFinite()) {
              const Eigen::Matrix3d dR =
                  T_wl.linear() * T_prop.linear().transpose();
              dp_world = T_wl.translation() - T_prop.translation();
              Eigen::AngleAxisd aa(dR);
              dr_world = aa.axis() * aa.angle();
              dp_mm = dp_world.norm() * 1000.0;
              dr_deg = aa.angle() * 180.0 / M_PI;
            }
          }
          std::size_t wall_n = 0;
          Eigen::Vector3d wall_body_sum = Eigen::Vector3d::Zero();
          struct WallTimeBin {
            std::size_t n = 0;
            double curvature_sum = 0.0;
            Eigen::Vector3d body_sum = Eigen::Vector3d::Zero();
          } early, late;
          if (!msg->body_cloud.data.empty()) {
            pcl::PointCloud<pcl::PointXYZINormal> body_cloud;
            pcl::fromROSMsg(msg->body_cloud, body_cloud);
            if (!body_cloud.empty()) {
              const Eigen::Vector3d normal(0.999484, 0.046510, 0.000184);
              std::vector<float> wall_curvatures;
              for (const auto& pcl_p : body_cloud.points) {
                const Eigen::Vector3d p(pcl_p.x, pcl_p.y, pcl_p.z);
                const Eigen::Vector3d pw = T_wl * p;
                if (pw.y() < -6.6 || pw.y() > -0.1 || pw.z() < 0.88 ||
                    pw.z() > 2.08 || std::abs(pw.x() - 4.97356) > 0.45) {
                  continue;
                }
                const double d = (pw - Eigen::Vector3d(4.97356, 0, 0)).dot(normal);
                if (std::abs(d) < 0.25) {
                  ++wall_n;
                  wall_body_sum += p;
                  if (std::isfinite(pcl_p.curvature)) {
                    wall_curvatures.push_back(pcl_p.curvature);
                  }
                }
              }
              if (!wall_curvatures.empty()) {
                std::sort(wall_curvatures.begin(), wall_curvatures.end());
                const float median_curv =
                    wall_curvatures[wall_curvatures.size() / 2];
                for (const auto& pcl_p : body_cloud.points) {
                  if (!std::isfinite(pcl_p.curvature)) continue;
                  const Eigen::Vector3d p(pcl_p.x, pcl_p.y, pcl_p.z);
                  const Eigen::Vector3d pw = T_wl * p;
                  if (pw.y() < -6.6 || pw.y() > -0.1 || pw.z() < 0.88 ||
                      pw.z() > 2.08 || std::abs(pw.x() - 4.97356) > 0.45) {
                    continue;
                  }
                  const double d =
                      (pw - Eigen::Vector3d(4.97356, 0, 0)).dot(normal);
                  if (std::abs(d) >= 0.25) continue;
                  WallTimeBin& bin =
                      pcl_p.curvature <= median_curv ? early : late;
                  ++bin.n;
                  bin.curvature_sum += pcl_p.curvature;
                  bin.body_sum += p;
                }
              }
            }
          }
          Eigen::Vector3d wall_b = Eigen::Vector3d::Zero();
          if (wall_n > 0) wall_b = wall_body_sum / static_cast<double>(wall_n);
          const auto bin_center = [](const WallTimeBin& b, int index) {
            if (!b.n) return 0.0;
            if (index == 0) return b.curvature_sum / static_cast<double>(b.n);
            return b.body_sum[index - 1] / static_cast<double>(b.n);
          };
          trace << std::setprecision(17) << msg->sequence << ',' << stamp << ','
                << msg->scan_beg_time << ',' << msg->scan_end_time << ','
                << msg->image_time << ','
                << (msg->state.has_propagated_state ? 1 : 0) << ',' << dp_mm << ','
                << dr_deg << ',' << T_wl.translation().x() << ','
                << T_wl.translation().y() << ',' << T_wl.translation().z() << ','
                << T_prop.translation().x() << ',' << T_prop.translation().y() << ','
                << T_prop.translation().z() << ',' << dr_world.x() << ','
                << dr_world.y() << ',' << dr_world.z() << ',' << msg->body_cloud.width
                << ',' << msg->points.size() << ',' << wall_n << ',' << wall_b.x()
                << ',' << wall_b.y() << ',' << wall_b.z() << ',' << early.n << ','
                << bin_center(early, 0) << ',' << bin_center(early, 1) << ','
                << bin_center(early, 2) << ',' << bin_center(early, 3) << ','
                << late.n << ',' << bin_center(late, 0) << ','
                << bin_center(late, 1) << ',' << bin_center(late, 2) << ','
                << bin_center(late, 3) << '\n';
        }
      }
    }
    // #endregion debug-point A

    if (enable_body_color_ && !msg->body_cloud.data.empty()) {
      std::vector<Eigen::Vector3f> body_points;
      std::string body_error;
      const std::size_t n = visual_factor_adapters::decodeBodyPoints(
          msg->body_cloud, body_points, body_error);
      if (n > 0) {
        // FL2 already motion-compensated these points into the LiDAR frame.
        pipeline_->submitBodyCloud(body_points, stamp);
        ++body_clouds_;
        last_body_points_.store(n, std::memory_order_relaxed);
      } else {
        ++body_cloud_failures_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "A body-cloud decode failed: %s", body_error.c_str());
      }
    }

    if (msg->has_world_cloud) {
      std::vector<superlivo_a::LidarWorldPoint> points;
      points.reserve(msg->points.size());
      for (const auto& src : msg->points) {
        superlivo_a::LidarWorldPoint p;
        p.xyz = Eigen::Vector3d(src.point_w.x, src.point_w.y, src.point_w.z);
        if (!p.xyz.allFinite()) continue;
        p.has_normal = src.has_normal;
        p.normal = Eigen::Vector3d(src.normal.x, src.normal.y, src.normal.z);
        p.has_covariance = src.has_covariance && src.covariance.size() == 9;
        if (p.has_covariance) {
          for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
              p.covariance(r, c) = src.covariance[r * 3 + c];
        }
        points.push_back(p);
      }
      if (points.empty()) {
        // Compatibility with older frames that carry XYZ only in world_cloud.
        fast_livo_split::CloudI cloud;
        std::string cloud_error;
        if (fast_livo_split::fromCloudMsg(msg->world_cloud, cloud, &cloud_error)) {
          for (const auto& p : cloud.points) {
            if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
              superlivo_a::LidarWorldPoint lp;
              lp.xyz = Eigen::Vector3d(p.x, p.y, p.z);
              points.push_back(lp);
            }
          }
        }
      }
      pipeline_->submitLidarWorldPoints(points);
      ++world_clouds_;
    }

    if (msg->has_degeneracy) {
      const auto sig = visual_factor_adapters::degeneracyFromFrame(*msg);
      if (sig.valid()) pipeline_->submitDegeneracy(sig);
    }
  }

  static std::string csvNumber(double value) {
    if (!std::isfinite(value)) return "";
    std::ostringstream out;
    out << std::setprecision(17) << value;
    return out.str();
  }

  static std::string csvInt(int value) {
    return value < 0 ? std::string() : std::to_string(value);
  }

  static std::string csvLong(long value) {
    return value < 0 ? std::string() : std::to_string(value);
  }

  void openDiagnostics() {
    if (!diagnostics_path_.empty()) {
      diagnostics_.open(diagnostics_path_, std::ios::out | std::ios::trunc);
      if (diagnostics_) {
        diagnostics_ << std::setprecision(17)
          << "sequence,image_stamp,exposure_stamp,valid,obs,"
             "pose_ok,pose_clamped,pose_oldest,pose_newest,pose_gap_limit,"
             "tracked,detected,depth_valid,depth_local_map,depth_sweep,"
             "depth_recent_anchor,reproj_candidates,reproj_pixel_outliers,"
             "reproj_blocks,gate_mode_enum,gate_reason_text,gate_weight,spread,rmse,"
             "bias_px,condition,degeneracy,update_accepted,update_dx_rot,"
             "update_dx_pos,published,export_status,"
             "pose_source,imu_lookup,pose_newest_propagated,"
             "image_queue_wait_ms,image_process_ms,depth_missing,behind_camera,"
             "pixel_outlier_local_map,pixel_outlier_sweep,"
             "pixel_outlier_recent_anchor,H_norm,H_eig_min,H_eig_max,b_norm,"
             "predicted_dx_rot,predicted_dx_pos,"
             "local_map_queries,sweep_queries,recent_lookups,"
             "candidates_local_map,candidates_sweep,"
             "consistency_rejected_local_map,consistency_rejected_sweep,"
             "recent_cache_miss,recent_stale,recent_out_of_depth,"
             "returned_blocks_local_map,returned_blocks_sweep,"
             "returned_blocks_recent_anchor,"
             "model_variance_samples_local_map,model_variance_samples_sweep,"
             "model_variance_samples_recent_anchor,"
             "model_variance_mean_local_map,model_variance_mean_sweep,"
             "model_variance_mean_recent_anchor,"
             "anchor_age_median_recent_image_frames,"
             "depth_association_frame_a_image,"
             "anchor_frame_median_recent_a_image,"
             "anchor_exposure_stamp_median_recent,"
             "anchor_age_s_median_recent,"
             "transported_lidar_normal_available,"
             "transported_lidar_covariance_available\n";
      }
    }
    if (!factor_dump_path_.empty()) {
      factor_dump_.open(factor_dump_path_, std::ios::out | std::ios::trunc);
      if (factor_dump_) {
        factor_dump_ << std::setprecision(17)
          << "sequence,image_stamp,exposure_stamp,host_lio_stamp,"
             "lio_sequence,quality,fx,fy,cx,cy,"
             "T_wl_raw_00,T_wl_raw_01,T_wl_raw_02,T_wl_raw_03,"
             "T_wl_raw_10,T_wl_raw_11,T_wl_raw_12,T_wl_raw_13,"
             "T_wl_raw_20,T_wl_raw_21,T_wl_raw_22,T_wl_raw_23,"
             "T_wl_raw_30,T_wl_raw_31,T_wl_raw_32,T_wl_raw_33,"
             "T_wl_00,T_wl_01,T_wl_02,T_wl_03,"
             "T_wl_10,T_wl_11,T_wl_12,T_wl_13,"
             "T_wl_20,T_wl_21,T_wl_22,T_wl_23,"
             "T_wl_30,T_wl_31,T_wl_32,T_wl_33,"
             "T_lc_00,T_lc_01,T_lc_02,T_lc_03,"
             "T_lc_10,T_lc_11,T_lc_12,T_lc_13,"
             "T_lc_20,T_lc_21,T_lc_22,T_lc_23,"
             "T_lc_30,T_lc_31,T_lc_32,T_lc_33,"
             "observation_index,feature_id,p_w_x,p_w_y,p_w_z,u,v,"
             "variance,weight,valid,a_snapshot_sequence\n";
      }
    }
    if (!publication_path_.empty()) {
      publication_.open(publication_path_, std::ios::out | std::ios::trunc);
      if (publication_) {
        publication_ << "factor_sequence,exposure_stamp,lio_sequence,"
                        "publish_wall_ns,factor_mode\n";
      } else {
        RCLCPP_WARN(node_->get_logger(),
                    "无法创建 A 因子发布时间 CSV: %s",
                    publication_path_.c_str());
      }
    }
  }

  void recordPublication(uint64_t sequence, double exposure_stamp,
                         int64_t publish_wall_ns) {
    if (!publication_) return;
    std::lock_guard<std::mutex> lock(diagnostics_mutex_);
    publication_ << sequence << ',' << csvNumber(exposure_stamp) << ','
                 << latest_frame_sequence_.load(std::memory_order_relaxed) << ','
                 << publish_wall_ns << ',' << factor_mode_ << '\n';
    publication_.flush();
  }

  void onFactorSnapshot(const superlivo_a::VisualPipeline::FactorSnapshot& snapshot) {
    ++snapshots_;
    tracked_observations_ += snapshot.observations.size();
    if (snapshot.valid) ++valid_snapshots_;
    last_snapshot_observations_.store(snapshot.observations.size(),
                                      std::memory_order_relaxed);
    bool published = false;
    std::string export_status = "not_selected";
    uint64_t factor_sequence = 0;
    const bool a_gate_passed = snapshot.diagnostics.update_accepted == 1 ||
        (!require_a_accepted_ && snapshot.diagnostics.update_accepted != 0);
    if (enable_factors_ && factor_mode_ == "reprojection" && snapshot.valid &&
        a_gate_passed) {
      factor_sequence = ++sequence_;
      auto factor = visual_factor_adapters::factorFromA(
          snapshot, latest_frame_sequence_.load(std::memory_order_relaxed),
          latest_frame_stamp_.load(std::memory_order_relaxed), factor_sequence,
          snapshot.quality, max_age_, min_observations_);
      const int64_t publish_wall_ns = systemWallNs();
      factor_pub_->publish(factor);
      ++published_;
      recordPublication(factor_sequence, snapshot.exposure_stamp, publish_wall_ns);
      published = true;
      export_status = "published";
      dumpFactor(snapshot, factor_sequence);
    } else if (factor_mode_ == "reprojection") {
      if (!enable_factors_) {
        export_status = "factors_disabled";
      } else if (!snapshot.valid) {
        export_status = "invalid_or_empty";
      } else if (!a_gate_passed) {
        export_status = "a_gate_rejected";
      }
    }
    if (diagnostics_) {
      const auto& d = snapshot.diagnostics;
      std::lock_guard<std::mutex> lock(diagnostics_mutex_);
      diagnostics_ << snapshot.sequence << ',' << csvNumber(snapshot.stamp) << ','
                   << csvNumber(snapshot.exposure_stamp) << ','
                   << (snapshot.valid ? 1 : 0)
                   << ',' << snapshot.observations.size()
                   << ',' << csvInt(d.pose_ok) << ',' << csvInt(d.pose_clamped)
                   << ',' << csvNumber(d.pose_oldest) << ',' << csvNumber(d.pose_newest)
                   << ',' << csvNumber(d.pose_history_gap_limit)
                   << ',' << csvInt(d.tracked) << ',' << csvInt(d.detected)
                   << ',' << csvInt(d.depth_valid) << ',' << csvInt(d.depth_local_map)
                   << ',' << csvInt(d.depth_sweep) << ',' << csvInt(d.depth_recent_anchor)
                   << ',' << csvInt(d.reprojection_candidates)
                   << ',' << csvInt(d.reprojection_rejected_pixel)
                   << ',' << csvInt(d.reprojection_blocks)
                   << ',' << csvInt(d.gate_mode) << ",\"" << d.gate_reason << "\","
                   << csvNumber(d.gate_weight) << ',' << csvNumber(d.spread)
                   << ',' << csvNumber(d.rmse) << ',' << csvNumber(d.bias_px)
                   << ',' << csvNumber(d.condition) << ',' << csvNumber(d.degeneracy)
                   << ',' << csvInt(d.update_accepted) << ','
                   << csvNumber(d.update_dx_rot) << ',' << csvNumber(d.update_dx_pos)
                   << ',' << (published ? 1 : 0) << ",\"" << export_status << '"'
                   << ',' << csvInt(d.pose_source) << ',' << csvInt(d.imu_lookup)
                   << ',' << csvNumber(d.pose_newest_propagated)
                   << ',' << csvNumber(d.image_queue_wait_ms)
                   << ',' << csvNumber(d.image_process_ms)
                   << ',' << csvInt(d.depth_missing) << ',' << csvInt(d.behind_camera)
                   << ',' << csvInt(d.pixel_outlier_local_map)
                   << ',' << csvInt(d.pixel_outlier_sweep)
                   << ',' << csvInt(d.pixel_outlier_recent_anchor)
                   << ',' << csvNumber(d.H_norm) << ',' << csvNumber(d.H_eig_min)
                   << ',' << csvNumber(d.H_eig_max) << ',' << csvNumber(d.b_norm)
                   << ',' << csvNumber(d.predicted_dx_rot)
                   << ',' << csvNumber(d.predicted_dx_pos)
                   << ',' << csvInt(d.local_map_queries)
                   << ',' << csvInt(d.sweep_queries)
                   << ',' << csvInt(d.recent_lookups)
                   << ',' << csvInt(d.candidates_local_map)
                   << ',' << csvInt(d.candidates_sweep)
                   << ',' << csvInt(d.consistency_rejected_local_map)
                   << ',' << csvInt(d.consistency_rejected_sweep)
                   << ',' << csvInt(d.recent_cache_miss)
                   << ',' << csvInt(d.recent_stale)
                   << ',' << csvInt(d.recent_out_of_depth)
                   << ',' << csvInt(d.returned_blocks_local_map)
                   << ',' << csvInt(d.returned_blocks_sweep)
                   << ',' << csvInt(d.returned_blocks_recent_anchor)
                   << ',' << csvInt(d.variance_samples_local_map)
                   << ',' << csvInt(d.variance_samples_sweep)
                   << ',' << csvInt(d.variance_samples_recent_anchor)
                   << ',' << csvNumber(d.variance_mean_local_map)
                   << ',' << csvNumber(d.variance_mean_sweep)
                   << ',' << csvNumber(d.variance_mean_recent_anchor)
                   << ',' << csvNumber(d.anchor_age_median_recent)
                   << ',' << csvLong(d.depth_association_frame)
                   << ',' << csvNumber(d.anchor_frame_median_recent)
                   << ',' << csvNumber(d.anchor_exposure_stamp_median_recent)
                   << ',' << csvNumber(d.anchor_age_s_median_recent)
                   << ',' << csvInt(d.lidar_normal_available)
                   << ',' << csvInt(d.lidar_covariance_available) << '\n';
      diagnostics_.flush();
    }
  }

  void dumpFactor(const superlivo_a::VisualPipeline::FactorSnapshot& snapshot,
                  uint64_t sequence) {
    if (!factor_dump_) return;
    std::lock_guard<std::mutex> lock(diagnostics_mutex_);
    for (size_t i = 0; i < snapshot.observations.size(); ++i) {
      const auto& o = snapshot.observations[i];
      factor_dump_ << sequence << ',' << csvNumber(snapshot.stamp) << ','
                   << csvNumber(snapshot.exposure_stamp) << ','
                   << csvNumber(latest_frame_stamp_.load(std::memory_order_relaxed)) << ','
                   << latest_frame_sequence_.load(std::memory_order_relaxed) << ','
                   << csvNumber(snapshot.quality) << ','
                   << csvNumber(snapshot.fx) << ',' << csvNumber(snapshot.fy) << ','
                   << csvNumber(snapshot.cx) << ',' << csvNumber(snapshot.cy);
      for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
          factor_dump_ << ',' << csvNumber(snapshot.T_wl_raw(row, col));
      for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
          factor_dump_ << ',' << csvNumber(snapshot.T_wl(row, col));
      for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
          factor_dump_ << ',' << csvNumber(snapshot.T_lc(row, col));
      factor_dump_ << ',' << i << ',' << o.feature_id << ','
                   << csvNumber(o.p_world.x()) << ',' << csvNumber(o.p_world.y())
                   << ',' << csvNumber(o.p_world.z()) << ',' << csvNumber(o.uv.x())
                   << ',' << csvNumber(o.uv.y()) << ',' << csvNumber(o.variance)
                   << ',' << csvNumber(o.weight) << ',' << (o.valid ? 1 : 0)
                   << ',' << snapshot.sequence << '\n';
    }
    factor_dump_.flush();
  }

  void exportLoop() {
    while (enable_factors_ && factor_mode_ == "pose6d" && running_.load(std::memory_order_relaxed) && rclcpp::ok()) {
      double stamp = 0.0;
      Eigen::Matrix4d T_delta = Eigen::Matrix4d::Identity();
      if (!pipeline_->takeCorrection(stamp, T_delta)) {
        ++no_correction_;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      if (!std::isfinite(stamp) || !T_delta.allFinite()) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "A pipeline rejected non-finite correction");
        continue;
      }

      Eigen::Isometry3d T;
      T.matrix() = T_delta;
      const Eigen::AngleAxisd aa(T.linear());
      const double dr = aa.angle();
      const double dp = T.translation().norm();
      if (!std::isfinite(dr) || !std::isfinite(dp)) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "A pipeline rejected invalid correction rotation");
        continue;
      }

      const uint64_t factor_sequence = ++sequence_;
      auto factor = visual_factor_adapters::fromPoseDelta(
          stamp, T, sigma_rot_, sigma_pos_, max_age_, quality_, factor_sequence);
      factor.source = "a-pipeline-correction";
      factor.body_frame = "lidar";  // A: T_wl_out * T_wl_solve^-1.
      factor.image_capture_time = stamp;
      factor.image_header_stamp = stamp - image_offset_;
      factor.host_pose_time = latest_frame_stamp_.load(std::memory_order_relaxed);
      factor.lio_sequence = latest_frame_sequence_.load(std::memory_order_relaxed);
      factor.header.stamp = fast_livo_split::stampSeconds(stamp);
      const int64_t publish_wall_ns = systemWallNs();
      factor_pub_->publish(factor);

      last_dr_.store(std::abs(dr), std::memory_order_relaxed);
      last_dp_.store(dp, std::memory_order_relaxed);
      ++published_;
      recordPublication(factor_sequence, stamp, publish_wall_ns);
    }
  }

  void report() {
    RCLCPP_INFO(node_->get_logger(),
                "[a-pipeline] published=%lu no_correction=%lu invalid_frames=%lu "
                "world_clouds=%lu images=%lu body_clouds=%lu body_fail=%lu "
                "color_frames=%lu color_input=%lu color_valid=%lu "
                "last_color=%zu/%zu last_dr=%.6g last_dp=%.6g "
                "imu_msgs=%lu imu_invalid=%lu imu_no_t_il=%lu imu_stale=%lu "
                "t_lio=%.6f t_img_pose=%.6f dt=%.4f",
                static_cast<unsigned long>(published_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(no_correction_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(invalid_frames_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(world_clouds_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(images_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(body_clouds_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(body_cloud_failures_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(color_frames_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(color_input_points_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(color_valid_points_.load(std::memory_order_relaxed)),
                last_color_valid_.load(std::memory_order_relaxed),
                last_color_input_.load(std::memory_order_relaxed),
                last_dr_.load(std::memory_order_relaxed),
                last_dp_.load(std::memory_order_relaxed),
                static_cast<unsigned long>(imu_messages_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(imu_invalid_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(imu_missing_extrinsic_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(imu_stale_.load(std::memory_order_relaxed)),
                last_frame_stamp_.load(std::memory_order_relaxed),
                last_image_pose_.load(std::memory_order_relaxed),
                last_image_pose_.load(std::memory_order_relaxed) -
                    last_frame_stamp_.load(std::memory_order_relaxed));
    RCLCPP_INFO(node_->get_logger(),
                "[a-pipeline-snapshot] snapshots=%lu valid=%lu observations=%lu "
                "last_obs=%zu",
                static_cast<unsigned long>(snapshots_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(valid_snapshots_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(tracked_observations_.load(std::memory_order_relaxed)),
                last_snapshot_observations_.load(std::memory_order_relaxed));
    RCLCPP_INFO(node_->get_logger(), "[a-pipeline-stats] %s",
                pipeline_->statsString().c_str());
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<superlivo_a::VisualPipeline> pipeline_;
  rclcpp::Publisher<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr factor_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<fast_livo_split_msgs::msg::LioFrame>::SharedPtr frame_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr degen_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::thread export_thread_;
  std::atomic<bool> running_{true};

  std::string image_topic_, frame_topic_, factor_topic_;
  std::string factor_mode_{"pose6d"}, diagnostics_path_, factor_dump_path_;
  std::string imu_propagation_topic_{"/LIVO2/imu_propagate"};
  std::string imu_propagation_body_{"imu"};
  double imu_stamp_offset_s_{0.0}, imu_max_age_s_{0.5};
  std::size_t imu_qos_depth_{20};
  std::mutex extrinsic_mutex_;
  Eigen::Matrix4d T_il_{Eigen::Matrix4d::Identity()};
  bool have_T_il_{false};
  double max_age_{0.20}, sigma_rot_{0.0017}, sigma_pos_{0.005}, quality_{1.0};
  double image_offset_{0.1}, pose_history_gap_{1.5};
  uint32_t min_observations_{8};
  std::string publication_path_;
  std::ofstream diagnostics_, factor_dump_, publication_;
  std::mutex diagnostics_mutex_;
  std::atomic<uint64_t> sequence_{0};
  std::atomic<uint64_t> published_{0}, no_correction_{0}, invalid_frames_{0};
  std::atomic<uint64_t> world_clouds_{0}, images_{0}, snapshots_{0},
      valid_snapshots_{0}, tracked_observations_{0};
  std::atomic<uint64_t> body_clouds_{0}, body_cloud_failures_{0},
      color_frames_{0}, color_input_points_{0}, color_valid_points_{0};
  std::atomic<size_t> last_body_points_{0}, last_color_input_{0}, last_color_valid_{0};
  bool enable_body_color_{false}, enable_factors_{true}, require_a_accepted_{true};
  std::atomic<size_t> last_snapshot_observations_{0};
  std::atomic<double> last_dr_{0.0}, last_dp_{0.0};
  std::atomic<double> last_frame_stamp_{0.0}, last_image_raw_{0.0},
      last_image_pose_{0.0}, latest_frame_stamp_{0.0};
  std::atomic<uint64_t> latest_frame_sequence_{0};
  std::atomic<uint64_t> imu_messages_{0}, imu_invalid_{0},
      imu_missing_extrinsic_{0}, imu_stale_{0};
  std::atomic<double> last_imu_stamp_{0.0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("a_pipeline_factor_exporter");
  APipelineExporter exporter(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
