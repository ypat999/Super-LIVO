// Independent A visual-pipeline -> pose-delta factor exporter (D-side only).
// Reuses the unmodified superlivo_a::VisualPipeline and feeds it only LioFrame
// poses/world clouds, images and degeneracy signatures. No second LIO is run.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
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

class APipelineExporter {
 public:
  explicit APipelineExporter(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    auto opt = loadOptions();
    image_offset_ = opt.img_time_offset;
    RCLCPP_INFO(node_->get_logger(),
                "A effective options: visual_localization=%d exposure_pose=%d "
                "eskf_inject=%d correction_export=%d queue_latency=%.3f",
                opt.visual_localization_enabled ? 1 : 0,
                opt.use_exposure_pose ? 1 : 0,
                opt.eskf_inject_enabled ? 1 : 0,
                opt.pose_correction_export_enabled ? 1 : 0,
                opt.max_queue_latency);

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
          ++snapshots_;
          tracked_observations_ += snapshot.observations.size();
          if (snapshot.valid) ++valid_snapshots_;
          last_snapshot_observations_.store(snapshot.observations.size(),
                                            std::memory_order_relaxed);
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
    Eigen::Isometry3d T_wl;
    if (!std::isfinite(stamp) ||
        !visual_factor_adapters::frameLidarPose(*msg, T_wl, error)) {
      ++invalid_frames_;
      return;
    }
    pipeline_->submitOdom(T_wl.matrix(), stamp);
    last_frame_stamp_.store(stamp, std::memory_order_relaxed);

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
      fast_livo_split::CloudI cloud;
      std::string cloud_error;
      if (!fast_livo_split::fromCloudMsg(msg->world_cloud, cloud, &cloud_error)) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "A pipeline world cloud decode: %s", cloud_error.c_str());
      } else {
        std::vector<Eigen::Vector3d> points;
        points.reserve(cloud.size());
        for (const auto& p : cloud.points) {
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
            points.emplace_back(p.x, p.y, p.z);
          }
        }
        pipeline_->submitWorldCloud(points);
        ++world_clouds_;
      }
    }

    if (msg->has_degeneracy) {
      const auto sig = visual_factor_adapters::degeneracyFromFrame(*msg);
      if (sig.valid()) pipeline_->submitDegeneracy(sig);
    }
  }

  void exportLoop() {
    while (enable_factors_ && running_.load(std::memory_order_relaxed) && rclcpp::ok()) {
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

      auto factor = visual_factor_adapters::fromPoseDelta(
          stamp, T, sigma_rot_, sigma_pos_, max_age_, quality_, ++sequence_);
      factor.source = "a-pipeline-correction";
      factor.body_frame = "lidar";  // A: T_wl_out * T_wl_solve^-1.
      factor.image_capture_time = stamp;
      factor.image_header_stamp = stamp - image_offset_;
      factor.host_pose_time = latest_frame_stamp_.load(std::memory_order_relaxed);
      factor.lio_sequence = latest_frame_sequence_.load(std::memory_order_relaxed);
      factor.header.stamp = fast_livo_split::stampSeconds(stamp);
      factor_pub_->publish(factor);

      last_dr_.store(std::abs(dr), std::memory_order_relaxed);
      last_dp_.store(dp, std::memory_order_relaxed);
      ++published_;
    }
  }

  void report() {
    RCLCPP_INFO(node_->get_logger(),
                "[a-pipeline] published=%lu no_correction=%lu invalid_frames=%lu "
                "world_clouds=%lu images=%lu body_clouds=%lu body_fail=%lu "
                "color_frames=%lu color_input=%lu color_valid=%lu "
                "last_color=%zu/%zu last_dr=%.6g last_dp=%.6g "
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
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr degen_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::thread export_thread_;
  std::atomic<bool> running_{true};

  std::string image_topic_, frame_topic_, factor_topic_;
  double max_age_{0.20}, sigma_rot_{0.0017}, sigma_pos_{0.005}, quality_{1.0};
  double image_offset_{0.1};
  std::atomic<uint64_t> sequence_{0};
  std::atomic<uint64_t> published_{0}, no_correction_{0}, invalid_frames_{0};
  std::atomic<uint64_t> world_clouds_{0}, images_{0}, snapshots_{0},
      valid_snapshots_{0}, tracked_observations_{0};
  std::atomic<uint64_t> body_clouds_{0}, body_cloud_failures_{0},
      color_frames_{0}, color_input_points_{0}, color_valid_points_{0};
  std::atomic<size_t> last_body_points_{0}, last_color_input_{0}, last_color_valid_{0};
  bool enable_body_color_{false}, enable_factors_{true};
  std::atomic<size_t> last_snapshot_observations_{0};
  std::atomic<double> last_dr_{0.0}, last_dp_{0.0};
  std::atomic<double> last_frame_stamp_{0.0}, last_image_raw_{0.0},
      last_image_pose_{0.0}, latest_frame_stamp_{0.0};
  std::atomic<uint64_t> latest_frame_sequence_{0};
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
