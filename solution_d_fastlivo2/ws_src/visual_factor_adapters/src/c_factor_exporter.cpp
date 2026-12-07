// Independent C VIO -> host-ray VisualFactor exporter.
// Uses C's public VisualCPipeline::setFactorCallback; no C source changes and no
// Super-LIO dependency inside C. The host pose history is supplied by LioFrame.

#ifdef VFA_HAS_C

#include <atomic>
#include <chrono>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_livo_split/depth_service.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"
#include "visual_factor_adapters/adapters.hpp"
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
  double stamp{0.0};
  std::vector<Eigen::Vector3d> points;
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
    T_il_ = loadMatrix(*node_, "split.T_il");
    std::vector<double> lidar_imu;
    if (node_->has_parameter("lio.extrinsic.lidar_imu")) {
      lidar_imu = node_->get_parameter("lio.extrinsic.lidar_imu").as_double_array();
    }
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
                  "C extrinsics from fast-calib: T_lc=T_cl^-1, T_ic=T_il*T_lc");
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
    if (depth_source_ != "lio_scan" && depth_source_ != "vio_unverified" &&
        depth_source_ != "none") {
      throw std::runtime_error(
          "c.depth_source must be lio_scan, vio_unverified or none");
    }
    if (depth_source_ == "vio_unverified") allow_vio_depth_ = true;
    const std::string trace_path = param<std::string>(
        *node_, "split.export_trace_csv",
        param<std::string>(*node_, "c_split.export_trace_csv", ""));
    if (!trace_path.empty()) {
      export_trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (export_trace_) {
        export_trace_ << std::setprecision(17)
                      << "stamp,sequence,result,observations,history_size,"
                         "depth_hit,depth_miss,lio_sequence,host_pose_time\n";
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
    frame_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(20).best_effort(),
        [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr m) {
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
                                 "[c-export] frame/split T_il mismatch; using frame T_il");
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
          std::lock_guard<std::mutex> lock(history_mutex_);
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
          if (!history_.empty() && stamp < history_.back().first) {
            history_.clear();
            scans_.clear();
            ++history_resets_;
          }
          if (!history_.empty() && stamp == history_.back().first) {
            ++duplicate_frame_;
            return;
          }
          scans_.push_back({stamp, std::move(world_points)});
          while (scans_.size() > 120) scans_.pop_front();
          history_.emplace_back(stamp, T_wi);
          while (history_.size() > 600) history_.pop_front();
        });
    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      RCLCPP_INFO(node_->get_logger(),
                  "[c-export] published=%lu rejected=%lu no_history=%lu no_T_il=%lu "
                  "T_il_mismatch=%lu depth_hit=%lu depth_miss=%lu future=%lu "
                  "invalid_frame=%lu cloud_decode_fail=%lu resets=%lu "
                  "dup_frame=%lu last_obs=%zu",
                  static_cast<unsigned long>(published_),
                  static_cast<unsigned long>(rejected_),
                  static_cast<unsigned long>(no_history_),
                  static_cast<unsigned long>(missing_extrinsic_),
                  static_cast<unsigned long>(extrinsic_mismatch_),
                  static_cast<unsigned long>(depth_hit_),
                  static_cast<unsigned long>(depth_miss_),
                  static_cast<unsigned long>(future_snapshot_),
                  static_cast<unsigned long>(invalid_frame_),
                  static_cast<unsigned long>(cloud_decode_failed_),
                  static_cast<unsigned long>(history_resets_),
                  static_cast<unsigned long>(duplicate_frame_),
                  last_observations_.load());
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
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp) + img_offset_;
    try {
      if (msg->encoding == "mono8" || msg->encoding == "bgr8") {
        const int type = msg->encoding == "mono8" ? CV_8UC1 : CV_8UC3;
        cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                     type, const_cast<uint8_t*>(msg->data.data()), msg->step);
        pipeline_->submitImage(view, stamp, msg);
      } else {
        auto cv = cv_bridge::toCvCopy(msg, "bgr8");
        pipeline_->submitImage(cv->image, stamp, cv);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "image decode: %s", e.what());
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

  void traceExport(const superlivo_c::FactorSnapshot& snapshot,
                   const char* result, int rows, size_t history_size,
                   uint64_t depth_hits, uint64_t depth_misses,
                   double host_pose_time) {
    if (!export_trace_) return;
    export_trace_ << snapshot.stamp << ',' << snapshot.sequence << ',' << result
                  << ',' << rows << ',' << history_size << ',' << depth_hits
                  << ',' << depth_misses << ',' << latest_frame_sequence_.load()
                  << ',' << host_pose_time << '\n';
    export_trace_.flush();
  }

  void onSnapshot(const superlivo_c::FactorSnapshot& snapshot) {
    const double stamp = snapshot.stamp;
    std::vector<std::pair<double, Eigen::Isometry3d>> history;
    std::deque<ScanFrame> scans;
    Eigen::Isometry3d T_ic;
    uint64_t lio_sequence = 0;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      history.assign(history_.begin(), history_.end());
      scans.assign(scans_.begin(), scans_.end());
      T_ic = T_ic_;
      lio_sequence = latest_frame_sequence_.load();
    }
    if (history.size() < 2) {
      ++no_history_;
      traceExport(snapshot, "no_history", 0, history.size(), 0, 0, 0.0);
      return;
    }
    if (stamp > history.back().first + max_age_) {
      ++future_snapshot_;
      traceExport(snapshot, "future_snapshot", 0, history.size(), 0, 0, 0.0);
      return;
    }
    // C snapshots live in C's independent VIO world. Only their camera rays
    // are used; every fixed world point is generated from host LIO poses.
    Eigen::Isometry3d T_wb = Eigen::Isometry3d::Identity();
    double host_pose_time = 0.0;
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
      return;
    }
    auto rays = visual_factor_adapters::fromC(snapshot);
    const double fx = fx_;
    const double fy = fy_;
    const double cx = cx_;
    const double cy = cy_;
    uint64_t snapshot_depth_hits = 0;
    uint64_t snapshot_depth_misses = 0;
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
          if (scan.points.empty()) continue;
          const double dt = std::abs(scan.stamp - ray.host_stamp);
          if (dt < best_dt) { best_dt = dt; nearest = &scan; }
        }
        Eigen::Isometry3d T_host = Eigen::Isometry3d::Identity();
        if (nearest == nullptr || best_dt > std::max(0.25, max_age_) ||
            !lookupHostPose(history, ray.host_stamp, T_host)) {
          ++snapshot_depth_misses;
          ray.valid = allow_vio_depth_;
          continue;
        }
        fast_livo_split::DepthOptions options;
        options.max_pixel_radius = depth_radius_;
        options.min_depth = depth_min_m_;
        options.max_depth = depth_max_m_;
        fast_livo_split::DepthMetadata metadata;
        metadata.stamp = nearest->stamp;
        metadata.host_stamp = ray.host_stamp;
        metadata.source = "lio_scan";
        const auto depth = fast_livo_split::depthFromWorldCloud(
            nearest->points, T_host, T_ic, ray.bearing_c, fx, fy, cx, cy,
            options, metadata);
        if (!depth.valid) {
          ++snapshot_depth_misses;
          ray.valid = allow_vio_depth_;
          continue;
        }
        ray.depth_valid = true;
        ray.depth = depth.z;
        ray.depth_variance = std::max(0.25, depth.variance);
        ray.depth_stamp = depth.stamp;
        ray.depth_source = depth.source;
        ++snapshot_depth_hits;
      }
    } else if (depth_source_ == "none") {
      for (auto& ray : rays) ray.valid = false;
      snapshot_depth_misses = rays.size();
    }
    depth_hit_ += snapshot_depth_hits;
    depth_miss_ += snapshot_depth_misses;

    fast_livo_split_msgs::msg::VisualFactor factor;
    if (!visual_factor_adapters::fromHostRays(
            stamp, rays, T_wb, T_ic, history, fx, fy, cx, cy, factor,
            max_age_, min_obs_, snapshot.sequence, allow_vio_depth_)) {
      ++rejected_;
      traceExport(snapshot, "metric_depth_unavailable", 0, history.size(),
                  snapshot_depth_hits, snapshot_depth_misses, host_pose_time);
      return;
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
    factor_pub_->publish(factor);
    ++published_;
    last_observations_ = factor.observations.size();
    traceExport(snapshot, "published", static_cast<int>(factor.observations.size()),
                history.size(), snapshot_depth_hits, snapshot_depth_misses,
                host_pose_time);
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
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::mutex history_mutex_;
  std::deque<std::pair<double, Eigen::Isometry3d>> history_;
  std::deque<ScanFrame> scans_;
  std::ofstream export_trace_;
  std::atomic<uint64_t> latest_frame_sequence_{0};
  bool has_frame_extrinsic_{false};
  std::string frame_topic_, image_topic_, imu_topic_;
  std::string depth_source_{"lio_scan"};
  bool allow_vio_depth_{false};
  double depth_radius_{4.0}, depth_min_m_{0.2}, depth_max_m_{80.0};
  double img_offset_{0.1}, max_age_{0.2};
  double fx_{646.78472}, fy_{646.65775}, cx_{313.456795}, cy_{261.399612};
  uint32_t min_obs_{8};
  std::atomic<uint64_t> published_{0}, rejected_{0}, no_history_{0},
      missing_extrinsic_{0}, extrinsic_mismatch_{0}, depth_hit_{0},
      depth_miss_{0}, future_snapshot_{0}, invalid_frame_{0},
      cloud_decode_failed_{0}, history_resets_{0}, duplicate_frame_{0};
  std::atomic<size_t> last_observations_{0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("c_factor_exporter");
  CExporter app(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

#else
#include <cstdio>
int main() {
  std::fprintf(stderr, "visual_factor_adapters built without C snapshot support\n");
  return 2;
}
#endif
