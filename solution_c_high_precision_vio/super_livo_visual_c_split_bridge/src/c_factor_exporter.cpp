// C-specific LioFrame/image/IMU matcher and VisualFactor exporter.
// No Super-LIO or FL2 library is linked into this executable.
#include <chrono>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"
#include "super_livo_visual_c_split_bridge/c_factor_conversion.hpp"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  // Declare with a typed default. If another component already declared the
  // same name, its effective value is preserved and read back.
  try {
    node.declare_parameter<T>(name, fallback);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException&) {
    // Existing declaration owns the type/value.
  }
  return node.get_parameter(name).get_value<T>();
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
    if (calib_.has_intrinsics && n == "cam_d" && !calib_.distortion.empty()) {
      return calib_.distortion;
    }
    return param<std::vector<double>>(node_, "super_livo_visual." + n, d);
  }

 private:
  rclcpp::Node& node_;
  superlivo_common::CalibrationData calib_;
};

class CExporter {
 public:
  explicit CExporter(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    superlivo_common::CalibrationData calib;
    const std::string intrinsic = param<std::string>(
        *node_, "calib.camera_intrinsic_yaml", "");
    if (!intrinsic.empty()) {
      std::string error;
      superlivo_common::loadCameraIntrinsic(intrinsic, calib, error);
    }
    const double scale = param<double>(*node_, "super_livo_visual.scale", 0.5);
    if (calib.has_intrinsics && scale > 0.0) {
      calib.fx *= scale;
      calib.fy *= scale;
      calib.cx *= scale;
      calib.cy *= scale;
      calib.width = static_cast<int>(calib.width * scale);
      calib.height = static_cast<int>(calib.height * scale);
    }
    // RosParams supplies these same effective intrinsics to the C pipeline;
    // do not multiply by scale a second time when building host factors.
    fx_ = calib.has_intrinsics
              ? calib.fx : param<double>(*node_, "super_livo_visual.cam_fx", 646.78472);
    fy_ = calib.has_intrinsics
              ? calib.fy : param<double>(*node_, "super_livo_visual.cam_fy", 646.65775);
    cx_ = calib.has_intrinsics
              ? calib.cx : param<double>(*node_, "super_livo_visual.cam_cx", 313.456795);
    cy_ = calib.has_intrinsics
              ? calib.cy : param<double>(*node_, "super_livo_visual.cam_cy", 261.399612);
    params_ = std::make_unique<RosParams>(*node_, calib);
    pipeline_ = std::make_shared<superlivo_c::VisualCPipeline>(*params_);
    pipeline_->setLogCallback([this](auto level, const std::string& message) {
      if (level == superlivo_c::VisualCPipeline::LogLevel::kError) {
        RCLCPP_ERROR(node_->get_logger(), "C-pipeline: %s", message.c_str());
      } else if (level == superlivo_c::VisualCPipeline::LogLevel::kWarn) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "C-pipeline: %s", message.c_str());
      } else {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "C-pipeline: %s", message.c_str());
      }
    });

    T_ic_ = loadExtrinsic(*node_);
    body_frame_ = param<std::string>(*node_, "c_split.body_frame", "imu");
    if (body_frame_ != "imu" && body_frame_ != "lidar") {
      throw std::runtime_error("c_split.body_frame must be imu or lidar");
    }
    if (body_frame_ == "lidar") {
      const auto til = param<std::vector<double>>(
          *node_, "c_split.T_il",
          {0.04165, 0.02326, -0.0284, 1, 0, 0, 0, 1, 0, 0, 0, 1});
      if (til.size() != 12 && til.size() != 16) {
        throw std::runtime_error(
            "c_split.T_il must be [t(3), R row-major(9)] or a 4x4 matrix");
      }
      Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
      if (til.size() == 12) {
        T_il.translation() = Eigen::Vector3d(til[0], til[1], til[2]);
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c) T_il.linear()(r, c) = til[3 + 3 * r + c];
      } else {
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) T_il.matrix()(r, c) = til[4 * r + c];
      }
      if (!T_il.matrix().allFinite()) {
        throw std::runtime_error("c_split.T_il contains non-finite values");
      }
      T_bc_ = T_il.inverse() * T_ic_;
      RCLCPP_INFO(node_->get_logger(),
                  "[c-split-export] lidar body uses T_lc from T_il^-1*T_ic; "
                  "T_il_format=%zu T_il_t=(%.6f,%.6f,%.6f)",
                  til.size(), T_il.translation().x(), T_il.translation().y(),
                  T_il.translation().z());
    } else {
      T_bc_ = T_ic_;
    }
    frame_topic_ = param<std::string>(*node_, "split.frame_topic", "/lio/superlio/frame");
    image_topic_ = param<std::string>(*node_, "split.image_topic", "/left_camera/image");
    imu_topic_ = param<std::string>(*node_, "split.imu_topic", "/livox/imu");
    factor_topic_ = param<std::string>(*node_, "split.factor_topic", "/lio/visual_factor");
    img_offset_ = param<double>(*node_, "super_livo_visual.img_time_offset", 0.1);
    max_age_ = param<double>(*node_, "split.max_factor_age_s", 0.20);
    max_host_gap_ = param<double>(*node_, "c_split.max_host_gap_s", 0.25);
    min_obs_ = static_cast<uint32_t>(param<int>(*node_, "split.min_observations", 8));
    const std::string trace_path = param<std::string>(
        *node_, "c_split.export_trace_csv", "");
    if (!trace_path.empty()) {
      trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (trace_) {
        trace_ << std::setprecision(17)
               << "stamp,sequence,result,observations,history_size\n";
      }
    }

    factor_pub_ = node_->create_publisher<fast_livo_split_msgs::msg::VisualFactor>(
        factor_topic_, rclcpp::QoS(20).best_effort());
    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::QoS(20).best_effort(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) { onImage(m); });
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(m); });
    frame_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(20).best_effort(),
        [this](fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr m) { onFrame(m); });
    pipeline_->setFactorCallback(
        [this](const superlivo_c::FactorSnapshot& s) { onSnapshot(s); });
    report_timer_ = node_->create_wall_timer(std::chrono::seconds(5), [this]() {
      std::lock_guard<std::mutex> lock(history_mutex_);
      RCLCPP_INFO(node_->get_logger(),
                  "[c-split-export] published=%lu rejected=%lu no_history=%lu "
                  "future_snapshot=%lu invalid_frame=%lu resets=%lu "
                  "duplicate_frame=%lu history=%zu last_obs=%zu",
                  static_cast<unsigned long>(published_),
                  static_cast<unsigned long>(rejected_),
                  static_cast<unsigned long>(no_history_),
                  static_cast<unsigned long>(future_snapshot_),
                  static_cast<unsigned long>(invalid_frame_),
                  static_cast<unsigned long>(history_resets_),
                  static_cast<unsigned long>(duplicate_frame_), history_.size(),
                  last_observations_);
    });
    RCLCPP_INFO(node_->get_logger(),
                "[c-split-export] image=%s imu=%s frames=%s factor=%s "
                "offset=%.6f body_frame=%s",
                image_topic_.c_str(), imu_topic_.c_str(), frame_topic_.c_str(),
                factor_topic_.c_str(), img_offset_, body_frame_.c_str());
  }

  ~CExporter() {
    if (pipeline_) {
      pipeline_->flush();
      pipeline_->shutdownAndSave();
    }
  }

 private:
  static Eigen::Isometry3d loadExtrinsic(rclcpp::Node& node) {
    const auto values = param<std::vector<double>>(
        node, "super_livo_visual.calib.T_imu_cam",
        {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    if (values.size() == 16) {
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) T.matrix()(r, c) = values[r * 4 + c];
    }
    return T;
  }

  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
    pipeline_->submitImu(
        Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y,
                        msg->linear_acceleration.z),
        Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y,
                        msg->angular_velocity.z),
        fast_livo_split::secondsFromStamp(msg->header.stamp));
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp) + img_offset_;
    try {
      if (msg->encoding == "mono8" || msg->encoding == "bgr8") {
        const int type = msg->encoding == "mono8" ? CV_8UC1 : CV_8UC3;
        cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width), type,
                    const_cast<uint8_t*>(msg->data.data()), msg->step);
        pipeline_->submitImage(view, stamp, msg);
      } else {
        auto cv = cv_bridge::toCvCopy(msg, "bgr8");
        pipeline_->submitImage(cv->image, stamp, cv);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "[c-split-export] image decode: %s", e.what());
    }
  }

  void onFrame(const fast_livo_split_msgs::msg::LioFrame::ConstSharedPtr& msg) {
    std::string error;
    if (!fast_livo_split::validateFrame(*msg, error)) {
      ++invalid_frame_;
      return;
    }
    // Use the explicit v3 NavState time. Older frames fall back to the state
    // odom header; never substitute scan tail for the image-cut state.
    const double stamp = fast_livo_split::framePoseTime(*msg);
    const Eigen::Isometry3d T_wi = fast_livo_split::frameImuPose(*msg);
    Eigen::Isometry3d T_wb = T_wi;
    if (body_frame_ == "lidar") {
      if (!msg->state.has_extrinsic_il || msg->state.extrinsic_il.size() != 16) {
        ++invalid_frame_;
        return;
      }
      Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) T_il.matrix()(r, c) = msg->state.extrinsic_il[r * 4 + c];
      T_wb = fast_livo_split::imuPoseToLidar(T_wi, T_il);
    }
    if (!std::isfinite(stamp) || !T_wi.matrix().allFinite()) {
      ++invalid_frame_;
      return;
    }
    if (body_frame_ == "lidar") {
      // The frame's T_il is the host's actual extrinsic. Reject a silent
      // mismatch with the T_bc used to build host-ray world points.
      if (!msg->state.has_extrinsic_il || msg->state.extrinsic_il.size() != 16) {
        ++invalid_frame_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[c-split-export] lidar frame lacks T_il");
        return;
      }
      Eigen::Isometry3d T_il_msg = Eigen::Isometry3d::Identity();
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          T_il_msg.matrix()(r, c) = msg->state.extrinsic_il[r * 4 + c];
      const Eigen::Isometry3d T_lc_msg = T_il_msg.inverse() * T_ic_;
      if (!T_lc_msg.matrix().allFinite() ||
          (T_lc_msg.matrix() - T_bc_.matrix()).cwiseAbs().maxCoeff() > 1e-5) {
        ++invalid_frame_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "[c-split-export] T_il differs from c_split.T_il; "
                             "refusing to mix lidar/camera conventions");
        return;
      }
    }
    std::lock_guard<std::mutex> lock(history_mutex_);
    if (!history_.empty() && stamp < history_.back().first) {
      history_.clear();
      ++history_resets_;
    }
    if (!history_.empty() && stamp == history_.back().first) {
      ++duplicate_frame_;
      return;
    }
    history_.emplace_back(stamp, T_wb);
    while (history_.size() > 600) history_.pop_front();
  }

  void onSnapshot(const superlivo_c::FactorSnapshot& snapshot) {
    std::vector<std::pair<double, Eigen::Isometry3d>> history;
    Eigen::Isometry3d T_wb = Eigen::Isometry3d::Identity();
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      history.assign(history_.begin(), history_.end());
      if (history.size() < 2) {
        ++no_history_;
        trace(snapshot, "no_history", 0, history.size());
        return;
      }
      if (snapshot.stamp > history.back().first + 0.02) {
        ++no_history_;
        ++future_snapshot_;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "[c-split-export] future snapshot=%.6f last_host=%.6f "
                             "dt_ms=%.3f history=%zu",
                             snapshot.stamp, history.back().first,
                             1000.0 * (snapshot.stamp - history.back().first),
                             history.size());
        trace(snapshot, "future_snapshot", 0, history.size());
        return;
      }
      // T_wb is metadata only. Host-ray world points use each observation's
      // host_stamp; this pose is never used to rotate the C VIO world.
      for (auto it = history.rbegin(); it != history.rend(); ++it) {
        if (it->first <= snapshot.stamp) {
          T_wb = it->second;
          break;
        }
      }
    }

    const double fx = fx_;
    const double fy = fy_;
    const double cx = cx_;
    const double cy = cy_;
    fast_livo_split_msgs::msg::VisualFactor factor;
    if (!super_livo_c_split::makeHostRayFactor(
            snapshot, T_wb, T_bc_, history, fx, fy, cx, cy,
            std::min(max_age_, max_host_gap_), min_obs_, factor, body_frame_)) {
      ++rejected_;
      trace(snapshot, "rejected", 0, history.size());
      return;
    }
    factor_pub_->publish(factor);
    ++published_;
    last_observations_ = factor.observations.size();
    trace(snapshot, "published", static_cast<int>(factor.observations.size()),
          history.size());
  }

  void trace(const superlivo_c::FactorSnapshot& snapshot, const char* result,
             int rows, size_t history_size) {
    if (!trace_) return;
    trace_ << snapshot.stamp << ',' << snapshot.sequence << ',' << result << ','
           << rows << ',' << history_size << '\n';
    trace_.flush();
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<superlivo_c::ParamSource> params_;
  std::shared_ptr<superlivo_c::VisualCPipeline> pipeline_;
  Eigen::Isometry3d T_ic_, T_bc_;
  std::string body_frame_{"imu"};
  rclcpp::Publisher<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr factor_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<fast_livo_split_msgs::msg::LioFrame>::SharedPtr frame_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::mutex history_mutex_;
  std::deque<std::pair<double, Eigen::Isometry3d>> history_;
  std::ofstream trace_;
  std::string frame_topic_, image_topic_, imu_topic_, factor_topic_;
  double img_offset_{0.1}, max_age_{0.2}, max_host_gap_{0.25};
  double fx_{646.78472}, fy_{646.65775}, cx_{313.456795}, cy_{261.399612};
  uint32_t min_obs_{8};
  size_t last_observations_{0};
  uint64_t published_{0}, rejected_{0}, no_history_{0}, future_snapshot_{0};
  uint64_t invalid_frame_{0}, history_resets_{0}, duplicate_frame_{0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("c_split_factor_exporter");
  CExporter app(node);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
