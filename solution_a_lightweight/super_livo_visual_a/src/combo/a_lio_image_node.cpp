// Independent A image frontend consuming unified fast_livo_split_msgs/LioFrame.
// It never owns an LIO estimator and never writes back to the supplied frame.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "super_livo_common/degeneracy_signature.hpp"
#include "super_livo_visual_a/app/visual_pipeline_options.hpp"
#include "super_livo_visual_a/combo/fl2_pose_bridge_msg.hpp"
#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"

namespace superlivo_a::combo {
namespace {

using LioFrameMsg = fast_livo_split_msgs::msg::LioFrame;
using VisualFactorMsg = fast_livo_split_msgs::msg::VisualFactor;

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

double seconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

Eigen::Matrix4d fromPose(const geometry_msgs::msg::Pose& pose) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                       pose.orientation.z);
  if (!q.coeffs().allFinite() || q.norm() < 1e-9) {
    return Eigen::Matrix4d::Constant(std::numeric_limits<double>::quiet_NaN());
  }
  q.normalize();
  T.linear() = q.toRotationMatrix();
  return T.matrix();
}

geometry_msgs::msg::Pose toPose(const Eigen::Matrix4d& T) {
  const Eigen::Isometry3d iso(T);
  const Eigen::Quaterniond q(iso.linear());
  geometry_msgs::msg::Pose out;
  out.position.x = T(0, 3);
  out.position.y = T(1, 3);
  out.position.z = T(2, 3);
  out.orientation.w = q.w();
  out.orientation.x = q.x();
  out.orientation.y = q.y();
  out.orientation.z = q.z();
  return out;
}

bool finitePose(const Eigen::Matrix4d& T) {
  if (!T.allFinite()) return false;
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  return std::abs(R.determinant() - 1.0) < 1e-3 &&
         (R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < 1e-3;
}

class LioImageHost : public rclcpp::Node {
 public:
  explicit LioImageHost(const rclcpp::NodeOptions& options)
      : rclcpp::Node("a_lio_image_host", options) {
    frame_topic_ = param<std::string>(*this, "combo.frame_topic", "/lio/superlio/frame");
    image_topic_ = param<std::string>(*this, "combo.image_topic", "/left_camera/image");
    factor_topic_ = param<std::string>(*this, "combo.factor_topic", "/lio/visual_factor");
    source_filter_ = param<std::string>(*this, "combo.only_source", "");
    use_world_cloud_ = param<bool>(*this, "combo.use_world_cloud", true);
    use_frame_points_ = param<bool>(*this, "combo.use_frame_points", true);
    min_observations_ = static_cast<uint32_t>(
        param<int>(*this, "combo.min_observations", 8));
    max_factor_age_ = param<double>(*this, "combo.max_factor_age_s", 0.20);
    pose_gap_ = param<double>(*this, "combo.pose_history_max_gap_s", 0.5);
    const std::string pose_stamp_source =
        param<std::string>(*this, "combo.pose_stamp_source", "image_time");
    if (pose_stamp_source == "header_or_scan_end") {
      pose_stamp_source_ = Fl2FrameStampSource::kHeaderOrScanEnd;
    } else if (pose_stamp_source == "image_time") {
      pose_stamp_source_ = Fl2FrameStampSource::kImageTime;
    } else if (pose_stamp_source == "scan_end_or_header") {
      pose_stamp_source_ = Fl2FrameStampSource::kScanEndOrHeader;
    } else {
      throw std::runtime_error("unsupported combo.pose_stamp_source=" +
                               pose_stamp_source);
    }
    defer_image_future_s_ = param<double>(*this, "combo.defer_image_max_future_s", 0.15);
    defer_image_queue_size_ = static_cast<std::size_t>(
        std::max(1, param<int>(*this, "combo.defer_image_queue_size", 40)));
    publish_pose_delta_ = param<bool>(*this, "combo.publish_pose_delta", false);
    pose_sigma_rot_ = param<double>(*this, "combo.pose_sigma_rot_rad", 0.0017);
    pose_sigma_pos_ = param<double>(*this, "combo.pose_sigma_pos_m", 0.005);
    trace_path_ = param<std::string>(*this, "combo.factor_trace_csv", "");
    pose_trace_path_ = param<std::string>(*this, "combo.pose_trace_csv", "");
    const bool show_options = param<bool>(*this, "combo.print_options", true);

    auto opt = superlivo_a::ros::loadPipelineOptions(*this);
    opt.pose_history_max_gap_sec = pose_gap_;
    // The independent host never colors clouds, writes maps, or injects into an
    // LIO. These overrides are intentional and logged in the run manifest.
    opt.runtime_mode = "visual-debug";
    opt.visual_localization_enabled = true;
    // Both m and 6D factors describe observations against the supplied raw
    // LIO trajectory. Never accumulate A's own pose_offset_ in this host.
    opt.eskf_inject_enabled = false;
    opt.external_pose_baseline = true;
    opt.reinject = false;
    opt.pose_correction_export_enabled = publish_pose_delta_;
    // 6D bridge mode is an explicit visual-assisted experiment. FL2 frames do
    // not provide Super-LIO's degeneracy signature; without forcing the gate,
    // healthy-LiDAR tracking-only policy would never produce a delta. The
    // update prior and bridge limits still bound the result.
    opt.update.enable = publish_pose_delta_ || opt.update.enable;
    if (publish_pose_delta_) {
      opt.gate.assist_degeneracy = 0.0;
      opt.gate.high_degeneracy = 1e-6;
    }
    opt.color_output_enabled = false;
    opt.pose_output_en = false;
    opt.img_save_en = false;
    opt.save_uncolored = false;
    opt.save_highlight = false;
    opt.save_frame_jpg = false;
    opt.nn_color_transfer = false;
    opt.pcd_save_interval_frames = 0;
    opt.pcd_shard_interval_sec = 0.0;
    opt.debug_texture_dump = false;
    if (opt.klt.min_track_length < 1) {
      RCLCPP_WARN(get_logger(), "klt.min_track_length<1; frontend may emit unstable ids");
    }
    pipeline_ = std::make_shared<VisualPipeline>(opt);
    pipeline_->setLogCallback([this](LogLevel level, const std::string& msg) {
      if (level == LogLevel::kError) {
        RCLCPP_ERROR(get_logger(), "[A-pipeline] %s", msg.c_str());
      } else if (level == LogLevel::kWarn) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[A-pipeline] %s",
                             msg.c_str());
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "[A-pipeline] %s",
                             msg.c_str());
      }
    });
    pipeline_->setFactorCallback([this](const FactorSnapshot& snapshot) {
      onFactorSnapshot(snapshot);
    });

    factor_pub_ = create_publisher<VisualFactorMsg>(
        factor_topic_, rclcpp::QoS(20).best_effort());
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::QoS(20).best_effort(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(msg); });
    frame_sub_ = create_subscription<LioFrameMsg>(
        frame_topic_, rclcpp::QoS(50).best_effort(),
        [this](LioFrameMsg::ConstSharedPtr msg) { onFrame(msg); });
    degen_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/lio/degeneracy", rclcpp::QoS(10).best_effort(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
          superlivo_common::DegeneracySignature sig;
          if (sig.fromArray(msg->data)) pipeline_->submitDegeneracy(sig);
        });
    report_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() { report(); });

    if (!trace_path_.empty()) {
      trace_.open(trace_path_, std::ios::out | std::ios::trunc);
      if (trace_) {
        trace_ << std::setprecision(17)
               << "image_stamp,exposure_stamp,sequence,valid,observations,quality,"
                  "T_wl_tx,T_wl_ty,T_wl_tz\n";
      }
    }
    if (publish_pose_delta_ && !pose_trace_path_.empty()) {
      pose_trace_.open(pose_trace_path_, std::ios::out | std::ios::trunc);
      if (pose_trace_) {
        pose_trace_ << std::setprecision(17)
                    << "stamp,sequence,dr_rad,dp_m,T_delta\n";
      }
    }
    if (show_options) {
      RCLCPP_INFO(
          get_logger(),
          "[a-lio-image] frames=%s image=%s factor=%s source=%s "
          "pose_stamp=%s K=(%.6f,%.6f,"
          "%.6f,%.6f) offset=%.6f min_obs=%u pose_delta=%d",
          frame_topic_.c_str(), image_topic_.c_str(), factor_topic_.c_str(),
          source_filter_.c_str(), pose_stamp_source.c_str(),
          opt.intrinsics.fx, opt.intrinsics.fy,
          opt.intrinsics.cx, opt.intrinsics.cy, opt.img_time_offset,
          min_observations_, publish_pose_delta_ ? 1 : 0);
      RCLCPP_INFO(get_logger(), "[a-lio-image] T_lc=\n%s", eigenToString(opt).c_str());
    }
  }

  ~LioImageHost() override {
    if (pipeline_) {
      pipeline_->flush();
      pipeline_->shutdownAndSave();
    }
    report();
  }

 private:
  using LogLevel = VisualPipeline::LogLevel;
  using FactorSnapshot = VisualPipeline::FactorSnapshot;

  static std::string eigenToString(const VisualPipelineOptions& opt) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    const Eigen::Matrix3d Rcl = Eigen::Matrix3d::Map(opt.Rcl.data());
    // Eigen::Map sees column-major; Rcl YAML is row-major. Transpose to obtain
    // p_cam=Rcl*p_lidar.
    T.block<3, 3>(0, 0) = Rcl.transpose();
    if (opt.Pcl.size() == 3) {
      T.block<3, 1>(0, 3) = Eigen::Vector3d(opt.Pcl[0], opt.Pcl[1], opt.Pcl[2]);
    }
    std::ostringstream oss;
    oss << std::setprecision(9) << T;
    return oss.str();
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    ++images_;
    if (msg->width == 0 || msg->height == 0 || msg->data.empty()) {
      ++image_decode_fail_;
      return;
    }
    const double raw_stamp = seconds(msg->header.stamp);
    const double exposure = raw_stamp + pipeline_->imageTimeOffset();
    const bool pose_covers = last_pose_stamp_ > 0.0 &&
                             exposure <= last_pose_stamp_ + defer_image_future_s_ &&
                             exposure >= last_pose_stamp_ - pose_gap_;
    if (pose_covers) {
      submitImageMessage(msg);
      return;
    }
    pending_images_.push_back(msg);
    while (pending_images_.size() > defer_image_queue_size_) {
      pending_images_.pop_front();
      ++images_deferred_dropped_;
    }
  }

  void submitImageMessage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    try {
      if (msg->encoding == "bgr8") {
        cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                     CV_8UC3, const_cast<std::uint8_t*>(msg->data.data()), msg->step);
        pipeline_->submitImage(view, seconds(msg->header.stamp), msg);
      } else {
        auto converted = cv_bridge::toCvCopy(msg, "bgr8");
        pipeline_->submitImage(converted->image, seconds(msg->header.stamp));
      }
      ++images_submitted_;
    } catch (const std::exception& e) {
      ++image_decode_fail_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "image decode: %s",
                           e.what());
    }
  }

  void drainPendingImages(double pose_stamp) {
    while (!pending_images_.empty()) {
      const auto& msg = pending_images_.front();
      const double exposure = seconds(msg->header.stamp) +
                              pipeline_->imageTimeOffset();
      if (exposure < pose_stamp - pose_gap_) {
        pending_images_.pop_front();
        ++images_deferred_dropped_;
        continue;
      }
      // Wait for a future LIO sample rather than clamping an old pose.
      if (exposure > pose_stamp + defer_image_future_s_) break;
      submitImageMessage(msg);
      pending_images_.pop_front();
      ++images_deferred_submitted_;
    }
  }

  void onFrame(const LioFrameMsg::ConstSharedPtr& msg) {
    ++frames_;
    if (msg->schema_version < 1 ||
        msg->schema_version > LioFrameMsg::SCHEMA_VERSION) {
      ++invalid_frames_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "bad LioFrame schema=%u", msg->schema_version);
      return;
    }
    if (!source_filter_.empty() && msg->source != source_filter_) {
      ++source_filtered_;
      return;
    }
    // Super-LIO uses header/scan-end. FL2 propagates this exact state to
    // image_time; explicitly select that source instead of assuming header is
    // the image-cut timestamp. Missing/invalid selected time is not remapped
    // to an arbitrary newer field.
    const PoseFrame pose_frame = toFl2PoseFrame(*msg);
    double stamp = 0.0;
    if (!selectFl2FrameStamp(pose_frame, pose_stamp_source_, stamp) ||
        !std::isfinite(stamp)) {
      ++invalid_frames_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "reject frame seq=%lu: selected pose timestamp "
                           "unavailable/invalid",
                           static_cast<unsigned long>(msg->sequence));
      return;
    }
    const Eigen::Matrix4d T_wl = fromPose(msg->state.lidar_pose);
    if (!finitePose(T_wl)) {
      ++pose_invalid_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "reject frame seq=%lu: invalid lidar_pose (no identity "
                           "fallback)",
                           static_cast<unsigned long>(msg->sequence));
      return;
    }
    pipeline_->submitOdom(T_wl, stamp);
    ++poses_;
    last_pose_stamp_ = stamp;
    latest_frame_stamp_ = stamp;
    latest_frame_sequence_ = msg->sequence;
    drainPendingImages(stamp);

    std::vector<Eigen::Vector3d> points;
    if (use_world_cloud_ && msg->has_world_cloud) {
      std::string error;
      fast_livo_split::CloudI cloud;
      if (fast_livo_split::fromCloudMsg(msg->world_cloud, cloud, &error)) {
        points.reserve(cloud.size());
        for (const auto& p : cloud.points) {
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
            points.emplace_back(p.x, p.y, p.z);
          }
        }
        ++world_clouds_;
        last_world_points_ = points.size();
      } else {
        ++world_cloud_fail_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "world cloud decode failed: %s", error.c_str());
      }
    }
    // msg.world_cloud and msg.points can be two encodings of the same FL2
    // _pv_list. Only use points as a fallback; merging both would double the
    // weight of identical depth anchors.
    if (use_frame_points_ && points.empty()) {
      std::size_t appended = 0;
      for (const auto& p : msg->points) {
        const auto& q = p.point_w;
        if (std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z)) {
          points.emplace_back(q.x, q.y, q.z);
          ++appended;
        }
      }
      frame_point_messages_ += appended > 0 ? 1 : 0;
      last_frame_points_ = appended;
    }
    if (!points.empty()) pipeline_->submitWorldCloud(points);

    if (msg->has_degeneracy) {
      superlivo_common::DegeneracySignature sig;
      sig.cond_t = msg->degeneracy_cond_t;
      sig.cond6 = msg->degeneracy_cond;
      sig.axes = msg->degeneracy_axes;
      sig.active = msg->degeneracy_active;
      sig.dir = Eigen::Vector3d(msg->degeneracy_dir_w.x, msg->degeneracy_dir_w.y,
                                msg->degeneracy_dir_w.z);
      if (sig.valid()) pipeline_->submitDegeneracy(sig);
    }
    last_frame_stamp_ = stamp;
    last_source_ = msg->source;
    ++accepted_frames_;
  }

  void onFactorSnapshot(const FactorSnapshot& snapshot) {
    ++snapshots_;
    last_snapshot_sequence_ = snapshot.sequence;
    if (!snapshot.valid || snapshot.observations.empty()) {
      ++rejected_empty_;
      writeTrace(snapshot, "empty");
      maybePublishPoseDelta();
      return;
    }
    if (!snapshot.T_wl.allFinite() || !snapshot.T_lc.allFinite()) {
      ++rejected_pose_;
      writeTrace(snapshot, "bad_pose");
      maybePublishPoseDelta();
      return;
    }
    VisualFactorMsg factor;
    factor.header.stamp = fast_livo_split::stampSeconds(snapshot.stamp);
    factor.header.frame_id = "camera_init";
    factor.schema_version = VisualFactorMsg::SCHEMA_VERSION;
    // m and 6D share one mailbox sequence space: the Super-LIO bridge's
    // duplicate filter does not key by factor kind.
    factor.sequence = ++factor_sequence_;
    factor.source = "a-image";
    factor.stamp = snapshot.exposure_stamp;
    factor.image_header_stamp = snapshot.stamp;
    factor.image_capture_time = snapshot.exposure_stamp;
    factor.host_pose_time = latest_frame_stamp_;
    factor.lio_sequence = latest_frame_sequence_;
    factor.factor_create_wall_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    factor.update_level = "iterative-reproj-6";
    factor.depth_source = "lio_map";
    factor.kind = VisualFactorMsg::KIND_REPROJECTION_M;
    factor.body_frame = "lidar";
    factor.pose_wb = toPose(snapshot.T_wl);
    factor.pose_bc = toPose(snapshot.T_lc);
    factor.fx = snapshot.fx;
    factor.fy = snapshot.fy;
    factor.cx = snapshot.cx;
    factor.cy = snapshot.cy;
    factor.quality = snapshot.quality;
    factor.max_age_s = max_factor_age_;
    factor.min_observations = min_observations_;
    factor.observations.reserve(snapshot.observations.size());
    for (const auto& src : snapshot.observations) {
      fast_livo_split_msgs::msg::VisualObservation dst;
      dst.point_id = static_cast<std::uint64_t>(src.feature_id);
      dst.stamp = snapshot.exposure_stamp;
      // host_stamp is the pose/exposure time; point_w is fixed in world.
      dst.host_stamp = snapshot.exposure_stamp;
      dst.point_w.x = src.p_world.x();
      dst.point_w.y = src.p_world.y();
      dst.point_w.z = src.p_world.z();
      // point_host is intentionally not fabricated: consumers recompute it
      // from point_w, pose_wb and pose_bc.
      dst.u = src.uv.x();
      dst.v = src.uv.y();
      dst.variance = src.variance;
      dst.weight = src.weight;
      dst.valid = src.valid;
      factor.observations.push_back(dst);
    }
    if (static_cast<std::uint32_t>(factor.observations.size()) < min_observations_) {
      ++rejected_min_obs_;
      writeTrace(snapshot, "too_few");
    } else {
      factor_pub_->publish(factor);
      ++factors_published_;
      last_observations_ = factor.observations.size();
      writeTrace(snapshot, "published");
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "[a-factor] seq=%lu stamp=%.6f obs=%zu quality=%.3f",
                           static_cast<unsigned long>(factor.sequence), factor.stamp,
                           factor.observations.size(), factor.quality);
    }
    // A correction can exist even when this frame's m-factor has too few rows.
    maybePublishPoseDelta();
  }

  void maybePublishPoseDelta() {
    if (!publish_pose_delta_) return;
    double stamp = 0.0;
    Eigen::Matrix4d T_delta = Eigen::Matrix4d::Identity();
    if (!pipeline_->takeCorrection(stamp, T_delta)) return;
    if (!T_delta.allFinite() || !std::isfinite(stamp)) {
      ++pose_rejected_;
      return;
    }
    const Eigen::Matrix3d R = T_delta.block<3, 3>(0, 0);
    const Eigen::AngleAxisd aa(R);
    const double dr = aa.angle();
    const double dp = T_delta.block<3, 1>(0, 3).norm();
    if (!std::isfinite(dr) || !std::isfinite(dp) || dr > 0.20 || dp > 1.0) {
      ++pose_rejected_;
      RCLCPP_WARN(get_logger(), "reject unsafe A delta stamp=%.6f dr=%.4f dp=%.4f",
                  stamp, dr, dp);
      return;
    }
    VisualFactorMsg factor;
    factor.header.stamp = fast_livo_split::stampSeconds(stamp);
    factor.header.frame_id = "camera_init";
    factor.schema_version = VisualFactorMsg::SCHEMA_VERSION;
    // Monotonic in the same sequence space as m-dimensional observations.
    factor.sequence = ++factor_sequence_;
    factor.source = "a-image-delta";
    factor.stamp = stamp;
    factor.image_capture_time = stamp;
    factor.image_header_stamp = stamp - pipeline_->imageTimeOffset();
    factor.host_pose_time = latest_frame_stamp_;
    factor.lio_sequence = latest_frame_sequence_;
    factor.factor_create_wall_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    factor.update_level = "post-update-pose6";
    factor.depth_source = "none";
    factor.kind = VisualFactorMsg::KIND_POSE_6D;
    factor.body_frame = "lidar";
    factor.pose_wb = toPose(T_delta);
    factor.pose_bc = toPose(Eigen::Matrix4d::Identity());
    factor.quality = 1.0;
    factor.max_age_s = max_factor_age_;
    factor.factor_convention = "T_target=T_delta*T_current";
    factor.h.fill(0.0);
    factor.b.fill(0.0);
    for (int i = 0; i < 3; ++i) {
      factor.h[i * 6 + i] = 1.0 / (pose_sigma_rot_ * pose_sigma_rot_);
      factor.h[(i + 3) * 6 + i + 3] = 1.0 / (pose_sigma_pos_ * pose_sigma_pos_);
    }
    factor_pub_->publish(factor);
    ++pose_published_;
    if (pose_trace_) {
      pose_trace_ << std::setprecision(17) << stamp << ',' << factor.sequence << ','
                  << dr << ',' << dp << ',';
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) pose_trace_ << T_delta(r, c) << (r == 3 && c == 3 ? '\n' : ' ');
      }
      pose_trace_.flush();
    }
  }

  void writeTrace(const FactorSnapshot& snapshot, const char* result) {
    if (!trace_) return;
    trace_ << std::setprecision(17) << snapshot.stamp << ','
           << snapshot.exposure_stamp << ',' << snapshot.sequence << ','
           << (snapshot.valid ? 1 : 0) << ',' << snapshot.observations.size() << ','
           << snapshot.quality << ',' << snapshot.T_wl(0, 3) << ','
           << snapshot.T_wl(1, 3) << ',' << snapshot.T_wl(2, 3) << ',' << result
           << '\n';
    trace_.flush();
  }

  void report() {
    RCLCPP_INFO(
        get_logger(),
        "[a-lio-image-stats] frames=%zu accepted=%zu invalid=%zu pose_bad=%zu "
        "source_filtered=%zu poses=%zu images=%zu submitted=%zu deferred=%zu defer_drop=%zu image_decode_fail=%zu world_clouds=%zu "
        "world_cloud_fail=%zu last_world=%zu last_frame_points=%zu snapshots=%zu "
        "published=%zu empty=%zu too_few=%zu pose_bad_snapshot=%zu last_obs=%zu "
        "pose_delta_pub=%zu pose_delta_reject=%zu last_stamp=%.6f source=%s",
        frames_, accepted_frames_, invalid_frames_, pose_invalid_, source_filtered_,
        poses_, images_, images_submitted_, images_deferred_submitted_,
        images_deferred_dropped_, image_decode_fail_, world_clouds_, world_cloud_fail_,
        last_world_points_, last_frame_points_, snapshots_, factors_published_,
        rejected_empty_, rejected_min_obs_, rejected_pose_, last_observations_,
        pose_published_, pose_rejected_, last_frame_stamp_, last_source_.c_str());
    if (pipeline_) RCLCPP_INFO(get_logger(), "%s", pipeline_->statsString().c_str());
  }

  std::string frame_topic_, image_topic_, factor_topic_, source_filter_;
  std::string trace_path_, pose_trace_path_;
  bool use_world_cloud_{true}, use_frame_points_{true}, publish_pose_delta_{false};
  uint32_t min_observations_{8};
  double max_factor_age_{0.2}, pose_sigma_rot_{0.0017}, pose_sigma_pos_{0.005};
  double pose_gap_{0.5};
  Fl2FrameStampSource pose_stamp_source_{Fl2FrameStampSource::kImageTime};
  double defer_image_future_s_{0.15};
  std::size_t defer_image_queue_size_{40};
  double last_pose_stamp_{-1.0};
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> pending_images_;
  rclcpp::Publisher<VisualFactorMsg>::SharedPtr factor_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<LioFrameMsg>::SharedPtr frame_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr degen_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::shared_ptr<VisualPipeline> pipeline_;
  std::ofstream trace_, pose_trace_;
  std::size_t frames_{0}, accepted_frames_{0}, invalid_frames_{0}, pose_invalid_{0};
  std::size_t poses_{0};
  std::size_t source_filtered_{0}, images_{0}, image_decode_fail_{0};
  std::size_t images_submitted_{0}, images_deferred_submitted_{0};
  std::size_t images_deferred_dropped_{0};
  std::size_t world_clouds_{0}, world_cloud_fail_{0}, frame_point_messages_{0};
  std::size_t last_world_points_{0}, last_frame_points_{0};
  std::size_t snapshots_{0}, factors_published_{0}, rejected_empty_{0};
  std::size_t rejected_min_obs_{0}, rejected_pose_{0}, last_observations_{0};
  std::size_t pose_published_{0}, pose_rejected_{0};
  std::uint64_t factor_sequence_{0}, last_snapshot_sequence_{0};
  std::uint64_t latest_frame_sequence_{0};
  double latest_frame_stamp_{0.0};
  double last_frame_stamp_{0.0};
  std::string last_source_;
};

}  // namespace
}  // namespace superlivo_a::combo

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<superlivo_a::combo::LioImageHost>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
