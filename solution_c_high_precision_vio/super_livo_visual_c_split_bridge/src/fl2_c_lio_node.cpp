// C-specific FL2 LIO host. It reuses LIVMapper's original sensor scheduling and
// lio_update_hook. C factors are applied at the END of handleLIO(), after the
// map and original odometry were published: deferred pose-6 only, no map
// rewrite and no full 19D photometric update.
#if defined(C_SPLIT_HAS_FL2) || defined(FAST_LIVO_SPLIT_HAS_FL2)

#include <atomic>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fast_livo_split/fl2_frame_bridge.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "super_livo_visual_c_split_bridge/fl2_pose6_updater.hpp"
#include "LIVMapper.h"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  try {
    node.declare_parameter<T>(name, fallback);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException&) {
    // Keep the existing declaration/value.
  }
  return node.get_parameter(name).get_value<T>();
}

class CFactorHost {
 public:
  explicit CFactorHost(rclcpp::Node::SharedPtr node) : node_(std::move(node)) {
    inject_ = param<bool>(*node_, "split.inject", false);
    topic_ = param<std::string>(*node_, "split.factor_topic", "/lio/visual_factor");
    only_source_ = param<std::string>(*node_, "split.only_source", "c-host-rays");
    options_.max_age_s = param<double>(*node_, "split.max_factor_age_s", 0.20);
    options_.max_residual_px = param<double>(*node_, "split.max_residual_px", 60.0);
    // The shared reprojection gate counts residual rows (2 per point).
    options_.min_observations = param<int>(*node_, "c_split.min_residual_rows", 8);
    options_.max_information = param<double>(*node_, "split.max_total_information", 1e12);
    options_.max_translation_m = param<double>(*node_, "c_split.max_translation_m", 0.05);
    options_.max_rotation_deg = param<double>(*node_, "c_split.max_rotation_deg", 2.0);
    const std::string trace_path = param<std::string>(
        *node_, "c_split.host_trace_csv", "");
    if (!trace_path.empty()) {
      trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (trace_) {
        trace_ << std::setprecision(17)
               << "host_stamp,sequence,result,rows,dx_rot_x,dx_rot_y,dx_rot_z,"
                  "dx_pos_x,dx_pos_y,dx_pos_z\n";
      }
    }
    const std::string pose_path = param<std::string>(
        *node_, "c_split.corrected_tum_path", "");
    if (!pose_path.empty()) {
      pose_file_.open(pose_path, std::ios::out | std::ios::trunc);
      if (pose_file_) {
        pose_file_ << std::setprecision(12)
                   << "stamp,raw_px,raw_py,raw_pz,raw_qx,raw_qy,raw_qz,raw_qw,"
                      "corr_px,corr_py,corr_pz,corr_qx,corr_qy,corr_qz,corr_qw\n";
      }
    }
    if (inject_) {
      factor_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::VisualFactor>(
          topic_, rclcpp::QoS(20).best_effort(),
          [this](fast_livo_split_msgs::msg::VisualFactor::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ = *msg;
            has_latest_ = true;
            ++received_;
          });
    }
    // Stats are emitted from onLio(), never via an extra wall timer: FL2's
    // mapper::run owns its executor and additional timers were implicated in
    // early-frame instability during adaptation.
  }

  void onLio(LIVMapper& mapper) {
    ++frames_;
    if (frames_ % 50 == 0) {
      RCLCPP_INFO(node_->get_logger(),
                  "[fl2-c-host] frames=%lu received=%lu applied=%lu rejected=%lu "
                  "stale=%lu duplicate=%lu empty=%lu inject=%d",
                  static_cast<unsigned long>(frames_),
                  static_cast<unsigned long>(received_),
                  static_cast<unsigned long>(applied_),
                  static_cast<unsigned long>(rejected_),
                  static_cast<unsigned long>(stale_),
                  static_cast<unsigned long>(duplicate_),
                  static_cast<unsigned long>(empty_), inject_ ? 1 : 0);
    }
    const double stamp = mapper.LidarMeasures.last_lio_update_time;
    Eigen::Isometry3d T_raw = Eigen::Isometry3d::Identity();
    T_raw.linear() = mapper._state.rot_end;
    T_raw.translation() = mapper._state.pos_end;

    if (inject_) {
      fast_livo_split_msgs::msg::VisualFactor factor;
      bool have = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_latest_) {
          factor = latest_;
          have = true;
        }
      }
      if (!have) {
        ++empty_;
      } else if (!only_source_.empty() && factor.source != only_source_) {
        ++filtered_;
      } else if (sequence_gate_.duplicate(factor.sequence)) {
        ++duplicate_;
      } else if (factor.stamp > stamp + options_.max_future_s) {
        // Retry a future factor after LIO catches up; do not consume it.
      } else {
        super_livo_c_split::Fl2Pose6State state;
        state.T_wi = T_raw;
        state.cov = mapper._state.cov;
        state.velocity = mapper._state.vel_end;
        state.bias_gyro = mapper._state.bias_g;
        state.bias_accel = mapper._state.bias_a;
        state.gravity = mapper._state.gravity;
        state.exposure = mapper._state.inv_expo_time;
        auto result = super_livo_c_split::applyFl2Pose6Factor(
            factor, stamp, state, options_);
        if (result.applied) {
          mapper._state.rot_end = state.T_wi.linear();
          mapper._state.pos_end = state.T_wi.translation();
          mapper._state.cov = state.cov;
          // Seed the high-frequency IMU forward chain with the accepted pose.
          // state_propagat remains the original LIO anchor for the next image.
          if (mapper.imu_prop_enable) {
            mapper.latest_ekf_state = mapper._state;
            mapper.latest_ekf_time = stamp;
            mapper.state_update_flg = true;
          }
          ++applied_;
          sequence_gate_.consume(factor.sequence);
        } else if (result.reason == "stale_or_clock") {
          ++stale_;
          sequence_gate_.consume(factor.sequence);
        } else {
          ++rejected_;
          sequence_gate_.consume(factor.sequence);
        }
        trace(stamp, factor, result);
      }
    }
    writePose(stamp, T_raw, mapper);
  }

  uint64_t frames() const { return frames_; }

 private:
  static Eigen::Quaterniond quat(const Eigen::Isometry3d& T) {
    return Eigen::Quaterniond(T.linear());
  }

  void writePose(double stamp, const Eigen::Isometry3d& raw, LIVMapper& mapper) {
    if (!pose_file_) return;
    Eigen::Isometry3d corr = Eigen::Isometry3d::Identity();
    corr.linear() = mapper._state.rot_end;
    corr.translation() = mapper._state.pos_end;
    const Eigen::Quaterniond qr = quat(raw);
    const Eigen::Quaterniond qc = quat(corr);
    pose_file_ << stamp << ','
               << raw.translation().x() << ',' << raw.translation().y() << ','
               << raw.translation().z() << ',' << qr.x() << ',' << qr.y() << ','
               << qr.z() << ',' << qr.w() << ','
               << corr.translation().x() << ',' << corr.translation().y() << ','
               << corr.translation().z() << ',' << qc.x() << ',' << qc.y() << ','
               << qc.z() << ',' << qc.w() << '\n';
    pose_file_.flush();
  }

  void trace(double stamp, const fast_livo_split_msgs::msg::VisualFactor& factor,
             const super_livo_c_split::Fl2Pose6Result& result) {
    if (!trace_) return;
    trace_ << stamp << ',' << factor.sequence << ',' << result.reason << ','
           << result.rows;
    for (int i = 0; i < 6; ++i) trace_ << ',' << result.dx[i];
    trace_ << '\n';
    trace_.flush();
  }

  rclcpp::Node::SharedPtr node_;
  super_livo_c_split::Fl2Pose6Options options_;
  std::string topic_, only_source_;
  bool inject_{false};
  rclcpp::Subscription<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr factor_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  std::mutex mutex_;
  fast_livo_split_msgs::msg::VisualFactor latest_;
  bool has_latest_{false};
  super_livo_c_split::Fl2SequenceGate sequence_gate_;
  uint64_t frames_{0}, received_{0}, applied_{0}, rejected_{0}, stale_{0};
  uint64_t duplicate_{0}, empty_{0}, filtered_{0};
  std::ofstream trace_, pose_file_;
};

std::unique_ptr<CFactorHost> g_factor_host;
bool g_frame_enabled{true};

}  // namespace

int main(int argc, char** argv) {
  std::vector<char*> args;
  args.reserve(argc + 3);
  for (int i = 0; i < argc; ++i) args.push_back(argv[i]);
  std::vector<std::string> extra{"-p", "split.vio_update_en:=false"};
  for (auto& arg : extra) args.push_back(arg.data());
  int extended_argc = static_cast<int>(args.size());
  char** extended_argv = args.data();
  rclcpp::init(extended_argc, extended_argv);

  auto aux = std::make_shared<rclcpp::Node>("fl2_c_lio_aux");
  image_transport::ImageTransport it(aux);
  rclcpp::NodeOptions options;
  options.parameter_overrides(aux->get_node_options().parameter_overrides());
  LIVMapper mapper(aux, "laserMapping", options);
  mapper.initializeSubscribersAndPublishers(aux, it);

  auto node = mapper.node;
  // Keep D's construction order: frame publisher first, then optional C host.
  const std::string frame_topic = node->declare_parameter<std::string>(
      "split.frame_topic", "/lio/fl2_c/frame");
  auto frame_pub = node->create_publisher<fast_livo_split_msgs::msg::LioFrame>(
      frame_topic, rclcpp::QoS(5).best_effort());
  const bool frame_enabled = param<bool>(*node, "c_split.frame_enabled", true);
  const bool host_enabled = param<bool>(*node, "c_split.host_enabled", true);
  if (host_enabled) g_factor_host = std::make_unique<CFactorHost>(node);
  g_frame_enabled = frame_enabled;
  std::atomic<uint64_t> sequence{0};
  mapper.vio_update_en = false;
  mapper.lio_update_hook = [&node, &frame_pub, &sequence](LIVMapper& m) {
    if (g_factor_host) g_factor_host->onLio(m);
    if (!g_frame_enabled) return;
    auto msg = fast_livo_split::makeFl2LioFrame(m, ++sequence);
    frame_pub->publish(msg);
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "[fl2-c-lio] frame=%lu points=%zu map_mode=%u",
                         static_cast<unsigned long>(msg.sequence),
                         msg.points.size(), msg.map_mode);
  };
  RCLCPP_INFO(node->get_logger(),
              "[fl2-c-lio] C factor host ready; host_enabled=%d frame_enabled=%d "
              "frame=%s body_frame=imu state_update=pose6-only "
              "timing=deferred-post-lio map_effect=next-frame-no-map-rewrite",
              host_enabled ? 1 : 0, frame_enabled ? 1 : 0, frame_topic.c_str());

  std::thread aux_spin([&aux]() {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(aux);
    rclcpp::Rate rate(100);
    while (rclcpp::ok()) {
      executor.spin_some();
      rate.sleep();
    }
  });
  mapper.run(aux);
  if (aux_spin.joinable()) aux_spin.join();
  rclcpp::shutdown();
  return 0;
}

#else
#include <cstdio>
int main() {
  std::fprintf(stderr, "C split bridge was built without FAST-LIVO2 support\n");
  return 2;
}
#endif
