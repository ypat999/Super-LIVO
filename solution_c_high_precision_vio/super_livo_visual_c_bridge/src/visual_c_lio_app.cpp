// ============================================================================
// 方案 C · visual_c ↔ Super-LIO 可选单体桥接
// ----------------------------------------------------------------------------
// c.inject=false（默认）时不建立因子邮箱、不注册观测回调；visual_c 仍可独立
// 运行。开启后，ExternalObserve() 在 LIO 雷达观测之后调用 UpdateObserveFull，
// 每次重新线性化当前位姿；无新鲜/足够观测时直接返回，不改变主轨迹。
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#ifdef LIVOX_SUPPORT
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

#include "ros/ROSWrapper.h"
#include "lio/super_lio.h"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_c/bridge/lio_factor_bridge.hpp"
#include "super_livo_visual_c/factor/factor_mailbox.hpp"
#include "super_livo_visual_c/bridge/lio_depth_history.hpp"
#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& def) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, def);
}

class RosParams : public superlivo_c::ParamSource {
 public:
  explicit RosParams(rclcpp::Node& node) : node_(node) {}
  bool getBool(const std::string& n, bool d) override {
    return param<bool>(node_, "super_livo_visual." + n, d);
  }
  int getInt(const std::string& n, int d) override {
    return param<int>(node_, "super_livo_visual." + n, d);
  }
  double getDouble(const std::string& n, double d) override {
    return param<double>(node_, "super_livo_visual." + n, d);
  }
  std::string getString(const std::string& n, const std::string& d) override {
    return param<std::string>(node_, "super_livo_visual." + n, d);
  }
  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    return param<std::vector<double>>(node_, "super_livo_visual." + n, d);
  }

 private:
  rclcpp::Node& node_;
};

class VisualCSuperLIO : public LI2Sup::SuperLIO {
 public:
  void configure(bool visual_active, bool inject, std::string depth_source,
                 double depth_max_scan_dt,
                 superlivo_c::LioBridgeOptions options,
                 Eigen::Isometry3d T_ic, double fx, double fy, double cx, double cy,
                 const std::string& tum_path, const std::string& processed_dump_path,
                 rclcpp::Clock::SharedPtr clock) {
    wrapper_clock_ = std::move(clock);
    visual_active_ = visual_active;
    inject_ = inject;
    depth_source_ = std::move(depth_source);
    depth_max_scan_dt_ = depth_max_scan_dt;
    options_ = options;
    options_.use_external_host_depth = depth_source_ == "lio_scan";
    options_.enabled = visual_active;
    T_ic_ = T_ic;
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
    if (!tum_path.empty()) {
      tum_file_.open(tum_path, std::ios::out | std::ios::trunc);
      tum_file_ << std::fixed << std::setprecision(9);
    }
    if (!processed_dump_path.empty()) {
      processed_dump_.open(processed_dump_path, std::ios::out | std::ios::trunc);
      processed_dump_ << std::setprecision(12)
                      << "stamp,sequence,tracking_valid,scale_valid,landmark_id,"
                         "host_stamp,u,v,bx,by,bz,rho,quality,depth_valid\n";
    }
  }

  void setMailbox(std::shared_ptr<superlivo_c::FactorMailbox> mailbox) {
    mailbox_ = std::move(mailbox);
  }

  void onLioOutput(const OutputData& data) override {
    if (data.is_undistort_only) return;
    if (visual_active_) {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = data.state.R.R().cast<double>();
      T.translation() = data.state.p.cast<double>();
      history_.add(data.state.timestamp, T);
      last_output_stamp_.store(data.state.timestamp);
      if (depth_source_ == "lio_scan" && data.has_world_pc && data.world_pc) {
        std::vector<Eigen::Vector3f> points;
        points.reserve(data.world_pc->size());
        for (const auto& p : data.world_pc->points) {
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
            points.emplace_back(p.x, p.y, p.z);
          }
        }
        depth_history_.add(data.state.timestamp, std::move(points));
      }
    }
    if (tum_file_.is_open()) {
      const Eigen::Quaterniond q(data.state.R.R().cast<double>());
      tum_file_ << data.state.timestamp << ' ' << data.state.p.x() << ' '
                << data.state.p.y() << ' ' << data.state.p.z() << ' '
                << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
      tum_file_.flush();
    }
  }

  void ExternalObserve() override {
    if (!visual_active_ || !mailbox_) return;
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    const auto state = eskf()->GetKFState();
    const double stamp = eskf()->GetTime();
    Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();
    T_current.linear() = state.pose.R_.cast<double>();
    T_current.translation() = state.pose.t_.cast<double>();

    superlivo_c::FactorSnapshot snapshot;
    // Observe() invokes ExternalObserve twice around trust arbitration. Only
    // the second call (after checkPoseTrust) is the injection point.
    if (stamp != last_lio_time_) {
      last_lio_time_ = stamp;
      external_calls_for_stamp_ = 0;
    }
    ++external_calls_for_stamp_;
    if (external_calls_for_stamp_ != 2) {
      ++duplicate_call_;
      return;
    }

    if (!mailbox_->consumeLatest(last_sequence_, snapshot)) {
      ++empty_;
      if (last_received_snapshot_stamp_ > 0.0 &&
          stamp - last_received_snapshot_stamp_ > options_.max_snapshot_age_s) {
        markVisualOutage(stamp);
      }
      if (empty_ % 200 == 1) {
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("visual_c_lio"),
                             *wrapper_clock_, 10000,
                             "[C-factor] no fresh visual snapshot; pure-LIO fallback");
      }
      return;
    }
    last_received_snapshot_stamp_ = snapshot.stamp;
    if (std::abs(stamp - snapshot.stamp) > options_.max_snapshot_age_s) {
      ++stale_;
      markVisualOutage(stamp);
      return;
    }

    last_snapshot_age_s_ = stamp - snapshot.stamp;
    max_snapshot_age_seen_s_ = std::max(max_snapshot_age_seen_s_,
                                        std::abs(last_snapshot_age_s_));
    if (std::abs(last_snapshot_age_s_) <= options_.max_snapshot_age_s) {
      markVisualRecovered(stamp);
    }

    if (depth_source_ == "lio_scan") {
      std::map<double, std::vector<float>> host_depth_maps;
      for (auto& obs : snapshot.observations) {
        auto map_it = host_depth_maps.find(obs.host_stamp);
        if (map_it == host_depth_maps.end()) {
          Eigen::Isometry3d T_host;
          std::vector<float> depth;
          if (history_.interpolate(obs.host_stamp, T_host)) {
            depth_history_.buildHostDepthMap(
                obs.host_stamp, T_host, T_ic_, fx_, fy_, cx_, cy_,
                options_.gate.image_width, options_.gate.image_height,
                depth_max_scan_dt_, options_.gate.min_depth_m,
                options_.gate.max_depth_m, depth);
          }
          map_it = host_depth_maps.emplace(obs.host_stamp, std::move(depth)).first;
        }
        const double bn = std::max(1e-12, obs.bearing.norm());
        const double bz = obs.bearing.z() / bn;
        if (bz <= 1e-9) {
          obs.depth_valid = false;
          continue;
        }
        const double uh = fx_ * (obs.bearing.x() / bn) / bz + cx_;
        const double vh = fy_ * (obs.bearing.y() / bn) / bz + cy_;
        const float d = superlivo_c::LioScanDepthHistory::lookup(
            map_it->second, options_.gate.image_width,
            options_.gate.image_height, uh, vh, depth_radius_);
        ++depth_lookups_;
        if (std::isfinite(d) && d > 0.0f) {
          obs.rho = 1.0 / static_cast<double>(d);
          obs.depth_valid = true;
          ++depth_hits_;
        } else {
          obs.rho = 0.0;
          obs.depth_valid = false;
        }
      }
    }

    if (processed_dump_) {
      for (const auto& o : snapshot.observations) {
        processed_dump_ << snapshot.stamp << ',' << snapshot.sequence << ','
                        << (snapshot.tracking_valid ? 1 : 0) << ','
                        << (snapshot.scale_valid ? 1 : 0) << ',' << o.landmark_id << ','
                        << o.host_stamp << ',' << o.uv.x() << ',' << o.uv.y() << ','
                        << o.bearing.x() << ',' << o.bearing.y() << ','
                        << o.bearing.z() << ',' << o.rho << ',' << o.quality << ','
                        << (o.depth_valid ? 1 : 0) << '\n';
      }
    }

    // Select/gate once at the pre-update pose, then keep the observation set
    // and robust weights fixed across ESKF iterations. Only H/r are recomputed.
    Eigen::Isometry3d T_pre = T_current;
    const auto build_begin = std::chrono::steady_clock::now();
    auto selected = superlivo_c::buildLioVisualFactor(
        snapshot, history_, T_pre, stamp, T_ic_, fx_, fy_, cx_, cy_, options_);
    const double build_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - build_begin)
                                .count();
    ++build_calls_;
    build_ms_total_ += build_ms;
    build_ms_max_ = std::max(build_ms_max_, build_ms);
    for (const auto& [reason, count] : selected.stats.rejected) {
      rejection_reasons_[reason] += count;
    }
    if (selected.candidates > 0) last_candidates_ = selected.candidates;
    if (!selected.valid) {
      ++rejected_;
      return;
    }
    const auto items = selected.items;
    if (recovery_accept_pending_) {
      RCLCPP_INFO(rclcpp::get_logger("visual_c_lio"),
                  "[C-factor] first fresh gated update after recovery at LIO t=%.3f "
                  "snapshot_age=%.3fs factors=%d mode=%s",
                  stamp, last_snapshot_age_s_, selected.used,
                  inject_ ? "inject" : "shadow");
      recovery_accept_pending_ = false;
      ++post_recovery_updates_;
    }
    if (!inject_) {
      // Shadow mode exercises the same gating/Jacobian assembly but never
      // calls UpdateObserveFull, so the LIO trajectory stays bit-identical.
      ++shadow_updates_;
      shadow_used_ += selected.used;
      return;
    }
    ++updates_;
    used_ += selected.used;
    std::vector<double> pre_squared(items.size(), -1.0);
    for (std::size_t i = 0; i < items.size(); ++i) {
      Eigen::Isometry3d T_host;
      if (!history_.interpolate(items[i].observation.host_stamp, T_host)) continue;
      auto f = superlivo_c::gateAndLinearizeReprojection(
          items[i].observation, T_current, T_host, true, T_ic_, stamp,
          fx_, fy_, cx_, cy_, options_.gate, nullptr);
      if (f.accepted) pre_squared[i] = f.residual.squaredNorm();
    }

    const auto update_begin = std::chrono::steady_clock::now();
    auto ok = eskf()->UpdateObserveFull(
        [&](const LI2Sup::ESKF::KFState& kf_state, Eigen::MatrixXd& H,
            Eigen::VectorXd& r, Eigen::MatrixXd& Rm) {
          Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
          T.linear() = kf_state.pose.R_.cast<double>();
          T.translation() = kf_state.pose.t_.cast<double>();
          const int m = static_cast<int>(items.size()) * 2;
          H.resize(m, 18);
          r.resize(m);
          Rm = Eigen::MatrixXd::Identity(m, m);
          H.setZero();
          int row = 0;
          for (const auto& item : items) {
            Eigen::Isometry3d T_host;
            if (!history_.interpolate(item.observation.host_stamp, T_host)) {
              H.middleRows<2>(row).setZero();
              r.segment<2>(row).setZero();
              row += 2;
              continue;
            }
            auto f = superlivo_c::gateAndLinearizeReprojection(
                item.observation, T, T_host, true, T_ic_, stamp,
                fx_, fy_, cx_, cy_, options_.gate, nullptr);
            if (!f.accepted) {
              // Keep dimension stable but make this row exactly uninformative.
              H.middleRows<2>(row).setZero();
              r.segment<2>(row).setZero();
              row += 2;
              continue;
            }
            const double w = item.sqrt_information;
            H.block<2, 3>(row, 0) = w * f.jacobian.block<2, 3>(0, 0);
            H.block<2, 3>(row, 3) =
                w * f.jacobian.block<2, 3>(0, 3) * T.linear().transpose();
            r.segment<2>(row) = -w * f.residual;
            row += 2;
          }
        });
    update_ms_total_ += std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - update_begin)
                             .count();
    const auto post = eskf()->GetKFState();
    Eigen::Isometry3d T_post = Eigen::Isometry3d::Identity();
    T_post.linear() = post.pose.R_.cast<double>();
    T_post.translation() = post.pose.t_.cast<double>();
    for (std::size_t i = 0; i < items.size(); ++i) {
      if (pre_squared[i] < 0.0) continue;
      const auto& item = items[i];
      Eigen::Isometry3d T_host;
      if (!history_.interpolate(item.observation.host_stamp, T_host)) continue;
      auto f = superlivo_c::gateAndLinearizeReprojection(
          item.observation, T_post, T_host, true, T_ic_, stamp,
          fx_, fy_, cx_, cy_, options_.gate, nullptr);
      if (!f.accepted) continue;
      // Paired pre/post statistic on exactly the same accepted observations.
      pre_residual_sq_ += pre_squared[i];
      post_residual_sq_ += f.residual.squaredNorm();
      ++post_residual_n_;
    }
    if (!ok) {
      ++rejected_;
    }
  }

  void markVisualOutage(double stamp) {
    if (!in_visual_outage_) {
      in_visual_outage_ = true;
      ++outage_episodes_;
      outage_start_stamp_ = stamp;
      RCLCPP_WARN(rclcpp::get_logger("visual_c_lio"),
                  "[C-factor] visual outage at LIO t=%.3f (> %.3fs no snapshot); "
                  "pure-LIO fallback",
                  stamp, options_.max_snapshot_age_s);
    }
  }

  void markVisualRecovered(double stamp) {
    if (in_visual_outage_) {
      in_visual_outage_ = false;
      recovery_accept_pending_ = true;
      ++recovery_episodes_;
      RCLCPP_INFO(rclcpp::get_logger("visual_c_lio"),
                  "[C-factor] visual recovered at LIO t=%.3f after %.3fs; "
                  "only fresh gated observations are accepted",
                  stamp, stamp - outage_start_stamp_);
    }
  }

  void report() {
    if (!visual_active_) return;
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    const auto mb = mailbox_ ? mailbox_->stats() : superlivo_c::FactorMailbox::Stats{};
    std::string reasons;
    for (const auto& [reason, count] : rejection_reasons_) {
      reasons += " " + reason + "=" + std::to_string(count);
    }
    RCLCPP_INFO(rclcpp::get_logger("visual_c_lio"),
                "[C-factor] mode=%s push=%lu consume=%lu overwrite=%lu updates=%lu "
                "shadow_updates=%lu reject=%lu empty=%lu stale=%lu used=%lu "
                "shadow_used=%lu last_candidates=%d host_ooo=%lu "
                "build_ms(total=%.1f max=%.2f) update_ms(total=%.1f) "
                "snapshot_age_last=%.3f max_abs=%.3f outage=%lu recovered=%lu "
                "post_recovery_updates=%lu residual_rms_pre=%.3f_px "
                "post=%.3f_px (n=%lu/%lu) depth=%s depth_hits=%lu/%lu "
                "scans=%lu points=%lu reasons:%s",
                inject_ ? "inject" : "shadow",
                static_cast<unsigned long>(mb.pushed),
                static_cast<unsigned long>(mb.consumed),
                static_cast<unsigned long>(mb.overwritten),
                static_cast<unsigned long>(updates_),
                static_cast<unsigned long>(shadow_updates_),
                static_cast<unsigned long>(rejected_),
                static_cast<unsigned long>(empty_),
                static_cast<unsigned long>(stale_),
                static_cast<unsigned long>(used_),
                static_cast<unsigned long>(shadow_used_), last_candidates_,
                static_cast<unsigned long>(history_.outOfOrder()),
                build_ms_total_, build_ms_max_, update_ms_total_,
                last_snapshot_age_s_, max_snapshot_age_seen_s_,
                static_cast<unsigned long>(outage_episodes_),
                static_cast<unsigned long>(recovery_episodes_),
                static_cast<unsigned long>(post_recovery_updates_),
                std::sqrt(pre_residual_sq_ / std::max<std::uint64_t>(1, post_residual_n_)),
                std::sqrt(post_residual_sq_ / std::max<std::uint64_t>(1, post_residual_n_)),
                static_cast<unsigned long>(post_residual_n_),
                static_cast<unsigned long>(post_residual_n_),
                depth_source_.c_str(),
                static_cast<unsigned long>(depth_hits_),
                static_cast<unsigned long>(depth_lookups_),
                static_cast<unsigned long>(depth_history_.stats().scans),
                static_cast<unsigned long>(depth_history_.stats().points),
                reasons.c_str());
  }

 private:
  bool visual_active_{false};
  bool inject_{false};
  std::string depth_source_{"vio"};
  double depth_max_scan_dt_{0.50};
  int depth_radius_{2};
  std::uint64_t depth_hits_{0}, depth_lookups_{0};
  superlivo_c::LioScanDepthHistory depth_history_{30.0};
  superlivo_c::LioBridgeOptions options_;
  Eigen::Isometry3d T_ic_{Eigen::Isometry3d::Identity()};
  double fx_{0}, fy_{0}, cx_{0}, cy_{0};
  std::shared_ptr<superlivo_c::FactorMailbox> mailbox_;
  std::mutex stats_mutex_;
  superlivo_c::LioPoseHistory history_{30.0};
  std::uint64_t last_sequence_{0};
  std::atomic<double> last_output_stamp_{0.0};
  double last_lio_time_{-1.0};
  int external_calls_for_stamp_{0};
  std::uint64_t updates_{0}, shadow_updates_{0}, rejected_{0}, empty_{0};
  std::uint64_t stale_{0}, used_{0}, shadow_used_{0};
  std::uint64_t duplicate_call_{0}, build_calls_{0};
  double build_ms_total_{0.0}, build_ms_max_{0.0}, update_ms_total_{0.0};
  double pre_residual_sq_{0.0}, post_residual_sq_{0.0};
  std::uint64_t post_residual_n_{0};
  double last_snapshot_age_s_{0.0}, max_snapshot_age_seen_s_{0.0};
  double last_received_snapshot_stamp_{-1e100}, outage_start_stamp_{0.0};
  bool in_visual_outage_{false};
  std::uint64_t outage_episodes_{0}, recovery_episodes_{0};
  std::uint64_t post_recovery_updates_{0};
  bool recovery_accept_pending_{false};
  int last_candidates_{0};
  std::map<std::string, std::uint64_t> rejection_reasons_;
  std::ofstream tum_file_;
  std::ofstream processed_dump_;
  rclcpp::Clock::SharedPtr wrapper_clock_;
};

Eigen::Isometry3d loadTic(rclcpp::Node& node) {
  auto values = param<std::vector<double>>(node, "super_livo_visual.calib.T_imu_cam",
                                           {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  if (values.size() == 16) {
    Eigen::Matrix4d m;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) m(r, c) = values[4 * r + c];
    T.linear() = m.block<3, 3>(0, 0);
    T.translation() = m.block<3, 1>(0, 3);
  }
  return T;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>();
  auto lio = std::make_shared<VisualCSuperLIO>();
  lio->setROSWrapper(wrapper);
  wrapper->setSuperLIO(lio);
  lio->init();

  const std::string offline_bag =
      param<std::string>(*wrapper, "c.offline_bag", std::string(""));
  if (!offline_bag.empty()) {
    // Must be set before VisualCPipeline reads backend.num_threads. Match
    // visual_c_app's deterministic offline mode: fixed Ceres/Eigen/OpenCV
    // reduction order in addition to sequential bag feeding.
    (void)param<int>(*wrapper, "super_livo_visual.backend.num_threads", 1);
    wrapper->set_parameter(
        rclcpp::Parameter("super_livo_visual.backend.num_threads", 1));
    Eigen::setNbThreads(1);
    cv::setNumThreads(1);
  }

  const bool inject = param<bool>(*wrapper, "c.inject", false);
  const bool enable_visual = param<bool>(*wrapper, "c.enable_visual", false) || inject;
  superlivo_c::LioBridgeOptions options;
  options.enabled = enable_visual;
  options.max_snapshot_age_s = param<double>(*wrapper, "c.max_snapshot_age_s", 0.20);
  options.min_observations = param<int>(*wrapper, "c.min_observations", 20);
  options.max_factors_per_update = param<int>(*wrapper, "c.max_factors_per_update", 120);
  options.information_per_pixel = 1.0 /
      std::pow(param<double>(*wrapper, "c.sigma_px", 2.0), 2);
  options.max_total_information = param<double>(*wrapper, "c.max_total_information", 200.0);
  options.gate.max_age_s = options.max_snapshot_age_s;
  options.gate.max_residual_px = param<double>(*wrapper, "c.max_residual_px", 80.0);
  options.gate.huber_delta_px = param<double>(*wrapper, "c.huber_delta_px", 8.0);
  options.gate.image_width = static_cast<int>(
      param<double>(*wrapper, "super_livo_visual.cam_width", 640.0));
  options.gate.image_height = static_cast<int>(
      param<double>(*wrapper, "super_livo_visual.cam_height", 512.0));

  const double scale = param<double>(*wrapper, "super_livo_visual.scale", 0.5);
  (void)scale;
  const double fx = param<double>(*wrapper, "super_livo_visual.cam_fx", 646.78472);
  const double fy = param<double>(*wrapper, "super_livo_visual.cam_fy", 646.65775);
  const double cx = param<double>(*wrapper, "super_livo_visual.cam_cx", 313.456795);
  const double cy = param<double>(*wrapper, "super_livo_visual.cam_cy", 261.399612);
  const std::string tum_path = param<std::string>(*wrapper, "c.tum_path", "");
  const std::string processed_dump_path =
      param<std::string>(*wrapper, "c.processed_factor_dump", "");
  const std::string depth_source =
      param<std::string>(*wrapper, "c.depth_source", "vio");
  const double depth_max_scan_dt =
      param<double>(*wrapper, "c.depth_max_scan_dt", 0.50);
  if (depth_source != "vio" && depth_source != "lio_scan") {
    RCLCPP_ERROR(wrapper->get_logger(),
                 "[C-bridge] invalid c.depth_source=%s (expected vio|lio_scan)",
                 depth_source.c_str());
    return 2;
  }
  lio->configure(enable_visual, inject, depth_source, depth_max_scan_dt, options,
                 loadTic(*wrapper), fx, fy, cx, cy, tum_path,
                 processed_dump_path, wrapper->get_clock());

  std::shared_ptr<superlivo_c::VisualCPipeline> pipeline;
  std::shared_ptr<superlivo_c::FactorMailbox> mailbox;
  if (enable_visual) {
    mailbox = std::make_shared<superlivo_c::FactorMailbox>();
    lio->setMailbox(mailbox);
    RosParams params(*wrapper);
    pipeline = std::make_shared<superlivo_c::VisualCPipeline>(params);
    RCLCPP_INFO(wrapper->get_logger(),
                "[C-bridge] visual=on：%s",
                inject ? "直接因子更新开启" : "shadow 只记录不更新");
  } else {
    RCLCPP_INFO(wrapper->get_logger(),
                "[C-bridge] c.enable_visual=false/c.inject=false：不创建 visual_c");
  }
  const double fault_drop_begin =
      param<double>(*wrapper, "c.fault_drop_stamp_begin", -1.0);
  const double fault_drop_end =
      param<double>(*wrapper, "c.fault_drop_stamp_end", -1.0);
  auto dropped_snapshots = std::make_shared<std::atomic<std::uint64_t>>(0);
  const std::string factor_dump_path =
      param<std::string>(*wrapper, "c.factor_dump", "");
  auto factor_dump = std::make_shared<std::ofstream>();
  auto factor_dump_mutex = std::make_shared<std::mutex>();
  if (!factor_dump_path.empty()) {
    factor_dump->open(factor_dump_path, std::ios::out | std::ios::trunc);
    if (*factor_dump) {
      *factor_dump << std::setprecision(12)
                   << "stamp,sequence,tracking_valid,scale_valid,landmark_id,"
                      "host_stamp,u,v,bx,by,bz,rho,quality,depth_valid\n";
    } else {
      RCLCPP_WARN(wrapper->get_logger(), "[C-factor] cannot open dump: %s",
                  factor_dump_path.c_str());
    }
  }
  if (mailbox) {
    pipeline->setFactorCallback(
        [mailbox, fault_drop_begin, fault_drop_end, dropped_snapshots,
         factor_dump, factor_dump_mutex](
            const superlivo_c::FactorSnapshot& s) {
          if (*factor_dump) {
            std::lock_guard<std::mutex> lock(*factor_dump_mutex);
            for (const auto& o : s.observations) {
              *factor_dump << s.stamp << ',' << s.sequence << ','
                           << (s.tracking_valid ? 1 : 0) << ','
                           << (s.scale_valid ? 1 : 0) << ',' << o.landmark_id << ','
                           << o.host_stamp << ',' << o.uv.x() << ',' << o.uv.y() << ','
                           << o.bearing.x() << ',' << o.bearing.y() << ','
                           << o.bearing.z() << ',' << o.rho << ',' << o.quality << ','
                           << (o.depth_valid ? 1 : 0) << '\n';
            }
          }
          if (fault_drop_begin >= 0.0 && s.stamp >= fault_drop_begin &&
              (fault_drop_end < 0.0 || s.stamp < fault_drop_end)) {
            ++*dropped_snapshots;
            return;
          }
          mailbox->push(s);
        });
  }
  if (pipeline) {
    pipeline->setLogCallback([](superlivo_c::VisualCPipeline::LogLevel level,
                              const std::string& message) {
    if (level == superlivo_c::VisualCPipeline::LogLevel::kWarn) {
      RCLCPP_WARN(rclcpp::get_logger("visual_c"), "%s", message.c_str());
    } else if (level == superlivo_c::VisualCPipeline::LogLevel::kError) {
      RCLCPP_ERROR(rclcpp::get_logger("visual_c"), "%s", message.c_str());
    } else {
      RCLCPP_INFO(rclcpp::get_logger("visual_c"), "%s", message.c_str());
    }
    });
  }

  const std::string image_topic =
      param<std::string>(*wrapper, "super_livo_visual.image_topic", "/left_camera/image");
  const std::string imu_topic =
      param<std::string>(*wrapper, "super_livo_visual.imu_topic", "/livox/imu");
  const double image_offset =
      param<double>(*wrapper, "super_livo_visual.img_time_offset", 0.1);

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  if (pipeline && offline_bag.empty()) {
    image_sub = wrapper->create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS(),
        [pipeline, image_offset](const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        const double stamp = rclcpp::Time(msg->header.stamp).seconds() + image_offset;
        if (msg->encoding == "mono8" || msg->encoding == "bgr8") {
          cv::Mat view(msg->height, msg->width,
                       msg->encoding == "mono8" ? CV_8UC1 : CV_8UC3,
                       const_cast<uint8_t*>(msg->data.data()), msg->step);
          pipeline->submitImage(view, stamp, msg);
        } else {
          auto cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
          if (cv_ptr && !cv_ptr->image.empty()) pipeline->submitImage(cv_ptr->image, stamp, cv_ptr);
        }
      });
    imu_sub = wrapper->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS(),
        [pipeline](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
          pipeline->submitImu({msg->linear_acceleration.x, msg->linear_acceleration.y,
                               msg->linear_acceleration.z},
                              {msg->angular_velocity.x, msg->angular_velocity.y,
                               msg->angular_velocity.z},
                              rclcpp::Time(msg->header.stamp).seconds());
        });
  }

  rclcpp::TimerBase::SharedPtr process_timer;
  if (offline_bag.empty()) {
    process_timer = wrapper->create_wall_timer(
        std::chrono::milliseconds(2), [lio]() { lio->process(); },
        wrapper->getProcessCallbackGroup());
  }
  auto report_timer = wrapper->create_wall_timer(
      std::chrono::seconds(5), [lio]() { lio->report(); },
      wrapper->getReportCallbackGroup());

  if (!offline_bag.empty()) {
    RCLCPP_INFO(wrapper->get_logger(), "[C-bridge] deterministic offline bag: %s",
                offline_bag.c_str());
    rosbag2_cpp::Reader reader;
    reader.open({offline_bag, "sqlite3"}, {"cdr", "cdr"});
    struct BagMessage {
      std::string topic;
      rclcpp::SerializedMessage serialized;
      uint64_t order;
    };
    std::vector<BagMessage> msgs;
    uint64_t order = 0;
    while (reader.has_next()) {
      auto m = reader.read_next();
      if (m->topic_name == image_topic || m->topic_name == imu_topic ||
          m->topic_name == "/livox/lidar") {
        msgs.push_back({m->topic_name, rclcpp::SerializedMessage(*m->serialized_data), order++});
      }
    }
    std::stable_sort(msgs.begin(), msgs.end(), [](const BagMessage& a, const BagMessage& b) {
      return a.order < b.order;
    });
    rclcpp::Serialization<sensor_msgs::msg::Image> image_ser;
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_ser;
#ifdef LIVOX_SUPPORT
    rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> lidar_ser;
#endif
    const int max_images = param<int>(*wrapper, "c.offline_max_images", 0);
    const bool images_enabled = param<bool>(*wrapper, "c.offline_images", true);
    const int skip_begin = param<int>(*wrapper, "c.offline_image_skip_begin", -1);
    const int skip_end = param<int>(*wrapper, "c.offline_image_skip_end", -1);
    std::size_t n_imu = 0, n_img = 0, n_img_seen = 0, n_img_skipped = 0, n_lidar = 0;
    for (auto& m : msgs) {
      if (m.topic == imu_topic) {
        auto imu = std::make_shared<sensor_msgs::msg::Imu>();
        imu_ser.deserialize_message(&m.serialized, imu.get());
        wrapper->offlineFeedImu(imu);
        lio->process();  // retries the pending LiDAR once frame-tail IMU arrives
        if (pipeline) {
          pipeline->submitImu({imu->linear_acceleration.x, imu->linear_acceleration.y,
                               imu->linear_acceleration.z},
                              {imu->angular_velocity.x, imu->angular_velocity.y,
                               imu->angular_velocity.z},
                              rclcpp::Time(imu->header.stamp).seconds());
        }
        ++n_imu;
      } else if (m.topic == "/livox/lidar") {
#ifdef LIVOX_SUPPORT
        auto lidar = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
        lidar_ser.deserialize_message(&m.serialized, lidar.get());
        wrapper->offlineFeedLivoxCustom(lidar);
        lio->process();
        ++n_lidar;
#endif
      } else if (pipeline && m.topic == image_topic) {
        const std::size_t image_index = n_img_seen++;
        const bool in_skip_window =
            skip_begin >= 0 &&
            image_index >= static_cast<std::size_t>(skip_begin) &&
            (skip_end < 0 || image_index < static_cast<std::size_t>(skip_end));
        if (!images_enabled || in_skip_window ||
            (max_images > 0 && static_cast<int>(n_img) >= max_images)) {
          ++n_img_skipped;
          continue;
        }
        sensor_msgs::msg::Image img;
        image_ser.deserialize_message(&m.serialized, &img);
        const double stamp = rclcpp::Time(img.header.stamp).seconds() + image_offset;
        if (img.encoding == "mono8" || img.encoding == "bgr8") {
          cv::Mat view(img.height, img.width, img.encoding == "mono8" ? CV_8UC1 : CV_8UC3,
                       const_cast<uint8_t*>(img.data.data()), img.step);
          pipeline->submitImage(view, stamp);
          pipeline->flush();
        } else {
          auto cv_ptr = cv_bridge::toCvCopy(img, "bgr8");
          if (cv_ptr && !cv_ptr->image.empty()) {
            pipeline->submitImage(cv_ptr->image, stamp, cv_ptr);
            pipeline->flush();
          }
        }
        ++n_img;
      }
    }
    if (pipeline) {
      pipeline->flush();
      pipeline->shutdownAndSave();
    }
    lio->report();
    RCLCPP_INFO(wrapper->get_logger(),
                "[C-bridge] offline feed done imu=%zu lidar=%zu image=%zu "
                "image_seen=%zu image_skipped=%zu snapshots_dropped=%lu",
                n_imu, n_lidar, n_img, n_img_seen, n_img_skipped,
                static_cast<unsigned long>(dropped_snapshots->load()));
    rclcpp::shutdown();
    return 0;
  }

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 6);
  executor.add_node(wrapper);
  executor.spin();
  if (pipeline) {
    pipeline->flush();
    pipeline->shutdownAndSave();
  }
  rclcpp::shutdown();
  return 0;
}
