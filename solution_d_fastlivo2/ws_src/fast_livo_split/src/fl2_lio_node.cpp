#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <atomic>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>

#include <image_transport/image_transport.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/fl2_frame_bridge.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "LIVMapper.h"

namespace {

struct SequenceKeyHash {
  size_t operator()(const std::pair<std::string, uint64_t>& key) const {
    const size_t h1 = std::hash<std::string>{}(key.first);
    const size_t h2 = std::hash<uint64_t>{}(key.second);
    return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
  }
};

class SequenceGate {
 public:
  bool duplicate(const std::string& source, uint64_t sequence) const {
    return sequence != 0 && seen_.count({source, sequence}) != 0;
  }
  void consume(const std::string& source, uint64_t sequence) {
    if (sequence == 0) return;
    const std::pair<std::string, uint64_t> key{source, sequence};
    if (seen_.insert(key).second) order_.push_back(key);
    while (order_.size() > 4096) {
      seen_.erase(order_.front());
      order_.pop_front();
    }
  }
 private:
  std::unordered_set<std::pair<std::string, uint64_t>, SequenceKeyHash> seen_;
  std::deque<std::pair<std::string, uint64_t>> order_;
};

}  // namespace

int main(int argc, char** argv) {
  std::vector<char*> args;
  args.reserve(argc + 3);
  for (int i = 0; i < argc; ++i) args.push_back(argv[i]);
  std::vector<std::string> extra{"-p", "split.vio_update_en:=false"};
  for (auto& s : extra) args.push_back(s.data());
  int extended_argc = static_cast<int>(args.size());
  char** extended_argv = args.data();
  rclcpp::init(extended_argc, extended_argv);
  auto aux = std::make_shared<rclcpp::Node>("fl2_lio_aux");
  image_transport::ImageTransport it(aux);
  rclcpp::NodeOptions options;
  options.parameter_overrides(aux->get_node_options().parameter_overrides());
  LIVMapper mapper(aux, "laserMapping", options);
  mapper.initializeSubscribersAndPublishers(aux, it);

  rclcpp::Node::SharedPtr node = mapper.node;
  const std::string frame_topic = node->declare_parameter<std::string>(
      "split.frame_topic", "/lio/fl2/frame");
  auto pub = node->create_publisher<fast_livo_split_msgs::msg::LioFrame>(
      frame_topic, rclcpp::QoS(5).best_effort());

  const bool inject_visual = node->declare_parameter<bool>(
      "split.fl2_b_inject", node->declare_parameter<bool>("split.inject", false));
  const std::string factor_topic = node->declare_parameter<std::string>(
      "split.factor_topic", "/lio/visual_factor");
  const std::string only_source = node->declare_parameter<std::string>(
      "split.only_source", "");
  const double max_factor_age = node->declare_parameter<double>(
      "split.max_factor_age_s", 0.20);
  const double max_future_s = node->declare_parameter<double>(
      "split.max_future_s", 0.05);
  const int min_observations = node->declare_parameter<int>(
      "split.min_observations", 8);
  const std::string factor_time_mode = node->declare_parameter<std::string>(
      "split.factor_time_mode", "image");
  const double max_pose_gap = node->declare_parameter<double>(
      "split.max_pose_gap_s", 0.25);
  const double factor_info_scale = node->declare_parameter<double>(
      "split.factor_info_scale", 1.0);
  const double max_dx_rot = node->declare_parameter<double>(
      "split.max_dx_rot_rad", 0.0);
  const double max_dx_pos = node->declare_parameter<double>(
      "split.max_dx_pos_m", 0.0);
  if (factor_time_mode != "image" && factor_time_mode != "host") {
    RCLCPP_FATAL(node->get_logger(),
                 "split.factor_time_mode must be image or host, got '%s'",
                 factor_time_mode.c_str());
    rclcpp::shutdown();
    return 2;
  }
  if (!std::isfinite(max_pose_gap) || max_pose_gap <= 0.0 ||
      !std::isfinite(factor_info_scale) || factor_info_scale <= 0.0 ||
      !std::isfinite(max_dx_rot) || max_dx_rot < 0.0 ||
      !std::isfinite(max_dx_pos) || max_dx_pos < 0.0) {
    RCLCPP_FATAL(node->get_logger(),
                 "invalid factor time/information/correction safety parameters");
    rclcpp::shutdown();
    return 2;
  }
  fast_livo_split::PoseHistory image_pose_history(2000);
  const std::string trace_path = node->declare_parameter<std::string>(
      "split.factor_trace_csv", "");
  std::ofstream trace;
  if (!trace_path.empty()) {
    trace.open(trace_path, std::ios::out | std::ios::trunc);
    if (trace) {
      trace << std::setprecision(17)
            << "host_stamp,image_stamp,sequence,source,result,rows,"
               "dr,dp,dt_image_ms,depth_source\n";
    }
  }
  // #region debug-point H2-H3: factor information and relinearization evidence
  const std::string factor_debug_path = node->declare_parameter<std::string>(
      "split.factor_debug_csv", "");
  std::ofstream factor_debug;
  if (!factor_debug_path.empty()) {
    factor_debug.open(factor_debug_path, std::ios::out | std::ios::trunc);
    if (factor_debug) {
      factor_debug << std::setprecision(17)
        << "host_stamp,factor_stamp,sequence,result,reason,time_mode,pose_status,"
           "image_pose_stamp,image_pose_age_ms,obs_in,used,rejected,"
           "outliers,quality,age_ms,image_pose_dp,image_pose_dr_deg,"
           "r_mean_abs_px,r_max_abs_px,H_norm,b_norm,H_host_norm,b_host_norm,"
           "variance_min,variance_median,variance_max,weight_median,"
           "huber_median,obs_weight_median,"
           "info_scale,dx_rot,dx_pos,limited,applied_dr,applied_dp,"
           "P0_r0,P0_r1,P0_r2,P0_p0,P0_p1,P0_p2,"
           "P1_r0,P1_r1,P1_r2,P1_p0,P1_p1,P1_p2\n";
    }
  }
  // #endregion debug-point H2-H3
  std::mutex factor_mutex;
  fast_livo_split_msgs::msg::VisualFactor latest_factor;
  bool has_factor = false;
  uint64_t factors_received = 0, factors_applied = 0, factors_rejected = 0,
           factors_stale = 0, factors_future = 0, factors_duplicate = 0;
  SequenceGate sequence_gate;
  auto factor_sub = node->create_subscription<fast_livo_split_msgs::msg::VisualFactor>(
      factor_topic, rclcpp::QoS(20).best_effort(),
      [&](fast_livo_split_msgs::msg::VisualFactor::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(factor_mutex);
        latest_factor = *msg;
        has_factor = true;
        ++factors_received;
      });
  auto pre_odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/fl2/pre_visual_odom", rclcpp::QoS(20).best_effort());
  auto post_odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/fl2/post_visual_odom", rclcpp::QoS(20).best_effort());
  auto b_odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/fl2/b_odom", rclcpp::QoS(20).best_effort());
  auto image_state_pub = node->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/fl2/image_state_odom", rclcpp::QoS(20).best_effort());
  std::atomic<uint64_t> pose_anchor_duplicate{0}, pose_anchor_reordered{0},
      pose_anchor_host{0};

  const auto remember_pose = [&](double stamp, const Eigen::Isometry3d& T_wi,
                                 bool lio_host) {
    if (lio_host) {
      // A host timestamp normally equals its image-cut time. Replace the
      // pre-LIO propagated anchor with the post-LIO state; a factor arriving
      // one cycle later must linearize around the best available prior.
      if (image_pose_history.upsertUnordered(stamp, T_wi)) {
        ++pose_anchor_host;
        return;
      }
    }
    auto status = fast_livo_split::PoseLookupStatus::kOk;
    if (image_pose_history.add(stamp, T_wi, &status)) return;
    if (status == fast_livo_split::PoseLookupStatus::kDuplicateTimestamp) {
      ++pose_anchor_duplicate;
    } else if (status == fast_livo_split::PoseLookupStatus::kOutOfRange) {
      // Minor timestamp reordering within one scan cycle is expected; larger
      // reordering indicates a clock/state anomaly and is not interpolated.
      const double newest = image_pose_history.newestStamp();
      if (std::isfinite(newest) && stamp < newest && newest - stamp <= 0.25) {
        image_pose_history.upsertUnordered(stamp, T_wi);
        ++pose_anchor_reordered;
      } else {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                             "[fl2-factor] pose anchor reorder too large: "
                             "stamp=%.6f newest=%.6f", stamp, newest);
      }
    }
  };

  const auto publish_odom = [](rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher,
                               const StatesGroup& state, double stamp) {
    if (!publisher) return;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = fast_livo_split::stampSeconds(stamp);
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = "imu";
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = state.rot_end;
    T.translation() = state.pos_end;
    odom.pose.pose = fast_livo_split::toMsg(T);
    publisher->publish(odom);
  };

  std::atomic<uint64_t> sequence{0};
  mapper.vio_update_en = false;
#if defined(FAST_LIVO_HAS_IMAGE_STATE_HOOK)
  mapper.image_state_hook = [&](LIVMapper& m) {
    const double image_stamp = m.LidarMeasures.measures.empty()
                                   ? m.LidarMeasures.last_lio_update_time
                                   : m.LidarMeasures.measures.back().vio_time;
    Eigen::Isometry3d T_image = Eigen::Isometry3d::Identity();
    T_image.linear() = m._state.rot_end;
    T_image.translation() = m._state.pos_end;
    remember_pose(image_stamp, T_image, false);
    publish_odom(image_state_pub, m._state, image_stamp);
  };
#else
  RCLCPP_WARN(node->get_logger(),
              "[fl2-time] installed FL2 headers lack image_state_hook; "
              "image-time history uses LIO host anchors only");
#endif
  mapper.lio_update_hook = [&](LIVMapper& m) {
    const double host_stamp = m.LidarMeasures.last_lio_update_time;
    const double image_stamp = m.LidarMeasures.measures.empty()
                                   ? host_stamp
                                   : m.LidarMeasures.measures.back().lio_time;
    Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
    T_wi.linear() = m._state.rot_end;
    T_wi.translation() = m._state.pos_end;
    // Host states are valid interpolation anchors too, including ONLY_LIO.
    // Duplicate image/host stamps keep the first propagated state; a factor
    // at exactly that stamp is diagnosed separately if it was not LIO-updated.
    remember_pose(host_stamp, T_wi, true);
    // Snapshot the pre-visual state before any deferred pose-6 update.
    auto raw_frame = fast_livo_split::makeFl2LioFrame(m, ++sequence);
    publish_odom(pre_odom_pub, m._state, host_stamp);

    if (inject_visual) {
      fast_livo_split_msgs::msg::VisualFactor factor;
      {
        std::lock_guard<std::mutex> lock(factor_mutex);
        if (has_factor) factor = latest_factor;
      }
      const auto trace_row = [&](const std::string& result, int rows,
                                 double dr, double dp) {
        if (!trace) return;
        trace << host_stamp << ',' << image_stamp << ',' << factor.sequence << ','
              << factor.source << ',' << result << ',' << rows << ',' << dr << ','
              << dp << ',' << (factor.stamp - host_stamp) * 1000.0 << ','
              << factor.depth_source << '\n';
        trace.flush();
      };
      if (factor.sequence != 0 && sequence_gate.duplicate(factor.source, factor.sequence)) {
        ++factors_duplicate;
      } else if (!only_source.empty() && factor.source != only_source) {
        // Not selected for this host; do not consume it for another host.
      } else if (factor.schema_version < 2 ||
                 factor.schema_version > factor.SCHEMA_VERSION) {
        sequence_gate.consume(factor.source, factor.sequence);
        ++factors_rejected;
        trace_row("bad_schema", 0, 0, 0);
      } else if (!std::isfinite(factor.stamp) || factor.stamp > host_stamp + max_future_s) {
        ++factors_future;  // Retry when the host time catches up.
      } else if (!fast_livo_split::factorFresh(factor.stamp, host_stamp, max_factor_age)) {
        sequence_gate.consume(factor.source, factor.sequence);
        ++factors_stale;
        trace_row("stale", 0, 0, 0);
      } else {
        Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
        T_il.linear() = m.extR;
        T_il.translation() = m.extT;
        const bool converted = fast_livo_split::convertFactorBody(factor, "imu", T_il);
        Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
        T_wi.linear() = m._state.rot_end;
        T_wi.translation() = m._state.pos_end;
        fast_livo_split::FactorGateConfig gate;
        gate.max_age_s = max_factor_age;
        gate.min_observations = min_observations;
        // In image mode age is transport latency, not permission to evaluate
        // at the host. The message's original 0.20 s validity is therefore
        // superseded by the explicit D-side latency gate.
        if (factor_time_mode == "image") factor.max_age_s = max_factor_age;
        fast_livo_split::ReprojectionAccumulator acc;
        fast_livo_split::PoseObservation6 pose_obs;
        bool ok = converted;
        std::string reject_reason = converted ? "" : "body_conversion";
        int rows = 0;

        // B's world points/pixels belong to the image-time pose. In image mode
        // linearize at that pose, then transport both information and gradient
        // through the relative-motion Jacobian to the current host state.
        Eigen::Isometry3d T_linear = T_wi;
        Eigen::Matrix<double, 6, 6> host_from_image =
            Eigen::Matrix<double, 6, 6>::Identity();
        int pose_lookup_status = -1;
        double image_pose_stamp = host_stamp;
        if (ok && factor_time_mode == "image") {
          pose_lookup_status = static_cast<int>(image_pose_history.lookup(
              factor.stamp, T_linear, max_pose_gap, &image_pose_stamp));
          if (pose_lookup_status != 0 &&
              factor.stamp <= host_stamp + 1e-6 &&
              host_stamp - factor.stamp <= 1e-3) {
            // A current-cycle factor can arrive before this host's post-LIO
            // anchor has been inserted (the factor callback is asynchronous).
            // Use the current host only for a genuinely matching timestamp.
            T_linear = T_wi;
            image_pose_stamp = host_stamp;
            pose_lookup_status = 0;
          }
          if (pose_lookup_status != 0) {
            ok = false;
            reject_reason = "image_pose_lookup_" + std::to_string(pose_lookup_status);
          } else {
            host_from_image =
                fast_livo_split::imageErrorFromHostPerturbation(T_wi, T_linear);
            if (!host_from_image.allFinite()) {
              ok = false;
              reject_reason = "non_finite_time_jacobian";
            }
          }
        }

        Eigen::Matrix<double, 6, 6> H_host = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b_host = Eigen::Matrix<double, 6, 1>::Zero();
        if (ok && factor.kind == factor.KIND_REPROJECTION_M) {
          // Observation age is measured at the factor's own exposure stamp;
          // host_stamp only decides whether the factor has arrived too late.
          acc = fast_livo_split::accumulateReprojection(
              factor, T_linear, factor.stamp, gate);
          ok = acc.valid;
          if (!ok) reject_reason = acc.reason;
          rows = static_cast<int>(acc.J_rows.size());
          if (ok) {
            H_host = host_from_image.transpose() * acc.H * host_from_image;
            b_host = host_from_image.transpose() * acc.b;
          }
        } else if (ok && factor.kind == factor.KIND_POSE_6D) {
          pose_obs = fast_livo_split::poseObservation(factor, T_linear, factor.stamp);
          ok = pose_obs.valid;
          if (!ok) reject_reason = pose_obs.reason;
          rows = 6;
          if (ok) {
            H_host = host_from_image.transpose() * pose_obs.information *
                     host_from_image;
            b_host = host_from_image.transpose() * pose_obs.information *
                     pose_obs.residual;
          }
        } else if (ok) {
          ok = false;
          reject_reason = "unsupported_factor_kind";
        }

        Eigen::Matrix<double, DIM_STATE, 1> dx =
            Eigen::Matrix<double, DIM_STATE, 1>::Zero();
        Eigen::Matrix<double, DIM_STATE, DIM_STATE> P_post = m._state.cov;
        const Eigen::Matrix<double, 6, 1> P0_diag =
            m._state.cov.diagonal().head<6>();
        if (ok) {
          H_host *= factor_info_scale;
          b_host *= factor_info_scale;
          ok = fast_livo_split::poseInformationUpdate<DIM_STATE>(
              m._state.cov, H_host, b_host, dx, P_post);
          if (!ok) reject_reason = "information_update_failed";
        }
        bool limit_triggered = false;
        if (ok) {
          const double dr = dx.head<3>().norm();
          const double dp = dx.segment<3>(3).norm();
          limit_triggered =
              (max_dx_rot > 0.0 && dr > max_dx_rot) ||
              (max_dx_pos > 0.0 && dp > max_dx_pos);
          if (limit_triggered) {
            ok = false;
            reject_reason = "dx_exceeds_safety_limit";
          }
        }
        // dx_rot/dx_pos report the proposed, pre-limit update. applied_* is
        // measured from the state after the commit below.
        double applied_dr = 0.0;
        double applied_dp = 0.0;
        if (ok) {
          const double dr = dx.head<3>().norm();
          const double dp = dx.segment<3>(3).norm();
          // poseInformationUpdate solves the full 19x19 covariance but only
          // supplies information for slots 0..5. Never feed slots 6..18 into
          // StatesGroup::operator+=: that would alter exposure, velocity,
          // biases and gravity even though no measurement modelled them.
          fast_livo_split::applyFl2PoseOnlyDelta(m._state, dx);
          m._state.cov = P_post;
          const Eigen::Matrix3d R_before = T_wi.linear();
          applied_dr = Eigen::AngleAxisd(
              R_before.transpose() * m._state.rot_end).angle();
          applied_dp = (m._state.pos_end - T_wi.translation()).norm();
          m.state_propagat = m._state;
          // handleLIO normally re-anchors the high-frequency IMU chain after
          // the LIO update. A deferred pose correction must do the same;
          // otherwise the next propagation restores the pre-correction pose.
          if (m.imu_prop_enable) {
            m.latest_ekf_state = m._state;
            m.latest_ekf_time = host_stamp;
            m.state_update_flg = true;
            m.ekf_finish_once = true;
          }
          sequence_gate.consume(factor.source, factor.sequence);
          ++factors_applied;
          trace_row("applied", rows, applied_dr, applied_dp);
          RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                               "[fl2-factor] applied seq=%lu src=%s rows=%d "
                               "dr=%.4f dp=%.4f",
                               static_cast<unsigned long>(factor.sequence),
                               factor.source.c_str(), rows, applied_dr, applied_dp);
        } else {
          sequence_gate.consume(factor.source, factor.sequence);
          ++factors_rejected;
          trace_row("rejected", rows, 0, 0);
          RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 3000,
                               "[fl2-factor] rejected seq=%lu src=%s converted=%d "
                               "reason=%s used=%d rejected=%d",
                               static_cast<unsigned long>(factor.sequence),
                               factor.source.c_str(), converted ? 1 : 0,
                               acc.reason.c_str(), acc.used, acc.rejected);
        }
        // Diagnostic rows include lookup failures and rejected updates. They
        // use the interpolated image T_wi, not factor.pose_wb (which may still
        // carry source-body or snapshot semantics depending on producer).
        if (factor_debug.is_open() && factor.sequence != 0) {
          double r_mean = 0.0, r_max = 0.0;
          if (!acc.r_rows.empty()) {
            Eigen::Map<const Eigen::VectorXd> rr(acc.r_rows.data(), acc.r_rows.size());
            r_mean = rr.cwiseAbs().mean();
            r_max = rr.cwiseAbs().maxCoeff();
          }
          const Eigen::Vector3d dp_image = T_linear.translation() - T_wi.translation();
          const Eigen::Matrix3d dR_image =
              T_wi.linear().transpose() * T_linear.linear();
          const double dr_image_deg =
              Eigen::AngleAxisd(dR_image).angle() * 57.29577951308232;
          factor_debug << host_stamp << ',' << factor.stamp << ',' << factor.sequence
                       << ",\"" << (ok ? "accepted" : "rejected") << "\",\""
                       << (ok ? "" : reject_reason) << "\"," << factor_time_mode
                       << ',' << pose_lookup_status << ',' << image_pose_stamp
                       << ',' << (image_pose_stamp - factor.stamp) * 1000.0
                       << ',' << factor.observations.size() << ',' << acc.used << ','
                       << acc.rejected << ',' << acc.residual_outliers << ','
                       << factor.quality << ',' << (factor.stamp - host_stamp) * 1000.0
                       << ',' << dp_image.norm() << ',' << dr_image_deg
                       << ',' << r_mean << ',' << r_max << ',' << acc.H.norm()
                       << ',' << acc.b.norm() << ',' << H_host.norm()
                       << ',' << b_host.norm()
                       << ',' << acc.variance_min << ',' << acc.variance_median
                       << ',' << acc.variance_max << ',' << acc.weight_median
                       << ',' << acc.huber_median << ',' << acc.obs_weight_median
                       << ',' << factor_info_scale
                       << ',' << dx.head<3>().norm() << ',' << dx.segment<3>(3).norm()
                       << ',' << (limit_triggered ? 1 : 0) << ',' << applied_dr
                       << ',' << applied_dp;
          // P0 is the pre-update prior even after m._state.cov was committed.
          for (int i = 0; i < 6; ++i) factor_debug << ',' << P0_diag(i);
          for (int i = 0; i < 6; ++i) factor_debug << ',' << m._state.cov(i, i);
          factor_debug << '\n' << std::flush;
        }
      }
    }

    // Keep raw_frame's map/world-point semantics unchanged: its points and
    // per-point covariances were produced by the LIO update. Post-correction
    // coloring is supplied separately through split.cam_pose_topic.
    pub->publish(raw_frame);
    publish_odom(post_odom_pub, m._state, host_stamp);
    publish_odom(b_odom_pub, m._state, host_stamp);
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "[split-lio] frame=%lu points=%zu map_mode=%u "
                         "factor recv=%lu applied=%lu rejected=%lu stale=%lu "
                         "future=%lu dup=%lu",
                         static_cast<unsigned long>(raw_frame.sequence),
                         raw_frame.points.size(), raw_frame.map_mode,
                         static_cast<unsigned long>(factors_received),
                         static_cast<unsigned long>(factors_applied),
                         static_cast<unsigned long>(factors_rejected),
                         static_cast<unsigned long>(factors_stale),
                         static_cast<unsigned long>(factors_future),
                         static_cast<unsigned long>(factors_duplicate));
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "[fl2-time] anchors=%zu host=%lu duplicate=%lu reordered=%lu",
                         image_pose_history.size(),
                         static_cast<unsigned long>(pose_anchor_host),
                         static_cast<unsigned long>(pose_anchor_duplicate),
                         static_cast<unsigned long>(pose_anchor_reordered));
  };

  RCLCPP_INFO(node->get_logger(),
              "[split-lio] VIO photometric update disabled; publishing %s; "
              "visual injection=%d source=%s update_level=post-update-pose6",
              frame_topic.c_str(), inject_visual ? 1 : 0, only_source.c_str());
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
  std::fprintf(stderr, "fast_livo_split was built without FAST-LIVO2 support\n");
  return 2;
}

#endif
