#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <numeric>
#include <deque>
#include <fstream>
#include <future>
#include <iomanip>
#include <stdexcept>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <image_transport/image_transport.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vikit/camera_loader.h>

#include "fast_livo_split/diagnostic_point_recorder.hpp"
#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/fl2_frame_bridge.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/state_stage_recorder.hpp"
#include "fast_livo_split/vio_parity_codec.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "LIVMapper.h"

using fast_livo_split::decodeCovariance;
using fast_livo_split::decodeState;
using fast_livo_split::encodeCovariance;
using fast_livo_split::encodePv;
using fast_livo_split::encodeState;
using fast_livo_split::encodeVoxelMap;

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
  std::vector<std::string> extra{"-p", "split.vio_update_en:=false",
                                 "-p", "split.parity_vio_client:=true"};
  for (auto& s : extra) args.push_back(s.data());
  int extended_argc = static_cast<int>(args.size());
  char** extended_argv = args.data();
  rclcpp::init(extended_argc, extended_argv);
  auto aux = std::make_shared<rclcpp::Node>("fl2_lio_aux");
  image_transport::ImageTransport it(aux);
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args"});
  options.parameter_overrides(aux->get_node_options().parameter_overrides());
  LIVMapper mapper(aux, "laserMapping", options);
  mapper.initializeSubscribersAndPublishers(aux, it);

  rclcpp::Node::SharedPtr node = mapper.node;
  const std::string frame_topic = node->declare_parameter<std::string>(
      "split.frame_topic", "/lio/fl2/frame");
  const bool publish_lio_frame = node->declare_parameter<bool>(
      "split.publish_lio_frame", true);
  auto pub = node->create_publisher<fast_livo_split_msgs::msg::LioFrame>(
      frame_topic, rclcpp::QoS(5).best_effort());
  const std::string vio_frame_topic = node->declare_parameter<std::string>(
      "split.vio_frame_topic", "");
  const std::string point_record_dir = node->declare_parameter<std::string>(
      "split.point_record_dir", "");
  std::unique_ptr<fast_livo_split::DiagnosticPointRecorder> point_recorder;
  if (!point_record_dir.empty()) {
    point_recorder = std::make_unique<fast_livo_split::DiagnosticPointRecorder>(
        fast_livo_split::DiagnosticPointRecorder::Options{
            point_record_dir,
            static_cast<int>(node->declare_parameter<int64_t>(
                "split.point_record_stride", 2)),
            static_cast<size_t>(std::max<int64_t>(1, node->declare_parameter<int64_t>(
                "split.point_record_queue", 8)))});
    RCLCPP_INFO(node->get_logger(),
                "[split-point-record] C++ async XYZ/body_cloud -> %s stride=%ld",
                point_record_dir.c_str(),
                node->get_parameter("split.point_record_stride").as_int());
  }
  rclcpp::Publisher<fast_livo_split_msgs::msg::LioFrame>::SharedPtr vio_pub;
  if (!vio_frame_topic.empty()) {
    vio_pub = node->create_publisher<fast_livo_split_msgs::msg::LioFrame>(
        vio_frame_topic, rclcpp::QoS(5).best_effort());
  }

  const bool inject_visual = node->declare_parameter<bool>(
      "split.fl2_b_inject", node->declare_parameter<bool>("split.inject", false));
  const bool evaluate_only = node->declare_parameter<bool>(
      "split.evaluate_only", false);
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
  const int factor_queue_depth = node->declare_parameter<int>(
      "split.factor_queue_depth", 1);
  const std::string factor_time_mode = node->declare_parameter<std::string>(
      "split.factor_time_mode", "image");
  const double max_pose_gap = node->declare_parameter<double>(
      "split.max_pose_gap_s", 0.25);
  const bool use_source_image_pose = node->declare_parameter<bool>(
      "split.use_source_image_pose", false);
  const double factor_info_scale = node->declare_parameter<double>(
      "split.factor_info_scale", 1.0);
  const double max_dx_rot = node->declare_parameter<double>(
      "split.max_dx_rot_rad", 0.0);
  const double max_dx_pos = node->declare_parameter<double>(
      "split.max_dx_pos_m", 0.0);
  const bool reuse_b_huber = node->declare_parameter<bool>(
      "split.b_reuse_source_huber", false);
  const bool recompute_b_huber = node->declare_parameter<bool>(
      "split.b_recompute_huber", false);
  const double b_huber_delta_px = node->declare_parameter<double>(
      "split.b_huber_delta_px", 1.0);
  const bool b_age_inflation = node->declare_parameter<bool>(
      "split.b_anchor_age_inflation", false);
  const double b_age_scale_s = node->declare_parameter<double>(
      "split.b_anchor_age_scale_s", 20.0);
  const double b_map_outlier_excess = node->declare_parameter<double>(
      "split.b_map_outlier_min_excess_px", 0.0);
  const double b_info_ratio = node->declare_parameter<double>(
      "split.b_info_ratio", 0.0);
  const double b_prior_inflation = node->declare_parameter<double>(
      "split.b_prior_cov_inflation", 1.0);
  const double b_rot_floor = node->declare_parameter<double>(
      "split.b_rot_sigma_floor_rad", 0.005);
  const double b_pos_floor = node->declare_parameter<double>(
      "split.b_pos_sigma_floor_m", 0.01);
  const int b_iterations = node->declare_parameter<int>(
      "split.b_iterations", 1);
  const bool full_state_update = node->declare_parameter<bool>(
      "split.full_state_cross_coupling", false);
  const bool subscribe_imu_prop = node->declare_parameter<bool>(
      "split.subscribe_imu_propagate", false);
  const std::string imu_prop_topic = node->declare_parameter<std::string>(
      "split.imu_prop_topic", "/LIVO2/imu_propagate");
  if (factor_time_mode != "image" && factor_time_mode != "host") {
    RCLCPP_FATAL(node->get_logger(),
                 "split.factor_time_mode must be image or host, got '%s'",
                 factor_time_mode.c_str());
    rclcpp::shutdown();
    return 2;
  }
  if (!std::isfinite(max_pose_gap) || max_pose_gap <= 0.0 ||
      !std::isfinite(factor_info_scale) || factor_info_scale <= 0.0 ||
      !std::isfinite(b_prior_inflation) || b_prior_inflation < 1.0 ||
      !std::isfinite(max_dx_rot) || max_dx_rot < 0.0 ||
      !std::isfinite(max_dx_pos) || max_dx_pos < 0.0 ||
      b_iterations < 1 || b_iterations > 5 ||
      factor_queue_depth < 1 || factor_queue_depth > 16 ||
      b_map_outlier_excess < 0.0) {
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
  const auto camera_dimension = [&](const char* name) {
    if (node->has_parameter(name)) return node->get_parameter(name).as_int();
    return node->declare_parameter<int>(name, 0);
  };
  const int diag_image_width = camera_dimension("cam_width");
  const int diag_image_height = camera_dimension("cam_height");
  std::ofstream factor_debug;
  if (!factor_debug_path.empty()) {
    factor_debug.open(factor_debug_path, std::ios::out | std::ios::trunc);
    if (factor_debug) {
      factor_debug << std::setprecision(17)
        << "host_stamp,factor_stamp,sequence,result,reason,time_mode,pose_status,"
           "image_pose_stamp,image_pose_age_ms,pose_source,"
           "T_image_from_host_00,T_image_from_host_01,T_image_from_host_02,T_image_from_host_03,"
           "T_image_from_host_10,T_image_from_host_11,T_image_from_host_12,T_image_from_host_13,"
           "T_image_from_host_20,T_image_from_host_21,T_image_from_host_22,T_image_from_host_23,"
           "T_image_from_host_30,T_image_from_host_31,T_image_from_host_32,T_image_from_host_33,"
           "obs_in,used,rejected,first_used,first_rejected,first_r_mean_abs_px,"
           "outliers,quality,age_ms,image_pose_dp,image_pose_dr_deg,"
           "r_mean_abs_px,r_max_abs_px,H_norm,b_norm,H_host_norm,b_host_norm,"
           "variance_min,variance_median,variance_max,weight_median,"
           "huber_median,obs_weight_median,"
           "info_scale,native_info_scale,dx_rot,dx_pos,limited,applied_dr,applied_dp,"
           "iterations,dx_vel,dx_bg,dx_ba,dx_gravity,"
           "r_after_mean_px,r_after_max_px,r_same_before_mean_px,r_same_after_mean_px,"
           "P0_r0,P0_r1,P0_r2,P0_p0,P0_p1,P0_p2,"
           "P1_r0,P1_r1,P1_r2,P1_p0,P1_p1,P1_p2,"
           "first_b_dot_dx,first_dx_H_dx,first_delta_dr,first_delta_dp,"
           "first_actual_dr,first_actual_dp,"
           "r_same_before_sse_px2,r_same_after_sse_px2,"
           "acc_available,acc_status,recv_wall_ns,huber_source,"
           "H_host_eig_min,H_host_eig_max,info_cap_hit,"
           "diag_schema,diag_image_width,diag_image_height,"
           "H6_colmajor,b6,P6_solve_colmajor,H_eig6,P_eig6,ls_dx6,kalman_dx6,"
           "ls_rank,grid4x4_projected_in_bounds\n";
    }
  }
  // #endregion debug-point H2-H3
  const int observation_dump_limit = node->declare_parameter<int>(
      "split.observation_dump_frames", 0);
  const std::string observation_dump_path = node->declare_parameter<std::string>(
      "split.observation_dump_csv", "");
  std::ofstream observation_dump;
  uint64_t observation_dump_count = 0;
  if (observation_dump_limit > 0 && !observation_dump_path.empty()) {
    observation_dump.open(observation_dump_path, std::ios::out | std::ios::trunc);
    if (observation_dump) {
      observation_dump << std::setprecision(17)
        << "host_stamp,factor_stamp,sequence,source,quality,fx,fy,cx,cy,"
           "T_wi_image_colmajor,T_bc_colmajor,T_image_from_host_colmajor,"
           "point_id,obs_stamp,u,v,variance,obs_weight,valid,"
           "point_w_x,point_w_y,point_w_z,depth,depth_valid\n";
    }
  }
  const std::string reproj_probe_path = node->declare_parameter<std::string>(
      "split.reproj_probe_csv", "");
  std::ofstream reproj_probe;
  if (!reproj_probe_path.empty()) {
    reproj_probe.open(reproj_probe_path, std::ios::out | std::ios::trunc);
    if (reproj_probe) {
      reproj_probe << std::setprecision(17)
        << "host_stamp,factor_stamp,sequence,iteration,observation_index,"
           "pred_u,pred_v,obs_u,obs_v,p_c_x,p_c_y,p_c_z\n";
    }
  }
  std::mutex factor_mutex;
  fast_livo_split_msgs::msg::VisualFactor latest_factor;
  std::deque<fast_livo_split_msgs::msg::VisualFactor> factor_fifo;
  bool has_factor = false;
  uint64_t factors_received = 0, factors_applied = 0, factors_rejected = 0,
           factors_stale = 0, factors_future = 0, factors_duplicate = 0;
  SequenceGate sequence_gate;
  std::unordered_map<uint64_t, int64_t> factor_recv_wall_ns;
  auto factor_sub = node->create_subscription<fast_livo_split_msgs::msg::VisualFactor>(
      factor_topic, rclcpp::QoS(20).best_effort(),
      [&](fast_livo_split_msgs::msg::VisualFactor::ConstSharedPtr msg) {
        const int64_t recv_wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> lock(factor_mutex);
        if (msg->sequence != 0) factor_recv_wall_ns[msg->sequence] = recv_wall_ns;
        latest_factor = *msg;
        has_factor = true;
        if (factor_queue_depth > 1) {
          factor_fifo.push_back(*msg);
          while (static_cast<int>(factor_fifo.size()) > factor_queue_depth) {
            factor_fifo.pop_front();
          }
        }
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

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr imu_prop_sub;
  if (subscribe_imu_prop) {
    imu_prop_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        imu_prop_topic, rclcpp::QoS(1000).best_effort(),
        [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          const auto& p = msg->pose.pose.position;
          const auto& q = msg->pose.pose.orientation;
          Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
          T.translation() = Eigen::Vector3d(p.x, p.y, p.z);
          T.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
          if (!T.matrix().allFinite()) return;
          const double stamp = fast_livo_split::secondsFromStamp(msg->header.stamp);
          // High-rate propagated samples support interpolation across LIO
          // processing stalls. They never overwrite the EKF mean here.
          remember_pose(stamp, T, false);
        });
    RCLCPP_INFO(node->get_logger(),
                "[fl2-time] subscribing high-rate IMU propagation: %s",
                imu_prop_topic.c_str());
  }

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
  const std::string state_stage_path = node->declare_parameter<std::string>(
      "split.state_stage_csv", "");
  fast_livo_split::StateStageRecorder state_stages(65536);
  uint64_t state_version = 0;
  const auto record_state_stage = [&](const char* stage, double event_time,
                                       const StatesGroup& state,
                                       uint64_t scan_sequence,
                                       const char* scan_mode = "",
                                       int extra_a = 0, int extra_b = 0,
                                       double extra = 0.0) {
    if (state_stage_path.empty()) return;
    fast_livo_split::StateStageSample s;
    s.wall_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    s.event_time = event_time;
    s.sequence = sequence.load();
    s.stage = stage;
    s.scan_mode = scan_mode;
    const Eigen::Quaterniond q(state.rot_end);
    const auto copy3 = [](const Eigen::Vector3d& value, auto& dst) {
      for (int i = 0; i < 3; ++i) dst[i] = value[i];
    };
    copy3(state.pos_end, s.p);
    s.q = {q.x(), q.y(), q.z(), q.w()};
    copy3(state.vel_end, s.v);
    copy3(state.bias_g, s.bg);
    copy3(state.bias_a, s.ba);
    copy3(state.gravity, s.g);
    for (int i = 0; i < 6; ++i) s.P_diag[i] = state.cov(i, i);
    s.scan_sequence = scan_sequence;
    s.state_version = state_version;
    s.extra_a = extra_a;
    s.extra_b = extra_b;
    s.extra = extra;
    const bool state_finite = state.pos_end.allFinite() &&
                              state.rot_end.allFinite() &&
                              state.vel_end.allFinite() &&
                              state.bias_g.allFinite() &&
                              state.bias_a.allFinite() &&
                              state.gravity.allFinite() &&
                              state.cov.allFinite();
    const double q_norm2 = q.squaredNorm();
    const bool q_normalized = std::isfinite(q_norm2) &&
                              std::abs(q_norm2 - 1.0) < 1e-6;
    // bit0: all state/covariance entries finite; bit1: rotation quaternion valid.
    s.valid = (state_finite ? 1 : 0) | (q_normalized ? 2 : 0);
    state_stages.record(std::move(s));
  };
  const bool native_parity =
      node->get_parameter("split.native_parity").as_bool();
  if (!native_parity) mapper.vio_update_en = false;
  const bool parity_native_output = node->declare_parameter<bool>(
      "split.parity_native_output", false);
  if (parity_native_output) {
    if (mapper.visual_map_window_sec > 0.0 || mapper.pcd_save_interval > 0 ||
        (mapper.pcd_save_en && mapper.pcd_save_type != 0)) {
      throw std::runtime_error(
          "split.parity_native_output supports only world-frame end-of-run "
          "PCD (pcd_save_type=0, pcd_save_interval<=0) and "
          "visual_map_window_sec == 0; periodic visual-map pruning would "
          "execute on the wrong side");
    }
    if (!mapper.vio_manager->cam &&
        !vk::camera_loader::loadFromRosNs(node, "parameter_blackboard",
                                          mapper.vio_manager->cam)) {
      throw std::runtime_error("parity native output needs the camera model");
    }
    // Only camera geometry is needed on this side. The photometric grids and
    // visual map remain exclusively in the VIO process.
    mapper.parity_vio_client_ = false;
    mapper.vio_manager->initializeVIO();
    mapper.parity_vio_client_ = true;
  }
#if defined(FAST_LIVO_HAS_IMAGE_STATE_HOOK)
  mapper.image_state_hook = [&](LIVMapper& m) {
    const double image_stamp = m.LidarMeasures.measures.empty()
                                   ? m.LidarMeasures.last_lio_update_time
                                   : m.LidarMeasures.measures.back().vio_time;
    Eigen::Isometry3d T_image = Eigen::Isometry3d::Identity();
    T_image.linear() = m._state.rot_end;
    T_image.translation() = m._state.pos_end;
    remember_pose(image_stamp, T_image, false);
    record_state_stage("image_propagated", image_stamp, m._state,
                       sequence.load(), "image_cut");
    publish_odom(image_state_pub, m._state, image_stamp);
  };
#else
  RCLCPP_WARN(node->get_logger(),
              "[fl2-time] installed FL2 headers lack image_state_hook; "
              "image-time history uses LIO host anchors only");
#endif
  rclcpp::Client<fast_livo_split_msgs::srv::ProcessVioFrame>::SharedPtr parity_client;
  uint64_t parity_vio_sequence = 0;
  const double parity_rpc_timeout_s = node->declare_parameter<double>(
      "split.parity_rpc_timeout_s", 600.0);
  if (native_parity) {
    if (!(parity_rpc_timeout_s > 0.0) || !std::isfinite(parity_rpc_timeout_s)) {
      throw std::runtime_error("split.parity_rpc_timeout_s must be finite and positive");
    }
    using ParitySrv = fast_livo_split_msgs::srv::ProcessVioFrame;
    parity_client = aux->create_client<ParitySrv>("/lio/fl2/process_vio_frame");
    RCLCPP_INFO(node->get_logger(), "[vio-parity] waiting for VIO service");
    if (!parity_client->wait_for_service(std::chrono::seconds(60))) {
      throw std::runtime_error("VIO parity service unavailable");
    }
    mapper.vio_process_hook = [&](LIVMapper &m) {
      auto req = std::make_shared<ParitySrv::Request>();
      req->schema_version = ParitySrv::Request::SCHEMA_VERSION;
      req->sequence = ++parity_vio_sequence;
      const auto &measure = m.LidarMeasures.measures.back();
      req->image_time = m.LidarMeasures.last_lio_update_time - m._first_lidar_time;
      req->img_time_offset = m.img_time_offset;
      encodeState(m._state, req->state);
      encodeState(m.state_propagat, req->state_propagat);
      encodeCovariance(m._state, req->covariance);
      encodeCovariance(m.state_propagat, req->covariance_propagat);
      encodePv(m._pv_list, *req);
      encodeVoxelMap(m.voxelmap_manager->voxel_map_, *req);
      req->rs_enable = m.vio_manager->rs_enable;
      req->plot_flag = m.vio_manager->plot_flag;
      req->restore_native_output = parity_native_output;
      for (int i = 0; i < 3; ++i) {
        req->rs_omega_b[i] = m.vio_manager->rs_omega_b[i];
        req->rs_accel_w[i] = m.vio_manager->rs_accel_w[i];
      }
      cv_bridge::CvImage image_msg;
      image_msg.encoding = sensor_msgs::image_encodings::BGR8;
      image_msg.image = measure.img;
      image_msg.toImageMsg(req->image);
      auto future = parity_client->async_send_request(req);
      const auto status = future.wait_for(
          std::chrono::duration<double>(parity_rpc_timeout_s));
      if (status != std::future_status::ready) {
        // A timed-out request may still be executing and consumes one server
        // sequence. Retrying or sending the next frame would be mislabeled as
        // a duplicate/reordering fault; stop this run instead.
        throw std::runtime_error("VIO parity RPC timeout sequence=" +
                                 std::to_string(req->sequence) +
                                 "; parity channel is not resumable");
      }
      auto res = future.get();
      const std::string rpc_error = res ? res->error : "null response";
      if (!res || !res->ok || res->sequence != req->sequence ||
          res->state.size() != 25 || res->state_propagat.size() != 25 ||
          res->covariance.size() != 361 ||
          res->covariance_propagat.size() != 361 ||
          !std::isfinite(res->td_step_pending) ||
          !std::isfinite(res->td_last_grad_sum) ||
          !std::isfinite(res->td_last_jac_sq_sum) ||
          (res->has_camera_pose &&
           !fast_livo_split::allFiniteValues(res->camera_t_f_w))) {
        throw std::runtime_error("VIO parity RPC invalid response sequence=" +
                                 std::to_string(req->sequence) + ": " + rpc_error);
      }
      std::string error;
      if (!decodeState(res->state, m._state, error) ||
          !decodeCovariance(res->covariance, m._state, error) ||
          !decodeState(res->state_propagat, m.state_propagat, error) ||
          !decodeCovariance(res->covariance_propagat, m.state_propagat, error)) {
        throw std::runtime_error("VIO parity response decode: " + error);
      }
      m.vio_manager->td_step_pending = res->td_step_pending;
      m.vio_manager->td_last_grad_sum = res->td_last_grad_sum;
      m.vio_manager->td_last_jac_sq_sum = res->td_last_jac_sq_sum;
      m.vio_manager->parity_visual_digest = res->visual_map_digest;
      if (parity_native_output) {
        if (!res->has_camera_pose || res->output_image.data.empty() ||
            res->output_color_image.data.empty()) {
          throw std::runtime_error("VIO parity response lacks native output");
        }
        cv_bridge::CvImageConstPtr tracked = cv_bridge::toCvCopy(
            res->output_image, sensor_msgs::image_encodings::BGR8);
        cv_bridge::CvImageConstPtr color = cv_bridge::toCvCopy(
            res->output_color_image, sensor_msgs::image_encodings::BGR8);
        m.vio_manager->img_cp = tracked->image;
        m.vio_manager->img_rgb = color->image;
        cv::Mat gray;
        cv::cvtColor(tracked->image, gray, cv::COLOR_BGR2GRAY);
        m.vio_manager->new_frame_.reset(new Frame(m.vio_manager->cam, gray));
        m.vio_manager->new_frame_->id_ = static_cast<int>(res->camera_id);
        Eigen::Matrix4d T;
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) T(r, c) = res->camera_t_f_w[r * 4 + c];
        m.vio_manager->new_frame_->T_f_w_ = SE3(Eigen::Quaterniond(
            T.block<3, 3>(0, 0)).normalized().toRotationMatrix(),
            T.block<3, 1>(0, 3));
        // Native handleVIO performs these after processFrame. Keep the same
        // call order for PCD accumulation and its frame-count-based pruning.
        m.publish_frame_world(m.pubLaserCloudFullRes, m.vio_manager);
        m.publish_img_rgb(m.pubImage, m.vio_manager);
      }
      RCLCPP_INFO(node->get_logger(),
                  "[vio-parity] sequence=%lu ok points=%d visual_map=%lu",
                  static_cast<unsigned long>(res->sequence), res->total_points,
                  static_cast<unsigned long>(res->visual_point_count));
    };
  }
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
    fast_livo_split_msgs::msg::LioFrame raw_frame =
        fast_livo_split::makeFl2LioFrame(m, ++sequence);
    publish_odom(pre_odom_pub, m._state, host_stamp);
    // lio_update_hook runs after the native LIO update and before any deferred
    // visual factor. This is therefore the true pre-visual LIO posterior.
    ++state_version;
    record_state_stage("lio_posterior", host_stamp, m._state,
                       raw_frame.sequence, raw_frame.pose_time_source.c_str(),
                       static_cast<int>(raw_frame.points.size()), 0,
                       raw_frame.image_cut_time);

    if (inject_visual || evaluate_only) {
      fast_livo_split_msgs::msg::VisualFactor factor;
      {
        std::lock_guard<std::mutex> lock(factor_mutex);
        if (factor_queue_depth > 1 && !factor_fifo.empty()) {
          // One queued image per LIO host cycle. Future factors remain at the
          // front for a later cycle; non-selected sources are not consumed.
          std::deque<fast_livo_split_msgs::msg::VisualFactor> retained;
          while (!factor_fifo.empty()) {
            auto candidate = factor_fifo.front();
            factor_fifo.pop_front();
            if (!only_source.empty() && candidate.source != only_source) {
              retained.push_back(std::move(candidate));
              continue;
            }
            if (candidate.sequence != 0 &&
                sequence_gate.duplicate(candidate.source, candidate.sequence)) {
              continue;
            }
            if (!std::isfinite(candidate.stamp) ||
                candidate.stamp > host_stamp + max_future_s) {
              retained.push_front(std::move(candidate));
              break;
            }
            factor = std::move(candidate);
            break;
          }
          while (!factor_fifo.empty()) {
            retained.push_back(std::move(factor_fifo.front()));
            factor_fifo.pop_front();
          }
          factor_fifo.swap(retained);
          if (factor.sequence == 0 && has_factor) factor = latest_factor;
        } else if (has_factor) {
          factor = latest_factor;
        }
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
        const StatesGroup state_prior = m._state;
        record_state_stage("visual_enter", host_stamp, state_prior,
                           raw_frame.sequence, factor.source.c_str(),
                           static_cast<int>(factor.sequence), 0,
                           factor.stamp);
        Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
        T_wi.linear() = state_prior.rot_end;
        T_wi.translation() = state_prior.pos_end;
        fast_livo_split::FactorGateConfig gate;
        gate.max_age_s = max_factor_age;
        gate.min_observations = min_observations;
        gate.reuse_source_huber = reuse_b_huber && factor.source == "b-world-points";
        gate.recompute_huber = recompute_b_huber && factor.source == "b-world-points";
        gate.huber_delta_px = b_huber_delta_px;
        gate.anchor_age_inflation = b_age_inflation && factor.source == "b-world-points";
        gate.anchor_age_scale_s = b_age_scale_s;
        gate.relative_outlier_min_excess_px = b_map_outlier_excess;
        gate.relative_outlier_mad_scale = 6.0;
        // In image mode age is transport latency, not permission to evaluate
        // at the host. The message's original 0.20 s validity is therefore
        // superseded by the explicit D-side latency gate.
        if (factor_time_mode == "image") factor.max_age_s = max_factor_age;
        fast_livo_split::ReprojectionAccumulator acc;
        fast_livo_split::ReprojectionAccumulator acc_last_valid;
        fast_livo_split::PoseObservation6 pose_obs;
        bool ok = converted;
        std::string reject_reason = converted ? "" : "body_conversion";
        int rows = 0;

        // B's world points/pixels belong to the image-time pose. In image mode
        // first look up that pose, then preserve the measured relative motion
        // while the host state is relinearized during iteration.
        Eigen::Isometry3d T_image_initial = T_wi;
        Eigen::Isometry3d T_image_from_host = Eigen::Isometry3d::Identity();
        int pose_lookup_status = -1;
        int pose_source = 0;  // 1 history, 2 exact/current fallback, 3 current
        double image_pose_stamp = host_stamp;
        if (ok && factor_time_mode == "image" &&
            ((use_source_image_pose && factor.source == "a-world-points") ||
             factor.source == "c-host-rays")) {
          // A: controlled source-pose experiment.
          // C: exporter interpolates the same post-LIO history used to build
          // host world points. Do not mix in pre-LIO propagated image anchors,
          // whose correction-time semantics can differ by several degrees.
          T_image_initial = fast_livo_split::fromMsg(factor.pose_wb);
          image_pose_stamp = factor.stamp;
          pose_lookup_status = 0;
          pose_source = factor.source == "c-host-rays" ? 5 : 4;
          T_image_from_host = T_wi.inverse() * T_image_initial;
        } else if (ok && factor_time_mode == "image") {
          pose_lookup_status = static_cast<int>(image_pose_history.lookup(
              factor.stamp, T_image_initial, max_pose_gap, &image_pose_stamp));
          if (pose_lookup_status != 0 &&
              factor.stamp <= host_stamp + 1e-6 &&
              host_stamp - factor.stamp <= 1e-3) {
            // A current-cycle factor can arrive before this host's post-LIO
            // anchor has been inserted (the factor callback is asynchronous).
            T_image_initial = T_wi;
            image_pose_stamp = host_stamp;
            pose_lookup_status = 0;
            pose_source = 3;
          } else if (pose_lookup_status == 0) {
            pose_source = 1;
          }
          if (pose_lookup_status != 0) {
            ok = false;
            reject_reason = "image_pose_lookup_" + std::to_string(pose_lookup_status);
          } else {
            T_image_from_host = T_wi.inverse() * T_image_initial;
            if (std::getenv("VC_C_METRIC_TRACE") != nullptr &&
                factor.source == "c-host-rays") {
              const double dr =
                  Eigen::AngleAxisd(T_image_from_host.linear()).angle() *
                  180.0 / M_PI;
              std::fprintf(
                  stderr,
                  "[d-image-pose] factor=%.9f host=%.9f anchor=%.9f "
                  "source=%d dr=%.5f dp=%.5f host_t=(%.4f,%.4f,%.4f) "
                  "image_t=(%.4f,%.4f,%.4f)\n",
                  factor.stamp, host_stamp, image_pose_stamp, pose_source, dr,
                  T_image_from_host.translation().norm(),
                  T_wi.translation().x(), T_wi.translation().y(),
                  T_wi.translation().z(), T_image_initial.translation().x(),
                  T_image_initial.translation().y(),
                  T_image_initial.translation().z());
            }
          }
        }

        const Eigen::Matrix<double, 6, 1> P0_diag =
            state_prior.cov.diagonal().head<6>();
        Eigen::Matrix<double, DIM_STATE, DIM_STATE> P_post = state_prior.cov;
        Eigen::Matrix<double, DIM_STATE, 1> dx =
            Eigen::Matrix<double, DIM_STATE, 1>::Zero();
        double native_info_scale = 1.0;
        int completed_iterations = 0;
        double first_r_mean = 0.0;
        double first_b_dot_dx = 0.0, first_dx_H_dx = 0.0;
        double first_delta_dr = 0.0, first_delta_dp = 0.0;
        double first_actual_dr = 0.0, first_actual_dp = 0.0;
        Eigen::Matrix<double, 6, 6> first_H_host =
            Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> first_b_host =
            Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 6> first_P0_pose =
            Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> first_ls_dx =
            Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 1> first_kalman_dx =
            Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 1> first_H_eigenvalues =
            Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 1> first_P_eigenvalues =
            Eigen::Matrix<double, 6, 1>::Zero();
        int first_used = 0, first_rejected = 0;
        int first_ls_rank = -1;
        bool first_update_diag = false;
        std::array<int, 16> first_grid_counts{};
        StatesGroup state_linear = state_prior;
        Eigen::Matrix<double, 6, 6> H_host = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b_host = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Isometry3d T_linear = T_wi;
        Eigen::Isometry3d T_acc_linear = T_wi;

        for (int iteration = 0; ok && iteration < b_iterations; ++iteration) {
          Eigen::Isometry3d T_host_linear = Eigen::Isometry3d::Identity();
          T_host_linear.linear() = state_linear.rot_end;
          T_host_linear.translation() = state_linear.pos_end;
          T_linear = T_host_linear;
          if (factor_time_mode == "image") {
            T_linear = T_host_linear * T_image_from_host;
          }
          const Eigen::Matrix<double, 6, 6> host_from_image =
              fast_livo_split::imageErrorFromHostPerturbation(
                  T_host_linear, T_linear);
          if (!host_from_image.allFinite()) {
            ok = false;
            reject_reason = "non_finite_time_jacobian";
            break;
          }

          bool observation_ok = false;
          if (factor.kind == factor.KIND_REPROJECTION_M) {
            if (iteration == 0 && factor_debug.is_open()) {
            for (size_t oi = 0; oi < factor.observations.size(); ++oi) {
              const auto& obs = factor.observations[oi];
              if (!obs.valid) continue;
              const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y,
                                        obs.point_w.z);
              const auto projected = fast_livo_split::reproject(
                  p_w, Eigen::Vector2d(obs.u, obs.v),
                  fast_livo_split::ReprojectionModel{
                      T_linear, fast_livo_split::fromMsg(factor.pose_bc),
                      factor.fx, factor.fy, factor.cx, factor.cy});
              if (!projected.valid) continue;
              const double u = projected.uv.x();
              const double v = projected.uv.y();
              if (diag_image_width <= 0 || diag_image_height <= 0 ||
                  u < 0.0 || v < 0.0 || u >= diag_image_width ||
                  v >= diag_image_height) {
                continue;
              }
              const int col = std::min(3, static_cast<int>(
                  4.0 * u / diag_image_width));
              const int row = std::min(3, static_cast<int>(
                  4.0 * v / diag_image_height));
              ++first_grid_counts[row * 4 + col];
            }
          }
          if (iteration == 0 && reproj_probe.is_open()) {
              // Probe before gating so all-outlier/behind-camera factors are
              // observable too. These are raw first-iteration projections.
              const fast_livo_split::ReprojectionModel probe_model{
                  T_linear, fast_livo_split::fromMsg(factor.pose_bc),
                  factor.fx, factor.fy, factor.cx, factor.cy};
              int probes = 0;
              for (size_t oi = 0; oi < factor.observations.size() && probes < 8; ++oi) {
                const auto& obs = factor.observations[oi];
                if (!obs.valid) continue;
                const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
                const Eigen::Vector2d uv(obs.u, obs.v);
                const auto projected = fast_livo_split::reproject(p_w, uv, probe_model);
                if (!projected.valid) {
                  reproj_probe << host_stamp << ',' << factor.stamp << ','
                               << factor.sequence << ",0," << oi << ",,,,,,"
                               << p_w.x() << ',' << p_w.y() << ',' << p_w.z() << '\n';
                } else {
                  reproj_probe << host_stamp << ',' << factor.stamp << ','
                               << factor.sequence << ",0," << oi << ','
                               << projected.uv.x() << ',' << projected.uv.y() << ','
                               << obs.u << ',' << obs.v << ',' << projected.p_c.x()
                               << ',' << projected.p_c.y() << ',' << projected.p_c.z() << '\n';
                }
                ++probes;
              }
              reproj_probe.flush();
            }
            acc = fast_livo_split::accumulateReprojection(
                factor, T_linear, factor.stamp, gate);
            if (acc.valid) T_acc_linear = T_linear;
            observation_ok = acc.valid;
            if (!observation_ok) reject_reason = acc.reason;
            if (observation_ok && iteration == 0 && observation_dump.is_open() &&
                observation_dump_count < static_cast<uint64_t>(observation_dump_limit)) {
              const auto matrix_values = [](const Eigen::Matrix4d& T) {
                std::ostringstream out;
                for (int c = 0; c < 4; ++c)
                  for (int r = 0; r < 4; ++r) {
                    if (r || c) out << ';';
                    out << T(r, c);
                  }
                return out.str();
              };
              const Eigen::Matrix4d T_image_matrix = T_image_initial.matrix();
              const Eigen::Matrix4d T_bc_matrix =
                  fast_livo_split::fromMsg(factor.pose_bc).matrix();
              const Eigen::Matrix4d T_rel_matrix = T_image_from_host.matrix();
              const std::string Ti = matrix_values(T_image_matrix);
              const std::string Tbc = matrix_values(T_bc_matrix);
              const std::string Trel = matrix_values(T_rel_matrix);
              for (const auto& obs : factor.observations) {
                observation_dump << host_stamp << ',' << factor.stamp << ','
                                 << factor.sequence << ",\"" << factor.source << "\","
                                 << factor.quality << ',' << factor.fx << ',' << factor.fy
                                 << ',' << factor.cx << ',' << factor.cy << ",\""
                                 << Ti << "\",\"" << Tbc << "\",\"" << Trel << "\","
                                 << obs.point_id << ',' << obs.stamp << ',' << obs.u
                                 << ',' << obs.v << ',' << obs.variance << ','
                                 << obs.weight << ',' << (obs.valid ? 1 : 0) << ','
                                 << obs.point_w.x << ',' << obs.point_w.y << ','
                                 << obs.point_w.z << ',' << obs.depth << ','
                                 << (obs.depth_valid ? 1 : 0) << '\n';
              }
              observation_dump.flush();
              ++observation_dump_count;
            }
            if (observation_ok) {
              rows = static_cast<int>(acc.J_rows.size());
              if (iteration == 0) {
                first_used = acc.used;
                first_rejected = acc.rejected;
                if (!acc.r_rows.empty()) {
                  double sum = 0.0;
                  size_t count = 0;
                  for (size_t k = 0; k + 1 < acc.r_rows.size(); k += 2) {
                    sum += std::hypot(acc.r_rows[k], acc.r_rows[k + 1]);
                    ++count;
                  }
                  if (count) first_r_mean = sum / count;
                }
              }
              acc_last_valid = acc;
              H_host = host_from_image.transpose() * acc.H * host_from_image;
              b_host = host_from_image.transpose() * acc.b;
            }
          } else if (factor.kind == factor.KIND_POSE_6D) {
            pose_obs = fast_livo_split::poseObservation(
                factor, T_linear, factor.stamp);
            observation_ok = pose_obs.valid;
            rows = 6;
            if (!observation_ok) reject_reason = pose_obs.reason;
            if (observation_ok) {
              H_host = host_from_image.transpose() * pose_obs.information *
                       host_from_image;
              b_host = host_from_image.transpose() * pose_obs.information *
                       pose_obs.residual;
            }
          } else {
            reject_reason = "unsupported_factor_kind";
            break;
          }
          if (!observation_ok) {
            // A later iteration can lose every inlier after a step. Keep the
            // previous valid linearization and update rather than committing
            // an empty/invalid information matrix.
            if (iteration == 0) ok = false;
            break;
          }

          double iter_info_scale = 1.0;
          if (b_info_ratio > 0.0 && factor.source == "b-world-points") {
            const double p_rot = std::max(1e-12,
                state_prior.cov.block<3, 3>(0, 0).diagonal().maxCoeff());
            const double p_pos = std::max(1e-12,
                state_prior.cov.block<3, 3>(3, 3).diagonal().maxCoeff());
            const double cap_rot = std::min(
                b_info_ratio / p_rot, 1.0 / (b_rot_floor * b_rot_floor));
            const double cap_pos = std::min(
                b_info_ratio / p_pos, 1.0 / (b_pos_floor * b_pos_floor));
            const double h_rot = H_host.block<3, 3>(0, 0).norm();
            const double h_pos = H_host.block<3, 3>(3, 3).norm();
            if (h_rot > cap_rot * std::sqrt(3.0))
              iter_info_scale = std::min(iter_info_scale,
                  cap_rot * std::sqrt(3.0) / h_rot);
            if (h_pos > cap_pos * std::sqrt(3.0))
              iter_info_scale = std::min(iter_info_scale,
                  cap_pos * std::sqrt(3.0) / h_pos);
          }
          native_info_scale = std::min(native_info_scale, iter_info_scale);
          H_host *= factor_info_scale * iter_info_scale;
          b_host *= factor_info_scale * iter_info_scale;

          const Eigen::Matrix<double, DIM_STATE, 1> prior_error =
              state_linear - state_prior;
          Eigen::Matrix<double, DIM_STATE, 1> delta =
              Eigen::Matrix<double, DIM_STATE, 1>::Zero();
          Eigen::Matrix<double, DIM_STATE, DIM_STATE> covariance_next = P_post;
          Eigen::Matrix<double, DIM_STATE, DIM_STATE> cov_for_solve =
              state_prior.cov;
          if (b_prior_inflation > 1.0) {
            cov_for_solve.template topLeftCorner<6, 6>() *= b_prior_inflation;
          }
          if (iteration == 0 && factor_debug.is_open()) {
            first_H_host = H_host;
            first_b_host = b_host;
            first_P0_pose = cov_for_solve.template topLeftCorner<6, 6>();
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> h_eig(
                first_H_host);
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> p_eig(
                first_P0_pose);
            if (h_eig.info() == Eigen::Success)
              first_H_eigenvalues = h_eig.eigenvalues();
            if (p_eig.info() == Eigen::Success)
              first_P_eigenvalues = p_eig.eigenvalues();
            Eigen::CompleteOrthogonalDecomposition<
                Eigen::Matrix<double, 6, 6>> cod(first_H_host);
            first_ls_dx = cod.solve(first_b_host);
            first_ls_rank = static_cast<int>(cod.rank());
          }
          if (!fast_livo_split::poseInformationUpdate<DIM_STATE>(
                  cov_for_solve, H_host, b_host, delta, covariance_next,
                  &prior_error)) {
            ok = false;
            reject_reason = "information_update_failed";
            break;
          }
          if (!delta.allFinite()) {
            ok = false;
            reject_reason = "non_finite_iteration_delta";
            break;
          }
          if (full_state_update) {
            fast_livo_split::applyFl2FullStateDelta(state_linear, delta);
          } else {
            fast_livo_split::applyFl2PoseOnlyDelta(state_linear, delta);
          }
          if (!state_linear.rot_end.allFinite() ||
              !state_linear.pos_end.allFinite() ||
              !state_linear.vel_end.allFinite() ||
              !state_linear.bias_g.allFinite() ||
              !state_linear.bias_a.allFinite() ||
              !state_linear.gravity.allFinite()) {
            ok = false;
            reject_reason = "non_finite_state_after_iteration";
            state_linear = state_prior;
            break;
          }
          P_post = covariance_next;
          if (!full_state_update && b_prior_inflation <= 1.0) {
            if (!fast_livo_split::poseOnlyJosephCovariance<DIM_STATE>(
                    state_prior.cov, H_host, P_post)) {
              ok = false;
              reject_reason = "pose_only_covariance_update_failed";
              break;
            }
          }
          dx = state_linear - state_prior;
          record_state_stage("visual_iteration", host_stamp, state_linear,
                             raw_frame.sequence, factor.source.c_str(),
                             iteration, first_used, dx.head<3>().norm());
          if (iteration == 0 && factor_debug.is_open()) {
            // Written into the existing diagnostic row below via locals.
            first_b_dot_dx = b_host.head<6>().dot(delta.head<6>());
            first_dx_H_dx = delta.head<6>().dot(H_host * delta.head<6>());
            first_delta_dr = delta.head<3>().norm();
            first_delta_dp = delta.segment<3>(3).norm();
            first_kalman_dx = delta.head<6>();
            first_update_diag = true;
            const Eigen::Matrix3d R_host_after = state_linear.rot_end;
            first_actual_dr = Eigen::AngleAxisd(
                T_wi.linear().transpose() * R_host_after).angle();
            first_actual_dp = (state_linear.pos_end - T_wi.translation()).norm();
          }
          ++completed_iterations;
          if (delta.head<3>().norm() < 1e-9 &&
              delta.segment<3>(3).norm() < 1e-8) {
            break;
          }
        }
        if (ok && completed_iterations == 0) {
          ok = false;
          if (reject_reason.empty()) reject_reason = "no_valid_iteration";
        }
        if (ok && b_prior_inflation > 1.0) {
          // Inflation is a sensitivity probe in the normal equations, not a
          // claim that the actual LIO covariance was larger. Do not commit
          // the artificially inflated posterior into subsequent propagation.
          P_post = state_prior.cov;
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
          const Eigen::Matrix3d R_before = T_wi.linear();
          applied_dr = Eigen::AngleAxisd(
              R_before.transpose() * state_linear.rot_end).angle();
          applied_dp = (state_linear.pos_end - T_wi.translation()).norm();
          if (evaluate_only) {
            // Diagnostic dry-run: exercise lookup, conversion, residuals and
            // all safety checks, but never change the mapper/IMU state.
            sequence_gate.consume(factor.source, factor.sequence);
            trace_row("evaluated_only", rows, applied_dr, applied_dp);
            RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                                 "[fl2-factor] evaluate-only seq=%lu src=%s "
                                 "rows=%d dr=%.6g dp=%.6g",
                                 static_cast<unsigned long>(factor.sequence),
                                 factor.source.c_str(), rows, applied_dr, applied_dp);
          } else {
            // state_linear already contains the accumulated prior-relative
            // correction. Assign the complete state only after all iterations
            // and safety checks succeeded.
            m._state = state_linear;
            m._state.cov = P_post;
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
          }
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
        // Diagnostic rows include lookup failures and rejected updates. For a
        // successful iterated update report the last valid linearization, not
        // an empty final attempt caused by losing all inliers after convergence.
        if (ok && acc_last_valid.valid) acc = acc_last_valid;
        double r_after_mean = 0.0, r_after_max = 0.0;
        double r_same_before_mean = 0.0, r_same_after_mean = 0.0;
        double r_same_before_sse = 0.0, r_same_after_sse = 0.0;
        size_t r_same_count = 0;
        if (ok && factor.kind == factor.KIND_REPROJECTION_M && acc.valid) {
          Eigen::Isometry3d T_after_host = Eigen::Isometry3d::Identity();
          // state_linear is the committed state after a real update and the
          // proposed state during evaluate-only diagnostics.
          T_after_host.linear() = state_linear.rot_end;
          T_after_host.translation() = state_linear.pos_end;
          const Eigen::Isometry3d T_after_image =
              factor_time_mode == "image"
                  ? T_after_host * T_image_from_host : T_after_host;
          fast_livo_split::ReprojectionModel after_model;
          after_model.T_wb = T_after_image;
          after_model.T_bc = fast_livo_split::fromMsg(factor.pose_bc);
          after_model.fx = factor.fx;
          after_model.fy = factor.fy;
          after_model.cx = factor.cx;
          after_model.cy = factor.cy;
          const fast_livo_split::ReprojectionModel before_model{
              T_acc_linear, fast_livo_split::fromMsg(factor.pose_bc),
              factor.fx, factor.fy, factor.cx, factor.cy};
          std::vector<double> after_norms;
          std::vector<double> same_before;
          std::vector<double> same_after;
          after_norms.reserve(acc.used_observation_indices.size());
          same_before.reserve(acc.used_observation_indices.size());
          same_after.reserve(acc.used_observation_indices.size());
          for (size_t k = 0; k < acc.used_observation_indices.size(); ++k) {
            const size_t index = acc.used_observation_indices[k];
            if (index >= factor.observations.size() || 2 * k + 1 >= acc.r_rows.size())
              continue;
            const auto& obs = factor.observations[index];
            const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
            const Eigen::Vector2d uv(obs.u, obs.v);
            const auto before_projection =
                fast_livo_split::reproject(p_w, uv, before_model);
            const auto projected = fast_livo_split::reproject(p_w, uv, after_model);
            if (!projected.valid || !before_projection.valid) continue;
            const double after_norm = projected.residual.norm();
            after_norms.push_back(after_norm);
            same_before.push_back(before_projection.residual.norm());
            same_after.push_back(after_norm);
            r_same_before_sse += before_projection.residual.squaredNorm();
            r_same_after_sse += projected.residual.squaredNorm();
            ++r_same_count;
          }
          const auto mean = [](const std::vector<double>& values) {
            return values.empty() ? 0.0 :
                std::accumulate(values.begin(), values.end(), 0.0) / values.size();
          };
          r_after_mean = mean(after_norms);
          r_after_max = after_norms.empty() ? 0.0 :
              *std::max_element(after_norms.begin(), after_norms.end());
          r_same_before_mean = mean(same_before);
          r_same_after_mean = mean(same_after);
          if (r_same_count == 0) {
            r_same_before_sse = 0.0;
            r_same_after_sse = 0.0;
          }
        }
        if (factor_debug.is_open() && factor.sequence != 0) {
          double r_mean = 0.0, r_max = 0.0;
          if (!acc.r_rows.empty()) {
            std::vector<double> radial;
            radial.reserve(acc.used_observation_indices.size());
            for (size_t k = 0; k + 1 < acc.r_rows.size(); k += 2) {
              radial.push_back(std::hypot(acc.r_rows[k], acc.r_rows[k + 1]));
            }
            if (!radial.empty()) {
              r_mean = std::accumulate(radial.begin(), radial.end(), 0.0) /
                       radial.size();
              r_max = *std::max_element(radial.begin(), radial.end());
            }
          }
          const Eigen::Vector3d dp_image = T_linear.translation() - T_wi.translation();
          const Eigen::Matrix3d dR_image =
              T_wi.linear().transpose() * T_linear.linear();
          const double dr_image_deg =
              Eigen::AngleAxisd(dR_image).angle() * 57.29577951308232;
          factor_debug << host_stamp << ',' << factor.stamp << ',' << factor.sequence
                       << ",\"" << (!ok ? "rejected" :
                                    (evaluate_only ? "evaluated_only" : "accepted"))
                       << "\",\"" << (ok ? "" : reject_reason) << "\"," << factor_time_mode
                       << ',' << pose_lookup_status << ',' << image_pose_stamp
                       << ',' << (image_pose_stamp - factor.stamp) * 1000.0
                       << ',' << pose_source;
          for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col)
              factor_debug << ',' << T_image_from_host(row, col);
          const bool raw_acc_available =
              factor.kind == factor.KIND_REPROJECTION_M;
          factor_debug << ',' << factor.observations.size() << ',';
          if (raw_acc_available) factor_debug << acc.used;
          factor_debug << ',';
          if (raw_acc_available) factor_debug << acc.rejected;
          factor_debug << ',' << first_used << ',' << first_rejected
                       << ',' << first_r_mean << ',' << acc.residual_outliers << ','
                       << factor.quality << ',' << (factor.stamp - host_stamp) * 1000.0
                       << ',' << dp_image.norm() << ',' << dr_image_deg
                       << ',' << r_mean << ',' << r_max << ',';
          if (raw_acc_available) {
            factor_debug << acc.H.norm() << ',' << acc.b.norm();
          } else {
            factor_debug << ",";
          }
          factor_debug << ',' << H_host.norm() << ',' << b_host.norm()
                       << ',' << acc.variance_min << ',' << acc.variance_median
                       << ',' << acc.variance_max << ',' << acc.weight_median
                       << ',' << acc.huber_median << ',' << acc.obs_weight_median
                       << ',' << factor_info_scale
                       << ',' << native_info_scale
                       << ',' << dx.head<3>().norm() << ',' << dx.segment<3>(3).norm()
                       << ',' << (limit_triggered ? 1 : 0) << ',' << applied_dr
                       << ',' << applied_dp << ',' << completed_iterations
                       << ',' << dx.segment<3>(7).norm()
                       << ',' << dx.segment<3>(10).norm()
                       << ',' << dx.segment<3>(13).norm()
                       << ',' << dx.segment<3>(16).norm()
                       << ',' << r_after_mean << ',' << r_after_max
                       << ',' << r_same_before_mean << ',' << r_same_after_mean;
          // P0 is the pre-update prior even after m._state.cov was committed.
          for (int i = 0; i < 6; ++i) factor_debug << ',' << P0_diag(i);
          for (int i = 0; i < 6; ++i) factor_debug << ',' << m._state.cov(i, i);
          factor_debug << ',' << first_b_dot_dx << ',' << first_dx_H_dx
                       << ',' << first_delta_dr << ',' << first_delta_dp
                       << ',' << first_actual_dr << ',' << first_actual_dp
                       << ',' << r_same_before_sse << ',' << r_same_after_sse;
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(H_host);
          const auto recv_it = factor_recv_wall_ns.find(factor.sequence);
          std::string huber_source = "legacy_quality_x_obs";
          if (recompute_b_huber && factor.source == "b-world-points")
            huber_source = "host_recomputed";
          else if (reuse_b_huber && factor.source == "b-world-points")
            huber_source = "b_source";
          factor_debug << ',' << (raw_acc_available ? 1 : 0) << ",\""
                       << (raw_acc_available ? "computed" : "not_computed_pose6d")
                       << "\",";
          if (recv_it != factor_recv_wall_ns.end()) factor_debug << recv_it->second;
          factor_debug << ",\"" << huber_source << "\",";
          if (eig.info() == Eigen::Success && eig.eigenvalues().allFinite()) {
            factor_debug << eig.eigenvalues().minCoeff() << ','
                         << eig.eigenvalues().maxCoeff();
          } else {
            factor_debug << ",";
          }
          factor_debug << ',' << (limit_triggered ? 1 : 0);
          static const auto write_array = [](std::ofstream& out,
                                             const double* data, int size) {
            out << '"';
            for (int i = 0; i < size; ++i) {
              if (i) out << ';';
              out << data[i];
            }
            out << '"';
          };
          factor_debug << ",1," << diag_image_width << ',' << diag_image_height
                       << ',';
          if (first_ls_rank >= 0) {
            write_array(factor_debug, first_H_host.data(), 36);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',';
          if (first_ls_rank >= 0) {
            write_array(factor_debug, first_b_host.data(), 6);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',';
          if (first_ls_rank >= 0) {
            write_array(factor_debug, first_P0_pose.data(), 36);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',';
          if (first_ls_rank >= 0) {
            write_array(factor_debug, first_H_eigenvalues.data(), 6);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',';
          if (first_ls_rank >= 0) {
            write_array(factor_debug, first_P_eigenvalues.data(), 6);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',';
          if (first_ls_rank >= 0 && first_ls_dx.allFinite()) {
            write_array(factor_debug, first_ls_dx.data(), 6);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',';
          if (first_update_diag) {
            write_array(factor_debug, first_kalman_dx.data(), 6);
          } else {
            factor_debug << "\"\"";
          }
          factor_debug << ',' << first_ls_rank << ",\"";
          for (size_t i = 0; i < first_grid_counts.size(); ++i) {
            if (i) factor_debug << ';';
            factor_debug << first_grid_counts[i];
          }
          factor_debug << "\"\n" << std::flush;
        }
      }
    }

    // Keep raw_frame's map/world-point semantics unchanged: its points and
    // per-point covariances were produced by the LIO update. Post-correction
    // coloring is supplied separately through split.cam_pose_topic.
    if (publish_lio_frame) pub->publish(raw_frame);
    record_state_stage("host_post_visual", raw_frame.pose_time, m._state,
                       raw_frame.sequence, raw_frame.pose_time_source.c_str(),
                       static_cast<int>(raw_frame.points.size()),
                       static_cast<int>(factors_applied),
                       raw_frame.image_cut_time);
    if (point_recorder) point_recorder->onFrame(raw_frame);
    if (vio_pub && vio_pub->get_subscription_count() > 0) {
      // The VIO photometric path consumes state and points only. Keep the
      // full frame (including body/world clouds) on the B color channel.
      fast_livo_split_msgs::msg::LioFrame vio_frame;
      vio_frame.header = raw_frame.header;
      vio_frame.schema_version = raw_frame.schema_version;
      vio_frame.sequence = raw_frame.sequence;
      vio_frame.source = raw_frame.source;
      vio_frame.pose_time = raw_frame.pose_time;
      vio_frame.image_cut_time = raw_frame.image_cut_time;
      vio_frame.pose_time_source = raw_frame.pose_time_source;
      vio_frame.wall_pub_time = raw_frame.wall_pub_time;
      vio_frame.scan_beg_time = raw_frame.scan_beg_time;
      vio_frame.scan_end_time = raw_frame.scan_end_time;
      vio_frame.image_time = raw_frame.image_time;
      vio_frame.img_time_offset = raw_frame.img_time_offset;
      vio_frame.lidar_time_offset = raw_frame.lidar_time_offset;
      vio_frame.state = raw_frame.state;
      vio_frame.points = raw_frame.points;
      vio_frame.map_mode = raw_frame.map_mode;
      vio_pub->publish(vio_frame);
    }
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
  const bool parity_direct = node->get_parameter("parity.direct_bag").as_string() != "";
  std::thread aux_spin;
  if (!parity_direct || native_parity) {
    aux_spin = std::thread([&aux]() {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(aux);
      rclcpp::Rate rate(100);
      while (rclcpp::ok()) {
        executor.spin_some();
        rate.sleep();
      }
    });
  }
  mapper.run(aux);
  if (aux_spin.joinable()) aux_spin.join();
  if (point_recorder) point_recorder->close();
  if (!state_stage_path.empty()) {
    std::string stage_error;
    if (!state_stages.flushCsv(state_stage_path, &stage_error)) {
      RCLCPP_ERROR(node->get_logger(), "[state-stage] flush failed: %s",
                   stage_error.c_str());
    } else {
      RCLCPP_INFO(node->get_logger(),
                  "[state-stage] wrote %zu samples, dropped=%lu -> %s",
                  state_stages.size(),
                  static_cast<unsigned long>(state_stages.dropped()),
                  state_stage_path.c_str());
    }
  }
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
