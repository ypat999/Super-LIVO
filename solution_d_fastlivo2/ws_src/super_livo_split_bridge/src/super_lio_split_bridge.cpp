// Super-LIO <-> fast_livo_split data/factor bridge.
// The LIO output hooks are push-based; factors are consumed only on the LIO
// thread inside ExternalObserve(), never from a ROS subscription callback.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include <rclcpp/rclcpp.hpp>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"
#include "ros/ROSWrapper.h"
#include "lio/super_lio.h"

namespace {

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

class BridgeLIO : public LI2Sup::SuperLIO {
 public:
  void configure(rclcpp::Node::SharedPtr node) {
    node_ = std::move(node);
    inject_ = param<bool>(*node_, "split.inject", false);
    max_age_ = param<double>(*node_, "split.max_factor_age_s", 0.20);
    max_future_s_ = param<double>(*node_, "split.max_future_s", 0.05);
    max_pose_gap_ = param<double>(*node_, "split.max_pose_gap_s", 0.25);
    export_plane_points_ =
        param<bool>(*node_, "split.export_plane_points", true);
    factor_time_mode_ = param<std::string>(*node_, "split.factor_time_mode", "image");
    if (factor_time_mode_ != "image" && factor_time_mode_ != "host") {
      throw std::runtime_error("split.factor_time_mode must be image or host");
    }
    if (!(max_pose_gap_ > 0.0) || !std::isfinite(max_pose_gap_)) {
      throw std::runtime_error("split.max_pose_gap_s must be finite and positive");
    }
    topic_ = param<std::string>(*node_, "split.factor_topic", "/lio/visual_factor");
    frame_topic_ = param<std::string>(*node_, "split.frame_topic", "/lio/superlio/frame");
    // T_il maps LiDAR points into IMU: p_i=R_il*p_l+t_il. Super-LIO's
    // lio.extrinsic.lidar_imu is exactly that transform ([t,R]); prefer the
    // actual runtime parameter over a stale split.T_il copy. split.T_il remains
    // an explicit override for configurations that do not publish it.
    T_il_ = loadExtrinsic(*node_);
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
      if (actual.matrix().allFinite()) {
        if ((actual.matrix() - T_il_.matrix()).cwiseAbs().maxCoeff() > 1e-6) {
          RCLCPP_WARN(node_->get_logger(),
                      "[super-frame] split.T_il differs from actual "
                      "lio.extrinsic.lidar_imu; using the LIO parameter");
        }
        T_il_ = actual;
      }
    } else {
      RCLCPP_WARN(node_->get_logger(),
                  "[super-frame] lio.extrinsic.lidar_imu unavailable; "
                  "using split.T_il");
    }
    RCLCPP_INFO(node_->get_logger(),
                "[super-frame] T_il translation=(%.6f,%.6f,%.6f)",
                T_il_.translation().x(), T_il_.translation().y(),
                T_il_.translation().z());
    state_pose_is_ = param<std::string>(*node_, "split.super_state_pose_is", "lidar");
    if (state_pose_is_ != "lidar" && state_pose_is_ != "imu") {
      throw std::runtime_error("split.super_state_pose_is must be lidar or imu");
    }
    if (state_pose_is_ == "imu") {
      RCLCPP_WARN(node_->get_logger(),
                  "[super-frame] split.super_state_pose_is=imu is only for a "
                  "verified T_wi branch. Current Super-LIO observation model, "
                  "map update and world_cloud apply NavState directly to "
                  "LiDAR points and therefore require the default lidar mode.");
    }
    only_source_ = param<std::string>(*node_, "split.only_source", "");
    min_sequence_ = static_cast<uint64_t>(
        param<int64_t>(*node_, "split.min_sequence", 0));
    max_sequence_ = static_cast<uint64_t>(
        param<int64_t>(*node_, "split.max_sequence", 0));
    const std::string trace_path = param<std::string>(
        *node_, "split.factor_trace_csv", "");
    if (!trace_path.empty()) {
      trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (trace_) {
        trace_ << std::setprecision(17)
               << "host_stamp,sequence,source,result,rows\n";
      }
    }

    frame_pub_ = node_->create_publisher<fast_livo_split_msgs::msg::LioFrame>(
        frame_topic_, rclcpp::QoS(10).best_effort());
    const std::string trajectory_prefix =
        param<std::string>(*node_, "split.trajectory_prefix", "/lio/superlio");
    pre_visual_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        trajectory_prefix + "/pre_visual_odom", rclcpp::QoS(20).best_effort());
    post_visual_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        trajectory_prefix + "/post_visual_odom", rclcpp::QoS(20).best_effort());
    factor_sub_ = node_->create_subscription<fast_livo_split_msgs::msg::VisualFactor>(
        topic_, rclcpp::QoS(10).best_effort(),
        [this](fast_livo_split_msgs::msg::VisualFactor::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(factor_mutex_);
          latest_factor_ = *msg;
          has_factor_ = true;
          ++factor_received_;
        });
  }

  void onLioOutput(const OutputData& data) override {
    if (data.is_undistort_only || !frame_pub_) return;
    const double stamp = data.state.timestamp;
    FrameGeometry geometry;
    bool has_geometry = false;
    {
      std::lock_guard<std::mutex> lock(geometry_mutex_);
      auto best = geometry_snapshots_.end();
      double best_dt = 0.005;
      for (auto it = geometry_snapshots_.begin(); it != geometry_snapshots_.end(); ++it) {
        const double dt = std::abs(it->stamp - stamp);
        if (dt <= best_dt) {
          best_dt = dt;
          best = it;
        }
      }
      if (best != geometry_snapshots_.end()) {
        geometry = std::move(best->geometry);
        geometry_snapshots_.erase(best);
        has_geometry = true;
      }
    }
    // The current Super-LIO observation/update path treats ESKF/NavState as
    // T_wl: residual = pose * p_lidar, and world_cloud uses the same transform.
    // /lio/odom separately applies lio.extrinsic.odom_robo and must not be used
    // to redefine this state. imu mode is only for a verified T_wi fork.
    const Eigen::Isometry3d T_state = [&] {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = data.state.R.R_.cast<double>();
      T.translation() = data.state.p.cast<double>();
      return T;
    }();
    Eigen::Isometry3d T_wl, T_wi;
    if (!fast_livo_split::lidarImuPosesFromState(
            T_state, state_pose_is_ == "lidar", T_il_, T_wl, T_wi)) {
      RCLCPP_WARN(node_->get_logger(), "[super-frame] non-finite state/extrinsic; skip frame");
      return;
    }

    // ExternalObserve runs on the LIO thread immediately after this frame's
    // update, before Output() queues data for the output thread. Cache P by
    // state timestamp so onLioOutput never reads a later frame's covariance.
    Eigen::MatrixXd covariance;
    double covariance_dt = 0.0;
    const bool has_covariance = covariance_cache_.find(
        stamp, covariance, nullptr, &covariance_dt);
    if (has_covariance) {
      ++covariance_hit_;
    } else {
      ++covariance_miss_;
    }
    RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 10000,
        "[super-frame] covariance %s hits=%lu misses=%lu last_dt_ms=%.3f",
        has_covariance ? "available" : "unavailable",
        static_cast<unsigned long>(covariance_hit_),
        static_cast<unsigned long>(covariance_miss_),
        has_covariance ? covariance_dt * 1000.0 : 0.0);
    fast_livo_split_msgs::msg::LioFrame msg;
    msg.schema_version = msg.SCHEMA_VERSION;
    msg.sequence = ++frame_sequence_;
    msg.source = "super-lio";
    msg.header.stamp = fast_livo_split::stampSeconds(stamp);
    msg.header.frame_id = "camera_init";
    msg.scan_end_time = stamp;
    msg.pose_time = stamp;
    msg.image_cut_time = stamp;
    msg.image_time = stamp;
    msg.pose_time_source = "NavState.timestamp";
    msg.wall_pub_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    // Super's nominal pose/velocity are at the LiDAR origin and its biases are
    // in LiDAR-aligned axes. lidarStateToImu converts both to FL2's IMU-state
    // convention; has_full_state remains false because the 6x6 covariance
    // does not validate the velocity/bias/gravity covariance blocks.
    const Eigen::Vector3d v_w_lidar = data.state.v.cast<double>();
    Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg_lidar = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba_lidar = Eigen::Vector3d::Zero();
    if (eskf()) {
      gravity = eskf()->GetGravity().cast<double>();
      const auto sys = eskf()->GetSysState();
      bg_lidar = sys.bg.cast<double>();
      ba_lidar = sys.ba.cast<double>();
    }
    const auto imu_state = fast_livo_split::lidarStateToImu(
        T_wl, T_il_, v_w_lidar, data.body_omega.cast<double>(),
        bg_lidar, ba_lidar);
    fast_livo_split::fillState(
        msg.state, T_wi, stamp, T_wl, T_wl, true,
        imu_state.v_w_imu, imu_state.bg_i, imu_state.ba_i, gravity, 1.0,
        covariance, "superlio-19");
    msg.state.extrinsic_il = {T_il_(0,0), T_il_(0,1), T_il_(0,2), T_il_(0,3),
                              T_il_(1,0), T_il_(1,1), T_il_(1,2), T_il_(1,3),
                              T_il_(2,0), T_il_(2,1), T_il_(2,2), T_il_(2,3),
                              0.0, 0.0, 0.0, 1.0};
    msg.state.has_extrinsic_il = true;

    if (has_geometry) {
      msg.points.reserve(geometry.points.size());
      for (const auto& source : geometry.points) {
        if (!source.p_body.allFinite()) continue;
        const Eigen::Vector3d p_w = T_wl * source.p_body;
        const Eigen::Vector3d normal_w =
            source.has_normal ? source.normal_w.normalized()
                              : Eigen::Vector3d::Zero();
        if (!p_w.allFinite() ||
            (source.has_normal && normal_w.norm() < 1e-9)) continue;
        fast_livo_split_msgs::msg::LioPoint out;
        out.point_b.x = source.p_body.x();
        out.point_b.y = source.p_body.y();
        out.point_b.z = source.p_body.z();
        out.point_w.x = p_w.x();
        out.point_w.y = p_w.y();
        out.point_w.z = p_w.z();
        out.normal.x = normal_w.x();
        out.normal.y = normal_w.y();
        out.normal.z = normal_w.z();
        out.plane_residual_var = source.residual_var;
        out.has_normal = source.has_normal;
        // FL2 reconstructs range/bearing covariance with its own parameters.
        // Do not send a fixed 0.01 covariance as if it were measured here.
        out.has_covariance = false;
        out.has_body_covariance = false;
        msg.points.push_back(std::move(out));
      }
      if (!msg.points.empty()) msg.map_mode = msg.MAP_POINT_VARS;
    }

    if (data.has_world_pc && data.world_pc) {
      sensor_msgs::msg::PointCloud2 cloud;
      pcl::toROSMsg(*data.world_pc, cloud);
      cloud.header.stamp = msg.header.stamp;
      cloud.header.frame_id = "camera_init";
      msg.world_cloud = std::move(cloud);
      msg.has_world_cloud = true;
      msg.map_mode = msg.MAP_CLOUD_PROXY;
    }
    const auto degen = degeneracySnapshot();
    if (degen.ok) {
      msg.has_degeneracy = true;
      msg.degeneracy_cond = degen.cond;
      msg.degeneracy_cond_t = degen.cond;
      msg.degeneracy_axes = degen.axes;
      msg.degeneracy_active = degen.active;
      msg.degeneracy_dir_w.x = degen.dir_w.x();
      msg.degeneracy_dir_w.y = degen.dir_w.y();
      msg.degeneracy_dir_w.z = degen.dir_w.z();
    }
    frame_pub_->publish(msg);
    // onLioOutput runs after both ExternalObserve calls, ApplyDeltaCorrection
    // and map update. Its NavState is therefore the post-visual output. The
    // matching pre-visual odometry is published on the first ExternalObserve.
    publishTrajectory(post_visual_pub_, T_wl, stamp, "lidar");
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[super-frame] seq=%lu stamp=%.6f world=%s",
                         static_cast<unsigned long>(msg.sequence), stamp,
                         msg.has_world_cloud ? "yes" : "no");
  }

  void onDenseCloud(const BASIC::CloudPtr& cloud, double stamp,
                    double receive_time) override {
    (void)cloud;
    (void)stamp;
    (void)receive_time;
    // Dense body cloud is already published by Super-LIO. Avoid duplicating a
    // large message here; ROS adapters/VIO can subscribe to lio/cloud_body_dense.
  }

  void ExternalObserve() override {
    ++external_calls_;
    const auto state = eskf()->GetKFState();
    const double eskf_time = eskf()->GetTime();
    // OutputData::NavState uses the current LiDAR observation end time.
    // GetTime() may instead be the latest IMU forward-propagation time, so it
    // must not be used as the factor freshness/host association clock.
    const double stamp = measures_.lidar.end_time > 0.0
                             ? measures_.lidar.end_time : eskf_time;
    const Eigen::Isometry3d T_state = currentPose(state);
    {
      const Eigen::MatrixXd P =
          fast_livo_split::materializeCovarianceDouble(eskf()->GetCov());
      covariance_cache_.put(stamp, eskf_time, P);
    }
    const Eigen::Isometry3d T_pre_visual_wl =
        state_pose_is_ == "lidar"
            ? T_state
            : fast_livo_split::imuPoseToLidar(T_state, T_il_);
    // SuperLIO calls ExternalObserve twice per trusted LIO frame. Publish the
    // pre-visual pose once, immediately after LIO Observe and before the
    // first visual update; this also works when injection is disabled.
    if (stamp != last_pre_visual_stamp_) {
      if (export_plane_points_) snapshotPlaneGeometry(stamp, T_pre_visual_wl);
      publishTrajectory(pre_visual_pub_, T_pre_visual_wl, stamp, "lidar");
      last_pre_visual_stamp_ = stamp;
      // This is the post-LIO/pre-visual state at the scan/host time. Keep the
      // same body convention as factor conversion so image-time observations
      // can be interpolated and transported to the current host perturbation.
      host_pose_history_.upsertUnordered(stamp, T_state);
    }
    if (!inject_) {
      ++disabled_;
      return;
    }

    fast_livo_split_msgs::msg::VisualFactor factor;
    {
      std::lock_guard<std::mutex> lock(factor_mutex_);
      if (!has_factor_) { ++empty_; return; }
      factor = latest_factor_;
    }
    if ((!only_source_.empty() && factor.source != only_source_) ||
        (factor.sequence != 0 && factor.sequence < min_sequence_) ||
        (max_sequence_ > 0 && factor.sequence > max_sequence_)) {
      ++filtered_;
      return;
    }
    // SuperLIO calls ExternalObserve twice per LIO frame. Each factor sequence
    // is consumed at most once, including rejection paths; otherwise the same
    // stale/invalid mailbox value is recounted and traced on every later frame.
    // Timestamp alone cannot distinguish a new observation from a repeated
    // callback or a retransmitted mailbox value.
    if (isConsumed(factor)) {
      if (last_injected_stamp_ != stamp) {
        ++duplicate_;
        // Count a retransmitted mailbox sequence once per host frame, even
        // though ExternalObserve() is invoked twice in that frame.
        last_injected_stamp_ = stamp;
      }
      return;
    }
    if (last_injected_stamp_ == stamp) return;
    last_injected_stamp_ = stamp;
    const auto consume_sequence = [&]() { rememberConsumed(factor); };

    if (factor.schema_version < 2 ||
        factor.schema_version > fast_livo_split_msgs::msg::VisualFactor::SCHEMA_VERSION) {
      consume_sequence();
      ++rejected_;
      trace(stamp, factor, "bad_schema", 0);
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                          "[factor] unsupported schema_version=%u", factor.schema_version);
      return;
    }
    if (factor.kind == factor.KIND_REPROJECTION_M &&
        !fast_livo_split::convertFactorBody(factor, state_pose_is_, T_il_)) {
      consume_sequence();
      ++rejected_;
      trace(stamp, factor, "frame_mismatch", 0);
      RCLCPP_WARN(node_->get_logger(),
                  "[factor] cannot convert body_frame=%s to host=%s",
                  factor.body_frame.c_str(), state_pose_is_.c_str());
      return;
    }
    if (factor.kind == factor.KIND_POSE_6D &&
        !fast_livo_split::convertFactorBody(factor, state_pose_is_, T_il_)) {
      consume_sequence();
      ++rejected_;
      trace(stamp, factor, "frame_mismatch", 0);
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                          "[factor] pose body conversion failed: factor=%s host=%s",
                          factor.body_frame.c_str(), state_pose_is_.c_str());
      return;
    }
    if (!std::isfinite(factor.stamp) || !std::isfinite(stamp)) {
      consume_sequence();
      ++rejected_;
      trace(stamp, factor, "bad_timestamp", 0);
      return;
    }
    if (factor.stamp > stamp + max_future_s_) {
      // A mildly future factor may become valid when LIO catches up. Keep it
      // retryable and do not consume its sequence yet.
      ++future_;
      trace(stamp, factor, "future_wait", 0);
      return;
    }
    if (!fast_livo_split::factorFresh(factor.stamp, stamp, max_age_)) {
      consume_sequence();
      ++stale_;
      trace(stamp, factor, "stale", 0);
      return;
    }

    // Image factors observe the exposure-time pose, while UpdateObserve*
    // updates the current scan/host state. In image mode interpolate the
    // pre-visual host history and transport image-time Jacobians/information
    // to the host perturbation, matching fl2_lio_node's verified convention.
    Eigen::Isometry3d T_linear = T_state;
    Eigen::Matrix<double, 6, 6> host_from_image =
        Eigen::Matrix<double, 6, 6>::Identity();
    if (factor_time_mode_ == "image") {
      // A factor for the current scan can arrive asynchronously before this
      // ExternalObserve call inserts the post-LIO anchor. Its image stamp is
      // normally exactly the scan/host stamp for Super-LIO.
      fast_livo_split::PoseLookupStatus lookup_status =
          fast_livo_split::PoseLookupStatus::kOk;
      if (std::abs(factor.stamp - stamp) <= 1e-3) {
        T_linear = T_state;
      } else {
        lookup_status = host_pose_history_.lookup(
            factor.stamp, T_linear, max_pose_gap_);
      }
      if (lookup_status != fast_livo_split::PoseLookupStatus::kOk) {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "image_pose_lookup_failed", 0);
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "[factor] image-time pose lookup failed: reason=%s img=%.6f host=%.6f",
            fast_livo_split::toString(lookup_status), factor.stamp, stamp);
        return;
      }
      host_from_image =
          fast_livo_split::imageErrorFromHostPerturbation(T_state, T_linear);
      if (!host_from_image.allFinite()) {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "non_finite_time_jacobian", 0);
        return;
      }
    }

    if (factor.kind == factor.KIND_POSE_6D) {
      auto obs = fast_livo_split::poseObservation(
          factor, factor_time_mode_ == "image" ? T_linear : T_state,
          factor_time_mode_ == "image" ? factor.stamp : stamp);
      if (!obs.valid) {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "rejected", 0);
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                            "[factor] pose factor rejected: %s", obs.reason.c_str());
        return;
      }
      const Eigen::Isometry3d T_delta = fast_livo_split::fromMsg(factor.pose_wb);
      const Eigen::Isometry3d A_host_image = T_state.inverse() * T_linear;
      const bool left_multiply =
          factor.factor_convention == "T_target=T_delta*T_current";
      bool target_ready = false;
      Eigen::Isometry3d T_target = Eigen::Isometry3d::Identity();
      const bool ok = eskf()->UpdateObserve(
          [&](const LI2Sup::ESKF::KFState& current, BASIC::M6& H, BASIC::V6& r) {
            const Eigen::Isometry3d T_host = currentPose(current);
            Eigen::Isometry3d T_observed = T_host;
            Eigen::Matrix<double, 6, 6> M =
                Eigen::Matrix<double, 6, 6>::Identity();
            if (factor_time_mode_ == "image") {
              T_observed = T_host * A_host_image;
              M = fast_livo_split::imageErrorFromHostPerturbation(
                  T_host, T_observed);
            }
            // Fix the absolute measurement target on the first iteration;
            // recompute only the remaining residual as the state moves.
            if (!target_ready) {
              T_target = left_multiply ? T_delta * T_observed
                                       : T_observed * T_delta;
              target_ready = true;
            }
            const Eigen::Matrix<double, 6, 1> residual =
                fast_livo_split::absolutePoseResidual(T_observed, T_target);
            const Eigen::Matrix<double, 6, 6> H_iter =
                M.transpose() * obs.information * M;
            const Eigen::Matrix<double, 6, 1> b =
                M.transpose() * obs.information * residual;
            for (int i = 0; i < 6; ++i) {
              r[i] = static_cast<float>(b[i]);
              for (int j = 0; j < 6; ++j)
                H(i, j) = static_cast<float>(H_iter(i, j));
            }
          });
      if (ok) {
        ++applied_;
        rememberConsumed(factor);
        trace(stamp, factor, "applied", 6);
      } else {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "rejected", 0);
      }
      return;
    }

    if (factor.kind == factor.KIND_REPROJECTION_M) {
      const Eigen::Isometry3d A_host_image = T_state.inverse() * T_linear;
      int total_rows = 0;
      fast_livo_split::ReprojectionAccumulator last_acc;
      const bool ok = eskf()->UpdateObserveFull(
          [&](const LI2Sup::ESKF::KFState& current, Eigen::MatrixXd& H,
              Eigen::VectorXd& r, Eigen::MatrixXd& Rm) {
            const auto T_cur = currentPose(current);
            fast_livo_split::FactorGateConfig gate;
            gate.max_age_s = max_age_;
            gate.min_observations = static_cast<int>(
                std::max<uint32_t>(4, factor.min_observations));
            Eigen::Isometry3d T_observed = T_cur;
            Eigen::Matrix<double, 6, 6> M =
                Eigen::Matrix<double, 6, 6>::Identity();
            if (factor_time_mode_ == "image") {
              // Keep the measured host->image relative motion fixed during
              // ESKF iterations; optimize the host perturbation only.
              T_observed = T_cur * A_host_image;
              M = fast_livo_split::imageErrorFromHostPerturbation(
                  T_cur, T_observed);
            }
            const double linearize_stamp =
                factor_time_mode_ == "image" ? factor.stamp : stamp;
            auto acc = fast_livo_split::accumulateReprojection(
                factor, T_observed, linearize_stamp, gate);
            last_acc = acc;
            if (!acc.valid || !M.allFinite()) {
              H.resize(0, 18);
              r.resize(0);
              Rm.resize(0, 0);
              return;
            }
            const int m = static_cast<int>(acc.J_rows.size());
            H.setZero(m, 18);
            r.resize(m);
            Rm.setIdentity(m, m);
            for (int i = 0; i < m; ++i) {
              // ESKF uses b=HᵀR⁻¹r with r=z-h (observed-predicted).
              // Whiten both J and r; R=I matches aggregate weight JᵀJ/σ².
              // J_host=J_image*M transports to host error coordinates.
              const double w = acc.sqrt_weights[i];
              const Eigen::Matrix<double, 1, 6> J_host = acc.J_rows[i] * M;
              r[i] = w * acc.r_rows[i];
              H.block<1, 6>(i, 0) = w * J_host;
            }
            total_rows = m;
          });
      if (ok && total_rows > 0) {
        ++applied_;
        rememberConsumed(factor);
        trace(stamp, factor, "applied", total_rows);
      } else {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "rejected", total_rows);
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "[factor] reprojection rejected: reason=%s obs=%zu used=%d "
            "rejected=%d behind=%d outlier=%d variance=%d weight=%d stale_obs=%d "
            "last_residual_px=%.2f",
            last_acc.reason.c_str(), factor.observations.size(), last_acc.used,
            last_acc.rejected, last_acc.behind_or_invalid,
            last_acc.residual_outliers, last_acc.invalid_variance,
            last_acc.invalid_weight, last_acc.stale_observations,
            last_acc.last_residual_px);
      }
      return;
    }
    consume_sequence();
    ++rejected_;
    trace(stamp, factor, "unsupported_kind", 0);
  }

  void report() const {
    RCLCPP_INFO(rclcpp::get_logger("split_bridge"),
                "[stats] frames=%lu factor received=%lu applied=%lu rejected=%lu "
                "stale=%lu empty=%lu duplicate=%lu future=%lu filtered=%lu "
                "calls=%lu disabled=%lu",
                static_cast<unsigned long>(frame_sequence_),
                static_cast<unsigned long>(factor_received_),
                static_cast<unsigned long>(applied_),
                static_cast<unsigned long>(rejected_),
                static_cast<unsigned long>(stale_),
                static_cast<unsigned long>(empty_),
                static_cast<unsigned long>(duplicate_),
                static_cast<unsigned long>(future_),
                static_cast<unsigned long>(filtered_),
                static_cast<unsigned long>(external_calls_),
                static_cast<unsigned long>(disabled_));
  }

 private:
  struct PlanePoint {
    Eigen::Vector3d p_body{Eigen::Vector3d::Zero()};
    Eigen::Vector3d normal_w{Eigen::Vector3d::Zero()};
    double residual_var{-1.0};
    bool has_normal{false};
  };
  struct FrameGeometry {
    std::vector<PlanePoint> points;
    size_t candidate_count{0};
    size_t normal_count{0};
  };
  struct StoredGeometry {
    double stamp{0.0};
    Eigen::Isometry3d T_pre_wl;
    FrameGeometry geometry;
  };

  void snapshotPlaneGeometry(double stamp, const Eigen::Isometry3d& T_pre_wl) {
    FrameGeometry geometry;
    const size_t count = std::min(ds_undistort_ ? ds_undistort_->size() : 0U,
                                  static_cast<size_t>(kMaxEffectPoints));
    geometry.points.reserve(count);
    for (size_t i = 0; i < count; ++i) {
      // Export the same downsampled scan that Super LIO uses for depth and
      // occlusion. Only current plane inliers carry a nonzero normal; other
      // points remain valid depth observations without pretending to be planar.
      const auto& p = ds_undistort_->points[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      PlanePoint out;
      out.p_body = {p.x, p.y, p.z};
      if (effect_mask_[i] && i < abcd_vec_.size()) {
        const auto& abcd = abcd_vec_[i];
        Eigen::Vector3d normal(abcd[0], abcd[1], abcd[2]);
        if (normal.allFinite() && normal.norm() >= 1e-6) {
          normal.normalize();
          out.normal_w = T_pre_wl.linear() * normal;
          out.has_normal = true;
        }
      }
      out.residual_var = i < resid_var_vec_.size() ? resid_var_vec_[i] : -1.0;
      geometry.points.push_back(out);
      if (out.has_normal) ++geometry.normal_count;
    }
    geometry.candidate_count = count;
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    for (auto it = geometry_snapshots_.begin(); it != geometry_snapshots_.end(); ++it) {
      if (it->stamp == stamp) {
        it->T_pre_wl = T_pre_wl;
        it->geometry = std::move(geometry);
        return;
      }
    }
    while (geometry_snapshots_.size() >= 4) geometry_snapshots_.pop_front();
    geometry_snapshots_.push_back(
        StoredGeometry{stamp, T_pre_wl, std::move(geometry)});
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[super-plane] exported=%zu normal=%zu scanned=%zu",
                         geometry_snapshots_.back().geometry.points.size(),
                         geometry_snapshots_.back().geometry.normal_count, count);
  }

  struct SequenceKeyHash {
    size_t operator()(const std::pair<std::string, uint64_t>& key) const {
      const size_t h1 = std::hash<std::string>{}(key.first);
      const size_t h2 = std::hash<uint64_t>{}(key.second);
      return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
    }
  };
  using SequenceKey = std::pair<std::string, uint64_t>;

  bool isConsumed(const fast_livo_split_msgs::msg::VisualFactor& factor) const {
    if (factor.sequence == 0) return false;
    return consumed_sequences_.find({factor.source, factor.sequence}) !=
           consumed_sequences_.end();
  }

  void rememberConsumed(const fast_livo_split_msgs::msg::VisualFactor& factor) {
    if (factor.sequence == 0) return;
    const SequenceKey key{factor.source, factor.sequence};
    if (consumed_sequences_.insert(key).second) consumed_order_.push_back(key);
    while (consumed_order_.size() > 4096) {
      consumed_sequences_.erase(consumed_order_.front());
      consumed_order_.pop_front();
    }
  }

  void trace(double host_stamp,
             const fast_livo_split_msgs::msg::VisualFactor& factor,
             const char* result, int rows) {
    if (!trace_) return;
    trace_ << host_stamp << ',' << factor.sequence << ',' << factor.source
           << ',' << result << ',' << rows << '\n';
    trace_.flush();
  }

  void publishTrajectory(
      const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& pub,
      const Eigen::Isometry3d& T_wi, double stamp, const std::string& child) {
    if (!pub || !T_wi.matrix().allFinite()) return;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = fast_livo_split::stampSeconds(stamp);
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = child;
    odom.pose.pose = fast_livo_split::toMsg(T_wi);
    pub->publish(odom);
  }

  static Eigen::Isometry3d currentPose(const LI2Sup::ESKF::KFState& state) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = state.pose.R_.cast<double>();
    T.translation() = state.pose.t_.cast<double>();
    return T;
  }

  static Eigen::Isometry3d loadExtrinsic(rclcpp::Node& node) {
    auto values = param<std::vector<double>>(
        node, "split.T_il", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    if (values.size() == 16) {
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          T.matrix()(r, c) = values[r * 4 + c];
    }
    return T;
  }

  rclcpp::Node::SharedPtr node_;
  Eigen::Isometry3d T_il_;
  std::string state_pose_is_{"lidar"};
  bool inject_{false};
  bool export_plane_points_{true};
  double max_age_{0.2}, max_future_s_{0.05}, max_pose_gap_{0.25};
  std::mutex geometry_mutex_;
  std::deque<StoredGeometry> geometry_snapshots_;
  std::string factor_time_mode_{"image"};
  fast_livo_split::PoseHistory host_pose_history_{400};
  std::string topic_, frame_topic_, only_source_;
  uint64_t min_sequence_{0}, max_sequence_{0};
  std::ofstream trace_;
  rclcpp::Publisher<fast_livo_split_msgs::msg::LioFrame>::SharedPtr frame_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pre_visual_pub_, post_visual_pub_;
  rclcpp::Subscription<fast_livo_split_msgs::msg::VisualFactor>::SharedPtr factor_sub_;
  std::mutex factor_mutex_;
  fast_livo_split::TimestampedCovarianceCache covariance_cache_;
  std::atomic<uint64_t> covariance_hit_{0}, covariance_miss_{0};
  fast_livo_split_msgs::msg::VisualFactor latest_factor_;
  bool has_factor_{false};
  double last_injected_stamp_{std::numeric_limits<double>::quiet_NaN()};
  double last_pre_visual_stamp_{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<uint64_t> frame_sequence_{0}, factor_received_{0}, applied_{0},
      rejected_{0}, stale_{0}, empty_{0}, duplicate_{0}, filtered_{0}, future_{0},
      external_calls_{0}, disabled_{0};
  std::unordered_set<SequenceKey, SequenceKeyHash> consumed_sequences_;
  std::deque<SequenceKey> consumed_order_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>();
  auto lio = std::make_shared<BridgeLIO>();
  lio->setROSWrapper(wrapper);
  wrapper->setSuperLIO(lio);
  lio->init();
  lio->configure(wrapper);

  auto process_timer = wrapper->create_wall_timer(
      std::chrono::milliseconds(2), [lio]() { lio->process(); },
      wrapper->getProcessCallbackGroup());
  auto report_timer = wrapper->create_wall_timer(
      std::chrono::seconds(10), [lio]() { lio->report(); },
      wrapper->getReportCallbackGroup());
  // Super-LIO's process timer and sensor subscriptions use distinct mutually
  // exclusive callback groups; a single-threaded executor deadlocks progress
  // after initialization because sync_measure() waits for later sensor data.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(wrapper);
  executor.spin();
  lio->saveMap();
  rclcpp::shutdown();
  return 0;
}
