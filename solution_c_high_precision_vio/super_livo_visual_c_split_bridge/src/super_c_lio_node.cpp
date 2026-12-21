// Super-LIO <-> fast_livo_split data/factor bridge.
// The LIO output hooks are push-based; factors are consumed only on the LIO
// thread inside ExternalObserve(), never from a ROS subscription callback.

#include <atomic>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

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
  try {
    node.declare_parameter<T>(name, fallback);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException&) {
    // Keep the existing declaration/value.
  }
  return node.get_parameter(name).get_value<T>();
}

class BridgeLIO : public LI2Sup::SuperLIO {
 public:
  void configure(rclcpp::Node::SharedPtr node) {
    node_ = std::move(node);
    inject_ = param<bool>(*node_, "split.inject", false);
    RCLCPP_INFO(node_->get_logger(), "[c-super-config] inject=%d (effective override)",
                inject_ ? 1 : 0);
    max_age_ = param<double>(*node_, "split.max_factor_age_s", 0.20);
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
                  "[super-frame] imu state mode is only for a verified T_wi "
                  "Super-LIO fork; current point/map conventions are T_wl");
    }
    max_future_s_ = param<double>(*node_, "split.max_future_s", 0.05);
    max_pose_gap_ = param<double>(*node_, "split.max_pose_gap_s", 0.25);
    factor_time_mode_ = param<std::string>(*node_, "split.factor_time_mode", "image");
    if (factor_time_mode_ != "image" && factor_time_mode_ != "host") {
      throw std::runtime_error("split.factor_time_mode must be image or host");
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
    pre_visual_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        "/lio/superlio/pre_visual_odom", rclcpp::QoS(20).best_effort());
    post_visual_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
        "/lio/superlio/post_visual_odom", rclcpp::QoS(20).best_effort());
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
    // Match the shared D bridge: current Super-LIO world points and LIO
    // residuals use T_state*p_lidar, hence the default T_wl convention.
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

    Eigen::MatrixXd covariance;
    const bool has_covariance = covariance_cache_.find(stamp, covariance);
    if (has_covariance) ++covariance_hit_;
    else ++covariance_miss_;
    RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 10000,
        "[c-super-frame] covariance %s hits=%lu misses=%lu",
        has_covariance ? "available" : "unavailable",
        static_cast<unsigned long>(covariance_hit_),
        static_cast<unsigned long>(covariance_miss_));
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
    fast_livo_split::fillState(
        msg.state, T_wi, stamp, T_wl, T_wl, true,
        data.state.v.cast<double>(), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1.0,
        covariance, "superlio-18");
    msg.state.gravity_world = {};  // not exported by this generic bridge yet
    msg.state.extrinsic_il = {T_il_(0,0), T_il_(0,1), T_il_(0,2), T_il_(0,3),
                              T_il_(1,0), T_il_(1,1), T_il_(1,2), T_il_(1,3),
                              T_il_(2,0), T_il_(2,1), T_il_(2,2), T_il_(2,3),
                              0.0, 0.0, 0.0, 1.0};
    msg.state.has_extrinsic_il = true;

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
    // OutputData uses the current lidar observation end time. GetTime() can
    // retain the last IMU sample time when the forward chain is ahead; use the
    // same observation clock as LioFrame/factors for freshness gating.
    const double stamp = measures_.lidar.end_time > 0.0
                             ? measures_.lidar.end_time : eskf_time;
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                         "[c-super-observe] calls=%lu eskf_time=%.6f obs_time=%.6f "
                         "mailbox=%d inject=%d",
                         static_cast<unsigned long>(external_calls_), eskf_time,
                         stamp, has_factor_ ? 1 : 0, inject_ ? 1 : 0);
    const Eigen::Isometry3d T_state = currentPose(state);
    {
      const Eigen::MatrixXd P =
          fast_livo_split::materializeCovarianceDouble(eskf()->GetCov());
      covariance_cache_.put(stamp, eskf_time, P);
    }
    if (stamp != last_pre_visual_stamp_) {
      host_pose_history_.upsertUnordered(stamp, T_state);
      const Eigen::Isometry3d T_pre_wl =
          state_pose_is_ == "lidar"
              ? T_state : fast_livo_split::imuPoseToLidar(T_state, T_il_);
      publishTrajectory(pre_visual_pub_, T_pre_wl, stamp, "lidar");
      last_pre_visual_stamp_ = stamp;
    }
    if (!inject_) { ++disabled_; return; }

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
    if (factor.sequence != 0 && factor.sequence == last_consumed_sequence_) {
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
    const auto consume_sequence = [&]() {
      if (factor.sequence != 0) last_consumed_sequence_ = factor.sequence;
    };

    if (factor.schema_version < 2 ||
        factor.schema_version > fast_livo_split_msgs::msg::VisualFactor::SCHEMA_VERSION) {
      consume_sequence();
      ++rejected_;
      trace(stamp, factor, "bad_schema", 0);
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                          "[factor] unsupported schema_version=%u", factor.schema_version);
      return;
    }
    if ((factor.kind == factor.KIND_POSE_6D ||
         factor.kind == factor.KIND_REPROJECTION_M) &&
        !fast_livo_split::convertFactorBody(factor, state_pose_is_, T_il_)) {
      consume_sequence();
      ++rejected_;
      trace(stamp, factor, "frame_mismatch", 0);
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                          "[factor] pose body conversion failed: factor=%s host=%s",
                          factor.body_frame.c_str(), state_pose_is_.c_str());
      return;
    }
    if (!std::isfinite(factor.stamp) || !std::isfinite(stamp) ||
        factor.stamp > stamp + max_future_s_) {
      // A clock-skewed/future factor may become valid when LIO catches up.
      // Keep it retryable and do not consume its sequence yet. Count this path
      // so a silent timestamp mismatch cannot look like "no callback".
      ++future_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "[factor] future_wait factor_stamp=%.6f host_stamp=%.6f "
                           "max_age=%.3f", factor.stamp, stamp, max_age_);
      return;
    }
    if (!fast_livo_split::factorFresh(factor.stamp, stamp, max_age_)) {
      consume_sequence();
      ++stale_;
      trace(stamp, factor, "stale", 0);
      return;
    }

    Eigen::Isometry3d T_linear = T_state;
    if (factor_time_mode_ == "image") {
      fast_livo_split::PoseLookupStatus lookup_status =
          fast_livo_split::PoseLookupStatus::kOk;
      if (std::abs(factor.stamp - stamp) > 1e-3) {
        lookup_status = host_pose_history_.lookup(
            factor.stamp, T_linear, max_pose_gap_);
      }
      if (lookup_status != fast_livo_split::PoseLookupStatus::kOk) {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "image_pose_lookup_failed", 0);
        return;
      }
    }
    const Eigen::Isometry3d A_host_image = T_state.inverse() * T_linear;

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
        last_consumed_sequence_ = factor.sequence;
        trace(stamp, factor, "applied", 6);
      } else {
        consume_sequence();
        ++rejected_;
        trace(stamp, factor, "rejected", 0);
      }
      return;
    }

    if (factor.kind == factor.KIND_REPROJECTION_M) {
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
              // ESKF uses b=HᵀR⁻¹r with r=z-h. Transport image-time rows
              // to host error coordinates before whitening.
              const double w = acc.sqrt_weights[i];
              const Eigen::Matrix<double, 1, 6> J_host = acc.J_rows[i] * M;
              r[i] = w * acc.r_rows[i];
              H.block<1, 6>(i, 0) = w * J_host;
            }
            total_rows = m;
          });
      if (ok && total_rows > 0) {
        ++applied_;
        last_consumed_sequence_ = factor.sequence;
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
                "stale=%lu empty=%lu duplicate=%lu future=%lu calls=%lu disabled=%lu",
                static_cast<unsigned long>(frame_sequence_),
                static_cast<unsigned long>(factor_received_),
                static_cast<unsigned long>(applied_),
                static_cast<unsigned long>(rejected_),
                static_cast<unsigned long>(stale_),
                static_cast<unsigned long>(empty_),
                static_cast<unsigned long>(duplicate_),
                static_cast<unsigned long>(future_),
                static_cast<unsigned long>(external_calls_),
                static_cast<unsigned long>(disabled_));
  }

 private:
  void trace(double host_stamp,
             const fast_livo_split_msgs::msg::VisualFactor& factor,
             const char* result, int rows) {
    if (!trace_) return;
    trace_ << host_stamp << ',' << factor.sequence << ',' << factor.source
           << ',' << result << ',' << rows << '\n';
    trace_.flush();
  }

  static void publishTrajectory(
      const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& pub,
      const Eigen::Isometry3d& T_wl, double stamp, const std::string& child) {
    if (!pub || !T_wl.matrix().allFinite()) return;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = fast_livo_split::stampSeconds(stamp);
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = child;
    odom.pose.pose = fast_livo_split::toMsg(T_wl);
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
  double max_age_{0.2}, max_future_s_{0.05}, max_pose_gap_{0.25};
  std::string factor_time_mode_{"image"};
  fast_livo_split::PoseHistory host_pose_history_{400};
  double last_pre_visual_stamp_{std::numeric_limits<double>::quiet_NaN()};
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
  uint64_t frame_sequence_{0}, factor_received_{0}, applied_{0},
      rejected_{0}, stale_{0}, empty_{0}, duplicate_{0}, filtered_{0};
  uint64_t last_consumed_sequence_{0};
  uint64_t external_calls_{0}, disabled_{0}, future_{0};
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
