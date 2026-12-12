// ============================================================================
// 方案 B 独立可执行入口（单体化 S2：单节点）
// ----------------------------------------------------------------------------
// 架构约定：super_lio 是公共代码库（liblio），本项目只"引用"它的资源：
//   * 通过 find_package(super_lio) + target_link_libraries(... super_lio::lio)
//     在编译期链接；
//   * 通过继承 LI2Sup::SuperLIO 并 override ExternalObserve()，在代码级
//     （而非话题级）把视觉约束写回 ESKF。
// 因此本可执行文件自身就是完整方案：一个进程、一个 ROS 节点内同时运行
//   (1) Super-LIO 主干（建图/配准/输出，全部来自公共库）
//   (2) 方案 B 视觉支路（ROS 无关 VisualPipeline）
// 视觉支路的输入由 SuperLIO 的进程内钩子直推（onLioOutput / onDenseCloud /
// degeneracySnapshot），输出由本文件里的回调发布；不再有 DDS 回环。
// ============================================================================

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "lio/ESKF.h"
#include "lio/params.h"
#include "lio/super_lio.h"
#include "ros/ROSWrapper.h"
#include "super_livo_common/calibration_source.hpp"
#include "super_livo_common/degeneracy_signature.hpp"

#include "super_livo_visual_b/bridge/visual_factor_snapshot.hpp"
#include "super_livo_visual_b/constraint/visual_factor.hpp"
#include "super_livo_visual_b/pipeline/visual_pipeline.hpp"

namespace {

// 全仓库统一的参数文件约定：视觉支路在 YAML 里写成嵌套 map
//   /**: ros__parameters: { super_livo_visual: { ... } }
// rcl 会把嵌套 map 摊平成 "super_livo_visual.xxx"，所以代码侧最终读到的
// 名字一律带这个前缀。前缀只在本 helper 里注入一次：RosParamSource 的取值
// 方法与本文件直接调用 getOrDeclare 的 ROSWrapper 路径共用同一个入口，
// 两条路径的参数名因此必然完全一致。调用方一律传相对名字（如 "embed"）。
constexpr char kVisualParamPrefix[] = "super_livo_visual.";

/// 取参数：未声明则用默认值声明，已声明（YAML 覆盖）则直接读。
/// 入参 name 是 super_livo_visual. 下的相对名，前缀在此统一补齐。
template <typename T>
T getOrDeclare(rclcpp::Node& node, const std::string& name, const T& def) {
  const std::string full = std::string(kVisualParamPrefix) + name;
  if (node.has_parameter(full)) {
    return node.get_parameter(full).get_value<T>();
  }
  return node.declare_parameter<T>(full, def);
}

/// 把 VisualPipeline 的参数读取接到 ROS 参数服务上。
/// 流水线内部使用 super_livo_visual. 下的相对参数名与默认值，
/// YAML 的 /** 通配块可直接覆盖（前缀由 getOrDeclare 统一注入）。
class RosParamSource : public superlivo_b::ParamSource {
 public:
  explicit RosParamSource(rclcpp::Node& node) : node_(node) {}
  bool getBool(const std::string& n, bool d) override { return getOrDeclare<bool>(node_, n, d); }
  int getInt(const std::string& n, int d) override { return getOrDeclare<int>(node_, n, d); }
  double getDouble(const std::string& n, double d) override {
    return getOrDeclare<double>(node_, n, d);
  }
  float getFloat(const std::string& n, float d) override {
    return getOrDeclare<float>(node_, n, d);
  }
  std::string getString(const std::string& n, const std::string& d) override {
    return getOrDeclare<std::string>(node_, n, d);
  }
  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    return getOrDeclare<std::vector<double>>(node_, n, d);
  }

 private:
  rclcpp::Node& node_;
};

/// 标定源覆盖装饰器（各取所长，最高优先级）：
/// 命中相机内参/畸变/外参时返回 camera_intrinsic.yaml / FAST-Calib 的值，
/// 其余参数原样委托给底层 ParamSource（即数据集 yaml）。
/// calib 的 has_* 全为 false 时等价于直通。
class CalibrationOverlayParamSource : public superlivo_b::ParamSource {
 public:
  CalibrationOverlayParamSource(superlivo_b::ParamSource& base,
                                const superlivo_common::CalibrationData& calib)
      : base_(base), calib_(calib) {}

  bool getBool(const std::string& n, bool d) override { return base_.getBool(n, d); }
  float getFloat(const std::string& n, float d) override { return base_.getFloat(n, d); }
  std::string getString(const std::string& n, const std::string& d) override {
    return base_.getString(n, d);
  }

  int getInt(const std::string& n, int d) override {
    if (calib_.has_intrinsics) {
      if (n == "cam_width" && calib_.width > 0) return calib_.width;
      if (n == "cam_height" && calib_.height > 0) return calib_.height;
    }
    return base_.getInt(n, d);
  }

  double getDouble(const std::string& n, double d) override {
    if (calib_.has_intrinsics) {
      if (n == "cam_fx") return calib_.fx;
      if (n == "cam_fy") return calib_.fy;
      if (n == "cam_cx") return calib_.cx;
      if (n == "cam_cy") return calib_.cy;
    }
    return base_.getDouble(n, d);
  }

  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    if (calib_.has_intrinsics && n == "cam_d" && !calib_.distortion.empty()) {
      return calib_.distortion;
    }
    if (calib_.has_extrinsics && n == "Rcl" && calib_.Rcl.size() == 9) {
      return calib_.Rcl;
    }
    if (calib_.has_extrinsics && n == "Pcl" && calib_.Pcl.size() == 3) {
      return calib_.Pcl;
    }
    return base_.getDoubleArray(n, d);
  }

 private:
  superlivo_b::ParamSource& base_;
  superlivo_common::CalibrationData calib_;
};

/// 读取两份标定文件并合并（A/B 同口径）：
/// intrinsic.yaml 内参优先、FAST-Calib 后备；外参只有 FAST-Calib 提供。
/// 路径为空或读取失败只打 WARN，回退数据集 yaml（非标数据集兜底）。
inline superlivo_common::CalibrationData loadCalibrationOverlay(rclcpp::Node& node) {
  const std::string intr_path =
      getOrDeclare<std::string>(node, "calib.camera_intrinsic_yaml", "");
  const std::string fast_path =
      getOrDeclare<std::string>(node, "calib.fast_calib_result", "");
  superlivo_common::CalibrationData intr_data;
  superlivo_common::CalibrationData fast_data;
  if (!intr_path.empty()) {
    std::string err;
    if (!superlivo_common::loadCameraIntrinsic(intr_path, intr_data, err)) {
      RCLCPP_WARN(node.get_logger(), "标定：读取 %s 失败（%s），内参回退数据集 yaml",
                  intr_path.c_str(), err.c_str());
    }
  }
  if (!fast_path.empty()) {
    std::string err;
    if (!superlivo_common::loadFastCalib(fast_path, fast_data, err)) {
      RCLCPP_WARN(node.get_logger(), "标定：读取 %s 失败（%s），外参回退数据集 yaml",
                  fast_path.c_str(), err.c_str());
    }
  }
  const auto calib = superlivo_common::mergeCalibration(intr_data, fast_data);
  if (calib.has_intrinsics) {
    RCLCPP_INFO(node.get_logger(), "标定：内参生效于 %s（%dx%d fx=%.2f fy=%.2f）",
                intr_data.has_intrinsics ? intr_path.c_str() : fast_path.c_str(),
                calib.width, calib.height, calib.fx, calib.fy);
  }
  if (calib.has_extrinsics) {
    RCLCPP_INFO(node.get_logger(), "标定：外参 Rcl/Pcl 生效于 %s", fast_path.c_str());
  }
  return calib;
}

/// double 秒 -> ROS 时间戳。
builtin_interfaces::msg::Time toRosStamp(double sec) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(sec));
  stamp.nanosec = static_cast<uint32_t>((sec - static_cast<double>(stamp.sec)) * 1e9);
  return stamp;
}

/// 方案 B 的 LIO 主体：只覆写公共库预留的通用扩展点。
/// 约束写回与视觉输入直推都放在这里，super_lio 内部不出现任何视觉概念。
class VisualBSuperLIO : public LI2Sup::SuperLIO {
 public:
  /// 视觉因子在宿主同一次 LiDAR ESKF 迭代中累加，不再事后二次更新。
  void setVisualFactorMailbox(
      const std::shared_ptr<superlivo_b::VisualFactorMailbox>& mailbox, bool enable,
      double max_dt, double info_ratio, double pos_sigma_floor,
      double rot_sigma_floor) {
    mailbox_ = mailbox;
    inject_enable_ = enable;
    inject_max_dt_ = max_dt;
    info_ratio_ = info_ratio;
    pos_sigma_floor_ = pos_sigma_floor;
    rot_sigma_floor_ = rot_sigma_floor;
  }

  IterativePoseObservation computeVisualFactor(
      const LI2Sup::ESKF::KFState& kf_state, int iteration) {
    IterativePoseObservation out;
    if (!inject_enable_ || !mailbox_ || !eskf()->IsInitialized()) {
      return out;
    }
    if (iteration == 0) {
      current_pose_valid_ = false;
      current_factor_good_ = false;
      uncompensated_norms_.clear();
      snapshot_pose_norms_.clear();
      superlivo_b::VisualFactorSnapshot snapshot;
      if (mailbox_->takeLatest(last_sequence_, snapshot)) {
        ++factor_frames_;
        current_snapshot_ = std::move(snapshot);
        current_pose_valid_ = true;
      }
    }
    if (!current_pose_valid_ || (iteration > 0 && !current_factor_good_)) {
      return out;
    }
    const auto& snapshot = current_snapshot_;
    const double now = eskf()->GetTime();
    const double age = now - snapshot.stamp;
    if (std::abs(age) > inject_max_dt_) {
      if (iteration == 0) {
        ++stale_;
        if (age < 0.0) ++stale_future_;
        last_age_ms_ = 1000.0 * age;
      }
      current_pose_valid_ = false;
      return out;
    }

    // 视觉快照是图像时刻的位姿，而 ESKF 正在更新扫描尾时刻。首轮直接固定
    // 两者已经由 LIO/IMU 传播得到的相对运动；后续迭代让源位姿随当前状态 correction
    // 联动。不再用匀速模型外推，避免速度方向/坐标系误差被放大成几十像素。
    const Eigen::Matrix3d R_wc = kf_state.pose.R_.cast<double>();
    const Eigen::Vector3d p_wc = kf_state.pose.t_.cast<double>();
    if (iteration == 0) {
      current_relative_.R_cs = R_wc.transpose() * snapshot.R_wb;
      current_relative_.t_cs = R_wc.transpose() * (snapshot.p_wb - p_wc);
      last_pose_dt_m_ = (p_wc - snapshot.p_wb).norm();
      last_pose_dr_deg_ =
          Eigen::AngleAxisd(snapshot.R_wb.transpose() * R_wc).angle() * 180.0 / M_PI;
    }

    superlivo_b::VisualPose current_pose;
    current_pose.R_wb = R_wc;
    current_pose.p_wb = p_wc;
    current_pose.R_bc = snapshot.R_bc;
    current_pose.t_bc = snapshot.t_bc;
    const superlivo_b::VisualPose pose =
        superlivo_b::delayedSourcePose(current_pose, current_relative_);
    const Eigen::Matrix<double, 6, 6> source_to_current =
        superlivo_b::delayedSourceStateTransform(R_wc, current_relative_);

    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    std::vector<double> residual_norms;
    if (debug_diagnostics_) {
      residual_norms.reserve(snapshot.observations.size());
    }
    int used = 0;
    int outliers = 0;
    for (const auto& obs : snapshot.observations) {
      if (!obs.valid) {
        continue;
      }
      auto projection = superlivo_b::projectVisualPoint(
          pose, obs.p_world, snapshot.fx, snapshot.fy, snapshot.cx, snapshot.cy);
      if (debug_diagnostics_ && iteration == 0) {
        const auto snapshot_projection = superlivo_b::projectVisualPoint(
            superlivo_b::VisualPose{snapshot.R_wb, snapshot.p_wb, snapshot.R_bc,
                                    snapshot.t_bc},
            obs.p_world, snapshot.fx, snapshot.fy, snapshot.cx, snapshot.cy);
        if (snapshot_projection.valid) {
          snapshot_pose_norms_.push_back(
              (Eigen::Vector2d(obs.uv_observed.x(), obs.uv_observed.y()) -
               Eigen::Vector2d(snapshot_projection.residual.x(),
                               snapshot_projection.residual.y()))
                  .norm());
        }
        const auto raw_projection = superlivo_b::projectVisualPoint(
            superlivo_b::VisualPose{kf_state.pose.R_.cast<double>(),
                                    kf_state.pose.t_.cast<double>(), snapshot.R_bc,
                                    snapshot.t_bc},
            obs.p_world, snapshot.fx, snapshot.fy, snapshot.cx, snapshot.cy);
        if (raw_projection.valid) {
          uncompensated_norms_.push_back(
              (Eigen::Vector2d(obs.uv_observed.x(), obs.uv_observed.y()) -
               Eigen::Vector2d(raw_projection.residual.x(), raw_projection.residual.y()))
                  .norm());
        }
      }
      if (!projection.valid) {
        ++outliers;
        continue;
      }
      const Eigen::Vector2d residual = superlivo_b::visualReprojectionResidual(
          obs.uv_observed.x(), obs.uv_observed.y(), projection);
      const double pixel_norm = residual.norm();
      if (!residual.allFinite() || pixel_norm > 60.0) {
        ++outliers;
        continue;
      }
      const double huber =
          pixel_norm <= 1.0 ? 1.0 : 1.0 / std::max(1.0, pixel_norm);
      const double age_inflation = 1.0 + std::min(1.0, obs.anchor_age_s / 20.0);
      // variance 已包含像素噪声与三维锚点深度/关联误差；不能再退回固定 σ_pix，
      // 否则远处 LiDAR 锚点会被当成精确三维点而获得过高权重。
      const double variance = std::max(0.25, obs.variance) * age_inflation * age_inflation;
      const double w = snapshot.quality * huber / variance;
      const Eigen::Matrix<double, 2, 6> J = projection.jacobian * source_to_current;
      H += w * J.transpose() * J;
      // J = ∂(预测像素)/∂δ，residual = 观测 - 预测。
      // 与 LiDAR 的 HTVr = -Jᵀ·w·error（error=预测-观测）完全一致。
      b += w * J.transpose() * residual;
      if (debug_diagnostics_ && iteration == 0) {
        residual_norms.push_back(pixel_norm);
      }
      ++used;
    }
    if (used < 8 || !H.allFinite() || !b.allFinite()) {
      if (iteration == 0) ++rejected_;
      current_factor_good_ = false;
      return out;
    }
    current_factor_good_ = true;

    // 绝对噪声地板 + 相对当前协方差的整体信息上限。只限制异常大的单帧信息，
    // 不裁剪状态步长；方向上的退化放权由快照 severity 控制。
    const Eigen::MatrixXf P_float = eskf()->GetCov();
    const Eigen::MatrixXd P18 = P_float.cast<double>();
    const Eigen::Matrix<double, 6, 6> P = P18.topLeftCorner<6, 6>();
    const double p_rot = std::max(1e-12, P.block<3, 3>(0, 0).diagonal().maxCoeff());
    const double p_pos = std::max(1e-12, P.block<3, 3>(3, 3).diagonal().maxCoeff());
    const double sev = std::clamp(snapshot.degen_severity, 0.0, 1.0);
    const double ratio = info_ratio_ * (1.0 + 4.0 * sev);
    const double cap_rot = std::min(ratio / p_rot, 1.0 / (rot_sigma_floor_ * rot_sigma_floor_));
    const double cap_pos = std::min(ratio / p_pos, 1.0 / (pos_sigma_floor_ * pos_sigma_floor_));
    const double h_rot = H.block<3, 3>(0, 0).norm();
    const double h_pos = H.block<3, 3>(3, 3).norm();
    double scale = 1.0;
    if (h_rot > cap_rot * std::sqrt(3.0)) scale = std::min(scale, cap_rot * std::sqrt(3.0) / h_rot);
    if (h_pos > cap_pos * std::sqrt(3.0)) scale = std::min(scale, cap_pos * std::sqrt(3.0) / h_pos);
    if (scale < 1.0) {
      H *= scale;
      b *= scale;
    }

    out.valid = true;
    out.stamp = snapshot.stamp;
    out.H = H;
    out.r = b;
    if (iteration == 0) ++applied_;
    last_used_ = used;
    last_outliers_ = outliers;
    last_scale_ = scale;
    last_age_ms_ = 1000.0 * age;
    last_source_residual_px_ = snapshot.source_median_px;
    if (iteration == 0 && !residual_norms.empty()) {
      std::nth_element(residual_norms.begin(),
                       residual_norms.begin() + residual_norms.size() / 2,
                       residual_norms.end());
      last_residual_px_ = residual_norms[residual_norms.size() / 2];
    }
    if (iteration == 0 && debug_diagnostics_) {
      const auto median = [](std::vector<double>& values) {
        if (values.empty()) return 0.0;
        std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
        return values[values.size() / 2];
      };
      last_uncompensated_residual_px_ = median(uncompensated_norms_);
      last_snapshot_pose_residual_px_ = median(snapshot_pose_norms_);
    }
    return out;
  }

  /// 单体化：视觉流水线（裸指针；生命周期由 main 中的 shared_ptr 保证）。
  void setVisualPipeline(superlivo_b::VisualPipeline* pipeline) {
    pipeline_.store(pipeline, std::memory_order_release);
  }

  ~VisualBSuperLIO() {
    setVisualPipeline(nullptr);
    LI2Sup::SuperLIO::setGlobalIterativePoseObservationFn({});
  }

  void setDebugDiagnostics(bool enable) { debug_diagnostics_ = enable; }

  long applied() const { return applied_.load(std::memory_order_relaxed); }
  long rejected() const { return rejected_.load(std::memory_order_relaxed); }
  long stale() const { return stale_.load(std::memory_order_relaxed); }
  long staleFuture() const { return stale_future_.load(std::memory_order_relaxed); }
  long factorFrames() const { return factor_frames_.load(std::memory_order_relaxed); }
  int lastUsed() const { return last_used_.load(std::memory_order_relaxed); }
  int lastOutliers() const { return last_outliers_.load(std::memory_order_relaxed); }
  double lastScale() const { return last_scale_.load(std::memory_order_relaxed); }
  double lastAgeMs() const { return last_age_ms_.load(std::memory_order_relaxed); }
  double lastResidualPx() const { return last_residual_px_.load(std::memory_order_relaxed); }
  double lastSourceResidualPx() const {
    return last_source_residual_px_.load(std::memory_order_relaxed);
  }
  double lastUncompensatedResidualPx() const {
    return last_uncompensated_residual_px_.load(std::memory_order_relaxed);
  }
  double lastSnapshotPoseResidualPx() const {
    return last_snapshot_pose_residual_px_.load(std::memory_order_relaxed);
  }
  double lastPoseTranslationDelta() const {
    return last_pose_dt_m_.load(std::memory_order_relaxed);
  }
  double lastPoseRotationDeltaDeg() const {
    return last_pose_dr_deg_.load(std::memory_order_relaxed);
  }

  /// 每帧结束后的轻量摘要；不再在这里做第二次 ESKF 更新。
  void ExternalObserve() override {}

 protected:
  /// 每帧输出线程取到 OutputData 后调用：位姿 + 世界系点云 + 退化签名。
  /// 等价于旧路径订阅的 /lio/odom、/lio/cloud_world、/lio/degeneracy。
  void onLioOutput(const OutputData& data) override {
    auto* pipeline = pipeline_.load(std::memory_order_acquire);
    if (pipeline == nullptr) {
      return;
    }
    // 位姿：等价于原 lio/odom（pub_odom 仅在非 undistort-only 帧发布）。
    if (!data.is_undistort_only) {
      Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
      T_wl.block<3, 3>(0, 0) = data.state.R.R().cast<double>();
      T_wl.block<3, 1>(0, 3) = data.state.p.cast<double>();
      pipeline->submitOdom(T_wl, data.state.timestamp);
    }

    // 世界系点云：等价于原 lio/cloud_world（undistort-only 帧是雷达系，不能用）。
    if (!data.is_undistort_only && data.has_world_pc && data.world_pc) {
      std::vector<Eigen::Vector3d> points;
      points.reserve(data.world_pc->size());
      for (const auto& p : data.world_pc->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          continue;
        }
        points.emplace_back(p.x, p.y, p.z);
      }
      pipeline->submitWorldCloud(points);
    }

    // 退化签名：等价于原 /lio/degeneracy 话题载荷。
    const DegeneracySnapshot snap = degeneracySnapshot();
    if (snap.ok) {
      superlivo_common::DegeneracySignature sig;
      sig.cond6 = snap.cond;
      sig.cond_t = snap.cond;
      sig.axes = snap.axes;
      sig.active = snap.active;
      const Eigen::Vector3d dir(snap.dir_w.cast<double>());
      sig.dir = dir.norm() > 1e-6 ? dir.normalized() : Eigen::Vector3d::Zero();
      pipeline->submitDegeneracy(sig);
    }
  }

  /// DenseThread 产出全量机体系点云后调用：等价于原 lio/cloud_body_dense。
  /// receive_time（宿主接收墙钟）此处未用，视觉 B 的时钟偏移仍由参数给定。
  void onDenseCloud(const BASIC::CloudPtr& cloud, double stamp,
                    double receive_time) override {
    (void)receive_time;
    auto* pipeline = pipeline_.load(std::memory_order_acquire);
    if (pipeline == nullptr || !cloud) {
      return;
    }
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud->size());
    for (const auto& p : cloud->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      points.emplace_back(p.x, p.y, p.z);
    }
    pipeline->submitBodyCloud(points, stamp);
  }

 private:
  std::atomic<superlivo_b::VisualPipeline*> pipeline_{nullptr};
  std::shared_ptr<superlivo_b::VisualFactorMailbox> mailbox_;
  bool inject_enable_{false};
  double inject_max_dt_{0.2};
  double info_ratio_{1.0};
  double pos_sigma_floor_{0.02};
  double rot_sigma_floor_{0.005};
  std::uint64_t last_sequence_{0};
  superlivo_b::VisualFactorSnapshot current_snapshot_;
  bool current_pose_valid_{false};
  bool current_factor_good_{false};
  superlivo_b::DelayedRelativePose current_relative_;
  std::atomic<long> factor_frames_{0};
  std::atomic<long> applied_{0};
  std::atomic<long> rejected_{0};
  std::atomic<long> stale_{0};
  std::atomic<long> stale_future_{0};
  std::atomic<int> last_used_{0};
  std::atomic<int> last_outliers_{0};
  std::atomic<double> last_scale_{1.0};
  std::atomic<double> last_age_ms_{0.0};
  std::atomic<double> last_residual_px_{0.0};
  std::atomic<double> last_source_residual_px_{0.0};
  std::atomic<double> last_uncompensated_residual_px_{0.0};
  std::atomic<double> last_snapshot_pose_residual_px_{0.0};
  std::atomic<double> last_pose_dt_m_{0.0};
  std::atomic<double> last_pose_dr_deg_{0.0};
  bool debug_diagnostics_{false};
  std::vector<double> uncompensated_norms_;
  std::vector<double> snapshot_pose_norms_;
};

/// 单体化模式的 IO 句柄：外部输入订阅 + 视觉输出发布 + 周期落盘。
struct MonolithVisualIo {
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr cam_odom_sub;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr colored_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr rot_odom_pub;

  rclcpp::TimerBase::SharedPtr save_timer;
  nav_msgs::msg::Path path_msg;
};

/// 把 pipeline 的输出接到唯一节点 wrapper 的发布器上，并订阅外部输入。
/// lio：光度直接法（方案 C）需要图像与相机参数，由图像回调转发。
std::shared_ptr<MonolithVisualIo> setupMonolithIo(
    LI2Sup::ROSWrapper& node, const std::shared_ptr<superlivo_b::VisualPipeline>& pipeline,
    const std::shared_ptr<VisualBSuperLIO>& lio) {
  auto io = std::make_shared<MonolithVisualIo>();
  io->colored_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>(
      "super_livo_visual_b/colored_cloud", rclcpp::SensorDataQoS());
  io->odom_pub = node.create_publisher<nav_msgs::msg::Odometry>(
      "super_livo_visual_b/odom", rclcpp::SensorDataQoS());
  io->path_pub = node.create_publisher<nav_msgs::msg::Path>(
      "super_livo_visual_b/path", rclcpp::SensorDataQoS());
  io->rot_odom_pub = node.create_publisher<nav_msgs::msg::Odometry>(
      "super_livo_visual_b/odom_rot_refined", rclcpp::SensorDataQoS());
  io->path_msg.header.frame_id = "world";

  // ---- 彩色点云输出 ----
  auto colored_pub = io->colored_pub;
  pipeline->setColoredCloudCallback(
      [colored_pub](const std::vector<colorizer::ColoredPoint>& points, double stamp) {
        pcl::PointCloud<pcl::PointXYZRGB> cloud;
        cloud.reserve(points.size());
        const auto clamp_u8 = [](float v) {
          return static_cast<std::uint8_t>(std::clamp(v, 0.0F, 255.0F));
        };
        for (const auto& cp : points) {
          pcl::PointXYZRGB p;
          p.x = cp.xyz.x();
          p.y = cp.xyz.y();
          p.z = cp.xyz.z();
          p.r = clamp_u8(cp.rgb.x());
          p.g = clamp_u8(cp.rgb.y());
          p.b = clamp_u8(cp.rgb.z());
          cloud.push_back(p);
        }
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(cloud, msg);
        msg.header.stamp = toRosStamp(stamp);
        // 点仍在 LiDAR 系；Super-LIO 名义上把该坐标系叫 "imu"。
        msg.header.frame_id = "imu";
        colored_pub->publish(msg);
      });

  // ---- 位姿 + 轨迹输出 ----
  auto odom_pub = io->odom_pub;
  auto path_pub = io->path_pub;
  pipeline->setOdomCallback([io, odom_pub, path_pub](const Eigen::Matrix4d& T_wl,
                                                     double stamp) {
    const auto ros_stamp = toRosStamp(stamp);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = ros_stamp;
    odom.header.frame_id = "world";
    odom.child_frame_id = "lidar";
    odom.pose.pose.position.x = T_wl(0, 3);
    odom.pose.pose.position.y = T_wl(1, 3);
    odom.pose.pose.position.z = T_wl(2, 3);
    const Eigen::Quaterniond q(T_wl.block<3, 3>(0, 0));
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    io->path_msg.header.stamp = ros_stamp;
    io->path_msg.poses.push_back(pose);
    path_pub->publish(io->path_msg);
  });

  // ---- 旋转精修通道（rot_refine.enable=false 时不会触发） ----
  auto rot_odom_pub = io->rot_odom_pub;
  pipeline->setRotRefinedOdomCallback([rot_odom_pub](const Eigen::Matrix4d& T_wl,
                                                     double stamp) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = toRosStamp(stamp);
    odom.header.frame_id = "world";
    odom.child_frame_id = "lidar";
    odom.pose.pose.position.x = T_wl(0, 3);
    odom.pose.pose.position.y = T_wl(1, 3);
    odom.pose.pose.position.z = T_wl(2, 3);
    const Eigen::Quaterniond q(T_wl.block<3, 3>(0, 0));
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    rot_odom_pub->publish(odom);
  });

  const auto logger = node.get_logger();
  pipeline->setLogCallback(
      [logger](superlivo_b::VisualPipeline::LogLevel level, const std::string& msg) {
        switch (level) {
          case superlivo_b::VisualPipeline::LogLevel::kInfo:
            RCLCPP_INFO(logger, "%s", msg.c_str());
            break;
          case superlivo_b::VisualPipeline::LogLevel::kWarn:
            RCLCPP_WARN(logger, "%s", msg.c_str());
            break;
          case superlivo_b::VisualPipeline::LogLevel::kError:
            RCLCPP_ERROR(logger, "%s", msg.c_str());
            break;
        }
      });

  // ---- 图像订阅（外部输入，仍走 ROS） ----
  const std::string image_topic =
      getOrDeclare<std::string>(node, "image_topic", "/left_camera/image");
  const bool image_qos_reliable = getOrDeclare<bool>(node, "image.qos_reliable", true);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group =
      node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto image_qos = image_qos_reliable
                       ? rclcpp::QoS(rclcpp::KeepLast(10)).reliable()
                       : rclcpp::QoS(rclcpp::SensorDataQoS());
  const auto image_logger = node.get_logger();
  io->image_sub = node.create_subscription<sensor_msgs::msg::Image>(
      image_topic, image_qos,
      [pipeline, lio, image_logger](const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        const double img_stamp = rclcpp::Time(msg->header.stamp).seconds();
        try {
          // 轻量传递：bgr8 消息零拷贝，直接构造引用消息内存的浅拷贝 Mat，
          // 把消息 ConstSharedPtr 作为 keepalive 交给 pipeline（随事件消费完释放）；
          // 其他编码退化为一次 toCvCopy（Mat 自有缓冲，无需 keepalive）。
          if (msg->encoding == sensor_msgs::image_encodings::BGR8) {
            cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         CV_8UC3, const_cast<uint8_t*>(msg->data.data()), msg->step);
            pipeline->submitImage(view, img_stamp, msg);
          } else {
            const cv_bridge::CvImagePtr cv_ptr =
                cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            if (!cv_ptr || cv_ptr->image.empty()) {
              return;
            }
            pipeline->submitImage(cv_ptr->image,
                                  img_stamp);
          }
        } catch (const cv_bridge::Exception& e) {
          static rclcpp::Clock throttle_clock;
          RCLCPP_WARN_THROTTLE(image_logger, throttle_clock, 5000,
                               "cv_bridge 转换失败: %s", e.what());
        }
      },
      sub_options);

  // ---- IMU 订阅（外部输入） ----
  const std::string imu_topic = getOrDeclare<std::string>(node, "imu_topic", "/livox/imu");
  io->imu_sub = node.create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      [pipeline](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        const Eigen::Vector3d acc(msg->linear_acceleration.x,
                                  msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        const Eigen::Vector3d gyro(msg->angular_velocity.x,
                                   msg->angular_velocity.y,
                                   msg->angular_velocity.z);
        pipeline->submitImu(acc, gyro, rclcpp::Time(msg->header.stamp).seconds());
      });

  // ---- 可选：独立相机位姿源（color.cam_odom_topic） ----
  const std::string cam_odom_topic =
      getOrDeclare<std::string>(node, "color.cam_odom_topic", "");
  if (!cam_odom_topic.empty()) {
    io->cam_odom_sub = node.create_subscription<nav_msgs::msg::Odometry>(
        cam_odom_topic, rclcpp::SensorDataQoS(),
        [pipeline](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
          const auto& pose = msg->pose.pose;
          Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x,
                               pose.orientation.y, pose.orientation.z);
          if (q.norm() < 1e-9) {
            return;
          }
          q.normalize();
          Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
          T_wl.block<3, 3>(0, 0) = q.toRotationMatrix();
          T_wl(0, 3) = pose.position.x;
          T_wl(1, 3) = pose.position.y;
          T_wl(2, 3) = pose.position.z;
          pipeline->submitCamOdom(T_wl, rclcpp::Time(msg->header.stamp).seconds());
        });
  }

  // ---- 周期性彩色地图落盘 ----
  const double save_interval =
      getOrDeclare<double>(node, "pcd.save_interval_sec", 30.0);
  if (save_interval > 0.0) {
    io->save_timer = node.create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(save_interval)),
        [pipeline]() { pipeline->requestSaveColoredMap(); },
        node.getReportCallbackGroup());
  }

  return io;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  // 先声明 pipeline 容器：保证它晚于 lio 析构（lio 内持裸指针）。
  std::shared_ptr<superlivo_b::VisualPipeline> pipeline;

  // ---- Super-LIO 主干（公共库）------------------------------------------
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>();
  auto lio = std::make_shared<VisualBSuperLIO>();
  lio->setROSWrapper(wrapper);
  wrapper->setSuperLIO(lio);
  lio->init();

  // ---- 视觉支路开关 ------------------------------------------------------
  const bool embed_visual =
      getOrDeclare<bool>(*wrapper, "embed", true);
  // super_livo_visual.inject：是否把视觉约束经 ExternalObserve() 写回 ESKF。
  const bool inject_visual =
      getOrDeclare<bool>(*wrapper, "inject", true);
  const double inject_max_dt =
      getOrDeclare<double>(*wrapper, "inject_max_dt", 0.2);
  const double info_ratio = getOrDeclare<double>(*wrapper, "est.visual_info_ratio", 3.0);
  const double pos_floor =
      getOrDeclare<double>(*wrapper, "est.visual_pos_sigma_floor", 0.01);
  const double rot_floor =
      getOrDeclare<double>(*wrapper, "est.visual_rot_sigma_floor", 0.005);
  const bool debug_app = getOrDeclare<bool>(*wrapper, "debug.enable", false);
  lio->setDebugDiagnostics(debug_app);

  std::shared_ptr<superlivo_b::VisualFactorMailbox> factor_mailbox;
  if (embed_visual && inject_visual) {
    factor_mailbox = std::make_shared<superlivo_b::VisualFactorMailbox>();
  }
  lio->setVisualFactorMailbox(factor_mailbox, factor_mailbox != nullptr, inject_max_dt,
                              info_ratio, pos_floor, rot_floor);
  if (factor_mailbox) {
    LI2Sup::SuperLIO::setGlobalIterativePoseObservationFn(
        [lio](const LI2Sup::ESKF::KFState& state, int iteration) {
          return lio->computeVisualFactor(state, iteration);
        });
  }

  std::shared_ptr<MonolithVisualIo> io;
  if (!embed_visual) {
    RCLCPP_INFO(wrapper->get_logger(),
                "super_livo_visual.embed=false：只运行纯 LIO");
  } else {
    RosParamSource param_source(*wrapper);
    // 标定源覆盖：camera_intrinsic.yaml 内参 + FAST-Calib 外参优先于数据集 yaml。
    const auto calib = loadCalibrationOverlay(*wrapper);
    CalibrationOverlayParamSource overlay_source(param_source, calib);
    pipeline =
        std::make_shared<superlivo_b::VisualPipeline>(overlay_source, factor_mailbox);
    io = setupMonolithIo(*wrapper, pipeline, lio);
    lio->setVisualPipeline(pipeline.get());
    RCLCPP_INFO(wrapper->get_logger(),
                "Super-LIO → VisualPipeline 进程内直连（无 DDS）");
  }

  // process 定时器使用独立回调组，与 IMU/lidar 回调并行
  auto process_timer = wrapper->create_wall_timer(
      std::chrono::milliseconds(2),
      [lio]() { lio->process(); },
      wrapper->getProcessCallbackGroup());

  // 1Hz 周期任务：看门狗 + 60s 性能窗口；注入统计仅随 debug.enable 输出。
  auto report_timer = wrapper->create_wall_timer(
      std::chrono::seconds(1), [lio, factor_mailbox, debug_app]() {
        lio->periodicTimeReport();
        if (debug_app && factor_mailbox) {
          const auto stats = factor_mailbox->stats();
          RCLCPP_INFO(rclcpp::get_logger("visual_b_app"),
                      "[视觉因子] 生成=%lu 取用=%lu 覆盖=%lu 生效=%ld 拒绝=%ld "
                      "过期=%ld(超前=%ld) | used=%d 外点=%d 源/快照位姿/补偿/未补偿=%.1f/%.1f/%.1f/%.1fpx "
                      "scale=%.4f age=%.0fms | 源-当前运动 dt=%.3fm dr=%.2f°",
                      static_cast<unsigned long>(stats.pushed),
                      static_cast<unsigned long>(stats.consumed),
                      static_cast<unsigned long>(stats.overwritten), lio->applied(),
                      lio->rejected(), lio->stale(), lio->staleFuture(), lio->lastUsed(),
                      lio->lastOutliers(), lio->lastSourceResidualPx(),
                      lio->lastSnapshotPoseResidualPx(), lio->lastResidualPx(),
                      lio->lastUncompensatedResidualPx(), lio->lastScale(), lio->lastAgeMs(),
                      lio->lastPoseTranslationDelta(), lio->lastPoseRotationDeltaDeg());
        }
      }, wrapper->getReportCallbackGroup());

  rclcpp::on_shutdown([lio, pipeline]() {
    lio->printTimeRecord();
    if (pipeline) {
      // 先排空队列，再**同步**停机落盘：退出时的保存不能交给异步 save 线程，
      // 长序列的大图还没写完进程就退出了，线程被杀、产物全部丢失。
      pipeline->flush();
      pipeline->shutdownAndSave();
      RCLCPP_INFO(rclcpp::get_logger("visual_b_app"), "[彩色统计] %s",
                  pipeline->statsString().c_str());
    }
  });

  // 多线程执行器：IMU / LiDAR / process / 报告 / 视觉各占一线程。
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 6);
  executor.add_node(wrapper);
  executor.spin();

  // 先停住可能回调到派生对象的全局钩子，再断开视觉 pipeline。
  // wrapper 与 lio 互相持有 shared_ptr，不能依赖析构顺序清理这些裸连接。
  LI2Sup::SuperLIO::setGlobalIterativePoseObservationFn({});
  lio->setVisualPipeline(nullptr);
  if (factor_mailbox) {
    const auto stats = factor_mailbox->stats();
    RCLCPP_INFO(rclcpp::get_logger("visual_b_app"),
                "[视觉因子最终] 生成=%lu 取用=%lu 覆盖=%lu 生效=%ld 拒绝=%ld 过期=%ld(超前=%ld)",
                static_cast<unsigned long>(stats.pushed),
                static_cast<unsigned long>(stats.consumed),
                static_cast<unsigned long>(stats.overwritten), lio->applied(), lio->rejected(),
                lio->stale(), lio->staleFuture());
  }

  // 兜底：shutdown 钩子挂在全局 context 上，与主线程的退出时序不保证有序
  // （实测两者可能并发）。这里再同步保存一次；shutdownAndSave() 幂等且
  // 会让后到者阻塞到落盘完成，确保进程退出前文件已经写好。
  if (pipeline) {
    pipeline->shutdownAndSave();
  }

  rclcpp::shutdown();
  return 0;
}
