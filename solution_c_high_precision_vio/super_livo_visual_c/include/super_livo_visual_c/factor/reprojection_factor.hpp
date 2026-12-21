// ============================================================================
// 方案 C · host-LIO 锚定的稀疏重投影因子（无 Super-LIO 依赖）
// ----------------------------------------------------------------------------
// 地标在 host 相机系由单位射线 bearing 与逆深度 rho 参数化。host 时刻的 LIO
// 位姿把该点固定到 LIO 世界；当前 IMU 位姿是唯一优化变量。因此本因子不需要
// visual_c 世界到 LIO 世界的 Sim3，也不把整条 VIO 轨迹当作绝对观测。
//
// 约定：T_wi 为 IMU<-world 的逆写法中的 camera-to-world，即 p_w=T_wi*p_i；
// T_ic 为相机在 IMU 系中的位姿，p_c=R_ic^T*(p_i-t_ic)。
// 当前位姿右/体扰动：R_wi'=R_wi*Exp(dθ), t_wi'=t_wi+R_wi*dp。
// ============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_c {

struct ReprojectionObservation {
  double stamp{0.0};       // 目标/观测输出时间（与当前 LIO 状态同时间域）
  double host_stamp{0.0};  // host KF 时间，用于查询固定的 host LIO 位姿
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};  // rectified pixel
  Eigen::Vector3d bearing{Eigen::Vector3d::UnitZ()};  // host camera unit ray
  double rho{0.0};         // inverse radial distance: p_c=bearing/rho [1/m]
  double quality{-1.0};    // [0,1] when available; negative = not evaluated
  bool scale_valid{false}; // true only with validated metric geometry/depth
  bool depth_valid{true};  // false when an external metric depth source misses
  std::uint64_t generation{0};  // C map generation for reset-safe retries
  std::string depth_source;     // empty = legacy/unreported
  std::int64_t landmark_id{0};
};

struct FactorSnapshot {
  double stamp{0.0};
  bool tracking_valid{false};
  bool scale_valid{false};
  bool metric_anchored{false};
  std::uint64_t sequence{0};
  std::uint64_t generation{0};
  std::uint64_t lio_generation{0};
  Eigen::Isometry3d T_w_i{Eigen::Isometry3d::Identity()};
  // Extrinsic used to create this snapshot's host rays. Metric retries must
  // keep it even if the live LIO extrinsic changes before publication.
  Eigen::Isometry3d T_i_c{Eigen::Isometry3d::Identity()};
  std::vector<ReprojectionObservation> observations;
};

struct ReprojectionGateOptions {
  double max_age_s{0.20};       // 当前 LIO 时刻 - obs.stamp 上限
  double max_future_s{0.02};    // 允许的轻微未来时间；更大视为乱序/时钟异常
  double min_quality{0.2};
  double min_depth_m{0.4};
  double max_depth_m{30.0};
  double min_camera_z_m{0.2};
  double image_margin_px{2.0};
  double max_residual_px{80.0};
  double huber_delta_px{8.0};
  double min_huber_weight{1e-3};
  bool check_image_bounds{true};
  int image_width{640};
  int image_height{512};
};

struct ReprojectionGateStats {
  std::uint64_t total{0};
  std::uint64_t accepted{0};
  std::map<std::string, std::uint64_t> rejected;

  void reset() {
    total = accepted = 0;
    rejected.clear();
  }
  void reject(const std::string& reason) { ++rejected[reason]; }
  std::uint64_t count(const std::string& reason) const {
    const auto it = rejected.find(reason);
    return it == rejected.end() ? 0 : it->second;
  }
};

struct ReprojectionFactor {
  bool accepted{false};
  std::string reason{"not_evaluated"};
  ReprojectionObservation observation;
  Eigen::Vector2d predicted_uv{Eigen::Vector2d::Zero()};
  Eigen::Vector2d residual{Eigen::Vector2d::Zero()};  // predicted - measured
  Eigen::Matrix<double, 2, 6> jacobian{Eigen::Matrix<double, 2, 6>::Zero()};
  double depth_m{0.0};
  double huber_weight{1.0};
};

inline bool allFiniteIsometry(const Eigen::Isometry3d& T) {
  return T.matrix().allFinite();
}

/// Evaluate p_c and rectified pinhole projection for a fixed host anchor.
/// jacobian (optional) is d(uv)/d[dθ_i, dp_i] at the current IMU pose.
inline bool evaluateHostAnchoredReprojection(
    const Eigen::Isometry3d& T_wi,
    const Eigen::Isometry3d& T_wi_host,
    const Eigen::Isometry3d& T_i_c,
    const Eigen::Vector3d& bearing,
    double rho,
    double fx,
    double fy,
    double cx,
    double cy,
    Eigen::Vector2d& predicted_uv,
    Eigen::Matrix<double, 2, 6>* jacobian = nullptr,
    Eigen::Vector3d* p_c_out = nullptr,
    double min_camera_z = 0.2) {
  if (!allFiniteIsometry(T_wi) || !allFiniteIsometry(T_wi_host) ||
      !allFiniteIsometry(T_i_c) || !bearing.allFinite() ||
      !std::isfinite(rho) || !std::isfinite(fx) || !std::isfinite(fy) ||
      !std::isfinite(cx) || !std::isfinite(cy)) {
    return false;
  }
  const double bearing_norm = bearing.norm();
  if (!(bearing_norm > 1e-12) || !(rho > 1e-9)) return false;

  const Eigen::Vector3d p_h = bearing / bearing_norm / rho;
  const Eigen::Isometry3d T_wc_host = T_wi_host * T_i_c;
  const Eigen::Vector3d p_w = T_wc_host * p_h;

  const Eigen::Matrix3d R_wi = T_wi.linear();
  const Eigen::Vector3d t_wi = T_wi.translation();
  const Eigen::Vector3d p_i = R_wi.transpose() * (p_w - t_wi);
  const Eigen::Matrix3d R_ic = T_i_c.linear();
  const Eigen::Vector3d t_ic = T_i_c.translation();
  const Eigen::Vector3d p_c = R_ic.transpose() * (p_i - t_ic);
  if (p_c_out != nullptr) *p_c_out = p_c;
  if (!(p_c.z() >= min_camera_z) || !p_c.allFinite()) return false;

  const double x = p_c.x();
  const double y = p_c.y();
  const double z = p_c.z();
  const double iz = 1.0 / z;
  predicted_uv.x() = fx * x * iz + cx;
  predicted_uv.y() = fy * y * iz + cy;
  if (!predicted_uv.allFinite()) return false;

  if (jacobian != nullptr) {
    Eigen::Matrix<double, 2, 3> d_uv_d_pc;
    d_uv_d_pc << fx * iz, 0.0, -fx * x * iz * iz,
                 0.0, fy * iz, -fy * y * iz * iz;
    // dp_i/dθ_i = skew(p_i), dp_i/dp_i = -I; p_c=R_ic^T(p_i-t_ic).
    Eigen::Matrix<double, 3, 6> d_pc_d_xi;
    const Eigen::Vector3d w = p_i;
    Eigen::Matrix3d skew_p_i;
    skew_p_i << 0.0, -w.z(), w.y(),
                w.z(), 0.0, -w.x(),
                -w.y(), w.x(), 0.0;
    d_pc_d_xi.block<3, 3>(0, 0) = R_ic.transpose() * skew_p_i;
    d_pc_d_xi.block<3, 3>(0, 3) = -R_ic.transpose();
    *jacobian = d_uv_d_pc * d_pc_d_xi;
  }
  return true;
}

/// Validate, linearize and robustly weight one observation.  The host pose is
/// supplied by the caller only when its timestamp is on the same LIO timeline.
inline ReprojectionFactor gateAndLinearizeReprojection(
    const ReprojectionObservation& obs,
    const Eigen::Isometry3d& T_wi_current,
    const Eigen::Isometry3d& T_wi_host,
    bool host_pose_valid,
    const Eigen::Isometry3d& T_i_c,
    double current_stamp,
    double fx,
    double fy,
    double cx,
    double cy,
    const ReprojectionGateOptions& opt,
    ReprojectionGateStats* stats = nullptr) {
  ReprojectionFactor out;
  out.observation = obs;
  if (stats != nullptr) ++stats->total;

  auto reject = [&](const std::string& reason) {
    out.accepted = false;
    out.reason = reason;
    if (stats != nullptr) stats->reject(reason);
    return out;
  };

  if (!std::isfinite(obs.stamp) || !std::isfinite(obs.host_stamp) ||
      !std::isfinite(current_stamp) || !obs.uv.allFinite() ||
      !obs.bearing.allFinite() || !std::isfinite(obs.rho) ||
      !std::isfinite(obs.quality) || !allFiniteIsometry(T_wi_current) ||
      !allFiniteIsometry(T_i_c)) {
    return reject("nan_or_nonfinite");
  }
  const double age = current_stamp - obs.stamp;
  if (age > opt.max_age_s) return reject("stale");
  if (age < -opt.max_future_s) return reject("future_or_out_of_order");
  if (!host_pose_valid || !allFiniteIsometry(T_wi_host)) {
    return reject("host_pose_unavailable");
  }
  if (obs.quality >= 0.0 && obs.quality < opt.min_quality) {
    return reject("low_quality");
  }
  if (!obs.depth_valid) return reject("metric_depth_unavailable");
  if (!obs.scale_valid) return reject("scale_invalid");

  const double depth = obs.bearing.normalized().z() /
                       std::max(obs.rho, 1e-12);
  if (!(obs.rho > 1e-9) || !std::isfinite(depth) ||
      depth < opt.min_depth_m || depth > opt.max_depth_m) {
    return reject("invalid_scale_or_depth");
  }
  out.depth_m = depth;

  Eigen::Vector3d p_c = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 2, 6> J;
  if (!evaluateHostAnchoredReprojection(
          T_wi_current, T_wi_host, T_i_c, obs.bearing, obs.rho,
          fx, fy, cx, cy, out.predicted_uv, &J, &p_c, opt.min_camera_z_m)) {
    if (p_c.allFinite() && p_c.z() < opt.min_camera_z_m) {
      return reject("behind_or_too_close_camera");
    }
    return reject("projection_nonfinite");
  }
  if (opt.check_image_bounds) {
    const double u = out.predicted_uv.x();
    const double v = out.predicted_uv.y();
    if (u < opt.image_margin_px || v < opt.image_margin_px ||
        u > opt.image_width - 1 - opt.image_margin_px ||
        v > opt.image_height - 1 - opt.image_margin_px) {
      return reject("outside_image");
    }
  }

  out.residual = out.predicted_uv - obs.uv;
  const double rnorm = out.residual.norm();
  if (!std::isfinite(rnorm)) return reject("nan_or_nonfinite");
  if (rnorm > opt.max_residual_px) return reject("large_residual");

  out.huber_weight = 1.0;
  if (rnorm > opt.huber_delta_px && rnorm > 1e-12) {
    out.huber_weight = std::max(opt.min_huber_weight, opt.huber_delta_px / rnorm);
  }
  out.jacobian = J;
  out.accepted = true;
  out.reason = "accepted";
  if (stats != nullptr) ++stats->accepted;
  return out;
}

}  // namespace superlivo_c
