#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "fast_livo_split_msgs/msg/visual_factor.hpp"

namespace fast_livo_split {

struct ReprojectionModel {
  Eigen::Isometry3d T_wb{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_bc{Eigen::Isometry3d::Identity()};
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
};

struct ReprojectionResult {
  bool valid{false};
  std::string reason;
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  // residual = observed - predicted pixels.
  Eigen::Vector2d residual{Eigen::Vector2d::Zero()};
  // J_proj = d(predicted pixel) / d([body right-rotation, body world-position additive]).
  // For a fixed world point, translation derivative has the opposite sign to
  // d(projection)/d(p_world).
  Eigen::Matrix<double, 2, 6> J_proj{Eigen::Matrix<double, 2, 6>::Zero()};
  Eigen::Vector3d p_c{Eigen::Vector3d::Zero()};
};

inline Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return S;
}

// FL2 error state is [right-body rotation perturbation, world-frame additive
// position perturbation], not an SE(3) twist with a body-frame translation.
// For a fixed relative motion A, T_i = T_h * A. A host perturbation changes
// the image-time error by M * [dtheta_h, dp_h]:
//   dtheta_i = R_a^T dtheta_h
//   dp_i     = dp_h - (p_i - p_h) x (R_h dtheta_h).
// All quantities are evaluated at the current host prior. This lets an old
// image-time residual update the host state without treating T_i as T_h.
inline Eigen::Matrix<double, 6, 6> imageErrorFromHostPerturbation(
    const Eigen::Isometry3d& T_h, const Eigen::Isometry3d& T_i) {
  Eigen::Matrix<double, 6, 6> M = Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Matrix3d R_h = T_h.linear();
  const Eigen::Matrix3d R_a = R_h.transpose() * T_i.linear();
  M.block<3, 3>(0, 0) = R_a.transpose();
  M.block<3, 3>(3, 0) = -skew(T_i.translation() - T_h.translation()) * R_h;
  return M;
}

inline ReprojectionResult reproject(const Eigen::Vector3d& p_w,
                                    const Eigen::Vector2d& observed,
                                    const ReprojectionModel& model,
                                    double min_depth = 0.05) {
  ReprojectionResult out;
  if (!p_w.allFinite() || !observed.allFinite() ||
      !model.T_wb.matrix().allFinite() || !model.T_bc.matrix().allFinite() ||
      !(model.fx > 0.0) || !(model.fy > 0.0)) {
    out.reason = "non_finite_or_camera";
    return out;
  }

  const Eigen::Isometry3d T_cw = model.T_bc.inverse() * model.T_wb.inverse();
  const Eigen::Vector3d p_c = T_cw * p_w;
  out.p_c = p_c;
  if (!p_c.allFinite() || p_c.z() <= min_depth) {
    out.reason = "behind_camera_or_invalid_depth";
    return out;
  }

  const double inv_z = 1.0 / p_c.z();
  out.uv.x() = model.fx * p_c.x() * inv_z + model.cx;
  out.uv.y() = model.fy * p_c.y() * inv_z + model.cy;
  if (!out.uv.allFinite()) {
    out.reason = "projection_non_finite";
    return out;
  }
  out.residual = observed - out.uv;

  Eigen::Matrix<double, 2, 3> J_dpi = Eigen::Matrix<double, 2, 3>::Zero();
  J_dpi(0, 0) = model.fx * inv_z;
  J_dpi(0, 2) = -model.fx * p_c.x() * inv_z * inv_z;
  J_dpi(1, 1) = model.fy * inv_z;
  J_dpi(1, 2) = -model.fy * p_c.y() * inv_z * inv_z;

  const Eigen::Matrix3d R_wb = model.T_wb.linear();
  const Eigen::Matrix3d R_bc = model.T_bc.linear();
  const Eigen::Matrix3d R_cw = R_bc.transpose() * R_wb.transpose();
  const Eigen::Vector3d q_i = R_wb.transpose() * (p_w - model.T_wb.translation());

  // R_wb <- R_wb * Exp(dtheta): q_i' = Exp(-dtheta) q_i, and
  // d(-skew(dtheta) q_i)/dtheta = skew(q_i).
  out.J_proj.block<2, 3>(0, 0) = J_dpi * R_bc.transpose() * skew(q_i);
  // p_wb <- p_wb + dp_w; the fixed world point moves oppositely in camera.
  out.J_proj.block<2, 3>(0, 3) = -J_dpi * R_cw;
  out.valid = out.J_proj.allFinite() && out.residual.allFinite();
  if (!out.valid) out.reason = "jacobian_non_finite";
  return out;
}

struct FactorGateConfig {
  double max_age_s{0.20};
  double max_residual_px{60.0};
  int min_observations{8};
  double min_variance{0.25};
  double max_information{1e12};
  // B's snapshot.quality already contains its source Huber. Recomputing Huber
  // at a different linearization point is optional; source Huber reuse avoids
  // twice robustness downweighting for delayed B factors.
  bool reuse_source_huber{false};
  // Recompute Huber at the current relinearized residual. In this mode the
  // exported obs.weight is not multiplied again; msg.quality remains outer weight.
  bool recompute_huber{false};
  // Huber transition in pixels. With the default 1.0, the historical
  // 1/max(1, residual_px) behavior is unchanged.
  double huber_delta_px{1.0};
  bool anchor_age_inflation{false};
  double anchor_age_scale_s{20.0};
  double max_age_inflation{1.0};
  // Relative map/association inconsistency filter. Zero disables it.
  // An observation is suppressed when its residual exceeds the frame median
  // by more than max(min_excess_px, mad_scale * robust_sigma).
  double relative_outlier_min_excess_px{0.0};
  double relative_outlier_mad_scale{6.0};
};

struct FactorGateStats {
  uint64_t received{0}, accepted{0}, stale{0}, invalid{0}, insufficient{0},
      outliers{0}, non_finite{0};
};

inline bool factorFresh(double stamp, double host_stamp, double max_age_s) {
  return std::isfinite(stamp) && std::isfinite(host_stamp) &&
         std::abs(host_stamp - stamp) <= max_age_s;
}

// Latest-only bounded mailbox. A newer factor overwrites an unconsumed one.
template <typename T>
class LatestFactorMailbox {
 public:
  void push(T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_value_ && !consumed_) ++overwritten_;
    latest_ = std::move(value);
    has_value_ = true;
    consumed_ = false;
    ++pushed_;
  }

  bool consumeLatest(uint64_t& last_sequence, T& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_value_ || consumed_) return false;
    const uint64_t sequence = factorSequence(latest_);
    if (sequence != 0 && sequence == last_sequence) return false;
    out = latest_;
    consumed_ = true;
    last_sequence = sequence;
    ++consumed_count_;
    return true;
  }

  struct Stats { uint64_t pushed, consumed, overwritten; };
  Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {pushed_, consumed_count_, overwritten_};
  }

 private:
  static uint64_t factorSequence(const T& value) {
    if constexpr (std::is_same_v<T, fast_livo_split_msgs::msg::VisualFactor>) {
      return value.sequence;
    } else {
      (void)value;
      return 0;
    }
  }

  mutable std::mutex mutex_;
  T latest_{};
  bool has_value_{false};
  bool consumed_{false};
  uint64_t pushed_{0}, consumed_count_{0}, overwritten_{0};
};

}  // namespace fast_livo_split
