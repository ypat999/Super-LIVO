// ============================================================================
// 方案 C · LIO 位姿历史与视觉因子组装（不依赖 Super-LIO 头文件）
// ============================================================================
#pragma once

#include <algorithm>
#include <deque>
#include <mutex>
#include <vector>

#include "super_livo_visual_c/factor/reprojection_factor.hpp"

namespace superlivo_c {

class LioPoseHistory {
 public:
  explicit LioPoseHistory(double keep_s = 30.0) : keep_s_(keep_s) {}

  void add(double stamp, const Eigen::Isometry3d& T_wi) {
    if (!std::isfinite(stamp) || !allFiniteIsometry(T_wi)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!history_.empty() && stamp < history_.back().stamp) {
      // Out-of-order LIO output must not corrupt the interpolation interval.
      ++out_of_order_;
      return;
    }
    if (!history_.empty() && std::abs(stamp - history_.back().stamp) < 1e-6) {
      history_.back().T_wi = T_wi;
      return;
    }
    history_.push_back({stamp, T_wi});
    while (history_.size() > 2 && history_.front().stamp < stamp - keep_s_) {
      history_.pop_front();
    }
  }

  bool interpolate(double stamp, Eigen::Isometry3d& T_wi,
                   bool clamp_to_endpoints = false) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (history_.empty()) return false;
    if (clamp_to_endpoints && stamp <= history_.front().stamp) {
      T_wi = history_.front().T_wi;
      return true;
    }
    if (clamp_to_endpoints && stamp >= history_.back().stamp) {
      T_wi = history_.back().T_wi;
      return true;
    }
    if (history_.size() < 2 || stamp < history_.front().stamp ||
        stamp > history_.back().stamp) {
      return false;
    }
    const auto it = std::lower_bound(
        history_.begin(), history_.end(), stamp,
        [](const PoseStamped& p, double t) { return p.stamp < t; });
    if (it == history_.begin()) {
      T_wi = it->T_wi;
      return true;
    }
    const auto j = it;
    const auto i = std::prev(it);
    const double dt = j->stamp - i->stamp;
    const double a = dt < 1e-12 ? 0.0 : std::clamp((stamp - i->stamp) / dt, 0.0, 1.0);
    T_wi.translation() = (1.0 - a) * i->T_wi.translation() + a * j->T_wi.translation();
    const Eigen::Quaterniond q0(i->T_wi.linear());
    Eigen::Quaterniond q1(j->T_wi.linear());
    if (q0.dot(q1) < 0.0) q1.coeffs() = -q1.coeffs();
    T_wi.linear() = q0.slerp(a, q1).toRotationMatrix();
    return allFiniteIsometry(T_wi);
  }

  std::uint64_t outOfOrder() const { return out_of_order_; }

 private:
  struct PoseStamped {
    double stamp;
    Eigen::Isometry3d T_wi;
  };
  mutable std::mutex mutex_;
  std::deque<PoseStamped> history_;
  double keep_s_;
  std::uint64_t out_of_order_{0};
};

struct LioBridgeOptions {
  bool enabled{false};
  double max_snapshot_age_s{0.20};
  int min_observations{20};
  int max_factors_per_update{120};
  double information_per_pixel{1.0 / 4.0};  // σ_px=2 → 1/σ²
  double max_total_information{200.0};
  double max_pose_correction{0.20};         // m, diagnostic sanity cap
  double max_rotation_correction_deg{2.0};
  /// Optional metric depth override in the HOST camera frame. The caller may
  /// supply LIO-scan depth at obs.uv/host_stamp. rho remains the VIO ray and
  /// only its inverse depth is replaced. No fallback to VIO depth is allowed
  /// when the caller explicitly requests LIO depth.
  bool use_external_host_depth{false};
  ReprojectionGateOptions gate;
};

struct LinearizedVisualFactor {
  struct Item {
    ReprojectionObservation observation;
    double sqrt_information{1.0};
  };
  bool valid{false};
  int used{0};
  int candidates{0};
  double current_stamp{0.0};
  std::vector<Item> items;
  Eigen::Matrix<double, 18, 18> H{Eigen::Matrix<double, 18, 18>::Zero()};
  Eigen::Vector<double, 18> b{Eigen::Vector<double, 18>::Zero()};
  ReprojectionGateStats stats;
};

/// Build a full-state H/b for ESKF::UpdateObserveFull. Rotation follows
/// R<-R Exp(dθ), but ESKF position error is WORLD-additive p+=dp_w, whereas the
/// factor Jacobian's translation block is body perturb dp_i. Therefore the
/// position columns are R_wi * J_body_pos. All other state columns are zero.
inline LinearizedVisualFactor buildLioVisualFactor(
    const FactorSnapshot& snapshot,
    const LioPoseHistory& history,
    const Eigen::Isometry3d& T_wi_current,
    double current_stamp,
    const Eigen::Isometry3d& T_i_c,
    double fx, double fy, double cx, double cy,
    const LioBridgeOptions& opt) {
  LinearizedVisualFactor out;
  out.current_stamp = current_stamp;
  if (!opt.enabled) {
    out.stats.reject("disabled");
    return out;
  }
  ++out.stats.total;
  out.candidates = static_cast<int>(snapshot.observations.size());
  if (!snapshot.tracking_valid) {
    out.stats.reject("tracking_invalid");
    return out;
  }
  if (!snapshot.scale_valid && !opt.use_external_host_depth) {
    out.stats.reject("scale_invalid");
    return out;
  }
  if (snapshot.observations.size() < static_cast<size_t>(opt.min_observations)) {
    out.stats.reject("too_few_candidates");
    return out;
  }

  std::vector<ReprojectionFactor> accepted;
  accepted.reserve(snapshot.observations.size());
  for (const auto& obs : snapshot.observations) {
    Eigen::Isometry3d T_host;
    const bool host_ok = history.interpolate(obs.host_stamp, T_host);
    ReprojectionObservation gated_obs = obs;
    if (opt.use_external_host_depth) {
      // Each hit carries metric scale; a miss has depth_valid=false and must
      // not fall back to the VIO inverse depth.
      gated_obs.scale_valid = obs.depth_valid;
    }
    // Age is measured against the image observation's own stamp; current_stamp
    // is the LIO state time used only for pose evaluation/statistics.
    auto factor = gateAndLinearizeReprojection(
        gated_obs, T_wi_current, T_host, host_ok, T_i_c, current_stamp,
        fx, fy, cx, cy, opt.gate, &out.stats);
    if (factor.accepted) accepted.push_back(std::move(factor));
  }
  if (static_cast<int>(accepted.size()) < opt.min_observations) return out;

  // Deterministic subsampling: residuals arrive in landmark-id order from the
  // pipeline. Keep an evenly spaced subset when the cap is reached.
  if (static_cast<int>(accepted.size()) > opt.max_factors_per_update) {
    std::vector<ReprojectionFactor> capped;
    const int n = opt.max_factors_per_update;
    const double step = static_cast<double>(accepted.size()) / n;
    capped.reserve(n);
    for (int i = 0; i < n; ++i) {
      capped.push_back(accepted[static_cast<size_t>(i * step)]);
    }
    accepted.swap(capped);
  }

  double total_info = 0.0;
  for (const auto& f : accepted) total_info += f.huber_weight * opt.information_per_pixel;
  const double info_scale = total_info > opt.max_total_information
                                ? opt.max_total_information / total_info
                                : 1.0;

  for (const auto& f : accepted) {
    // ESKF UpdateObserveFull expects r=z-h(x), while our residual is h(x)-z.
    // H_full = J and b_full = -J^T R^-1 r with r=pred-measured, matching the
    // information-form b used by UpdateObserve (b=H^T R^-1 (z-h)).
    const double w = f.huber_weight * opt.information_per_pixel * info_scale;
    Eigen::Matrix<double, 2, 6> J_world = f.jacobian;
    J_world.block<2, 3>(0, 3) =
        f.jacobian.block<2, 3>(0, 3) * T_wi_current.linear().transpose();
    Eigen::Matrix<double, 2, 18> H = Eigen::Matrix<double, 2, 18>::Zero();
    H.block<2, 6>(0, 0) = J_world;
    out.H.noalias() += w * H.transpose() * H;
    out.b.head<6>().noalias() -= w * (J_world.transpose() * f.residual);
    LinearizedVisualFactor::Item item;
    item.observation = f.observation;
    item.sqrt_information = std::sqrt(std::max(1e-12, w));
    out.items.push_back(item);
    ++out.used;
  }
  out.valid = out.used >= opt.min_observations && out.H.allFinite() && out.b.allFinite();
  if (!out.valid) {
    out.H.setZero();
    out.b.setZero();
    out.used = 0;
  }
  return out;
}

}  // namespace superlivo_c
