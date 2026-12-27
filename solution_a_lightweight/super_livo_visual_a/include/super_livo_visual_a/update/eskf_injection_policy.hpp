#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include <Eigen/Core>

namespace superlivo_a {

/// Independent admission and noise policy for visual pose observations.
/// It deliberately knows nothing about ROS, PCL or the colour-only pose path.
///
/// `info_ratio` is relative to the current ESKF pose covariance: one scalar
/// limits the total information of a fixed-target pose observation.  This is
/// not a claim that visual constraints are independent of LiDAR; the ratio is
/// a conservative correlation guard and must be calibrated from shadow data.
struct EskfInjectionPolicyOptions {
  /// shadow: evaluate and log only; gated: apply admitted Trust-after candidates;
  /// staged: apply an admitted synchronous candidate before Trust/map write;
  /// legacy: retain the original fixed-noise first-callback behaviour.
  std::string mode{"shadow"};
  double max_dt_sec{0.15};
  double future_tolerance_sec{0.005};
  double min_interval_sec{0.20};

  bool require_update_accepted{true};
  bool require_pose_ok{true};
  bool require_finite_dx{true};
  bool require_trust_ok{true};
  /// Gated requires the second, post-Trust callback. Shadow can evaluate the
  /// first callback but still records the actual phase for coverage audits.
  bool require_trust_after{true};
  bool require_eskf_converged{true};
  /// Evidence-only bypass of all admission gates. Never applies updates;
  /// use to locate candidate segments before enabling conservative gates.
  bool diagnostic_only{false};
  int min_tracked{40};
  int min_constraints{40};
  double max_rmse_px{8.0};
  double max_condition{1.0e8};
  /// rejected/(rejected+accepted) at the reprojection pixel gate. 1.0 disables
  /// the check; unlike RMSE this measures the outlier rejection fraction.
  double max_pixel_outlier_ratio{1.0};
  bool require_holdout{true};
  int min_holdout_blocks{6};
  double max_holdout_rmse_px{8.0};
  double max_holdout_worsen_ratio{0.10};
  bool require_navigation_apply{true};
  bool require_lidar_degraded{true};
  double min_degeneracy{0.30};

  double max_rot_step_rad{0.017453292519943295};  // 1 deg
  double max_pos_step_m{0.05};
  double info_ratio{0.5};
  double degenerate_info_boost{2.0};  // max ratio = info_ratio*(1+boost*severity)
  double rot_sigma_floor_rad{0.005};  // ~0.286 deg
  double pos_sigma_floor_m{0.01};
  double max_rot_sigma_rad{1.0};
  double max_pos_sigma_m{10.0};
};

struct EskfInjectionCandidate {
  double stamp{0.0};
  double host_stamp{0.0};
  double last_inject_stamp{-1.0};
  std::uint64_t frame{0};
  std::uint64_t last_inject_frame{std::numeric_limits<std::uint64_t>::max()};
  bool trust_after{false};
  bool trust_ok{true};
  bool need_converge{false};
  bool esKF_ready{true};

  bool pose_ok{false};
  bool update_accepted{false};
  bool finite_dx{false};
  bool finite_pose_target{false};
  int tracked{0};
  int constraints{0};
  int klt_rejected_fb{-1};
  int depth_valid{-1};
  int reprojection_candidates{-1};
  int reprojection_rejected_pixel{-1};
  /// -1 unavailable; otherwise rejected/(rejected + accepted pixel blocks).
  double pixel_outlier_ratio{-1.0};
  double spread{0.0};
  double bias_px{0.0};
  double H_eig_min{0.0};
  double H_eig_max{0.0};
  int holdout_grid_cells{-1};
  int solve_grid_cells{-1};
  double holdout_grid_max_frac{0.0};
  double holdout_grid_entropy{0.0};
  double rmse_px{0.0};
  double condition{0.0};
  double degeneracy{0.0};
  bool degeneracy_valid{false};
  /// -1 = navigation safety unavailable, 0 = blocked, 1 = allowed.
  int navigation_apply_allowed{-1};

  int holdout_count{0};
  double holdout_before_rmse{0.0};
  double holdout_after_rmse{0.0};
  bool holdout_passed{false};
  int geometric_holdout_count{0};
  double geometric_holdout_before_rmse{0.0};
  double geometric_holdout_after_rmse{0.0};
  double geometric_holdout_improved_frac{0.0};
  double geometric_holdout_median_gain_px{0.0};

  double rot_step_rad{0.0};
  double pos_step_m{0.0};
  Eigen::Vector3d covariance_rot{Eigen::Vector3d::Zero()};
  Eigen::Vector3d covariance_pos{Eigen::Vector3d::Zero()};
};

struct EskfInjectionDecision {
  bool allowed{false};
  std::string reason{"not-evaluated"};
  double age_sec{0.0};
  double interval_sec{0.0};
  double info_ratio_effective{0.0};
  double rot_sigma_rad{0.0};
  double pos_sigma_m{0.0};
  double rot_information_cap{0.0};
  double pos_information_cap{0.0};
};

inline bool injectionPolicyModeValid(const std::string& mode) {
  return mode == "off" || mode == "shadow" || mode == "gated" ||
         mode == "staged" || mode == "legacy";
}

inline double reprojectionPixelOutlierRatio(int accepted, int rejected) {
  if (accepted < 0 || rejected < 0) return -1.0;
  const int total = accepted + rejected;
  return total > 0 ? static_cast<double>(rejected) / total : -1.0;
}

inline EskfInjectionDecision evaluateEskfInjectionPolicy(
    const EskfInjectionPolicyOptions& o, const EskfInjectionCandidate& c) {
  EskfInjectionDecision d;
  d.age_sec = c.host_stamp - c.stamp;
  d.interval_sec = c.last_inject_stamp < 0.0 || c.last_inject_frame == c.frame
                       ? std::numeric_limits<double>::infinity()
                       : c.host_stamp - c.last_inject_stamp;
  const auto reject = [&](const std::string& reason) {
    d.allowed = false;
    d.reason = reason;
    return d;
  };
  if (o.mode == "off") return reject("mode-off");
  if (o.diagnostic_only) {
    d.reason = "diagnostic-only";
    return d;
  }
  if (!injectionPolicyModeValid(o.mode)) return reject("invalid-mode");
  if (!c.esKF_ready) return reject("eskf-not-ready");
  if (o.require_trust_ok && !c.trust_ok)
    return reject(c.trust_after ? "trust-suspect-or-lost"
                                : "trust-not-finalized");
  if (!std::isfinite(c.stamp) || !std::isfinite(c.host_stamp))
    return reject("nonfinite-time");
  if (!std::isfinite(d.age_sec) || std::abs(d.age_sec) > o.max_dt_sec) {
    return reject(d.age_sec < 0.0 ? "future-stamp" : "stale-or-dt");
  }
  if (o.mode != "legacy" && d.age_sec < -std::max(0.0, o.future_tolerance_sec))
    return reject("future-stamp");
  if (o.require_eskf_converged && c.need_converge)
    return reject("eskf-need-converge");
  if (o.require_trust_after && o.mode == "gated") {
    if (!c.trust_after) return reject("waiting-trust-after-callback");
  }
  if (o.mode == "gated") {
    if (c.frame == c.last_inject_frame) return reject("same-frame-consumed");
    if (std::isfinite(d.interval_sec) && d.interval_sec < o.min_interval_sec)
      return reject("rate-limited");
  }
  if (o.require_pose_ok && !c.pose_ok) return reject("pose-not-ok");
  if (o.require_update_accepted && !c.update_accepted)
    return reject("visual-update-rejected");
  if (o.require_finite_dx && !c.finite_dx) return reject("nonfinite-dx");
  if (!c.finite_pose_target) return reject("nonfinite-pose-target");
  if (c.tracked < o.min_tracked) return reject("insufficient-tracked");
  if (c.constraints < o.min_constraints) return reject("insufficient-constraints");
  if (!std::isfinite(c.rmse_px) || c.rmse_px > o.max_rmse_px)
    return reject("rmse-too-large");
  if (!std::isfinite(c.condition) || c.condition <= 0.0 ||
      c.condition > o.max_condition)
    return reject("condition-too-large");
  if (o.max_pixel_outlier_ratio < 1.0) {
    if (!std::isfinite(c.pixel_outlier_ratio) || c.pixel_outlier_ratio < 0.0)
      return reject("pixel-outlier-ratio-unavailable");
    if (c.pixel_outlier_ratio > o.max_pixel_outlier_ratio)
      return reject("pixel-outlier-ratio-too-large");
  }
  if (o.require_navigation_apply && c.navigation_apply_allowed != 1)
    return reject(c.navigation_apply_allowed < 0
                      ? "navigation-safety-unavailable"
                      : "navigation-apply-disallowed");
  if (o.require_lidar_degraded && !c.degeneracy_valid)
    return reject("degeneracy-unavailable");
  if (!std::isfinite(c.degeneracy)) return reject("nonfinite-degeneracy");
  if (o.require_lidar_degraded && c.degeneracy < o.min_degeneracy)
    return reject("lidar-not-degraded");
  if (c.rot_step_rad > o.max_rot_step_rad ||
      c.pos_step_m > o.max_pos_step_m ||
      !std::isfinite(c.rot_step_rad) || !std::isfinite(c.pos_step_m))
    return reject("step-too-large");
  if (o.require_holdout) {
    if (c.holdout_count < o.min_holdout_blocks)
      return reject("insufficient-holdout");
    if (!c.holdout_passed) return reject("holdout-failed");
    if (!(c.holdout_before_rmse > 1.0e-6) ||
        !std::isfinite(c.holdout_before_rmse))
      return reject("holdout-zero-or-invalid-baseline");
    if (std::isfinite(c.holdout_after_rmse) &&
        c.holdout_after_rmse > o.max_holdout_rmse_px)
      return reject("holdout-rmse-too-large");
    if (std::isfinite(c.holdout_before_rmse) && c.holdout_before_rmse > 0.0 &&
        c.holdout_after_rmse > c.holdout_before_rmse *
                                   (1.0 + o.max_holdout_worsen_ratio))
      return reject("holdout-worsened");
  }

  const double severity = std::clamp(c.degeneracy, 0.0, 1.0);
  d.info_ratio_effective =
      std::max(0.0, o.info_ratio) *
      (1.0 + std::max(0.0, o.degenerate_info_boost) * severity);
  if (!c.covariance_rot.allFinite() || !c.covariance_pos.allFinite() ||
      (c.covariance_rot.array() < 0.0).any() ||
      (c.covariance_pos.array() < 0.0).any())
    return reject("invalid-covariance");
  if (!(o.info_ratio > 0.0) || !std::isfinite(o.info_ratio))
    return reject("invalid-info-ratio");
  const double p_rot = std::max(1.0e-12, c.covariance_rot.maxCoeff());
  const double p_pos = std::max(1.0e-12, c.covariance_pos.maxCoeff());
  const double rot_floor_var = o.rot_sigma_floor_rad * o.rot_sigma_floor_rad;
  const double pos_floor_var = o.pos_sigma_floor_m * o.pos_sigma_floor_m;
  d.rot_information_cap = std::min(d.info_ratio_effective / p_rot,
                                   1.0 / std::max(1.0e-18, rot_floor_var));
  d.pos_information_cap = std::min(d.info_ratio_effective / p_pos,
                                   1.0 / std::max(1.0e-18, pos_floor_var));
  d.rot_sigma_rad = std::clamp(std::sqrt(1.0 / std::max(1.0e-18,
                                                        d.rot_information_cap)),
                               o.rot_sigma_floor_rad, o.max_rot_sigma_rad);
  d.pos_sigma_m = std::clamp(std::sqrt(1.0 / std::max(1.0e-18,
                                                      d.pos_information_cap)),
                             o.pos_sigma_floor_m, o.max_pos_sigma_m);
  if (!std::isfinite(d.rot_sigma_rad) || !std::isfinite(d.pos_sigma_m))
    return reject("nonfinite-noise");
  d.allowed = true;
  d.reason = o.mode == "shadow" ? "shadow-would-apply" : "accepted";
  return d;
}

}  // namespace superlivo_a
