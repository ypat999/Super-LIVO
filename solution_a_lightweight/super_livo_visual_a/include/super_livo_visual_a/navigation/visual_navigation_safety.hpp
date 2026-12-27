#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_a/constraint/reprojection_constraint.hpp"

namespace superlivo_a {

// Cross-frame visual navigation safety layer. It never propagates or updates
// the LiDAR/ESKF state itself; it only permits, scales or rejects visual
// corrections. Disabled mode is a strict bypass for the legacy A0 path.
struct NavigationSafetyOptions {
  bool enable{false};

  // Loss isolation.
  int failure_frames{3};
  double visual_timeout_sec{1.0};
  double recovery_cooldown_sec{1.0};
  double max_anchor_mismatch_fraction{0.60};
  int min_anchor_mismatch_samples{10};

  // Multi-frame recovery with deterministic held-out reprojection blocks.
  int recovery_frames{3};
  int recovery_ramp_frames{4};
  int holdout_min_blocks{6};
  int holdout_stride{4};
  double max_holdout_rmse_px{8.0};
  double holdout_max_worsen_ratio{0.10};

  // Per-frame and per-second incremental correction limits. These are safety
  // bounds, not estimator-noise tuning parameters.
  double recovery_initial_scale{0.25};
  double max_rot_step_rad{0.017453292519943295};  // 1 deg
  double max_pos_step_m{0.05};
  double reject_rot_step_rad{0.08726646259971647};  // 5 deg
  double reject_pos_step_m{0.25};
  double max_rot_rate_rad_s{0.08726646259971647};  // 5 deg/s
  double max_pos_rate_m_s{0.5};
  double rate_interval_cap_sec{0.2};

  // Absolute correction relative to the raw LIO pose at the same stamp.
  double max_cum_rot_rad{0.17453292519943295};  // 10 deg
  double max_cum_pos_m{0.5};
};

enum class NavigationSafetyState {
  kBypassed = 0,
  kVisualDegraded = 1,
  kVisualFallback = 2,
  kRecovering = 3,
  kVisualOk = 4,
  kLidarDegraded = 5
};

const char* navigationSafetyStateName(NavigationSafetyState state);

struct NavigationFrameInput {
  double stamp{0.0};  // Exposure/LIO-clock timestamp, not wall arrival time.
  bool quality_ok{false};
  bool lidar_degraded{false};
  bool gate_allows_update{false};
  double anchor_mismatch_fraction{0.0};
  int anchor_mismatch_samples{0};
  std::string quality_reason;
};

struct NavigationPreDecision {
  NavigationSafetyState state{NavigationSafetyState::kBypassed};
  bool solve_allowed{true};
  bool apply_allowed{true};
  bool verification_only{false};
  double weight_scale{1.0};
  bool entered_fallback{false};
  std::string reason;
};

struct NavigationCorrectionLimit {
  bool valid{false};
  bool rejected{false};
  std::string reason;
  Eigen::VectorXd dx;
  double raw_rot_norm{0.0};
  double raw_pos_norm{0.0};
  double applied_rot_norm{0.0};
  double applied_pos_norm{0.0};
};

struct NavigationHoldoutMetrics {
  int count{0};
  double before_rmse_px{0.0};
  double after_rmse_px{0.0};
  bool passed{false};
  std::string reason;
  // Optional full nonlinear reprojection evidence. Unlike after_rmse_px,
  // which is the first-order r + J*dx prediction, these fields require the
  // caller to project the fixed 3D anchors at the actual corrected pose.
  int geometric_count{0};
  double geometric_before_rmse_px{std::numeric_limits<double>::quiet_NaN()};
  double geometric_after_rmse_px{std::numeric_limits<double>::quiet_NaN()};
  double geometric_improved_frac{std::numeric_limits<double>::quiet_NaN()};
  double geometric_median_gain_px{std::numeric_limits<double>::quiet_NaN()};
};

struct NavigationSafetyStats {
  std::uint64_t visual_frames{0};
  std::uint64_t quality_bad{0};
  std::uint64_t fallback_entries{0};
  std::uint64_t timeout_entries{0};
  std::uint64_t unsafe_candidate_rejections{0};
  std::uint64_t holdout_rejections{0};
  std::uint64_t rate_limited{0};
  std::uint64_t cumulative_rejections{0};
  std::uint64_t recovery_evidence{0};
  std::uint64_t recovery_completed{0};
  std::uint64_t transitions{0};
};

class VisualNavigationSafety {
 public:
  explicit VisualNavigationSafety(NavigationSafetyOptions options = {});

  NavigationPreDecision beginVisualFrame(const NavigationFrameInput& input);

  // Called for a solved candidate before it is applied. Rate/frame limits are
  // applied to the returned dx; gross errors are rejected outright.
  NavigationCorrectionLimit limitCorrection(const Eigen::VectorXd& raw_dx,
                                            double stamp);

  // T_out includes the bounded candidate; T_base is raw LIO at the same stamp.
  bool cumulativeWithinLimits(const Eigen::Matrix4d& T_out,
                              const Eigen::Matrix4d& T_base,
                              double* cumulative_rot_rad,
                              double* cumulative_pos_m,
                              std::string* reason) const;

  void noteCorrectionApplied(double stamp);
  void noteSolveFailure(double stamp, const std::string& reason);
  void rejectCandidate(double stamp, const std::string& reason);
  void noteRecoveryEvidence(double stamp);

  // No-image/pose-timeout guard driven by every raw LIO frame.
  NavigationPreDecision noteLioStamp(double stamp);

  NavigationSafetyState state() const { return state_; }
  const NavigationSafetyOptions& options() const { return options_; }
  const NavigationSafetyStats& stats() const { return stats_; }
  double last_visual_stamp() const { return last_visual_stamp_; }
  int recovery_streak() const { return recovery_streak_; }
  int ramp_index() const { return ramp_index_; }

 private:
  NavigationPreDecision makeDecision(bool solve, bool apply, bool verification,
                                     double scale, std::string reason,
                                     bool entered_fallback = false);
  void enterFallback(double stamp, const std::string& reason, bool timeout);

  NavigationSafetyOptions options_;
  NavigationSafetyState state_{NavigationSafetyState::kBypassed};
  bool have_visual_{false};
  bool have_lio_{false};
  double last_visual_stamp_{0.0};
  double first_lio_stamp_{0.0};
  double last_failure_stamp_{0.0};
  double last_accepted_stamp_{0.0};
  bool have_accepted_{false};
  int bad_streak_{0};
  int recovery_streak_{0};
  int ramp_index_{0};
  NavigationSafetyStats stats_;
};

// Predict held-out first-order residuals after applying the candidate. The
// held-out blocks must have been excluded from H/b used to solve raw_dx.
NavigationHoldoutMetrics evaluateNavigationHoldout(
    const std::vector<VisualResidualBlock>& holdout_blocks,
    const Eigen::VectorXd& raw_dx,
    const NavigationSafetyOptions& options);

/// Re-project the same fixed world anchors at the actual before/after camera
/// poses. `observations` is indexed by VisualResidualBlock::id. This function
/// only fills geometric_* fields and never changes the first-order admission
/// result or `passed`. Invalid/depth-missing pairs are skipped.
NavigationHoldoutMetrics evaluateGeometricHoldout(
    NavigationHoldoutMetrics linear,
    const std::vector<VisualResidualBlock>& holdout_blocks,
    const std::vector<FeatureObs>& features,
    const std::vector<FeatureDepth>& depths,
    const Eigen::Matrix4d& T_wc_before,
    const Eigen::Matrix4d& T_wc_after,
    double fx, double fy, double cx, double cy);

}  // namespace superlivo_a
