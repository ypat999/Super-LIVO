#include "super_livo_visual_a/navigation/visual_navigation_safety.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <unordered_map>
#include <vector>

namespace superlivo_a {
namespace {

double rotationAngle(const Eigen::Matrix3d& R) {
  const Eigen::Quaterniond q(R);
  return 2.0 * std::atan2(q.vec().norm(), std::abs(q.w()));
}

}  // namespace

const char* navigationSafetyStateName(NavigationSafetyState state) {
  switch (state) {
    case NavigationSafetyState::kBypassed: return "bypassed";
    case NavigationSafetyState::kVisualDegraded: return "visual-degraded";
    case NavigationSafetyState::kVisualFallback: return "visual-fallback";
    case NavigationSafetyState::kRecovering: return "recovering";
    case NavigationSafetyState::kVisualOk: return "visual-ok";
    case NavigationSafetyState::kLidarDegraded: return "lidar-degraded";
  }
  return "invalid";
}

VisualNavigationSafety::VisualNavigationSafety(NavigationSafetyOptions options)
    : options_(options) {
  options_.failure_frames = std::max(1, options_.failure_frames);
  options_.recovery_frames = std::max(1, options_.recovery_frames);
  options_.recovery_ramp_frames = std::max(1, options_.recovery_ramp_frames);
  options_.holdout_min_blocks = std::max(1, options_.holdout_min_blocks);
  options_.holdout_stride = std::max(1, options_.holdout_stride);
  options_.rate_interval_cap_sec = std::max(1e-3, options_.rate_interval_cap_sec);
  options_.recovery_initial_scale =
      std::clamp(options_.recovery_initial_scale, 0.0, 1.0);
  state_ = options_.enable ? NavigationSafetyState::kVisualDegraded
                            : NavigationSafetyState::kBypassed;
}

NavigationPreDecision VisualNavigationSafety::makeDecision(
    bool solve, bool apply, bool verification, double scale, std::string reason,
    bool entered_fallback) {
  NavigationPreDecision d;
  d.state = state_;
  d.solve_allowed = options_.enable ? solve : true;
  d.apply_allowed = options_.enable ? apply : true;
  d.verification_only = verification;
  d.weight_scale = options_.enable ? scale : 1.0;
  d.reason = std::move(reason);
  d.entered_fallback = entered_fallback;
  return d;
}

void VisualNavigationSafety::enterFallback(double stamp, const std::string& reason,
                                           bool timeout) {
  const bool was_fallback = state_ == NavigationSafetyState::kVisualFallback;
  state_ = NavigationSafetyState::kVisualFallback;
  bad_streak_ = 0;
  recovery_streak_ = 0;
  last_failure_stamp_ = stamp;
  if (!was_fallback) {
    ++stats_.fallback_entries;
    if (timeout) ++stats_.timeout_entries;
    ++stats_.transitions;
  }
}

NavigationPreDecision VisualNavigationSafety::beginVisualFrame(
    const NavigationFrameInput& input) {
  ++stats_.visual_frames;
  if (!options_.enable) {
    return makeDecision(true, true, false, 1.0, "safety-disabled-legacy-path");
  }
  if (!std::isfinite(input.stamp)) {
    return makeDecision(false, false, false, 0.0, "nonfinite-stamp");
  }

  if (!have_visual_ || input.stamp >= last_visual_stamp_) {
    last_visual_stamp_ = input.stamp;
    have_visual_ = true;
  }
  const bool global_anchor_mismatch =
      input.anchor_mismatch_samples >= options_.min_anchor_mismatch_samples &&
      std::isfinite(input.anchor_mismatch_fraction) &&
      input.anchor_mismatch_fraction > options_.max_anchor_mismatch_fraction;
  if (!input.quality_ok || global_anchor_mismatch) {
    ++stats_.quality_bad;
    ++bad_streak_;
    last_failure_stamp_ = input.stamp;
    recovery_streak_ = 0;
    ramp_index_ = 0;
    if (state_ == NavigationSafetyState::kRecovering) {
      state_ = NavigationSafetyState::kVisualDegraded;
      ++stats_.transitions;
    } else if (state_ == NavigationSafetyState::kVisualOk ||
               state_ == NavigationSafetyState::kLidarDegraded) {
      state_ = NavigationSafetyState::kVisualDegraded;
      ++stats_.transitions;
    }
    if (bad_streak_ >= options_.failure_frames) {
      const bool entered = state_ != NavigationSafetyState::kVisualFallback;
      enterFallback(input.stamp, input.quality_reason, false);
      return makeDecision(false, false, false, 0.0,
                           "visual-fallback:" + std::string(
                               global_anchor_mismatch ? "global-anchor-mismatch"
                                                      : input.quality_reason), entered);
    }
    return makeDecision(false, false, false, 0.0,
                        "visual-degraded:" + std::string(
                            global_anchor_mismatch ? "global-anchor-mismatch"
                                                   : input.quality_reason));
  }

  bad_streak_ = 0;
  if (state_ == NavigationSafetyState::kVisualFallback) {
    const double since_failure = input.stamp - last_failure_stamp_;
    if (since_failure < options_.recovery_cooldown_sec) {
      return makeDecision(false, false, false, 0.0, "recovery-cooldown");
    }
    state_ = NavigationSafetyState::kRecovering;
    recovery_streak_ = 0;
    ++stats_.transitions;
  } else if (state_ == NavigationSafetyState::kVisualDegraded) {
    // Startup and any interrupted recovery must both rebuild multi-frame
    // evidence before application. Gate-disabled frames remain in this state
    // and simply wait for a gate-eligible frame below.
    state_ = NavigationSafetyState::kRecovering;
    recovery_streak_ = 0;
    ramp_index_ = 0;
    ++stats_.transitions;
  }

  if (!input.gate_allows_update) {
    return makeDecision(false, false, false, 0.0, "recovery-wait-gate:" +
                        input.quality_reason);
  }

  if (state_ == NavigationSafetyState::kRecovering) {
    // Keep solving and evaluating held-out evidence, but do not apply until
    // the required independent frames have passed.
    return makeDecision(true, false, true, options_.recovery_initial_scale,
                        "recovery-evidence");
  }

  state_ = input.lidar_degraded ? NavigationSafetyState::kLidarDegraded
                                : NavigationSafetyState::kVisualOk;
  double scale = 1.0;
  if (ramp_index_ > 0 && ramp_index_ <= options_.recovery_ramp_frames) {
    const double alpha = static_cast<double>(ramp_index_) /
                         static_cast<double>(options_.recovery_ramp_frames);
    scale = options_.recovery_initial_scale +
            (1.0 - options_.recovery_initial_scale) * alpha;
  }
  return makeDecision(true, true, false, scale,
                      input.lidar_degraded ? "lidar-degraded-visual-assist"
                                           : "visual-ok");
}

NavigationPreDecision VisualNavigationSafety::noteLioStamp(double stamp) {
  if (!options_.enable || !std::isfinite(stamp)) {
    return makeDecision(true, true, false, 1.0, "safety-disabled-legacy-path");
  }
  if (!have_lio_) {
    have_lio_ = true;
    first_lio_stamp_ = stamp;
  }
  if (state_ == NavigationSafetyState::kVisualFallback) {
    return makeDecision(false, false, false, 0.0, "lio-continues-visual-fallback");
  }
  const bool can_time_out = have_visual_ ||
      stamp - first_lio_stamp_ > options_.visual_timeout_sec;
  if (can_time_out &&
      (!have_visual_ || stamp - last_visual_stamp_ > options_.visual_timeout_sec)) {
    const bool entered = state_ != NavigationSafetyState::kVisualFallback;
    enterFallback(stamp, "visual-timeout", true);
    return makeDecision(false, false, false, 0.0, "visual-fallback:timeout", entered);
  }
  return makeDecision(true, state_ != NavigationSafetyState::kRecovering,
                      state_ == NavigationSafetyState::kRecovering,
                      state_ == NavigationSafetyState::kRecovering
                          ? options_.recovery_initial_scale : 1.0,
                      "lio-keepalive");
}

NavigationCorrectionLimit VisualNavigationSafety::limitCorrection(
    const Eigen::VectorXd& raw_dx, double stamp) {
  NavigationCorrectionLimit out;
  out.dx = raw_dx;
  if (!options_.enable) {
    out.valid = raw_dx.size() == 6 && raw_dx.allFinite();
    out.applied_rot_norm = out.raw_rot_norm =
        out.valid ? raw_dx.head<3>().norm() : 0.0;
    out.applied_pos_norm = out.raw_pos_norm =
        out.valid ? raw_dx.tail<3>().norm() : 0.0;
    if (!out.valid) {
      out.rejected = true;
      out.reason = "nonfinite-or-invalid-dx";
    }
    return out;
  }
  if (state_ == NavigationSafetyState::kVisualFallback ||
      state_ == NavigationSafetyState::kVisualDegraded ||
      state_ == NavigationSafetyState::kRecovering) {
    out.rejected = true;
    out.reason = "correction-not-allowed-in-state";
    return out;
  }
  if (raw_dx.size() != 6 || !raw_dx.allFinite()) {
    out.rejected = true;
    out.reason = "nonfinite-or-invalid-dx";
    ++stats_.unsafe_candidate_rejections;
    return out;
  }
  out.valid = true;
  out.raw_rot_norm = raw_dx.head<3>().norm();
  out.raw_pos_norm = raw_dx.tail<3>().norm();
  if (out.raw_rot_norm > options_.reject_rot_step_rad ||
      out.raw_pos_norm > options_.reject_pos_step_m) {
    out.rejected = true;
    out.reason = "gross-step-rejected";
    ++stats_.unsafe_candidate_rejections;
    return out;
  }

  double scale = 1.0;
  if (have_accepted_ && std::isfinite(stamp) && stamp > last_accepted_stamp_) {
    const double dt = std::min(options_.rate_interval_cap_sec,
                               stamp - last_accepted_stamp_);
    const double rot_budget = options_.max_rot_rate_rad_s * dt;
    const double pos_budget = options_.max_pos_rate_m_s * dt;
    if (out.raw_rot_norm > rot_budget) {
      scale = std::min(scale, rot_budget / out.raw_rot_norm);
      ++stats_.rate_limited;
    }
    if (out.raw_pos_norm > pos_budget && out.raw_pos_norm > 1e-12) {
      scale = std::min(scale, pos_budget / out.raw_pos_norm);
      ++stats_.rate_limited;
    }
  }

  const double frame_rot_scale = out.raw_rot_norm > options_.max_rot_step_rad
      ? options_.max_rot_step_rad / out.raw_rot_norm : 1.0;
  const double frame_pos_scale = out.raw_pos_norm > options_.max_pos_step_m
      ? options_.max_pos_step_m / out.raw_pos_norm : 1.0;
  if (frame_rot_scale < 1.0 || frame_pos_scale < 1.0) {
    ++stats_.rate_limited;
  }
  scale = std::min({scale, frame_rot_scale, frame_pos_scale});
  if (state_ == NavigationSafetyState::kRecovering) {
    scale = std::min(scale, options_.recovery_initial_scale);
  }
  if (ramp_index_ > 0 && ramp_index_ <= options_.recovery_ramp_frames) {
    const double alpha = static_cast<double>(ramp_index_) /
                         static_cast<double>(options_.recovery_ramp_frames);
    scale = std::min(scale, options_.recovery_initial_scale +
                                (1.0 - options_.recovery_initial_scale) * alpha);
  }
  out.dx *= std::clamp(scale, 0.0, 1.0);
  out.applied_rot_norm = out.dx.head<3>().norm();
  out.applied_pos_norm = out.dx.tail<3>().norm();
  out.reason = scale < 0.999999999 ? "bounded" : "within-limits";
  return out;
}

bool VisualNavigationSafety::cumulativeWithinLimits(
    const Eigen::Matrix4d& T_out, const Eigen::Matrix4d& T_base,
    double* cumulative_rot_rad, double* cumulative_pos_m,
    std::string* reason) const {
  const Eigen::Matrix4d D = T_out * T_base.inverse();
  const double rot = rotationAngle(D.block<3, 3>(0, 0));
  const double pos = D.block<3, 1>(0, 3).norm();
  if (cumulative_rot_rad) *cumulative_rot_rad = rot;
  if (cumulative_pos_m) *cumulative_pos_m = pos;
  const bool ok = T_out.allFinite() && T_base.allFinite() &&
                  rot <= options_.max_cum_rot_rad && pos <= options_.max_cum_pos_m;
  if (!ok && reason) {
    std::ostringstream oss;
    oss << "cumulative-correction-limit rot=" << rot << " pos=" << pos;
    *reason = oss.str();
  }
  return ok;
}

void VisualNavigationSafety::noteCorrectionApplied(double stamp) {
  if (!options_.enable) return;
  if (std::isfinite(stamp)) {
    last_accepted_stamp_ = stamp;
    have_accepted_ = true;
    if (ramp_index_ > 0 && ramp_index_ <= options_.recovery_ramp_frames) {
      ++ramp_index_;
    }
  }
}

void VisualNavigationSafety::noteSolveFailure(double stamp,
                                              const std::string& reason) {
  if (!options_.enable) return;
  rejectCandidate(stamp, "solve-failure:" + reason);
}

void VisualNavigationSafety::rejectCandidate(double stamp,
                                              const std::string& reason) {
  if (!options_.enable) return;
  last_failure_stamp_ = stamp;
  recovery_streak_ = 0;
  if (state_ == NavigationSafetyState::kRecovering) {
    state_ = NavigationSafetyState::kVisualDegraded;
    ++stats_.transitions;
  }
  // A gross/unsafe candidate is a visual failure evidence, but transient
  // rejected gate frames must not immediately erase a healthy trajectory.
  if (reason.rfind("gross", 0) == 0 || reason.rfind("holdout", 0) == 0 ||
      reason.rfind("cumulative", 0) == 0 || reason.rfind("solve", 0) == 0 ||
      reason.rfind("nonfinite", 0) == 0) {
    ++bad_streak_;
    if (bad_streak_ >= options_.failure_frames) {
      enterFallback(stamp, reason, false);
    }
  }
}

void VisualNavigationSafety::noteRecoveryEvidence(double stamp) {
  if (!options_.enable || state_ != NavigationSafetyState::kRecovering) return;
  ++recovery_streak_;
  ++stats_.recovery_evidence;
  last_failure_stamp_ = stamp;
  if (recovery_streak_ >= options_.recovery_frames) {
    state_ = NavigationSafetyState::kVisualOk;
    recovery_streak_ = 0;
    ++stats_.recovery_completed;
    ramp_index_ = 1;
    ++stats_.transitions;
  }
}

NavigationHoldoutMetrics evaluateNavigationHoldout(
    const std::vector<VisualResidualBlock>& holdout_blocks,
    const Eigen::VectorXd& raw_dx,
    const NavigationSafetyOptions& options) {
  NavigationHoldoutMetrics m;
  m.count = static_cast<int>(holdout_blocks.size());
  if (raw_dx.size() != 6 || !raw_dx.allFinite()) {
    m.reason = "invalid-dx";
    return m;
  }
  if (m.count < options.holdout_min_blocks) {
    m.reason = "insufficient-held-out-blocks";
    return m;
  }
  double before_sq = 0.0;
  double after_sq = 0.0;
  int used = 0;
  for (const auto& b : holdout_blocks) {
    if (!b.valid || !b.residual.allFinite() || !b.jacobian.allFinite()) continue;
    // r(dx) ~= r0 + J dx; J = dr/d(dx), matching ReprojectionConstraint.
    const Eigen::Vector2d after = b.residual + b.jacobian * raw_dx;
    if (!after.allFinite()) continue;
    before_sq += b.residual.squaredNorm();
    after_sq += after.squaredNorm();
    ++used;
  }
  m.count = used;
  if (used < options.holdout_min_blocks || before_sq <= 1e-12) {
    m.reason = used < options.holdout_min_blocks
                   ? "insufficient-valid-held-out-blocks"
                   : "zero-baseline-residual";
    return m;
  }
  m.before_rmse_px = std::sqrt(before_sq / used);
  m.after_rmse_px = std::sqrt(after_sq / used);
  if (m.after_rmse_px > options.max_holdout_rmse_px) {
    m.reason = "holdout-rmse-too-large";
    return m;
  }
  if (m.after_rmse_px >
      m.before_rmse_px * (1.0 + options.holdout_max_worsen_ratio)) {
    m.reason = "holdout-worsened";
    return m;
  }
  m.passed = true;
  m.reason = "passed";
  return m;
}

NavigationHoldoutMetrics evaluateGeometricHoldout(
    NavigationHoldoutMetrics linear,
    const std::vector<VisualResidualBlock>& holdout_blocks,
    const std::vector<FeatureObs>& features,
    const std::vector<FeatureDepth>& depths,
    const Eigen::Matrix4d& T_wc_before,
    const Eigen::Matrix4d& T_wc_after,
    double fx, double fy, double cx, double cy) {
  if (!T_wc_before.allFinite() || !T_wc_after.allFinite() ||
      !(fx > 0.0) || !(fy > 0.0)) {
    return linear;
  }
  std::unordered_map<int, const FeatureObs*> feature_by_id;
  std::unordered_map<int, const FeatureDepth*> depth_by_id;
  feature_by_id.reserve(features.size() * 2 + 1);
  depth_by_id.reserve(depths.size() * 2 + 1);
  for (const auto& f : features) feature_by_id[f.id] = &f;
  for (const auto& d : depths) depth_by_id[d.id] = &d;

  const Eigen::Matrix4d T_cw_before = T_wc_before.inverse();
  const Eigen::Matrix4d T_cw_after = T_wc_after.inverse();
  double before_sq = 0.0;
  double after_sq = 0.0;
  int used = 0;
  int improved = 0;
  std::vector<double> gains;
  gains.reserve(holdout_blocks.size());
  for (const auto& block : holdout_blocks) {
    if (!block.valid || !block.residual.allFinite()) continue;
    const auto fit = feature_by_id.find(block.id);
    const auto dit = depth_by_id.find(block.id);
    if (fit == feature_by_id.end() || dit == depth_by_id.end()) continue;
    const FeatureObs& f = *fit->second;
    const FeatureDepth& d = *dit->second;
    if (!d.valid || !d.xyz_world.allFinite() ||
        !std::isfinite(f.u) || !std::isfinite(f.v)) continue;
    const Eigen::Vector4d pw(d.xyz_world.x(), d.xyz_world.y(),
                             d.xyz_world.z(), 1.0);
    const Eigen::Vector4d cb = T_cw_before * pw;
    const Eigen::Vector4d ca = T_cw_after * pw;
    if (cb.z() <= 1e-3 || ca.z() <= 1e-3) continue;
    const auto project = [&](const Eigen::Vector4d& pc) {
      return Eigen::Vector2d(fx * pc.x() / pc.z() + cx,
                             fy * pc.y() / pc.z() + cy);
    };
    const Eigen::Vector2d eb = project(cb) - Eigen::Vector2d(f.u, f.v);
    const Eigen::Vector2d ea = project(ca) - Eigen::Vector2d(f.u, f.v);
    if (!eb.allFinite() || !ea.allFinite()) continue;
    const double before = eb.norm();
    const double after = ea.norm();
    before_sq += before * before;
    after_sq += after * after;
    ++used;
    if (after < before) ++improved;
    gains.push_back(before - after);
  }
  if (used == 0) return linear;
  linear.geometric_count = used;
  linear.geometric_before_rmse_px = std::sqrt(before_sq / used);
  linear.geometric_after_rmse_px = std::sqrt(after_sq / used);
  linear.geometric_improved_frac = static_cast<double>(improved) / used;
  std::sort(gains.begin(), gains.end());
  const std::size_t mid = gains.size() / 2;
  linear.geometric_median_gain_px = gains.size() % 2
      ? gains[mid] : 0.5 * (gains[mid - 1] + gains[mid]);
  return linear;
}

}  // namespace superlivo_a
