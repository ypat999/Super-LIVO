#include <cmath>
#include <cstdlib>
#include <iostream>

#include "super_livo_visual_a/navigation/visual_navigation_safety.hpp"

namespace {
int failures = 0;
void check(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}
superlivo_a::NavigationFrameInput good(double t, bool lidar_degraded = true) {
  superlivo_a::NavigationFrameInput in;
  in.stamp = t;
  in.quality_ok = true;
  in.gate_allows_update = true;
  in.lidar_degraded = lidar_degraded;
  in.quality_reason = "synthetic-ok";
  return in;
}
superlivo_a::NavigationFrameInput bad(double t, const char* reason = "too-few-tracked") {
  auto in = good(t);
  in.quality_ok = false;
  in.gate_allows_update = false;
  in.quality_reason = reason;
  return in;
}
superlivo_a::VisualResidualBlock block(double u, double v) {
  superlivo_a::VisualResidualBlock b;
  b.valid = true;
  b.residual = Eigen::Vector2d(u, v);
  b.jacobian = Eigen::Matrix<double, 2, 6>::Zero();
  // Only position-x/y columns are needed for deterministic holdout tests.
  b.jacobian(0, 3) = -1.0;
  b.jacobian(1, 4) = -1.0;
  return b;
}
}  // namespace

int main() {
  using superlivo_a::NavigationSafetyState;
  using superlivo_a::VisualNavigationSafety;

  superlivo_a::NavigationSafetyOptions opt;
  opt.enable = true;
  opt.failure_frames = 3;
  opt.visual_timeout_sec = 0.5;
  opt.recovery_cooldown_sec = 1.0;
  opt.recovery_frames = 3;
  opt.recovery_ramp_frames = 4;
  opt.holdout_min_blocks = 2;
  opt.max_holdout_rmse_px = 8.0;
  opt.holdout_max_worsen_ratio = 0.10;
  opt.max_rot_step_rad = 0.01;
  opt.max_pos_step_m = 0.02;
  opt.reject_rot_step_rad = 0.05;
  opt.reject_pos_step_m = 0.20;
  opt.max_rot_rate_rad_s = 0.02;
  opt.max_pos_rate_m_s = 0.04;
  opt.rate_interval_cap_sec = 0.2;
  opt.max_cum_rot_rad = 0.1;
  opt.max_cum_pos_m = 0.3;

  {
    superlivo_a::NavigationSafetyOptions off = opt;
    off.enable = false;
    VisualNavigationSafety safety(off);
    auto d = safety.beginVisualFrame(bad(1.0));
    check(d.solve_allowed && d.apply_allowed && d.weight_scale == 1.0,
          "disabled layer must be an exact bypass");
    auto c = safety.limitCorrection(Eigen::VectorXd::Ones(6) * 100.0, 1.0);
    check(!c.rejected && c.dx.allFinite(),
          "disabled layer must not clamp legacy corrections");
  }

  VisualNavigationSafety safety(opt);
  check(safety.state() == NavigationSafetyState::kVisualDegraded,
        "enabled safety starts degraded, not silently OK");
  auto d0 = safety.beginVisualFrame(good(1.0));
  check(d0.state == NavigationSafetyState::kRecovering &&
            d0.solve_allowed && !d0.apply_allowed && d0.verification_only,
        "initial healthy frames require verification");
  safety.noteRecoveryEvidence(1.0);
  safety.beginVisualFrame(good(1.1));
  safety.noteRecoveryEvidence(1.1);
  safety.beginVisualFrame(good(1.2));
  safety.noteRecoveryEvidence(1.2);
  auto ready = safety.beginVisualFrame(good(1.3));
  check(ready.state == NavigationSafetyState::kLidarDegraded &&
            ready.apply_allowed && ready.weight_scale == 0.4375,
        "three evidence frames enter assist at first ramp scale");

  Eigen::VectorXd dx(6);
  dx << 0.0, 0.0, 0.0, 0.01, 0.0, 0.0;
  auto bounded = safety.limitCorrection(dx, 1.3);
  check(!bounded.rejected && bounded.applied_pos_norm <= 0.0200001,
        "per-frame position limit");
  safety.noteCorrectionApplied(1.3);
  auto rate = safety.limitCorrection(dx, 1.35);
  check(!rate.rejected && rate.applied_pos_norm <= 0.0020001,
        "short-dt rate budget must bound correction");

  dx[3] = 0.5;
  auto gross = safety.limitCorrection(dx, 1.4);
  check(gross.rejected && gross.reason == "gross-step-rejected",
        "gross candidate must be rejected rather than clipped");

  // Three consecutive bad frames enter fallback. LIO keepalive must remain
  // active and never generate a visual correction.
  auto b1 = safety.beginVisualFrame(bad(1.5));
  check(!b1.apply_allowed, "first bad frame stops application");
  auto b2 = safety.beginVisualFrame(bad(1.6));
  auto b3 = safety.beginVisualFrame(bad(1.7));
  check(b3.state == NavigationSafetyState::kVisualFallback &&
            !b3.solve_allowed && b3.entered_fallback,
        "third consecutive bad frame enters fallback");
  VisualNavigationSafety mismatch_safety(opt);
  auto mismatch_input = good(1.0);
  mismatch_input.anchor_mismatch_samples = 10;
  mismatch_input.anchor_mismatch_fraction = 0.9;
  for (int i = 0; i < opt.failure_frames; ++i) {
    mismatch_input.stamp = 1.0 + i * 0.1;
    auto md = mismatch_safety.beginVisualFrame(mismatch_input);
    check(!md.apply_allowed, "global anchor mismatch must block correction");
    if (i + 1 == opt.failure_frames) {
      check(md.state == NavigationSafetyState::kVisualFallback &&
                md.reason.find("global-anchor-mismatch") != std::string::npos,
            "global anchor mismatch enters fallback with explicit reason");
    }
  }

  auto lio = safety.noteLioStamp(1.8);
  check(lio.state == NavigationSafetyState::kVisualFallback &&
            !lio.apply_allowed,
        "LIO continues in visual fallback");
  check(safety.limitCorrection(Eigen::VectorXd::Zero(6), 1.8).rejected,
        "fallback cannot emit correction");

  auto cooldown = safety.beginVisualFrame(good(2.0));
  check(!cooldown.solve_allowed && cooldown.reason == "recovery-cooldown",
        "recovery cooldown blocks immediate takeover");
  auto recovering = safety.beginVisualFrame(good(2.8));
  check(recovering.state == NavigationSafetyState::kRecovering &&
            recovering.verification_only && !recovering.apply_allowed,
        "recovery starts with verification-only frames");
  safety.noteRecoveryEvidence(2.8);
  auto interrupted = safety.beginVisualFrame(bad(2.9, "holdout-worsened"));
  (void)interrupted;
  safety.rejectCandidate(2.9, "holdout-worsened");
  check(safety.recovery_streak() == 0 &&
            safety.state() == NavigationSafetyState::kVisualDegraded,
        "failed holdout resets recovery evidence");
  auto restarted = safety.beginVisualFrame(good(3.0));
  check(restarted.state == NavigationSafetyState::kRecovering &&
            restarted.verification_only && !restarted.apply_allowed &&
            safety.recovery_streak() == 0,
        "interrupted recovery cannot bypass evidence on next good frame");

  // Timeout from an otherwise healthy state.
  VisualNavigationSafety timeout(opt);
  timeout.beginVisualFrame(good(10.0));
  timeout.noteRecoveryEvidence(10.0);
  timeout.beginVisualFrame(good(10.1));
  timeout.noteRecoveryEvidence(10.1);
  timeout.beginVisualFrame(good(10.2));
  timeout.noteRecoveryEvidence(10.2);
  timeout.beginVisualFrame(good(10.3));
  auto to = timeout.noteLioStamp(11.0);
  check(to.state == NavigationSafetyState::kVisualFallback &&
            to.reason.find("timeout") != std::string::npos,
        "missing visual frames trigger timeout fallback");

  // Cumulative correction is measured against raw LIO, not the previous frame.
  Eigen::Matrix4d T_base = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_out = Eigen::Matrix4d::Identity();
  T_out(0, 3) = 0.31;
  double cr = 0.0, cp = 0.0;
  std::string why;
  check(!timeout.cumulativeWithinLimits(T_out, T_base, &cr, &cp, &why) &&
            cp > 0.3,
        "cumulative position limit rejects large LIO-relative offset");
  T_out(0, 3) = 0.1;
  check(timeout.cumulativeWithinLimits(T_out, T_base, &cr, &cp, &why),
        "valid cumulative offset accepted");

  // Held-out residual: dx=(+1,+1) cancels r=(1,1), while a wrong candidate
  // doubles the residual. This checks the actual J sign convention.
  std::vector<superlivo_a::VisualResidualBlock> holdout{
      block(1.0, 1.0), block(-1.0, 2.0)};
  Eigen::VectorXd cancel(6);
  cancel << 0, 0, 0, 1, 1, 0;
  auto hm = superlivo_a::evaluateNavigationHoldout(holdout, cancel, opt);
  check(hm.passed && hm.after_rmse_px < hm.before_rmse_px,
        "correct held-out candidate improves residuals");
  auto bad_hm = superlivo_a::evaluateNavigationHoldout(holdout, -cancel, opt);
  check(!bad_hm.passed && bad_hm.reason == "holdout-worsened",
        "worsening held-out candidate rejected");
  holdout.pop_back();
  check(!superlivo_a::evaluateNavigationHoldout(holdout, cancel, opt).passed,
        "insufficient held-out evidence cannot recover");

  // Nonlinear geometric holdout: a world point at z=2 in the corrected camera
  // has u=320, while the measured feature is at u=330. Moving the camera +0.1 m
  // in x changes projection by -fx*0.1/2 ~= -32.34 px, so use a smaller,
  // analytically chosen translation to remove exactly the 10 px error.
  std::vector<superlivo_a::FeatureObs> features(1);
  features[0].id = 7;
  features[0].u = 330.0;
  features[0].v = 240.0;
  std::vector<superlivo_a::FeatureDepth> depths(1);
  depths[0].id = 7;
  depths[0].valid = true;
  depths[0].xyz_world = Eigen::Vector3d(0.0, 0.0, 2.0);
  superlivo_a::VisualResidualBlock geometric_block;
  geometric_block.id = 7;
  geometric_block.valid = true;
  geometric_block.residual = Eigen::Vector2d(10.0, 0.0);
  geometric_block.jacobian.setZero();
  std::vector<superlivo_a::VisualResidualBlock> geometric_holdout{
      geometric_block};
  Eigen::Matrix4d T_before = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_after = Eigen::Matrix4d::Identity();
  // Inputs are T_wc (camera -> world). T_cw translation is -p_wc, so a
  // negative world-x camera position gives positive p_cx and moves the
  // projection right from u=320 to the measured u=330.
  T_after(0, 3) = -10.0 * 2.0 / 646.78472;
  auto linear_seed = superlivo_a::evaluateNavigationHoldout(
      geometric_holdout, Eigen::VectorXd::Zero(6), opt);
  auto geometric = superlivo_a::evaluateGeometricHoldout(
      linear_seed, geometric_holdout, features, depths, T_before, T_after,
      646.78472, 646.65775, 320.0, 240.0);
  check(geometric.geometric_count == 1 &&
            std::abs(geometric.geometric_before_rmse_px - 10.0) < 1e-6 &&
            geometric.geometric_after_rmse_px < 1e-6 &&
            geometric.geometric_improved_frac == 1.0 &&
            geometric.geometric_median_gain_px > 9.99,
        "geometric holdout reprojects the same fixed anchor at both poses");
  check(geometric.passed == linear_seed.passed &&
            geometric.before_rmse_px == linear_seed.before_rmse_px &&
            geometric.after_rmse_px == linear_seed.after_rmse_px,
        "geometric evidence must not alter linear admission fields");
  depths[0].valid = false;
  auto missing_depth = superlivo_a::evaluateGeometricHoldout(
      linear_seed, geometric_holdout, features, depths, T_before, T_after,
      646.78472, 646.65775, 320.0, 240.0);
  check(missing_depth.geometric_count == 0 &&
            !std::isfinite(missing_depth.geometric_after_rmse_px),
        "missing depth is reported as unmeasured, not as zero error");

  if (failures) {
    std::cerr << failures << " visual navigation safety assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_visual_navigation_safety PASS\n";
  return EXIT_SUCCESS;
}
