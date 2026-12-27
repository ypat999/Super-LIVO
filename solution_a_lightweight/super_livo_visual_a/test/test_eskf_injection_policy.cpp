#include <cmath>
#include <iostream>
#include <string>

#include "super_livo_visual_a/update/eskf_injection_policy.hpp"

namespace {

using superlivo_a::EskfInjectionCandidate;
using superlivo_a::EskfInjectionPolicyOptions;

int failures = 0;

void expect(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

void expectReason(const EskfInjectionPolicyOptions& options,
                 const EskfInjectionCandidate& candidate,
                 const std::string& reason, const std::string& message) {
  const auto d = superlivo_a::evaluateEskfInjectionPolicy(options, candidate);
  expect(!d.allowed && d.reason == reason,
         message + " (got allowed=" + std::to_string(d.allowed) +
             ", reason=" + d.reason + ", expected=" + reason + ")");
}

EskfInjectionCandidate validCandidate() {
  EskfInjectionCandidate c;
  c.stamp = 10.0;
  c.host_stamp = 10.05;
  c.trust_after = true;
  c.trust_ok = true;
  c.pose_ok = true;
  c.update_accepted = true;
  c.finite_dx = true;
  c.finite_pose_target = true;
  c.tracked = 100;
  c.constraints = 90;
  c.rmse_px = 2.0;
  c.condition = 1000.0;
  c.degeneracy = 0.8;
  c.degeneracy_valid = true;
  c.navigation_apply_allowed = 1;
  c.holdout_count = 20;
  c.holdout_before_rmse = 2.0;
  c.holdout_after_rmse = 1.8;
  c.holdout_passed = true;
  c.rot_step_rad = 0.001;
  c.pos_step_m = 0.01;
  c.covariance_rot = Eigen::Vector3d::Constant(0.01);
  c.covariance_pos = Eigen::Vector3d::Constant(0.04);
  return c;
}

}  // namespace

int main() {
  EskfInjectionPolicyOptions o;
  o.mode = "gated";
  const auto c0 = validCandidate();
  const auto good = superlivo_a::evaluateEskfInjectionPolicy(o, c0);
  expect(good.allowed && good.reason == "accepted", "valid gated candidate");
  expect(good.rot_sigma_rad >= o.rot_sigma_floor_rad &&
             good.pos_sigma_m >= o.pos_sigma_floor_m,
         "sigma floors");
  expect(good.info_ratio_effective > o.info_ratio,
         "degenerate severity increases permitted information");

  auto c = c0;
  c.host_stamp = 10.4;
  expectReason(o, c, "stale-or-dt", "stale candidate");
  c = c0;
  c.host_stamp = 9.99;
  expectReason(o, c, "future-stamp", "future stamp beyond tolerance rejected");
  c = c0;
  c.host_stamp = 9.998;
  expect(evaluateEskfInjectionPolicy(o, c).allowed,
         "small exposure/LIO quantization future offset tolerated");
  c = c0;
  c.trust_after = false;
  expectReason(o, c, "waiting-trust-after-callback", "pre-Trust rejected");
  c = c0;
  c.trust_ok = false;
  expectReason(o, c, "trust-suspect-or-lost", "Trust degradation rejected");
  c = c0;
  c.need_converge = true;
  expectReason(o, c, "eskf-need-converge", "nonconverged ESKF rejected");
  c = c0;
  c.last_inject_frame = c.frame;
  expectReason(o, c, "same-frame-consumed", "same frame duplicate rejected");
  c = c0;
  c.last_inject_stamp = 9.95;
  expectReason(o, c, "rate-limited", "minimum injection interval");
  c = c0;
  c.rmse_px = 9.0;
  expectReason(o, c, "rmse-too-large", "RMSE gate");
  c = c0;
  c.condition = 1.0e12;
  expectReason(o, c, "condition-too-large", "condition gate");
  c = c0;
  c.pixel_outlier_ratio = 0.20;
  o.max_pixel_outlier_ratio = 0.05;
  expectReason(o, c, "pixel-outlier-ratio-too-large",
               "pixel outlier ratio gate");
  c.pixel_outlier_ratio = -1.0;
  expectReason(o, c, "pixel-outlier-ratio-unavailable",
               "enabled outlier gate rejects unmeasured ratio");
  c.pixel_outlier_ratio = 0.04;
  expect(evaluateEskfInjectionPolicy(o, c).allowed,
         "pixel outlier ratio below threshold passes");
  o.max_pixel_outlier_ratio = 1.0;
  c.pixel_outlier_ratio = -1.0;
  expect(evaluateEskfInjectionPolicy(o, c).allowed,
         "default-disabled outlier gate preserves old behavior");
  expect(std::abs(superlivo_a::reprojectionPixelOutlierRatio(90, 10) - 0.1) < 1e-12,
         "outlier ratio includes accepted and rejected blocks");
  expect(superlivo_a::reprojectionPixelOutlierRatio(-1, 10) < 0.0,
         "negative accepted count means unavailable");
  c = c0;
  c.degeneracy_valid = false;
  expectReason(o, c, "degeneracy-unavailable", "missing degradation signature");
  c = c0;
  c.degeneracy = 0.0;
  expectReason(o, c, "lidar-not-degraded", "degradation trigger");
  c = c0;
  c.pos_step_m = 0.2;
  expectReason(o, c, "step-too-large", "position jump limit");
  c = c0;
  c.holdout_count = 2;
  expectReason(o, c, "insufficient-holdout", "empty/small holdout not independent evidence");
  c = c0;
  c.holdout_passed = false;
  expectReason(o, c, "holdout-failed", "failed holdout rejected");
  c = c0;
  c.holdout_after_rmse = 4.0;
  expectReason(o, c, "holdout-worsened", "worsened holdout rejected");
  c = c0;
  c.navigation_apply_allowed = 0;
  expectReason(o, c, "navigation-apply-disallowed", "navigation safety state");
  c = c0;
  c.navigation_apply_allowed = -1;
  expectReason(o, c, "navigation-safety-unavailable",
               "disabled navigation safety is not evidence of permission");
  c = c0;
  c.update_accepted = false;
  expectReason(o, c, "visual-update-rejected", "rejected visual update");

  // Staged host evaluation intentionally bypasses only the post-Trust phase,
  // because the wait/commit point is before checkPoseTrust. It must not become
  // a bypass for quality, holdout, convergence, step or degradation gates.
  auto staged_policy = o;
  staged_policy.mode = "gated";
  staged_policy.require_trust_after = false;
  staged_policy.require_trust_ok = false;
  c = c0;
  c.trust_after = false;
  c.trust_ok = true;
  expect(superlivo_a::evaluateEskfInjectionPolicy(staged_policy, c).allowed,
         "staged pre-Trust candidate uses explicit pre-Trust admission");
  c.rmse_px = 9.0;
  expectReason(staged_policy, c, "rmse-too-large",
               "staged retains visual quality gate");
  c = c0;
  c.trust_after = false;
  c.holdout_count = 0;
  expectReason(staged_policy, c, "insufficient-holdout",
               "staged retains independent holdout gate");
  c = c0;
  expect(superlivo_a::injectionPolicyModeValid("staged"),
         "staged is a valid injection mode");

  o.mode = "shadow";
  auto shadow = superlivo_a::evaluateEskfInjectionPolicy(o, c0);
  expect(shadow.allowed && shadow.reason == "shadow-would-apply",
         "shadow observes admission without applying");
  o.mode = "off";
  expectReason(o, c0, "mode-off", "off mode");
  o.mode = "gated";
  o.diagnostic_only = true;
  auto diagnostic = superlivo_a::evaluateEskfInjectionPolicy(o, c0);
  expect(!diagnostic.allowed && diagnostic.reason == "diagnostic-only",
         "diagnostic bypass never grants injection permission");
  o.diagnostic_only = false;

  o = EskfInjectionPolicyOptions{};
  o.mode = "gated";
  o.info_ratio = 0.5;
  o.degenerate_info_boost = 0.0;
  c = c0;
  c.covariance_rot.setConstant(1.0e-8);
  c.covariance_pos.setConstant(1.0e-8);
  auto capped = superlivo_a::evaluateEskfInjectionPolicy(o, c);
  expect(capped.allowed, "small covariance still admissible");
  expect(std::abs(capped.rot_sigma_rad - o.rot_sigma_floor_rad) < 1.0e-12,
         "rotation information cap reaches sigma floor");
  expect(std::abs(capped.pos_sigma_m - o.pos_sigma_floor_m) < 1.0e-12,
         "position information cap reaches sigma floor");

  o.info_ratio = 100.0;
  c.covariance_rot.setConstant(1.0);
  c.covariance_pos.setConstant(1.0);
  auto ratio_limited = superlivo_a::evaluateEskfInjectionPolicy(o, c);
  expect(std::abs(ratio_limited.rot_information_cap - 100.0) < 1.0e-12,
         "rotation information relative to P is bounded");
  expect(std::abs(ratio_limited.pos_information_cap - 100.0) < 1.0e-12,
         "position information relative to P is bounded");

  if (failures == 0) std::cout << "test_eskf_injection_policy: PASS\n";
  return failures == 0 ? 0 : 1;
}
