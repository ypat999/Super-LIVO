#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "super_livo_visual_a/update/visual_update.hpp"

namespace {

using superlivo_a::VisualUpdate;
using superlivo_a::VisualUpdateInput;

int failures = 0;

void check(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

bool near(double a, double b, double eps = 1e-10) {
  return std::abs(a - b) <= eps * std::max(1.0, std::abs(a) + std::abs(b));
}

}  // namespace

int main() {
  VisualUpdate::Options options;
  options.directional_prior_en = false;
  options.prior_rot_sigma = 0.02;
  options.prior_pos_sigma = 0.05;

  VisualUpdateInput input;
  input.H = Eigen::MatrixXd::Identity(6, 6);
  input.b = Eigen::VectorXd::Zero(6);
  input.b << 1.0, -2.0, 0.5, 4.0, -0.25, 0.75;
  input.quality = 1.0;

  Eigen::VectorXd dx;
  check(VisualUpdate::solveRegularized6D(input, 0.0, options, &dx) == false,
        "zero visual weight accepted");
  check(VisualUpdate::solveRegularized6D(input, 1.0, options, nullptr) == false,
        "null output accepted");

  check(VisualUpdate::solveRegularized6D(input, 1.0, options, &dx),
        "known diagonal system failed");
  const double kr = 1.0 / (0.02 * 0.02);
  const double kp = 1.0 / (0.05 * 0.05);
  const double damping = 1e-6 * std::max({1.0, 1.0 + kr, 1.0 + kp});
  const double expected[6] = {-1.0 / (1.0 + kr + damping),
                              2.0 / (1.0 + kr + damping),
                              -0.5 / (1.0 + kr + damping),
                              -4.0 / (1.0 + kp + damping),
                              0.25 / (1.0 + kp + damping),
                              -0.75 / (1.0 + kp + damping)};
  for (int i = 0; i < 6; ++i) {
    check(near(dx[i], expected[i]), "known H/b solution mismatch");
  }

  // quality=0 is clamped to 0.1 in the real update, not treated as zero.
  input.quality = 0.0;
  Eigen::VectorXd low_quality_dx;
  check(VisualUpdate::solveRegularized6D(input, 1.0, options, &low_quality_dx),
        "clamped-quality system failed");
  const double w = 0.1;
  const double damping_q = 1e-6 * std::max({1.0, w + kr, w + kp});
  const double expected0 = -w / (w + kr + damping_q);
  check(near(low_quality_dx[0], expected0), "quality lower clamp mismatch");

  input.quality = 1.0;
  input.H = Eigen::MatrixXd::Zero(6, 6);
  input.b = Eigen::VectorXd::Ones(6);
  check(VisualUpdate::solveRegularized6D(input, 1.0, options, &dx),
        "rank-deficient visual H should be regularized by prior");
  const double zero_h_dp = 1e-6 * std::max({1.0, kr, kp});
  check(dx.allFinite() && near(dx[3], -1.0 / (kp + zero_h_dp)),
        "zero-H prior-regularized solution mismatch");

  input.b.setZero();
  input.H(0, 0) = std::numeric_limits<double>::quiet_NaN();
  check(!VisualUpdate::solveRegularized6D(input, 1.0, options, &dx),
        "NaN H accepted");
  input.H = Eigen::MatrixXd::Identity(5, 5);
  input.b = Eigen::VectorXd::Zero(5);
  check(!VisualUpdate::solveRegularized6D(input, 1.0, options, &dx),
        "non-6x6 system accepted");
  input.H = Eigen::MatrixXd::Identity(6, 6);
  input.b = Eigen::VectorXd::Zero(6);
  input.b[2] = std::numeric_limits<double>::infinity();
  check(!VisualUpdate::solveRegularized6D(input, 1.0, options, &dx),
        "infinite b accepted");

  // Exercise the actual anisotropic position-prior construction.
  options.directional_prior_en = true;
  input.H = Eigen::MatrixXd::Identity(6, 6);
  input.b = Eigen::VectorXd::Zero(6);
  input.b[3] = 1.0;
  input.degen_severity = 1.0;
  input.degen_dir_w = Eigen::Vector3d::UnitX();
  check(VisualUpdate::solveRegularized6D(input, 1.0, options, &dx),
        "directional-prior system failed");
  check(std::isfinite(dx[3]) && dx[3] < 0.0 && dx[4] == 0.0,
        "directional-prior solve produced unexpected coupling");

  // apply() retains acceptance gates that are intentionally not part of the
  // read-only linear solve helper.
  VisualUpdate::Options apply_options;
  apply_options.enable = true;
  apply_options.directional_prior_en = false;
  apply_options.max_dx_norm = 1.0;
  VisualUpdate update(apply_options);
  VisualUpdateInput valid;
  valid.H = Eigen::MatrixXd::Identity(6, 6);
  valid.b = Eigen::VectorXd::Zero(6);
  valid.b[0] = 0.01;
  valid.valid_constraints = 20;
  valid.min_constraints = 12;
  superlivo_a::GateDecision decision;
  decision.mode = superlivo_a::VisualMode::kAssistUpdate;
  decision.visual_weight = 1.0;
  check(update.apply(valid, decision).accepted, "valid update was rejected");
  valid.valid_constraints = 11;
  check(!update.apply(valid, decision).accepted,
        "update accepted below min_constraints");
  valid.valid_constraints = 20;
  decision.mode = superlivo_a::VisualMode::kRejected;
  check(!update.apply(valid, decision).accepted, "rejected gate was accepted");
  decision.mode = superlivo_a::VisualMode::kAssistUpdate;
  valid.b[0] = 1e6;
  check(!update.apply(valid, decision).accepted, "oversized dx was accepted");

  if (failures != 0) {
    std::cerr << failures << " visual update assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_visual_update PASS\n";
  return EXIT_SUCCESS;
}
