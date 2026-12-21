#include "super_livo_visual_b/rotation_estimator.hpp"
#include "super_livo_visual_b/rotation_refiner.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace {

int failures = 0;

void expect(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

superlivo_b::RotationEstimator::Options estimatorOptions() {
  superlivo_b::RotationEstimator::Options options;
  options.fx = 500.0;
  options.fy = 500.0;
  options.cx = 320.0;
  options.cy = 240.0;
  options.min_inl = 20;
  options.seed_px = 2.0;
  return options;
}

}  // namespace

int main() {
  // ---- RotationEstimator：合成纯旋转 + 小基线平移 ----
  const auto options = estimatorOptions();
  superlivo_b::RotationEstimator estimator(options);
  const Eigen::Matrix3d R_c2_c1 =
      Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d t_c(0.01, -0.005, 0.002);

  std::vector<Eigen::Vector2d> a;
  std::vector<Eigen::Vector2d> b;
  std::srand(7);
  for (int i = 0; i < 120; ++i) {
    const double u = 20.0 + 600.0 * (std::rand() / static_cast<double>(RAND_MAX));
    const double v = 20.0 + 440.0 * (std::rand() / static_cast<double>(RAND_MAX));
    const double depth = 5.0 + 15.0 * (std::rand() / static_cast<double>(RAND_MAX));
    const Eigen::Vector3d x1((u - options.cx) / options.fx,
                             (v - options.cy) / options.fy, 1.0);
    const Eigen::Vector3d p2 = depth * (R_c2_c1 * x1) + t_c;
    if (p2.z() <= 0.1) continue;
    const Eigen::Vector2d uv2(options.fx * p2.x() / p2.z() + options.cx,
                              options.fy * p2.y() / p2.z() + options.cy);
    a.emplace_back(u, v);
    b.emplace_back(uv2);
  }
  const auto result = estimator.estimate(a, b, t_c);
  expect(result.usable, "rotation estimate should be usable");
  const Eigen::Matrix3d delta = result.R.transpose() * R_c2_c1;
  const double angle_error = std::abs(
      Eigen::AngleAxisd(delta).angle());
  expect(angle_error < 5e-3, "rotation estimate angle error too large: " +
                                 std::to_string(angle_error));
  expect(result.n_pairs == static_cast<int>(a.size()),
         "pair count should match");

  // ---- RotationRefiner：与 LIO 基线一致的视觉因子应保持零修正 ----
  superlivo_b::RotationRefiner::Options refiner_options;
  refiner_options.enable_bounds = false;
  superlivo_b::RotationRefiner refiner(refiner_options);
  const Eigen::Vector3d omega(0.0, 0.01, 0.0);
  const Eigen::Matrix3d Cw =
      superlivo_b::RotationRefiner::isotropicWhitening(0.05);
  Eigen::Matrix3d R_prev = Eigen::Matrix3d::Identity();
  for (int k = 1; k <= 8; ++k) {
    const Eigen::Matrix3d R_cur =
        Eigen::AngleAxisd(omega.y() * k, Eigen::Vector3d::UnitY())
            .toRotationMatrix();
    const Eigen::Matrix3d interval = R_cur.transpose() * R_prev;
    const Eigen::Vector3d r_vis = Eigen::AngleAxisd(interval).angle() *
                                  Eigen::AngleAxisd(interval).axis();
    const Eigen::Vector3d u = refiner.addFrame(R_cur, r_vis, Cw, true);
    expect(u.norm() < 1e-3, "consistent factor should yield near-zero correction");
    R_prev = R_cur;
  }

  // 有界投影：极端修正不应超过 clip。
  superlivo_b::RotationRefiner::Options bounded;
  bounded.enable_bounds = true;
  bounded.clip_deg = 0.1;
  superlivo_b::RotationRefiner bounded_refiner(bounded);
  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  for (int k = 1; k <= 4; ++k) {
    const Eigen::Matrix3d Rk =
        Eigen::AngleAxisd(0.01 * k, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const Eigen::Vector3d r_vis(0.0, 0.0, -0.01 + 0.05);
    const Eigen::Vector3d u = bounded_refiner.addFrame(Rk, r_vis, Cw, true);
    const double limit = bounded.clip_deg * M_PI / 180.0 + 1e-9;
    expect(u.norm() <= limit + 1e-6,
           "correction should respect clip bound");
  }
  (void)R0;

  if (failures == 0) {
    std::cout << "rotation_refinement: OK\n";
  }
  return failures == 0 ? 0 : 1;
}
