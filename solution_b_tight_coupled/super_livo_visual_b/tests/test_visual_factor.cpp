#include <cmath>
#include <iostream>

#include <Eigen/Geometry>

#include "super_livo_visual_b/constraint/visual_factor.hpp"

namespace {

using superlivo_b::VisualPose;

Eigen::Matrix3d rotation(const Eigen::Vector3d& w) {
  return Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
}

Eigen::Vector2d project(const VisualPose& pose, const Eigen::Vector3d& p_w) {
  const Eigen::Vector3d p_c =
      pose.R_bc.transpose() *
      (pose.R_wb.transpose() * (p_w - pose.p_wb) - pose.t_bc);
  return {420.0 * p_c.x() / p_c.z() + 320.0,
          421.0 * p_c.y() / p_c.z() + 240.0};
}

bool checkCase(const VisualPose& pose, const Eigen::Vector3d& p_w) {
  const auto projection = superlivo_b::projectVisualPoint(pose, p_w, 420.0, 421.0, 320.0, 240.0);
  if (!projection.valid) {
    std::cerr << "projection invalid\n";
    return false;
  }
  constexpr double h = 1e-6;
  double max_error = 0.0;
  for (int col = 0; col < 6; ++col) {
    VisualPose plus = pose;
    VisualPose minus = pose;
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta(col < 3 ? col : col - 3) = h;
    if (col < 3) {
      plus.R_wb = pose.R_wb * rotation(delta);
      minus.R_wb = pose.R_wb * rotation(-delta);
    } else {
      plus.p_wb += delta;
      minus.p_wb -= delta;
    }
    const Eigen::Vector2d j_num =
        (project(plus, p_w) - project(minus, p_w)) / (2.0 * h);
    const double error = (j_num - projection.jacobian.col(col)).norm();
    max_error = std::max(max_error, error);
    if (error > 2e-4 * (1.0 + j_num.norm())) {
      std::cerr << "column " << col << " error " << error << " numeric "
                << j_num.transpose() << " analytic "
                << projection.jacobian.col(col).transpose() << "\n";
      return false;
    }
  }
  std::cout << "max jacobian error " << max_error << "\n";
  return true;
}

}  // namespace

int main() {
  VisualPose pose;
  pose.R_wb = rotation(Eigen::Vector3d(0.2, -0.3, 0.1));
  pose.p_wb = {2.0, -1.0, 0.4};
  pose.R_bc = rotation(Eigen::Vector3d(0.05, 0.02, -0.1));
  pose.t_bc = {0.12, -0.08, 0.04};
  if (!checkCase(pose, {2.7, -0.6, 5.2})) return 1;
  if (!checkCase(pose, {-1.0, 2.0, 8.0})) return 1;

  pose.t_bc.setZero();
  if (!checkCase(pose, {2.7, -0.6, 5.2})) return 1;

  // Delayed source pose: fixed relative motion and full 6x6 current->source map.
  superlivo_b::DelayedRelativePose relative;
  relative.R_cs = rotation(Eigen::Vector3d(0.15, -0.22, 0.08));
  relative.t_cs = {0.12, -0.04, -0.08};
  const Eigen::Vector3d p_w{2.7, -0.6, 5.2};
  const auto source0 = superlivo_b::delayedSourcePose(pose, relative);
  const auto source_projection =
      superlivo_b::projectVisualPoint(source0, p_w, 420.0, 421.0, 320.0, 240.0);
  const auto T = superlivo_b::delayedSourceStateTransform(pose.R_wb, relative);
  const Eigen::Matrix<double, 2, 6> analytic = source_projection.jacobian * T;
  constexpr double delayed_h = 1e-6;
  for (int col = 0; col < 6; ++col) {
    VisualPose plus = pose;
    VisualPose minus = pose;
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta(col < 3 ? col : col - 3) = delayed_h;
    if (col < 3) {
      plus.R_wb = pose.R_wb * rotation(delta);
      minus.R_wb = pose.R_wb * rotation(-delta);
    } else {
      plus.p_wb += delta;
      minus.p_wb -= delta;
    }
    const auto src_plus = superlivo_b::delayedSourcePose(plus, relative);
    const auto src_minus = superlivo_b::delayedSourcePose(minus, relative);
    const Eigen::Vector2d j_num =
        (project(src_plus, p_w) - project(src_minus, p_w)) / (2.0 * delayed_h);
    const double error = (j_num - analytic.col(col)).norm();
    if (error > 2e-4 * (1.0 + j_num.norm())) {
      std::cerr << "delayed column " << col << " error " << error << "\n";
      return 1;
    }
  }

  const Eigen::Matrix3d R = rotation(Eigen::Vector3d(0.3, 0.1, -0.2));
  const Eigen::Vector3d t(0.2, -0.1, 0.05);
  const auto M = superlivo_b::hostFromCameraLeftTransform(R, t);
  const Eigen::Vector3d dtheta(0.01, -0.02, 0.03);
  const Eigen::Vector3d dp(0.04, 0.01, -0.02);
  const Eigen::Matrix<double, 6, 1> dx = (Eigen::Matrix<double, 6, 1>() << dtheta, dp).finished();
  const auto xi = M * dx;
  const Eigen::Vector3d expected_rho = dp - R * t.cross(dtheta);
  if ((xi.head<3>() - R * dtheta).norm() > 1e-12 ||
      (xi.tail<3>() - expected_rho).norm() > 1e-12) {
    std::cerr << "left-to-right transform failed\n";
    return 1;
  }

  std::cout << "visual factor tests passed\n";
  return 0;
}
