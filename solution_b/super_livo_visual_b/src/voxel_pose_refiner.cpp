#include "super_livo_visual_b/voxel_pose_refiner.hpp"

#include "super_livo_visual_b/projection.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace superlivo_b {

namespace {

Eigen::Matrix3d so3Exp(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

Eigen::Vector3d so3Log(const Eigen::Matrix3d& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

}  // namespace

VoxelPoseRefinement refinePoseWithVoxelPatches(
    const std::vector<VoxelPatchMatch>& matches, const BodyPose& raw_source,
    const BodyCameraExtrinsic& extrinsic, const CameraIntrinsics& intrinsics,
    const VoxelPoseRefinerOptions& options) {
  VoxelPoseRefinement result;
  result.matches = static_cast<int>(matches.size());
  result.refined_source = raw_source;
  if (!raw_source.allFinite() || !extrinsic.allFinite() ||
      !intrinsics.valid()) {
    result.reason = "INVALID_INPUT";
    return result;
  }
  if (result.matches < std::max(1, options.min_matches)) {
    result.reason = "TOO_FEW_MATCHES";
    return result;
  }

  BodyPose pose = raw_source;
  const double prior_pos_weight =
      options.prior_pos_sigma_m > 1e-9
          ? 1.0 / (options.prior_pos_sigma_m * options.prior_pos_sigma_m)
          : 0.0;
  const double prior_rot_weight =
      options.prior_rot_sigma_rad > 1e-9
          ? 1.0 / (options.prior_rot_sigma_rad * options.prior_rot_sigma_rad)
          : 0.0;
  int last_inliers = 0;
  for (int iter = 0; iter < std::max(1, options.max_iterations); ++iter) {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    if (prior_pos_weight > 0.0 || prior_rot_weight > 0.0) {
      const Eigen::Vector3d total_rot =
          so3Log(raw_source.R_wb.transpose() * pose.R_wb);
      const Eigen::Vector3d total_pos = pose.p_wb - raw_source.p_wb;
      H.block<3, 3>(0, 0) += prior_rot_weight * Eigen::Matrix3d::Identity();
      H.block<3, 3>(3, 3) += prior_pos_weight * Eigen::Matrix3d::Identity();
      g.head<3>() -= prior_rot_weight * total_rot;
      g.tail<3>() -= prior_pos_weight * total_pos;
    }
    int inliers = 0;
    for (const auto& m : matches) {
      if (!m.p_world.allFinite() || !std::isfinite(m.u) ||
          !std::isfinite(m.v)) {
        continue;
      }
      const Projection proj = projectWorldPoint(
          pose, extrinsic, m.p_world, intrinsics, options.min_depth, 0);
      if (!proj.valid) continue;
      const Eigen::Vector2d residual =
          Eigen::Vector2d(m.u, m.v) - proj.uv;
      const double norm = residual.norm();
      if (!std::isfinite(norm) || norm > 20.0) continue;
      double weight = 1.0;
      const double robust = std::max(1e-3, options.robust_px);
      if (norm > robust) weight = robust / norm;
      if (m.ncc > 0.0F) {
        weight *= std::clamp(static_cast<double>(m.ncc), 0.5, 1.0);
      }
      H += weight * proj.J_pose.transpose() * proj.J_pose;
      g += weight * proj.J_pose.transpose() * residual;
      ++inliers;
    }
    last_inliers = inliers;
    if (inliers < std::max(1, options.min_matches)) {
      result.inliers = inliers;
      result.reason = "TOO_FEW_INLIERS";
      return result;
    }
    const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(H);
    if (ldlt.info() != Eigen::Success) {
      result.inliers = inliers;
      result.reason = "SOLVE_FAILED";
      return result;
    }
    Eigen::Matrix<double, 6, 1> delta = ldlt.solve(g);
    if (!delta.allFinite()) {
      result.inliers = inliers;
      result.reason = "NON_FINITE_STEP";
      return result;
    }
    Eigen::Vector3d step_rot = delta.head<3>();
    Eigen::Vector3d step_pos = delta.tail<3>();
    const double rot_norm = step_rot.norm();
    const double pos_norm = step_pos.norm();
    if (rot_norm > 0.05) step_rot *= 0.05 / rot_norm;
    if (pos_norm > 0.10) step_pos *= 0.10 / pos_norm;
    pose.R_wb = pose.R_wb * so3Exp(step_rot);
    pose.p_wb += step_pos;
    result.iterations = iter + 1;
    if (step_rot.norm() < 1e-7 && step_pos.norm() < 1e-6) break;
  }

  // Bound the total correction relative to the raw LIO source pose.
  const Eigen::Vector3d total_rot =
      so3Log(raw_source.R_wb.transpose() * pose.R_wb);
  Eigen::Vector3d bounded_rot = total_rot;
  const double max_rot = std::max(0.0, options.max_rot_rad);
  if (bounded_rot.norm() > max_rot && bounded_rot.norm() > 1e-12) {
    bounded_rot *= max_rot / bounded_rot.norm();
  }
  Eigen::Vector3d bounded_pos = pose.p_wb - raw_source.p_wb;
  const double max_pos = std::max(0.0, options.max_pos_m);
  if (bounded_pos.norm() > max_pos && bounded_pos.norm() > 1e-12) {
    bounded_pos *= max_pos / bounded_pos.norm();
  }
  pose.R_wb = raw_source.R_wb * so3Exp(bounded_rot);
  pose.p_wb = raw_source.p_wb + bounded_pos;

  double sum_sq = 0.0;
  int rms_count = 0;
  for (const auto& m : matches) {
    if (!m.p_world.allFinite() || !std::isfinite(m.u) ||
        !std::isfinite(m.v)) {
      continue;
    }
    const Projection proj = projectWorldPoint(
        pose, extrinsic, m.p_world, intrinsics, options.min_depth, 0);
    if (!proj.valid) continue;
    const Eigen::Vector2d residual = Eigen::Vector2d(m.u, m.v) - proj.uv;
    if (!residual.allFinite()) continue;
    sum_sq += residual.squaredNorm();
    ++rms_count;
  }
  const double rms =
      rms_count > 0 ? std::sqrt(sum_sq / static_cast<double>(rms_count))
                    : 1e9;
  result.rms_px = rms;
  result.inliers = last_inliers;
  if (last_inliers < std::max(1, options.min_matches) ||
      rms > options.max_rms_px) {
    result.reason = "POOR_FIT";
    return result;
  }

  result.valid = true;
  result.reason = "OK";
  result.refined_source = pose;
  result.R_delta = pose.R_wb * raw_source.R_wb.transpose();
  result.t_delta = pose.p_wb - result.R_delta * raw_source.p_wb;
  result.dx_pos_m = (pose.p_wb - raw_source.p_wb).norm();
  result.dx_rot_rad = bounded_rot.norm();
  return result;
}

}  // namespace superlivo_b
