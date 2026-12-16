#pragma once

#include "super_livo_b_lite/types.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <cmath>
#include <string>

namespace superlivo_b_lite {

struct Projection {
  bool valid{false};
  std::string rejection_reason;
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  Eigen::Vector3d p_c{Eigen::Vector3d::Zero()};
  PixelPoseJacobian J_pose{PixelPoseJacobian::Zero()};
  WorldJacobian J_world{WorldJacobian::Zero()};
};

inline Eigen::Matrix3d hat3(const Eigen::Vector3d& v) {
  return RelativeMotion::hat(v);
}

// h(P_w, T_wb) with fixed T_bc. J_pose = d(uv)/d[right body rotation error;
// world position error]. J_world = d(uv)/dP_w.
inline Projection projectWorldPoint(const BodyPose& body_pose,
                                    const BodyCameraExtrinsic& extrinsic,
                                    const Eigen::Vector3d& p_w,
                                    const CameraIntrinsics& intrinsics,
                                    double min_depth = 1e-3,
                                    int pixel_margin = 0) {
  Projection out;
  if (!body_pose.allFinite() || !extrinsic.allFinite() || !p_w.allFinite() ||
      !intrinsics.valid()) {
    out.rejection_reason = "NON_FINITE_OR_INVALID_INPUT";
    return out;
  }

  const Eigen::Vector3d p_b = body_pose.R_wb.transpose() *
                              (p_w - body_pose.p_wb);
  const Eigen::Vector3d p_c = extrinsic.R_bc.transpose() *
                              (p_b - extrinsic.t_bc);
  if (!p_c.allFinite() || p_c.z() <= min_depth) {
    out.rejection_reason = "BEHIND_CAMERA_OR_INVALID_DEPTH";
    return out;
  }

  const double z = p_c.z();
  const double inv_z = 1.0 / z;
  out.p_c = p_c;
  out.uv = {intrinsics.fx * p_c.x() * inv_z + intrinsics.cx,
            intrinsics.fy * p_c.y() * inv_z + intrinsics.cy};
  if (!intrinsics.contains(out.uv, pixel_margin)) {
    out.rejection_reason = "OUTSIDE_IMAGE";
    return out;
  }

  Eigen::Matrix<double, 2, 3> dpi_dpc = Eigen::Matrix<double, 2, 3>::Zero();
  dpi_dpc << intrinsics.fx * inv_z, 0.0,
      -intrinsics.fx * p_c.x() * inv_z * inv_z,
      0.0, intrinsics.fy * inv_z,
      -intrinsics.fy * p_c.y() * inv_z * inv_z;

  Eigen::Matrix<double, 3, 6> dpc_dbody = Eigen::Matrix<double, 3, 6>::Zero();
  dpc_dbody.block<3, 3>(0, 0) = extrinsic.R_bc.transpose() * hat3(p_b);
  dpc_dbody.block<3, 3>(0, 3) =
      -extrinsic.R_bc.transpose() * body_pose.R_wb.transpose();
  out.J_pose = dpi_dpc * dpc_dbody;

  const Eigen::Matrix3d dpc_dworld =
      extrinsic.R_bc.transpose() * body_pose.R_wb.transpose();
  out.J_world = dpi_dpc * dpc_dworld;
  out.valid = out.uv.allFinite() && out.J_pose.allFinite() &&
               out.J_world.allFinite();
  if (!out.valid) out.rejection_reason = "NON_FINITE_JACOBIAN";
  return out;
}

struct ReprojectionObservation {
  std::uint64_t image_id{0};
  std::uint64_t observation_id{0};
  std::uint64_t anchor_id{0};
  std::uint64_t map_epoch{0};

  Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
  Eigen::Vector2d uv_observed{Eigen::Vector2d::Zero()};
  Eigen::Matrix3d sigma_world{Eigen::Matrix3d::Zero()};
  bool map_covariance_declared{false};

  double sigma_track_px{1.5};
  double sigma_association_px{0.5};
  double quality{1.0};
  double anchor_age_s{0.0};
  int anchor_source{0};
};

struct LinearizedObservation {
  bool valid{false};
  std::string rejection_reason;
  ReprojectionObservation source;
  Projection projection;

  Eigen::Vector2d r{Eigen::Vector2d::Zero()};  // z - h(x)
  Eigen::Matrix<double, 2, kErrorStateDim> H{
      Eigen::Matrix<double, 2, kErrorStateDim>::Zero()};
  Eigen::Matrix2d R{Eigen::Matrix2d::Identity()};
  // mahalanobis_sq = r^T R^-1 r; innovation_nis additionally includes the
  // predicted state uncertainty through S = H P H^T + R.
  double mahalanobis_sq{0.0};
  double innovation_nis{0.0};

  double pixelNorm() const { return r.norm(); }
};

inline Eigen::Matrix2d observationCovariance(
    const Projection& projection, const ReprojectionObservation& obs) {
  const double track_var = obs.sigma_track_px * obs.sigma_track_px;
  const double assoc_var =
      obs.sigma_association_px * obs.sigma_association_px;
  return track_var * Eigen::Matrix2d::Identity() +
         assoc_var * Eigen::Matrix2d::Identity() +
         projection.J_world * obs.sigma_world * projection.J_world.transpose();
}

// Linearizes one fixed map point. When rel is null, body_pose is the actual
// image/source pose; otherwise body_pose is the current host pose and the
// source pose follows the fixed relative motion.
inline LinearizedObservation linearizeReprojection(
    const ReprojectionObservation& obs, const BodyPose& host_pose,
    const BodyCameraExtrinsic& extrinsic, const CameraIntrinsics& intrinsics,
    const RelativeMotion* rel = nullptr, double min_depth = 1e-3,
    int pixel_margin = 0) {
  LinearizedObservation out;
  out.source = obs;

  const BodyPose source_pose =
      rel == nullptr ? host_pose : rel->sourcePose(host_pose);
  out.projection = projectWorldPoint(source_pose, extrinsic, obs.p_w,
                                     intrinsics, min_depth, pixel_margin);
  if (!out.projection.valid) {
    out.rejection_reason = out.projection.rejection_reason;
    return out;
  }
  if (!obs.uv_observed.allFinite() ||
      !std::isfinite(obs.sigma_track_px) || obs.sigma_track_px <= 0.0 ||
      !std::isfinite(obs.sigma_association_px) ||
      obs.sigma_association_px < 0.0 ||
      !obs.sigma_world.allFinite() || !obs.map_covariance_declared) {
    out.rejection_reason = "INVALID_OR_UNDECLARED_OBSERVATION_NOISE";
    return out;
  }
  const double sigma_scale = std::max(
      1.0, obs.sigma_world.cwiseAbs().maxCoeff());
  if ((obs.sigma_world - obs.sigma_world.transpose()).norm() >
      1e-12 * sigma_scale) {
    out.rejection_reason = "NON_SYMMETRIC_MAP_COVARIANCE";
    return out;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> world_eig(obs.sigma_world);
  if (world_eig.info() != Eigen::Success ||
      world_eig.eigenvalues().minCoeff() <= 0.0) {
    out.rejection_reason = "NON_POSITIVE_DEFINITE_MAP_COVARIANCE";
    return out;
  }

  out.r = obs.uv_observed - out.projection.uv;
  PixelPoseJacobian J_source = out.projection.J_pose;
  if (rel != nullptr) {
    J_source = J_source * rel->stateTransform(host_pose.R_wb);
  }
  out.H.block<2, 6>(0, 0) = J_source;
  out.R = observationCovariance(out.projection, obs);

  Eigen::LDLT<Eigen::Matrix2d> ldlt(out.R);
  if (ldlt.info() != Eigen::Success || !out.R.allFinite()) {
    out.rejection_reason = "INVALID_R_COVARIANCE";
    return out;
  }
  out.mahalanobis_sq = out.r.dot(ldlt.solve(out.r));
  out.valid = out.r.allFinite() && out.H.allFinite() &&
              std::isfinite(out.mahalanobis_sq) &&
              out.mahalanobis_sq >= 0.0;
  if (!out.valid) out.rejection_reason = "NON_FINITE_RESIDUAL_OR_MAHALANOBIS";
  return out;
}

}  // namespace superlivo_b_lite
