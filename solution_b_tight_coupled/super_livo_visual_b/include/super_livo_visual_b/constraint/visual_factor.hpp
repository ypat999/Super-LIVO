#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_b {

/// Host ESKF uses a right-multiplied body rotation error and additive world
/// position error: R_wb <- R_wb Exp(dtheta), p_wb <- p_wb + dp_w.
struct VisualPose {
  Eigen::Matrix3d R_wb{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d p_wb{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_bc{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_bc{Eigen::Vector3d::Zero()};  ///< camera origin in body frame
};

struct ProjectionResult {
  bool valid{false};
  Eigen::Vector2d residual{Eigen::Vector2d::Zero()};  ///< observed - predicted
  Eigen::Matrix<double, 2, 6> jacobian{Eigen::Matrix<double, 2, 6>::Zero()};
  double depth{0.0};
};

inline Eigen::Matrix3d hat3(const Eigen::Vector3d& p) {
  Eigen::Matrix3d m;
  m << 0.0, -p.z(), p.y(), p.z(), 0.0, -p.x(), -p.y(), p.x(), 0.0;
  return m;
}

/// Project one fixed world point and differentiate with respect to the host
/// ESKF error [dtheta_body, dp_world]. The camera extrinsic is fixed.
inline ProjectionResult projectVisualPoint(const VisualPose& pose,
                                            const Eigen::Vector3d& p_w,
                                            double fx, double fy,
                                            double cx, double cy) {
  ProjectionResult out;
  const Eigen::Vector3d p_b = pose.R_wb.transpose() * (p_w - pose.p_wb);
  const Eigen::Vector3d p_c = pose.R_bc.transpose() * (p_b - pose.t_bc);
  if (!p_c.allFinite() || p_c.z() <= 1e-3) {
    return out;
  }

  const double z = p_c.z();
  const double inv_z = 1.0 / z;
  const double u = fx * p_c.x() * inv_z + cx;
  const double v = fy * p_c.y() * inv_z + cy;
  const Eigen::Matrix<double, 2, 3> dpi_dpc =
      (Eigen::Matrix<double, 2, 3>() << fx * inv_z, 0.0,
       -fx * p_c.x() * inv_z * inv_z, 0.0, fy * inv_z,
       -fy * p_c.y() * inv_z * inv_z)
          .finished();

  // p_c = R_cb (R_bw (p_w-p_wb) - t_bc)
  // Right body rotation: d p_b = -R_bw R_wb [p_b]x dtheta
  //                    = -[p_b]x dtheta.
  Eigen::Matrix<double, 3, 6> dpc_dx;
  dpc_dx.block<3, 3>(0, 0) = pose.R_bc.transpose() * hat3(p_b);
  dpc_dx.block<3, 3>(0, 3) = -pose.R_bc.transpose() * pose.R_wb.transpose();

  out.valid = true;
  out.depth = z;
  out.residual = Eigen::Vector2d::Zero();
  out.jacobian = dpi_dpc * dpc_dx;
  // The caller replaces this with observed_uv - predicted_uv. Keeping the
  // predicted projection separate avoids accidentally changing the sign of J.
  out.residual = Eigen::Vector2d(u, v);
  return out;
}

inline Eigen::Vector2d visualReprojectionResidual(double u_observed,
                                                  double v_observed,
                                                  const ProjectionResult& projection) {
  return Eigen::Vector2d(u_observed - projection.residual.x(),
                         v_observed - projection.residual.y());
}

/// Relative transform T_cs = T_wc^-1 T_ws between the current host pose and
/// the delayed image/source pose, expressed in the current body frame.
struct DelayedRelativePose {
  Eigen::Matrix3d R_cs{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_cs{Eigen::Vector3d::Zero()};
};

/// Keep the IMU-propagated relative motion fixed during the ESKF iterations.
/// At iteration zero this reproduces the measured source pose exactly; later
/// iterations carry the source pose along with the current state correction.
inline VisualPose delayedSourcePose(const VisualPose& current,
                                    const DelayedRelativePose& relative) {
  VisualPose source;
  source.R_wb = current.R_wb * relative.R_cs;
  source.p_wb = current.p_wb + current.R_wb * relative.t_cs;
  source.R_bc = current.R_bc;
  source.t_bc = current.t_bc;
  return source;
}

/// Jacobian dx_source / dx_current for the fixed relative transform. Error
/// states are [right body rotation, additive world position]. In particular,
/// the translation block contains the lever-arm term R_wc * hat(t_cs).
inline Eigen::Matrix<double, 6, 6> delayedSourceStateTransform(
    const Eigen::Matrix3d& R_wc, const DelayedRelativePose& relative) {
  Eigen::Matrix<double, 6, 6> T = Eigen::Matrix<double, 6, 6>::Identity();
  T.block<3, 3>(0, 0) = relative.R_cs.transpose();
  T.block<3, 3>(3, 0) = -R_wc * hat3(relative.t_cs);
  return T;
}

/// Convert a world-left camera perturbation factor to the host error coordinates.
/// xi_cam = [phi_world; rho_world], with T_wc <- Exp(xi) T_wc.
/// For p_wc = p_wb + R_wb t_bc:
///   phi_world = R_wb dtheta
///   rho_world = dp_w - hat(R_wb t_bc) R_wb dtheta.
inline Eigen::Matrix<double, 6, 6> hostFromCameraLeftTransform(
    const Eigen::Matrix3d& R_wb, const Eigen::Vector3d& t_bc) {
  Eigen::Matrix<double, 6, 6> M = Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Matrix3d Rwt = R_wb * hat3(t_bc);
  M.block<3, 3>(0, 0) = R_wb;
  M.block<3, 3>(3, 0) = -Rwt;
  return M;
}

}  // namespace superlivo_b
