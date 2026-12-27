#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_a {

/// Fixed-target pose correction observation for Super-LIO's right-multiplied
/// rotation error and world-frame position update.
///
/// At the first ESKF iteration:
///   Rt = Rd*R0, pt = Rd*p0 + td.
/// Every later iteration observes the SAME Rt/pt, while r is the correction
/// still required from the current state.  In the information-form UpdateObserve
/// convention, A = -dr/d(delta), HTVH = A^T V^-1 A and HTVr = A^T V^-1 r.
class EskfPoseObservation {
 public:
  void reset(const Eigen::Matrix3d& Rd, const Eigen::Vector3d& td) {
    Rd_ = Rd;
    td_ = td;
    ready_ = false;
  }

  static Eigen::Matrix3d rightJacobianInverse(const Eigen::Vector3d& phi) {
    const double t2 = phi.squaredNorm();
    const double theta = std::sqrt(t2);
    const Eigen::Matrix3d K = hat(phi);
    double c2;
    if (theta < 1e-4) {
      c2 = 1.0/12.0 + t2/720.0 + t2*t2/30240.0;
    } else {
      const double s = std::sin(theta);
      c2 = 1.0/t2 - (1.0+std::cos(theta))/(2.0*theta*s);
    }
    return Eigen::Matrix3d::Identity() + 0.5*K + c2*K*K;
  }

  void observe(const Eigen::Matrix3d& R, const Eigen::Vector3d& p,
               Eigen::Matrix<double, 6, 1>& r,
               Eigen::Matrix<double, 6, 6>& H,
               bool exact_rotation_jacobian = true) {
    if (!ready_) {
      R_target_ = Rd_ * R;
      p_target_ = Rd_ * p + td_;
      ready_ = true;
    }
    const Eigen::Matrix3d E = R.transpose() * R_target_;
    const Eigen::AngleAxisd aa(E);
    const double angle = aa.angle();
    Eigen::Vector3d phi = Eigen::Vector3d::Zero();
    if (angle > 1e-12) {
      phi = aa.axis() * angle;
    } else {
      // Stable near identity: log(E) ~ vee(E-E^T)/2.
      phi << E(2,1)-E(1,2), E(0,2)-E(2,0), E(1,0)-E(0,1);
      phi *= 0.5;
    }
    r.head<3>() = phi;
    r.tail<3>() = p_target_ - p;
    H.setIdentity();
    if (exact_rotation_jacobian) {
      H.block<3,3>(0,0) = rightJacobianInverse(phi) * E.transpose();
    }
  }

  bool ready() const { return ready_; }
  const Eigen::Matrix3d& R_target() const { return R_target_; }
  const Eigen::Vector3d& p_target() const { return p_target_; }

  static bool timeAllowed(double stamp, double current, double max_dt) {
    return std::isfinite(stamp) && std::isfinite(current) &&
           std::isfinite(max_dt) && max_dt >= 0.0 &&
           std::abs(current-stamp) <= max_dt;
  }

 private:
  static Eigen::Matrix3d hat(const Eigen::Vector3d& w) {
    Eigen::Matrix3d K;
    K << 0., -w.z(), w.y(), w.z(), 0., -w.x(), -w.y(), w.x(), 0.;
    return K;
  }

  Eigen::Matrix3d Rd_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d td_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_target_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d p_target_{Eigen::Vector3d::Zero()};
  bool ready_{false};
};

}  // namespace superlivo_a
