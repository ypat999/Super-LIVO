#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include <ceres/ceres.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_mapping_e/common/types.hpp"
#include "super_livo_mapping_e/trajectory/imu_preintegration.hpp"

namespace super_livo_mapping_e {

// Quaternion helpers in this header are deliberately independent of Sophus.
// They are Ceres-Jet compatible and use the same SO3 exponential/logarithm
// conventions as common/se3.hpp.
namespace imu_factor_detail {

template <typename T>
using Vec3 = Eigen::Matrix<T, 3, 1>;

template <typename T>
Eigen::Quaternion<T> expSO3(const Vec3<T>& w) {
  const T theta2 = w.squaredNorm();
  const T half = T(0.5);
  if (theta2 < T(1e-12)) {
    // q_w = cos(theta/2), q_v = sinc(theta/2) * w/2.
    const T qw = T(1.0) - theta2 / T(8.0) + theta2 * theta2 / T(384.0);
    const T s = half * (T(1.0) - theta2 / T(24.0) + theta2 * theta2 / T(1920.0));
    return Eigen::Quaternion<T>(qw, s * w.x(), s * w.y(), s * w.z());
  }
  const T theta = sqrt(theta2);
  const T half_theta = theta * half;
  const T s = sin(half_theta) / theta;
  return Eigen::Quaternion<T>(cos(half_theta), s * w.x(), s * w.y(), s * w.z());
}

template <typename T>
Vec3<T> logSO3(const Eigen::Quaternion<T>& q_in) {
  Eigen::Quaternion<T> q = q_in;
  const T norm = q.norm();
  if (!(norm > T(0.0))) return Vec3<T>::Zero();
  q.coeffs() /= norm;  // Eigen order [x,y,z,w].
  if (q.w() < T(0.0)) q.coeffs() = -q.coeffs();

  const T n2 = q.vec().squaredNorm();
  if (n2 < T(1e-12)) {
    // 2*atan2(n,w)/n with w > 0; series avoids 0/0 at identity.
    const T w2 = q.w() * q.w();
    const T scale = T(2.0) / q.w() -
                    T(2.0) * n2 / (T(3.0) * q.w() * w2);
    return q.vec() * scale;
  }
  const T n = sqrt(n2);
  const T angle_over_n = T(2.0) * atan2(n, q.w()) / n;
  return q.vec() * angle_over_n;
}

inline void writePose(const Pose3d& T, double* x) {
  const Eigen::Quaterniond q(T.linear());
  x[0] = q.w();
  x[1] = q.x();
  x[2] = q.y();
  x[3] = q.z();
  x[4] = T.translation().x();
  x[5] = T.translation().y();
  x[6] = T.translation().z();
}

inline double biasSigma(double noise_density, double dt) {
  const double sigma = noise_density * std::sqrt(std::max(dt, 0.0));
  // A zero/unknown density must not produce a numerically infinite weight.
  return std::max(sigma, 1e-8);
}

}  // namespace imu_factor_detail

// Fifteen-row IMU residual for adjacent IMU states:
//   [r_R(3), r_v(3), r_p(3), r_bg(3), r_ba(3)]
// with raw definitions
//   r_R  = Log((dR Exp(Jr_bg dbg))^T R_wi_i^T R_wi_j)
//   r_v  = R_wi_i^T (v_j-v_i-g_w dt) - (dv+Jv_bg dbg+Jv_ba dba)
//   r_p  = R_wi_i^T (p_j-p_i-v_i dt-0.5 g_w dt^2)
//          - (dp+Jp_bg dbg+Jp_ba dba)
//   r_bg = bg_j-bg_i, r_ba=ba_j-ba_i.
// T_wi maps IMU to world and g_w is the gravity vector in world (for example
// (0,0,-9.81)); accelerometer measurements are specific force.
//
// Parameter blocks are exactly:
//   pose_i[7] = q[w,x,y,z],p_wi; v_i[3]; bg_i[3]; ba_i[3];
//   pose_j[7]; v_j[3]; bg_j[3]; ba_j[3].
// Use E's WorldPoseParameterization (world-left update) for both pose blocks.
//
// The first nine rows are whitened by cov=L L^T as L^{-1} r. By default the
// last six rows are bias random-walk residuals with sigma=noise*sqrt(dt).
// If separate BiasRandomWalkFactor3/BiasRandomWalkFactor6 objects are added,
// construct this factor with include_bias_rows=false: rows 9..14 then have
// zero information and do not duplicate the random-walk constraint.
class ImuFactor {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuFactor(std::shared_ptr<const Preintegration> preint,
            const Vector3d& gravity_w = Vector3d(0.0, 0.0, -9.81),
            bool include_bias_rows = true)
      : preint_(std::move(preint)),
        gravity_w_(gravity_w),
        include_bias_rows_(include_bias_rows) {
    buildSquareRootInformation();
  }

  bool valid() const { return preint_ && preint_->valid() && gravity_w_.allFinite(); }
  const Vector3d& gravity() const { return gravity_w_; }
  double duration() const { return preint_ ? preint_->duration() : 0.0; }
  const Eigen::Matrix<double, 15, 15>& squareRootInformation() const {
    return sqrt_info_;
  }

  template <typename T>
  bool operator()(const T* const pose_i, const T* const v_i,
                  const T* const bg_i, const T* const ba_i,
                  const T* const pose_j, const T* const v_j,
                  const T* const bg_j, const T* const ba_j,
                  T* residual) const {
    return compute(pose_i, v_i, bg_i, ba_i, pose_j, v_j, bg_j, ba_j,
                   residual, true);
  }

  // Convenience adapter for adjacent KeyFrameState objects. The output is the
  // same whitened 15-vector seen by Ceres.
  bool Evaluate(const KeyFrameState& state_i, const KeyFrameState& state_j,
               double* residuals) const {
    return evaluateStates(state_i, state_j, residuals, true);
  }

  // Unwhitened residual in the documented rotation/velocity/position/bg/ba
  // order. This is useful for diagnostics and finite-difference checks.
  bool EvaluateRaw(const KeyFrameState& state_i, const KeyFrameState& state_j,
                   double* residuals) const {
    return evaluateStates(state_i, state_j, residuals, false);
  }

  static ceres::CostFunction* Create(
      std::shared_ptr<const Preintegration> preint,
      const Vector3d& gravity_w = Vector3d(0.0, 0.0, -9.81),
      bool include_bias_rows = true) {
    return new ceres::AutoDiffCostFunction<ImuFactor, 15, 7, 3, 3, 3, 7, 3, 3, 3>(
        new ImuFactor(std::move(preint), gravity_w, include_bias_rows));
  }

 private:
  template <typename T>
  bool compute(const T* const pose_i, const T* const v_i,
               const T* const bg_i, const T* const ba_i,
               const T* const pose_j, const T* const v_j,
               const T* const bg_j, const T* const ba_j, T* residual,
               bool whiten) const {
    if (!preint_ || !preint_->valid()) return false;

    using Vec3T = imu_factor_detail::Vec3<T>;
    Eigen::Quaternion<T> qi(pose_i[0], pose_i[1], pose_i[2], pose_i[3]);
    Eigen::Quaternion<T> qj(pose_j[0], pose_j[1], pose_j[2], pose_j[3]);
    qi.normalize();
    qj.normalize();

    const Vec3T vi = Eigen::Map<const Vec3T>(v_i);
    const Vec3T vj = Eigen::Map<const Vec3T>(v_j);
    const Vec3T bgi = Eigen::Map<const Vec3T>(bg_i);
    const Vec3T bai = Eigen::Map<const Vec3T>(ba_i);
    const Vec3T bgj = Eigen::Map<const Vec3T>(bg_j);
    const Vec3T baj = Eigen::Map<const Vec3T>(ba_j);

    const Vec3T dbg = bgi - preint_->linearizedBiasGyro().cast<T>();
    const Vec3T dba = bai - preint_->linearizedBiasAcc().cast<T>();

    const BiasCorrectedState& base = preint_->linearized();
    const Eigen::Quaternion<T> q_dr0(
        Eigen::Quaterniond(base.dR).cast<T>());
    const Eigen::Quaternion<T> q_dr =
        q_dr0 * imu_factor_detail::expSO3<T>(preint_->Jr_bg.cast<T>() * dbg);
    const Vec3T dv = base.dv.cast<T>() + preint_->Jv_bg.cast<T>() * dbg +
                     preint_->Jv_ba.cast<T>() * dba;
    const Vec3T dp = base.dp.cast<T>() + preint_->Jp_bg.cast<T>() * dbg +
                     preint_->Jp_ba.cast<T>() * dba;

    const T dt = T(preint_->duration());
    const Vec3T g = gravity_w_.cast<T>();
    const Vec3T pi(pose_i[4], pose_i[5], pose_i[6]);
    const Vec3T pj(pose_j[4], pose_j[5], pose_j[6]);

    Eigen::Matrix<T, 15, 1> r;
    const Eigen::Quaternion<T> q_rel = q_dr.conjugate() * qi.conjugate() * qj;
    r.template segment<3>(0) = imu_factor_detail::logSO3(q_rel);
    r.template segment<3>(3) =
        qi.conjugate() * (vj - vi - g * dt) - dv;
    r.template segment<3>(6) =
        qi.conjugate() * (pj - pi - vi * dt - g * (T(0.5) * dt * dt)) - dp;
    r.template segment<3>(9) = bgj - bgi;
    r.template segment<3>(12) = baj - bai;

    if (whiten) {
      for (int row = 0; row < 15; ++row) {
        T value = T(0.0);
        for (int col = 0; col < 15; ++col) {
          value += T(sqrt_info_(row, col)) * r[col];
        }
        residual[row] = value;
      }
    } else {
      for (int row = 0; row < 15; ++row) residual[row] = r[row];
    }
    return true;
  }

  bool evaluateStates(const KeyFrameState& state_i,
                      const KeyFrameState& state_j, double* residuals,
                      bool whiten) const {
    if (residuals == nullptr) return false;
    double pose_i[7], pose_j[7];
    imu_factor_detail::writePose(state_i.T_wi, pose_i);
    imu_factor_detail::writePose(state_j.T_wi, pose_j);
    if (whiten) {
      return compute<double>(pose_i, state_i.v.data(), state_i.bg.data(),
                             state_i.ba.data(), pose_j, state_j.v.data(),
                             state_j.bg.data(), state_j.ba.data(), residuals,
                             true);
    }
    return compute<double>(pose_i, state_i.v.data(), state_i.bg.data(),
                           state_i.ba.data(), pose_j, state_j.v.data(),
                           state_j.bg.data(), state_j.ba.data(), residuals,
                           false);
  }

  void buildSquareRootInformation() {
    sqrt_info_.setZero();
    if (!preint_) return;

    const Preintegration::Covariance9& cov = preint_->cov;
    Eigen::Matrix<double, 9, 9> L = Eigen::Matrix<double, 9, 9>::Zero();
    Eigen::LLT<Preintegration::Covariance9> llt(cov);
    bool good = llt.info() == Eigen::Success && cov.allFinite();
    if (good) {
      L.triangularView<Eigen::Lower>() = llt.matrixL();
      good = L.allFinite() &&
             L.diagonal().cwiseAbs().minCoeff() > 1e-14;
    }
    if (good) {
      const Eigen::Matrix<double, 9, 9> inv = L.inverse();
      if (inv.allFinite()) sqrt_info_.block<9, 9>(0, 0) = inv;
      else good = false;
    }
    if (!good || !sqrt_info_.block<9, 9>(0, 0).allFinite()) {
      // Degenerate/zero-noise covariance fallback. Positive diagonal entries
      // retain their exact scales; zero entries receive a tiny numerical floor.
      for (int k = 0; k < 9; ++k) {
        const double variance = std::max(cov.allFinite() ? cov(k, k) : 0.0,
                                         1e-12);
        sqrt_info_(k, k) = 1.0 / std::sqrt(variance);
      }
    }

    if (include_bias_rows_) {
      const double dt = preint_->duration();
      const double s_bg = imu_factor_detail::biasSigma(
          preint_->params().bias_gyro_noise, dt);
      const double s_ba = imu_factor_detail::biasSigma(
          preint_->params().bias_acc_noise, dt);
      sqrt_info_.block<3, 3>(9, 9) = Eigen::Matrix3d::Identity() / s_bg;
      sqrt_info_.block<3, 3>(12, 12) = Eigen::Matrix3d::Identity() / s_ba;
    }
    // With include_bias_rows=false these six rows intentionally stay zero.
  }

  std::shared_ptr<const Preintegration> preint_;
  Vector3d gravity_w_{0.0, 0.0, -9.81};
  bool include_bias_rows_{true};
  Eigen::Matrix<double, 15, 15> sqrt_info_{
      Eigen::Matrix<double, 15, 15>::Zero()};
};

// Three-dimensional bias random walk: r=(b_j-b_i)/(sigma*sqrt(dt)).
// Use this with two 3D parameter blocks. sigma is the continuous bias noise
// density from PreintParams.
class BiasRandomWalkFactor3 {
 public:
  BiasRandomWalkFactor3(double dt, double noise_density)
      : inv_sigma_(1.0 / imu_factor_detail::biasSigma(noise_density, dt)) {}

  template <typename T>
  bool operator()(const T* const bias_i, const T* const bias_j,
                  T* residual) const {
    for (int k = 0; k < 3; ++k) {
      residual[k] = T(inv_sigma_) * (bias_j[k] - bias_i[k]);
    }
    return true;
  }

  static ceres::CostFunction* Create(double dt, double noise_density) {
    return new ceres::AutoDiffCostFunction<BiasRandomWalkFactor3, 3, 3, 3>(
        new BiasRandomWalkFactor3(dt, noise_density));
  }

 private:
  double inv_sigma_{1.0};
};

// Combined six-dimensional random walk with residual order bg3, ba3 and
// parameter blocks (bg_i, ba_i, bg_j, ba_j).
class BiasRandomWalkFactor6 {
 public:
  BiasRandomWalkFactor6(double dt, double gyro_noise_density,
                        double acc_noise_density)
      : inv_sigma_bg_(1.0 / imu_factor_detail::biasSigma(gyro_noise_density, dt)),
        inv_sigma_ba_(1.0 / imu_factor_detail::biasSigma(acc_noise_density, dt)) {}

  template <typename T>
  bool operator()(const T* const bg_i, const T* const ba_i,
                  const T* const bg_j, const T* const ba_j,
                  T* residual) const {
    for (int k = 0; k < 3; ++k) {
      residual[k] = T(inv_sigma_bg_) * (bg_j[k] - bg_i[k]);
      residual[3 + k] = T(inv_sigma_ba_) * (ba_j[k] - ba_i[k]);
    }
    return true;
  }

  static ceres::CostFunction* Create(double dt, double gyro_noise_density,
                                     double acc_noise_density) {
    return new ceres::AutoDiffCostFunction<BiasRandomWalkFactor6, 6, 3, 3, 3, 3>(
        new BiasRandomWalkFactor6(dt, gyro_noise_density, acc_noise_density));
  }

  static ceres::CostFunction* Create(double dt, const PreintParams& params) {
    return Create(dt, params.bias_gyro_noise, params.bias_acc_noise);
  }

 private:
  double inv_sigma_bg_{1.0};
  double inv_sigma_ba_{1.0};
};

using GyroBiasRandomWalkFactor = BiasRandomWalkFactor3;
using AccBiasRandomWalkFactor = BiasRandomWalkFactor3;
using ImuBiasRandomWalkFactor = BiasRandomWalkFactor6;

}  // namespace super_livo_mapping_e
