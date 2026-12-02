// ============================================================================
// 方案 C · SE3 局部参数化（7 维 [qw,qx,qy,qz,p] → 6 维体扰动切空间 [δθ, δp]）
// ----------------------------------------------------------------------------
// Plus: q' = q ⊗ [1, δθ/2]（= R·Exp(δθ)），p' = p + R·δp
// PlusJacobian（在 δ=0 处，7x6）：
//   四元数行：q ⊗ [1, δθ/2] 对 δθ 的导数（0.5 × 四元数右乘矩阵）
//   平移行：  [0 | R]
// ============================================================================
#pragma once

#include <ceres/ceres.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/backend/ceres_compat.hpp"
#include "super_livo_visual_c/geometry/se3.hpp"

namespace superlivo_c {

/// SE3 Plus 的 7x6 雅可比（∂(x ⊕ δ)/∂δ 在 δ=0 处，行主序）。
inline void se3PlusJacobian(const double* x, double* jacobian) {
  const double qw = x[0], qx = x[1], qy = x[2], qz = x[3];
  Eigen::Matrix3d R;
  R << Eigen::Quaterniond(qw, qx, qy, qz).toRotationMatrix();
  Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> J(jacobian);
  J.setZero();
  // q' = q ⊗ [1, δθ/2]
  const double h = 0.5;
  // ∂qw'/∂δθ
  J(0, 0) = -h * qx;  J(0, 1) = -h * qy;  J(0, 2) = -h * qz;
  // ∂qx'/∂δθ
  J(1, 0) = h * qw;   J(1, 1) = -h * qz;  J(1, 2) = h * qy;
  // ∂qy'/∂δθ
  J(2, 0) = h * qz;   J(2, 1) = h * qw;   J(2, 2) = -h * qx;
  // ∂qz'/∂δθ
  J(3, 0) = -h * qy;  J(3, 1) = h * qx;   J(3, 2) = h * qw;
  // ∂p'/∂δp = R
  J.block<3, 3>(4, 3) = R;
}

/// 把切空间雅可比（rows×6 行主序，切空间 [δθ, δp] 体扰动）转换为 ceres
/// 需要的全局雅可比（rows×7，对 [qw,qx,qy,qz,px,py,pz]）：
/// 取 P = se3PlusJacobian(x)（7x6，满列秩），J_global = J_tan · P⁺，
/// 则 J_global · P = J_tan 精确成立（ceres 内部正是用 J_global·P）。
inline void se3TangentToGlobal(const double* x, int rows,
                               const double* jacobian_tangent,
                               double* jacobian_global) {
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> P;
  se3PlusJacobian(x, P.data());
  const Eigen::Matrix<double, 6, 7> Pplus =
      (P.transpose() * P).inverse() * P.transpose();
  Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>>
      Jt(jacobian_tangent, rows, 6);
  Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, 7, Eigen::RowMajor>> Jg(
      jacobian_global, rows, 7);
  Jg = Jt * Pplus;
}

class SE3Param : public compat::Param {
 public:
  SE3Param() = default;

  bool Plus(const double* x, const double* delta, double* x_plus_delta) const override {
    Eigen::Map<const Eigen::Vector3d> p(x + 4);
    Eigen::Map<const Eigen::Vector3d> dtheta(delta);
    Eigen::Map<const Eigen::Vector3d> dp(delta + 3);
    Eigen::Map<Eigen::Vector4d> q_out(x_plus_delta);
    Eigen::Map<Eigen::Vector3d> p_out(x_plus_delta + 4);

    const Eigen::Quaterniond dq(1.0, 0.5 * dtheta.x(), 0.5 * dtheta.y(),
                                0.5 * dtheta.z());
    // 注意：Eigen 的 Vector4d::w() 是第 4 个系数（q[3]），这里存储布局是
    // [qw, qx, qy, qz]，必须用下标访问而不是 x()/y()/z()/w()。
    Eigen::Quaterniond qe(x[0], x[1], x[2], x[3]);
    qe = qe * dq;
    // dq 的范数为 sqrt(1 + |δθ/2|²) > 1，若不归一化，|q| 会随每次迭代单调膨胀，
    // 使 q.toRotationMatrix() 不再正交（RᵀR ≠ I），进而让 logR / P⁺ 产生极大
    // 或非有限值。归一化保证更新后仍落在单位四元数流形上。
    qe.normalize();
    q_out << qe.w(), qe.x(), qe.y(), qe.z();

    const Eigen::Matrix3d R =
        Eigen::Quaterniond(x[0], x[1], x[2], x[3]).toRotationMatrix();
    p_out = p + R * dp;
    return true;
  }

  bool ComputeJacobian(const double* x, double* jacobian) const override {
    return plusJacobianImpl(x, jacobian);
  }

#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
  bool PlusJacobian(const double* x, double* jacobian) const override {
    return plusJacobianImpl(x, jacobian);
  }
#else
  // Ceres 2.0 的 LocalParameterization::PlusJacobian 非虚函数，这里提供
  // 同名非虚实现供内部/测试调用。
  bool PlusJacobian(const double* x, double* jacobian) const {
    return plusJacobianImpl(x, jacobian);
  }
#endif

  int GlobalSize() const override { return 7; }
  int LocalSize() const override { return 6; }
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
  int TangentSize() const override { return 6; }
  bool Minus(const double* y, const double* x, double* y_minus_x) const override {
    // y ⊖ x：与 Plus 互逆 → δθ = Log(Rxᵀ Ry)，δp = Rxᵀ (py − px)
    Eigen::Quaterniond qx(x[0], x[1], x[2], x[3]);
    Eigen::Quaterniond qy(y[0], y[1], y[2], y[3]);
    const Eigen::Matrix3d Rx = qx.toRotationMatrix();
    const Eigen::Matrix3d dR = Rx.transpose() * qy.toRotationMatrix();
    Eigen::Map<Eigen::Vector3d> dth(y_minus_x);
    dth = superlivo_c::logR(dR);
    Eigen::Map<Eigen::Vector3d> dp(y_minus_x + 3);
    dp = Rx.transpose() * (Eigen::Map<const Eigen::Vector3d>(y + 4) -
                           Eigen::Map<const Eigen::Vector3d>(x + 4));
    return true;
  }
  bool MinusJacobian(const double* x, double* jacobian) const override {
    // 一阶：单位阵（与先验因子切空间基一致）
    Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J(jacobian);
    J.setZero();
    J.block<6, 6>(0, 0).setIdentity();
    return true;
  }
#endif

 private:
  static bool plusJacobianImpl(const double* x, double* jacobian) {
    se3PlusJacobian(x, jacobian);
    return true;
  }
  static Eigen::Vector3d logRImpl(const Eigen::Matrix3d& R) {
    return superlivo_c::logR(R);
  }
};

}  // namespace superlivo_c
