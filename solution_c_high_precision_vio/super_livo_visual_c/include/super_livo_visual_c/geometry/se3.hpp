// ============================================================================
// 方案 C · SE3 基础运算（header-only）
// ----------------------------------------------------------------------------
// 约定：位姿 T_w_x = (R_w_x, p_w_x)，把 x 系的点/向量变换到 world 系。
// 扰动采用"体坐标"约定（与后端 SE3 局部参数化一致）：
//   R' = R * Exp(δθ),  p' = p + R * δp
// 切向量 δξ = [δθ(0:3), δp(3:6)]，单位 rad / m。
// ============================================================================
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_c {

using Eigen::Matrix3d;
using Eigen::Vector3d;

inline Matrix3d skew(const Vector3d& v) {
  Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

/// SO3 指数映射。
inline Matrix3d expR(const Vector3d& w) {
  const double theta = w.norm();
  if (theta < 1e-12) {
    return Matrix3d::Identity() + skew(w);
  }
  const Vector3d axis = w / theta;
  const Matrix3d W = skew(axis);
  return Matrix3d::Identity() + std::sin(theta) * W +
         (1.0 - std::cos(theta)) * W * W;
}

/// SO3 对数映射。
inline Vector3d logR(const Matrix3d& R) {
  const double cos_theta = 0.5 * (R.trace() - 1.0);
  const double clamped = std::max(-1.0, std::min(1.0, cos_theta));
  const double theta = std::acos(clamped);
  if (theta < 1e-10) {
    // 一阶：log(R) ≈ 0.5 * [R - R^T]^vee
    return Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1)) * 0.5;
  }
  const double s = theta / (2.0 * std::sin(theta));
  return s * Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
}

/// SO3 log 的右雅可比 Jr（d Exp(w) / d w 与 d Log(Exp(w) Exp(dw)) / d dw 均用到）。
inline Matrix3d jacobianRightSO3(const Vector3d& w) {
  const double theta = w.norm();
  if (theta < 1e-10) {
    return Matrix3d::Identity() - 0.5 * skew(w);
  }
  const Matrix3d W = skew(w);
  const double t2 = theta * theta;
  return Matrix3d::Identity() - (1.0 - std::cos(theta)) / t2 * W +
         (theta - std::sin(theta)) / (t2 * theta) * W * W;
}

/// SE3 指数映射（体约定下 δξ 的左扰动形式，Exp 用于局部参数化的 Exp(δθ) 部分）。
inline Eigen::Isometry3d expSE3(const Eigen::Matrix<double, 6, 1>& xi) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = expR(xi.head<3>());
  const Vector3d w = xi.head<3>();
  const double theta = w.norm();
  Matrix3d V;
  if (theta < 1e-10) {
    V = Matrix3d::Identity() + 0.5 * skew(w);
  } else {
    const Matrix3d W = skew(w);
    const double t2 = theta * theta;
    V = Matrix3d::Identity() + (1.0 - std::cos(theta)) / t2 * W +
        (theta - std::sin(theta)) / (t2 * theta) * W * W;
  }
  T.translation() = V * xi.tail<3>();
  return T;
}

/// 把 (R, p) 打包成 Isometry3d。
inline Eigen::Isometry3d makeSE3(const Matrix3d& R, const Vector3d& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = R;
  T.translation() = p;
  return T;
}

/// SO3 log 的逆右雅可比 Jr⁻¹(w)。
inline Matrix3d jacobianRightInvSO3(const Vector3d& w) {
  const double theta = w.norm();
  if (theta < 1e-10) {
    return Matrix3d::Identity() + 0.5 * skew(w);
  }
  const Matrix3d W = skew(w);
  const double t2 = theta * theta;
  // θ→π 时 sinθ→0 且 1+cosθ→0，比值退化为 0/0；把 sinθ 夹离 0 以保持有限。
  const double s = std::max(std::sin(theta), 1e-12);
  const double c = 1.0 / t2 - (1.0 + std::cos(theta)) / (2.0 * theta * s);
  return Matrix3d::Identity() + 0.5 * W + c * (W * W);
}

/// 由两个单位向量构造旋转：R * a = b（最短弧）。
inline Matrix3d rotationBetween(const Vector3d& a, const Vector3d& b) {
  Vector3d va = a.normalized();
  Vector3d vb = b.normalized();
  Vector3d axis = va.cross(vb);
  const double c = va.dot(vb);
  if (axis.norm() < 1e-12) {
    if (c > 0.0) {
      return Matrix3d::Identity();
    }
    Matrix3d R = Matrix3d::Identity();
    R(0, 0) = -1.0;
    R(1, 1) = -1.0;
    return R;
  }
  axis.normalize();
  return expR(axis * std::acos(std::max(-1.0, std::min(1.0, c))));
}

}  // namespace superlivo_c
