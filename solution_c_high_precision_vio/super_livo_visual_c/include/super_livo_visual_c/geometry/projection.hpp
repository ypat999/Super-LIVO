// ============================================================================
// 方案 C · 投影与投影雅可比（前端 GN 与后端光度因子共用）
// ----------------------------------------------------------------------------
// 位姿约定：T_w_c = (R_w_c, p_w_c)。体扰动局部参数化：
//   R' = R * Exp(δθ),  p' = p + R * δp
// 由此推出（推导一次，单元测试数值校验兜底）：
//   target 侧（把 world 点变换到 target 相机系 p_t = R_tᵀ (p_w − p_t0)）：
//     ∂p_t / ∂δθ_t = [p_t]×,    ∂p_t / ∂δp_t = −I（Rᵀ·R·δp 中 R 抵消）
//   host 侧（world 点 = R_h p_h + p_h0，p_h = bearing/ρ 在 host 系固定）：
//     ∂p_w / ∂δθ_h = −R_h [p_h]×,  ∂p_w / ∂δp_h = R_h
//     ∂p_t / ∂(δθ_h, δp_h) = R_tᵀ · (∂p_w/∂·)
// ============================================================================
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/geometry/se3.hpp"

namespace superlivo_c {

/// target 位姿扰动（体约定）→ target 相机系点。
/// 输入：R_t/p_t（target 位姿，world←camera），p_w（world 点）。
/// 输出：p_cam（target 系点）与雅可比 ∂p_cam/∂δξ_t（3x6，列序 [δθ, δp]）。
inline void targetPointJacobian(const Eigen::Matrix3d& R_t,
                                const Eigen::Vector3d& p_t0,
                                const Eigen::Vector3d& p_w,
                                Eigen::Vector3d& p_cam,
                                Eigen::Matrix<double, 3, 6>* jac = nullptr) {
  const Eigen::Vector3d d = p_w - p_t0;
  p_cam = R_t.transpose() * d;
  if (jac != nullptr) {
    // T' = T·Exp(δξ)（体约定，与 SE3Param Plus / expSE3 一致）：
    //   p_cam' = Exp(−δθ)·Rᵀ·(p_w − t − R·δp) = Exp(−δθ)(p_cam − δp)
    //          ≈ p_cam + [p_cam]× δθ − δp
    // ∂p_cam/∂δθ_t = [p_cam]×；∂p_cam/∂δp_t = −I（Rᵀ·R·δp 中 R 抵消）
    jac->block<3, 3>(0, 0) = skew(p_cam);
    jac->block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();
  }
}

/// host 位姿扰动（体约定）→ world 点雅可比。
/// p_w = R_h p_h + p_h0。
inline void hostPointJacobian(const Eigen::Matrix3d& R_h,
                              const Eigen::Vector3d& p_h,
                              Eigen::Matrix<double, 3, 6>* jac) {
  // R_h Exp(δθ) p_h ≈ R_h (p_h − [p_h]× δθ)，故 ∂p_w/∂δθ_h = −R_h [p_h]×
  // p_h0' = p_h0 + R_h δp → ∂p_w/∂δp_h = R_h
  jac->block<3, 3>(0, 0) = -R_h * skew(p_h);
  jac->block<3, 3>(0, 3) = R_h;
}

/// 针孔投影雅可比 ∂uv/∂p_cam（2x3）。
inline void projectionJacobian(const Eigen::Vector3d& p_cam, double fx,
                               double fy, Eigen::Matrix<double, 2, 3>& jac) {
  const double x = p_cam.x(), y = p_cam.y(), z = p_cam.z();
  const double iz = 1.0 / z;
  const double iz2 = iz * iz;
  jac << fx * iz, 0.0, -fx * x * iz2, 0.0, fy * iz, -fy * y * iz2;
}

/// IMU 位姿体扰动 (δθ_i, δp_i) → 相机位姿体扰动 (δθ_c, δp_c) 的 6x6 映射。
/// T_w_c = T_w_i * T_i_c；相机位姿扰动同样取体约定。
///   δθ_c = R_i_cᵀ δθ_i（R_i_c 为固定外参）
///   δp_c = R_i_cᵀ(δp_i − [t_i_c]×δθ_i)
/// （推导：p_c' − p_c = R_w_i(δp_i + [δθ_i]×t_i_c)，再左乘 R_cᵀ = R_i_cᵀR_w_iᵀ）
inline void imuToCameraJacobian(const Eigen::Matrix3d& R_w_i,
                                const Eigen::Matrix3d& R_i_c,
                                const Eigen::Vector3d& t_i_c,
                                Eigen::Matrix<double, 6, 6>& M) {
  (void)R_w_i;  // R_w_i 在体约定链式中抵消，仅为接口清晰保留
  M.block<3, 3>(0, 0) = R_i_c.transpose();
  M.block<3, 3>(0, 3).setZero();
  M.block<3, 3>(3, 0) = -R_i_c.transpose() * skew(t_i_c);
  M.block<3, 3>(3, 3) = R_i_c.transpose();
}

}  // namespace superlivo_c
