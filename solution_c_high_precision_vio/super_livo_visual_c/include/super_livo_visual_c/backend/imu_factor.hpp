// ============================================================================
// 方案 C · IMU 预积分残差因子（解析雅可比，15 行残差，白化协方差）
// ----------------------------------------------------------------------------
// 残差（原始，未白化）：
//   r_R  = Log( ΔRᵀ · R_iᵀ R_j )                        (3)
//   r_v  = R_iᵀ (v_j − v_i − g Δt) − Δv                 (3)
//   r_p  = R_iᵀ (p_j − p_i − v_i Δt − ½ g Δt²) − Δp     (3)
//   r_bg = bg_j − bg_i                                   (3)
//   r_ba = ba_j − ba_i                                   (3)
// 白化：前 9 行左乘 L⁻¹（cov = L Lᵀ 的 LLT），bias 行除以 σ = σ_rw·√Δt。
// ΔR/Δv/Δp 对 bias 用存出雅可比一阶修正；|Δb| 超阈值时由持有方触发重积分。
// 参数块：[T_i(7), v_i(3), bg_i(3), ba_i(3), T_j(7), v_j(3), bg_j(3), ba_j(3)]
// ============================================================================
#pragma once

#include <cmath>

#include <ceres/ceres.h>

#include <memory>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/backend/se3_param.hpp"
#include "super_livo_visual_c/geometry/se3.hpp"
#include "super_livo_visual_c/imu/preintegration.hpp"

namespace superlivo_c {

// jacobianRightInvSO3 已在 geometry/se3.hpp 中定义。

class ImuFactor : public ceres::SizedCostFunction<15, 7, 3, 3, 3, 7, 3, 3, 3> {
 public:
  ImuFactor(std::shared_ptr<const Preintegration> preint,
            const Eigen::Vector3d& gravity_w, const PreintParams& noise)
      : preint_(preint), g_(gravity_w), noise_(noise) {
    buildWhitening();
  }

  bool Evaluate(double const* const* params, double* residuals,
                double** jacobians) const override {
    const Eigen::Quaterniond q_i(params[0][0], params[0][1], params[0][2],
                                 params[0][3]);
    const Eigen::Vector3d p_i(params[0][4], params[0][5], params[0][6]);
    const Eigen::Vector3d v_i(params[1]);
    const Eigen::Vector3d bg_i(params[2]);
    const Eigen::Vector3d ba_i(params[3]);
    const Eigen::Quaterniond q_j(params[4][0], params[4][1], params[4][2],
                                 params[4][3]);
    const Eigen::Vector3d p_j(params[4][4], params[4][5], params[4][6]);
    const Eigen::Vector3d v_j(params[5]);
    const Eigen::Vector3d bg_j(params[6]);
    const Eigen::Vector3d ba_j(params[7]);

    const Eigen::Matrix3d R_i = q_i.toRotationMatrix();
    const Eigen::Matrix3d R_j = q_j.toRotationMatrix();
    const double dt = preint_->duration();

    // ---- bias 一阶修正后的预积分量 ----
    // 预积分在线性化点 (bg0, ba0) 积分；当前 bias 偏离时用存出雅可比一阶
    // 修正残差值（与 VINS/Forster 做法一致），这样残差对 bg/ba 可微且解析
    // 雅可比与数值差分一致。
    const Eigen::Vector3d dbg = bg_i - preint_->biasGyro();
    const Eigen::Vector3d dba = ba_i - preint_->biasAcc();
    const Eigen::Matrix3d dR = preint_->dR * expR(preint_->Jr_bg * dbg);
    const Eigen::Vector3d dv =
        preint_->dv + preint_->Jv_bg * dbg + preint_->Jv_ba * dba;
    const Eigen::Vector3d dp =
        preint_->dp + preint_->Jp_bg * dbg + preint_->Jp_ba * dba;

    // ---- 原始残差 ----
    Eigen::Matrix3d S = dR.transpose() * R_i.transpose() * R_j;
    Eigen::Matrix<double, 15, 1> r;
    r.segment<3>(0) = logR(S);
    r.segment<3>(3) = R_i.transpose() * (v_j - v_i - g_ * dt) - dv;
    r.segment<3>(6) =
        R_i.transpose() * (p_j - p_i - v_i * dt - 0.5 * g_ * dt * dt) - dp;
    r.segment<3>(9) = bg_j - bg_i;
    r.segment<3>(12) = ba_j - ba_i;

    // ---- 原始雅可比（切空间 [δθ_i, δp_i, ...]）----
    if (jacobians != nullptr) {
      const Eigen::Matrix3d Jr_inv = jacobianRightInvSO3(r.segment<3>(0));
      const Eigen::Matrix3d RiT = R_i.transpose();
      const Eigen::Matrix3d M = R_i.transpose() * R_j;  // r_R 对 δθ_i 的链
      const Eigen::Matrix3d Jr_bg = preint_->Jr_bg;
      const Eigen::Matrix3d Jv_bg = preint_->Jv_bg;
      const Eigen::Matrix3d Jv_ba = preint_->Jv_ba;
      const Eigen::Matrix3d Jp_bg = preint_->Jp_bg;
      const Eigen::Matrix3d Jp_ba = preint_->Jp_ba;

      Eigen::Matrix<double, 15, 6> Ji = Eigen::Matrix<double, 15, 6>::Zero();
      Eigen::Matrix<double, 15, 6> Jj = Eigen::Matrix<double, 15, 6>::Zero();
      // r_v / r_p 对 δθ_i：δ(Exp(−δθ)·a) = [a]×δθ，a = R_iᵀu（未减预积分量）
      const Eigen::Vector3d a_v = RiT * (v_j - v_i - g_ * dt);
      const Eigen::Vector3d a_p =
          RiT * (p_j - p_i - v_i * dt - 0.5 * g_ * dt * dt);
      // T_i
      Ji.block<3, 3>(0, 0) = -Jr_inv * M.transpose();
      Ji.block<3, 3>(3, 0) = skew(a_v);
      // r_v 不依赖 p_i
      Ji.block<3, 3>(6, 0) = skew(a_p);
      // p_i' = p_i + R_i δp → ∂r_p/∂δp_i = −I
      Ji.block<3, 3>(6, 3) = -Eigen::Matrix3d::Identity();
      // T_j
      Jj.block<3, 3>(0, 0) = Jr_inv;
      // p_j' = p_j + R_j δp → ∂r_p/∂δp_j = R_iᵀ R_j
      Jj.block<3, 3>(6, 3) = RiT * R_j;
      // 残差偏导（v/bg/ba 独立块，3 维参数，直接映射）
      Eigen::Matrix<double, 15, 3> Jv_i = Eigen::Matrix<double, 15, 3>::Zero();
      Eigen::Matrix<double, 15, 3> Jbg_i = Eigen::Matrix<double, 15, 3>::Zero();
      Eigen::Matrix<double, 15, 3> Jba_i = Eigen::Matrix<double, 15, 3>::Zero();
      Eigen::Matrix<double, 15, 3> Jv_j = Eigen::Matrix<double, 15, 3>::Zero();
      Eigen::Matrix<double, 15, 3> Jbg_j = Eigen::Matrix<double, 15, 3>::Zero();
      Eigen::Matrix<double, 15, 3> Jba_j = Eigen::Matrix<double, 15, 3>::Zero();
      Jv_i.block<3, 3>(3, 0) = -RiT;
      Jv_i.block<3, 3>(6, 0) = -RiT * dt;
      Jv_j.block<3, 3>(3, 0) = RiT;
      // r_R = log(Exp(−Jr_bg·dbg)·S)。dR = ΔR·Exp(Jr_bg·dbg) 在 dbg≠0 处的
      // 精确链式导数：Exp(ω+δη) = Exp(ω)·Exp(J_r(ω)·δη)（BCH 一阶），
      // ω = Jr_bg·dbg，δη = Jr_bg·δdbg → 有效雅可比 J_r(ω)·Jr_bg
      const Eigen::Vector3d w_corr = Jr_bg * dbg;
      const Eigen::Matrix3d Jr_bg_eff = jacobianRightSO3(w_corr) * Jr_bg;
      Jbg_i.block<3, 3>(0, 0) = -Jr_inv * S.transpose() * Jr_bg_eff;
      Jbg_i.block<3, 3>(3, 0) = -Jv_bg;
      Jbg_i.block<3, 3>(6, 0) = -Jp_bg;
      Jbg_i.block<3, 3>(9, 0) = -Eigen::Matrix3d::Identity();
      Jba_i.block<3, 3>(3, 0) = -Jv_ba;
      Jba_i.block<3, 3>(6, 0) = -Jp_ba;
      Jba_i.block<3, 3>(12, 0) = -Eigen::Matrix3d::Identity();
      Jbg_j.block<3, 3>(9, 0) = Eigen::Matrix3d::Identity();
      Jba_j.block<3, 3>(12, 0) = Eigen::Matrix3d::Identity();

      // 切空间 → 全局雅可比：ceres 期望对 [qw,qx,qy,qz,p] 的全局雅可比，
      // 内部自行乘 PlusJacobian 转切空间。先白化再转：J_global = (L⁻¹J_tan)·P⁺。
      auto writePose = [&](int idx, const double* x,
                           const Eigen::Matrix<double, 15, 6>& Jtan) {
        if (jacobians[idx] == nullptr) return;
        // 注意：se3TangentToGlobal 按行主序读取，必须用 RowMajor 存储
        Eigen::Matrix<double, 15, 6, Eigen::RowMajor> Jw = sqrt_info_ * Jtan;
        se3TangentToGlobal(x, 15, Jw.data(), jacobians[idx]);
      };
      auto writeVec3 = [&](int idx, const Eigen::Matrix<double, 15, 3>& Jtan) {
        if (jacobians[idx] == nullptr) return;
        Eigen::Map<Eigen::Matrix<double, 15, 3, Eigen::RowMajor>> Jm(
            jacobians[idx]);
        Jm = sqrt_info_ * Jtan;
      };
      writePose(0, params[0], Ji);
      writeVec3(1, Jv_i);
      writeVec3(2, Jbg_i);
      writeVec3(3, Jba_i);
      writePose(4, params[4], Jj);
      writeVec3(5, Jv_j);
      writeVec3(6, Jbg_j);
      writeVec3(7, Jba_j);
    }

    // ---- 白化残差 ----
    Eigen::Map<Eigen::Matrix<double, 15, 1>> r_out(residuals);
    r_out = sqrt_info_ * r;
    return true;
  }

 private:
  void buildWhitening() {
    const Eigen::Matrix<double, 9, 9>& cov = preint_->cov;
    Eigen::Matrix<double, 9, 9> L = Eigen::Matrix<double, 9, 9>::Zero();
    Eigen::LLT<Eigen::Matrix<double, 9, 9>> llt(cov);
    if (llt.info() == Eigen::Success) {
      // 三角视图赋值只写下半三角，必须先清零（上三角不写会残留垃圾）
      L.triangularView<Eigen::Lower>() = llt.matrixL();
    } else {
      // 协方差退化兜底：对角白化
      L.setZero();
      for (int k = 0; k < 9; ++k) {
        L(k, k) = std::sqrt(std::max(cov(k, k), 1e-12));
      }
    }
    sqrt_info_.setZero();
    sqrt_info_.block<9, 9>(0, 0) = L.inverse();
    const double dt = std::max(preint_->duration(), 1e-3);
    const double s_bg = noise_.bias_gyro_noise * std::sqrt(dt);
    const double s_ba = noise_.bias_acc_noise * std::sqrt(dt);
    sqrt_info_.block<3, 3>(9, 9) =
        Eigen::Matrix3d::Identity() / std::max(s_bg, 1e-8);
    sqrt_info_.block<3, 3>(12, 12) =
        Eigen::Matrix3d::Identity() / std::max(s_ba, 1e-8);
  }

  std::shared_ptr<const Preintegration> preint_;
  Eigen::Vector3d g_;
  PreintParams noise_;
  Eigen::Matrix<double, 15, 15> sqrt_info_;
};

}  // namespace superlivo_c
