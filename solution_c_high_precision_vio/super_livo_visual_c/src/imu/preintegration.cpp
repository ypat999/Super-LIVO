#include "super_livo_visual_c/imu/preintegration.hpp"

namespace superlivo_c {

void Preintegration::resetIntegrals() {
  dR.setIdentity();
  dv.setZero();
  dp.setZero();
  Jr_bg.setZero();
  Jv_bg.setZero();
  Jv_ba.setZero();
  Jp_bg.setZero();
  Jp_ba.setZero();
  cov.setZero();
}

void Preintegration::integrate(const std::vector<ImuSample>& samples) {
  samples_ = samples;
  resetIntegrals();
  if (samples.size() < 2) {
    return;
  }
  t_start_ = samples.front().stamp;
  t_end_ = samples.back().stamp;

  Eigen::Matrix<double, 9, 9> I9 = Eigen::Matrix<double, 9, 9>::Identity();
  for (size_t k = 0; k + 1 < samples.size(); ++k) {
    const ImuSample& s = samples[k];
    const double dt = samples[k + 1].stamp - s.stamp;
    if (dt <= 0.0) continue;
    const Eigen::Vector3d am = s.acc - ba_;
    const Eigen::Vector3d wm = s.gyro - bg_;
    const Eigen::Vector3d w_corr = wm * dt;
    const Eigen::Matrix3d A = expR(w_corr);
    const Eigen::Matrix3d Jr = jacobianRightSO3(w_corr);

    // ---- bias 雅可比（注意顺序：Jp 用本段更新前的 Jv）----
    const Eigen::Matrix3d Jv_bg_old = Jv_bg;
    const Eigen::Matrix3d Jv_ba_old = Jv_ba;
    Jv_bg += -dR * skew(am) * Jr_bg * dt;
    Jv_ba += -dR * dt;
    Jp_bg += Jv_bg_old * dt - 0.5 * dR * skew(am) * Jr_bg * dt * dt;
    Jp_ba += Jv_ba_old * dt - 0.5 * dR * dt * dt;
    Jr_bg = A.transpose() * Jr_bg - Jr * dt;

    // ---- 状态积分（零阶保持：本段用 s 的测量）----
    const Eigen::Matrix3d dR_prev = dR;  // 本段开始时的 dR
    dp += dv * dt + 0.5 * dR * am * dt * dt;
    dv += dR * am * dt;
    dR = dR * A;

    // ---- 协方差传播（(δθ, δv, δp) 9 维，不含 bias 游走）----
    // 注意用本段开始时的 dR（与上面状态积分所用一致）
    Eigen::Matrix<double, 9, 9> Fc = Eigen::Matrix<double, 9, 9>::Zero();
    Fc.block<3, 3>(0, 0) = -skew(wm);
    Fc.block<3, 3>(3, 0) = -dR_prev * skew(am);
    // Forster 误差动力学：δv̇ = −R[a]×δθ − Rδna，δṗ = δv，无 p→v 反馈
    Fc.block<3, 3>(6, 3) = Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 9, 6> Gc = Eigen::Matrix<double, 9, 6>::Zero();
    Gc.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    Gc.block<3, 3>(3, 3) = -dR_prev;
    Eigen::Matrix<double, 6, 6> Qc = Eigen::Matrix<double, 6, 6>::Zero();
    Qc.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() *
                           (params_.gyro_noise * params_.gyro_noise);
    Qc.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() *
                           (params_.acc_noise * params_.acc_noise);
    const Eigen::Matrix<double, 9, 9> Fd = I9 + Fc * dt;
    cov = Fd * cov * Fd.transpose() + (Gc * Qc * Gc.transpose()) * dt;
  }
}

void Preintegration::reintegrate(const Eigen::Vector3d& bg,
                                 const Eigen::Vector3d& ba) {
  bg_ = bg;
  ba_ = ba;
  integrate(samples_);
}

bool Preintegration::applyBiasUpdate(const Eigen::Vector3d& bg,
                                     const Eigen::Vector3d& ba) {
  const Eigen::Vector3d dbg = bg - bg_;
  const Eigen::Vector3d dba = ba - ba_;
  bg_ = bg;
  ba_ = ba;
  if (dbg.allFinite() && dba.allFinite()) {
    dR = dR * expR(Jr_bg * dbg);
    dv += Jv_bg * dbg + Jv_ba * dba;
    dp += Jp_bg * dbg + Jp_ba * dba;
  }
  // 线性有效范围：陀螺 |Δbg| > 0.5 rad/s 或加计 |Δba| > 0.5 m/s² 时建议重积分
  return dbg.norm() > 0.5 || dba.norm() > 0.5;
}

}  // namespace superlivo_c
