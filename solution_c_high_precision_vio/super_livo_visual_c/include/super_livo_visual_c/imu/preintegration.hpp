// ============================================================================
// 方案 C · IMU 预积分（Forster/DSO 口径，自实现）
// ----------------------------------------------------------------------------
// 在线性化点 (bg, ba) 下对 [t_i, t_j] 积分，得到：
//   ΔR, Δv, Δp（i 系）+ 5 个 bias 一阶雅可比 + 9x9 噪声协方差（不含 bias 游走；
//   bias 游走由 IMU 因子的 r_bg/r_ba 残差项体现）。
// 测量模型：零阶保持，样本 m_k 覆盖 [t_k, t_{k+1})；偏置更新时用存出雅可比做
// 一阶修正（IMU 因子内）；|Δb| 超阈值需重积分（reintegrate）。
// ============================================================================
#pragma once

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/geometry/se3.hpp"
#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

struct PreintParams {
  double gyro_noise{0.001};         // 连续白噪声 σ [rad/s/√Hz]
  double acc_noise{0.01};           // [m/s²/√Hz]
  double bias_gyro_noise{0.00001};  // 随机游走 [rad/s²]
  double bias_acc_noise{0.0001};    // [m/s³]
};

class Preintegration {
 public:
  Preintegration() = default;
  Preintegration(const PreintParams& p, const Eigen::Vector3d& bg,
                 const Eigen::Vector3d& ba)
      : params_(p), bg_(bg), ba_(ba) {}

  /// 加入一段样本序列（有序，t 递增；通常由 ImuBuffer::range 提供）。
  void integrate(const std::vector<ImuSample>& samples);

  /// 重积分（bias 更新超过一阶有效范围时调用）。
  void reintegrate(const Eigen::Vector3d& bg, const Eigen::Vector3d& ba);

  double duration() const { return t_end_ - t_start_; }
  double tStart() const { return t_start_; }
  double tEnd() const { return t_end_; }
  bool empty() const { return samples_.size() < 2; }
  const Eigen::Vector3d& biasGyro() const { return bg_; }
  const Eigen::Vector3d& biasAcc() const { return ba_; }

  // ---- 积分结果（i 系）----
  Eigen::Matrix3d dR{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d dv{Eigen::Vector3d::Zero()};
  Eigen::Vector3d dp{Eigen::Vector3d::Zero()};
  // ---- bias 一阶雅可比 ----
  Eigen::Matrix3d Jr_bg{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d Jv_bg{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d Jv_ba{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d Jp_bg{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d Jp_ba{Eigen::Matrix3d::Zero()};
  // ---- (ΔR, Δv, Δp) 噪声协方差 9x9 ----
  Eigen::Matrix<double, 9, 9> cov{Eigen::Matrix<double, 9, 9>::Zero()};

  /// bias 一阶更新：ΔR/Δv/Δp 修正到新 bias。返回 |Δb| 是否超出线性范围。
  bool applyBiasUpdate(const Eigen::Vector3d& bg, const Eigen::Vector3d& ba);

 private:
  void resetIntegrals();

  PreintParams params_;
  Eigen::Vector3d bg_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d ba_{Eigen::Vector3d::Zero()};
  std::vector<ImuSample> samples_;  // 原始样本缓存（重积分用）
  double t_start_{0.0};
  double t_end_{0.0};
};

}  // namespace superlivo_c
