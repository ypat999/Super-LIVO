// ============================================================================
// 方案 C · VIO 对齐（单目尺度 + 重力 + 速度 + 陀螺零偏闭式估计）
// ----------------------------------------------------------------------------
// ① 陀螺零偏 bg：最小化 Σ‖Log(ΔR_pre(bg)ᵀ · R_iᵀR_j)‖²（数值 GN，3 维）。
// ② 尺度 s、重力 g、速度 v_0..v_m：Forster 闭式线性对齐（SVD 最小二乘）。
//    未知量 [s(1), g(3), v_0..v_m(3(m+1))]，每对相邻 KF 贡献 6 行方程：
//      Δp_pre = R_iᵀ (s p_j − s p_i − v_i Δt − ½ g Δt²)
//      Δv_pre = R_iᵀ (v_j − v_i − g Δt)
// ③ 校验：重力模长 / 配置值 < 5%，s > 0；输出世界系重定向旋转 R_g
//    （使 g 方向 = (0,0,−1)）与尺度。
// ============================================================================
#pragma once

#include <deque>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/imu/imu_buffer.hpp"
#include "super_livo_visual_c/imu/preintegration.hpp"
#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

struct AlignOptions {
  PreintParams imu;
  double gravity_norm{9.7946};
  int min_pairs{3};            // 最少相邻对数（≥3 → ≥4 KF）
  double max_gravity_err{0.05};
  int bg_gn_iterations{8};
};

struct AlignResult {
  bool ok{false};
  double s{1.0};
  Eigen::Matrix3d R_g{Eigen::Matrix3d::Identity()};  // VO 世界系 → 规范世界系
  Eigen::Vector3d bg{Eigen::Vector3d::Zero()};
  // 各窗口 KF 的速度（VO 世界系、任意尺度；与 window 下标一一对应）。
  // 闭式解本来就算出了 v_0..v_m，必须导出：进入 kVio 时若把 v 留成 0，
  // IMU 因子残差会瞬间放大十几倍，BA 会把位姿拉坏。
  std::vector<Eigen::Vector3d> v;
  std::string fail_reason;
};

class VioAligner {
 public:
  VioAligner(const AlignOptions& opt, const ImuBuffer& imu)
      : opt_(opt), imu_(imu) {}

  /// 输入窗口（VO 模式，位姿任意尺度）；输出对齐结果。
  AlignResult align(const std::deque<KfPtr>& window) const;

 private:
  Eigen::Vector3d estimateGyroBias(const std::deque<KfPtr>& window) const;

  AlignOptions opt_;
  const ImuBuffer& imu_;
};

}  // namespace superlivo_c
