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
  // Optional gyro-bias calibration from the stationary pre-bootstrap window.
  // When valid, align() uses it directly: short VO windows can observably
  // corrupt the closed-form bias through visual rotation noise.
  Eigen::Vector3d bg_prior{Eigen::Vector3d::Zero()};
  bool has_bg_prior{false};
  // Iteration15 根因修复：起步行走的重力-加速度简并使自由闭式解 g 方向倾斜
  // 8.78°（参照=静止段重力经陀螺积分传播到窗口首 KF，只含旋转、对简并免疫，
  // 精度 ~1°），幽灵水平加速度 1.5 m/s² → ba 饱和 → 传播漂移 → 跟踪崩解。
  // 提供该参照后按它固定方向、只解幅值 α 与速度的联合线性系统；参照缺失
  // 时回退自由解。
  Eigen::Vector3d g_dir_ref{Eigen::Vector3d::Zero()};
  bool has_g_dir_ref{false};
};

struct AlignResult {
  bool ok{false};
  double s{1.0};
  Eigen::Matrix3d R_g{Eigen::Matrix3d::Identity()};  // VO 世界系 → 规范世界系
  Eigen::Vector3d bg{Eigen::Vector3d::Zero()};
  // Metric velocities in the input VO world orientation (applyAlignment
  // rotates them by R_g; it must NOT multiply them by s again). One per KF.
  // 进入 kVio 时若把 v 留成 0，IMU 因子残差会瞬间放大，BA 会把位姿拉坏。
  std::vector<Eigen::Vector3d> v;
  // Iteration15 诊断：闭式解 VO 系重力向量与线性方程组条件数。
  // δ(g_vo, acc 静止段参照) 反向（~171°）且 |rv| 自洽 → 自洽性检查对 g 绝对
  // 方向不敏感（Rg 由 g_vo 构造，恒有 Rgᵀ·g_new = s·g_vo），必须用独立参照。
  Eigen::Vector3d g_vo{Eigen::Vector3d::Zero()};
  double cond{0.0};  // σmax/σmin（inf=退化）
  // 方向约束生效时的自由解 g_vo（验证 α 一致性与事后倾斜证据用；未约束时为 0）。
  Eigen::Vector3d g_vo_free{Eigen::Vector3d::Zero()};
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
