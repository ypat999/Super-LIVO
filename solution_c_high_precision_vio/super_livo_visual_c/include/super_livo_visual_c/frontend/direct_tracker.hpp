// ============================================================================
// 方案 C · 直接法光度跟踪（粗到细 GN，不进 Ceres）
// ----------------------------------------------------------------------------
// 用滑窗内 KF 的活跃地标（host 系逆深度）把点投影到当前帧，最小化 9 点图案
// SSD，联合估计当前帧相机位姿（体扰动 6 dof）+ 仿射亮度 (a, b)。
// 初始化阶段（无 IMU）位姿初值 = 上一帧结果；有 IMU 后由 pipeline 叠加预积分
// 旋转外推。
// ============================================================================
#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"

namespace superlivo_c {

/// 跟踪失败原因分类（Task1：把 89% track_fail 拆成可诊断的流水线阶段）。
/// 每个被跟踪的点归入一个原因；kNone 表示内点。kInsufficient 仅用于帧级。
/// FB/Geometric/Depth/Parallax/Backend 预留给后续任务（当前计数为 0）。
enum class TrackFailReason : std::uint8_t {
  kNone = 0,        // 内点（跟踪成功）
  kNoCandidate,     // 逆深度无效（rho<=1e-6），构造观测时即丢弃
  kSkipped,         // 抽样截断（超过 max_track_points 未处理）
  kBehind,          // 投影后 z 过小（在相机后方/过近）
  kProjection,      // 当前帧采样点出界（投影位置越界）
  kHostPatch,       // host 帧图案采样失败（host≠latest 坐标/边界）
  kPhotometric,     // 光度残差超限（粗层 SSD 复审剔除）
  kForwardBackward, // 预留：前后向一致性
  kGeometric,       // 预留：极线/重投影几何验证
  kDepth,           // 预留：深度一致性
  kParallax,        // 预留：视差不足
  kBackend,         // 预留：后端接收/内点化
  kInsufficient,    // 帧级：失败但无主导单点原因
  kCount            // 计数哨兵
};

struct TrackerOptions {
  int iterations_per_level{4};
  double outlier_photo_ssd{20.0};  // 单点 9 样本总 SSD 外点阈值（灰度²）
  double sigma_photo{8.0};         // 残差缩放（数值稳定用）
  double min_grad_for_point{8.0};  // 采样点梯度太弱的点跳过
  int max_track_points{900};
};

struct TrackResult {
  bool ok{false};
  Eigen::Isometry3d T_w_c{Eigen::Isometry3d::Identity()};  // 当前帧相机位姿
  double a{1.0};
  double b{0.0};
  int inliers{0};
  double mean_err{0.0};    // 内点平均光度残差绝对值
  double mean_flow{0.0};   // 内点平均光流（相对参考帧 uv，像素）
  // 与输入 points 一一对应（未跟踪到/外点：inlier=false）
  std::vector<Eigen::Vector2d> uvs;
  std::vector<bool> inlier;
  // 与输入 points 一一对应：每个点的失败原因（kNone=内点）。
  std::vector<std::uint8_t> fail_reason;
  // 本次跟踪的逐原因点计数（含 kNone）与帧级主导原因。
  int reason_count[static_cast<int>(TrackFailReason::kCount)]{};
  TrackFailReason frame_reason{TrackFailReason::kInsufficient};
  // 调试：外点标记原因计数（GN 全程累计）
  int dbg_behind{0};   // 投影 z 过小
  int dbg_oob{0};      // 采样出界
  int dbg_photo{0};    // 光度残差超限
  int dbg_used0{0};    // 最粗层首轮可用点数
  // 分级判定（DM-VIO coarse tracking 精神）：光度内点不足但 IMU 旋转先验
  // 有效时，位姿由先验主导（旋转=陀螺、平移=光度/匀速），仍判 ok 但本帧
  // 不落 KF、不记观测（pipeline 处理）。
  bool imu_dominant{false};
  // 最粗层首轮投影统计（诊断 NaN/越界）
  int dbg_uv_nan{0};
  int dbg_uv_out{0};
  float dbg_uv_x_min{0.f}, dbg_uv_x_max{0.f};
  float dbg_uv_y_min{0.f}, dbg_uv_y_max{0.f};
  float dbg_z_min{0.f}, dbg_z_max{0.f};
  double dbg_dx0{0.0};   // 最粗层首轮 dx 范数
  double dbg_r0{0.0};    // 最粗层首轮平均 |r|
};

class DirectTracker {
 public:
  /// 跟踪数据源：参考（最新 KF）系下的活跃点。
  struct TrackPoint {
    Eigen::Isometry3d T_w_c;  // host 相机位姿（当前估计值）
    Eigen::Vector3d bearing;  // host 系单位射线
    double rho{0.0};
    float color[kPatternSize]{};
    Eigen::Vector2d uv_ref{Eigen::Vector2d::Zero()};  // 参考 KF 上的 uv
    /// host 金字塔（可选）：提供时图案色按当前金字塔层采样（两侧同等模糊，
    /// 消除粗层"锐利图案 vs 模糊当前帧"的伪残差地板）；空则退化为 color[]。
    const Pyramid* host_pyr{nullptr};
  };

  DirectTracker(const Pinhole& cam, const TrackerOptions& opt)
      : cam_(cam), opt_(opt) {}

  /// 粗到细跟踪。T_w_c_init 为当前帧位姿初值（pipeline 已叠加陀螺预积分
  /// 旋转 + 匀速平移外推）。
  /// lambda_rot：旋转 IMU 先验权重 λ（0=关闭）。>0 时把初值旋转作为强先验
  /// 加入 GN：H 旋转块 += λ·I、g += λ·log(R_init^T R_cur)，即光度差时旋转
  /// 被拉回陀螺预测、光度强时仍可修正。λ 由 pipeline 按 1/σ_prior² 定标
  /// （σ_prior = max(陀螺 1σ, 下限)）。
  TrackResult track(const std::vector<TrackPoint>& points,
                    const PyramidPtr& cur_pyr,
                    const Eigen::Isometry3d& T_w_c_init, double a_init = 1.0,
                    double b_init = 0.0, double lambda_rot = 0.0) const;

 private:
  const Pinhole& cam_;
  TrackerOptions opt_;
};

}  // namespace superlivo_c
