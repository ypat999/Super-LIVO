#pragma once

#include <vector>

#include <Eigen/Core>

#include "super_livo_visual_a/constraint/depth_association.hpp"
#include "super_livo_visual_a/frontend/klt_frontend.hpp"

namespace superlivo_a {

// ============================================================================
// 方案 A · 2D-3D 重投影约束（对应 gpt双方案设计.md §2.2）
// ----------------------------------------------------------------------------
// 观测方程：r_i = z_i - pi(K * T_CW * P_W,i)
// 雅可比基于相机位姿的左扰动（se3，6 维），因此 H/b 是 6x6 / 6x1，
// 由宿主 ESIKF 注入到状态的旋转/位置块。
// ============================================================================

/// 一个特征块的重投影残差及其对相机位姿（左扰动）的雅可比。
struct VisualResidualBlock {
  int id{0};
  Eigen::Vector2d residual{Eigen::Vector2d::Zero()};                          ///< r = z - pi(...)
  Eigen::Matrix<double, 2, 6> jacobian{Eigen::Matrix<double, 2, 6>::Zero()};  ///< dr/d(se3)
  double weight{1.0};                                                          ///< Huber 权重
  double variance{1.0};                     ///< 测量方差（像素²），accumulate 按 1/variance 加权
  std::string depth_source{"none"};          ///< read-only provenance for diagnostics
  bool valid{false};
};

struct ReprojectionBuildStats {
  int depth_missing{0};
  int behind_camera{0};
  int pixel_outliers{0};
  int pixel_outliers_local_map{0};
  int pixel_outliers_sweep{0};
  int pixel_outliers_recent_anchor{0};
  int age_rejected{0};
  int blocks_before_min_constraints{0};
  int returned_blocks{0};
  int returned_blocks_local_map{0};
  int returned_blocks_sweep{0};
  int returned_blocks_recent_anchor{0};
  int variance_samples_local_map{0};
  int variance_samples_sweep{0};
  int variance_samples_recent_anchor{0};
  double variance_sum_local_map{0.0};
  double variance_sum_sweep{0.0};
  double variance_sum_recent_anchor{0.0};
  // LiDAR normal/covariance are not yet transported into FeatureDepth.
  int lidar_normal_available{0};
  int lidar_covariance_available{0};
};

/// 2D-3D 重投影约束构造器。
class ReprojectionConstraint {
 public:
  struct Options {
    double fx{0.0};  ///< 相机内参（必须设置）
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    double huber_delta{1.0};      ///< Huber 核阈值（像素）
    int min_constraints{8};       ///< 最小有效约束数
    double max_pixel_error{8.0};  ///< 外点阈值（像素）
    /// Minimum consecutive track age for navigation constraints. 0 disables
    /// the gate. External/diagnostic observations with age 0 are exempt only
    /// when this gate is disabled.
    int min_track_age{0};
    // ---- 测量噪声模型（此前缺失，等价于 σ=1 px 且深度关联完全准确）------
    double sigma_pix{1.5};        ///< 特征跟踪/亚像素拟合噪声（px）
    double sigma_anchor{0.05};    ///< 三维锚点横向不确定度（m），折算成 f·σ/z 像素
    bool use_lidar_covariance{false};  ///< Use transported per-point 3x3 covariance when valid.
    bool use_lidar_normal{false};      ///< Reject anchors whose normal is nearly view-perpendicular.
    double voxel_patch_variance_scale{1.0};  ///< Inflate variance of voxel_patch 2D-3D matches.
  };

  explicit ReprojectionConstraint(const Options& options);

  /// 根据特征观测与 LiDAR 深度生成残差块。
  std::vector<VisualResidualBlock> build(
      const std::vector<FeatureObs>& features,
      const std::vector<FeatureDepth>& depths, const Eigen::Matrix4d& T_wc,
      ReprojectionBuildStats* stats = nullptr) const;

  /// 汇总为 6 维法方程 H * dx = b 与鲁棒代价。
  void accumulate(const std::vector<VisualResidualBlock>& blocks,
                  Eigen::MatrixXd& H,
                  Eigen::VectorXd& b,
                  double& cost) const;

  const Options& options() const;

 private:
  Options options_;
};

}  // namespace superlivo_a
