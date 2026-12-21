#pragma once

#include <vector>

#include <Eigen/Core>

namespace superlivo_b {

// ============================================================================
// 方案 B · 特征轨迹（对应 gpt双方案设计.md §3.3 "多帧视觉轨迹约束"）
// ----------------------------------------------------------------------------
// 即使 OctVox 几何地图出现扭曲，连续图像中同一特征仍能形成独立的多帧运动约束。
// ============================================================================

/// 单个特征的一次观测：像素坐标 + 当时相机在世界系下的位姿。
struct FeatureObservation {
  double stamp{0.0};
  Eigen::Vector2d pixel{Eigen::Vector2d::Zero()};
  Eigen::Matrix4d T_wc{Eigen::Matrix4d::Identity()};  ///< 相机 -> 世界
};

/// 特征轨迹：同一空间特征的多帧观测。
struct FeatureTrack {
  int id{0};
  std::vector<FeatureObservation> observations;       ///< 多帧观测（时间升序）
  Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()}; ///< 三角化结果（可选）
  double quality{0.0};
  bool triangulated{false};
  bool valid{false};

  /// 单条轨迹的观测史上限：保留首帧（最长基线，视差与三角化最有利）+ 最近若干帧。
  /// 不截断的话，长期存活的锚点观测数会涨到数百，视差扫描与 MSCKF 零空间都按 n² 膨胀。
  static constexpr std::size_t kMaxObservations = 16;

  /// 追加一次观测（自动保持时间升序，并按 kMaxObservations 裁剪过长历史）。
  void addObservation(const FeatureObservation& observation);

  /// 无内参兼容入口：沿用历史实现，直接把像素坐标放入 (x, y, 1)。
  /// 新代码若持有相机内参，应使用下面的带内参重载。
  double parallaxDeg() const;

  /// 使用针孔内参把像素归一化为 ((u-cx)/fx, (v-cy)/fy, 1) 后计算最大视差（度）。
  /// fx/fy 无效时回退到无内参兼容路径；缓存按内参区分。
  double parallaxDeg(double fx, double fy, double cx, double cy) const;

  /// 轨迹是否具备进入多帧约束的基本条件（使用无内参视差，保持旧接口行为）。
  bool readyForConstraint(int min_observations, double min_parallax_deg) const;

 private:
  /// 最大视差缓存，-1 表示待重建。
  mutable double max_parallax_cache_{-1.0};
  mutable double cache_fx_{0.0};
  mutable double cache_fy_{0.0};
  mutable double cache_cx_{0.0};
  mutable double cache_cy_{0.0};
};

}  // namespace superlivo_b
