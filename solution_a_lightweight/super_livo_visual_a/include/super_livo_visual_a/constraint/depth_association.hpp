#pragma once

#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "super_livo_visual_a/frontend/klt_frontend.hpp"

namespace superlivo_a {

// ============================================================================
// 方案 A · 深度关联（对应 gpt双方案设计.md §2.2）
// ----------------------------------------------------------------------------
// 把图像特征与 LiDAR 几何关联，得到三维锚点。深度来源优先级：
//   1. "local_map"     ：外部注入的 OctVox 局部地图点（主来源）
//   2. "sweep"         ：外部注入的当前 LiDAR 扫描点（局部地图稀疏时兜底）
//   3. "recent_anchor" ：最近 anchor_window 帧成功关联的锚点缓存（不依赖全局地图）
//
// 关联方式：把三维点投影到图像，按像素邻域（pixel_radius）收集候选，
// 用深度中位数 + search_radius 做一致性过滤，再取平均得到锚点。
// ============================================================================

/// World-frame LiDAR point with optional plane/uncertainty metadata.
struct LidarWorldPoint {
  Eigen::Vector3d xyz{Eigen::Vector3d::Zero()};
  bool has_normal{false};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  bool has_covariance{false};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Zero()};
};

/// 由 LiDAR 提供的特征深度。
struct FeatureDepth {
  int id{0};
  Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()};  ///< 世界系三维锚点
  double depth{0.0};                                   ///< 相机系沿光轴深度
  bool valid{false};
  std::string source{"none"};  ///< "local_map" | "sweep" | "recent_anchor" | "none"
  // Optional per-point LIO geometry. Covariance is world-frame and row-major.
  // Valid only when the corresponding has_* flag is true. Aggregated anchors
  // carry the mean normal/covariance of their contributing neighbors.
  bool has_normal{false};
  Eigen::Vector3d normal_world{Eigen::Vector3d::Zero()};
  bool has_covariance{false};
  Eigen::Matrix3d covariance_world{Eigen::Matrix3d::Zero()};
  int geometry_neighbors{0};
  // Read-only association diagnostics. -1 means not measured/not applicable.
  long anchor_frame{-1};
  long anchor_age_frames{-1};
  // Exposure stamp of the image frame that produced/cached this anchor.
  // NaN means unknown; this is not the LiDAR point observation stamp.
  double anchor_exposure_stamp{std::numeric_limits<double>::quiet_NaN()};
  double anchor_age_s{std::numeric_limits<double>::quiet_NaN()};
  int candidates_local_map{-1};
  int candidates_sweep{-1};
  int consistency_rejected_local_map{-1};
  int consistency_rejected_sweep{-1};
  int recent_lookup{-1};  ///< 1 if cache lookup was attempted for this feature
  int recent_cache_miss{-1};
  int recent_stale{-1};
  int recent_out_of_depth{-1};
};

/// 图像特征 <-> LiDAR 几何的深度关联。
class LidarDepthAssociation {
 public:
  struct Options {
    double fx{0.0};  ///< 相机内参（必须设置）
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    int image_width{0};
    int image_height{0};
    int pixel_radius{3};        ///< 像素邻域半径
    double search_radius{0.3};  ///< 深度一致性容差（米）
    double min_depth{0.5};
    double max_depth{80.0};
    int max_neighbors{5};
    bool single_point_anchor{false};  ///< Use one nearest projected LiDAR point instead of XYZ averaging.
    int anchor_window{5};       ///< 最近锚点缓存帧数
    // 实验项（默认关闭）：用邻域点局部平面 + 当前视线求交恢复深度。
    bool ray_plane_enable{false};
    int ray_plane_min_neighbors{3};
    double ray_plane_max_rms_m{0.10};
    double ray_plane_min_cos{0.15};
    double ray_plane_max_depth_delta_ratio{0.25};
    bool ray_plane_covariance_enable{false};
    double ray_plane_sigma_m{0.03};
  };

  explicit LidarDepthAssociation(const Options& options);

  /// 注入 OctVox 局部地图点（世界系）。每个 LiDAR 帧更新一次即可。
  void setLocalMap(const std::vector<LidarWorldPoint>& points_world) {
    local_map_ptr_ = &points_world;
  }

  /// 注入当前 LiDAR 扫描点（世界系），作为局部地图稀疏时的兜底。
  void setSweep(std::vector<LidarWorldPoint> points_world);

  /// 对每个特征建立三维锚点。
  std::vector<FeatureDepth> associate(const std::vector<FeatureObs>& features,
                                      const Eigen::Matrix4d& T_wc,
                                      bool allow_recent_anchors = true,
                                      double exposure_stamp =
                                          std::numeric_limits<double>::quiet_NaN()) const;

  const Options& options() const;

  /// Current internal association frame (first call = 1), for diagnostics.
  long currentFrame() const { return frame_index_; }

 private:
  Options options_;
  std::vector<LidarWorldPoint> sweep_;
  const std::vector<LidarWorldPoint>* local_map_ptr_{nullptr};

  /// 画面范围的归一化坐标边界（x/z、y/z），构造时按内参预计算。
  /// 局部地图动辄数万点，其中大多数在相机视场外：投影前先用乘法比较粗筛掉，
  /// 只有可能落入画面的点才做除法、才进像素栅格。
  bool frustum_ready_{false};
  double x_min_{0.0};
  double x_max_{0.0};
  double y_min_{0.0};
  double y_max_{0.0};

  /// 最近锚点缓存：feature_id -> (锚点, 帧号)。
  struct CachedAnchor {
    Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()};
    bool has_normal{false};
    Eigen::Vector3d normal_world{Eigen::Vector3d::Zero()};
    bool has_covariance{false};
    Eigen::Matrix3d covariance_world{Eigen::Matrix3d::Zero()};
    long frame{0};
    double exposure_stamp{std::numeric_limits<double>::quiet_NaN()};
  };
  mutable std::unordered_map<int, CachedAnchor> recent_anchors_;
  mutable long frame_index_{0};
};

}  // namespace superlivo_a
