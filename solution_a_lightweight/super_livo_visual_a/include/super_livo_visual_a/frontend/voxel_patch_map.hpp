#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace superlivo_a {

// ============================================================================
// 方案 A · 体素 patch 特征地图（稀疏 FL2 patch 思路）
// ----------------------------------------------------------------------------
// 把 KLT 特征（世界系 3D 点 + 固定参考灰度 patch）按体素键存起来。
// 后续帧只需把条目投影到当前图像，在预测像素附近做 ZNCC 匹配，即可得到
// 带亚像素的 2D-3D 对应；不需要跨帧维持 KLT ID，也不需要重新做深度关联。
//
// 本模块只负责存储与匹配，不修改位姿；调用方决定匹配结果是否进入更新。
// ============================================================================

struct VoxelPatchMatch {
  int id{0};                          ///< 地图条目稳定 ID
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  float u{0.0F};                      ///< 匹配到的亚像素像素坐标
  float v{0.0F};
  float predicted_u{0.0F};            ///< 用当前位姿预测的像素坐标
  float predicted_v{0.0F};
  float ncc{0.0F};                    ///< 零均值归一化互相关峰值
  float residual_px{0.0F};            ///< 匹配点与预测点距离（像素）
  bool long_term{false};              ///< 条目年龄 >= long_term_age_sec
};

class VoxelPatchMap {
 public:
  struct Options {
    double voxel_size{0.25};          ///< 体素边长（米）
    int patch_half_size{5};           ///< patch 半径，11x11
    int search_radius{4};             ///< 预测像素附近搜索半径（像素）
    double adaptive_search_m{0.0};    ///< >0 时按深度自适应搜索半径（米）
    int adaptive_search_min_px{4};    ///< 自适应搜索半径下限（像素）
    int adaptive_search_max_px{16};   ///< 自适应搜索半径上限（像素）
    double ncc_threshold{0.75};       ///< ZNCC 最低接受阈值
    double peak_margin{0.03};         ///< 最佳与次佳峰的最小差值
    double min_peak_separation{4.0};  ///< 次佳峰与最佳峰的最小间隔（像素）
    double max_residual_px{8.0};      ///< 匹配点相对预测点的最大残差（像素）
    double min_distance_px{5.0};      ///< 匹配结果之间的最小像素间距
    double min_texture_std{8.0};      ///< 参考 patch 最低灰度标准差
    double max_saturated_ratio{0.5};  ///< 灰度 >= 250 像素占比上限
    int max_entries{20000};           ///< 地图条目上限
    double min_depth{0.3};            ///< 投影有效深度范围（米）
    double max_depth{80.0};
    int min_track_age{1};             ///< 写入地图所需的最小 KLT 轨迹年龄
    bool enable_spatial_cull{true};   ///< 用粗网格+AABB 裁剪待扫描条目
    double spatial_cell_size{8.0};    ///< 粗网格边长（米）
    double pre_dedup_px{3.0};         ///< 匹配前在预测像素上的去重半径（0=关闭）
    // FL2 法向先验：Entry 记录首次观测时的 LiDAR 平面法向与参考相机位姿，
    // 匹配时用平面单应构造参考像素->当前视角的局部仿射，把参考 patch 采样成
    // 当前视角形状的模板再做 ZNCC；法向未知的条目回退原模板。
    bool normal_warp{false};          ///< 开启法向仿射 warp 模板
    double normal_warp_min_change{0.0};  ///< warp 雅可比偏离单位阵小于此值时不 warp（避免小视角下重采样模糊）
    double normal_gate_cos{0.0};      ///< >0 时要求 |n·ray| >= 阈值，否则跳过匹配
    double long_term_age_sec{5.0};    ///< 条目年龄达到该值视为长期/跨趟条目（用于统计与筛选）
    bool long_term_only{false};       ///< 仅匹配长期条目，排除近期自锚定条目
    // 平面 canonical 模板：把参考图按墙面法向投影到固定物理分辨率的正面网格，
    // 仅在接近法向的高质量观测更新模板；匹配其他视角时用当前位姿按平面单应
    // 把 canonical 模板重采样到当前像素网格。
    bool canonical_patch_enable{false};
    int canonical_patch_half_size{8};       ///< canonical 模板半径，17x17
    double canonical_spacing_m{0.015};      ///< canonical 像素物理间距（米）
    double canonical_update_min_cos{0.8};   ///< 允许建/更新模板的最小 |n·ray|
    double canonical_update_cos_margin{0.02};  ///< 更新需比当前模板更接近法向的增量
    double canonical_update_max_anchor_dist{0.06};  ///< 观测与条目锚点最大距离（米）
    int canonical_update_max_count{4};      ///< 单条目 canonical 模板最多更新次数
    double canonical_match_min_cos{0.5};    ///< 匹配时允许的最小 |n·ray|
    bool canonical_match_fallback_raw{true};  ///< canonical warp 失败时回退原始 patch
    bool canonical_match_prefer_raw{false};   ///< 先用原始 patch 匹配，失败时再重试 canonical warp
    bool canonical_match_pick_best{false};    ///< 同时评估原始与 canonical 模板并取更高 NCC
    // 实验项（默认关闭）：多参考 canonical 模板 + 轻量遮挡检查。
    bool multi_ref_enable{false};
    int multi_ref_max{2};
    bool ref_occlusion_enable{false};
    double ref_occlusion_max_depth_ratio{0.85};
    double ref_occlusion_radius_m{0.08};
  };

  enum class InsertStatus : std::uint8_t {
    kInserted = 0,
    kRejectedInvalid = 1,
    kRejectedTexture = 2,
    kRejectedVoxelOccupied = 3,
    kRejectedCapacity = 4,
    kUpdatedCanonical = 5,
  };

  struct InsertStats {
    int inserted{0};
    int rejected_invalid{0};
    int rejected_texture{0};
    int rejected_voxel_occupied{0};
    int rejected_capacity{0};
    int updated_canonical{0};
  };

  struct MatchStats {
    int map_entries{0};
    int scanned_entries{0};
    int projected{0};
    int attempted{0};
    int matched{0};
    int rejected_ncc{0};
    int rejected_margin{0};
    int rejected_out_of_image{0};
    int rejected_residual{0};
    int rejected_too_close{0};
    int rejected_pre_dedup{0};
    int rejected_normal_gate{0};
    int rejected_canonical_angle{0};    ///< canonical 条目当前视角过斜被跳过
    int warped_entries{0};              ///< 使用法向/ canonical warp 模板的匹配次数
    int long_term_attempted{0};         ///< 参与的长期条目的尝试匹配次数
    int long_term_matched{0};           ///< 最终匹配中的长期条目数
    double ncc_mean{0.0};
    double ncc_p10{0.0};
    double ncc_p50{0.0};
    double ncc_p90{0.0};
    double residual_mean_px{0.0};
    double residual_p50_px{0.0};
    double residual_p90_px{0.0};
    double residual_max_px{0.0};
    double match_ms{0.0};
  };

  struct Entry {
    int id{0};
    Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
    cv::Mat patch;                    ///< 固定参考 patch，CV_8UC1
    float texture_std{0.0F};
    double created_stamp{0.0};
    double last_matched_stamp{0.0};
    int observations{0};
    int source_feature_id{0};         ///< 首次写入时的 KLT 特征 ID（仅诊断）
    float ref_px_u{0.0F};             ///< 参考 patch 的像素中心（取整后）
    float ref_px_v{0.0F};
    // FL2 法向先验：参考观测时的 LiDAR 平面法向与相机位姿。
    bool has_normal{false};
    Eigen::Vector3d normal_world{Eigen::Vector3d::Zero()};
    bool has_ref_pose{false};
    Eigen::Matrix4d T_wc_ref{Eigen::Matrix4d::Identity()};
    // 平面 canonical 模板（与 p_world/normal_world 同一平面，几何锚点不变）。
    bool has_canonical{false};
    cv::Mat canonical_patch;          ///< CV_8UC1，正面网格模板
    Eigen::Vector3d canonical_u{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d canonical_v{Eigen::Vector3d::UnitY()};
    float canonical_spacing_m{0.015F};
    float canonical_ref_cos{0.0F};
    int canonical_updates{0};
    bool has_alt_canonical{false};
    cv::Mat alt_canonical_patch;      ///< CV_8UC1，另一个视角的 canonical 模板
    float alt_canonical_ref_cos{0.0F};
  };

  explicit VoxelPatchMap(const Options& options);

  void reset();

  /// 从当前灰度图写入一个特征 patch。patch 以首次观测为准，不随帧更新。
  /// normal_world / T_wc_ref 可选，仅在 normal_warp 开启时用于视角仿射 warp。
  InsertStatus insert(int feature_id, const Eigen::Vector3d& p_world,
                      const cv::Mat& gray, float u, float v, double stamp,
                      const Eigen::Vector3d* normal_world = nullptr,
                      const Eigen::Matrix4d* T_wc_ref = nullptr,
                      double fx = 0.0, double fy = 0.0,
                      double cx = 0.0, double cy = 0.0);

  /// 把地图条目投影到当前图像并做局部 ZNCC 匹配。
  std::vector<VoxelPatchMatch> match(
      const cv::Mat& gray, const Eigen::Matrix4d& T_wc,
      double fx, double fy, double cx, double cy,
      MatchStats* stats = nullptr, double stamp = -1.0);

  /// 记录本帧匹配结果对应条目的观测时间/次数（不改变地图几何）。
  void noteMatches(const std::vector<VoxelPatchMatch>& matches, double stamp);

  std::size_t size() const { return entries_.size(); }

  const Options& options() const { return options_; }

 private:
  struct VoxelKey {
    std::int32_t x{0};
    std::int32_t y{0};
    std::int32_t z{0};
    bool operator==(const VoxelKey& other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& key) const noexcept {
      std::uint64_t h = static_cast<std::uint64_t>(
          static_cast<std::uint32_t>(key.x));
      h = h * 0x9E3779B185EBCA87ULL ^ static_cast<std::uint32_t>(key.y);
      h = h * 0xC2B2AE3D27D4EB4FULL ^ static_cast<std::uint32_t>(key.z);
      return static_cast<std::size_t>(h);
    }
  };

  VoxelKey voxelKey(const Eigen::Vector3d& p_world) const;
  VoxelKey coarseKey(const Eigen::Vector3d& p_world) const;
  void collectEntries(const Eigen::Matrix4d& T_wc, double fx, double fy,
                      double cx, double cy, int image_width, int image_height,
                      std::vector<const Entry*>& out) const;

  Options options_;
  std::unordered_map<VoxelKey, Entry, VoxelKeyHash> entries_;
  std::unordered_map<int, VoxelKey> key_by_id_;
  std::unordered_map<VoxelKey, std::vector<Entry*>, VoxelKeyHash> coarse_cells_;
  int next_id_{1};
};

// ============================================================================
// 体素 patch 6DoF 位姿精修（对齐 B 方案 voxel_pose_refiner 语义）
// ----------------------------------------------------------------------------
// 直接使用 VoxelPatchMap 已给出的 2D-3D 对应（p_world, u, v）优化 T_wl，
// 带先验 + Huber 权重与总修正限幅；只把结果用于彩色/几何位姿缓存，不反馈
// 到 LIO/VIO 状态。匹配本身已由主流程算完，这里只增加一次 6x6 求解。
// ============================================================================
struct VoxelPoseRefineOptions {
  int min_matches{8};
  int max_iterations{4};
  double robust_px{2.0};
  double max_rms_px{6.0};
  double max_pos_m{0.15};
  double max_rot_rad{0.05235987755982989};
  double prior_pos_sigma_m{0.05};
  double prior_rot_sigma_rad{0.017453292519943295};
  double min_depth{0.3};
};

struct VoxelPoseRefineResult {
  bool valid{false};
  int matches{0};
  int inliers{0};
  int iterations{0};
  double rms_px{1e9};
  double dx_pos_m{0.0};
  double dx_rot_rad{0.0};
  Eigen::Matrix4d T_wl_refined{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d delta{Eigen::Matrix4d::Identity()};
  std::string reason;
};

VoxelPoseRefineResult refinePoseWithVoxelPatches(
    const std::vector<VoxelPatchMatch>& matches,
    const Eigen::Matrix4d& T_wl_base, const Eigen::Matrix4d& T_lc,
    double fx, double fy, double cx, double cy, int width, int height,
    const VoxelPoseRefineOptions& options);

}  // namespace superlivo_a
