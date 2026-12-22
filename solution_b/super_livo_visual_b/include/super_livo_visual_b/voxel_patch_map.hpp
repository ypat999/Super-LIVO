#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace superlivo_b {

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
};

class VoxelPatchMap {
 public:
  struct Options {
    double voxel_size{0.25};          ///< 体素边长（米）
    int patch_half_size{5};           ///< patch 半径，11x11
    int search_radius{4};             ///< 预测像素附近搜索半径（像素）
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
    bool refresh_occupied{false};     ///< 已占用体素允许用新观测刷新参考 patch
    bool refresh_update_world{false}; ///< 刷新时同时用新观测坐标覆盖条目世界坐标
    double adaptive_search_m{0.0};    ///< >0 时按深度自适应搜索窗口（米）
    int adaptive_search_min_px{4};    ///< 自适应搜索半径下限（像素）
    int adaptive_search_max_px{16};   ///< 自适应搜索半径上限（像素）
    // 半直接法：在 ZNCC 亚像素峰基础上用 patch 光度 Gauss-Newton 继续精修中心。
    bool photometric_refine{false};
    int photometric_refine_iterations{4};
    double photometric_refine_max_step_px{0.5};
    double photometric_refine_max_shift_px{1.0};
  };

  enum class InsertStatus : std::uint8_t {
    kInserted = 0,
    kRejectedInvalid = 1,
    kRejectedTexture = 2,
    kRejectedVoxelOccupied = 3,
    kRejectedCapacity = 4,
  };

  struct InsertStats {
    int inserted{0};
    int rejected_invalid{0};
    int rejected_texture{0};
    int rejected_voxel_occupied{0};
    int rejected_capacity{0};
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
  };

  explicit VoxelPatchMap(const Options& options);

  void reset();

  /// 从当前灰度图写入一个特征 patch。patch 以首次观测为准，不随帧更新。
  InsertStatus insert(int feature_id, const Eigen::Vector3d& p_world,
                      const cv::Mat& gray, float u, float v, double stamp);

  /// 把地图条目投影到当前图像并做局部 ZNCC 匹配。
  /// search_radius_override < 0 时用 options().search_radius；
  /// max_residual_override < 0 时用 options().max_residual_px。
  std::vector<VoxelPatchMatch> match(
      const cv::Mat& gray, const Eigen::Matrix4d& T_wc,
      double fx, double fy, double cx, double cy,
      MatchStats* stats = nullptr, int search_radius_override = -1,
      double max_residual_override = -1.0);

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

}  // namespace superlivo_b
