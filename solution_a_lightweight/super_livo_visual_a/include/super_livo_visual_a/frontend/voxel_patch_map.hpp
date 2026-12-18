#pragma once

#include <cstdint>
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
};

class VoxelPatchMap {
 public:
  struct Options {
    double voxel_size{0.25};          ///< 体素边长（米）
    int patch_half_size{5};           ///< patch 半径，11x11
    int search_radius{5};             ///< 预测像素附近搜索半径（像素）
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
    bool enable_warp{false};          ///< 按参考视角/尺度自适应 warp 参考 patch
    double max_scale_change{1.8};     ///< 无平面法向时允许的尺度变化上限
    double min_view_cos{0.25};        ///< 参考/当前视角与表面法向的最小余弦
    double consensus_mad_factor{0.0}; ///< 残差鲁棒剔除阈值（中位数 + k*MAD，0=关闭）
    double consensus_min_px{0.8};     ///< 鲁棒剔除阈值的额外下限（像素）
    int max_matches_per_frame{0};     ///< 每帧最多送入更新的匹配数（0=不限）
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
    int projected{0};
    int attempted{0};
    int matched{0};
    int rejected_ncc{0};
    int rejected_margin{0};
    int rejected_out_of_image{0};
    int rejected_residual{0};
    int rejected_too_close{0};
    int rejected_consensus{0};
    int rejected_capped{0};
    int warped{0};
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
    // 参考视角几何：用于把固定参考 patch 透视/尺度归一化到当前视角。
    Eigen::Matrix4d T_wc_ref{Eigen::Matrix4d::Identity()};
    Eigen::Vector3d normal_world{Eigen::Vector3d::Zero()};
    float u_ref{0.0F};
    float v_ref{0.0F};
    double ref_depth{0.0};
    bool has_ref_pose{false};
    bool has_normal{false};
  };

  explicit VoxelPatchMap(const Options& options);

  void reset();

  /// 从当前灰度图写入一个特征 patch。patch 以首次观测为准，不随帧更新。
  InsertStatus insert(int feature_id, const Eigen::Vector3d& p_world,
                      const cv::Mat& gray, float u, float v, double stamp,
                      const Eigen::Matrix4d* T_wc = nullptr,
                      const Eigen::Vector3d* normal_world = nullptr);

  /// 把地图条目投影到当前图像并做局部 ZNCC 匹配。
  std::vector<VoxelPatchMatch> match(
      const cv::Mat& gray, const Eigen::Matrix4d& T_wc,
      double fx, double fy, double cx, double cy,
      MatchStats* stats = nullptr);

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

  Options options_;
  std::unordered_map<VoxelKey, Entry, VoxelKeyHash> entries_;
  std::unordered_map<int, VoxelKey> key_by_id_;
  int next_id_{1};
};

}  // namespace superlivo_a
