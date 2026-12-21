#pragma once
// 体素多视图颜色中位数（per-voxel temporal median）
//
// 与旧的 VoxelColorFusion 的根本区别：
//   旧：对体素内所有观测做空间加权平均 → 同一 3cm 格子里不同物理点混色 → 边缘模糊
//   新：对每个 1cm 体素保存最近 K 帧 RGB，输出时逐通道取时间中位数
//       中位数对椒盐天然鲁棒：6 帧中 2 帧错色，中位数仍然正确
//
// 体素内只有同一物理面的亚厘米级抖动，不是空间平均，不会糊。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <unordered_map>

#include <Eigen/Core>

namespace colorizer {

template <int K>
class VoxelColorMedianWindow {
public:
  // K = 最近观测帧数。默认 6 保持原在线内存/行为；离线重投影可显式增大。
  // 旧的全量中位数回填会抹平纹理，生产默认关闭；resolveColor() 的离群阈值
  // 模式只改明显错色点，不做无条件平色。
  static_assert(K >= 1 && K <= 255, "K must fit uint8_t observation count");

  VoxelColorMedianWindow() = default;
  explicit VoxelColorMedianWindow(float voxel_size) { set_voxel_size(voxel_size); }

  void set_voxel_size(float vs) {
    enabled_ = (vs > 0.0f);
    inv_     = enabled_ ? 1.0f / vs : 0.0f;
    vs_      = vs;
  }

  bool   enabled() const { return enabled_; }
  size_t size()    const { return map_.size(); }
  void   clear()         { map_.clear(); }

  /// 条目上限（可选，用于限制长时间运行的内存）。
  /// 每个条目 = 12 B 键 + 20 B 观测 + 哈希开销 ≈ 60 B；3e6 条约 200 MB。
  /// 达到上限后只更新已存在的体素，不再接纳新体素（颜色覆盖范围冻结）。
  /// 默认不限制：Retail_Street 整段约 9.6e6 个 1 cm 体素（≈570 MB），
  /// 3e6 在上半段就饱和，之后新出现的体素永远拿不到颜色。
  void set_max_entries(std::size_t n) { max_entries_ = n; }
  std::size_t max_entries() const { return max_entries_; }

  /// 记录一帧观测：pos 世界系坐标，rgb 分量范围 [0,255]。
  /// quality <= 0 时由调用方自行过滤，此处不再检查。
  void insert(const Eigen::Vector3f& pos, const Eigen::Vector3f& rgb) {
    if (!enabled_) return;
    Key key{
      static_cast<int32_t>(std::floor(pos.x() * inv_)),
      static_cast<int32_t>(std::floor(pos.y() * inv_)),
      static_cast<int32_t>(std::floor(pos.z() * inv_))
    };
    auto it = map_.find(key);
    if (it == map_.end()) {
      if (map_.size() >= max_entries_) return;  // 硬上限：不再增长
      it = map_.emplace(key, Entry{}).first;
    }
    auto& e = it->second;
    auto& r = e.rgbs[e.next];
    r[0] = clamp_u8(rgb.x());
    r[1] = clamp_u8(rgb.y());
    r[2] = clamp_u8(rgb.z());
    e.next  = static_cast<uint8_t>((e.next + 1) % K);
    if (e.count < K) ++e.count;
  }

  /// 查询某位置所在体素的时间中位色（rgb 分量 [0,255]）。
  /// 返回 false 表示该体素没有观测（调用方保留原点色）。
  /// 用途：几何点全部保留，只在落盘时用体素中位色覆盖颜色，
  ///       不改变点数与坐标，避免体素化导致点云变稀。
  bool colorAt(const Eigen::Vector3f& pos, Eigen::Vector3d& rgb) const {
    if (!enabled_) return false;
    const Key key{
      static_cast<int32_t>(std::floor(pos.x() * inv_)),
      static_cast<int32_t>(std::floor(pos.y() * inv_)),
      static_cast<int32_t>(std::floor(pos.z() * inv_))
    };
    const auto it = map_.find(key);
    if (it == map_.end() || it->second.count == 0) return false;
    rgb = Eigen::Vector3d(
        median_ch(it->second, 0),
        median_ch(it->second, 1),
        median_ch(it->second, 2));
    return true;
  }

  /// 当前帧开始：此前帧的观测仍保留，当前帧的重复点只更新同一个 slot。
  void beginFrame() { ++frame_epoch_; }

  void insertFrame(const Eigen::Vector3f& pos, const Eigen::Vector3f& rgb,
                   float quality = 1.0F) {
    if (!enabled_) return;
    Key key{
      static_cast<int32_t>(std::floor(pos.x() * inv_)),
      static_cast<int32_t>(std::floor(pos.y() * inv_)),
      static_cast<int32_t>(std::floor(pos.z() * inv_))
    };
    auto it = map_.find(key);
    if (it == map_.end()) {
      if (map_.size() >= max_entries_) return;
      it = map_.emplace(key, Entry{}).first;
    }
    Entry& e = it->second;
    const auto c = std::array<uint8_t, 3>{clamp_u8(rgb.x()), clamp_u8(rgb.y()),
                                          clamp_u8(rgb.z())};
    if (e.frame == frame_epoch_ && e.count > 0) {
      // 同帧同体素可能有几十个 LiDAR 点；只更新本帧 slot，不能把 K 个历史
      // 位置全部覆盖成同一帧，否则“时间中位数”实际是单帧空间均值。
      if (quality < e.frame_quality) return;
      const int slot = (e.next + K - 1) % K;
      for (int ch = 0; ch < 3; ++ch) e.rgbs[slot][ch] = c[ch];
      e.frame_quality = quality;
      return;
    }
    e.frame = frame_epoch_;
    e.frame_quality = quality;
    auto& r = e.rgbs[e.next];
    r[0] = c[0]; r[1] = c[1]; r[2] = c[2];
    e.next = static_cast<uint8_t>((e.next + 1) % K);
    if (e.count < K) ++e.count;
  }

  /// Outlier-only resolution for texture preservation.  When threshold > 0,
  /// return true and write the temporal median only if the entry has at least
  /// min_count frame observations and current color is farther than threshold
  /// (RGB Euclidean distance) from that median.  Otherwise return false and
  /// leave the original observation untouched.  threshold <= 0 preserves the
  /// historical unconditional colorAt() behavior.
  bool resolveColor(const Eigen::Vector3f& pos, const Eigen::Vector3f& current,
                    double threshold, int min_count,
                    Eigen::Vector3d& rgb) const {
    if (threshold <= 0.0) return colorAt(pos, rgb);
    if (!enabled_) return false;
    const Key key{
      static_cast<int32_t>(std::floor(pos.x() * inv_)),
      static_cast<int32_t>(std::floor(pos.y() * inv_)),
      static_cast<int32_t>(std::floor(pos.z() * inv_))
    };
    const auto it = map_.find(key);
    if (it == map_.end() || it->second.count == 0 ||
        it->second.count < static_cast<uint8_t>(std::min(K, std::max(1, min_count)))) {
      return false;
    }
    const Entry& e = it->second;
    const Eigen::Vector3d med(median_ch(e, 0), median_ch(e, 1), median_ch(e, 2));
    const Eigen::Vector3d cur(current.x(), current.y(), current.z());
    if ((cur - med).norm() <= threshold) return false;
    rgb = med;
    return true;
  }

  /// 颜色冲突时：高梯度区域使用历史均值，其余区域使用历史中位数；
  /// 当前色与历史一致时保留当前观测，避免整图被体素常色抹平。
  bool adaptiveColorAt(const Eigen::Vector3f& pos, const Eigen::Vector3f& current,
                       float image_grad, float high_grad,
                       float disagree, Eigen::Vector3d& rgb) const {
    if (!enabled_) return false;
    const Key key{
      static_cast<int32_t>(std::floor(pos.x() * inv_)),
      static_cast<int32_t>(std::floor(pos.y() * inv_)),
      static_cast<int32_t>(std::floor(pos.z() * inv_))
    };
    const auto it = map_.find(key);
    if (it == map_.end() || it->second.count == 0) return false;
    const Entry& e = it->second;
    if (e.count < 2) {
      rgb = Eigen::Vector3d(current.x(), current.y(), current.z());
      return true;
    }
    Eigen::Vector3d med(median_ch(e, 0), median_ch(e, 1), median_ch(e, 2));
    Eigen::Vector3d mean(mean_ch(e, 0), mean_ch(e, 1), mean_ch(e, 2));
    const double d = (Eigen::Vector3d(current.x(), current.y(), current.z()) - med).norm();
    // 不按低梯度无条件信任当前帧：黑色遮挡/错投影也常位于弱纹理区。
    if (d < disagree) {
      rgb = Eigen::Vector3d(current.x(), current.y(), current.z());
    } else if (image_grad >= high_grad) {
      rgb = mean;
    } else {
      rgb = med;
    }
    return true;
  }

private:
  struct Key {
    int32_t x, y, z;
    bool operator==(const Key& o) const {
      return x == o.x && y == o.y && z == o.z;
    }
  };
  struct KeyHash {
    size_t operator()(const Key& k) const {
      // 三维整型混合（splitmix64 变体）
      uint64_t h = static_cast<uint32_t>(k.x) * 0x9e3779b97f4a7c15ULL;
      h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.y)) * 0xc2b2ae3d27d4eb4fULL;
      h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.z)) * 0x165667b19e3779f9ULL;
      h ^= h >> 32;
      return static_cast<size_t>(h);
    }
  };

  struct Entry {
    uint8_t rgbs[K][3] = {};
    uint64_t frame      = 0;
    float frame_quality = -1.0F;
    uint8_t count       = 0;
    uint8_t next        = 0;
  };

  static uint8_t clamp_u8(float v) {
    return static_cast<uint8_t>(
      std::min(255, std::max(0, static_cast<int>(v + 0.5f))));
  }

  double median_ch(const Entry& e, int ch) const {
    uint8_t buf[K];
    for (int i = 0; i < e.count; ++i) buf[i] = e.rgbs[i][ch];
    std::sort(buf, buf + e.count);
    const int mid = e.count / 2;
    if (e.count & 1) return static_cast<double>(buf[mid]);
    return (static_cast<double>(buf[mid - 1]) + buf[mid]) * 0.5;
  }

  double mean_ch(const Entry& e, int ch) const {
    double sum = 0.0;
    for (int i = 0; i < e.count; ++i) sum += e.rgbs[i][ch];
    return sum / std::max<int>(1, e.count);
  }

  uint64_t frame_epoch_ = 0;

  float vs_      = 0.0f;
  float inv_     = 0.0f;
  bool  enabled_ = false;

  std::size_t max_entries_ = std::numeric_limits<std::size_t>::max();  // 默认不限制

  std::unordered_map<Key, Entry, KeyHash> map_;
};

using VoxelColorMedian6 = VoxelColorMedianWindow<6>;
using VoxelColorMedian16 = VoxelColorMedianWindow<16>;
using VoxelColorMedian32 = VoxelColorMedianWindow<32>;
// Backward-compatible name for existing A/B call sites.
using VoxelColorMedian = VoxelColorMedian6;

}  // namespace colorizer
