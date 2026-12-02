#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace colorizer {

// ============================================================================
// RGB 采样与颜色质量维护（对应 gpt双方案设计.md §2.4）
// ----------------------------------------------------------------------------
// gpt 文档强调：把颜色写入累计地图时，应保留点的 RGB 观测质量，避免某一张
// 曝光不佳的图片覆盖此前较好的颜色。因此每个点带 quality，并按质量决定是否覆盖。
// ============================================================================

/// 带颜色的点。
struct ColoredPoint {
  Eigen::Vector3f xyz{Eigen::Vector3f::Zero()};
  Eigen::Vector3f rgb{Eigen::Vector3f::Zero()};  ///< 0~255 的 RGB
  float quality{0.0F};                           ///< 颜色观测质量（0~1）
  /// 本帧未着色且原因是"采样像素为高光/亮背景"（而非视场外、遮挡、位姿缺失）。
  /// 上层据此把点分流到独立的高光点云，便于后期手动选区合并。
  bool highlight{false};
};

/// RGB 采样与质量维护。
class RgbAssigner {
 public:
  struct Options {
    bool bilinear{true};          ///< true=双线性插值；false=最近邻
    bool keep_best_quality{true}; ///< true=仅当新质量更高才覆盖（保留最佳颜色）
    float min_quality{0.2F};      ///< 低于该质量的颜色观测直接丢弃

    /// 邻域均值取样：>0 时在 (2r+1)^2 窗口内取均值，用于抑制"投影落点偏几像素
    /// 就取到相邻表面颜色"造成的重尾色差。默认 0 = 只取插值后的单点，保持旧行为。
    int patch_radius{0};
    /// 邻域均值时，与中心色任一通道差超过该值的像素不参与（跨颜色边缘剔除）。
    float patch_color_tol{20.0F};

    /// 亮背景（过曝天空）过滤：min(R,G,B) > 该值的像素视为无效，不参与采样
    /// （双线性邻点剔除+权重归一、patch 均值跳过、结果兜底）。0=关闭。
    /// 用最小通道而非三通道同时超限：本相机 R 通道封顶 ~249，三通道判定永不触发。
    /// 225 实测可滤掉 ~82% 天空像素，白色立面误伤约 3%。
    int overexposed_min{225};

    /// 高光并入开关（默认开）：过曝像素不再拒绝着色，而是保留采样原色、按正常
    /// 观测（quality 照常）并入主点云；highlight 标志仍置位，供上层区分来源。
    /// false = 旧行为：assign 返回 false、quality=0，由上层分流到独立高光点云。
    bool highlight_merge{true};
  };

  explicit RgbAssigner(const Options& options);

  /// 从图像采样并写入点颜色。
  /// @param bgr     BGR 图像
  /// @param pixel   像素坐标
  /// @param quality 本次观测质量
  /// @param point   输出：写入 rgb 与 quality
  bool assign(const cv::Mat& bgr,
              const Eigen::Vector2d& pixel,
              float quality,
              ColoredPoint& point) const;

  /// 新观测是否应覆盖已有颜色（依据 keep_best_quality 与质量对比）。
  bool shouldOverride(float new_quality, float old_quality) const;

  const Options& options() const;

 private:
  Options options_;
};

}  // namespace colorizer