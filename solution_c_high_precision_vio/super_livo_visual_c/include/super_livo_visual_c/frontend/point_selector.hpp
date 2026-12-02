// ============================================================================
// 方案 C · 关键帧选点（DSO 风格栅格梯度选点）
// ----------------------------------------------------------------------------
// 在新 KF 的 level-0 rectified 灰度上，按栅格取最大梯度像素，附加最小梯度
// 阈值与总数预算；每点记录 9 点图案的 host 灰度（光度残差用）。
// ============================================================================
#pragma once

#include <vector>

#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

/// 选出的新点（尚未成为地标）。
struct SelectedPoint {
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};  // host KF level-0 像素
  float color[kPatternSize]{};                  // 9 点图案灰度
  float grad_norm{0.0f};                        // 选点依据
};

struct SelectorOptions {
  int cell_size{16};          // 栅格边长（px）
  float min_gradient{20.0f};  // 最小梯度范数
  int max_points{1200};       // 总预算
  int border_margin{6};       // 图像边缘不选点（rectify 残余畸变 + 图案半径）
};

class PointSelector {
 public:
  PointSelector() = default;
  explicit PointSelector(const SelectorOptions& opt) : opt_(opt) {}

  /// 从 KF 金字塔选点；输出按梯度范数降序。
  std::vector<SelectedPoint> select(const PyramidPtr& pyr) const;

 private:
  SelectorOptions opt_;
};

}  // namespace superlivo_c
