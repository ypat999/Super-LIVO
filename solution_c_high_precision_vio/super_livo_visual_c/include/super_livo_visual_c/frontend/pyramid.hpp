// ============================================================================
// 方案 C · 灰度金字塔 + 梯度 + 双线性采样
// ----------------------------------------------------------------------------
// 每张入窗图像常驻一份（滑窗 KF 共享 FramePyramid）。float 精度：
// 直接法亚像素采样需要插值梯度，CV_32F 是必然选择。
// ============================================================================
#pragma once

#include <memory>
#include <vector>

#include <opencv2/core.hpp>

namespace superlivo_c {

struct Pyramid {
  int levels{0};
  // 每层：灰度（CV_32F）与 Scharr 梯度（CV_32F）
  std::vector<cv::Mat> gray;
  std::vector<cv::Mat> gx;
  std::vector<cv::Mat> gy;

  using Ptr = std::shared_ptr<Pyramid>;

  /// 从 CV_8UC1 灰度图构建（levels 至少 1）。
  static Ptr build(const cv::Mat& gray8, int levels);

  inline int rows(int lvl) const { return gray[lvl].rows; }
  inline int cols(int lvl) const { return gray[lvl].cols; }

  /// 双线性采样灰度 + 梯度。梯度为双线性面元的精确导数（4 角点差分即时
  /// 计算，与残差定义一致）；预计算的 Scharr 场仅供点选择打分。
  /// margin：距图像边界的最小距离（像素）。采样失败（出界）返回 false。
  bool sample(int lvl, float x, float y, float& val, float* grad_x = nullptr,
              float* grad_y = nullptr, int margin = 1) const;

  /// 双精度采样：位置与插值算术均为 double（角点 float 值精确无舍入），
  /// 供后端光度 BA 使用，保证解析雅可比与残差在 double 精度下一致。
  bool sampleDouble(int lvl, double x, double y, double& val,
                    double* grad_x = nullptr, double* grad_y = nullptr,
                    int margin = 1) const;
};

using PyramidPtr = Pyramid::Ptr;

}  // namespace superlivo_c
