#include "super_livo_visual_c/frontend/pyramid.hpp"

#include <opencv2/imgproc.hpp>

namespace superlivo_c {

Pyramid::Ptr Pyramid::build(const cv::Mat& gray8, int levels) {
  auto p = std::make_shared<Pyramid>();
  p->levels = std::max(1, levels);
  p->gray.resize(p->levels);
  p->gx.resize(p->levels);
  p->gy.resize(p->levels);
  cv::Mat f;
  gray8.convertTo(f, CV_32F);
  p->gray[0] = f;
  cv::Scharr(f, p->gx[0], CV_32F, 1, 0, 1.0 / 32.0);  // Scharr 归一化回梯度量纲
  cv::Scharr(f, p->gy[0], CV_32F, 0, 1, 1.0 / 32.0);
  for (int l = 1; l < p->levels; ++l) {
    cv::pyrDown(p->gray[l - 1], p->gray[l]);
    cv::Scharr(p->gray[l], p->gx[l], CV_32F, 1, 0, 1.0 / 32.0);
    cv::Scharr(p->gray[l], p->gy[l], CV_32F, 0, 1, 1.0 / 32.0);
  }
  return p;
}

bool Pyramid::sample(int lvl, float x, float y, float& val, float* grad_x,
                     float* grad_y, int margin) const {
  const cv::Mat& img = gray[lvl];
  const int ix = static_cast<int>(std::floor(x));
  const int iy = static_cast<int>(std::floor(y));
  if (ix < 0 || iy < 0 || ix + 1 >= img.cols || iy + 1 >= img.rows) {
    return false;
  }
  if (margin > 0 &&
      (x < margin || y < margin || x > img.cols - 1 - margin || y > img.rows - 1 - margin)) {
    return false;
  }
  const float fx = x - static_cast<float>(ix);
  const float fy = y - static_cast<float>(iy);
  const float* row0 = img.ptr<float>(iy);
  const float* row1 = img.ptr<float>(iy + 1);
  const float v00 = row0[ix];
  const float v10 = row0[ix + 1];
  const float v01 = row1[ix];
  const float v11 = row1[ix + 1];
  val = (1 - fx) * (1 - fy) * v00 + fx * (1 - fy) * v10 +
        (1 - fx) * fy * v01 + fx * fy * v11;
  if (grad_x != nullptr) {
    // 返回双线性插值面元的精确导数（由 4 角点值即时计算），保证与残差
    // 定义一致：数值差分 I(x±ε) 与该梯度精确吻合。预计算的 Scharr 场
    // 仅用于点选择打分（平滑梯度更适合角点/边缘评分）。
    *grad_x = (1 - fy) * (v10 - v00) + fy * (v11 - v01);
    *grad_y = (1 - fx) * (v01 - v00) + fx * (v11 - v10);
  }
  return true;
}

bool Pyramid::sampleDouble(int lvl, double x, double y, double& val,
                           double* grad_x, double* grad_y, int margin) const {
  const cv::Mat& img = gray[lvl];
  const int ix = static_cast<int>(std::floor(x));
  const int iy = static_cast<int>(std::floor(y));
  if (ix < 0 || iy < 0 || ix + 1 >= img.cols || iy + 1 >= img.rows) {
    return false;
  }
  if (margin > 0 &&
      (x < margin || y < margin || x > img.cols - 1 - margin || y > img.rows - 1 - margin)) {
    return false;
  }
  const double fx = x - static_cast<double>(ix);
  const double fy = y - static_cast<double>(iy);
  // 角点值取自 CV_32F 存储（uint8 转换而来，float 可精确表示），读出后
  // 以 double 做插值，除位置本身外无任何舍入。
  const float* row0 = img.ptr<float>(iy);
  const float* row1 = img.ptr<float>(iy + 1);
  const double v00 = row0[ix];
  const double v10 = row0[ix + 1];
  const double v01 = row1[ix];
  const double v11 = row1[ix + 1];
  val = (1 - fx) * (1 - fy) * v00 + fx * (1 - fy) * v10 +
        (1 - fx) * fy * v01 + fx * fy * v11;
  if (grad_x != nullptr) {
    *grad_x = (1 - fy) * (v10 - v00) + fy * (v11 - v01);
    *grad_y = (1 - fx) * (v01 - v00) + fx * (v11 - v10);
  }
  return true;
}

}  // namespace superlivo_c
