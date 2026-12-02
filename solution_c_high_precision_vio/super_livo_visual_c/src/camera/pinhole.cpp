#include "super_livo_visual_c/camera/pinhole.hpp"

#include <array>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace superlivo_c {

Pinhole::Pinhole(double fx, double fy, double cx, double cy, int width,
                 int height, const std::vector<double>& dist)
    : fx_(fx), fy_(fy), cx_(cx), cy_(cy), width_(width), height_(height) {
  buildMaps(dist);
}

void Pinhole::buildMaps(const std::vector<double>& dist) {
  // 注意：Eigen 矩阵是列主序，cv::Mat 按行主序解释外部数据，必须显式重排
  const Eigen::Matrix3d k = K();
  std::array<double, 9> k_row_major;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      k_row_major[static_cast<size_t>(r * 3 + c)] = k(r, c);
    }
  }
  cv::Mat cv_k(3, 3, CV_64F, k_row_major.data());
  // OpenCV 的 initUndistortRectifyMap 要求畸变系数至少 4 个，不足则补零
  std::vector<double> d_vec = dist;
  if (d_vec.size() < 4) {
    d_vec.resize(4, 0.0);
  }
  cv::Mat d(1, static_cast<int>(d_vec.size()), CV_64F, d_vec.data());
  cv::initUndistortRectifyMap(cv_k, d, cv::Mat(), cv_k,
                              cv::Size(width_, height_), CV_32FC1, map1_, map2_);
  maps_ready_ = true;
}

cv::Mat Pinhole::rectifyGray(const cv::Mat& src) const {
  cv::Mat gray;
  if (src.channels() == 1) {
    gray = src;
  } else {
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);
  }
  cv::Mat out;
  cv::remap(gray, out, map1_, map2_, cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
  return out;
}

}  // namespace superlivo_c
