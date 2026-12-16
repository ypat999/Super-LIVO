#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace superlivo_b_lite {

struct Rgb8 {
  std::uint8_t r{0};
  std::uint8_t g{0};
  std::uint8_t b{0};
};

// RGB8 sampling only.  The caller supplies undistorted RGB with the same
// pinhole geometry used by projectWorldPoint().
inline bool sampleRgb8(const cv::Mat& image, const Eigen::Vector2d& uv,
                       bool bilinear, Rgb8& out) {
  if (image.empty() || image.type() != CV_8UC3 || !uv.allFinite()) return false;
  const int width = image.cols;
  const int height = image.rows;
  if (width <= 0 || height <= 0) return false;

  if (!bilinear) {
    // Keep the original B-Lite nearest-neighbor boundary behavior exactly:
    // lround can reach width/height for uv just inside the image.
    const int u = static_cast<int>(std::lround(uv.x()));
    const int v = static_cast<int>(std::lround(uv.y()));
    if (u < 0 || v < 0 || u >= width || v >= height) return false;
    const cv::Vec3b& px = image.at<cv::Vec3b>(v, u);
    out = Rgb8{px[0], px[1], px[2]};
    return true;
  }

  if (uv.x() < 0.0 || uv.y() < 0.0 || uv.x() >= width || uv.y() >= height) {
    return false;
  }
  const int x0 = static_cast<int>(std::floor(uv.x()));
  const int y0 = static_cast<int>(std::floor(uv.y()));
  const int x1 = std::min(x0 + 1, width - 1);
  const int y1 = std::min(y0 + 1, height - 1);
  const double ax = uv.x() - x0;
  const double ay = uv.y() - y0;
  const double w00 = (1.0 - ax) * (1.0 - ay);
  const double w10 = ax * (1.0 - ay);
  const double w01 = (1.0 - ax) * ay;
  const double w11 = ax * ay;
  double rgb[3] = {0.0, 0.0, 0.0};
  const int xs[4] = {x0, x1, x0, x1};
  const int ys[4] = {y0, y0, y1, y1};
  const double weights[4] = {w00, w10, w01, w11};
  for (int i = 0; i < 4; ++i) {
    const cv::Vec3b& px = image.at<cv::Vec3b>(ys[i], xs[i]);
    for (int c = 0; c < 3; ++c) rgb[c] += weights[i] * px[c];
  }
  for (double& value : rgb) {
    if (!std::isfinite(value)) return false;
    // Four positive weights sum to one; allow tiny floating-point overshoot
    // on saturated pixels instead of rejecting them.
    value = std::clamp(value, 0.0, 255.0);
  }
  out.r = static_cast<std::uint8_t>(std::lround(rgb[0]));
  out.g = static_cast<std::uint8_t>(std::lround(rgb[1]));
  out.b = static_cast<std::uint8_t>(std::lround(rgb[2]));
  return true;
}

// Per-scan nearest-depth buffer.  It is intentionally local to one scan:
// no historical geometry or cross-frame color decision is introduced.
class ScanDepthBuffer {
 public:
  ScanDepthBuffer() = default;

  void begin(int width, int height) {
    width_ = width;
    height_ = height;
    if (width <= 0 || height <= 0) {
      depth_.release();
      return;
    }
    depth_ = cv::Mat(height, width, CV_32F,
                     cv::Scalar(std::numeric_limits<float>::infinity()));
  }

  bool valid() const { return !depth_.empty(); }

  void insert(const Eigen::Vector2d& uv, double depth) {
    if (!valid() || !std::isfinite(depth) || depth <= 0.0) return;
    const int u = static_cast<int>(std::lround(uv.x()));
    const int v = static_cast<int>(std::lround(uv.y()));
    if (u < 0 || v < 0 || u >= width_ || v >= height_) return;
    float& slot = depth_.at<float>(v, u);
    if (static_cast<float>(depth) < slot) slot = static_cast<float>(depth);
  }

  bool isVisible(const Eigen::Vector2d& uv, double depth,
                 double relative_tolerance) const {
    if (!valid() || !std::isfinite(depth) || depth <= 0.0) return true;
    const int u = static_cast<int>(std::lround(uv.x()));
    const int v = static_cast<int>(std::lround(uv.y()));
    if (u < 0 || v < 0 || u >= width_ || v >= height_) return false;
    const float nearest = depth_.at<float>(v, u);
    if (!std::isfinite(nearest) || nearest <= 0.0F) return true;
    return depth <= static_cast<double>(nearest) * (1.0 + relative_tolerance);
  }

  bool isDepthEdge(const Eigen::Vector2d& uv, double threshold_m) const {
    if (!valid() || !std::isfinite(threshold_m) || threshold_m <= 0.0) {
      return false;
    }
    const int u = static_cast<int>(std::lround(uv.x()));
    const int v = static_cast<int>(std::lround(uv.y()));
    if (u < 0 || v < 0 || u >= width_ || v >= height_) return false;
    float minimum = std::numeric_limits<float>::infinity();
    float maximum = 0.0F;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int x = u + dx;
        const int y = v + dy;
        if (x < 0 || y < 0 || x >= width_ || y >= height_) continue;
        const float depth = depth_.at<float>(y, x);
        if (!std::isfinite(depth) || depth <= 0.0F) continue;
        minimum = std::min(minimum, depth);
        maximum = std::max(maximum, depth);
      }
    }
    return std::isfinite(minimum) && maximum > minimum &&
           static_cast<double>(maximum - minimum) > threshold_m;
  }

 private:
  cv::Mat depth_;
  int width_{0};
  int height_{0};
};

}  // namespace superlivo_b_lite
