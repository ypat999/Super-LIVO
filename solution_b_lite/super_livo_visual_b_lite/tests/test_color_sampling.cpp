#include "super_livo_b_lite/color_sampling.hpp"

#include <cstdlib>
#include <iostream>

namespace {

void require(bool condition, const char* expression, int line) {
  if (condition) return;
  std::cerr << "CHECK failed at line " << line << ": " << expression << '\n';
  std::exit(1);
}

}  // namespace

#define CHECK(expression) require((expression), #expression, __LINE__)

using superlivo_b_lite::Rgb8;
using superlivo_b_lite::ScanDepthBuffer;
using superlivo_b_lite::sampleRgb8;

namespace {

void testBilinearWeightsAndRgbOrder() {
  cv::Mat image(2, 2, CV_8UC3);
  image.at<cv::Vec3b>(0, 0) = cv::Vec3b(10, 20, 30);
  image.at<cv::Vec3b>(0, 1) = cv::Vec3b(20, 30, 40);
  image.at<cv::Vec3b>(1, 0) = cv::Vec3b(30, 40, 50);
  image.at<cv::Vec3b>(1, 1) = cv::Vec3b(40, 50, 60);
  Rgb8 color;
  CHECK(sampleRgb8(image, {0.5, 0.5}, true, color));
  CHECK(color.r == 25 && color.g == 35 && color.b == 45);
  CHECK(sampleRgb8(image, {0.0, 0.0}, true, color));
  CHECK((color.r == 10 && color.g == 20 && color.b == 30));
  CHECK(sampleRgb8(image, {1.0, 1.0}, true, color));
  CHECK((color.r == 40 && color.g == 50 && color.b == 60));
  image.setTo(cv::Scalar(255, 255, 255));
  CHECK(sampleRgb8(image, {0.3, 0.7}, true, color));
  CHECK((color.r == 255 && color.g == 255 && color.b == 255));
}

void testNearestNeighborAndBoundary() {
  cv::Mat image(2, 2, CV_8UC3);
  image.setTo(cv::Scalar(1, 2, 3));
  image.at<cv::Vec3b>(0, 0) = cv::Vec3b(9, 8, 7);
  Rgb8 color;
  CHECK(sampleRgb8(image, {0.1, 0.1}, false, color));
  CHECK((color.r == 9 && color.g == 8 && color.b == 7));
  // Continuous uv at the last pixel remains valid in bilinear mode.
  CHECK(sampleRgb8(image, {1.0, 1.0}, true, color));
  CHECK((color.r == 1 && color.g == 2 && color.b == 3));
  CHECK(!sampleRgb8(image, {2.0, 1.0}, true, color));
}

void testOcclusionAndDepthEdge() {
  ScanDepthBuffer buffer;
  buffer.begin(5, 5);
  for (int v = 1; v <= 3; ++v) {
    for (int u = 1; u <= 3; ++u) buffer.insert({u, v}, 2.0);
  }
  buffer.insert({2, 2}, 1.0);
  CHECK(buffer.isVisible({2, 2}, 1.0, 0.1));
  CHECK(!buffer.isVisible({2, 2}, 2.0, 0.1));
  CHECK(buffer.isVisible({3, 3}, 2.1, 0.1));
  CHECK(!buffer.isVisible({3, 3}, 2.3, 0.1));

  ScanDepthBuffer edge;
  edge.begin(5, 5);
  for (int v = 1; v <= 3; ++v) {
    for (int u = 1; u <= 3; ++u) edge.insert({u, v}, u == 1 ? 1.0 : 4.0);
  }
  CHECK(edge.isDepthEdge({2, 2}, 0.5));
  CHECK(!edge.isDepthEdge({2, 2}, 4.0));

  ScanDepthBuffer flat;
  flat.begin(5, 5);
  for (int v = 1; v <= 3; ++v) {
    for (int u = 1; u <= 3; ++u) flat.insert({u, v}, 2.0);
  }
  CHECK(!flat.isDepthEdge({2, 2}, 0.5));

  ScanDepthBuffer empty;
  empty.begin(5, 5);
  CHECK(empty.isVisible({2, 2}, 100.0, 0.1));
  CHECK(!empty.isDepthEdge({2, 2}, 0.5));
}

}  // namespace

int main() {
  testBilinearWeightsAndRgbOrder();
  testNearestNeighborAndBoundary();
  testOcclusionAndDepthEdge();
  std::cout << "color_sampling tests passed\n";
  return 0;
}
