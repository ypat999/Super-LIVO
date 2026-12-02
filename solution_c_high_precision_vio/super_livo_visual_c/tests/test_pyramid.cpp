// 金字塔与采样校验
#include <gtest/gtest.h>

#include "super_livo_visual_c/frontend/pyramid.hpp"

namespace sc = superlivo_c;

TEST(Pyramid, BuildLevels) {
  cv::Mat img = cv::Mat::zeros(128, 256, CV_8UC1);
  img.at<uint8_t>(64, 128) = 255;
  const auto pyr = sc::Pyramid::build(img, 4);
  ASSERT_EQ(pyr->levels, 4);
  EXPECT_EQ(pyr->cols(0), 256);
  EXPECT_EQ(pyr->rows(0), 128);
  EXPECT_EQ(pyr->cols(1), 128);
  EXPECT_EQ(pyr->rows(1), 64);
  EXPECT_EQ(pyr->cols(3), 32);
}

TEST(Pyramid, SampleCenter) {
  cv::Mat img(64, 64, CV_8UC1, cv::Scalar(100));
  img.at<uint8_t>(32, 32) = 200;
  const auto pyr = sc::Pyramid::build(img, 1);
  float val;
  ASSERT_TRUE(pyr->sample(0, 32.0f, 32.0f, val));
  EXPECT_NEAR(val, 200.0f, 1.0f);  // 整数坐标双线性采样应返回精确像素值
  // 出界
  EXPECT_FALSE(pyr->sample(0, 200.0f, 200.0f, val));
}

TEST(Pyramid, GradientDirection) {
  // x 方向线性斜坡：gx > 0
  cv::Mat img(32, 32, CV_8UC1);
  for (int y = 0; y < 32; ++y) {
    for (int x = 0; x < 32; ++x) {
      img.at<uint8_t>(y, x) = static_cast<uint8_t>(4 * x);
    }
  }
  const auto pyr = sc::Pyramid::build(img, 1);
  float val, gx, gy;
  ASSERT_TRUE(pyr->sample(0, 16.0f, 16.0f, val, &gx, &gy));
  EXPECT_GT(gx, 1.0);
  EXPECT_NEAR(gy, 0.0, 1e-3);
}
