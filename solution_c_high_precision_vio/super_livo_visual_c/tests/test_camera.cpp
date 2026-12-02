// 针孔模型往返校验
#include <gtest/gtest.h>

#include <cmath>

#include "super_livo_visual_c/camera/pinhole.hpp"

namespace sc = superlivo_c;

TEST(Pinhole, ProjectUnprojectRoundtrip) {
  const sc::Pinhole cam(646.78, 646.66, 313.46, 261.40, 640, 512,
                        std::vector<double>{-0.076160, 0.123001, -0.00113, 0.000251});
  for (int t = 0; t < 50; ++t) {
    const double u = 10.0 + 600.0 * (t % 17) / 17.0;
    const double v = 10.0 + 490.0 * (t % 13) / 13.0;
    const Eigen::Vector3d ray = cam.unproject(u, v);
    const Eigen::Vector3d p = ray * (3.0 / ray.z());  // z = 3 m
    const Eigen::Vector2d uv = cam.project(p);
    EXPECT_NEAR(uv.x(), u, 1e-9);
    EXPECT_NEAR(uv.y(), v, 1e-9);
  }
}

TEST(Pinhole, RectifyKeepsSize) {
  const sc::Pinhole cam(646.78, 646.66, 313.46, 261.40, 64, 64,
                        std::vector<double>{-0.076160, 0.123001});
  cv::Mat img = cv::Mat::zeros(64, 64, CV_8UC1);
  const cv::Mat out = cam.rectifyGray(img);
  EXPECT_EQ(out.cols, 64);
  EXPECT_EQ(out.rows, 64);
  EXPECT_EQ(out.type(), CV_8UC1);
}

TEST(Pinhole, ZeroDistortionIsIdentity) {
  const sc::Pinhole cam(100.0, 100.0, 32.0, 32.0, 64, 64, std::vector<double>{0.0});
  cv::Mat img(64, 64, CV_8UC1, cv::Scalar(0));
  img.at<uint8_t>(32, 32) = 255;
  const cv::Mat out = cam.rectifyGray(img);
  EXPECT_EQ(out.at<uint8_t>(32, 32), 255);
}
