#include <gtest/gtest.h>

#include "super_livo_visual_c/bridge/lio_depth_history.hpp"

namespace {

TEST(LioScanDepthHistory, ProjectsNearestPointAndMissesEmptyRegion) {
  superlivo_c::LioScanDepthHistory history(10.0);
  // Camera = IMU here. Host camera at origin looks along +z.
  history.add(1.0, {Eigen::Vector3f(0.0f, 0.0f, 5.0f),
                    Eigen::Vector3f(0.02f, 0.0f, 5.0f),
                    Eigen::Vector3f(20.0f, 0.0f, 5.0f)});
  std::vector<float> depth;
  ASSERT_TRUE(history.buildHostDepthMap(
      1.0, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
      500.0, 500.0, 320.0, 256.0, 640, 512, 0.12, 0.4, 30.0, depth));
  const float d = superlivo_c::LioScanDepthHistory::lookup(
      depth, 640, 512, 320.0, 256.0, 1);
  EXPECT_NEAR(d, 5.0f, 1e-5f);
  const float missing = superlivo_c::LioScanDepthHistory::lookup(
      depth, 640, 512, 100.0, 100.0, 0);
  EXPECT_FALSE(std::isfinite(missing));
  const auto stats = history.stats();
  EXPECT_EQ(stats.scans, 1u);
  EXPECT_EQ(stats.points, 3u);
  EXPECT_EQ(stats.maps_built, 1u);
}

TEST(LioScanDepthHistory, RejectsStaleHostAndPrunesOldScans) {
  superlivo_c::LioScanDepthHistory history(1.0);
  history.add(1.0, {Eigen::Vector3f(0, 0, 5)});
  history.add(3.0, {Eigen::Vector3f(0, 0, 5)});
  std::vector<float> depth;
  EXPECT_FALSE(history.buildHostDepthMap(
      1.0, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
      500, 500, 320, 256, 640, 512, 0.12, 0.4, 30, depth));
  EXPECT_TRUE(history.buildHostDepthMap(
      3.0, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
      500, 500, 320, 256, 640, 512, 0.12, 0.4, 30, depth));
  EXPECT_EQ(history.stats().scans, 2u);
}

}  // namespace
