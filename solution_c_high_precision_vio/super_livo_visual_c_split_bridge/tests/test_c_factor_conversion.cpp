#include <gtest/gtest.h>

#include "super_livo_visual_c_split_bridge/c_factor_conversion.hpp"

namespace {

superlivo_c::FactorSnapshot makeSnapshot() {
  superlivo_c::FactorSnapshot s;
  s.stamp = 10.0;
  s.sequence = 7;
  s.tracking_valid = true;
  s.scale_valid = true;
  for (int i = 0; i < 6; ++i) {
    superlivo_c::ReprojectionObservation o;
    o.stamp = s.stamp;
    o.host_stamp = 9.5 + i * 0.05;
    o.uv = Eigen::Vector2d(300 + i, 240 + i);
    o.bearing = Eigen::Vector3d(0.1 * i, 0.02, 1.0).normalized();
    o.rho = 0.2;
    o.quality = -1.0;
    o.scale_valid = true;
    o.depth_valid = true;
    o.landmark_id = 100 + i;
    s.observations.push_back(o);
  }
  return s;
}

std::vector<std::pair<double, Eigen::Isometry3d>> makeHistory() {
  std::vector<std::pair<double, Eigen::Isometry3d>> history;
  for (int i = 0; i <= 20; ++i) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(i * 0.01, 0.2, 0.3);
    T.linear() = Eigen::AngleAxisd(0.001 * i, Eigen::Vector3d::UnitY()).toRotationMatrix();
    history.emplace_back(9.0 + i * 0.05, T);
  }
  return history;
}

}  // namespace

TEST(CFactorConversion, PreservesIdsTimestampsAndNeutralQuality) {
  auto snapshot = makeSnapshot();
  const auto history = makeHistory();
  Eigen::Isometry3d T_ic = Eigen::Isometry3d::Identity();
  T_ic.translation() = Eigen::Vector3d(0.06, 0.04, 0.07);
  Eigen::Isometry3d T_wi = history.back().second;
  fast_livo_split_msgs::msg::VisualFactor msg;
  ASSERT_TRUE(super_livo_c_split::makeHostRayFactor(
      snapshot, T_wi, T_ic, history, 640, 640, 320, 256, 0.2, 4, msg));
  EXPECT_EQ(msg.source, "c-host-rays");
  EXPECT_EQ(msg.body_frame, "imu");
  EXPECT_EQ(msg.sequence, 7u);
  ASSERT_EQ(msg.observations.size(), 6u);
  for (size_t i = 0; i < msg.observations.size(); ++i) {
    EXPECT_EQ(msg.observations[i].point_id, 100u + i);
    EXPECT_DOUBLE_EQ(msg.observations[i].host_stamp,
                     snapshot.observations[i].host_stamp);
    EXPECT_GT(msg.observations[i].weight, 0.99);
    EXPECT_TRUE(msg.observations[i].valid);
    EXPECT_TRUE(std::isfinite(msg.observations[i].point_w.x));
  }
}

TEST(CFactorConversion, RejectsZeroQualityAndInvalidScaleWithoutDeletingOthers) {
  auto snapshot = makeSnapshot();
  snapshot.observations[0].quality = 0.0;
  snapshot.observations[1].scale_valid = false;
  const auto history = makeHistory();
  fast_livo_split_msgs::msg::VisualFactor msg;
  ASSERT_TRUE(super_livo_c_split::makeHostRayFactor(
      snapshot, history.back().second, Eigen::Isometry3d::Identity(), history,
      640, 640, 320, 256, 0.2, 4, msg));
  ASSERT_EQ(msg.observations.size(), 4u);
  EXPECT_EQ(msg.observations[0].point_id, 102u);
}

TEST(CFactorConversion, NeverClampsOutsideHistory) {
  auto snapshot = makeSnapshot();
  snapshot.observations[0].host_stamp = 1.0;
  const auto history = makeHistory();
  fast_livo_split_msgs::msg::VisualFactor msg;
  EXPECT_FALSE(super_livo_c_split::makeHostRayFactor(
      snapshot, history.back().second, Eigen::Isometry3d::Identity(), history,
      640, 640, 320, 256, 0.2, 6, msg));
  EXPECT_TRUE(msg.observations.empty());
}

TEST(CFactorConversion, RequiresMetricScaleAndValidHistory) {
  auto snapshot = makeSnapshot();
  snapshot.scale_valid = false;
  const auto history = makeHistory();
  fast_livo_split_msgs::msg::VisualFactor msg;
  EXPECT_FALSE(super_livo_c_split::makeHostRayFactor(
      snapshot, history.back().second, Eigen::Isometry3d::Identity(), history,
      640, 640, 320, 256, 0.2, 1, msg));
}
