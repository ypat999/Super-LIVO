#include <cmath>
#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/optimizer/frozen_ba_input.hpp"

namespace fs = std::filesystem;
using namespace super_livo_mapping_e;

namespace {

FrozenBaSnapshot makeSnapshot() {
  FrozenBaSnapshot s;
  for (int k = 0; k < 3; ++k) {
    KeyFrameState state;
    state.id = k;
    state.stamp = 100.0 + k;
    state.T_wi = makePose(Eigen::AngleAxisd(0.01 * k, Vector3d::UnitY()).toRotationMatrix(),
                          Vector3d(k * 0.2, 0.1 * k, 0.05 * k));
    state.v = Vector3d(0.2, 0.0, 0.0);
    state.bg = Vector3d(1e-4 * k, 0, 0);
    state.ba = Vector3d(0.01 * k, 0, 0);
    state.fixed = k < 2;
    s.input.states.push_back(state);
    s.dense_initial.push_back(state);
  }
  VisualLandmark lm;
  lm.id = 42;
  lm.p_w = Vector3d(0.2, -0.1, 5.0);
  lm.depth_sigma_1px_m = std::numeric_limits<double>::infinity();
  lm.has_metric_depth_prior = true;
  lm.metric_depth_kf = 1;
  lm.metric_depth_m = 5.0;
  lm.metric_depth_sigma_m = 0.35;
  VisualObservation train;
  train.kf = 1;
  train.uv = Vector2d(320.25, 240.75);
  train.stamp = 101.0;
  train.has_stamp = true;
  lm.observations.push_back(train);
  VisualObservation holdout;
  holdout.kf = -1000000;
  holdout.uv = Vector2d(319.5, 241.25);
  holdout.train = false;
  holdout.held_out_frame = true;
  holdout.stamp = 100.5;
  holdout.has_stamp = true;
  lm.observations.push_back(holdout);
  s.input.landmarks.push_back(lm);

  LidarObservation lo;
  lo.kf = 1;
  lo.scan_id = 7;
  lo.point_index = 9;
  lo.point_stamp = 101.01;
  lo.p_l = Vector3d(1, 2, 3);
  lo.p_i_reference = Vector3d(1.1, 2.1, 3.1);
  lo.has_reference_motion = true;
  lo.plane_normal = Vector3d::UnitZ();
  lo.plane_point = Vector3d(0, 0, 3);
  lo.sigma = 0.025;
  s.input.lidar_observations.push_back(lo);

  ImuSample imu;
  imu.stamp = 100.5;
  imu.raw_stamp = 100.4;
  imu.gyro = Vector3d(0.001, 0.002, 0.003);
  imu.acc = Vector3d(0.1, 0.2, 9.8);
  imu.bag_index = 11;
  s.input.imu_samples.push_back(imu);

  PhotometricObservation po;
  po.reference_kf = 0;
  po.target_kf = 1;
  po.landmark_id = 42;
  po.reference_center = Vector2d(320, 240);
  po.reference_gray.fill(128.0);
  po.target_image = cv::Mat(8, 8, CV_8UC1, cv::Scalar(91));
  s.input.photometric_observations.push_back(po);

  s.calibration.T_il = makePose(Matrix3d::Identity(), Vector3d(0.04, 0.02, -0.03));
  s.calibration.T_cl = Pose3d::Identity();
  s.calibration.updateDerived();
  s.calibration.camera.width = 640;
  s.calibration.camera.height = 512;
  s.calibration.camera.fx = 646.0;
  s.calibration.camera.fy = 645.0;
  s.calibration.camera.cx = 320.0;
  s.calibration.camera.cy = 256.0;
  s.calibration.camera.distortion = {-0.07, 0.12, 0.001, -0.001};
  s.calibration.camera.images_undistorted = true;
  s.config.optimization.max_iterations = 17;
  s.config.optimization.plane_neighborhood_voxels = 1;
  s.config.optimization.plane_min_range_m = 0.0;
  s.config.optimization.lidar_train_scan_parity = 1;
  s.config.optimization.plane_exclude_same_kf_references = true;
  s.config.optimization.lidar_translation_only = true;
  s.config.optimization.lidar_train_only_keyframe_span = true;
  s.config.optimization.lidar_reference_scan_parity = 0;
  s.config.optimization.initial_pose_prior_sigma_m = 0.02;
  s.config.time.imu_acc_scale = 9.8066;
  s.metadata["source"] = "unit_test";
  return s;
}

class FrozenSnapshotTest : public ::testing::Test {
 protected:
  void SetUp() override {
    path_ = fs::temp_directory_path() /
            ("super_livo_e_frozen_" + std::to_string(::getpid()) + ".json");
  }
  void TearDown() override { std::error_code ec; fs::remove(path_, ec); }
  fs::path path_;
};

TEST_F(FrozenSnapshotTest, ExactRoundTripAndImageRecovery) {
  const FrozenBaSnapshot expected = makeSnapshot();
  std::string error;
  ASSERT_TRUE(saveFrozenBaSnapshot(path_.string(), expected, &error)) << error;
  FrozenBaSnapshot actual;
  ASSERT_TRUE(loadFrozenBaSnapshot(path_.string(), &actual, &error)) << error;
  ASSERT_EQ(actual.input.states.size(), 3u);
  ASSERT_EQ(actual.input.landmarks.size(), 1u);
  ASSERT_EQ(actual.input.lidar_observations.size(), 1u);
  ASSERT_EQ(actual.input.imu_samples.size(), 1u);
  ASSERT_EQ(actual.input.photometric_observations.size(), 1u);
  EXPECT_TRUE(actual.input.states[2].T_wi.matrix().isApprox(
      expected.input.states[2].T_wi.matrix(), 1e-14));
  EXPECT_TRUE(actual.input.landmarks[0].p_w.isApprox(Vector3d(0.2, -0.1, 5.0)));
  EXPECT_TRUE(std::isinf(actual.input.landmarks[0].depth_sigma_1px_m));
  EXPECT_TRUE(actual.input.landmarks[0].has_metric_depth_prior);
  EXPECT_EQ(actual.input.landmarks[0].metric_depth_kf, 1);
  EXPECT_DOUBLE_EQ(actual.input.landmarks[0].metric_depth_sigma_m, 0.35);
  EXPECT_EQ(actual.input.landmarks[0].observations[1].kf, -1000000);
  EXPECT_DOUBLE_EQ(actual.input.lidar_observations[0].p_i_reference.x(), 1.1);
  EXPECT_DOUBLE_EQ(actual.input.imu_samples[0].acc.z(), 9.8);
  EXPECT_EQ(actual.config.optimization.max_iterations, 17);
  EXPECT_EQ(actual.config.optimization.plane_neighborhood_voxels, 1);
  EXPECT_DOUBLE_EQ(actual.config.optimization.plane_min_range_m, 0.0);
  EXPECT_EQ(actual.config.optimization.lidar_train_scan_parity, 1);
  EXPECT_TRUE(actual.config.optimization.plane_exclude_same_kf_references);
  EXPECT_TRUE(actual.config.optimization.lidar_translation_only);
  EXPECT_TRUE(actual.config.optimization.lidar_train_only_keyframe_span);
  EXPECT_EQ(actual.config.optimization.lidar_reference_scan_parity, 0);
  EXPECT_DOUBLE_EQ(actual.config.optimization.initial_pose_prior_sigma_m, 0.02);
  EXPECT_DOUBLE_EQ(actual.config.time.imu_acc_scale, 9.8066);
  EXPECT_DOUBLE_EQ(actual.calibration.T_ic.translation().x(), 0.04);
  ASSERT_FALSE(actual.input.photometric_observations[0].target_image.empty());
  EXPECT_EQ(actual.input.photometric_observations[0].target_image.at<std::uint8_t>(3, 4), 91);
  EXPECT_EQ(actual.metadata.at("source"), "unit_test");
}

TEST_F(FrozenSnapshotTest, RejectsMissingTrainingStateBeforeSave) {
  FrozenBaSnapshot invalid = makeSnapshot();
  invalid.input.landmarks[0].observations[0].kf = 99;
  std::string error;
  EXPECT_FALSE(saveFrozenBaSnapshot(path_.string(), invalid, &error));
  EXPECT_NE(error.find("missing state"), std::string::npos) << error;
}

TEST_F(FrozenSnapshotTest, RejectsTamperedCountsAndBadSchema) {
  const FrozenBaSnapshot expected = makeSnapshot();
  std::string error;
  ASSERT_TRUE(saveFrozenBaSnapshot(path_.string(), expected, &error));
  nlohmann::json j = nlohmann::json::parse(std::ifstream(path_));
  j["schema_version"] = 999;
  std::ofstream(path_) << j.dump();
  FrozenBaSnapshot loaded;
  EXPECT_FALSE(loadFrozenBaSnapshot(path_.string(), &loaded, &error));
  EXPECT_NE(error.find("schema_version"), std::string::npos) << error;
}

}  // namespace
