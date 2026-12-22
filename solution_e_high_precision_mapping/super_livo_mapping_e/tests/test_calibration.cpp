#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>

#include "super_livo_mapping_e/calibration/calibration_refiner.hpp"
#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/se3.hpp"

using namespace super_livo_mapping_e;

TEST(Calibration, DefaultsFreezeAllCalibrationAndOutputVoxels) {
  MappingConfig c;
  EXPECT_DOUBLE_EQ(c.optimization.lidar_sigma_scale, 1.0);
  EXPECT_DOUBLE_EQ(c.time.imu_acc_scale, 1.0);
  EXPECT_FALSE(c.optimization.fix_keyframe_poses);
  EXPECT_FALSE(c.optimization.refine_camera_imu_extrinsic);
  EXPECT_FALSE(c.optimization.refine_lidar_imu_extrinsic);
  EXPECT_FALSE(c.optimization.refine_image_time);
  EXPECT_FALSE(c.optimization.refine_lidar_time);
  EXPECT_DOUBLE_EQ(c.reconstruction.rgb_voxel_size, 0.0);
  EXPECT_FALSE(c.reconstruction.spatial_dedup);
}

TEST(Calibration, LoadsNestedFl2ExtrinsicAndFirstCameraGroup) {
  const std::string calib = "/home/ywj/slam_data/livo_bag/Bright_Screen_Wall/calibration.yaml";
  const std::string extrinsic = "/home/ywj/git/Super-LIVO/config/bright_fl2.yaml";
  MappingConfig c;
  c.calibration_yaml = calib;
  c.extrinsic_yaml = extrinsic;
  Calibration cal;
  try {
    cal = loadCalibration(c);
  } catch (const std::exception& e) {
    GTEST_SKIP() << "Local Bright calibration unavailable: " << e.what();
  }
  EXPECT_TRUE(cal.camera.valid());
  EXPECT_NEAR(cal.camera.fx, 1293.56944, 1e-3);
  EXPECT_NEAR(cal.T_il.translation().x(), 0.04165, 1e-9);
  EXPECT_NEAR(cal.T_il.translation().y(), 0.02326, 1e-9);
  EXPECT_NEAR(cal.T_il.translation().z(), -0.0284, 1e-9);
  EXPECT_FALSE(cal.T_il.translation().isZero(1e-6));
  // Independent composition check from the published Rcl/Pcl and T_il.
  const Matrix3d Rcl = cal.T_cl.linear();
  const Vector3d Pcl = cal.T_cl.translation();
  const Vector3d p_l(0.3, -0.2, 2.0);
  const Vector3d p_c_from_cl = Rcl * p_l + Pcl;
  const Vector3d p_c_from_ic = cal.T_ic.inverse() * (cal.T_il * p_l);
  EXPECT_LT((p_c_from_cl - p_c_from_ic).norm(), 1e-5);
}

TEST(Calibration, CameraUndistortYamlNodeIsActuallyRead) {
  const std::string path = "/tmp/e_camera_config_test.yaml";
  {
    std::ofstream out(path);
    out << "mapping_e:\n  camera:\n    undistort_images: false\n";
  }
  const MappingConfig c = loadConfig(path);
  std::remove(path.c_str());
  EXPECT_FALSE(c.undistort_images);
}

TEST(Calibration, PlaneAssociationNeighborhoodAndRangeYamlAreRead) {
  const std::string path = "/tmp/e_plane_neighborhood_config_test.yaml";
  {
    std::ofstream out(path);
    out << "mapping_e:\n  optimization:\n"
           "    plane_neighborhood_voxels: 2\n"
           "    plane_min_range_m: 0\n"
           "    plane_exclude_same_kf_references: true\n"
           "    lidar_translation_only: true\n"
           "    lidar_train_only_keyframe_span: true\n"
           "    lidar_reference_scan_parity: 1\n"
           "    initial_pose_prior_sigma_m: 0.02\n";
  }
  const MappingConfig c = loadConfig(path);
  std::remove(path.c_str());
  EXPECT_EQ(c.optimization.plane_neighborhood_voxels, 2);
  EXPECT_DOUBLE_EQ(c.optimization.plane_min_range_m, 0.0);
  EXPECT_TRUE(c.optimization.plane_exclude_same_kf_references);
  EXPECT_TRUE(c.optimization.lidar_translation_only);
  EXPECT_TRUE(c.optimization.lidar_train_only_keyframe_span);
  EXPECT_EQ(c.optimization.lidar_reference_scan_parity, 1);
  EXPECT_DOUBLE_EQ(c.optimization.initial_pose_prior_sigma_m, 0.02);
  EXPECT_EQ(c.optimization.plane_neighbors, 20);
  EXPECT_EQ(c.reconstruction.rgb_voxel_size, 0.0);
}

TEST(Calibration, LandmarkDepthGateYamlNodeIsActuallyRead) {
  const std::string path = "/tmp/e_landmark_gate_config_test.yaml";
  {
    std::ofstream out(path);
    out << "mapping_e:\n  optimization:\n    max_landmark_depth_sigma_m: 0.25\n";
  }
  const MappingConfig c = loadConfig(path);
  std::remove(path.c_str());
  EXPECT_DOUBLE_EQ(c.optimization.max_landmark_depth_sigma_m, 0.25);
}

TEST(Calibration, FixedKeyframePosesYamlNodeIsActuallyRead) {
  const std::string path = "/tmp/e_fixed_keyframes_config_test.yaml";
  {
    std::ofstream out(path);
    out << "mapping_e:\n  optimization:\n    fix_keyframe_poses: true\n"
           "    lidar_sigma_m: 0.02\n    lidar_sigma_scale: 5.0\n";
  }
  const MappingConfig c = loadConfig(path);
  std::remove(path.c_str());
  EXPECT_TRUE(c.optimization.fix_keyframe_poses);
  EXPECT_DOUBLE_EQ(c.optimization.lidar_sigma_m, 0.02);
  EXPECT_DOUBLE_EQ(c.optimization.lidar_sigma_scale, 5.0);
}

TEST(Calibration, ImuAccelerationScaleYamlNodeIsActuallyRead) {
  const std::string path = "/tmp/e_imu_acc_scale_config_test.yaml";
  {
    std::ofstream out(path);
    out << "mapping_e:\n  time:\n    imu_acc_scale: 9.8066\n";
  }
  const MappingConfig c = loadConfig(path);
  std::remove(path.c_str());
  EXPECT_DOUBLE_EQ(c.time.imu_acc_scale, 9.8066);
}

TEST(Calibration, ReconstructionTimeWindowYamlNodeIsActuallyRead) {
  const std::string path = "/tmp/e_color_window_config_test.yaml";
  {
    std::ofstream out(path);
    out << "mapping_e:\n  reconstruction:\n"
           "    max_range_m: 42.0\n"
           "    color_candidate_time_window_s: 1.5\n";
  }
  const MappingConfig c = loadConfig(path);
  std::remove(path.c_str());
  EXPECT_DOUBLE_EQ(c.reconstruction.max_range_m, 42.0);
  EXPECT_DOUBLE_EQ(c.reconstruction.color_candidate_time_window_s, 1.5);
  EXPECT_DOUBLE_EQ(c.reconstruction.rgb_voxel_size, 0.0);
  EXPECT_FALSE(c.reconstruction.spatial_dedup);
}

TEST(Calibration, UndistortionIsSingleOptionalImageRemap) {
  Calibration cal;
  cal.camera.width = 320;
  cal.camera.height = 240;
  cal.camera.fx = 200.0;
  cal.camera.fy = 200.0;
  cal.camera.cx = 160.0;
  cal.camera.cy = 120.0;
  cal.camera.distortion = {-0.1, 0.02, 0.0005, -0.0003};
  CameraFrame frame;
  frame.image = cv::Mat(240, 320, CV_8UC3);
  for (int v = 0; v < frame.image.rows; ++v) {
    for (int u = 0; u < frame.image.cols; ++u) {
      frame.image.at<cv::Vec3b>(v, u) = cv::Vec3b(
          static_cast<std::uint8_t>(u % 256), static_cast<std::uint8_t>(v % 256),
          static_cast<std::uint8_t>((u + v) % 256));
    }
  }
  std::vector<CameraFrame> frames{frame};

  EXPECT_EQ(undistortDatasetImages(&frames, &cal, false), 0u);
  EXPECT_FALSE(cal.camera.images_undistorted);
  cv::Mat diff;
  cv::absdiff(frames[0].image, frame.image, diff);
  EXPECT_EQ(cv::countNonZero(diff.reshape(1)), 0);

  frame.image = frames[0].image.clone();
  EXPECT_EQ(undistortDatasetImages(&frames, &cal, true), 1u);
  EXPECT_TRUE(cal.camera.images_undistorted);
  EXPECT_EQ(frames[0].image.size(), frame.image.size());
  EXPECT_EQ(frames[0].image.type(), frame.image.type());
  cv::absdiff(frames[0].image, frame.image, diff);
  EXPECT_GT(cv::countNonZero(diff.reshape(1)), 0);
}

TEST(CalibrationRefiner, FixedModeDoesNotAttemptOrWriteParameters) {
  MappingConfig config;
  Calibration cal;
  BaInput input;
  auto report = refineCalibration(config, cal, input);
  EXPECT_FALSE(report.attempted);
  EXPECT_FALSE(report.allowed);
  EXPECT_FALSE(report.adopted_for_future_reconstruction);
}

TEST(CalibrationRefiner, RecoversCameraExtrinsicFromDiversePoses) {
  MappingConfig config;
  config.optimization.refine_camera_imu_extrinsic = true;
  config.optimization.max_iterations = 60;
  Calibration truth;
  truth.camera.width = 640; truth.camera.height = 480;
  truth.camera.fx = 500; truth.camera.fy = 505;
  truth.camera.cx = 320; truth.camera.cy = 240;
  truth.T_ic = makePose(expSO3(Vector3d(0.08, -0.05, 0.03)),
                        Vector3d(0.04, -0.025, 0.07));
  Calibration initial = truth;
  initial.T_ic = makePose(expSO3(Vector3d(0.02, 0.015, -0.01)),
                          Vector3d(0.015, 0.01, -0.02));
  BaInput input;
  for (int k = 0; k < 5; ++k) {
    KeyFrameState state;
    state.id = k;
    state.T_wi = makePose(expSO3(Vector3d(0.08 * k, -0.04 * k, 0.03 * k)),
                          Vector3d(0.25 * k, 0.12 * std::sin(k), 0.05 * k));
    input.states.push_back(state);
  }
  int id = 0;
  for (int row = 0; row < 5; ++row) {
    for (int col = 0; col < 6; ++col) {
      VisualLandmark lm;
      lm.id = ++id;
      lm.p_w = Vector3d(-2.0 + col * 0.8, -1.4 + row * 0.7, 4.0 + 0.2 * row);
      for (int k = 0; k < 5; ++k) {
        const Vector3d p_c = (input.states[k].T_wi * truth.T_ic).inverse() * lm.p_w;
        bool valid = false;
        const Vector2d uv = truth.camera.project(p_c, &valid);
        if (!valid) continue;
        VisualObservation obs;
        obs.kf = k; obs.uv = uv; obs.train = true;
        lm.observations.push_back(obs);
      }
      if (!lm.observations.empty()) input.landmarks.push_back(lm);
    }
  }
  auto report = refineCalibration(config, initial, input);
  EXPECT_TRUE(report.attempted);
  EXPECT_GT(report.training_residuals, 30);
  EXPECT_TRUE(report.numerical_solve_ok) << report.reason;
  EXPECT_LT((report.T_ic_final.translation() - truth.T_ic.translation()).norm(), 0.01);
  EXPECT_LT(logSO3(report.T_ic_final.linear() * truth.T_ic.linear().transpose()).norm(), 0.01);
  EXPECT_FALSE(report.adopted_for_future_reconstruction);
}
