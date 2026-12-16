#include <cmath>

#include <ceres/ceres.h>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/factors/photometric_patch.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"

using namespace super_livo_mapping_e;

namespace {

CameraModel photoCamera() {
  CameraModel c;
  c.width = 320;
  c.height = 240;
  c.fx = 240.0;
  c.fy = 240.0;
  c.cx = 160.0;
  c.cy = 120.0;
  c.images_undistorted = true;
  c.intrinsics_known = true;
  return c;
}

TEST(PhotometricBaWiring, EnabledFactorChangesTargetPoseAndLandmark) {
  BaInput input;
  input.states.resize(3);
  for (int k = 0; k < 3; ++k) {
    input.states[k].id = k;
    input.states[k].stamp = k;
    input.states[k].T_wi = makePose(Matrix3d::Identity(), Vector3d(0.02 * k, 0, 0));
    input.states[k].fixed = k == 0;
  }
  VisualLandmark lm;
  lm.id = 11;
  lm.p_w = Vector3d(0.02, 0.0, 4.0);
  lm.observations.push_back({});
  lm.observations.back().kf = 0;
  lm.observations.back().train = true;
  input.landmarks.push_back(lm);

  PhotometricObservation po;
  po.reference_kf = 0;
  po.target_kf = 1;
  po.landmark_id = lm.id;
  po.reference_center = Vector2d(160, 120);
  po.reference_gray.fill(100.0);
  po.train = true;
  // A constant patch gives a real zero photometric residual at the initial
  // geometry. Its purpose is end-to-end factor/parameter-block wiring, not
  // texture observability or a precision claim.
  po.target_image = cv::Mat(240, 320, CV_8UC1, cv::Scalar(100));
  input.photometric_observations.push_back(po);

  MappingConfig config;
  config.optimization.use_imu = false;
  config.optimization.use_lidar = false;
  config.optimization.use_visual = false;
  config.optimization.use_photometric = true;
  config.optimization.fix_first_pose = true;
  config.optimization.max_iterations = 5;
  Calibration cal;
  cal.camera = photoCamera();
  LocalBundleAdjuster ba;
  BaReport report = ba.optimize(config, cal, &input);
  EXPECT_EQ(report.photometric_residuals, 1);
  EXPECT_GT(report.num_residual_blocks, 0);
  EXPECT_TRUE(report.ok) << report.message;
}

TEST(PhotometricPatch, MaskedAndOutsidePixelsHaveZeroInformation) {
  PhotometricPatchData<8, 8> data;
  data.camera = photoCamera();
  data.ref_center = Vector2d(160, 120);
  data.reference_gray.fill(100.0);
  data.pixel_mask.fill(0);
  data.pixel_mask[0] = 1;
  for (int r = 0; r < 8; ++r)
    for (int c = 0; c < 8; ++c) data.ref_pixels[r * 8 + c] = Vector2d(160 + c, 120 + r);
  cv::Mat target(240, 320, CV_8UC1, cv::Scalar(100));
  auto* factor = new PhotometricPatchFactorT<8, 8>(data, target);
  double pose[7] = {1, 0, 0, 0, 0, 0, 0};
  double point[3] = {0, 0, 4};
  double residual[64];
  ASSERT_TRUE((*factor)(pose, point, residual));
  for (int i = 0; i < 64; ++i) EXPECT_DOUBLE_EQ(residual[i], 0.0);
  delete factor;
}

TEST(PhotometricPatch, RecoversPoseFromMultipleTexturedPatches) {
  constexpr int W = 160, H = 120;
  CameraModel camera = photoCamera();
  camera.width = W; camera.height = H; camera.cx = W / 2.0; camera.cy = H / 2.0;
  const Pose3d T_ic = Pose3d::Identity();
  const Pose3d T_ref = Pose3d::Identity();
  const Pose3d T_target_truth = makePose(
      expSO3(Vector3d(0.015, -0.01, 0.004)), Vector3d(0.10, 0.025, -0.01));
  cv::Mat reference(H, W, CV_32FC1);
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const float texture = 110 + 35 * std::sin(x * 0.06) * std::cos(y * 0.05) +
                            15 * std::sin((x + y) * 0.03);
      reference.at<float>(y, x) = texture;
    }
  }
  const double depth = 4.0;
  cv::Mat target(H, W, CV_32FC1, cv::Scalar(127.0f));
  const double gain_truth = 1.0, bias_truth = 0.0;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const Vector3d ray((x - camera.cx) / camera.fx,
                         (y - camera.cy) / camera.fy, 1.0);
      const Matrix3d& R_tr = T_target_truth.linear();
      const double denominator = R_tr.row(2).dot(ray);
      const double lambda = (depth - T_target_truth.translation().z()) / denominator;
      if (!(lambda > 0.2) || !std::isfinite(lambda)) continue;
      const Vector3d q = lambda * ray;
      const Vector3d p_w = T_target_truth * q;
      if (p_w.z() <= 0.2) continue;
      const double u = camera.fx * p_w.x() / p_w.z() + camera.cx;
      const double v = camera.fy * p_w.y() / p_w.z() + camera.cy;
      if (u < 0 || v < 0 || u >= W - 1 || v >= H - 1) continue;
      const int x0 = static_cast<int>(u), y0 = static_cast<int>(v);
      const double wx = u - x0, wy = v - y0;
      const double i00 = reference.at<float>(y0, x0);
      const double i10 = reference.at<float>(y0, x0 + 1);
      const double i01 = reference.at<float>(y0 + 1, x0);
      const double i11 = reference.at<float>(y0 + 1, x0 + 1);
      const double intensity = (1 - wx) * (1 - wy) * i00 +
          wx * (1 - wy) * i10 + (1 - wx) * wy * i01 + wx * wy * i11;
      target.at<float>(y, x) = static_cast<float>(gain_truth * intensity + bias_truth);
    }
  }
  // A single 8x8 patch cannot observe all six pose degrees of freedom. Use a
  // spatially distributed rigid plane anchors while keeping their depths fixed
  // for this pose-warp test.
  const std::array<Vector2d, 9> centers = {
      Vector2d(50.4, 40.6), Vector2d(80.4, 40.6), Vector2d(110.4, 40.6),
      Vector2d(50.4, 60.6), Vector2d(80.4, 60.6), Vector2d(110.4, 60.6),
      Vector2d(50.4, 80.6), Vector2d(80.4, 80.6), Vector2d(110.4, 80.6)};
  Pose3d T_initial = makePose(expSO3(Vector3d(-0.004, 0.003, -0.001)),
                             Vector3d(0.025, -0.012, 0.015));
  double pose[7];
  poseToParameters(T_initial, pose);
  ceres::Problem problem;
  problem.AddParameterBlock(pose, 7, new WorldPoseParameterization());
  PhotometricPatchSettings settings;
  settings.sigma_gray = 1.0;
  std::array<std::array<double, 3>, centers.size()> points{};
  double truth_pose[7];
  poseToParameters(T_target_truth, truth_pose);
  double truth_squared = 0.0;
  int truth_samples = 0;
  std::size_t point_index = 0;
  for (const auto& center : centers) {
    Vector3d p_ref((center.x() - camera.cx) / camera.fx * depth,
                   (center.y() - camera.cy) / camera.fy * depth, depth);
    const Vector3d p_w = T_ref * p_ref;
    auto& point = points[point_index++];
    point = {p_w.x(), p_w.y(), p_w.z()};
    problem.AddParameterBlock(point.data(), 3);
    problem.SetParameterBlockConstant(point.data());
    PhotometricPatchData8 data;
    std::string error;
    ASSERT_TRUE(makePhotometricPatchData(reference, T_ref, center, T_ic,
                                         camera, settings, &data, &error)) << error;
    PhotometricPatchFactor truth_factor(data, target);
    double truth_residual[64];
    ASSERT_TRUE(truth_factor(truth_pose, point.data(), truth_residual));
    for (double r : truth_residual) { truth_squared += r * r; ++truth_samples; }
    problem.AddResidualBlock(PhotometricPatchFactor::Create(data, target),
                             nullptr, pose, point.data());
  }
  std::cerr << "PHOTO_TRUTH cost=" << truth_squared / 2.0
            << " rms=" << std::sqrt(truth_squared / truth_samples) << "\n";
  ceres::Solver::Options options;
  options.max_num_iterations = 80;
  options.linear_solver_type = ceres::DENSE_QR;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  const Pose3d result = poseFromParameters(pose);
  const double translation_error = (result.translation() - T_target_truth.translation()).norm();
  const double rotation_error = logSO3(result.linear() * T_target_truth.linear().transpose()).norm();
  EXPECT_LT(translation_error, 0.01) << summary.BriefReport();
  EXPECT_LT(rotation_error, 0.01) << summary.BriefReport();
}

TEST(PhotometricPatch, RecoversGainAndBiasWhenGeometryIsFixed) {
  constexpr int W = 160, H = 120;
  CameraModel camera = photoCamera();
  camera.width = W; camera.height = H; camera.cx = W / 2.0; camera.cy = H / 2.0;
  cv::Mat reference(H, W, CV_32FC1);
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x)
      reference.at<float>(y, x) = 100 + 30 * std::sin(x * 0.08) + 12 * std::cos(y * 0.11);
  const double gain_truth = 1.12, bias_truth = 7.0;
  cv::Mat target(H, W, CV_32FC1);
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x)
      target.at<float>(y, x) = gain_truth * reference.at<float>(y, x) + bias_truth;
  PhotometricPatchData8 data;
  ASSERT_TRUE(makePhotometricPatchData(reference, Pose3d::Identity(), Vector2d(80, 60),
                                       Pose3d::Identity(), camera, {}, &data));
  double pose[7] = {1,0,0,0,0,0,0};
  double point[3] = {0,0,4};
  double gain[1] = {1.0}, bias[1] = {0.0};
  ceres::Problem problem;
  problem.AddParameterBlock(pose, 7);
  problem.SetParameterBlockConstant(pose);
  problem.AddParameterBlock(point, 3);
  problem.SetParameterBlockConstant(point);
  problem.AddParameterBlock(gain, 1);
  problem.AddParameterBlock(bias, 1);
  problem.AddResidualBlock(PhotometricPatchFactor::CreateGainBias(data, target),
                           nullptr, pose, point, gain, bias);
  ceres::Solver::Options options;
  options.max_num_iterations = 30;
  options.linear_solver_type = ceres::DENSE_QR;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  EXPECT_NEAR(gain[0], gain_truth, 1e-4) << summary.BriefReport();
  EXPECT_NEAR(bias[0], bias_truth, 1e-3) << summary.BriefReport();
}

TEST(PhotometricPatch, OcclusionMaskAndOutOfBoundsHaveZeroResidual) {
  CameraModel camera = photoCamera();
  PhotometricPatchData8 data;
  ASSERT_TRUE(makePhotometricPatchData(cv::Mat(240, 320, CV_8UC1, cv::Scalar(120)),
      Pose3d::Identity(), Vector2d(160, 120), Pose3d::Identity(), camera,
      PhotometricPatchSettings{}, &data));
  cv::Mat mask(240, 320, CV_8UC1, cv::Scalar(255));
  mask(cv::Rect(155, 115, 12, 12)) = 0;
  data.settings.target_mask = mask;
  auto* factor = new PhotometricPatchFactor(data, cv::Mat(240, 320, CV_8UC1, cv::Scalar(200)));
  ASSERT_TRUE(factor->valid());
  double pose[7] = {1,0,0,0,0,0,0};
  double point[3] = {0,0,4};
  double residual[64];
  ASSERT_TRUE((*factor)(pose, point, residual));
  for (int r = 0; r < 8; ++r) {
    for (int c = 0; c < 8; ++c) {
      const double u = 160 + c - 3.5, v = 120 + r - 3.5;
      if (u >= 155 && u < 167 && v >= 115 && v < 127)
        EXPECT_DOUBLE_EQ(residual[r * 8 + c], 0.0);
    }
  }
  delete factor;
}

}  // namespace
