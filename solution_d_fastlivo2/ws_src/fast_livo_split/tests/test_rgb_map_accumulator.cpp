#include <cmath>
#include <iostream>
#include <vector>
#include <opencv2/core.hpp>
#include "fast_livo_split/rgb_map_accumulator.hpp"
#include "fast_livo_split/pose_utils.hpp"

int main() {
  fast_livo_split::RgbMapAccumulator map;
  map.setCamera(500.0, 500.0, 320.0, 256.0,
                Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                640, 512);
  cv::Mat image(512, 640, CV_8UC3, cv::Scalar(10, 20, 200));  // BGR red
  const Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
  std::vector<Eigen::Vector3d> world(1, Eigen::Vector3d::Zero());
  std::vector<Eigen::Vector3d> lidar(1, Eigen::Vector3d(0.0, 0.0, 5.0));
  std::vector<bool> has_b(1, true);
  const size_t n = map.addFrame(world, lidar, has_b, T_wi, T_wi,
                                Eigen::Isometry3d::Identity(), image);
  if (n != 1 || map.size() != 1) {
    std::cerr << "center point should project and create one voxel\n";
    return 1;
  }
  auto cloud = map.cloud();
  if (cloud->size() != 1 || cloud->width != 1 || cloud->height != 1 ||
      !cloud->is_dense || cloud->points[0].r != 200 ||
      cloud->points[0].g != 20 || cloud->points[0].b != 10) {
    std::cerr << "RGB or PCD dimensions mismatch\n";
    return 2;
  }
  lidar[0].z() = -1.0;
  if (map.addFrame(world, lidar, has_b, T_wi, T_wi,
                   Eigen::Isometry3d::Identity(), image) != 0) {
    std::cerr << "behind-camera point must be rejected\n";
    return 3;
  }
  // Non-unit lever arms: p_i=T_il*p_l and p_c=T_cl*p_l, hence
  // p_c=T_ci*p_i with T_ci=T_cl*T_il^-1. Check both directions numerically.
  Eigen::Matrix3d R_il;
  R_il << 0.0, -1.0, 0.0,
          1.0,  0.0, 0.0,
          0.0,  0.0, 1.0;
  const Eigen::Vector3d t_il(0.04, -0.02, 0.03);
  Eigen::Matrix3d R_cl;
  R_cl << 0.0, 0.0, 1.0,
          -1.0, 0.0, 0.0,
          0.0, -1.0, 0.0;
  const Eigen::Vector3d P_cl(0.02, 0.06, -0.01);
  const Eigen::Isometry3d T_ci = fast_livo_split::cameraFromImuExtrinsic(
      R_il, t_il, R_cl, P_cl);
  const Eigen::Vector3d p_l(0.7, -0.2, 2.5);
  const Eigen::Vector3d p_i = R_il * p_l + t_il;
  const Eigen::Vector3d p_c_expected = R_cl * p_l + P_cl;
  const Eigen::Vector3d p_c_actual = T_ci.linear() * p_i + T_ci.translation();
  if ((p_c_actual - p_c_expected).norm() > 1e-12 ||
      !T_ci.linear().isApprox(T_ci.linear().transpose().inverse(), 1e-12)) {
    std::cerr << "T_ci must equal T_cl*T_il^-1 for non-unit extrinsics\n";
    return 4;
  }

  // Raw-image distortion sampling: put a unique color at the distorted pixel.
  // A zero distortion vector would sample the central red patch instead.
  fast_livo_split::RgbMapAccumulator distorted;
  distorted.setCamera(500.0, 500.0, 320.0, 256.0,
                      Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                      640, 512);
  const std::vector<double> D{-0.2, 0.05, 0.0, 0.0};
  distorted.setDistortion(D);
  cv::Mat raw(512, 640, CV_8UC3, cv::Scalar(10, 20, 200));
  const double x = 0.3, y = 0.1, r2 = x*x + y*y;
  const double radial = 1.0 + D[0]*r2 + D[1]*r2*r2;
  const int ud = static_cast<int>(std::lround(500.0*x*radial + 320.0));
  const int vd = static_cast<int>(std::lround(500.0*y*radial + 256.0));
  for (int dv = -2; dv <= 2; ++dv)
    for (int du = -2; du <= 2; ++du)
      raw.at<cv::Vec3b>(vd + dv, ud + du) = cv::Vec3b(1, 2, 3);
  std::vector<Eigen::Vector3d> world_raw(1, Eigen::Vector3d::Zero());
  std::vector<Eigen::Vector3d> lidar_raw(1, Eigen::Vector3d(x, y, 1.0));
  std::vector<bool> has_raw(1, true);
  if (distorted.addFrame(world_raw, lidar_raw, has_raw, T_wi, T_wi,
                         Eigen::Isometry3d::Identity(), raw) != 1) {
    std::cerr << "distorted point should project into the raw image\n";
    return 5;
  }
  const auto raw_cloud = distorted.cloud();
  if (raw_cloud->points[0].r != 3 || raw_cloud->points[0].g != 2 ||
      raw_cloud->points[0].b != 1) {
    std::cerr << "raw distortion did not sample the distorted pixel: r="
              << int(raw_cloud->points[0].r) << " g="
              << int(raw_cloud->points[0].g) << " b="
              << int(raw_cloud->points[0].b) << " expected 3/2/1\n";
    return 6;
  }

  // World-cloud recovery with a non-unit T_il must reproduce the original
  // lidar point and the same output world point under the same T_wi.
  Eigen::Isometry3d T_wl_test = Eigen::Isometry3d::Identity();
  T_wl_test.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_wl_test.translation() = Eigen::Vector3d(2.0, -1.0, 0.4);
  Eigen::Isometry3d T_il;
  T_il.linear() = R_il;
  T_il.translation() = t_il;
  const Eigen::Isometry3d T_wi_test =
      fast_livo_split::lidarPoseToImu(T_wl_test, T_il);
  const Eigen::Vector3d p_l_test(0.8, -0.3, 4.0);
  const Eigen::Vector3d p_w_test = T_wl_test * p_l_test;
  const Eigen::Vector3d p_l_recovered =
      T_il.inverse() * T_wi_test.inverse() * p_w_test;
  if ((p_l_recovered - p_l_test).norm() > 1e-12) {
    std::cerr << "world-cloud T_wl/T_wi recovery failed\n";
    return 7;
  }

  // Identity VIO correction must preserve original world points even when the
  // scan pose differs from the image anchor.
  fast_livo_split::RgbMapAccumulator preserved;
  preserved.setCamera(500.0, 500.0, 320.0, 256.0,
                      Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                      640, 512);
  cv::Mat uniform(512, 640, CV_8UC3, cv::Scalar(10, 20, 200));
  std::vector<Eigen::Vector3d> pw{p_w_test};
  std::vector<Eigen::Vector3d> empty_l(1);
  std::vector<bool> no_l{false};
  if (preserved.addFrame(pw, empty_l, no_l, T_wi_test, T_wi_test, T_il,
                         uniform) != 1) {
    std::cerr << "preservation point should project\n";
    return 8;
  }
  const auto preserved_cloud = preserved.cloud();
  const Eigen::Vector3d p_out(preserved_cloud->points[0].x,
                              preserved_cloud->points[0].y,
                              preserved_cloud->points[0].z);
  if ((p_out - p_w_test).norm() > 1e-5) {
    std::cerr << "zero correction moved world point: "
              << (p_out - p_w_test).norm() << "\n";
    return 9;
  }

  // Same recovery contract when only the original world cloud is available
  // (point_b absent). T_wi_lio must be this scan's T_wi, not Identity.
  fast_livo_split::RgbMapAccumulator world_only;
  world_only.setCamera(500.0, 500.0, 320.0, 256.0,
                       Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                       640, 512);
  std::vector<Eigen::Vector3d> only_world{p_w_test};
  std::vector<Eigen::Vector3d> no_body(1);
  std::vector<bool> unavailable{false};
  if (world_only.addFrame(only_world, no_body, unavailable, T_wi_test,
                          T_wi_test, T_il, uniform) != 1) {
    std::cerr << "world-only point should project with its scan pose\n";
    return 10;
  }
  const auto world_only_cloud = world_only.cloud();
  bool found_world_only = false;
  for (const auto& p : world_only_cloud->points) {
    const Eigen::Vector3d out(p.x, p.y, p.z);
    if ((out - p_w_test).norm() < 1e-5) found_world_only = true;
  }
  if (!found_world_only) {
    std::cerr << "world-only scan pose recovery moved the point\n";
    return 11;
  }

  // The default voxel_size=0 preserves repeated observations; max_depth_m=0
  // disables only the far-depth gate, not the positive-camera-z check.
  fast_livo_split::RgbMapAccumulator::RgbMapOptions raw_opt;
  if (raw_opt.voxel_size != 0.0) {
    std::cerr << "RGB delivery default must not voxelize output\n";
    return 15;
  }
  raw_opt.max_depth_m = 0.0;
  fast_livo_split::RgbMapAccumulator raw_map(raw_opt);
  raw_map.setCamera(500.0, 500.0, 320.0, 256.0,
                    Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                    640, 512);
  std::vector<Eigen::Vector3d> far_world(2, Eigen::Vector3d::Zero());
  std::vector<Eigen::Vector3d> far_lidar(2, Eigen::Vector3d(0.0, 0.0, 500.0));
  std::vector<bool> far_has(2, true);
  for (int k = 0; k < 2; ++k) {
    if (raw_map.addFrame(far_world, far_lidar, far_has, T_wi, T_wi,
                         Eigen::Isometry3d::Identity(), uniform) != 2) {
      std::cerr << "unlimited-depth raw observations should project\n";
      return 12;
    }
  }
  if (raw_map.size() != 4 || raw_map.cloud()->size() != 4) {
    std::cerr << "voxel_size=0 must preserve every accepted observation\n";
    return 13;
  }
  far_lidar[0].z() = -1.0;
  far_lidar[1].z() = -2.0;
  if (raw_map.addFrame(far_world, far_lidar, far_has, T_wi, T_wi,
                       Eigen::Isometry3d::Identity(), uniform) != 0 ||
      raw_map.size() != 4) {
    std::cerr << "positive camera-z remains required in raw mode\n";
    return 14;
  }

  // native_world: preserve original world XYZ, but project using the later
  // image-time T_wi. With the camera shifted +0.2 m in x, a world point at
  // (0,0,5) projects at u=300 instead of u=320 and must remain at x=0.
  fast_livo_split::RgbMapAccumulator::RgbMapOptions native_opt;
  native_opt.native_world = true;
  native_opt.max_depth_m = 0.0;
  native_opt.min_pixel_margin = 3;
  fast_livo_split::RgbMapAccumulator native(native_opt);
  native.setCamera(500.0, 500.0, 320.0, 256.0,
                   Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                   640, 512);
  cv::Mat native_image(512, 640, CV_8UC3, cv::Scalar(10, 20, 200));
  for (int y = 250; y <= 262; ++y)
    for (int x = 294; x <= 306; ++x)
      native_image.at<cv::Vec3b>(y, x) = cv::Vec3b(1, 2, 3);
  Eigen::Isometry3d T_wi_image = Eigen::Isometry3d::Identity();
  T_wi_image.translation().x() = 0.2;
  std::vector<Eigen::Vector3d> native_world_p(1, Eigen::Vector3d(0, 0, 5));
  std::vector<Eigen::Vector3d> native_lidar_p(1, Eigen::Vector3d(0, 0, 5));
  if (native.addFrame(native_world_p, native_lidar_p, has_b, T_wi,
                      T_wi_image, Eigen::Isometry3d::Identity(),
                      native_image) != 1) {
    std::cerr << "native-world point should remain in front of image camera\n";
    return 16;
  }
  const auto native_cloud = native.cloud();
  const auto& np = native_cloud->points[0];
  if (std::abs(np.x) > 1e-5 || std::abs(np.z - 5.0f) > 1e-5 ||
      np.r != 3 || np.g != 2 || np.b != 1) {
    std::cerr << "native-world contract failed x=" << np.x << " z=" << np.z
              << " rgb=" << int(np.r) << "," << int(np.g) << "," << int(np.b)
              << " (expected unchanged XYZ and green patch at u=300)\n";
    return 17;
  }

  std::cout << "rgb map accumulator checks passed\n";
  return 0;
}
