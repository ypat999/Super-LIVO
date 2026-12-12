#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "fast_livo_split/depth_service.hpp"

using namespace fast_livo_split;

namespace {

int failures = 0;

void check(bool condition, const std::string& what) {
  if (!condition) {
    std::cerr << "FAIL: " << what << "\n";
    ++failures;
  }
}

void checkClose(double actual, double expected, double tolerance,
                const std::string& what) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
    std::cerr << "FAIL: " << what << " actual=" << actual
              << " expected=" << expected << "\n";
    ++failures;
  }
}

void checkVectorClose(const Eigen::Vector3d& actual,
                      const Eigen::Vector3d& expected, double tolerance,
                      const std::string& what) {
  check(actual.allFinite() && (actual - expected).norm() <= tolerance, what);
}

Eigen::Isometry3d pose(const Eigen::Vector3d& translation,
                       const Eigen::Vector3d& axis, double angle) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
  T.translation() = translation;
  return T;
}

Eigen::Vector2d project(const Eigen::Vector3d& p_c,
                        const CameraIntrinsics& K) {
  return {K.fx * p_c.x() / p_c.z() + K.cx,
          K.fy * p_c.y() / p_c.z() + K.cy};
}

void testPlaneHitWithNonUnitPoseChain() {
  const Eigen::Isometry3d T_wb =
      pose({1.2, -0.7, 0.4}, {0.4, 0.2, 0.8}, 0.55);
  const Eigen::Isometry3d T_bc =
      pose({0.08, -0.12, 0.05}, {-0.3, 0.7, 0.2}, -0.32);
  const Eigen::Isometry3d T_wc = T_wb * T_bc;
  const CameraIntrinsics K{700.0, 705.0, 640.0, 512.0};

  const Eigen::Vector3d near_c(0.2, -0.1, 3.0);
  const Eigen::Vector3d far_c = near_c * (5.0 / 3.0);
  const Eigen::Vector3d side_c(0.24, -0.1, 3.0);  // About 28 px away.
  std::vector<Eigen::Vector3d> cloud;
  cloud.push_back(T_wc * far_c);
  cloud.push_back(T_wc * side_c);
  cloud.push_back(T_wc * near_c);

  DepthOptions options;
  options.max_pixel_radius = 1.0;
  options.min_depth = 0.2;
  options.max_depth = 10.0;
  options.image_width = 1280;
  options.image_height = 1024;

  const Eigen::Vector2d pixel = project(near_c, K);
  DepthMetadata metadata;
  metadata.variance = 0.04;
  metadata.stamp = 12.5;
  metadata.host_stamp = 12.25;
  metadata.source = "lio_world_cloud";

  const DepthSample sample = depthFromWorldCloud(
      cloud, T_wb, T_bc, pixel, K, options, metadata);
  check(sample.valid, "non-unit T_wb/T_bc plane hit: " + sample.reason);
  check(sample.reason.empty(), "successful hit has empty reason");
  checkClose(sample.z, 3.0, 1e-10, "nearest optical-axis z wins");
  checkClose(sample.variance, 0.04, 1e-15, "depth variance propagated");
  checkClose(sample.stamp, 12.5, 1e-15, "depth stamp propagated");
  checkClose(sample.host_stamp, 12.25, 1e-15, "host stamp propagated");
  check(sample.source == "lio_world_cloud", "depth source propagated");

  // A normalized camera bearing uses the same pinhole projection and must
  // also accept the scalar-K convenience overload.
  const Eigen::Vector3d unit_ray = near_c.normalized();
  const DepthSample ray_sample = depthFromWorldCloud(
      cloud, T_wb, T_bc, unit_ray, K.fx, K.fy, K.cx, K.cy, options, metadata);
  check(ray_sample.valid, "unit-ray query reaches same projection");
  checkClose(ray_sample.z, 3.0, 1e-10, "unit-ray query returns camera z");

  // A single bad cloud point is skipped without poisoning valid neighbours.
  cloud.push_back(Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN()));
  const DepthSample with_nan = depthFromWorldCloud(
      cloud, T_wc, pixel, K, options, metadata);
  check(with_nan.valid, "individual NaN point skipped");
  checkClose(with_nan.z, 3.0, 1e-10, "NaN skip preserves nearest z");
}

void testFailureReasonsAndBounds() {
  const Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  const CameraIntrinsics K{700.0, 700.0, 640.0, 512.0};
  const Eigen::Vector2d center(640.0, 512.0);
  DepthOptions options;
  options.max_pixel_radius = 2.0;
  options.min_depth = 0.4;
  options.max_depth = 30.0;
  options.image_width = 1280;
  options.image_height = 1024;

  DepthSample empty = depthFromWorldCloud({}, T_wc, center, K, options);
  check(!empty.valid && empty.reason == "no_points", "empty cloud -> no_points");

  const std::vector<Eigen::Vector3d> behind{{0.0, 0.0, -2.0}};
  DepthSample behind_sample =
      depthFromWorldCloud(behind, T_wc, center, K, options);
  check(!behind_sample.valid && behind_sample.reason == "behind_camera",
        "negative camera z -> behind_camera");

  const std::vector<Eigen::Vector3d> too_far{{0.0, 0.0, 40.0}};
  DepthSample far_sample =
      depthFromWorldCloud(too_far, T_wc, center, K, options);
  check(!far_sample.valid && far_sample.reason == "out_of_range",
        "z > max_depth -> out_of_range");

  const std::vector<Eigen::Vector3d> too_near{{0.0, 0.0, 0.2}};
  DepthSample near_sample =
      depthFromWorldCloud(too_near, T_wc, center, K, options);
  check(!near_sample.valid && near_sample.reason == "out_of_range",
        "z < min_depth -> out_of_range");

  const std::vector<Eigen::Vector3d> miss{{2.0, 0.0, 4.0}};
  DepthSample projection_miss =
      depthFromWorldCloud(miss, T_wc, center, K, options);
  check(!projection_miss.valid &&
            projection_miss.reason == "no_projection_hit",
        "projection outside image -> no_projection_hit");

  options.image_width.reset();
  options.image_height.reset();
  const std::vector<Eigen::Vector3d> far_in_image{{0.5, 0.0, 4.0}};
  DepthSample radius_miss =
      depthFromWorldCloud(far_in_image, T_wc, center, K, options);
  check(!radius_miss.valid && radius_miss.reason == "no_projection_hit",
        "valid depth outside pixel radius -> no_projection_hit");

  // A finite projection outside only the configured width is rejected even
  // when its distance to the query pixel is within max_pixel_radius.
  options.image_width = 640;
  options.max_pixel_radius = 1000.0;
  const std::vector<Eigen::Vector3d> outside_width{{0.01, 0.0, 4.0}};
  DepthSample outside = depthFromWorldCloud(
      outside_width, T_wc, Eigen::Vector2d(630.0, 512.0), K, options);
  check(!outside.valid && outside.reason == "no_projection_hit",
        "optional image width enforced for projected cloud point");

  DepthSample query_outside = depthFromWorldCloud(
      behind, T_wc, Eigen::Vector2d(640.0, 512.0), K, options);
  check(!query_outside.valid &&
            query_outside.reason == "no_projection_hit",
        "query pixel outside configured image rejected before cloud scan");
  options.image_width = 1280;

  // Retail scaled image is 640x512 even though 2*cy is only ~523. Points at
  // the final legal row/column must not be rejected by a guessed bound.
  DepthOptions retail_bounds;
  retail_bounds.image_width = 640;
  retail_bounds.image_height = 512;
  check(depth_service_detail::insideImage(639.0, 511.0, retail_bounds),
        "retail final pixel (639,511) is inside 640x512");
  check(!depth_service_detail::insideImage(640.0, 511.0, retail_bounds),
        "u=640 is outside 640-wide image");
  check(!depth_service_detail::insideImage(639.0, 512.0, retail_bounds),
        "v=512 is outside 512-high image");
  check(!depth_service_detail::insideImage(-0.01, 10.0, retail_bounds),
        "negative u remains outside image");
  DepthOptions unknown_bounds;
  check(depth_service_detail::insideImage(10000.0, 10000.0, unknown_bounds),
        "unknown dimensions use explicit unbounded fallback");

  Eigen::Isometry3d bad_pose = T_wc;
  bad_pose.translation().x() = std::numeric_limits<double>::infinity();
  DepthSample bad_pose_sample =
      depthFromWorldCloud(behind, bad_pose, center, K, options);
  check(!bad_pose_sample.valid && bad_pose_sample.reason == "non_finite",
        "non-finite pose -> non_finite");

  DepthSample bad_pixel = depthFromWorldCloud(
      behind, T_wc,
      Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 512.0), K,
      options);
  check(!bad_pixel.valid && bad_pixel.reason == "non_finite",
        "non-finite pixel -> non_finite");

  const std::vector<Eigen::Vector3d> only_nan{
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
  DepthSample nan_cloud =
      depthFromWorldCloud(only_nan, T_wc, center, K, options);
  check(!nan_cloud.valid && nan_cloud.reason == "non_finite",
        "all points non-finite -> non_finite");

  DepthSample bad_ray = depthFromWorldCloud(
      behind, T_wc,
      Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0), K,
      options);
  check(!bad_ray.valid && bad_ray.reason == "non_finite",
        "non-finite query ray -> non_finite");

  DepthSample behind_ray = depthFromWorldCloud(
      behind, T_wc, Eigen::Vector3d(0.0, 0.0, -1.0), K, options);
  check(!behind_ray.valid && behind_ray.reason == "behind_camera",
        "backward query ray -> behind_camera");

  CameraIntrinsics bad_k = K;
  bad_k.fx = std::numeric_limits<double>::quiet_NaN();
  DepthSample bad_intrinsics =
      depthFromWorldCloud(behind, T_wc, center, bad_k, options);
  check(!bad_intrinsics.valid && bad_intrinsics.reason == "non_finite",
        "non-finite intrinsics -> non_finite");

  bad_k = K;
  bad_k.fx = 0.0;
  DepthSample zero_fx =
      depthFromWorldCloud(behind, T_wc, center, bad_k, options);
  check(!zero_fx.valid && zero_fx.reason == "invalid_input",
        "zero focal length -> invalid_input");
}

void testWorldPointFromBearingAndCameraZ() {
  const Eigen::Isometry3d T_wb =
      pose({0.7, -0.4, 1.1}, {-0.2, 0.5, 0.8}, 0.41);
  const Eigen::Isometry3d T_bc =
      pose({0.03, 0.06, -0.02}, {0.7, -0.1, 0.3}, -0.27);
  const Eigen::Isometry3d T_wc = T_wb * T_bc;

  // Deliberately use a unit bearing, as supplied by VisualObservation.
  const Eigen::Vector3d bearing = Eigen::Vector3d(0.3, -0.2, 1.0).normalized();
  const double camera_z = 3.25;
  Eigen::Vector3d p_w = Eigen::Vector3d::Zero();
  std::string reason;
  check(worldPointFromBearingAndCameraZ(T_wc, bearing, camera_z, p_w, &reason),
        "unit bearing + camera z conversion: " + reason);

  const Eigen::Vector3d expected_c =
      bearing * (camera_z / bearing.z());
  checkClose(expected_c.z(), camera_z, 1e-12,
             "converted camera point has exactly optical-axis z");
  check(std::abs(bearing.norm() - 1.0) < 1e-12, "test bearing is unit");
  check(std::abs(expected_c.norm() - camera_z) > 0.1,
        "camera z is not radial distance for oblique bearing");
  checkVectorClose(p_w, T_wc * expected_c, 1e-12,
                   "p_w = T_wc * bearing * (z/bearing.z)");

  Eigen::Vector3d p_w_chain = Eigen::Vector3d::Zero();
  check(worldPointFromBearingAndCameraZ(T_wb, T_bc, bearing, camera_z,
                                         p_w_chain, &reason),
        "T_wb/T_bc world-point overload");
  checkVectorClose(p_w_chain, p_w, 1e-12, "T_wb*T_bc equals T_wc conversion");

  // An unnormalized pinhole ray uses exactly the same z normalization.
  const Eigen::Vector3d arbitrary_ray(0.6, -0.4, 2.0);
  Eigen::Vector3d arbitrary = Eigen::Vector3d::Zero();
  check(worldPointFromBearingAndCameraZ(T_wc, arbitrary_ray, camera_z,
                                         arbitrary, &reason),
        "unnormalized ray + camera z conversion");
  checkVectorClose(arbitrary, p_w, 1e-12,
                   "scale of unnormalized ray does not change result");

  // z=1-plane rays have the especially simple p_c=ray*z form.
  const Eigen::Vector3d ray_z1(0.2, -0.1, 1.0);
  Eigen::Vector3d z1_world = Eigen::Vector3d::Zero();
  check(worldPointFromZ1RayAndCameraZ(T_wc, ray_z1, camera_z, z1_world,
                                      &reason),
        "z=1 ray direct conversion");
  checkVectorClose(z1_world, T_wc * (ray_z1 * camera_z), 1e-12,
                   "z=1 ray p_c=ray*z");

  reason = "unchanged";
  check(!worldPointFromZ1RayAndCameraZ(T_wc, bearing, camera_z, z1_world,
                                       &reason) &&
            reason == "invalid_input",
        "unit bearing rejected by strict z=1 API");

  // Radial range is intentionally a different convention.
  Eigen::Vector3d range_world = Eigen::Vector3d::Zero();
  check(worldPointFromBearingAndRange(T_wc, bearing, camera_z, range_world,
                                       &reason),
        "bearing + radial range conversion");
  checkVectorClose(range_world, T_wc * (bearing.normalized() * camera_z),
                   1e-12, "range API uses normalized bearing * range");
  check(std::abs((T_wc.inverse() * range_world).z() -
                 camera_z * bearing.z()) < 1e-12,
        "radial range gives z=range*bearing.z, not range");

  Eigen::Vector3d invalid = Eigen::Vector3d::Zero();
  reason.clear();
  check(!worldPointFromBearingAndCameraZ(
            T_wc, bearing, std::numeric_limits<double>::quiet_NaN(), invalid,
            &reason) &&
            reason == "non_finite" && !invalid.allFinite(),
        "NaN depth rejected and output NaN");
  check(!worldPointFromBearingAndCameraZ(T_wc, bearing, 0.0, invalid, &reason) &&
            reason == "out_of_range",
        "zero camera z rejected");
  check(!worldPointFromBearingAndCameraZ(
            T_wc, Eigen::Vector3d(0, 0, -1), camera_z, invalid, &reason) &&
            reason == "behind_camera",
        "backward bearing rejected in world-point conversion");
  check(!worldPointFromBearingAndCameraZ(
            T_wc, Eigen::Vector3d::Constant(
                      std::numeric_limits<double>::infinity()),
            camera_z, invalid, &reason) &&
            reason == "non_finite",
        "infinite bearing rejected in world-point conversion");
}

void testInitHostPoseSelection() {
  using History = std::vector<std::pair<double, Eigen::Isometry3d>>;
  History h{{10.0, Eigen::Isometry3d::Identity()},
            {10.1, Eigen::Isometry3d::Identity()},
            {10.2, Eigen::Isometry3d::Identity()}};
  auto s = selectInitHostPose(h, 10.15, 0.2);
  check(s.valid && !s.used_latest && s.host_stamp == 10.15,
        "bracketed init target uses interpolation interval");
  s = selectInitHostPose(h, 10.0, 0.2);
  check(s.valid && !s.used_latest && s.host_stamp == 10.0,
        "exact first host pose is accepted without a left bracket");
  s = selectInitHostPose(h, 10.2, 0.2);
  check(s.valid && !s.used_latest && s.host_stamp == 10.2,
        "exact latest host pose is accepted as exact, not future fallback");
  s = selectInitHostPose(History{{10.0, Eigen::Isometry3d::Identity()}},
                         10.0, 0.2);
  check(s.valid && !s.used_latest,
        "single host history accepts only its exact timestamp");
  s = selectInitHostPose(h, 10.25, 0.2);
  check(s.valid && s.used_latest && s.host_stamp == 10.2,
        "near-future init target uses latest received pose");
  s = selectInitHostPose(h, 10.4001, 0.2);
  check(!s.valid && s.reason == "latest_host_pose_too_old" &&
            s.host_stamp == 10.2,
        "stale latest pose rejected without extrapolation");
  s = selectInitHostPose(h, 9.999, 0.2);
  check(!s.valid && s.reason == "host_pose_not_bracketed",
        "target older than history rejected");
  s = selectInitHostPose(h, 10.15, 0.05);
  check(!s.valid && s.reason == "host_pose_gap",
        "oversized bracket rejected");
  h.push_back({10.2, Eigen::Isometry3d::Identity()});
  s = selectInitHostPose(h, 10.21, 0.2);
  check(!s.valid && s.reason == "invalid_history",
        "duplicate host history rejected");
  s = selectInitHostPose({}, 10.0, 0.2);
  check(!s.valid, "empty host history rejected");
}

void testProjectedDepthIndexMatchesFullCloudScan() {
  const Eigen::Isometry3d T_wc =
      pose({1.2, -0.7, 0.4}, {0.4, 0.2, 0.8}, 0.55);
  const CameraIntrinsics K{700.0, 705.0, 320.0, 256.0};
  DepthOptions options;
  options.max_pixel_radius = 4.0;
  options.min_depth = 0.4;
  options.max_depth = 30.0;
  options.image_width = 640;
  options.image_height = 512;

  std::vector<Eigen::Vector3d> cloud;
  uint32_t state = 0x12345678u;
  const auto random = [&state]() {
    state = state * 1664525u + 1013904223u;
    return static_cast<double>(state >> 8) / 16777216.0;
  };
  for (int i = 0; i < 500; ++i) {
    const double z = 0.5 + random() * 18.0;
    const double x = (random() - 0.5) * z * 1.4;
    const double y = (random() - 0.5) * z * 1.1;
    cloud.push_back(T_wc * Eigen::Vector3d(x, y, z));
  }
  cloud.push_back(T_wc * Eigen::Vector3d(0.0, 0.0, 3.0));
  cloud.push_back(T_wc * Eigen::Vector3d(0.003, 0.0, 3.0));
  cloud.push_back(T_wc * Eigen::Vector3d(0.0, 0.0, -2.0));
  cloud.push_back(T_wc * Eigen::Vector3d(0.0, 0.0, 50.0));
  cloud.push_back(Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN()));

  ProjectedDepthIndex index;
  std::string build_error;
  check(index.build(cloud, T_wc, K, options, &build_error),
        "projection index build: " + build_error);

  int compared = 0;
  for (int i = 0; i < 1200; ++i) {
    const Eigen::Vector2d pixel(random() * 700.0 - 30.0,
                                random() * 570.0 - 30.0);
    const DepthSample expected =
        depthFromWorldCloud(cloud, T_wc, pixel, K, options);
    const DepthSample actual = index.query(pixel);
    check(actual.valid == expected.valid,
          "index validity matches full scan at query " + std::to_string(i));
    if (actual.valid && expected.valid) {
      checkClose(actual.z, expected.z, 1e-12,
                 "index nearest z matches full scan");
    } else {
      check(actual.reason == expected.reason,
            "index failure reason matches full scan: actual=" + actual.reason +
                " expected=" + expected.reason);
    }
    ++compared;
  }
  check(compared == 1200, "projection index comparison count");

  for (const Eigen::Vector3d& ray : {
           Eigen::Vector3d(0.2, -0.1, 1.0).normalized(),
           Eigen::Vector3d(-0.4, 0.3, 2.0),
           Eigen::Vector3d(0.0, 0.0, -1.0)}) {
    const DepthSample expected =
        depthFromWorldCloud(cloud, T_wc, ray, K, options);
    const DepthSample actual = index.queryRay(ray);
    check(actual.valid == expected.valid &&
              (!actual.valid || std::abs(actual.z - expected.z) <= 1e-12) &&
              (actual.valid || actual.reason == expected.reason),
          "ray query matches full-scan convenience overload");
  }

  const Eigen::Vector2d huge(1e300, -1e300);
  check(!index.queryIsRepresentable(huge),
        "extreme finite pixel is rejected before int64 cell conversion");
  const DepthSample huge_sample = index.query(huge);
  check(!huge_sample.valid &&
            huge_sample.reason == "unrepresentable_query",
        "extreme pixel asks caller to fall back to the full cloud");
}

}  // namespace

int main() {
  testPlaneHitWithNonUnitPoseChain();
  testFailureReasonsAndBounds();
  testWorldPointFromBearingAndCameraZ();
  testInitHostPoseSelection();
  testProjectedDepthIndexMatchesFullCloudScan();

  if (failures != 0) {
    std::cerr << failures << " depth service checks failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "depth service checks passed\n";
  return EXIT_SUCCESS;
}
