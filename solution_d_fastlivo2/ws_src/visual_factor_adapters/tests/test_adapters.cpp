#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "visual_factor_adapters/adapters.hpp"

namespace {

bool testRealSnapshots() {
#ifdef VFA_HAS_C
  superlivo_c::FactorSnapshot cs;
  cs.stamp = 10.0;
  cs.tracking_valid = true;
  cs.scale_valid = true;
  for (int i = 0; i < 9; ++i) {
    superlivo_c::ReprojectionObservation in;
    in.stamp = 10.0;
    in.host_stamp = 10.0;
    in.uv = {100.0 + i, 200.0};
    in.bearing = Eigen::Vector3d((i - 4) * 0.05, 0.0, 1.0);
    in.rho = 0.5;
    in.quality = -1.0;  // not evaluated: must remain usable at neutral weight
    in.scale_valid = true;
    in.depth_valid = true;
    in.landmark_id = 100 + i;
    cs.observations.push_back(in);
  }
  const auto c_rays = visual_factor_adapters::fromC(cs);
  if (c_rays.size() != 9 || !c_rays.front().valid || c_rays.front().quality >= 0.0) {
    std::cerr << "fromC lost fields or mishandled unknown quality\n";
    return false;
  }
  const std::vector<std::pair<double, Eigen::Isometry3d>> history{
      {9.0, Eigen::Isometry3d::Identity()},
      {10.0, Eigen::Isometry3d::Identity()},
      {11.0, Eigen::Isometry3d::Identity()}};
  fast_livo_split_msgs::msg::VisualFactor cf;
  if (!visual_factor_adapters::fromHostRays(
          10.0, c_rays, Eigen::Isometry3d::Identity(),
          Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
          cf, 0.2, 8, cs.sequence, true) ||
      cf.observations.size() != 9 || cf.observations[4].point_id != 104 ||
      cf.observations[4].host_stamp != 10.0 ||
      cf.body_frame != "imu" || cf.schema_version != cf.SCHEMA_VERSION ||
      cf.observations[4].weight != 1.0) {
    std::cerr << "C snapshot conversion fields/weight mismatch\n";
    return false;
  }
  cs.observations.front().quality = 0.0;
  const auto zero_rays = visual_factor_adapters::fromC(cs);
  fast_livo_split_msgs::msg::VisualFactor zero_factor;
  if (!visual_factor_adapters::fromHostRays(
          10.0, zero_rays, Eigen::Isometry3d::Identity(),
          Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
          zero_factor, 0.2, 8, 0, true) ||
      zero_factor.observations.size() != 8) {
    std::cerr << "explicit C zero quality must reject exactly one point\n";
    return false;
  }
  cs.observations.front().quality = -1.0;
  cs.observations.front().depth_valid = false;
  const auto missing_depth = visual_factor_adapters::fromC(cs);
  fast_livo_split_msgs::msg::VisualFactor missing_factor;
  if (!missing_depth.front().valid ||
      visual_factor_adapters::fromHostRays(
          10.0, missing_depth, Eigen::Isometry3d::Identity(),
          Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
          missing_factor, 0.2, 8, cs.sequence, false)) {
    std::cerr << "C missing host LIO depth must fail closed\n";
    return false;
  }
#endif

#ifdef VFA_HAS_B
  superlivo_b::VisualFactorSnapshot bs;
  bs.valid = true;
  bs.stamp = 11.0;
  bs.sequence = 7;
  bs.quality = 0.8;
  for (int i = 0; i < 4; ++i) {
    superlivo_b::VisualResidual in;
    in.feature_id = 200 + i;
    in.p_world = Eigen::Vector3d(i, 0.0, 3.0);
    in.uv_observed = {120.0 + i, 210.0};
    in.variance = 0.1;
    in.weight = 0.5;
    in.valid = true;
    bs.observations.push_back(in);
  }
  const auto b_obs = visual_factor_adapters::fromB(bs);
  if (b_obs.size() != 4 || b_obs[2].id != 202 ||
      b_obs[2].host_stamp != 11.0 || b_obs[2].p_w.z() != 3.0 ||
      b_obs[2].uv.x() != 122.0 || b_obs[2].variance != 0.25 ||
      std::abs(b_obs[2].weight - 0.5) > 1e-12 || !b_obs[2].valid) {
    std::cerr << "fromB fields or quality mapping mismatch\n";
    return false;
  }
  const auto bf = visual_factor_adapters::fromWorldObservations(
      bs.stamp, b_obs, Eigen::Isometry3d::Identity(),
      Eigen::Isometry3d::Identity(), 700, 700, 640, 512, bs.quality,
      0.2, 4, bs.sequence);
  if (bf.observations.size() != 4 || bf.observations[1].point_id != 201 ||
      bf.body_frame != "lidar" || !bf.observations[1].valid) {
    std::cerr << "B factor conversion lost point ids/validity\n";
    return false;
  }
  bs.valid = false;
  const auto invalid_b = visual_factor_adapters::fromB(bs);
  if (invalid_b.front().valid || invalid_b.front().weight != 0.0) {
    std::cerr << "invalid B snapshot must not produce usable observations\n";
    return false;
  }
#endif
  return true;
}

}  // namespace

int main() {
  using namespace visual_factor_adapters;
  Eigen::Isometry3d T_delta = Eigen::Isometry3d::Identity();
  T_delta.translation().x() = 0.1;
  auto a = fromPoseDelta(10.0, T_delta, 0.001, 0.01);
  if (a.kind != a.KIND_POSE_6D || a.h[21] <= 0.0 ||
      a.body_frame != "lidar" || a.factor_convention.empty()) return EXIT_FAILURE;

  std::vector<WorldObservation> obs;
  for (int i = 0; i < 4; ++i) {
    WorldObservation o;
    o.id = i;
    o.p_w = Eigen::Vector3d(i, 0.0, 3.0);
    o.uv = {100 + i, 200};
    obs.push_back(o);
  }
  auto b = fromWorldObservations(11.0, obs, Eigen::Isometry3d::Identity(),
                                 Eigen::Isometry3d::Identity(), 700, 700, 640, 512);
  if (b.observations.size() != 4 || b.observations[2].point_w.z != 3.0)
    return EXIT_FAILURE;

  std::vector<HostRayObservation> rays;
  for (int i = 0; i < 9; ++i) {
    HostRayObservation r;
    r.id = i;
    r.host_stamp = 10.0;
    r.bearing_c = Eigen::Vector3d((i - 4) * 0.05, 0.0, 1.0).normalized();
    r.rho = 0.5;
    r.uv = {100.0 + i, 200.0};
    r.valid = true;
    rays.push_back(r);
  }
  std::vector<std::pair<double, Eigen::Isometry3d>> history{
      {9.0, Eigen::Isometry3d::Identity()},
      {10.0, Eigen::Isometry3d::Identity()},
      {11.0, Eigen::Isometry3d::Identity()}};
  fast_livo_split_msgs::msg::VisualFactor c;
  if (!fromHostRays(10.0, rays, Eigen::Isometry3d::Identity(),
                    Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
                    c, 0.2, 8, 0, true) ||
      c.observations.size() != 9 || c.quality != 1.0) {
    std::cerr << "host-ray conversion failed\n";
    return EXIT_FAILURE;
  }
  rays.front().host_stamp = 8.0;
  if (fromHostRays(10.0, rays, Eigen::Isometry3d::Identity(),
                    Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
                    c, 0.2, 8, 0, true)) {
    std::cerr << "host-ray old timestamp must not clamp\n";
    return EXIT_FAILURE;
  }
  rays.front().valid = false;
  if (!fromHostRays(10.0, rays, Eigen::Isometry3d::Identity(),
                    Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
                    c, 0.2, 8, 0, true) ||
      c.observations.size() != 8) {
    std::cerr << "invalid old ray must be skipped, not reject valid rays\n";
    return EXIT_FAILURE;
  }
  rays.front().valid = true;
  rays.front().host_stamp = 10.0;
  if (!fromHostRays(10.0, rays, Eigen::Isometry3d::Identity(),
                    Eigen::Isometry3d::Identity(), history, 700, 700, 640, 512,
                    c, 0.2, 8, 0, true)) {
    std::cerr << "host-ray regeneration failed\n";
    return EXIT_FAILURE;
  }
  // bearing normalized + rho=0.5 => depth=2m along z for central ray.
  if (std::abs(c.observations[4].point_w.z - 2.0) > 1e-9) {
    std::cerr << "host-ray depth conversion mismatch\n";
    return EXIT_FAILURE;
  }
  // C's host-ray points must be invariant to expressing the same geometry as
  // T_wi/T_ic or T_wl/T_lc, including a non-unit lever arm and rotation.
  Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
  T_il.linear() = Eigen::AngleAxisd(0.37, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_il.translation() = Eigen::Vector3d(0.11, -0.07, 0.05);
  Eigen::Isometry3d T_ic = Eigen::Isometry3d::Identity();
  T_ic.linear() = Eigen::AngleAxisd(-0.81, Eigen::Vector3d::UnitY()).toRotationMatrix();
  T_ic.translation() = Eigen::Vector3d(0.03, 0.09, -0.04);
  std::vector<std::pair<double, Eigen::Isometry3d>> imu_history;
  for (int i = 0; i < 5; ++i) {
    Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
    T_wi.translation() = Eigen::Vector3d(0.02 * i, -0.01 * i, 0.0);
    imu_history.emplace_back(9.0 + i, T_wi);
  }
  fast_livo_split_msgs::msg::VisualFactor imu_factor;
  if (!fromHostRays(10.0, rays, imu_history[1].second, T_ic, imu_history,
                    700, 700, 640, 512, imu_factor, 0.2, 8, 42, true) ||
      imu_factor.body_frame != "imu") {
    std::cerr << "IMU frame setup for lever-arm test failed\n";
    return EXIT_FAILURE;
  }
  const auto original_points = imu_factor.observations;
  if (!imuFactorToLidar(T_il, imu_factor) || imu_factor.body_frame != "lidar") {
    std::cerr << "IMU-to-LiDAR factor conversion failed\n";
    return EXIT_FAILURE;
  }
  const Eigen::Isometry3d T_lc = T_il.inverse() * T_ic;
  const Eigen::Isometry3d T_wl = imu_history[1].second * T_il;
  const Eigen::Vector3d p_c = rays[4].bearing_c.normalized() / rays[4].rho;
  const Eigen::Vector3d expected_p_w = T_wl * T_lc * p_c;
  if ((fast_livo_split::fromMsg(imu_factor.pose_bc).matrix() - T_lc.matrix())
          .cwiseAbs().maxCoeff() > 1e-12 ||
      (fast_livo_split::fromMsg(imu_factor.pose_wb).matrix() - T_wl.matrix())
          .cwiseAbs().maxCoeff() > 1e-12 ||
      std::abs(imu_factor.observations[4].point_w.x - expected_p_w.x()) > 1e-12 ||
      std::abs(original_points[4].point_w.x - expected_p_w.x()) > 1e-12) {
    std::cerr << "C IMU/LiDAR lever-arm equivalence mismatch\n";
    return EXIT_FAILURE;
  }
  Eigen::Isometry3d bad_il = T_il;
  bad_il.translation().x() = std::numeric_limits<double>::quiet_NaN();
  if (imuFactorToLidar(bad_il, imu_factor)) {
    std::cerr << "non-finite T_il must be rejected\n";
    return EXIT_FAILURE;
  }

  // FB: LiDAR-factor -> IMU-factor conversion preserves the camera rays/world
  // points and uses T_ic=T_il*T_lc for a non-unit rotation+translation.
  auto fb = b;
  fb.body_frame = "lidar";
  fb.pose_wb = fast_livo_split::toMsg(T_wl);
  fb.pose_bc = fast_livo_split::toMsg(T_lc);
  const auto fb_points_before = fb.observations;
  if (!fast_livo_split::lidarFactorToImu(T_il, fb) || fb.body_frame != "imu" ||
      (fast_livo_split::fromMsg(fb.pose_bc).matrix() - (T_il * T_lc).matrix())
          .cwiseAbs().maxCoeff() > 1e-12 ||
      (fast_livo_split::fromMsg(fb.pose_wb).matrix() -
       (T_wl * T_il.inverse()).matrix()).cwiseAbs().maxCoeff() > 1e-12) {
    std::cerr << "FB lidar-to-IMU conversion failed\n";
    return EXIT_FAILURE;
  }
  for (size_t i = 0; i < fb.observations.size(); ++i) {
    if (fb.observations[i].point_w.x != fb_points_before[i].point_w.x ||
        fb.observations[i].point_w.y != fb_points_before[i].point_w.y ||
        fb.observations[i].point_w.z != fb_points_before[i].point_w.z) {
      std::cerr << "FB conversion must not move fixed world points\n";
      return EXIT_FAILURE;
    }
  }

  // A positive observed-minus-predicted x residual must produce a positive
  // world-x correction; unobservable velocity slots stay zero in dx.
  constexpr int N = 19;
  Eigen::Matrix<double, N, N> P0 = Eigen::Matrix<double, N, N>::Identity();
  P0 *= 0.01;
  Eigen::Matrix<double, 6, 6> H6 = Eigen::Matrix<double, 6, 6>::Zero();
  H6(3, 3) = 100.0;
  Eigen::Matrix<double, 6, 1> b6 = Eigen::Matrix<double, 6, 1>::Zero();
  b6(3) = 10.0;
  Eigen::Matrix<double, N, 1> dx;
  Eigen::Matrix<double, N, N> P1;
  const bool update_ok = fast_livo_split::poseInformationUpdate<N>(P0, H6, b6, dx, P1);
  if (!update_ok || std::abs(dx(3) - 0.05) > 1e-9 ||
      dx.segment<3>(7).norm() > 1e-12 ||
      !(P1(3, 3) < P0(3, 3))) {
    std::cerr << "pose information update direction/posterior failed: ok=" << update_ok
              << " dp=" << dx(3) << " dv=" << dx.segment<3>(7).norm()
              << " p0=" << P0(3, 3) << " p1=" << P1(3, 3) << "\n";
    return EXIT_FAILURE;
  }
  P0(0, 0) = -1.0;
  if (fast_livo_split::poseInformationUpdate<N>(P0, H6, b6, dx, P1)) {
    std::cerr << "non-PD prior covariance must be rejected\n";
    return EXIT_FAILURE;
  }

  if (!testRealSnapshots()) return EXIT_FAILURE;
  std::cout << "synthetic A"
#ifdef VFA_HAS_B
            << "+B"
#endif
#ifdef VFA_HAS_C
            << "+C"
#endif
            << " factor adapter checks passed\n";
  return EXIT_SUCCESS;
}
