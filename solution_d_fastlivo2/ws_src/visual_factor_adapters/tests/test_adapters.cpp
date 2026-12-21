#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "visual_factor_adapters/adapters.hpp"
#include "visual_factor_adapters/imu_pose_mapping.hpp"
#include "visual_factor_adapters/snapshot_retry.hpp"
#ifdef VFA_HAS_A
#include "visual_factor_adapters/adapters_a.hpp"
#endif

namespace {

using namespace visual_factor_adapters;

bool nearScalar(double actual, double expected, double tolerance,
                const std::string& label) {
  if (std::abs(actual - expected) <= tolerance) return true;
  std::cerr << label << ": actual=" << actual << " expected=" << expected
            << " tolerance=" << tolerance << "\n";
  return false;
}

bool nearVector(const Eigen::Vector3d& actual,
                const Eigen::Vector3d& expected, double tolerance,
                const std::string& label) {
  if ((actual - expected).norm() <= tolerance) return true;
  std::cerr << label << ": actual=(" << actual.transpose() << ") expected=("
            << expected.transpose() << ") tolerance=" << tolerance << "\n";
  return false;
}

Eigen::Vector3d asEigen(const geometry_msgs::msg::Point& p) {
  return Eigen::Vector3d(p.x, p.y, p.z);
}

Eigen::Vector3d asEigen(const geometry_msgs::msg::Vector3& v) {
  return Eigen::Vector3d(v.x, v.y, v.z);
}

#ifdef VFA_HAS_C

constexpr double kNumericHostStamp = 10.0;
constexpr double kNumericCurrentStamp = 10.1;
constexpr double kNumericFx = 646.0;
constexpr double kNumericFy = 647.0;
constexpr double kNumericCx = 320.0;
constexpr double kNumericCy = 256.0;

Eigen::Isometry3d numericHostTWi() {
  Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
  T_wi.linear() =
      Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_wi.translation() = Eigen::Vector3d(1.2, -0.4, 0.7);
  return T_wi;
}

Eigen::Isometry3d numericCurrentTWi() {
  Eigen::Isometry3d T_wi = numericHostTWi();
  T_wi.translation() += Eigen::Vector3d(0.18, -0.12, 0.09);
  return T_wi;
}

Eigen::Isometry3d numericTic() {
  Eigen::Isometry3d T_ic = Eigen::Isometry3d::Identity();
  T_ic.linear() =
      Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitY()).toRotationMatrix();
  T_ic.translation() = Eigen::Vector3d(0.15, 0.20, 0.05);
  return T_ic;
}

superlivo_c::FactorSnapshot numericCSnapshot() {
  superlivo_c::FactorSnapshot snapshot;
  snapshot.stamp = kNumericCurrentStamp;
  snapshot.tracking_valid = true;
  snapshot.scale_valid = true;
  snapshot.metric_anchored = true;
  snapshot.sequence = 73;
  // VisualFactor v3 has no map/LIO generation field. Those generations are
  // carried by the immutable snapshot and verified with retry claims below.
  snapshot.generation = 41;
  snapshot.lio_generation = 7;

  snapshot.T_w_i = numericCurrentTWi();
  snapshot.T_i_c = numericTic();

  for (int i = 0; i < 9; ++i) {
    superlivo_c::ReprojectionObservation in;
    in.stamp = kNumericCurrentStamp;
    in.host_stamp = kNumericHostStamp;
    const Eigen::Vector3d raw_bearing(0.2 + 0.01 * i, -0.3 + 0.005 * i, 1.0);
    in.bearing = raw_bearing.normalized();
    const double depth_z = 3.25 + 0.10 * i;
    in.rho = in.bearing.z() / depth_z;
    in.uv = Eigen::Vector2d(461.8516320474778 + 3.0 * i,
                            103.36943620178042 - 2.0 * i);
    in.quality = 0.8;
    in.scale_valid = true;
    in.depth_valid = true;
    in.depth_source = "lio_scan";
    in.generation = snapshot.generation;
    in.landmark_id = 500 + i;
    snapshot.observations.push_back(in);
  }
  return snapshot;
}

void attachSimulatedLioDepth(std::vector<HostRayObservation>& rays) {
  // fromC carries C's rho/validity but not the exporter's external LIO z.
  // Model the depth-hit enrichment performed by processSnapshot.
  for (size_t i = 0; i < rays.size(); ++i) {
    rays[i].depth_valid = true;
    rays[i].depth = 3.25 + 0.10 * i;
    rays[i].depth_variance = 0.25 + 0.01 * i;
    rays[i].depth_stamp = 9.95;
    rays[i].depth_source = "lio_scan";
  }
}

bool exportNumericRays(
    const std::vector<HostRayObservation>& rays,
    const Eigen::Isometry3d& T_wi_current,
    const Eigen::Isometry3d& T_wi_host, const Eigen::Isometry3d& T_ic,
    uint64_t sequence, fast_livo_split_msgs::msg::VisualFactor& factor) {
  const std::vector<std::pair<double, Eigen::Isometry3d>> history{
      {9.9, T_wi_host}, {10.0, T_wi_host}, {10.1, T_wi_current}};
  return fromHostRays(kNumericCurrentStamp, rays, T_wi_current, T_ic, history,
                      kNumericFx, kNumericFy, kNumericCx, kNumericCy, factor,
                      0.2, 8, sequence, false);
}

bool testCHostRayMessageContract() {
  const auto snapshot = numericCSnapshot();
  auto rays = fromC(snapshot);
  attachSimulatedLioDepth(rays);
  fast_livo_split_msgs::msg::VisualFactor factor;
  if (!exportNumericRays(rays, snapshot.T_w_i, numericHostTWi(),
                         snapshot.T_i_c, snapshot.sequence, factor) ||
      factor.observations.size() != snapshot.observations.size()) {
    std::cerr << "C/D numeric fixture export failed\n";
    return false;
  }

  if (factor.sequence != 73 || factor.source != "c-host-rays" ||
      factor.kind != factor.KIND_REPROJECTION_M || factor.body_frame != "imu" ||
      factor.schema_version != factor.SCHEMA_VERSION ||
      factor.stamp != kNumericCurrentStamp ||
      factor.image_capture_time != kNumericCurrentStamp ||
      factor.depth_source != "lio_scan" || factor.min_observations != 8 ||
      factor.quality != 1.0 ||
      !nearScalar(factor.max_age_s, 0.2, 0.0, "factor max_age") ||
      !nearScalar(factor.fx, kNumericFx, 0.0, "factor fx") ||
      !nearScalar(factor.fy, kNumericFy, 0.0, "factor fy") ||
      !nearScalar(factor.cx, kNumericCx, 0.0, "factor cx") ||
      !nearScalar(factor.cy, kNumericCy, 0.0, "factor cy") ||
      !nearVector(fast_livo_split::fromMsg(factor.pose_wb).translation(),
                  snapshot.T_w_i.translation(), 1e-12, "factor T_wi t") ||
      (fast_livo_split::fromMsg(factor.pose_wb).linear() -
       snapshot.T_w_i.linear()).norm() > 1e-12 ||
      !nearVector(fast_livo_split::fromMsg(factor.pose_bc).translation(),
                  snapshot.T_i_c.translation(), 1e-12, "factor T_ic t") ||
      (fast_livo_split::fromMsg(factor.pose_bc).linear() -
       snapshot.T_i_c.linear()).norm() > 1e-12) {
    std::cerr << "C/D factor metadata, source, sequence or extrinsics mismatch\n";
    return false;
  }

  const auto& first = factor.observations.front();
  const Eigen::Vector3d expected_ray(
      0.18814417367671948, -0.2822162605150792, 0.9407208683835974);
  // At host stamp 10.0, p_c=(0.2*z,-0.3*z,z)=(0.65,-0.975,3.25).
  // T_ic=Ry(pi/2)+t_ic and T_wi_host=Rz(pi/2)+t_wi give
  // p_i=(3.4,-0.775,-0.60), p_w=(1.975,3.0,0.1). At current stamp 10.1,
  // T_wi_current adds (0.18,-0.12,0.09), giving current
  // p_c=(0.74,-0.795,3.37) and uv=(461.851632...,103.369436...).
  const Eigen::Vector3d expected_p_c(0.65, -0.975, 3.25);
  const Eigen::Vector3d expected_p_i(3.4, -0.775, -0.60);
  const Eigen::Vector3d expected_p_w(1.975, 3.0, 0.1);
  if (first.point_id != 500 || !first.valid || !first.depth_valid ||
      !nearVector(asEigen(first.ray_camera), expected_ray, 1e-14,
                  "first ray_camera") ||
      !nearVector(asEigen(first.point_w), expected_p_w, 1e-12,
                  "first point_w") ||
      !nearScalar(first.u, 461.8516320474778, 1e-12, "first current u") ||
      !nearScalar(first.v, 103.36943620178042, 1e-12, "first current v") ||
      !nearScalar(first.host_stamp, 10.0, 0.0, "first host_stamp") ||
      !nearScalar(first.stamp, 10.1, 0.0, "first observation stamp") ||
      !nearScalar(first.depth, 3.25, 1e-14, "first depth") ||
      !nearScalar(first.depth_variance, 0.25, 1e-14,
                  "first depth_variance") ||
      !nearScalar(first.depth_stamp, 9.95, 0.0, "first depth_stamp") ||
      !nearScalar(first.depth_host_stamp, 10.0, 0.0,
                  "first depth_host_stamp") ||
      first.depth_source != "lio_scan" ||
      !nearScalar(first.weight, 0.8, 1e-14, "first weight") ||
      !nearScalar(first.variance, 1.0, 1e-14, "first variance")) {
    std::cerr << "TR-5.2 first exported observation fields mismatch\n";
    return false;
  }
  if (!nearVector(snapshot.T_i_c * expected_p_c, expected_p_i, 1e-12,
                  "hand-computed IMU direction/point") ||
      !nearVector(numericHostTWi() * expected_p_i, expected_p_w, 1e-12,
                  "hand-computed world/IMU convention")) {
    return false;
  }

  fast_livo_split::ReprojectionModel model;
  model.T_wb = snapshot.T_w_i;
  model.T_bc = snapshot.T_i_c;
  model.fx = kNumericFx;
  model.fy = kNumericFy;
  model.cx = kNumericCx;
  model.cy = kNumericCy;

  const auto T_wi_host = numericHostTWi();
  for (size_t i = 0; i < factor.observations.size(); ++i) {
    const auto& out = factor.observations[i];
    const auto& in = snapshot.observations[i];
    const double expected_depth = 3.25 + 0.10 * i;
    const Eigen::Vector3d p_w_d = asEigen(out.point_w);
    const Eigen::Vector2d current_uv(out.u, out.v);
    Eigen::Vector2d c_predicted_uv;
    Eigen::Vector3d c_current_p_c;
    Eigen::Vector2d c_host_predicted_uv;
    Eigen::Vector3d c_host_p_c;
    if (!superlivo_c::evaluateHostAnchoredReprojection(
            snapshot.T_w_i, T_wi_host, snapshot.T_i_c, in.bearing, in.rho,
            kNumericFx, kNumericFy, kNumericCx, kNumericCy, c_predicted_uv,
            nullptr, &c_current_p_c) ||
        !superlivo_c::evaluateHostAnchoredReprojection(
            T_wi_host, T_wi_host, snapshot.T_i_c, in.bearing, in.rho,
            kNumericFx, kNumericFy, kNumericCx, kNumericCy,
            c_host_predicted_uv, nullptr, &c_host_p_c) ||
        !nearVector(asEigen(out.ray_camera), in.bearing, 0.0,
                    "C/D camera ray identity") ||
        !nearScalar(out.host_stamp, in.host_stamp, 0.0, "host_stamp") ||
        !nearScalar(out.depth, expected_depth, 1e-14, "depth z") ||
        !nearScalar(out.depth_host_stamp, in.host_stamp, 0.0,
                    "depth_host_stamp") ||
        !nearScalar(out.u, in.uv.x(), 0.0, "current u passthrough") ||
        !nearScalar(out.v, in.uv.y(), 0.0, "current v passthrough") ||
        out.point_id != static_cast<uint64_t>(in.landmark_id) ||
        out.depth_source != "lio_scan" || !out.depth_valid || !out.valid) {
      std::cerr << "TR-5.2 per-observation field mismatch at index " << i
                << "\n";
      return false;
    }

    const auto d_projected = fast_livo_split::reproject(
        p_w_d, current_uv, model);
    if (!d_projected.valid ||
        !nearVector(d_projected.p_c, c_current_p_c, 2e-12,
                    "C/D current camera direction/point") ||
        !nearScalar(d_projected.uv.x(), c_predicted_uv.x(), 2e-10,
                    "C/D predicted current u") ||
        !nearScalar(d_projected.uv.y(), c_predicted_uv.y(), 2e-10,
                    "C/D predicted current v")) {
      std::cerr << "TR-2.2 C/D current camera projection mismatch at index "
                << i << "\n";
      return false;
    }

    const Eigen::Vector3d p_w_from_c =
        T_wi_host * snapshot.T_i_c * c_host_p_c;
    const Eigen::Vector3d p_i_host_from_c = snapshot.T_i_c * c_host_p_c;
    const Eigen::Vector3d p_i_host_from_d = T_wi_host.inverse() * p_w_d;
    const Eigen::Vector3d p_i_current_from_c =
        snapshot.T_i_c * c_current_p_c;
    const Eigen::Vector3d p_i_current_from_d =
        snapshot.T_w_i.inverse() * p_w_d;
    if (!nearVector(p_w_d, p_w_from_c, 2e-12, "C/D world point") ||
        !nearVector(p_i_host_from_d, p_i_host_from_c, 2e-12,
                    "C/D host IMU direction/point") ||
        !nearVector(p_i_current_from_d, p_i_current_from_c, 2e-12,
                    "C/D current IMU direction/point")) {
      std::cerr << "TR-2.2 C/D world or IMU geometry mismatch at index " << i
                << "\n";
      return false;
    }
  }
  std::cout << "C/D TR-2.2 and TR-5.2 numeric message checks passed\n";
  return true;
}

bool testRetryKeepsSnapshotExtrinsicAndGeneration() {
  using RetryQueue = SnapshotRetryQueue;
  using RetryStore = SnapshotPayloadStore<
      std::shared_ptr<superlivo_c::FactorSnapshot>>;
  using Key = RetryQueue::Key;
  using Process = RetryQueue::ProcessResult;
  using Finish = RetryQueue::FinishResult;
  using Terminal = RetryQueue::Terminal;

  auto original = std::make_shared<superlivo_c::FactorSnapshot>(
      numericCSnapshot());
  auto rays = fromC(*original);
  attachSimulatedLioDepth(rays);

  RetryQueue queue({4, 5.0, 8});
  RetryStore payloads;
  const Key key{original->stamp, original->sequence};
  auto first_claim = queue.beginFirstAttempt(key, 10.0);
  if (!first_claim) return false;
  payloads.put(*first_claim, original);
  auto scheduled = queue.completeProcessing(*first_claim, Process::kNotReady,
                                            10.01);
  payloads.finalize(scheduled);
  auto claims = queue.claim(1);
  if (claims.size() != 1) return false;

  // Simulate a live extrinsic change while the old snapshot is waiting.
  // Metric retries must use the immutable T_i_c stored in their payload.
  Eigen::Isometry3d live_T_ic = original->T_i_c;
  live_T_ic.linear() =
      Eigen::AngleAxisd(0.27, Eigen::Vector3d::UnitY()).toRotationMatrix();
  live_T_ic.translation() = Eigen::Vector3d(0.11, -0.06, 0.08);

  auto old_payload = payloads.acquire(claims[0]);
  if (!old_payload || !*old_payload ||
      !(*old_payload)->T_i_c.matrix().isApprox(original->T_i_c.matrix(), 1e-12) ||
      (*old_payload)->generation != 41 ||
      (*old_payload)->lio_generation != 7) {
    std::cerr << "retry payload lost original extrinsic or C generation\n";
    return false;
  }
  fast_livo_split_msgs::msg::VisualFactor old_factor;
  if (!exportNumericRays(rays, (*old_payload)->T_w_i, numericHostTWi(),
                         (*old_payload)->T_i_c, (*old_payload)->sequence,
                         old_factor) ||
      !nearVector(asEigen(old_factor.observations.front().point_w),
                  Eigen::Vector3d(1.975, 3.0, 0.1), 1e-12,
                  "old retry world point") ||
      !nearVector(fast_livo_split::fromMsg(old_factor.pose_bc).translation(),
                  original->T_i_c.translation(), 1e-12,
                  "old retry original T_ic")) {
    std::cerr << "old retry was mixed with the live extrinsic\n";
    return false;
  }

  const uint64_t old_generation = claims[0].generation;
  auto reset_events = queue.reset();
  payloads.finalize(reset_events);
  if (payloads.acquire(claims[0]).has_value() ||
      queue.completeProcessing(claims[0], Process::kPublished, 10.2)
          .size() != 0 ||
      queue.counters().retry_published != 0) {
    std::cerr << "stale retry claim completed after reset\n";
    return false;
  }

  auto replacement = std::make_shared<superlivo_c::FactorSnapshot>(*original);
  replacement->generation = 42;
  replacement->lio_generation = 8;
  replacement->T_i_c = live_T_ic;
  auto new_claim = queue.beginFirstAttempt(key, 10.2);
  if (!new_claim || old_generation != 0 ||
      queue.generation() != old_generation + 1 ||
      new_claim->generation != old_generation + 1) {
    return false;
  }
  payloads.put(*new_claim, replacement);
  if (payloads.acquire(claims[0]).has_value()) {
    std::cerr << "old claim acquired the same-key new-generation payload\n";
    return false;
  }

  Terminal delayed_old{key, Finish::kReset, 1, 0, old_generation};
  payloads.finalize(delayed_old);
  auto new_payload = payloads.acquire(*new_claim);
  if (!new_payload || !*new_payload ||
      (*new_payload)->generation != 42 ||
      !(*new_payload)->T_i_c.matrix().isApprox(live_T_ic.matrix(), 1e-12) ||
      !payloads.contains(key, new_claim->generation)) {
    std::cerr << "delayed old finalization erased/replaced new-generation "
                 "extrinsic payload\n";
    return false;
  }

  fast_livo_split_msgs::msg::VisualFactor new_factor;
  if (!exportNumericRays(rays, (*new_payload)->T_w_i, numericHostTWi(),
                         (*new_payload)->T_i_c, (*new_payload)->sequence,
                         new_factor)) {
    std::cerr << "new extrinsic conversion failed\n";
    return false;
  }
  const Eigen::Vector3d new_p_w =
      asEigen(new_factor.observations.front().point_w);
  if (!nearVector(new_p_w,
                  Eigen::Vector3d(2.235, 1.2033282518765303,
                                  3.7388799793414034),
                  1e-12, "new extrinsic world point")) {
    std::cerr << "new conversion did not use the new extrinsic\n";
    return false;
  }
  if (!nearVector(fast_livo_split::fromMsg(new_factor.pose_bc).translation(),
                  live_T_ic.translation(), 1e-12, "new retry T_ic")) {
    return false;
  }

  std::cout << "C retry extrinsic/generation isolation checks passed\n";
  return true;
}

#endif  // VFA_HAS_C

bool testRealSnapshots() {
#ifdef VFA_HAS_A
  superlivo_a::FactorSnapshot as;
  as.valid = true;
  as.stamp = 30.0;
  as.exposure_stamp = 30.1;
  as.sequence = 9;
  for (int i = 0; i < 4; ++i) {
    superlivo_a::FactorObservation in;
    in.feature_id = 700 + i;
    in.p_world = Eigen::Vector3d(i * 0.1, 0.2, 5.0);
    in.uv = Eigen::Vector2d(300 + i, 240);
    in.variance = 1.5 + i;
    in.weight = 0.25 + i * 0.1;
    in.valid = i != 3;
    as.observations.push_back(in);
  }
  const auto a_mapped = visual_factor_adapters::fromA(as);
  if (a_mapped.size() != 4 || a_mapped[1].id != 701 ||
      a_mapped[1].host_stamp != 30.1 || a_mapped[1].anchor_stamp != 30.1 ||
      a_mapped[1].variance != 2.5 ||
      std::abs(a_mapped[1].weight - 0.35) > 1e-12 || !a_mapped[1].valid ||
      a_mapped[3].valid) {
    std::cerr << "fromA lost observation fields\n";
    return false;
  }
  as.fx = 646.7;
  as.fy = 646.6;
  as.cx = 313.4;
  as.cy = 261.2;
  as.quality = 0.75;
  as.T_wl_raw = Eigen::Matrix4d::Identity();
  as.T_lc = Eigen::Matrix4d::Identity();
  const auto a_factor = visual_factor_adapters::factorFromA(
      as, 41, 30.05, 77, as.quality, 0.2, 1);
  if (a_factor.lio_sequence != 41 || a_factor.sequence != 77 ||
      a_factor.host_pose_time != 30.05 ||
      a_factor.image_capture_time != 30.1 ||
      a_factor.image_header_stamp != 30.0 ||
      a_factor.source != "a-world-points") {
    std::cerr << "A factor confused A snapshot/LIO/publication sequence\n";
    return false;
  }
  as.valid = false;
  const auto invalid_a = visual_factor_adapters::fromA(as);
  for (const auto& o : invalid_a) {
    if (o.valid) {
      std::cerr << "invalid A snapshot produced valid world observation\n";
      return false;
    }
  }
#endif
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
    in.bearing = Eigen::Vector3d((i - 4) * 0.05, 0.0, 1.0).normalized();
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

  // Metric rho is accepted only for a metric-anchored snapshot, even when the
  // legacy unverified-VIO fallback is disabled. Check actual world geometry:
  // T_wi translates x=2 and T_ic translates z=0.5; p_c=(0,0,2) => p_w=(2,0,2.5).
  superlivo_c::FactorSnapshot metric_cs;
  metric_cs.stamp = 10.0;
  metric_cs.tracking_valid = true;
  metric_cs.metric_anchored = true;
  for (int i = 0; i < 9; ++i) {
    superlivo_c::ReprojectionObservation in;
    in.stamp = 10.0;
    in.host_stamp = 10.0;
    in.uv = {100.0 + i, 200.0};
    in.bearing = Eigen::Vector3d::UnitZ();
    in.rho = 0.5;
    in.quality = -1.0;
    in.scale_valid = true;
    in.depth_valid = true;
    metric_cs.observations.push_back(in);
  }
  auto metric_rays = visual_factor_adapters::fromC(metric_cs);
  for (auto& ray : metric_rays) ray.depth_valid = false;
  Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
  T_wi.translation().x() = 2.0;
  Eigen::Isometry3d T_ic = Eigen::Isometry3d::Identity();
  T_ic.translation().z() = 0.5;
  const std::vector<std::pair<double, Eigen::Isometry3d>> metric_history{
      {9.9, T_wi}, {10.0, T_wi}, {10.1, T_wi}};
  fast_livo_split_msgs::msg::VisualFactor metric_factor;
  const bool metric_export_ok = visual_factor_adapters::fromHostRays(
      10.0, metric_rays, T_wi, T_ic, metric_history, 700, 700, 640, 512,
      metric_factor, 0.2, 8, 44, false);
  if (!metric_export_ok || metric_factor.observations.size() != 9) {
    std::cerr << "valid metric rho was rejected without VIO fallback: ok="
              << metric_export_ok << " n=" << metric_factor.observations.size()
              << " rays=" << metric_rays.size() << "\n";
    for (const auto& ray : metric_rays) {
      std::cerr << "ray valid=" << ray.valid << " depth=" << ray.depth_valid
                << " metric=" << ray.metric_rho_valid << " rho=" << ray.rho
                << " host=" << ray.host_stamp << " q=" << ray.quality << "\n";
    }
    return false;
  }
  const auto& p = metric_factor.observations[0].point_w;
  if (std::abs(p.x - 2.0) > 1e-10 || std::abs(p.y) > 1e-10 ||
      std::abs(p.z - 2.5) > 1e-10 ||
      metric_factor.observations[0].depth_source != "metric_stereo") {
    std::cerr << "metric host/rho world geometry or source mismatch\n";
    return false;
  }
  metric_cs.metric_anchored = false;
  auto legacy_rays = visual_factor_adapters::fromC(metric_cs);
  for (auto& ray : legacy_rays) ray.depth_valid = false;
  fast_livo_split_msgs::msg::VisualFactor legacy_factor;
  if (visual_factor_adapters::fromHostRays(
          10.0, legacy_rays, T_wi, T_ic, metric_history, 700, 700, 640, 512,
          legacy_factor, 0.2, 8, 45, false)) {
    std::cerr << "legacy VIO rho bypassed the explicit diagnostic switch\n";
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
  Eigen::Matrix4d T_wi = Eigen::Matrix4d::Identity();
  T_wi(0, 3) = 10.0;
  Eigen::Matrix4d T_il_prop = Eigen::Matrix4d::Identity();
  T_il_prop(0, 3) = 0.25;
  T_il_prop(1, 3) = -0.1;
  const Eigen::Matrix4d T_wl_imu = propagatedLidarPose(T_wi, T_il_prop, "imu");
  if (std::abs(T_wl_imu(0, 3) - 10.25) > 1e-12 ||
      std::abs(T_wl_imu(1, 3) + 0.1) > 1e-12 ||
      !propagatedLidarPose(T_wi, T_il_prop, "lidar").isApprox(T_wi)) {
    std::cerr << "IMU/LiDAR propagation frame mapping failed\n";
    return EXIT_FAILURE;
  }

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
  if (b.observations.size() != 4 || b.observations[2].point_w.z != 3.0 ||
      b.source != "b-world-points")
    return EXIT_FAILURE;

  // A uses the same fixed-world-point schema, but must retain its own source
  // and exact per-observation fields/timestamps. Non-unit extrinsics are not
  // converted or hidden in the adapter.
  std::vector<WorldObservation> a_obs;
  for (int i = 0; i < 3; ++i) {
    WorldObservation o;
    o.id = 900 + i;
    o.host_stamp = 20.25 + i * 0.001;
    o.p_w = Eigen::Vector3d(1.5 + i, -0.2, 4.0);
    o.uv = Eigen::Vector2d(320.0 + i, 240.0 - i);
    o.variance = 2.25 + i;
    o.weight = 0.375 + i;
    o.anchor_stamp = 20.25;
    o.valid = i != 2;
    if (i == 1) o.p_w.x() = std::numeric_limits<double>::quiet_NaN();
    a_obs.push_back(o);
  }
  Eigen::Isometry3d a_T_wl = Eigen::Isometry3d::Identity();
  a_T_wl.linear() = Eigen::AngleAxisd(0.21, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  a_T_wl.translation() = Eigen::Vector3d(1.2, -0.4, 0.15);
  Eigen::Isometry3d a_T_lc = Eigen::Isometry3d::Identity();
  a_T_lc.linear() = Eigen::AngleAxisd(-0.43, Eigen::Vector3d::UnitY()).toRotationMatrix();
  a_T_lc.translation() = Eigen::Vector3d(0.07, -0.03, 0.025);
  auto af = fromWorldObservations(
      20.35, a_obs, a_T_wl, a_T_lc, 646.7, 646.6, 313.4, 261.2, 0.75,
      0.2, 1, 77, "a-world-points");
  if (af.source != "a-world-points" || af.kind != af.KIND_REPROJECTION_M ||
      af.body_frame != "lidar" || af.sequence != 77 || af.stamp != 20.35 ||
      af.image_capture_time != 20.35 || af.min_observations != 1 ||
      std::abs(af.fx - 646.7) > 1e-12 ||
      (fast_livo_split::fromMsg(af.pose_wb).matrix() - a_T_wl.matrix())
          .cwiseAbs().maxCoeff() > 1e-12 ||
      (fast_livo_split::fromMsg(af.pose_bc).matrix() - a_T_lc.matrix())
          .cwiseAbs().maxCoeff() > 1e-12 ||
      af.observations.size() != 3 || !af.observations[0].valid ||
      af.observations[1].valid || af.observations[2].valid ||
      af.observations[0].point_id != 900 ||
      af.observations[0].host_stamp != 20.25 ||
      af.observations[0].stamp != 20.25 ||
      af.observations[0].variance != 2.25 ||
      af.observations[0].weight != 0.375) {
    std::cerr << "A world observation mapping/source/timestamps mismatch\n";
    return EXIT_FAILURE;
  }
  const Eigen::Vector3d a_p_c = a_T_lc.inverse() * a_T_wl.inverse() *
      Eigen::Vector3d(a_obs[0].p_w);
  const double expected_u = 646.7 * a_p_c.x() / a_p_c.z() + 313.4;
  if (!std::isfinite(expected_u) ||
      std::abs(af.observations[0].u - a_obs[0].uv.x()) > 1e-12) {
    std::cerr << "A observation pixels must remain original measurements\n";
    return EXIT_FAILURE;
  }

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

#ifdef VFA_HAS_C
  if (!testCHostRayMessageContract()) return EXIT_FAILURE;
  if (!testRetryKeepsSnapshotExtrinsicAndGeneration()) return EXIT_FAILURE;
#endif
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
