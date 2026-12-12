#include <cmath>
#include <iostream>
#include <vector>

#include "super_livo_visual_b/constraint/msckf_constraint.hpp"
#include "super_livo_visual_b/feature_map/keyframe_manager.hpp"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAILED: " << message << '\n';
    ++failures;
  }
}

superlivo_b::FeatureObservation observation(double stamp, const Eigen::Matrix4d& T_wc,
                                            const Eigen::Vector2d& pixel) {
  superlivo_b::FeatureObservation obs;
  obs.stamp = stamp;
  obs.T_wc = T_wc;
  obs.pixel = pixel;
  return obs;
}

void testKeyframeEvictionKeepsReferencedTrack() {
  superlivo_b::KeyframeManager::Options options;
  options.max_keyframes = 2;
  superlivo_b::KeyframeManager manager(options);

  superlivo_b::FeatureTrack track;
  track.id = 7;
  track.addObservation(observation(0.0, Eigen::Matrix4d::Identity(), {320.0, 240.0}));
  track.addObservation(observation(1.0, Eigen::Matrix4d::Identity(), {330.0, 240.0}));
  superlivo_b::FeatureTrack recent_orphan;
  recent_orphan.id = 8;
  recent_orphan.addObservation(observation(1.0, Eigen::Matrix4d::Identity(), {320.0, 240.0}));
  superlivo_b::FeatureTrack stale_orphan;
  stale_orphan.id = 9;
  stale_orphan.addObservation(observation(0.2, Eigen::Matrix4d::Identity(), {320.0, 240.0}));
  manager.updateTracks({track, recent_orphan, stale_orphan});

  superlivo_b::VisualKeyframe kf0;
  kf0.id = 0;
  kf0.stamp = 0.0;
  kf0.feature_ids = {7, 8, 9};
  superlivo_b::VisualKeyframe kf1;
  kf1.id = 1;
  kf1.stamp = 1.0;
  kf1.feature_ids = {7};
  superlivo_b::VisualKeyframe kf2;
  kf2.id = 2;
  kf2.stamp = 2.0;
  kf2.feature_ids = {7};

  manager.addKeyframe(kf0);
  manager.addKeyframe(kf1);
  manager.addKeyframe(kf2);  // 淘汰 kf0，但 7 仍被 kf1/kf2 引用。

  expect(manager.keyframes().size() == 2, "keyframe window should be trimmed to two");
  expect(manager.trackPoolStats().num_tracks == 2,
         "referenced and recently observed orphan tracks must survive eviction");
  const auto mature_tracks = manager.constraintTracks(2, 0.0);
  expect(mature_tracks.size() == 1 && mature_tracks.front().id == 7,
         "still-referenced mature track must remain usable");
}

void testCalibratedParallax() {
  superlivo_b::FeatureTrack track;
  track.addObservation(observation(0.0, Eigen::Matrix4d::Identity(), {320.0, 240.0}));
  track.addObservation(observation(1.0, Eigen::Matrix4d::Identity(), {820.0, 240.0}));

  constexpr double fx = 500.0;
  constexpr double fy = 500.0;
  constexpr double cx = 320.0;
  constexpr double cy = 240.0;
  const double calibrated = track.parallaxDeg(fx, fy, cx, cy);
  expect(std::abs(calibrated - 45.0) < 1e-6, "normalized rays should produce 45 degree parallax");

  // 连续切换不同内参时不能复用错误缓存。
  (void)track.parallaxDeg();
  const double calibrated_again = track.parallaxDeg(fx, fy, cx, cy);
  expect(std::abs(calibrated_again - 45.0) < 1e-6,
         "parallax cache must be invalidated by intrinsics change");
}

superlivo_b::FeatureTrack multiViewTrack() {
  Eigen::Matrix4d T_wc1 = Eigen::Matrix4d::Identity();
  T_wc1(0, 3) = 1.0;
  Eigen::Matrix4d T_wc2 = Eigen::Matrix4d::Identity();
  T_wc2(0, 3) = -1.0;

  superlivo_b::FeatureTrack track;
  track.id = 11;
  track.addObservation(observation(0.0, Eigen::Matrix4d::Identity(), {340.0, 230.0}));
  track.addObservation(observation(1.0, T_wc1, {240.0, 230.0}));
  track.addObservation(observation(2.0, T_wc2, {440.0, 230.0}));
  return track;
}

void testTriangulationReprojectionAndDepth() {
  superlivo_b::MsckfConstraint::Options options;
  options.fx = options.fy = 500.0;
  options.cx = 320.0;
  options.cy = 240.0;
  options.min_parallax_deg = 0.1;
  superlivo_b::MsckfConstraint constraint(options);

  const superlivo_b::FeatureTrack good = multiViewTrack();
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  expect(constraint.triangulate(good, xyz), "clean multi-view track should triangulate");
  expect((xyz - Eigen::Vector3d(0.2, -0.1, 5.0)).norm() < 1e-6,
         "triangulated point should match synthetic point");

  superlivo_b::FeatureTrack outlier = good;
  outlier.observations[1].pixel.x() += 20.0;
  expect(!constraint.triangulate(outlier, xyz), "large reprojection residual must be rejected");

  superlivo_b::MsckfConstraint::Options depth_options = options;
  depth_options.max_triangulation_depth_m = 4.0;
  superlivo_b::MsckfConstraint depth_limited(depth_options);
  expect(!depth_limited.triangulate(good, xyz), "depth above configured limit must be rejected");
}

void testBuildUsesCachedInversePosesWithAndWithoutTrim() {
  superlivo_b::MsckfConstraint::Options options;
  options.fx = options.fy = 500.0;
  options.cx = 320.0;
  options.cy = 240.0;
  options.min_observations = 2;
  options.min_parallax_deg = 0.1;
  options.max_triangulation_error_px = 3.0;
  superlivo_b::MsckfConstraint constraint(options);

  superlivo_b::FeatureTrack track;
  track.id = 12;
  for (int i = 0; i < 24; ++i) {
    Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
    T_wc(0, 3) = -0.6 + 0.05 * i;
    const double x = 0.2;
    const double z = 5.0;
    const double p_cx = x - T_wc(0, 3);
    track.addObservation(observation(
        i * 0.1, T_wc,
        {options.fx * p_cx / z + options.cx, options.fy * (-0.1) / z + options.cy}));
  }

  const auto full = constraint.build({track});
  expect(full.valid && full.used_features == 1,
         "uncached-length build should produce one valid track");
  expect(full.H.allFinite() && full.b.allFinite() && full.H.norm() > 0.0,
         "valid track H/b must remain finite and observable");

  options.max_track_length = 8;
  superlivo_b::MsckfConstraint trimmed_constraint(options);
  const auto trimmed = trimmed_constraint.build({track});
  expect(trimmed.valid && trimmed.used_features == 1,
         "trimmed build should reuse cached inverse poses and produce one valid track");
  expect(trimmed.H.allFinite() && trimmed.b.allFinite() && trimmed.H.norm() > 0.0,
         "trimmed H/b must remain finite and observable");
}

}  // namespace

int main() {
  testKeyframeEvictionKeepsReferencedTrack();
  testCalibratedParallax();
  testTriangulationReprojectionAndDepth();
  testBuildUsesCachedInversePosesWithAndWithoutTrim();
  if (failures != 0) {
    std::cerr << failures << " test(s) failed\n";
    return 1;
  }
  std::cout << "feature geometry tests passed\n";
  return 0;
}
