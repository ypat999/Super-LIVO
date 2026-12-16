#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>

#include "super_livo_visual_a/combo/visual_factor_snapshot.hpp"
#include "super_livo_visual_a/constraint/depth_association.hpp"
#include "super_livo_visual_a/constraint/reprojection_constraint.hpp"
#include "super_livo_visual_a/frontend/klt_frontend.hpp"

using superlivo_a::FeatureDepth;
using superlivo_a::FeatureObs;
using superlivo_a::VisualResidualBlock;

namespace {

std::vector<superlivo_a::LidarWorldPoint> worldPoints(
    const std::vector<Eigen::Vector3d>& xyz) {
  std::vector<superlivo_a::LidarWorldPoint> out;
  out.reserve(xyz.size());
  for (const auto& p : xyz) {
    superlivo_a::LidarWorldPoint point;
    point.xyz = p;
    out.push_back(point);
  }
  return out;
}

Eigen::Matrix4d pose(double rx, double ry, double rz, const Eigen::Vector3d& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(rx, Eigen::Vector3d::UnitX()) *
                Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(rz, Eigen::Vector3d::UnitZ()))
                   .toRotationMatrix();
  T.translation() = p;
  return T.matrix();
}

}  // namespace

#define CHECK(cond)                                                           \
  do {                                                                        \
    if (!(cond)) {                                                            \
      std::cerr << "CHECK failed at line " << __LINE__ << ": " #cond "\n";  \
      return 1;                                                               \
    }                                                                         \
  } while (false)

int main() {
  const Eigen::Matrix4d T_wl = pose(0.11, -0.07, 0.23, {4.0, -2.0, 0.8});
  const Eigen::Matrix4d T_lc = pose(-0.42, 0.31, -1.12, {0.19, -0.08, 0.06});
  const Eigen::Matrix4d T_wc = T_wl * T_lc;
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  constexpr double fx = 646.78472, fy = 646.65775;
  constexpr double cx = 313.456795, cy = 261.399612;

  std::vector<FeatureObs> features;
  std::vector<FeatureDepth> depths;
  std::vector<VisualResidualBlock> blocks;
  // Deliberately reverse depth order and include an untracked depth. The
  // helper must use ids rather than assuming equal vector positions.
  for (int i = 0; i < 6; ++i) {
    const double u = 120.0 + i * 71.0;
    const double v = 100.0 + (i % 3) * 103.0;
    const double z = 3.0 + 0.7 * i;
    const Eigen::Vector3d p_c(z * (u - cx) / fx, z * (v - cy) / fy, z);
    FeatureObs f;
    f.id = 100 + i * 3;
    f.u = static_cast<float>(u);
    f.v = static_cast<float>(v);
    features.push_back(f);

    VisualResidualBlock b;
    b.id = f.id;
    b.weight = 0.5 + 0.1 * i;
    b.variance = 1.25 + 0.25 * i;
    b.valid = true;
    blocks.push_back(b);
  }
  for (int i = 5; i >= 0; --i) {
    const double u = features[i].u;
    const double v = features[i].v;
    const double z = 3.0 + 0.7 * i;
    const Eigen::Vector3d p_c(z * (u - cx) / fx, z * (v - cy) / fy, z);
    FeatureDepth d;
    d.id = features[i].id;
    d.xyz_world = (T_wc * p_c.homogeneous()).head<3>();
    d.depth = p_c.z();
    d.valid = true;
    depths.push_back(d);
  }
  FeatureDepth untracked;
  untracked.id = 999;
  untracked.xyz_world = Eigen::Vector3d::Ones();
  untracked.valid = true;
  depths.insert(depths.begin(), untracked);

  const auto snapshot = superlivo_a::combo::makeFactorSnapshot(
      100.0, 100.1, 42, 0.75, T_wl, T_wl, T_lc, fx, fy, cx, cy, features,
      depths, blocks);
  CHECK(snapshot.valid);
  CHECK(snapshot.sequence == 42);
  CHECK(snapshot.observations.size() == 6);
  CHECK(snapshot.T_wl.isApprox(T_wl, 1e-12));
  CHECK(snapshot.T_lc.isApprox(T_lc, 1e-12));

  double max_px_error = 0.0;
  for (std::size_t i = 0; i < snapshot.observations.size(); ++i) {
    const auto& obs = snapshot.observations[i];
    CHECK(obs.feature_id == features[i].id);
    CHECK(obs.valid);
    CHECK(std::abs(obs.weight - blocks[i].weight) < 1e-12);
    CHECK(std::abs(obs.variance - blocks[i].variance) < 1e-12);
    const Eigen::Vector3d p_c = (T_cw * obs.p_world.homogeneous()).head<3>();
    const double pu = fx * p_c.x() / p_c.z() + cx;
    const double pv = fy * p_c.y() / p_c.z() + cy;
    max_px_error = std::max(max_px_error, std::abs(pu - obs.uv.x()));
    max_px_error = std::max(max_px_error, std::abs(pv - obs.uv.y()));
  }
  CHECK(max_px_error < 1e-6);

  // Invalid depth must invalidate the corresponding observation but preserve
  // the remaining ids. Empty blocks do not constitute a valid factor.
  depths.back().valid = false;  // id=100, because depths were reversed
  const auto invalid_depth_snapshot = superlivo_a::combo::makeFactorSnapshot(
      100.0, 100.1, 43, 0.75, T_wl, T_wl, T_lc, fx, fy, cx, cy, features,
      depths, blocks);
  CHECK(invalid_depth_snapshot.valid);
  CHECK(invalid_depth_snapshot.observations.size() == 5);
  for (const auto& obs : invalid_depth_snapshot.observations) {
    CHECK(obs.feature_id != 100);
  }
  const auto empty_snapshot = superlivo_a::combo::makeFactorSnapshot(
      100.0, 100.1, 44, 0.0, T_wl, T_wl, T_lc, fx, fy, cx, cy, features,
      depths, {});
  CHECK(!empty_snapshot.valid);
  CHECK(empty_snapshot.observations.empty());

  // R4-I2: association provenance must distinguish unqueried sources, true
  // zero candidates, consistency rejection, cache miss/stale/out-of-depth and
  // image-frame anchor age without changing the selected xyz/depth.
  superlivo_a::LidarDepthAssociation::Options depth_opt;
  depth_opt.fx = fx;
  depth_opt.fy = fy;
  depth_opt.cx = cx;
  depth_opt.cy = cy;
  depth_opt.image_width = 640;
  depth_opt.image_height = 520;
  depth_opt.pixel_radius = 2.0;
  depth_opt.search_radius = 0.2;
  depth_opt.min_depth = 0.5;
  depth_opt.max_depth = 80.0;
  depth_opt.max_neighbors = 5;
  depth_opt.anchor_window = 2;
  superlivo_a::LidarDepthAssociation association(depth_opt);

  auto pointAt = [&](const FeatureObs& f, double z, double du = 0.0,
                     double dv = 0.0) -> Eigen::Vector3d {
    const Eigen::Vector3d p_c(z * (f.u + du - cx) / fx,
                              z * (f.v + dv - cy) / fy, z);
    return (T_wc * p_c.homogeneous()).head<3>();
  };

  FeatureObs f0;
  f0.id = 700;
  f0.u = 300.0F;
  f0.v = 240.0F;
  std::vector<Eigen::Vector3d> local_points{pointAt(f0, 5.0)};
  std::vector<Eigen::Vector3d> sweep_points{pointAt(f0, 9.0)};
  auto local_world = worldPoints(local_points);
  association.setLocalMap(local_world);
  association.setSweep(worldPoints(sweep_points));
  auto associated = association.associate({f0}, T_wc, true, 100.0);
  CHECK(associated.size() == 1);
  CHECK(associated[0].valid);
  CHECK(associated[0].source == "local_map");
  CHECK(associated[0].candidates_local_map == 1);
  CHECK(associated[0].candidates_sweep == -1);  // not queried after success
  CHECK(associated[0].recent_lookup == -1);
  CHECK(associated[0].anchor_age_frames == 0);
  CHECK(associated[0].anchor_exposure_stamp == 100.0);
  CHECK(associated[0].anchor_age_s == 0.0);

  FeatureObs f1 = f0;
  f1.id = 701;
  local_points.clear();
  local_world.clear();
  sweep_points = {pointAt(f1, 6.0)};
  association.setLocalMap(local_world);
  association.setSweep(worldPoints(sweep_points));
  associated = association.associate({f0, f1}, T_wc, true, 101.0);
  CHECK(associated[1].source == "sweep");
  CHECK(associated[1].candidates_local_map == 0);
  CHECK(associated[1].candidates_sweep == 1);
  CHECK(associated[1].anchor_age_frames == 0);
  // f0 misses and f1 has no map/sweep candidates on frame 3, so f1 uses the
  // anchor cached from frame 2.
  sweep_points.clear();
  association.setSweep(worldPoints(sweep_points));
  associated = association.associate({f0, f1}, T_wc, true, 102.0);
  CHECK(associated[1].source == "recent_anchor");
  CHECK(associated[1].anchor_age_frames == 1);
  CHECK(associated[1].anchor_exposure_stamp == 101.0);
  CHECK(associated[1].anchor_age_s == 1.0);
  CHECK(associated[1].candidates_sweep == 0);
  CHECK(associated[1].recent_lookup == 1);
  CHECK(associated[1].recent_cache_miss == 0);
  CHECK(associated[1].recent_stale == 0);

  FeatureObs f2 = f0;
  f2.id = 702;
  associated = association.associate({f2}, T_wc);
  CHECK(!associated[0].valid);
  CHECK(associated[0].recent_cache_miss == 1);
  CHECK(associated[0].recent_stale == 0);

  // The successful recent lookup at frame 3 refreshes f1 to frame 3. After
  // an empty frame 5, frame 6 sees age 3 > window 2 before cleanup removes it.
  associated = association.associate({}, T_wc);
  associated = association.associate({f1}, T_wc);
  CHECK(!associated[0].valid);
  CHECK(associated[0].recent_stale == 1);
  CHECK(associated[0].recent_cache_miss == 0);

  // Consistency rejection: median depth keeps the nearer point and rejects
  // the distant one, while candidate/rejected counts remain measurable.
  FeatureObs f3 = f0;
  f3.id = 703;
  local_points = {pointAt(f3, 5.0), pointAt(f3, 5.1), pointAt(f3, 8.0)};
  local_world = worldPoints(local_points);
  sweep_points.clear();
  association.setLocalMap(local_world);
  association.setSweep(worldPoints(sweep_points));
  associated = association.associate({f3}, T_wc);
  CHECK(associated[0].source == "local_map");
  CHECK(associated[0].candidates_local_map == 3);
  CHECK(associated[0].consistency_rejected_local_map == 1);

  // A cached anchor behind the camera is an out-of-depth lookup, not a miss.
  superlivo_a::LidarDepthAssociation cache_association(depth_opt);
  std::vector<Eigen::Vector3d> cache_local{pointAt(f0, 5.0)};
  std::vector<Eigen::Vector3d> cache_sweep;
  auto cache_local_world = worldPoints(cache_local);
  cache_association.setLocalMap(cache_local_world);
  cache_association.setSweep(worldPoints(cache_sweep));
  associated = cache_association.associate({f0}, T_wc);
  CHECK(associated[0].source == "local_map");
  const Eigen::Matrix4d flipped = pose(3.141592653589793, 0.0, 0.0, {0, 0, 0});
  cache_local.clear();
  associated = cache_association.associate({f0}, flipped);
  CHECK(!associated[0].valid);
  CHECK(associated[0].recent_out_of_depth == 1);
  CHECK(associated[0].recent_cache_miss == 0);
  CHECK(associated[0].recent_stale == 0);

  // Returned blocks retain source provenance; model variance is explicitly
  // separate from unavailable transported LiDAR normal/covariance.
  superlivo_a::ReprojectionConstraint::Options reproj_opt;
  reproj_opt.fx = fx;
  reproj_opt.fy = fy;
  reproj_opt.cx = cx;
  reproj_opt.cy = cy;
  reproj_opt.min_constraints = 1;
  superlivo_a::ReprojectionConstraint reproj(reproj_opt);
  std::vector<FeatureObs> source_features;
  std::vector<FeatureDepth> source_depths;
  for (int i = 0; i < 3; ++i) {
    FeatureObs f = f0;
    f.id = 800 + i;
    source_features.push_back(f);
    FeatureDepth d;
    d.id = f.id;
    d.valid = true;
    d.source = i == 0 ? "local_map" : (i == 1 ? "sweep" : "recent_anchor");
    d.xyz_world = pointAt(f, 5.0 + i);
    source_depths.push_back(d);
  }
  superlivo_a::ReprojectionBuildStats reproj_stats;
  const auto source_blocks =
      reproj.build(source_features, source_depths, T_wc, &reproj_stats);
  CHECK(source_blocks.size() == 3);
  CHECK(reproj_stats.returned_blocks_local_map == 1);
  CHECK(reproj_stats.returned_blocks_sweep == 1);
  CHECK(reproj_stats.returned_blocks_recent_anchor == 1);
  CHECK(reproj_stats.variance_samples_local_map == 1);
  CHECK(reproj_stats.variance_samples_sweep == 1);
  CHECK(reproj_stats.variance_samples_recent_anchor == 1);
  CHECK(reproj_stats.variance_sum_local_map > 0.0);

  FeatureObs behind_feature = f0;
  behind_feature.id = 810;
  FeatureDepth behind_depth;
  behind_depth.id = behind_feature.id;
  behind_depth.valid = true;
  behind_depth.source = "local_map";
  const Eigen::Vector3d behind_camera{0.0, 0.0, -2.0};
  behind_depth.xyz_world = (T_wc * behind_camera.homogeneous()).head<3>();
  superlivo_a::ReprojectionBuildStats behind_stats;
  const auto behind_blocks =
      reproj.build({behind_feature}, {behind_depth}, T_wc, &behind_stats);
  CHECK(behind_blocks.empty());
  CHECK(behind_stats.behind_camera == 1);
  CHECK(behind_stats.depth_missing == 0);

  auto mature_feature = f0;
  mature_feature.track_age = 9;
  FeatureDepth mature_depth;
  mature_depth.id = mature_feature.id;
  mature_depth.valid = true;
  mature_depth.source = "local_map";
  mature_depth.xyz_world = pointAt(mature_feature, 5.0);
  superlivo_a::ReprojectionConstraint age_reproj = reproj;
  auto age_opt = age_reproj.options();
  age_opt.min_track_age = 10;
  age_reproj = superlivo_a::ReprojectionConstraint(age_opt);
  superlivo_a::ReprojectionBuildStats age_stats;
  const auto young_blocks = age_reproj.build(
      {mature_feature}, {mature_depth}, T_wc, &age_stats);
  CHECK(young_blocks.empty());
  CHECK(age_stats.age_rejected == 1);
  mature_feature.track_age = 10;
  const auto mature_blocks = age_reproj.build(
      {mature_feature}, {mature_depth}, T_wc, &age_stats);
  CHECK(mature_blocks.size() == 1);
  CHECK(age_stats.age_rejected == 0);

  superlivo_a::KltFrontend::Options frontend_opt;
  CHECK(frontend_opt.backend == "klt");
  superlivo_a::KltFrontend default_frontend(frontend_opt);
  CHECK(default_frontend.options().backend == "klt");
  frontend_opt.backend = "invalid";
  bool rejected_backend = false;
  try {
    superlivo_a::KltFrontend invalid_frontend(frontend_opt);
  } catch (const std::invalid_argument&) {
    rejected_backend = true;
  }
  CHECK(rejected_backend);

  frontend_opt = superlivo_a::KltFrontend::Options{};
  frontend_opt.patch_mode = "invalid";
  bool rejected_patch_mode = false;
  try {
    superlivo_a::KltFrontend invalid_patch_frontend(frontend_opt);
  } catch (const std::invalid_argument&) {
    rejected_patch_mode = true;
  }
  CHECK(rejected_patch_mode);

  // A black frame removes all tracks; when the same textured image reappears
  // translated by a few pixels, fixed-patch matching may restore the old IDs.
  cv::Mat texture(240, 320, CV_8UC1);
  cv::RNG rng(12345);
  rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(texture, texture, cv::Size(3, 3), 0.6);
  superlivo_a::KltFrontend::Options patch_opt;
  patch_opt.patch_mode = "reconnect";
  patch_opt.max_features = 80;
  patch_opt.min_distance = 8.0;
  patch_opt.fast_threshold = 10;
  patch_opt.patch_search_radius = 10;
  patch_opt.patch_ncc_threshold = 0.75;
  patch_opt.patch_peak_margin = 0.02;
  superlivo_a::KltFrontend patch_frontend(patch_opt);
  const auto first = patch_frontend.process(texture, 0.0);
  CHECK(first.tracked.size() >= 20);
  const cv::Mat black = cv::Mat::zeros(texture.size(), CV_8UC1);
  const auto missing = patch_frontend.process(black, 0.1);
  CHECK(missing.tracked.empty());
  cv::Mat shifted;
  const cv::Mat translation = (cv::Mat_<double>(2, 3) << 1, 0, 3, 0, 1, 2);
  cv::warpAffine(texture, shifted, translation, texture.size(),
                 cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(127));
  const auto third = patch_frontend.process(shifted, 0.2);
  std::cerr << "synthetic patch: first=" << first.tracked.size()
            << " third=" << third.tracked.size()
            << " attempted=" << third.patch_reconnect_attempted
            << " rejected=" << third.patch_reconnect_rejected
            << " reconnected=" << third.patch_reconnected << '\n';
  CHECK(third.patch_reconnected >= 5);
  CHECK(third.patch_reconnected <= static_cast<int>(third.tracked.size()));
  for (const auto& feature : third.tracked) {
    if (!feature.reconnected) continue;
    CHECK(feature.track_age == 1);
    const auto old = std::find_if(first.tracked.begin(), first.tracked.end(),
                                  [&](const FeatureObs& f) { return f.id == feature.id; });
    CHECK(old != first.tracked.end());
    CHECK(std::hypot(feature.u - old->u - 3.0F,
                     feature.v - old->v - 2.0F) < 1.5F);
  }

  superlivo_a::KltFrontend::Options long_opt;
  long_opt.long_term_fusion = true;
  long_opt.long_term_window = 4;
  long_opt.long_term_weight = 0.5;
  long_opt.max_features = 80;
  long_opt.min_distance = 8.0;
  long_opt.fast_threshold = 10;
  superlivo_a::KltFrontend long_frontend(long_opt);
  int fused_at_reference = 0;
  for (int i = 0; i <= 4; ++i) {
    cv::Mat moved;
    const cv::Mat move = (cv::Mat_<double>(2, 3) << 1, 0, 0.7 * i,
                                                    0, 1, 0.4 * i);
    cv::warpAffine(texture, moved, move, texture.size(), cv::INTER_LINEAR,
                   cv::BORDER_CONSTANT, cv::Scalar(127));
    const auto frame = long_frontend.process(moved, 0.1 * i);
    for (const auto& feature : frame.tracked) {
      CHECK(std::isfinite(feature.u) && std::isfinite(feature.v));
      CHECK(feature.track_age >= 1);
    }
    if (i == 4) {
      fused_at_reference = frame.long_term_fused;
      CHECK(frame.long_term_eligible > 0);
      CHECK(frame.long_term_fused + frame.long_term_rejected ==
            frame.long_term_eligible);
    }
  }
  CHECK(fused_at_reference > 0);

  std::cout << "test_factor_snapshot PASS, max_projection_error_px="
            << max_px_error << " DEPTH_PROVENANCE_PASS FRONTEND_CONFIG_PASS\n";
  return 0;
}
