#include <cmath>
#include <iostream>
#include <vector>

#include <Eigen/Geometry>
#include <Eigen/LU>

#include "super_livo_visual_b/constraint/lidar_visual_constraint.hpp"

namespace {

using superlivo_b::FeatureObservation;
using superlivo_b::FeatureTrack;
using superlivo_b::LidarVisualConstraint;

FeatureTrack makeTrack(int id, double u, double stamp) {
  FeatureTrack track;
  track.id = id;
  track.valid = true;
  FeatureObservation observation;
  observation.stamp = stamp;
  observation.pixel = {u, 240.0};
  observation.T_wc = Eigen::Matrix4d::Identity();
  track.observations.push_back(observation);
  return track;
}

LidarVisualConstraint::Options options() {
  LidarVisualConstraint::Options o;
  o.fx = o.fy = 100.0;
  o.cx = 320.0;
  o.cy = 240.0;
  o.image_width = 640;
  o.image_height = 480;
  o.pixel_radius = 3;
  o.min_constraints = 1;
  o.max_pixel_error = 8.0;
  o.max_pixel_error_anchored = 60.0;
  o.mismatch_pixel_error = 12.0;
  o.mismatch_streak = 3;
  o.mismatch_variance_scale = 4.0;
  o.anchor_keep_sec = 100.0;
  return o;
}

bool expectRow(const std::vector<superlivo_b::VisualResidual>& rows,
               std::size_t count, const char* step) {
  if (rows.size() != count) {
    std::cerr << step << ": expected " << count << " rows, got " << rows.size() << "\n";
    return false;
  }
  return true;
}

}  // namespace

int main() {
  const Eigen::Vector3d anchor{0.0, 0.0, 10.0};

  // Observation at the exact projection creates the persistent anchor.
  LidarVisualConstraint constraint(options());
  constraint.setMapPoints({anchor});
  if (!expectRow(constraint.build({makeTrack(7, 320.0, 0.0)}, Eigen::Matrix4d::Identity()),
                 1, "create")) return 1;

  const auto weak1 = constraint.build({makeTrack(7, 340.0, 0.1)}, Eigen::Matrix4d::Identity());
  if (!expectRow(weak1, 1, "mismatch1")) return 1;
  const double weak_variance = weak1.front().variance;

  const auto weak2 = constraint.build({makeTrack(7, 340.0, 0.2)}, Eigen::Matrix4d::Identity());
  if (!expectRow(weak2, 1, "mismatch2")) return 1;
  if (std::abs(weak2.front().variance - weak_variance) > 1e-12) {
    std::cerr << "variance changed between observation-period frames\n";
    return 1;
  }

  const auto isolated = constraint.build({makeTrack(7, 340.0, 0.3)}, Eigen::Matrix4d::Identity());
  if (!expectRow(isolated, 0, "mismatch3-isolated")) return 1;

  // An isolated anchor must not be inherited by a new track through the history grid.
  const auto not_inherited = constraint.build(
      {makeTrack(8, 340.0, 0.4)}, Eigen::Matrix4d::Identity());
  if (!expectRow(not_inherited, 0, "isolated-not-inherited")) return 1;

  // Returning inside the healthy band clears the streak and restores normal variance.
  const auto recovered = constraint.build({makeTrack(7, 320.0, 0.5)}, Eigen::Matrix4d::Identity());
  if (!expectRow(recovered, 1, "recover")) return 1;
  const auto healthy = constraint.build({makeTrack(7, 320.0, 0.6)}, Eigen::Matrix4d::Identity());
  if (!expectRow(healthy, 1, "healthy-after-recover")) return 1;
  if (healthy.front().variance >= weak_variance) {
    std::cerr << "healthy observation did not restore variance\n";
    return 1;
  }

  // Disabling the state machine preserves the old wide-gate behavior and variance.
  auto legacy_options = options();
  legacy_options.mismatch_pixel_error = 0.0;
  LidarVisualConstraint legacy(legacy_options);
  legacy.setMapPoints({anchor});
  if (!expectRow(legacy.build({makeTrack(9, 320.0, 0.0)}, Eigen::Matrix4d::Identity()),
                 1, "legacy-create")) return 1;
  const auto legacy_bad = legacy.build({makeTrack(9, 340.0, 0.1)}, Eigen::Matrix4d::Identity());
  if (!expectRow(legacy_bad, 1, "legacy-bad1")) return 1;
  for (int k = 2; k <= 5; ++k) {
    const auto rows = legacy.build(
        {makeTrack(9, 340.0, 0.1 * k)}, Eigen::Matrix4d::Identity());
    if (!expectRow(rows, 1, "legacy-bad-loop")) return 1;
  }
  if (std::abs(legacy_bad.front().variance - weak_variance / 4.0) > 1e-12) {
    std::cerr << "legacy variance differs from unscaled measurement model\n";
    return 1;
  }

  // A coherent frame-wide mismatch is protected as a possible pose/time fault.
  LidarVisualConstraint global_constraint(options());
  global_constraint.setMapPoints({anchor});
  std::vector<FeatureTrack> frame;
  for (int id = 0; id < 10; ++id) {
    frame.push_back(makeTrack(100 + id, 320.0, 0.0));
  }
  if (!expectRow(global_constraint.build(frame, Eigen::Matrix4d::Identity()), 10,
                 "global-create")) return 1;
  frame.clear();
  for (int id = 0; id < 10; ++id) {
    frame.push_back(makeTrack(100 + id, 340.0, 0.1));
  }
  for (int k = 0; k < 5; ++k) {
    auto rows = global_constraint.build(frame, Eigen::Matrix4d::Identity());
    if (!expectRow(rows, 10, "global-protect")) return 1;
    for (const auto& row : rows) {
      if (row.variance > options().sigma_pix * options().sigma_pix + 100.0) {
        std::cerr << "global mismatch was wrongly downweighted\n";
        return 1;
      }
    }
  }

  // Recovery: the stale anchor is wrong, while a different world point is
  // consistently observed from translating cameras. The current observation
  // is holdout-only and must not enter the DLT fit.
  auto recovery_options = options();
  recovery_options.recover_isolated_anchors = true;
  recovery_options.recovery_min_observations = 4;
  LidarVisualConstraint recovery(recovery_options);
  const Eigen::Vector3d true_point{0.0, 0.0, 8.0};
  const Eigen::Vector3d stale_point{2.0, 0.0, 8.0};
  recovery.setMapPoints({stale_point});

  auto poseAt = [](double t) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 3) = 0.25 * t;
    return T;
  };
  auto pixelAt = [&](double t) {
    const Eigen::Vector4d p_c = poseAt(t).inverse() * true_point.homogeneous();
    return Eigen::Vector2d(100.0 * p_c.x() / p_c.z() + 320.0,
                           100.0 * p_c.y() / p_c.z() + 240.0);
  };
  auto observationAt = [&](int id, double t) {
    FeatureObservation observation;
    observation.stamp = t;
    observation.T_wc = poseAt(t);
    observation.pixel = pixelAt(t);
    return observation;
  };
  auto currentTrack = [&](int id, double t) {
    FeatureTrack track;
    track.id = id;
    track.valid = true;
    track.observations.push_back(observationAt(id, t));
    return track;
  };

  // t=0 creates the stale persistent anchor; consistent observations of the
  // true point at t=1..3 isolate it.
  auto seedAndIsolate = [&](LidarVisualConstraint& constraint, int id) {
    for (double t = 0.0; t <= 3.0; t += 1.0) {
      auto track = currentTrack(id, t);
      if (t == 0.0) track.observations.back().pixel = {345.0, 240.0};
      constraint.build({track}, poseAt(t));
    }
  };
  seedAndIsolate(recovery, 77);

  std::unordered_map<int, FeatureTrack> history;
  FeatureTrack& history_track = history[77];
  history_track.id = 77;
  for (double t = 0.0; t <= 5.0; t += 1.0) {
    history_track.observations.push_back(observationAt(77, t));
  }
  const auto recovered_rows = recovery.build(
      {currentTrack(77, 5.0)}, poseAt(5.0), history);
  if (!expectRow(recovered_rows, 1, "recovery-holdout")) return 1;
  if (recovered_rows.front().anchor_source != 4) {
    std::cerr << "recovered anchor was not marked source=4\n";
    return 1;
  }
  if ((recovered_rows.front().p_world - true_point).norm() > 0.05) {
    std::cerr << "recovered point differs from geometric point\n";
    return 1;
  }
  if (recovered_rows.front().variance <= weak_variance) {
    std::cerr << "recovered anchor did not retain extra uncertainty\n";
    return 1;
  }

  // A bad current holdout must reject even though the past fit is good.
  LidarVisualConstraint bad_holdout(recovery_options);
  bad_holdout.setMapPoints({stale_point});
  seedAndIsolate(bad_holdout, 78);
  auto bad_history = history;
  bad_history[78] = history_track;
  bad_history[78].id = 78;
  bad_history[78].observations.clear();
  for (double t = 0.0; t <= 5.0; t += 1.0) {
    auto obs = observationAt(78, t);
    if (t == 5.0) obs.pixel.x() += 40.0;
    bad_history[78].observations.push_back(obs);
  }
  auto bad_current = currentTrack(78, 5.0);
  bad_current.observations.back().pixel.x() += 40.0;
  const auto rejected = bad_holdout.build({bad_current}, poseAt(5.0), bad_history);
  if (!rejected.empty()) {
    std::cerr << "recovery accepted an inconsistent current holdout\n";
    return 1;
  }

  // The feature-history argument alone must not enable recovery by default.
  LidarVisualConstraint recovery_off(options());
  recovery_off.setMapPoints({stale_point});
  seedAndIsolate(recovery_off, 79);
  auto off_history = history;
  off_history[79] = history_track;
  off_history[79].id = 79;
  const auto still_isolated = recovery_off.build(
      {currentTrack(79, 5.0)}, poseAt(5.0), off_history);
  if (!still_isolated.empty()) {
    std::cerr << "recovery was not disabled by default\n";
    return 1;
  }

  // Unanchored mature tracks use prior-only triangulation plus a current
  // holdout. No map point is needed and the current pixel is not in the fit.
  auto unanchored_options = options();
  unanchored_options.recover_unanchored_tracks = true;
  unanchored_options.recovery_min_observations = 4;
  LidarVisualConstraint unanchored(unanchored_options);
  std::unordered_map<int, FeatureTrack> unanchored_history;
  FeatureTrack prior;
  prior.id = 88;
  for (double t = 0.0; t <= 4.0; t += 1.0) {
    prior.observations.push_back(observationAt(88, t));
  }
  unanchored_history[88] = prior;
  const auto visual_rows = unanchored.build(
      {currentTrack(88, 5.0)}, poseAt(5.0), unanchored_history);
  if (!expectRow(visual_rows, 1, "unanchored-prior-holdout")) return 1;
  if (visual_rows.front().anchor_source != 5 ||
      (visual_rows.front().p_world - true_point).norm() > 0.05) {
    std::cerr << "unanchored recovery source/geometry mismatch\n";
    return 1;
  }
  LidarVisualConstraint bad_unanchored(unanchored_options);
  auto bad_unanchored_history = unanchored_history;
  bad_unanchored_history[88].observations.push_back(observationAt(88, 5.0));
  auto bad_unanchored_current = currentTrack(88, 5.0);
  bad_unanchored_current.observations.back().pixel.x() += 40.0;
  // Keep the history's current observation consistent: helper excludes it.
  const auto bad_visual_rows = bad_unanchored.build(
      {bad_unanchored_current}, poseAt(5.0), bad_unanchored_history);
  if (!bad_visual_rows.empty()) {
    std::cerr << "unanchored recovery accepted a bad current holdout\n";
    return 1;
  }
  LidarVisualConstraint unanchored_off(options());
  const auto disabled_rows = unanchored_off.build(
      {currentTrack(88, 5.0)}, poseAt(5.0), unanchored_history);
  if (!disabled_rows.empty()) {
    std::cerr << "unanchored recovery was not disabled by default\n";
    return 1;
  }

  // Map-anchor refinement: a wrong depth on the initial ray can be refined
  // from prior multi-view observations, with the current frame held out.
  auto refine_options = options();
  refine_options.refine_map_anchors = true;
  refine_options.recovery_min_observations = 4;
  LidarVisualConstraint refine(refine_options);
  const Eigen::Vector3d shallow_point{0.0, 0.0, 4.0};
  refine.setMapPoints({shallow_point});
  if (!expectRow(refine.build({currentTrack(90, 0.0)}, poseAt(0.0)), 1,
                 "refine-seed")) return 1;
  std::unordered_map<int, FeatureTrack> refine_history;
  refine_history[90].id = 90;
  for (double t = 0.0; t <= 6.0; t += 1.0) {
    refine_history[90].observations.push_back(observationAt(90, t));
  }
  const auto refined_rows = refine.build(
      {currentTrack(90, 5.0)}, poseAt(5.0), refine_history);
  if (!expectRow(refined_rows, 1, "map-refine-holdout")) return 1;
  if (refined_rows.front().anchor_source != 6 ||
      (refined_rows.front().p_world - true_point).norm() > 0.05) {
    std::cerr << "map anchor refinement source/geometry mismatch\n";
    return 1;
  }
  const auto refined_again = refine.build(
      {currentTrack(90, 6.0)}, poseAt(6.0), refine_history);
  if (!expectRow(refined_again, 1, "map-refine-next") ||
      refined_again.front().anchor_source != 1) {
    std::cerr << "map anchor was refined more than once or lost persistence\n";
    return 1;
  }

  // Default-off keeps the original map point and source=1.
  LidarVisualConstraint refine_off(options());
  refine_off.setMapPoints({shallow_point});
  refine_off.build({currentTrack(91, 0.0)}, poseAt(0.0));
  auto off_refine_history = refine_history;
  off_refine_history[91] = refine_history[90];
  off_refine_history[91].id = 91;
  const auto off_rows = refine_off.build(
      {currentTrack(91, 5.0)}, poseAt(5.0), off_refine_history);
  if (!expectRow(off_rows, 1, "map-refine-off") ||
      off_rows.front().anchor_source != 1 ||
      (off_rows.front().p_world - shallow_point).norm() > 1e-9) {
    std::cerr << "map refinement changed default behavior\n";
    return 1;
  }

  // A bad current holdout and an inconsistent early history both reject.
  LidarVisualConstraint bad_refine(refine_options);
  bad_refine.setMapPoints({shallow_point});
  bad_refine.build({currentTrack(92, 0.0)}, poseAt(0.0));
  auto bad_refine_history = refine_history;
  bad_refine_history[92] = refine_history[90];
  bad_refine_history[92].id = 92;
  auto bad_refine_current = currentTrack(92, 5.0);
  bad_refine_current.observations.back().pixel.x() += 40.0;
  const auto bad_refine_rows = bad_refine.build(
      {bad_refine_current}, poseAt(5.0), bad_refine_history);
  if (!expectRow(bad_refine_rows, 1, "map-refine-bad-holdout") ||
      bad_refine_rows.front().anchor_source == 6) {
    std::cerr << "map refinement accepted a bad current holdout\n";
    return 1;
  }
  LidarVisualConstraint inconsistent_refine(refine_options);
  inconsistent_refine.setMapPoints({shallow_point});
  inconsistent_refine.build({currentTrack(93, 0.0)}, poseAt(0.0));
  auto inconsistent_history = refine_history;
  inconsistent_history[93] = refine_history[90];
  inconsistent_history[93].id = 93;
  inconsistent_history[93].observations.front().pixel.x() += 30.0;
  const auto inconsistent_rows = inconsistent_refine.build(
      {currentTrack(93, 5.0)}, poseAt(5.0), inconsistent_history);
  if (!expectRow(inconsistent_rows, 1, "map-refine-long-history") ||
      inconsistent_rows.front().anchor_source == 6) {
    std::cerr << "map refinement ignored inconsistent early history\n";
    return 1;
  }

  // Global protection suspends new isolation/downweighting, but an already
  // isolated anchor must not be reintroduced into the ordinary-factor set.
  LidarVisualConstraint isolated_global(options());
  isolated_global.setMapPoints({anchor});
  frame.clear();
  for (int id = 200; id < 210; ++id) {
    frame.push_back(makeTrack(id, 320.0, 0.0));
  }
  if (!expectRow(isolated_global.build(frame, Eigen::Matrix4d::Identity()), 10,
                 "isolated-global-create")) return 1;
  for (double t = 0.1; t <= 0.301; t += 0.1) {
    frame.clear();
    for (int id = 200; id < 210; ++id) {
      frame.push_back(makeTrack(id, id == 200 ? 340.0 : 320.0, t));
    }
    isolated_global.build(frame, Eigen::Matrix4d::Identity());
  }
  frame.clear();
  for (int id = 200; id < 210; ++id) {
    frame.push_back(makeTrack(id, 340.0, 0.4));
  }
  const auto global_rows = isolated_global.build(frame, Eigen::Matrix4d::Identity());
  if (!expectRow(global_rows, 9, "isolated-stays-out-of-global")) return 1;
  for (const auto& row : global_rows) {
    if (row.feature_id == 200) {
      std::cerr << "isolated anchor reintroduced by global protection\n";
      return 1;
    }
  }

  std::cout << "anchor mismatch tests passed\n";
  return 0;
}
