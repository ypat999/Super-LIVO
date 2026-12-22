#include <cmath>

#include <gtest/gtest.h>

#include "super_livo_mapping_e/frontend/metric_depth_prior.hpp"

using namespace super_livo_mapping_e;

namespace {

struct Fixture {
  Calibration cal;
  std::vector<KeyFrameState> states;
  Dataset dataset;
  BaInput input;

  Fixture() {
    cal.T_il = Pose3d::Identity();
    cal.T_ic = Pose3d::Identity();
    cal.camera.fx = 500.0;
    cal.camera.fy = 500.0;
    cal.camera.cx = 320.0;
    cal.camera.cy = 240.0;
    cal.camera.width = 640;
    cal.camera.height = 480;
    cal.camera.intrinsics_known = true;
    cal.camera.images_undistorted = true;
    for (int k = 0; k < 2; ++k) {
      KeyFrameState state;
      state.id = k;
      state.stamp = 100.0 + k;
      state.T_wi = Pose3d::Identity();
      state.T_wi.translation() = Vector3d(k * 0.2, 0.0, 0.0);
      state.fixed = k == 0;
      states.push_back(state);
      input.states.push_back(state);
    }
    input.landmarks.push_back(makeLandmark());
  }

  static VisualLandmark makeLandmark() {
    VisualLandmark lm;
    lm.id = 7;
    // Deliberately wrong: association must not silently move the landmark.
    lm.p_w = Vector3d(9.0, 9.0, 2.0);
    for (int k = 0; k < 2; ++k) {
      VisualObservation obs;
      obs.kf = k;
      obs.stamp = 100.0 + k;
      obs.has_stamp = true;
      obs.train = true;
      const double x = (k == 0 ? 0.0 : -0.2) / 6.0;
      obs.uv = Vector2d(320.0 + 500.0 * x, 240.0);
      lm.observations.push_back(obs);
    }
    return lm;
  }

  void addSurface(double depth0 = 6.0, double depth1 = 6.2) {
    dataset.scans.clear();
    for (int k = 0; k < 2; ++k) {
      RawScan scan;
      scan.scan_id = k;
      scan.header_stamp = 100.0 + k;
      const double depth = k == 0 ? depth0 : depth1;
      // Three points per view make a local depth cluster, all at the same ray
      // neighborhood but with distinct source IDs.
      for (int j = 0; j < 3; ++j) {
        LidarPoint p;
        p.stamp = scan.header_stamp;
        p.point_index = j;
        p.p_l = Vector3d(-0.2 * k + (j - 1) * 0.002, 0.0, depth);
        scan.points.push_back(p);
      }
      dataset.scans.push_back(scan);
    }
  }
};

TEST(MetricDepthPrior, AttachesTwoViewConsensusWithoutMovingLandmark) {
  Fixture f;
  f.addSurface();
  TrajectoryEvaluator trajectory(f.states);
  const Vector3d old_p = f.input.landmarks[0].p_w;
  const auto report = attachMetricDepthPriors(&f.input, f.dataset, trajectory, f.cal);
  ASSERT_EQ(report.attached_priors, 1u);
  ASSERT_EQ(report.accepted_landmarks, 1u);
  EXPECT_EQ(f.input.landmarks[0].metric_depth_kf, 0);
  // Both scans project into each reference view. Their 6.0/6.2 m samples are
  // one consensus cluster under the 0.34 m gate, so six points have median 6.1.
  EXPECT_NEAR(f.input.landmarks[0].metric_depth_m, 6.1, 1e-9);
  EXPECT_NEAR(f.input.landmarks[0].metric_depth_sigma_m, 0.5, 1e-9);
  EXPECT_EQ(report.landmarks[0].views[0].support, 6);
  EXPECT_TRUE(f.input.landmarks[0].p_w.isApprox(old_p));
  EXPECT_EQ(report.landmarks[0].views.size(), 2u);
  const nlohmann::json j = metricDepthPriorJson(report);
  EXPECT_EQ(j["counts"]["attached_priors"], 1);
  EXPECT_FALSE(j["options"]["holdout_used"].get<bool>());
}

TEST(MetricDepthPrior, RejectsWorldDisagreementAndClearsOldPrior) {
  Fixture f;
  f.addSurface(6.0, 12.0);
  f.input.landmarks[0].has_metric_depth_prior = true;
  f.input.landmarks[0].metric_depth_kf = 1;
  f.input.landmarks[0].metric_depth_m = 8.0;
  TrajectoryEvaluator trajectory(f.states);
  const auto report = attachMetricDepthPriors(&f.input, f.dataset, trajectory, f.cal);
  EXPECT_EQ(report.attached_priors, 0u);
  EXPECT_EQ(report.rejected_multiview, 1u);
  EXPECT_EQ(report.preexisting_priors_replaced, 1u);
  EXPECT_FALSE(f.input.landmarks[0].has_metric_depth_prior);
  EXPECT_EQ(f.input.landmarks[0].metric_depth_kf, kInvalidId);
}

TEST(MetricDepthPrior, HoldoutOnlyNeverGeneratesHypothesis) {
  Fixture f;
  f.addSurface();
  auto& observations = f.input.landmarks[0].observations;
  observations[0].train = false;
  observations[1].train = false;
  VisualObservation holdout;
  holdout.kf = kInvalidId;
  holdout.train = false;
  holdout.held_out_frame = true;
  holdout.uv = observations[0].uv;
  observations.push_back(holdout);
  TrajectoryEvaluator trajectory(f.states);
  const auto report = attachMetricDepthPriors(&f.input, f.dataset, trajectory, f.cal);
  EXPECT_EQ(report.candidate_landmarks, 0u);
  EXPECT_EQ(report.candidate_training_observations, 0u);
  EXPECT_EQ(report.attached_priors, 0u);
}

TEST(MetricDepthPrior, RangeAndTrajectoryFailuresAreCountedNotSilent) {
  Fixture f;
  f.addSurface();
  f.dataset.scans[0].points[0].p_l.x() = 200.0;
  f.dataset.scans[1].header_stamp = 200.0;
  for (auto& p : f.dataset.scans[1].points) p.stamp = 200.0;
  TrajectoryEvaluator trajectory(f.states);
  const auto report = attachMetricDepthPriors(&f.input, f.dataset, trajectory, f.cal);
  EXPECT_EQ(report.range_rejected_points, 1u);
  EXPECT_EQ(report.trajectory_rejected_points, 3u);
  EXPECT_GE(report.trajectory_gap_points + report.trajectory_after_end_points +
            report.trajectory_other_failure_points, 1u);
}

}  // namespace
