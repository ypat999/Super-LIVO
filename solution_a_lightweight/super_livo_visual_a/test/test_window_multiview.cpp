#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>

#include "super_livo_visual_a/frontend/window_multiview_tracker.hpp"

namespace {

using superlivo_a::WindowFrame;
using superlivo_a::WindowSeed;
using superlivo_a::WindowTrack;
using superlivo_a::WindowTrackerOptions;
using superlivo_a::WindowMultiviewTracker;

const Eigen::Matrix3d K = (Eigen::Matrix3d() << 500.0, 0.0, 320.0,
                                               0.0, 500.0, 240.0,
                                               0.0, 0.0, 1.0).finished();

bool project(const Eigen::Matrix4d& T_wc, const Eigen::Vector3d& p,
             float* u, float* v) {
  const Eigen::Vector3d c = T_wc.block<3, 3>(0, 0).transpose() *
                            (p - T_wc.block<3, 1>(0, 3));
  if (c.z() <= 0.2) return false;
  *u = static_cast<float>(K(0, 0) * c.x() / c.z() + K(0, 2));
  *v = static_cast<float>(K(1, 1) * c.y() / c.z() + K(1, 2));
  return true;
}

int testDisabled() {
  WindowTrackerOptions options;
  options.enabled = false;
  WindowMultiviewTracker tracker(options);
  WindowFrame frame;
  frame.gray = cv::Mat::zeros(480, 640, CV_8UC1);
  frame.T_wc_lio = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d output = Eigen::Matrix4d::Constant(7.0);
  const auto stats = tracker.process(frame, {}, K, output);
  if (stats.solved || stats.message != "disabled") return 1;
  if (!output.isApprox(frame.T_wc_lio)) return 2;
  if (!tracker.history().empty()) return 3;
  return 0;
}

int testBaConverges() {
  WindowTrackerOptions options;
  options.enabled = true;
  options.history_frames = 2;
  options.min_lidar_tracks_for_free_pose = 12;
  options.min_tracks_for_ba = 12;
  options.current_prior_sigma_trans_m = 1.0;
  options.current_prior_sigma_rot_deg = 5.0;
  options.history_prior_sigma_trans_m = 0.001;
  options.history_prior_sigma_rot_deg = 0.01;
  options.max_current_translation_correction_m = 1.0;
  options.max_current_rotation_correction_deg = 10.0;
  options.max_history_translation_correction_m = 1.0;
  options.max_history_rotation_correction_deg = 10.0;
  options.max_initial_reproj_error_px = 100.0;
  options.max_iterations = 60;
  options.holdout_modulo = 0;

  std::vector<WindowFrame> frames(3);
  for (int i = 0; i < 3; ++i) {
    frames[i].T_wc_lio = Eigen::Matrix4d::Identity();
    frames[i].T_wc_lio(0, 3) = 0.1 * i;
    frames[i].T_wc_estimate = frames[i].T_wc_lio;
  }
  const auto truth = frames;
  const Eigen::AngleAxisd perturb(5.0 * M_PI / 180.0, Eigen::Vector3d::UnitY());
  frames[2].T_wc_lio.block<3, 3>(0, 0) =
      perturb.toRotationMatrix() * frames[2].T_wc_lio.block<3, 3>(0, 0);
  frames[2].T_wc_lio(0, 3) += 0.08;
  frames[2].T_wc_estimate = frames[2].T_wc_lio;

  std::vector<WindowTrack> tracks;
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      const Eigen::Vector3d p(-1.5 + x, -1.0 + 0.7 * y, 5.0 + 0.1 * x);
      WindowTrack track;
      track.window_id = static_cast<int>(tracks.size());
      track.has_lidar_point = true;
      track.p_world = p;
      track.lidar_frame = 0;
      for (int f = 0; f < 3; ++f) {
        float u = 0.0F, v = 0.0F;
        if (!project(truth[f].T_wc_lio, p, &u, &v)) return 10;
        track.observations.push_back({f, u, v, -1});
      }
      tracks.push_back(track);
    }
  }

  WindowMultiviewTracker tracker(options);
  tracker.setWindowForTest(frames, tracks);
  const auto stats = tracker.optimize(K);
  if (!stats.solved || stats.message != "ok") {
    std::cerr << "BA failed: " << stats.message << '\n';
    return 11;
  }
  if (stats.final_rmse_px > stats.initial_rmse_px * 0.1) return 12;
  const auto& T = tracker.history().back().T_wc_estimate;
  if (!(T(0, 3) > 0.12 && T(0, 3) < 0.23)) {
    std::cerr << "unexpected x: " << T(0, 3) << '\n';
    return 13;
  }
  const Eigen::AngleAxisd residual(
      T.block<3, 3>(0, 0) * truth[2].T_wc_lio.block<3, 3>(0, 0).transpose());
  if (std::abs(residual.angle()) * 180.0 / M_PI > 1.0) return 14;
  return 0;
}

int testSafetyBound() {
  WindowTrackerOptions options;
  options.min_lidar_tracks_for_free_pose = 1;
  options.min_tracks_for_ba = 1;
  options.max_iterations = 30;
  options.max_current_translation_correction_m = 0.001;
  options.max_current_rotation_correction_deg = 0.01;
  options.current_prior_sigma_trans_m = 1.0;
  options.current_prior_sigma_rot_deg = 5.0;
  options.max_initial_reproj_error_px = 100.0;
  options.holdout_modulo = 0;

  WindowFrame old_frame;
  old_frame.T_wc_lio = Eigen::Matrix4d::Identity();
  old_frame.T_wc_estimate = old_frame.T_wc_lio;
  WindowFrame frame;
  frame.T_wc_lio = Eigen::Matrix4d::Identity();
  frame.T_wc_lio(0, 3) = 0.2;
  frame.T_wc_estimate = frame.T_wc_lio;
  WindowTrack track;
  track.window_id = 1;
  track.has_lidar_point = true;
  track.p_world = Eigen::Vector3d(0.0, 0.0, 5.0);
  track.observations.push_back({0, 320.0F, 240.0F, -1});
  // Inconsistent current observation forces a large correction away from prior.
  track.observations.push_back({1, 350.0F, 240.0F, -1});
  WindowMultiviewTracker tracker(options);
  tracker.setWindowForTest({old_frame, frame}, {track});
  const auto before = tracker.history()[1].T_wc_estimate;
  const auto stats = tracker.optimize(K);
  if (stats.message.find("safety bound") == std::string::npos) return 20;
  if (!tracker.history()[1].T_wc_estimate.isApprox(before)) return 21;
  return 0;
}

int testPairwiseAssociationAndRolling() {
  cv::Mat gray(480, 640, CV_8UC1);
  std::mt19937 rng(11);
  std::normal_distribution<float> noise(128.0F, 50.0F);
  for (int y = 0; y < gray.rows; ++y) {
    for (int x = 0; x < gray.cols; ++x) {
      gray.at<uchar>(y, x) = cv::saturate_cast<uchar>(noise(rng));
    }
  }
  cv::GaussianBlur(gray, gray, {3, 3}, 0);

  WindowTrackerOptions options;
  options.enabled = true;
  options.history_frames = 2;
  options.max_features = 80;
  options.min_distance = 10.0;
  options.min_lidar_tracks_for_free_pose = 1000;  // association-only test
  WindowMultiviewTracker tracker(options);
  std::vector<WindowSeed> seeds;
  Eigen::Matrix4d output = Eigen::Matrix4d::Identity();
  WindowFrame frame;
  frame.gray = gray;
  frame.T_wc_lio = Eigen::Matrix4d::Identity();
  auto first = tracker.process(frame, seeds, K, output);
  if (first.current_detected < 20) return 30;
  auto second = tracker.process(frame, seeds, K, output);
  if (second.pairwise_matches < 10) {
    std::cerr << "pairwise matches: " << second.pairwise_matches << '\n';
    return 31;
  }
  bool found_multi = false;
  for (const auto& track : tracker.tracks()) {
    if (track.observations.size() >= 2) {
      found_multi = true;
      bool current_found = false;
      bool old_found = false;
      for (const auto& obs : track.observations) {
        current_found = current_found || obs.frame_index == 1;
        old_found = old_found || obs.frame_index == 0;
      }
      if (!current_found) return 32;
      if (!old_found) return 33;
      for (std::size_t i = 1; i < track.observations.size(); ++i) {
        if (track.observations[i - 1].frame_index >= track.observations[i].frame_index) {
          return 36;
        }
      }
    }
  }
  if (!found_multi) return 34;
  for (const auto& track : tracker.tracks()) {
    if (track.ambiguous) continue;
    for (std::size_t i = 1; i < track.observations.size(); ++i) {
      if (track.observations[i - 1].frame_index == track.observations[i].frame_index) {
        return 37;
      }
    }
  }
  for (int i = 0; i < 3; ++i) tracker.process(frame, seeds, K, output);
  if (tracker.history().size() != 3) return 35;
  return 0;
}

}  // namespace

int main() {
  const int disabled = testDisabled();
  if (disabled != 0) {
    std::cerr << "testDisabled failed: " << disabled << '\n';
    return 1;
  }
  const int ba = testBaConverges();
  if (ba != 0) {
    std::cerr << "testBaConverges failed: " << ba << '\n';
    return 2;
  }
  const int safety = testSafetyBound();
  if (safety != 0) {
    std::cerr << "testSafetyBound failed: " << safety << '\n';
    return 3;
  }
  const int association = testPairwiseAssociationAndRolling();
  if (association != 0) {
    std::cerr << "testPairwiseAssociationAndRolling failed: " << association << '\n';
    return 4;
  }
  std::cout << "window_multiview tests passed\n";
  return 0;
}
