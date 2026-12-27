#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace superlivo_a {

/// One image plus the LIO prior at the actual exposure time. Camera poses are
/// T_world_camera; images must already be rectified to the supplied intrinsics.
struct WindowFrame {
  double stamp{0.0};
  cv::Mat gray;
  /// Independently detected full-image features used by pairwise association.
  std::vector<cv::Point2f> keypoints;
  /// Optional metric depth aligned with keypoints (diagnostic/BA scale anchor).
  std::vector<unsigned char> has_lidar;
  std::vector<Eigen::Vector3d> lidar_world;
  /// Fixed LIO prior used by the pose residual.
  Eigen::Matrix4d T_wc_lio{Eigen::Matrix4d::Identity()};
  /// Last optimized estimate, initialized to T_wc_lio and used as next BA start.
  Eigen::Matrix4d T_wc_estimate{Eigen::Matrix4d::Identity()};
};

struct WindowSeed {
  int klt_id{-1};
  float u{0.0F};
  float v{0.0F};
  bool has_lidar_point{false};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
};

struct WindowTrackObservation {
  int frame_index{0};
  float u{0.0F};
  float v{0.0F};
  /// Index in WindowFrame::keypoints, or -1 for a subpixel LK observation that
  /// was not close enough to the independently detected historical feature.
  int feature_index{-1};
};

struct WindowTrack {
  /// Stable within one optimization window, not a global KLT landmark ID.
  int window_id{0};
  std::vector<WindowTrackObservation> observations;
  /// Optional LiDAR point in world coordinates attached at its source frame.
  bool has_lidar_point{false};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  int lidar_frame{-1};
  /// True when association produced two competing observations in one frame.
  /// Such a track is excluded from BA rather than deduplicated arbitrarily.
  bool ambiguous{false};
  /// True when p_world was initialized from multi-view triangulation.
  bool triangulated{false};
};

struct WindowTrackerStats {
  int frames{0};
  int current_candidates{0};
  int current_detected{0};
  int pairwise_matches{0};
  int feature_associations{0};
  int duplicate_observations_dropped{0};
  int tracks{0};
  int tracks_with_current_and_history{0};
  int observations{0};
  int accepted_observations{0};
  int holdout_observations{0};
  int observation_holdout_count{0};
  int track_holdout_observations{0};
  int track_holdout_tracks{0};
  int rejected_reproj{0};
  int lidar_initialized{0};
  int triangulated{0};
  int optimized_points{0};
  int optimized_poses{0};
  int iterations{0};
  bool solved{false};
  double match_ms{0.0};
  double triangulate_ms{0.0};
  double optimize_ms{0.0};
  double initial_rmse_px{0.0};
  double initial_current_rmse_px{0.0};
  double initial_history_rmse_px{0.0};
  double initial_accepted_rmse_px{0.0};
  double initial_holdout_rmse_px{0.0};
  double initial_track_holdout_rmse_px{0.0};
  double final_rmse_px{0.0};
  double final_holdout_rmse_px{0.0};
  double final_track_holdout_rmse_px{0.0};
  double current_prior_shift_rot_deg{0.0};
  double current_prior_shift_trans_m{0.0};
  double max_history_prior_shift_rot_deg{0.0};
  double max_history_prior_shift_trans_m{0.0};
  std::string message;
};

struct WindowTrackerOptions {
  bool enabled{false};
  int history_frames{10};
  int max_features{150};
  int fast_threshold{20};
  double quality_level{0.01};
  double min_distance{12.0};
  double seed_merge_radius_px{2.0};
  double feature_association_radius_px{3.0};
  int lk_window{21};
  int lk_levels{3};
  double fb_threshold{1.0};
  double max_initial_reproj_error_px{8.0};
  double max_lk_lio_prediction_error_px{15.0};
  double triangulation_reproj_error_px{3.0};
  double min_triangulation_parallax_deg{0.5};
  bool enable_triangulation{false};
  double lidar_point_prior_sigma_m{0.20};
  int min_observations{2};
  int max_iterations{20};
  double huber_delta_px{1.5};
  double focal_prior_sigma_px{1.5};
  double current_prior_sigma_trans_m{0.20};
  double current_prior_sigma_rot_deg{2.0};
  double history_prior_sigma_trans_m{0.05};
  double history_prior_sigma_rot_deg{0.50};
  double max_current_translation_correction_m{0.20};
  double max_current_rotation_correction_deg{2.0};
  double max_history_translation_correction_m{0.20};
  double max_history_rotation_correction_deg{1.0};
  int holdout_modulo{5};
  int min_tracks_for_ba{12};
  int min_lidar_tracks_for_free_pose{4};
};

/// Image-level pairwise LK association and bounded sliding-window BA.
/// This is deliberately independent from KltFrontend's global ID stream and
/// from VisualUpdate/ESKF admission. It is an experimental diagnostic provider.
class WindowMultiviewTracker {
 public:
  explicit WindowMultiviewTracker(WindowTrackerOptions options = {});

  /// Process a new current frame. History is bounded to history_frames+1.
  WindowTrackerStats process(const WindowFrame& current,
                             const std::vector<WindowSeed>& current_seeds,
                             const Eigen::Matrix3d& K,
                             Eigen::Matrix4d& T_wc_optimized);

  /// Optimize already associated tracks over the current history window.
  /// Public for focused mathematical regression tests; normal callers use process().
  WindowTrackerStats optimize(const Eigen::Matrix3d& K);
  void setWindowForTest(const std::vector<WindowFrame>& frames,
                        const std::vector<WindowTrack>& tracks) {
    history_ = frames;
    tracks_ = tracks;
  }

  void reset();
  const std::vector<WindowFrame>& history() const { return history_; }
  const std::vector<WindowTrack>& tracks() const { return tracks_; }

 private:
  WindowTrackerOptions options_;
  std::vector<WindowFrame> history_;
  std::vector<WindowTrack> tracks_;
  std::uint64_t next_window_id_{0};
};

}  // namespace superlivo_a
