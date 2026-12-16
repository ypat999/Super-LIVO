#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct VisualTrackerOptions {
  int max_features = 600;
  double quality_level = 0.01;
  double min_distance = 10.0;
  // OpenCV calcOpticalFlowPyrLK window size and pyramid depth.
  int win = 21;
  int max_level = 3;
  double fb_threshold = 1.0;
  int border_margin = 4;
  int lk_max_iterations = 30;
  double lk_epsilon = 0.01;
  // Detect in every frame after backward-forward rejection. Detection is masked
  // around surviving tracks to keep IDs stable and spatially distributed.
  bool detect_new_features = true;
};

enum class VisualTrackerStatus {
  kOk,
  kEmptyImage,
  kPixelsNotLoaded,
  kUnsupportedImage,
  kInvalidOptions
};

struct VisualTrack {
  LandmarkId id{kInvalidId};
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  Eigen::Vector2d previous_uv{Eigen::Vector2d::Zero()};
  int age{1};
  bool newly_detected{false};
};

struct VisualTrackResult {
  bool ok{false};
  VisualTrackerStatus status{VisualTrackerStatus::kEmptyImage};
  std::string error;
  std::uint64_t frame_id{0};
  Timestamp stamp{0.0};
  std::vector<VisualTrack> tracks;
  std::vector<LandmarkId> lost_ids;
  int newly_detected{0};

  std::size_t size() const { return tracks.size(); }
  bool empty() const { return tracks.empty(); }
};

// Deterministic sparse KLT tracker. It owns only the previous gray image and
// ID state; CameraFrame metadata without pixels is therefore an explicit error.
// Image coordinates are expected to belong to the rectified pinhole image.
class VisualTracker {
 public:
  explicit VisualTracker(VisualTrackerOptions options = {});

  VisualTrackResult track(const CameraFrame& frame, KfId kf = kInvalidId,
                          bool is_keyframe = false);
  VisualTrackResult track(const cv::Mat& gray, std::uint64_t frame_id = 0,
                          Timestamp stamp = 0.0, KfId kf = kInvalidId,
                          bool is_keyframe = false);

  // Alias for pipelines that use process() for every sensor module.
  VisualTrackResult process(const CameraFrame& frame, KfId kf = kInvalidId,
                           bool is_keyframe = false) {
    return track(frame, kf, is_keyframe);
  }

  void reset();

  bool initialized() const { return has_previous_image_; }
  const VisualTrackerOptions& options() const { return options_; }
  const std::vector<VisualTrack>& activeTracks() const { return active_tracks_; }

  // Convert only the current visible tracks to E's keyframe observation type.
  // kf is deliberately separate from CameraFrame::frame_id.
  static std::vector<VisualObservation> toKeyframeObservations(
      KfId kf, const std::vector<VisualTrack>& tracks, bool train = true,
      double weight = 1.0);
  std::vector<VisualObservation> currentKeyframeObservations(
      KfId kf, bool train = true, double weight = 1.0) const;

  // Keyframe history accumulated by track(..., kf, true). Re-marking the same
  // kf replaces that frame's observation instead of appending duplicates.
  const std::unordered_map<LandmarkId, std::vector<VisualObservation>>&
  keyframeHistory() const {
    return keyframe_history_;
  }

  // p_w remains zero/invalid until the caller triangulates and optimizes it.
  std::vector<VisualLandmark> exportVisualLandmarks(
      std::size_t min_keyframe_observations = 2) const;

 private:
  struct StatePoint {
    cv::Point2f uv;
    LandmarkId id{kInvalidId};
    int age{1};
  };

  VisualTrackResult trackImpl(const cv::Mat& gray, std::uint64_t frame_id,
                              Timestamp stamp, KfId kf, bool is_keyframe);
  bool validateOptions(std::string* error) const;
  void recordKeyframe(KfId kf, Timestamp stamp,
                      const std::vector<VisualTrack>& tracks);

  VisualTrackerOptions options_;
  cv::Mat previous_gray_;
  std::vector<StatePoint> previous_points_;
  std::vector<VisualTrack> active_tracks_;
  std::unordered_map<LandmarkId, std::vector<VisualObservation>> keyframe_history_;
  LandmarkId next_id_{0};
  bool has_previous_image_{false};
};

// One pose per observation, in the same order. Observations' kf fields are
// not used for indexing in this overload. T_wi is world<-IMU and
// T_ic is camera<-IMU's inverse convention as in Calibration: T_wc=T_wi*T_ic.
bool triangulateLandmark(const std::vector<Pose3d>& T_wi_poses,
                         const Pose3d& T_ic, const CameraModel& camera,
                         const std::vector<VisualObservation>& observations,
                         Vector3d* p_w, double* mean_reprojection_error_px = nullptr,
                         double min_camera_depth_m = 1e-4);

// Match observation.kf against KeyFrameState::id.
bool triangulateLandmark(const std::vector<KeyFrameState>& states,
                         const Pose3d& T_ic, const CameraModel& camera,
                         const std::vector<VisualObservation>& observations,
                         Vector3d* p_w, double* mean_reprojection_error_px = nullptr,
                         double min_camera_depth_m = 1e-4);

// Match observation.kf directly against a pose map.
bool triangulateLandmark(const std::unordered_map<KfId, Pose3d>& T_wi_by_kf,
                         const Pose3d& T_ic, const CameraModel& camera,
                         const std::vector<VisualObservation>& observations,
                         Vector3d* p_w, double* mean_reprojection_error_px = nullptr,
                         double min_camera_depth_m = 1e-4);

struct TriangulationGeometry {
  // Standard deviation of the point depth along the first camera ray under
  // independent, isotropic 1 px measurements and fixed current poses.
  double depth_sigma_1px_m{std::numeric_limits<double>::quiet_NaN()};
  double baseline_m{std::numeric_limits<double>::quiet_NaN()};
  double angle_deg{std::numeric_limits<double>::quiet_NaN()};
};

// Computes conditioning diagnostics after triangulation. A singular system is
// reported with infinite depth sigma, not silently accepted as precise.
bool analyzeTriangulationGeometry(const std::vector<Pose3d>& T_wi_poses,
                                  const Pose3d& T_ic, const CameraModel& camera,
                                  const Vector3d& p_w,
                                  TriangulationGeometry* geometry);

// Returns the Euclidean norm of predicted-minus-measured pixels, or NaN for
// invalid geometry/input. If residual is non-null it receives the same sign.
double evaluateReprojection(const Pose3d& T_wi, const Pose3d& T_ic,
                            const CameraModel& camera, const Vector3d& p_w,
                            const Vector2d& measured,
                            Vector2d* residual = nullptr);

// Same-order pose vector overload. Returns RMSE over all observations and NaN
// if any observation cannot be evaluated. mean_error_px, when supplied, is
// the arithmetic mean of per-observation Euclidean error norms.
double evaluateReprojection(const std::vector<Pose3d>& T_wi_poses,
                            const Pose3d& T_ic, const CameraModel& camera,
                            const Vector3d& p_w,
                            const std::vector<VisualObservation>& observations,
                            double* mean_error_px = nullptr);

}  // namespace super_livo_mapping_e
