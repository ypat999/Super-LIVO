#pragma once

#include <cstdint>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"
#include "super_livo_mapping_e/reconstruction/optimized_deskew.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace super_livo_mapping_e {

struct ColorObservation {
  std::uint32_t camera_id{0};
  double score{0.0};
  double depth_m{0.0};
  Vector2d uv{Vector2d::Zero()};
  std::uint8_t r{0}, g{0}, b{0};
  bool accepted{false};
  std::string rejection;
};

struct ColorReport {
  std::uint64_t points{0};
  std::uint64_t colored{0};
  std::uint64_t candidates{0};
  std::uint64_t rejected_outside{0};
  std::uint64_t rejected_depth{0};
  std::uint64_t rejected_occlusion{0};
  std::uint64_t rejected_edge{0};
  std::uint64_t rejected_quality{0};
  std::uint64_t rejected_overexposure{0};
  std::uint64_t rejected_underexposure{0};
  std::uint64_t occlusion_supported_candidate_views{0};
  std::uint64_t occlusion_unsupported_candidate_views{0};

  // Final-point outcome counters. These categories are mutually exclusive and
  // partition points that receive neither a normal nor a fallback observation.
  std::uint64_t uncolored_no_pose_or_image{0};
  std::uint64_t uncolored_behind_or_invalid_projection{0};
  std::uint64_t uncolored_outside_no_depth{0};
  std::uint64_t uncolored_depth_no_in_frame{0};
  std::uint64_t uncolored_in_frame_incidence{0};

  std::uint64_t highlight_fallback_colored{0};
  std::uint64_t fallback_edge_colored{0};
  std::uint64_t fallback_overexposed_colored{0};
  std::uint64_t fallback_underexposed_colored{0};
  std::uint64_t consensus_medoid_colored{0};
  std::uint64_t conflict_eligible_points{0};
  std::uint64_t conflict_triggered_points{0};
  std::uint64_t conflict_corrected_points{0};
  double best_median_distance_sum_rgb{0.0};
  double mean_best_median_distance_rgb{0.0};
  double mean_views{0.0};
};

struct ColorPassOptions {
  // When true, images loaded solely as extra pre/post color context are
  // excluded, reproducing the original requested-window primary pass.
  bool requested_time_window_only{false};
};

// Images must be loaded and rectified/raw semantics explicitly match the
// camera model. Datasets with distortion should supply undistorted frames.
ColorReport colorizePoints(std::vector<WorldPoint>* points,
                            const std::vector<CameraFrame>& cameras,
                            const TrajectoryEvaluator& trajectory,
                            const Calibration& calibration,
                            const ReconstructionConfig& config,
                            const std::vector<WorldPoint>* depth_source_points = nullptr,
                            const ColorPassOptions& pass_options = {});

}  // namespace super_livo_mapping_e
