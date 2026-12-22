#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace super_livo_mapping_e {

struct WorldPoint {
  Vector3d p_w{Vector3d::Zero()};
  Vector3d p_l{Vector3d::Zero()};
  double timestamp{0.0};
  float intensity{0.0F};
  std::uint32_t scan_id{0};
  std::uint32_t point_id{0};
  std::uint8_t r{0}, g{0}, b{0};
  bool has_color{false};
  // Selected real image observation. camera_index is the loaded CameraFrame
  // vector index; negative means no selected view. These fields are metadata
  // only and do not alter the source-preserving PCD layout.
  std::int32_t selected_camera_index{-1};
  std::uint64_t selected_frame_id{0};
  double selected_image_stamp{0.0};
  double selected_u{0.0}, selected_v{0.0}, selected_depth_m{0.0};
  double selected_score{0.0};
  std::uint8_t selection_path{0};  // 1 best, 2 nearest, 3 medoid, 4 fallback
};

struct ReconstructReport {
  std::uint64_t input_points{0};
  std::uint64_t output_points{0};
  std::uint64_t skipped_missing_pose{0};
  std::uint64_t skipped_before_start{0};
  std::uint64_t skipped_after_end{0};
  std::uint64_t skipped_gap{0};
  std::uint64_t skipped_nonfinite{0};
  std::uint64_t skipped_range{0};
  std::uint64_t colored_points{0};
  std::uint64_t trajectory_version{0};
};

// Paired by the original (scan_id, point_id), not by output array position.
// Displacement measures the applied trajectory correction, not map accuracy.
struct SourcePointDeltaReport {
  std::uint64_t initial_points{0};
  std::uint64_t optimized_points{0};
  std::uint64_t common_points{0};
  std::uint64_t initial_only{0};
  std::uint64_t optimized_only{0};
  std::uint64_t timestamp_mismatches{0};
  double displacement_mean_m{0.0};
  double displacement_rmse_m{0.0};
  double displacement_median_m{0.0};
  double displacement_p95_m{0.0};
  double displacement_p99_m{0.0};
  double displacement_max_m{0.0};
  bool same_source_set{false};
};

struct ExternalPcdApplyReport {
  std::string path;
  std::uint64_t source_points{0};
  std::uint64_t external_points{0};
  std::uint64_t matched_points{0};
  std::uint64_t remapped_scan_ids{0};
  std::uint64_t min_source_scan_id{0};
  std::uint64_t max_source_scan_id{0};
  double timestamp_tolerance_s{1e-6};
  bool scan_id_remap_enabled{false};
  bool exact_float_xyz_roundtrip{true};
  // Only populated when explicit scan-ID remapping is requested. Keys are
  // external/global IDs and values are the selected dataset's local IDs.
  std::unordered_map<std::uint32_t, std::uint32_t> scan_id_map;
};

// Replaces world XYZ from a binary source-preserving PCD. Matching uses the
// complete (scan_id, point_id, timestamp) identity, never row position. The
// default remap is identity and therefore requires global scan IDs. For an
// E time-window read whose scan IDs are zero-based local indices, provide the
// explicit global-to-local mapping derived from scan header timestamps.
// Validation is all-or-nothing: the destination is unchanged on any error.
ExternalPcdApplyReport applyExternalSourcePcd(
    const std::string& path, std::vector<WorldPoint>* points,
    const std::unordered_map<std::uint32_t, std::uint32_t>& scan_id_map = {},
    double timestamp_tolerance_s = 1e-6);

// Applies the supplied trajectory version to every raw point. No old world
// coordinates are read and no spatial filtering/dedup is performed.
std::vector<WorldPoint> reconstructWorldPoints(
    const std::vector<RawScan>& scans, const TrajectoryEvaluator& trajectory,
    const Calibration& calibration, const ReconstructionConfig& config,
    ReconstructReport* report = nullptr);

SourcePointDeltaReport compareSourcePointPositions(
    const std::vector<WorldPoint>& initial,
    const std::vector<WorldPoint>& optimized);

// Binary PCD: x y z rgb scan_id point_id timestamp. RGB is the PCL-packed
// float representation. Extra source fields survive a raw PCD reader.
bool writeSourcePcd(const std::string& path, const std::vector<WorldPoint>& points,
                    bool with_color = true, std::string* error = nullptr);

PcdValidation validateSourcePcd(const std::string& path,
                                std::uint64_t expected_source_points = 0);

}  // namespace super_livo_mapping_e
