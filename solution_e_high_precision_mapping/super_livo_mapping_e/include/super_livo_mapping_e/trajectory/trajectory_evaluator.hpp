#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

enum class TrajectoryQueryStatus {
  kOk,
  kBeforeStart,
  kAfterEnd,
  kGap,
  kEmpty,
  kNonFinite
};

struct TrajectoryQueryOptions {
  // Historical TUM exports can have short gaps; E reports kGap above this.
  // A 0.25 s default covers one dropped pose without silently bridging long
  // outages. Batch reconstruction may explicitly use a larger caller value.
  double max_interpolation_gap_s{0.25};
  bool allow_endpoint_extrapolation{true};
  double endpoint_extrapolation_window_s{0.15};
};

class TrajectoryEvaluator {
 public:
  TrajectoryEvaluator() = default;
  explicit TrajectoryEvaluator(std::vector<KeyFrameState> states);

  void setStates(std::vector<KeyFrameState> states);
  const std::vector<KeyFrameState>& states() const { return states_; }
  std::vector<KeyFrameState>& mutableStates() { return states_; }
  std::uint64_t version() const { return version_; }
  void incrementVersion() { ++version_; }
  bool empty() const { return states_.empty(); }
  double startTime() const;
  double endTime() const;

  TrajectoryQueryStatus query(Timestamp t, Pose3d* T_wi,
                              const TrajectoryQueryOptions& options = {}) const;
  Pose3d queryOrIdentity(Timestamp t) const;

 private:
  std::vector<KeyFrameState> states_;
  std::uint64_t version_{1};
};

struct TumIoOptions {
  // TUM positions are converted to IMU origin when reading if input is LiDAR.
  bool input_is_lidar_origin{false};
  Pose3d T_il{Pose3d::Identity()};
  bool duplicate_keep_last{true};
};

struct TumReadReport {
  std::size_t total_rows{0};
  std::size_t accepted{0};
  std::size_t malformed{0};
  std::size_t nonfinite{0};
  std::size_t duplicates{0};
};

struct KeyframeTrajectoryAlignment {
  Matrix3d rotation{Matrix3d::Identity()};
  Vector3d translation{Vector3d::Zero()};
  double fit_rmse_m{0.0};
  double fit_max_error_m{0.0};
  std::size_t matched_keyframes{0};
  double time_start_s{0.0};
  double time_end_s{0.0};
};

// Aligns a map-building trajectory to the query KFs using only their positions
// at identical KF timestamps and fixed scale 1. On success, rewrites every
// reference state into the query world frame. This is not Leica alignment and
// must not be used to change the optimized query trajectory.
KeyframeTrajectoryAlignment alignReferenceTrajectoryToKeyframes(
    std::vector<KeyFrameState>* reference,
    const std::vector<KeyFrameState>& query_keyframes);

bool readTum(const std::string& path, std::vector<KeyFrameState>* states,
             TumReadReport* report = nullptr, const TumIoOptions& options = {});
bool writeTum(const std::string& path, const std::vector<KeyFrameState>& states,
              bool lidar_origin = false, const Pose3d& T_il = Pose3d::Identity());

// Applies optimized keyframe world corrections C_k=T_opt_k*T_initial_k^-1 to a
// dense initial trajectory. Outside the keyframe correction coverage, the
// dense initial pose is retained. This does not fabricate optimized observability.
std::vector<KeyFrameState> applyKeyframeCorrections(
    const std::vector<KeyFrameState>& dense_initial,
    const std::vector<KeyFrameState>& initial_keyframes,
    const std::vector<KeyFrameState>& optimized_keyframes);

const char* toString(TrajectoryQueryStatus status);

}  // namespace super_livo_mapping_e
