#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace super_livo_mapping_e {

struct PlaneAssociationOptions {
  double voxel_size{0.20};
  int min_reference_points{12};
  // Experimental independence control: when true, references assigned to the
  // query keyframe are excluded in addition to the query scan itself. Disabled
  // by default for historical reproducibility.
  bool exclude_same_keyframe_references{false};
  int neighborhood_voxels{0};  // query voxel only; plane fit is cached per scan
  // For multi-voxel neighborhood>0, retain this many nearest reference points
  // around each query before fitting. <=0 uses every point in the neighborhood.
  // Query-dependent KNN planes are not cached by voxel.
  int max_reference_points{0};
  double max_point_to_plane_m{0.15};
  double max_plane_curvature{0.08};
  double min_normal_eigen_ratio{20.0};
  double min_range_m{0.5};
  double max_range_m{100.0};
  double sigma_floor_m{0.015};
  double sigma_scale{1.0};
  int point_stride{1};
};

struct PlaneAssociationStats {
  std::uint64_t candidate_points{0};
  std::uint64_t associated{0};
  std::uint64_t rejected_range{0};
  std::uint64_t rejected_nonfinite{0};
  std::uint64_t rejected_neighbors{0};
  std::uint64_t rejected_curvature{0};
  std::uint64_t rejected_distance{0};
};

// A voxel reference map retaining source scan IDs. Association recomputes the
// plane after excluding the query scan, so a scan is not its own independent
// reference. This is deliberately a local, rebuildable map, not final geometry.
class LocalPlaneMap {
 public:
  void clear();
  void setVoxelSize(double size) { voxel_size_ = std::max(0.05, size); }
  double voxelSize() const { return voxel_size_; }
  void addScan(const RawScan& scan, const Pose3d& T_wi, const Pose3d& T_il,
               KfId reference_kf = -1);
  void addScan(const RawScan& scan, const TrajectoryEvaluator& trajectory,
               const Pose3d& T_il, const TimeConfig& time, KfId reference_kf = -1);

  std::vector<LidarObservation> associate(const std::vector<RawScan>& scans,
                                          const TrajectoryEvaluator& trajectory,
                                          const Pose3d& T_il,
                                          const TimeConfig& time,
                                          KfId kf,
                                          const PlaneAssociationOptions& options,
                                          PlaneAssociationStats* stats = nullptr) const;

  std::size_t voxelCount() const { return voxels_.size(); }
  std::size_t pointCount() const { return point_count_; }

  struct Key {
    int x, y, z;
    bool operator==(const Key& other) const { return x == other.x && y == other.y && z == other.z; }
  };
  struct KeyHash {
    std::size_t operator()(const Key& k) const {
      std::size_t h = std::hash<int>()(k.x);
      h ^= std::hash<int>()(k.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
      h ^= std::hash<int>()(k.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
      return h;
    }
  };
 public:
  struct RefPoint {
    Vector3d p_w;
    std::uint64_t scan_id;
    KfId kf{-1};
  };
  struct Plane {
    Vector3d normal{Vector3d::UnitZ()};
    Vector3d centroid{Vector3d::Zero()};
    double curvature{1.0};
    double ratio{0.0};
    int count{0};
    bool valid{false};
  };
  using Voxel = std::vector<RefPoint>;

  std::unordered_map<Key, Voxel, KeyHash> voxels_;
  std::size_t point_count_{0};
  double voxel_size_{0.20};
};

}  // namespace super_livo_mapping_e
