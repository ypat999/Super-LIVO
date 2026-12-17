#include "super_livo_mapping_e/map/local_plane_map.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include <Eigen/Eigenvalues>

namespace super_livo_mapping_e {
namespace {

LocalPlaneMap::Key keyAt(const Vector3d& p, double size) {
  return {static_cast<int>(std::floor(p.x() / size)),
          static_cast<int>(std::floor(p.y() / size)),
          static_cast<int>(std::floor(p.z() / size))};
}

bool fitPlane(const std::vector<LocalPlaneMap::RefPoint>& refs, std::uint64_t exclude_scan,
              int exclude_kf, bool exclude_same_kf, int min_points,
              LocalPlaneMap::Plane* plane) {
  Vector3d mean = Vector3d::Zero();
  int count = 0;
  const auto included = [&](const LocalPlaneMap::RefPoint& ref) {
    return ref.scan_id != exclude_scan && (!exclude_same_kf || ref.kf != exclude_kf);
  };
  for (const auto& ref : refs) {
    if (!included(ref)) continue;
    mean += ref.p_w;
    ++count;
  }
  if (count < min_points) return false;
  mean /= static_cast<double>(count);
  Matrix3d cov = Matrix3d::Zero();
  for (const auto& ref : refs) {
    if (!included(ref)) continue;
    const Vector3d d = ref.p_w - mean;
    cov += d * d.transpose();
  }
  cov /= static_cast<double>(count);
  Eigen::SelfAdjointEigenSolver<Matrix3d> solver(cov);
  if (solver.info() != Eigen::Success) return false;
  const Vector3d values = solver.eigenvalues();
  plane->normal = solver.eigenvectors().col(0).normalized();
  plane->centroid = mean;
  const double sum = values.sum();
  plane->curvature = sum > 1e-12 ? values[0] / sum : 1.0;
  plane->ratio = values[0] > 1e-10 ? values[1] / values[0] : 0.0;
  plane->count = count;
  plane->valid = plane->normal.allFinite() && std::isfinite(plane->curvature);
  return plane->valid;
}

}  // namespace

void LocalPlaneMap::clear() {
  voxels_.clear();
  point_count_ = 0;
}

void LocalPlaneMap::addScan(const RawScan& scan, const Pose3d& T_wi,
                            const Pose3d& T_il, KfId reference_kf) {
  for (const auto& point : scan.points) {
    if (!point.p_l.allFinite()) continue;
    const Vector3d p_w = T_wi * (T_il * point.p_l);
    if (!p_w.allFinite()) continue;
    // A fixed 0.2 m map storage scale is only a spatial index. It is not a
    // point-cloud output voxel grid and does not merge or discard points.
    const Key key = keyAt(p_w, voxel_size_);
    voxels_[key].push_back({p_w, scan.scan_id, reference_kf});
    ++point_count_;
  }
}

void LocalPlaneMap::addScan(const RawScan& scan, const TrajectoryEvaluator& trajectory,
                            const Pose3d& T_il, const TimeConfig&, KfId reference_kf) {
  for (const auto& point : scan.points) {
    Pose3d T_wi;
    if (trajectory.query(point.stamp, &T_wi) != TrajectoryQueryStatus::kOk) continue;
    const Vector3d p_w = T_wi * (T_il * point.p_l);
    if (!p_w.allFinite()) continue;
    const Key key = keyAt(p_w, voxel_size_);
    voxels_[key].push_back({p_w, scan.scan_id, reference_kf});
    ++point_count_;
  }
}

std::vector<LidarObservation> LocalPlaneMap::associate(
    const std::vector<RawScan>& scans, const TrajectoryEvaluator& trajectory,
    const Pose3d& T_il, const TimeConfig&, KfId kf,
    const PlaneAssociationOptions& options, PlaneAssociationStats* stats) const {
  std::vector<LidarObservation> result;
  PlaneAssociationStats local;
  const int stride = std::max(1, options.point_stride);
  for (const RawScan& scan : scans) {
    std::unordered_map<Key, Plane, KeyHash> plane_cache;
    for (std::size_t pi = 0; pi < scan.points.size(); pi += static_cast<std::size_t>(stride)) {
      const LidarPoint& point = scan.points[pi];
      ++local.candidate_points;
      if (!point.p_l.allFinite()) { ++local.rejected_nonfinite; continue; }
      const double range = point.p_l.norm();
      if (range < options.min_range_m || range > options.max_range_m) {
        ++local.rejected_range;
        continue;
      }
      Pose3d T_wi;
      if (trajectory.query(point.stamp, &T_wi) != TrajectoryQueryStatus::kOk) {
        ++local.rejected_nonfinite;
        continue;
      }
      const Vector3d p_i = T_il * point.p_l;
      const Vector3d p_w = T_wi * p_i;
      const Key center = keyAt(p_w, options.voxel_size);

      // radius=0 preserves the original cached query-voxel plane. radius>0
      // gathers adjacent voxels and optionally fits only the nearest reference
      // points to this query, reducing contamination across walls/edges.
      Plane fitted;
      const Plane* best_plane = nullptr;
      const int radius = std::max(0, options.neighborhood_voxels);
      if (radius == 0) {
        auto cached = plane_cache.find(center);
        if (cached == plane_cache.end()) {
          if (const auto it = voxels_.find(center); it != voxels_.end()) {
            fitted.valid = fitPlane(it->second, scan.scan_id, kf,
                                    options.exclude_same_keyframe_references,
                                    options.min_reference_points, &fitted) &&
                            fitted.curvature <= options.max_plane_curvature &&
                            fitted.ratio >= options.min_normal_eigen_ratio;
          }
          cached = plane_cache.emplace(center, fitted).first;
        }
        best_plane = &cached->second;
      } else {
        std::vector<RefPoint> refs;
        for (int dx = -radius; dx <= radius; ++dx) {
          for (int dy = -radius; dy <= radius; ++dy) {
            for (int dz = -radius; dz <= radius; ++dz) {
              const auto it = voxels_.find({center.x + dx, center.y + dy, center.z + dz});
              if (it == voxels_.end()) continue;
              refs.insert(refs.end(), it->second.begin(), it->second.end());
            }
          }
        }
        // Exclude the query scan before selecting K nearest neighbors; otherwise
        // its own dense points could occupy the KNN set and leave too few other-
        // scan observations after plane fitting's leave-one-scan-out filter.
        refs.erase(std::remove_if(refs.begin(), refs.end(),
                                  [&scan](const RefPoint& p) {
                                    return p.scan_id == scan.scan_id;
                                  }),
                   refs.end());
        if (options.max_reference_points > 0 &&
            refs.size() > static_cast<std::size_t>(options.max_reference_points)) {
          std::nth_element(refs.begin(),
                            refs.begin() + options.max_reference_points, refs.end(),
                            [&p_w](const RefPoint& a, const RefPoint& b) {
                              return (a.p_w - p_w).squaredNorm() <
                                     (b.p_w - p_w).squaredNorm();
                            });
          refs.resize(static_cast<std::size_t>(options.max_reference_points));
        }
        if (!refs.empty()) {
          fitted.valid = fitPlane(refs, scan.scan_id, kf,
                                  options.exclude_same_keyframe_references,
                                  options.min_reference_points, &fitted) &&
                          fitted.curvature <= options.max_plane_curvature &&
                          fitted.ratio >= options.min_normal_eigen_ratio;
        }
        best_plane = &fitted;
      }
      if (best_plane == nullptr || !best_plane->valid) {
        ++local.rejected_neighbors;
        continue;
      }
      const Vector3d normal = best_plane->normal;
      const Vector3d centroid = best_plane->centroid;
      const double distance = std::abs(normal.dot(p_w - centroid));
      if (distance > options.max_point_to_plane_m) {
        ++local.rejected_distance;
        continue;
      }
      LidarObservation obs;
      obs.kf = kf;
      obs.scan_id = scan.scan_id;
      obs.point_index = point.point_index;
      obs.point_stamp = point.stamp;
      obs.p_l = point.p_l;
      if (std::abs(point.stamp - scan.header_stamp) > 1e-7) {
        Pose3d T_wi_header;
        if (trajectory.query(scan.header_stamp, &T_wi_header) == TrajectoryQueryStatus::kOk) {
          obs.p_i_reference = T_wi_header.inverse() * p_w;
          obs.has_reference_motion = true;
        }
      }
      obs.plane_normal = normal;
      obs.plane_point = centroid;
      obs.sigma = std::max(options.sigma_floor_m,
                           options.sigma_scale * (0.01 + 0.002 * range + distance));
      obs.weight = 1.0;
      obs.train = true;
      result.push_back(obs);
      ++local.associated;
    }
  }
  if (stats != nullptr) *stats = local;
  return result;
}

}  // namespace super_livo_mapping_e
