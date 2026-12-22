#include <cmath>

#include <gtest/gtest.h>

#include "super_livo_mapping_e/map/local_plane_map.hpp"

using namespace super_livo_mapping_e;

namespace {

void addPlaneScan(LocalPlaneMap* map, std::uint64_t scan_id, double y_offset,
                  int count, double x0, double x1, KfId kf = -1) {
  RawScan scan;
  scan.scan_id = scan_id;
  scan.header_stamp = 100.0;
  const int nz = 6;
  const int nx = std::max(2, count / nz);
  int index = 0;
  for (int ix = 0; ix < nx; ++ix) {
    const double x = x0 + (x1 - x0) * static_cast<double>(ix) /
                              std::max(1, nx - 1);
    for (int iz = 0; iz < nz; ++iz) {
      LidarPoint point;
      point.stamp = 100.0;
      point.point_index = static_cast<std::uint32_t>(index);
      const double z = 1.85 + 0.30 * static_cast<double>(iz) / (nz - 1);
      // Regular x/z directions and small y thickness produce a well-conditioned
      // plane normal tightly aligned with +/−y and a nonzero smallest eigenvalue.
      const double y = y_offset + 1e-4 * std::sin(0.7 * index);
      point.p_l = Vector3d(x, y, z);
      scan.points.push_back(point);
      ++index;
    }
  }
  map->addScan(scan, Pose3d::Identity(), Pose3d::Identity(), kf);
}

RawScan makeQueryScan() {
  RawScan query;
  query.scan_id = 100;
  query.header_stamp = 100.0;
  LidarPoint point;
  point.stamp = 100.0;
  point.point_index = 0;
  // This point lies in a nearly empty center voxel adjacent to the supporting
  // plane voxels. Its range is above 0.5 m.
  point.p_l = Vector3d(0.31, 0.002, 2.02);
  query.points.push_back(point);
  return query;
}

PlaneAssociationOptions makeOptions(int radius) {
  PlaneAssociationOptions options;
  options.voxel_size = 0.20;
  options.min_reference_points = 12;
  options.neighborhood_voxels = radius;
  options.point_stride = 1;
  options.min_range_m = 0.5;
  options.max_range_m = 100.0;
  options.max_point_to_plane_m = 0.03;
  options.max_plane_curvature = 0.01;
  options.min_normal_eigen_ratio = 20.0;
  return options;
}

TEST(LocalPlaneMap, MultiVoxelSupportRecoversSparseQueryWithoutMergingMapPoints) {
  LocalPlaneMap map;
  addPlaneScan(&map, 1, 0.0, 36, -0.28, 0.48);
  const std::size_t original_points = map.pointCount();
  const std::size_t original_voxels = map.voxelCount();
  ASSERT_GT(original_voxels, 1u);

  TrajectoryEvaluator trajectory(std::vector<KeyFrameState>{});
  KeyFrameState state;
  state.id = 0;
  state.stamp = 100.0;
  state.T_wi = Pose3d::Identity();
  trajectory.setStates({state});
  const TimeConfig time;
  const RawScan query = makeQueryScan();

  PlaneAssociationStats central;
  const auto local = map.associate({query}, trajectory, Pose3d::Identity(), time,
                                   0, makeOptions(0), &central);
  EXPECT_TRUE(local.empty());
  EXPECT_EQ(central.rejected_neighbors, 1u);

  PlaneAssociationStats expanded;
  const auto nearby = map.associate({query}, trajectory, Pose3d::Identity(), time,
                                    0, makeOptions(1), &expanded);
  EXPECT_EQ(expanded.rejected_nonfinite, 0u);
  EXPECT_EQ(expanded.rejected_range, 0u);
  EXPECT_EQ(expanded.rejected_neighbors, 0u);
  EXPECT_EQ(expanded.rejected_distance, 0u);
  ASSERT_EQ(nearby.size(), 1u);
  EXPECT_EQ(expanded.associated, 1u);
  EXPECT_EQ(nearby[0].scan_id, 100u);
  EXPECT_EQ(nearby[0].kf, 0);
  EXPECT_NEAR(nearby[0].plane_normal.norm(), 1.0, 1e-12);
  EXPECT_LT(std::abs(nearby[0].plane_normal.y()), 1.0);
  EXPECT_GT(std::abs(nearby[0].plane_normal.y()), 0.99);
  // Neighborhood gathering is read-only for plane fitting: no voxel merging,
  // point deletion, or spatial deduplication occurs in the reference map.
  EXPECT_EQ(map.pointCount(), original_points);
  EXPECT_EQ(map.voxelCount(), original_voxels);
}

TEST(LocalPlaneMap, MinRangeOptionIsAppliedToAssociationOnly) {
  LocalPlaneMap map;
  addPlaneScan(&map, 1, 0.0, 36, -0.28, 0.48);
  TrajectoryEvaluator trajectory;
  KeyFrameState state;
  state.stamp = 100.0;
  state.T_wi = Pose3d::Identity();
  trajectory.setStates({state});
  RawScan query = makeQueryScan();
  query.points[0].p_l = Vector3d(0.1, 0.0, 0.2);

  auto options = makeOptions(1);
  options.min_range_m = 0.5;
  PlaneAssociationStats stats;
  EXPECT_TRUE(map.associate({query}, trajectory, Pose3d::Identity(), TimeConfig(),
                            0, options, &stats).empty());
  EXPECT_EQ(stats.rejected_range, 1u);

  options.min_range_m = 0.0;
  stats = {};
  const auto associated = map.associate({query}, trajectory, Pose3d::Identity(),
                                         TimeConfig(), 0, options, &stats);
  EXPECT_EQ(stats.rejected_range, 0u);
  // Range gating precedes plane support; whether this near point then fits is
  // determined by geometry, but it must not be counted as a range rejection.
  EXPECT_EQ(stats.candidate_points, 1u);
  EXPECT_TRUE(associated.size() == 1u || stats.rejected_neighbors == 1u ||
              stats.rejected_distance == 1u);
}

TEST(LocalPlaneMap, ExcludeSameKeyframeReferencesKeepsOtherKfsAndAllPoints) {
  LocalPlaneMap map;
  // Two parallel reference layers are only 2 cm apart, so their combined plane
  // remains locally planar while the centroid identifies which scans were used.
  addPlaneScan(&map, 1, 0.00, 36, -0.28, 0.48, 4);
  addPlaneScan(&map, 2, 0.02, 36, -0.28, 0.48, 2);
  const std::size_t original_points = map.pointCount();
  const std::size_t original_voxels = map.voxelCount();

  TrajectoryEvaluator trajectory;
  KeyFrameState state;
  state.id = 4;
  state.stamp = 100.0;
  state.T_wi = Pose3d::Identity();
  trajectory.setStates({state});
  RawScan query = makeQueryScan();
  query.points[0].p_l = Vector3d(0.31, 0.01, 2.02);

  auto options = makeOptions(1);
  options.max_point_to_plane_m = 0.03;
  const auto all = map.associate({query}, trajectory, Pose3d::Identity(), TimeConfig(),
                                 4, options);
  ASSERT_EQ(all.size(), 1u);
  EXPECT_NEAR(all[0].plane_point.y(), 0.01, 2e-3);

  options.exclude_same_keyframe_references = true;
  const auto independent = map.associate({query}, trajectory, Pose3d::Identity(), TimeConfig(),
                                         4, options);
  ASSERT_EQ(independent.size(), 1u);
  EXPECT_NEAR(independent[0].plane_point.y(), 0.02, 2e-3);
  EXPECT_GT(independent[0].plane_point.y(), all[0].plane_point.y() + 0.005);
  EXPECT_EQ(map.pointCount(), original_points);
  EXPECT_EQ(map.voxelCount(), original_voxels);
}

}  // namespace
