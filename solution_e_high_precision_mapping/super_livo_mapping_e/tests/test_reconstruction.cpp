#include <cstdio>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/reconstruction/optimized_deskew.hpp"

using namespace super_livo_mapping_e;

TEST(Reconstruction, UsesEveryPointTimeAndPreservesSourceCount) {
  std::vector<KeyFrameState> states(2);
  states[0].id = 0; states[0].stamp = 0.0;
  states[1].id = 1; states[1].stamp = 0.2;
  states[0].T_wi = Pose3d::Identity();
  states[1].T_wi = makePose(Matrix3d::Identity(), Vector3d(2, 0, 0));
  TrajectoryEvaluator trajectory(states);
  Calibration cal;
  cal.T_il = Pose3d::Identity();
  ReconstructionConfig config;
  RawScan scan;
  scan.scan_id = 42;
  scan.header_stamp = 0.0;
  for (int i = 0; i < 3; ++i) {
    LidarPoint p;
    p.p_l = Vector3d(0, 0, 5);
    p.stamp = i * 0.1;
    p.offset_time = i * 0.1;
    p.point_index = i;
    scan.points.push_back(p);
  }
  ReconstructReport report;
  auto points = reconstructWorldPoints({scan}, trajectory, cal, config, &report);
  ASSERT_EQ(points.size(), 3u);
  EXPECT_NEAR(points[0].p_w.x(), 0.0, 1e-9);
  EXPECT_NEAR(points[1].p_w.x(), 1.0, 1e-9);
  EXPECT_NEAR(points[2].p_w.x(), 2.0, 1e-9);
  EXPECT_EQ(points[0].scan_id, 42u);
  EXPECT_EQ(points[2].point_id, 2u);
  EXPECT_EQ(report.input_points, 3u);
}

TEST(Reconstruction, SameSourceDeltaPairsByPointIdDespiteOrderAndSkips) {
  std::vector<WorldPoint> initial(3), optimized(2);
  for (int i = 0; i < 3; ++i) {
    initial[i].scan_id = 7;
    initial[i].point_id = i;
    initial[i].timestamp = 10.0 + i * 0.1;
    initial[i].p_w = Vector3d(i, 0, 0);
  }
  // Optimized output omits source point 1 and is deliberately reordered.
  optimized[0] = initial[2];
  optimized[0].p_w.z() += 0.3;
  optimized[1] = initial[0];
  optimized[1].p_w.z() += 0.1;

  const auto report = compareSourcePointPositions(initial, optimized);
  EXPECT_EQ(report.initial_points, 3u);
  EXPECT_EQ(report.optimized_points, 2u);
  EXPECT_EQ(report.common_points, 2u);
  EXPECT_EQ(report.initial_only, 1u);
  EXPECT_EQ(report.optimized_only, 0u);
  EXPECT_FALSE(report.same_source_set);
  EXPECT_NEAR(report.displacement_mean_m, 0.2, 1e-12);
  EXPECT_NEAR(report.displacement_max_m, 0.3, 1e-12);
  EXPECT_EQ(report.timestamp_mismatches, 0u);
}

TEST(Reconstruction, ExternalPcdMatchesFullIdentityAndExplicitScanMap) {
  std::vector<WorldPoint> source(3);
  for (int i = 0; i < 3; ++i) {
    source[i].scan_id = 42;
    source[i].point_id = 7 + i;
    source[i].timestamp = 100.0 + i * 0.01;
    source[i].p_w = Vector3d(i, 0, 0);
  }
  std::vector<WorldPoint> external = source;
  for (int i = 0; i < 3; ++i) {
    external[i].scan_id = 142;  // global ID when the window reader assigns local 42
    external[i].p_w = Vector3d(10 + i, 20 + i, 30 + i);
  }
  std::reverse(external.begin(), external.end());
  const std::string path = "/tmp/e_external_match.pcd";
  std::string error;
  ASSERT_TRUE(writeSourcePcd(path, external, false, &error)) << error;
  const auto original = source;
  const auto report = applyExternalSourcePcd(
      path, &source, {{142, 42}}, 1e-6);
  EXPECT_EQ(report.source_points, 3u);
  EXPECT_EQ(report.external_points, 3u);
  EXPECT_EQ(report.matched_points, 3u);
  EXPECT_EQ(report.remapped_scan_ids, 3u);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(source[i].p_w.x(), 10 + i);
    EXPECT_FLOAT_EQ(source[i].p_w.y(), 20 + i);
    EXPECT_FLOAT_EQ(source[i].p_w.z(), 30 + i);
    EXPECT_EQ(source[i].scan_id, original[i].scan_id);
    EXPECT_EQ(source[i].point_id, original[i].point_id);
    EXPECT_DOUBLE_EQ(source[i].timestamp, original[i].timestamp);
  }
  std::remove(path.c_str());
}

TEST(Reconstruction, ExternalPcdRejectsBadIdentityAndRollsBack) {
  std::vector<WorldPoint> source(2);
  for (int i = 0; i < 2; ++i) {
    source[i].scan_id = 7;
    source[i].point_id = i;
    source[i].timestamp = 50.0 + i * 0.1;
    source[i].p_w = Vector3d(i, 1, 2);
  }
  const auto original = source;
  const std::string path = "/tmp/e_external_invalid.pcd";
  std::string error;

  auto bad = original;
  bad[1].timestamp += 0.01;
  ASSERT_TRUE(writeSourcePcd(path, bad, false, &error)) << error;
  EXPECT_THROW(applyExternalSourcePcd(path, &source), std::runtime_error);
  for (int i = 0; i < 2; ++i)
    EXPECT_EQ(source[i].p_w, original[i].p_w);

  bad = original;
  bad[1].point_id = bad[0].point_id;
  ASSERT_TRUE(writeSourcePcd(path, bad, false, &error)) << error;
  EXPECT_THROW(applyExternalSourcePcd(path, &source), std::runtime_error);
  for (int i = 0; i < 2; ++i)
    EXPECT_EQ(source[i].p_w, original[i].p_w);

  bad = original;
  bad[0].p_w.x() = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(writeSourcePcd(path, bad, false, &error)) << error;
  EXPECT_THROW(applyExternalSourcePcd(path, &source), std::runtime_error);
  for (int i = 0; i < 2; ++i)
    EXPECT_EQ(source[i].p_w, original[i].p_w);

  bad = {original[0]};
  ASSERT_TRUE(writeSourcePcd(path, bad, false, &error)) << error;
  EXPECT_THROW(applyExternalSourcePcd(path, &source), std::runtime_error);
  for (int i = 0; i < 2; ++i)
    EXPECT_EQ(source[i].p_w, original[i].p_w);

  EXPECT_THROW(applyExternalSourcePcd(path, &source, {}, -1.0), std::runtime_error);
  std::remove(path.c_str());
}

TEST(Reconstruction, ExternalPcdRequiresExplicitScanMapping) {
  std::vector<WorldPoint> source(1);
  source[0].scan_id = 3;
  source[0].point_id = 9;
  source[0].timestamp = 10.0;
  auto external = source;
  external[0].scan_id = 900;
  external[0].p_w = Vector3d(4, 5, 6);
  const std::string path = "/tmp/e_external_scan_map.pcd";
  std::string error;
  ASSERT_TRUE(writeSourcePcd(path, external, false, &error)) << error;
  EXPECT_THROW(applyExternalSourcePcd(path, &source), std::runtime_error);
  EXPECT_EQ(source[0].p_w, Vector3d::Zero());
  EXPECT_THROW(applyExternalSourcePcd(path, &source, {{900, 4}}), std::runtime_error);
  EXPECT_EQ(source[0].p_w, Vector3d::Zero());
  const auto report = applyExternalSourcePcd(path, &source, {{900, 3}});
  EXPECT_EQ(report.matched_points, 1u);
  EXPECT_FLOAT_EQ(source[0].p_w.x(), 4.0F);
  std::remove(path.c_str());
}

TEST(Reconstruction, WritesStandardPcdAndValidatesPayload) {
  std::vector<WorldPoint> points(2);
  points[0].p_w = Vector3d(1, 2, 3);
  points[0].scan_id = 1; points[0].point_id = 7; points[0].timestamp = 10.0;
  points[0].has_color = true; points[0].r = 255;
  points[1].p_w = Vector3d(4, 5, 6);
  points[1].scan_id = 1; points[1].point_id = 8; points[1].timestamp = 10.1;
  const std::string path = "/tmp/e_source_cloud.pcd";
  std::string error;
  ASSERT_TRUE(writeSourcePcd(path, points, true, &error)) << error;
  {
    std::ifstream header_in(path, std::ios::binary);
    std::string header(512, '\0');
    header_in.read(&header[0], static_cast<std::streamsize>(header.size()));
    header.resize(static_cast<std::size_t>(header_in.gcount()));
    EXPECT_NE(header.find("TYPE F F F F U U U F\n"), std::string::npos);
  }
  const auto validation = validateSourcePcd(path, 2);
  EXPECT_TRUE(validation.ok) << validation.error;
  EXPECT_EQ(validation.declared_points, 2u);
  EXPECT_EQ(validation.finite_xyz, 2u);
  EXPECT_EQ(validation.colored_points, 1u);
  EXPECT_TRUE(validation.has_scan_id && validation.has_point_id && validation.has_timestamp);
  std::remove(path.c_str());
}
