#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "super_livo_mapping_e/reconstruction/color_provenance.hpp"
#include "super_livo_mapping_e/reconstruction/multi_view_color.hpp"

using namespace super_livo_mapping_e;

namespace {

struct Fixture {
  Calibration cal;
  std::vector<KeyFrameState> states;
  TrajectoryEvaluator trajectory;
  std::vector<CameraFrame> cameras;

  Fixture() : trajectory(states) {
    cal.camera.width = 640;
    cal.camera.height = 480;
    cal.camera.fx = 500.0;
    cal.camera.fy = 500.0;
    cal.camera.cx = 320.0;
    cal.camera.cy = 240.0;
    cal.T_ic = Pose3d::Identity();
    states.resize(2);
    states[0].stamp = 0.0;
    states[1].stamp = 0.2;
    states[0].T_wi = Pose3d::Identity();
    states[1].T_wi = Pose3d::Identity();
    trajectory = TrajectoryEvaluator(states);
    cameras.resize(3);
    const cv::Vec3b colors[3] = {
        cv::Vec3b(0, 0, 200),    // RGB red; gray approximately 60
        cv::Vec3b(0, 102, 0),    // RGB green with matched luminance
        cv::Vec3b(0, 102, 0)};
    for (int i = 0; i < 3; ++i) {
      cameras[i].stamp = 0.1 * i;
      cameras[i].image = cv::Mat(480, 640, CV_8UC3);
      cameras[i].image.setTo(cv::Scalar(colors[i][0], colors[i][1], colors[i][2]));
    }
  }

  std::vector<WorldPoint> points() const {
    WorldPoint p;
    p.p_w = Vector3d(0, 0, 5);
    p.timestamp = 0.1;
    return {p};
  }
};

}  // namespace

TEST(MultiViewColor, ConflictPreservesBestUntilRgbGateExceeded) {
  Fixture f;
  ReconstructionConfig cfg;
  cfg.color_selection = "medoid_conflict";
  cfg.color_conflict_distance_rgb = 45.0;
  auto points = f.points();
  auto report = colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  ASSERT_EQ(report.colored, 1u);
  EXPECT_EQ(points[0].r, 0);
  EXPECT_EQ(points[0].g, 102);
  EXPECT_EQ(report.conflict_triggered_points, 1u);
  EXPECT_EQ(report.conflict_corrected_points, 1u);

  points = f.points();
  cfg.color_conflict_distance_rgb = 400.0;
  report = colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  ASSERT_EQ(report.colored, 1u);
  EXPECT_EQ(points[0].r, 200);
  EXPECT_EQ(points[0].g, 0);
  EXPECT_EQ(report.conflict_triggered_points, 0u);
}

TEST(MultiViewColor, BestAndNearestModesSelectExpectedObservation) {
  Fixture f;
  ReconstructionConfig cfg;
  cfg.color_selection = "best";
  auto points = f.points();
  colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  EXPECT_EQ(points[0].r, 200);

  cfg.color_selection = "nearest";
  points = f.points();
  colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  EXPECT_EQ(points[0].r, 0);
  EXPECT_EQ(points[0].g, 102);
}

TEST(MultiViewColor, LocalDepthBufferRejectsOnlyClearlyOccludedView) {
  Fixture f;
  ReconstructionConfig cfg;
  cfg.color_selection = "best";
  cfg.color_occlusion_check = true;
  cfg.color_occlusion_margin_m = 0.5;
  cfg.color_occlusion_local_window_s = 0.25;
  auto points = f.points();
  points[0].timestamp = 0.1;
  WorldPoint foreground = points[0];
  foreground.p_w = Vector3d(0, 0, 2);
  foreground.timestamp = 0.1;
  points.push_back(foreground);

  auto report = colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  EXPECT_GT(report.rejected_occlusion, 0u);
  // The foreground remains colorable; the background loses these observations.
  EXPECT_TRUE(points[1].has_color);

  cfg.color_occlusion_check = false;
  points = f.points();
  points.push_back(foreground);
  report = colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  EXPECT_EQ(report.rejected_occlusion, 0u);
  EXPECT_TRUE(points[0].has_color);
}

TEST(MultiViewColor, NoPosedImageIsReportedWithoutChangingGeometryCount) {
  Fixture f;
  ReconstructionConfig cfg;
  auto points = f.points();
  const auto original_position = points[0].p_w;
  const auto report = colorizePoints(&points, {}, f.trajectory, f.cal, cfg);
  EXPECT_EQ(report.points, 1u);
  EXPECT_EQ(report.colored, 0u);
  EXPECT_EQ(report.uncolored_no_pose_or_image, 1u);
  EXPECT_EQ(points.size(), 1u);
  EXPECT_EQ(points[0].p_w, original_position);
  EXPECT_FALSE(points[0].has_color);
}

TEST(MultiViewColor, ProvenanceMatchesSelectedFrameAndPcdRowOrder) {
  Fixture f;
  for (int i = 0; i < 3; ++i) f.cameras[i].frame_id = 900 + i;
  f.cameras[1].stamp = 0.1;
  ReconstructionConfig cfg;
  cfg.color_selection = "nearest";
  auto points = f.points();
  WorldPoint uncolored = points[0];
  uncolored.p_w = Vector3d(0, 0, -5);
  points.push_back(uncolored);
  colorizePoints(&points, f.cameras, f.trajectory, f.cal, cfg);
  ASSERT_TRUE(points[0].has_color);
  EXPECT_EQ(points[0].selected_camera_index, 1);
  EXPECT_EQ(points[0].selected_frame_id, 901u);
  EXPECT_DOUBLE_EQ(points[0].selected_image_stamp, 0.1);
  EXPECT_NEAR(points[0].selected_u, 320, 1e-9);
  EXPECT_NEAR(points[0].selected_v, 240, 1e-9);
  EXPECT_NEAR(points[0].selected_depth_m, 5, 1e-9);
  EXPECT_EQ(points[0].selection_path, 2);
  ASSERT_FALSE(points[1].has_color);
  EXPECT_EQ(points[1].selected_camera_index, -1);

  const auto dir = std::filesystem::temp_directory_path() / "e_color_provenance_test";
  std::filesystem::create_directories(dir);
  const auto bin = (dir / "provenance.bin").string();
  const auto json = (dir / "provenance.json").string();
  const auto summary = writeColorProvenance(bin, json, points, f.cameras);
  EXPECT_EQ(summary.records, 2u);
  EXPECT_EQ(summary.colored, 1u);
  EXPECT_EQ(summary.missing_view, 0u);
  std::ifstream in(bin, std::ios::binary);
  ColorProvenanceRecord record{};
  in.read(reinterpret_cast<char*>(&record), sizeof(record));
  ASSERT_TRUE(in);
  EXPECT_EQ(record.point_index, 0u);
  EXPECT_EQ(record.frame_id, 901u);
  EXPECT_EQ(record.camera_index, 1);
  EXPECT_EQ(record.selection_path, 2);
  EXPECT_EQ(record.has_color, 1u);
  in.read(reinterpret_cast<char*>(&record), sizeof(record));
  EXPECT_EQ(record.point_index, 1u);
  EXPECT_EQ(record.has_color, 0u);
  EXPECT_EQ(record.camera_index, -1);
}
