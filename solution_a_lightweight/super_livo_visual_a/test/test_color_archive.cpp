#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"

namespace fs = std::filesystem;

namespace {

int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

std::size_t pcdPoints(const fs::path& path) {
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  if (pcl::io::loadPCDFile<pcl::PointXYZRGB>(path.string(), cloud) != 0) {
    return 0;
  }
  return cloud.size();
}

struct Row {
  std::size_t input = 0;
  std::size_t archived_colored = 0;
  std::size_t archived_uncolored = 0;
  std::size_t archived_highlighted = 0;
  std::size_t not_archived = 0;
  int completed = 1;
};

std::vector<Row> readRows(const fs::path& path) {
  std::ifstream in(path);
  std::string line;
  std::getline(in, line);
  std::vector<Row> rows;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    std::vector<std::string> fields;
    std::size_t begin = 0;
    for (;;) {
      const std::size_t comma = line.find(',', begin);
      if (comma == std::string::npos) {
        fields.push_back(line.substr(begin));
        break;
      }
      fields.push_back(line.substr(begin, comma - begin));
      begin = comma + 1;
    }
    // Columns are append-only: input=1, completed=5, then the last four.
    check(fields.size() == 22, "unexpected color_accounting column count");
    if (fields.size() != 22) continue;
    Row row;
    row.input = std::stoull(fields[1]);
    row.completed = std::stoi(fields[5]);
    row.archived_colored = std::stoull(fields[18]);
    row.archived_uncolored = std::stoull(fields[19]);
    row.archived_highlighted = std::stoull(fields[20]);
    row.not_archived = std::stoull(fields[21]);
    rows.push_back(row);
  }
  return rows;
}

superlivo_a::VisualPipelineOptions baseOptions(const fs::path& dir) {
  superlivo_a::VisualPipelineOptions opt;
  opt.pcd_save_dir = dir.string();
  opt.save_uncolored = true;
  opt.save_highlight = false;
  opt.save_frame_jpg = false;
  opt.save_source_sweep_index = false;
  opt.nn_color_transfer = false;
  opt.img_save_en = false;
  opt.pose_output_en = false;
  opt.debug_visual = false;
  opt.debug_pose = false;
  opt.timing_en = false;
  opt.pcd_save_interval_frames = 0;
  opt.pcd_shard_interval_sec = 0.0;
  opt.intrinsics.width = 640;
  opt.intrinsics.height = 480;
  opt.intrinsics.fx = opt.intrinsics.fy = 500.0;
  opt.intrinsics.cx = 320.0;
  opt.intrinsics.cy = 240.0;
  return opt;
}

void runNoImageOverflowAndFinalDrain(const fs::path& dir) {
  const auto opt = baseOptions(dir);
  constexpr std::size_t kScans = 8;  // kMaxPendingClouds=6, so at least one overflow.
  constexpr std::size_t kPointsPerScan = 5;
  {
    superlivo_a::VisualPipeline pipeline(opt);
    for (std::size_t i = 0; i < kScans; ++i) {
      std::vector<Eigen::Vector3f> points;
      for (std::size_t j = 0; j < kPointsPerScan; ++j) {
        points.emplace_back(static_cast<float>(i * 10 + j), 0.25F, 1.5F);
      }
      Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
      T(0, 3) = static_cast<double>(i);
      pipeline.submitBodyCloud(std::move(points), 100.0 + 0.1 * i, &T);
    }
    // Do not wait for the one-second no-image timeout: shutdown must drain now.
    pipeline.shutdownAndSave();
    pipeline.shutdownAndSave();  // idempotent
  }

  const auto rows = readRows(dir / "color_accounting.csv");
  check(rows.size() == kScans, "every submitted scan must have one accounting row");
  std::size_t input = 0;
  std::size_t archived = 0;
  std::size_t missing = 0;
  for (const auto& row : rows) {
    input += row.input;
    archived += row.archived_colored + row.archived_uncolored +
                row.archived_highlighted;
    missing += row.not_archived;
    check(row.completed == 0, "image-less rows must be marked incomplete");
  }
  check(input == kScans * kPointsPerScan, "all finite input points accounted");
  check(archived == input, "all input points reported archived");
  check(missing == 0, "not_archived must be zero");
  check(pcdPoints(dir / "super_livo_visual_a_uncolored.pcd") == input,
        "uncolored PCD must contain every input point");
  check(!fs::exists(dir / "super_livo_visual_a_colored.pcd"),
        "no colored PCD expected without images");
}

void runImageButNoPoseFinalDrain(const fs::path& dir) {
  const auto opt = baseOptions(dir);
  constexpr std::size_t kPoints = 7;
  {
    superlivo_a::VisualPipeline pipeline(opt);
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(80, 90, 100));
    pipeline.submitImage(image, 200.0);  // t_img=200.1, matching the cloud offset.
    std::vector<Eigen::Vector3f> points;
    for (std::size_t j = 0; j < kPoints; ++j) {
      points.emplace_back(0.0F, 0.0F, 2.0F + 0.01F * j);
    }
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 3) = 3.0;
    pipeline.submitBodyCloud(std::move(points), 200.1, &T);
    pipeline.flush();
    pipeline.shutdownAndSave();
  }
  const auto rows = readRows(dir / "color_accounting.csv");
  check(rows.size() == 1, "one image-matched scan expected");
  if (!rows.empty()) {
    check(rows[0].input == kPoints, "pose-wait input count");
    check(rows[0].archived_uncolored == kPoints,
          "scan pose must archive pose-wait points as uncolored");
    check(rows[0].not_archived == 0, "pose-wait not_archived must be zero");
  }
  check(pcdPoints(dir / "super_livo_visual_a_uncolored.pcd") == kPoints,
        "pose-wait uncolored PCD must use the scan pose fallback");
}

}  // namespace

int main() {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  const fs::path root = fs::temp_directory_path() /
                        ("super_livo_color_archive_test_" + std::to_string(stamp));
  fs::create_directories(root);
  runNoImageOverflowAndFinalDrain(root / "no_image");
  runImageButNoPoseFinalDrain(root / "no_pose");
  if (failures == 0) {
    std::cout << "test_color_archive: PASS (" << root << ")\n";
  } else {
    std::cerr << "test_color_archive: " << failures << " failure(s), output=" << root << '\n';
  }
  return failures == 0 ? 0 : 1;
}
