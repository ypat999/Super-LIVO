#include "fast_livo_split/diagnostic_point_recorder.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace fs = std::filesystem;

int main() {
  const fs::path root = fs::temp_directory_path() /
      "fl2_diagnostic_point_recorder_test";
  std::error_code ec;
  fs::remove_all(root, ec);
  fs::create_directories(root);
  const std::string out = (root / "capture").string();
  {
    fast_livo_split::DiagnosticPointRecorder recorder(
        {out, 1, 4});
    fast_livo_split_msgs::msg::LioFrame msg;
    msg.sequence = 7;
    msg.pose_time = 123.25;
    msg.image_cut_time = 123.15;
    msg.pose_time_source = "test";
    msg.state.state_kind = "fl2-19";
    msg.state.has_extrinsic_il = true;
    msg.state.extrinsic_il[0] = 1.0;
    fast_livo_split_msgs::msg::LioPoint p;
    p.point_w.x = 1.0; p.point_w.y = 2.0; p.point_w.z = 3.0;
    p.point_b.x = 0.1; p.point_b.y = 0.2; p.point_b.z = 0.3;
    msg.points.push_back(p);
    msg.body_cloud.header.frame_id = "lidar";
    sensor_msgs::PointCloud2Modifier modifier(msg.body_cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(2);
    sensor_msgs::PointCloud2Iterator<float> x(msg.body_cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(msg.body_cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(msg.body_cloud, "z");
    *x = 4; *y = 5; *z = 6; ++x; ++y; ++z;
    *x = 7; *y = 8; *z = 9;
    recorder.onFrame(msg);
    recorder.close();
  }
  bool ok = true;
  const auto require = [&](bool cond, const std::string& text) {
    if (!cond) { std::cerr << "FAIL: " << text << '\n'; ok = false; }
  };
  require(fs::file_size(fs::path(out) / "points/00000007.npz") > 100,
          "NPZ exists and is nonempty");
  require(fs::exists(fs::path(out) / "frames.jsonl"), "JSONL exists");
  require(fs::exists(fs::path(out) / "recording_complete.json"),
          "completion manifest exists");
  std::ifstream completion(fs::path(out) / "recording_complete.json");
  const std::string text((std::istreambuf_iterator<char>(completion)),
                         std::istreambuf_iterator<char>());
  require(text.find("\"saved_frames\": 1") != std::string::npos,
          "saved count");
  require(text.find("\"complete\": true") != std::string::npos,
          "clean completion");
  require(text.find("\"write_errors\": 0") != std::string::npos,
          "no write errors");
  std::ifstream index(fs::path(out) / "frames.jsonl");
  const std::string line((std::istreambuf_iterator<char>(index)),
                         std::istreambuf_iterator<char>());
  require(line.find("\"sequence\":7") != std::string::npos, "sequence in index");
  require(line.find("\"body_cloud_count\":2") != std::string::npos,
          "body cloud count");
  require(line.find("\"body_cloud_frame\":\"lidar\"") != std::string::npos,
          "body cloud frame");
  bool threw = false;
  try {
    // A regular file cannot be used as the capture directory.
    const std::string blocked = (root / "not_a_directory").string();
    std::ofstream block_file(blocked);
    block_file << "x";
    block_file.close();
    fast_livo_split::DiagnosticPointRecorder bad({blocked, 1, 1});
  } catch (const std::exception&) {
    threw = true;
  }
  require(threw, "unwritable/invalid output directory fails loudly");
  if (!ok) return 1;
  std::cout << "diagnostic point recorder checks passed: " << out << '\n';
  return 0;
}
