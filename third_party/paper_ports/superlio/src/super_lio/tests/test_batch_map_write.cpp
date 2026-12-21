// ROS-free regression for the DALIO batch/map-write boundary.  UpdateMap is
// linked from liblio, but this fixture supplies an initialized identity ESKF
// and a real OctVoxMap; no ROS playback or observation pipeline is needed.

#include "lio/super_lio.h"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace LI2Sup;

namespace {

class TestLio : public SuperLIO {
 public:
  using SuperLIO::dalio_summary_;
  using SuperLIO::ds_undistort_;
  using SuperLIO::ivox_;
  using SuperLIO::kf_;
  using SuperLIO::OctVoxMapType;
  using SuperLIO::map_input_points_last_;
  using SuperLIO::map_write_last_;
  using SuperLIO::points_body_v3_;
  using SuperLIO::UpdateMap;
};

struct Fixture {
  TestLio lio;
  std::filesystem::path diag_dir;

  explicit Fixture(const std::filesystem::path& dir) {
    lio.kf_ = std::make_shared<ESKF>();
    lio.ivox_ = std::make_shared<TestLio::OctVoxMapType>(
        TestLio::OctVoxMapType::Options(0.5f, 10000));
    lio.ds_undistort_ = std::make_shared<BASIC::PointCloudType>();

    // Distinct coarse cells make every inserted point observable through the
    // authoritative map size and adaptive root count.
    constexpr std::size_t kPoints = 40;
    lio.ds_undistort_->reserve(kPoints);
    lio.points_body_v3_.reserve(kPoints);
    for (std::size_t i = 0; i < kPoints; ++i) {
      const float x = static_cast<float>(3 * i) + 0.1f;
      const float y = 0.15f + 0.01f * static_cast<float>(i);
      const float z = 0.2f;
      BASIC::PointType point;
      point.x = x;
      point.y = y;
      point.z = z;
      lio.ds_undistort_->push_back(point);
      lio.points_body_v3_.emplace_back(x, y, z);
    }

    lio.dalio_summary_ = dalio::FrameSummary{};
    lio.dalio_summary_.valid = true;
    lio.dalio_summary_.processed_points = 5;
    lio.dalio_summary_.selected_points = 4;
    lio.dalio_summary_.early_stopped = true;
    lio.dalio_summary_.all_batches_processed = false;

    g_map_freeze = false;
    g_time_eva = false;
    g_multimap_en = true;
    g_multimap_min_points = 100000;  // avoid splits; this test counts roots
    g_multimap_max_nodes = 100000;
    g_paper_map_diag_en = true;
    g_dalio_batch_en = false;
    g_dalio_batch_diagnostic_en = false;
    g_dalio_suppression_en = false;
    g_dalio_shadow_en = false;
    g_paper_debug_dir = dir.string();
  }

  ~Fixture() {
    g_paper_debug_dir.clear();
    g_paper_map_diag_en = false;
    g_multimap_en = false;
  }
};

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> fields;
  std::string field;
  std::stringstream stream(line);
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}

int checkMapCsv(const std::filesystem::path& dir) {
  std::ifstream input(dir / "paper_map.csv");
  std::string header;
  std::string row;
  if (!std::getline(input, header) || !std::getline(input, row)) {
    std::cerr << "paper_map.csv header/row missing\n";
    return 6;
  }
  const auto names = splitCsv(header);
  const auto values = splitCsv(row);
  if (names.size() != 26 || values.size() != names.size()) {
    std::cerr << "paper_map.csv column mismatch: header=" << names.size()
              << " row=" << values.size() << "\n";
    return 7;
  }
  for (std::size_t i = 20; i < values.size(); ++i) {
    std::size_t consumed = 0;
    double value = std::stod(values[i], &consumed);
    if (consumed == 0 || !std::isfinite(value) || value < 0.0) {
      std::cerr << "invalid map timing column " << names[i] << "\n";
      return 8;
    }
  }
  return 0;
}

int runCase(const std::filesystem::path& dir, bool write) {
  Fixture fixture(dir);
  const std::size_t expected = fixture.lio.ds_undistort_->size();
  fixture.lio.UpdateMap(write);

  if (fixture.lio.map_input_points_last_ != expected ||
      fixture.lio.map_write_last_ != write) {
    std::cerr << "UpdateMap did not retain full input/write metadata\n";
    return 1;
  }
  if (write) {
    if (fixture.lio.ivox_->mapSize() != expected) {
      std::cerr << "batch suffix missing from authoritative map: "
                << fixture.lio.ivox_->mapSize() << " vs " << expected << "\n";
      return 2;
    }
    const auto stats = fixture.lio.ivox_->adaptiveStats();
    if (stats.roots != expected || stats.points != expected) {
      std::cerr << "batch suffix missing from adaptive index: roots="
                << stats.roots << " points=" << stats.points
                << " expected=" << expected << "\n";
      return 3;
    }
  } else if (fixture.lio.ivox_->mapSize() != 0 ||
             fixture.lio.ivox_->adaptiveStats().points != 0) {
    std::cerr << "write=false unexpectedly mutated the map\n";
    return 4;
  }
  return checkMapCsv(dir);
}

}  // namespace

int main() {
  std::error_code ec;
  const auto base = std::filesystem::temp_directory_path(ec) /
                    "superlio_batch_map_write_test";
  std::filesystem::remove_all(base, ec);
  std::filesystem::create_directories(base, ec);
  if (ec) {
    std::cerr << "cannot create temporary diagnostic directory\n";
    return 5;
  }

  int rc = runCase(base / "write", true);
  if (rc != 0) return rc;
  rc = runCase(base / "no_write", false);
  if (rc != 0) return rc;

  std::cout << "test_batch_map_write: PASS (40/40 points despite prefix=5)\n";
  return 0;
}
