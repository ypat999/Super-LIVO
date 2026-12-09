#include "rs_diagnostics.h"

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::vector<std::string> splitCsv(const std::string &line) {
  std::vector<std::string> fields;
  std::string current;
  bool quoted = false;
  for (char c : line) {
    if (c == '"') {
      quoted = !quoted;
    } else if (c == ',' && !quoted) {
      fields.push_back(current);
      current.clear();
    } else {
      current.push_back(c);
    }
  }
  fields.push_back(current);
  return fields;
}

}  // namespace

int main() {
  using namespace paper_ports::fl2;
  const std::string dir = "/tmp/fl2_rs_diagnostics_test";
  std::system(("mkdir -p " + dir).c_str());
  RsFrameLogger logger;
  std::string error;
  if (!logger.open(dir, &error)) return 1;

  RsConfig config;
  config.readout_time_sec = 0.01;
  Trajectory trajectory = makeLocalMotionTrajectory(
      100.0, 100.01, 100.005, 0.5, Eigen::Matrix3d::Identity(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), MotionSample{}, 0.0,
      KnotBudget{});
  FrameRsStats projection;
  FrameRsStats residual;
  logger.writeFrame(7, 100.005, 100.0, 100.01, trajectory, projection, residual,
                    2, 1, 12.5, 0.01, 4, 321, 9, 10, 2, 4, 5.5, 6.5, 7.5,
                    8.5, true, false);
  const std::string path = logger.path();
  logger.flush();

  std::ifstream input(path);
  std::string header, row;
  std::getline(input, header);
  std::getline(input, row);
  const auto columns = splitCsv(header);
  const auto values = splitCsv(row);
  if (columns.size() != values.size()) return 2;
  if (columns.size() != 43) return 3;

  auto value = [&](const std::string &name) {
    for (size_t i = 0; i < columns.size(); ++i)
      if (columns[i] == name) return values[i];
    return std::string("<missing>");
  };
  if (value("kmax") != "4") return 4;
  if (value("map_created") != "4") return 5;
  if (value("map_candidates") != "321") return 6;
  if (value("features_created") != "9") return 7;
  if (value("color_projected") != "10") return 8;
  if (value("color_rejected") != "2") return 9;
  if (value("augmented_requested") != "1" || value("augmented_active") != "0") return 10;
  if (value("trajectory_model") != "local_constant_motion_nominal") return 11;
  if (value("status") != "no_cross_covariance") return 12;
  return 0;
}
