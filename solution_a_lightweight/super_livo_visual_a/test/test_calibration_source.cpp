#include <cstdio>
#include <fstream>
#include <string>

#include "super_livo_common/calibration_source.hpp"

namespace {

int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message.c_str());
    ++failures;
  }
}

std::string writeCalib(const std::string& name, const std::string& body) {
  const std::string path = "/tmp/" + name + ".txt";
  std::ofstream out(path);
  out << body;
  return path;
}

}  // namespace

int main() {
  const std::string identity =
      "Rcl: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n"
      "Pcl: [0.01, 0.02, -0.03]\n"
      "cam_fx: 1000\ncam_fy: 1000\ncam_cx: 320\ncam_cy: 240\n"
      "cam_d0: 0\ncam_d1: 0\ncam_d2: 0\ncam_d3: 0\n";

  superlivo_common::CalibrationData good;
  std::string err;
  const std::string good_path = writeCalib("a_calib_good", identity);
  check(superlivo_common::loadFastCalib(good_path, good, err),
        "complete valid calibration should load: " + err);
  check(good.has_extrinsics && good.Rcl.size() == 9 && good.Pcl.size() == 3,
        "valid Rcl/Pcl must both be retained");

  const std::string missing_p = writeCalib(
      "a_calib_missing_p", "Rcl: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n");
  superlivo_common::CalibrationData partial;
  check(!superlivo_common::loadFastCalib(missing_p, partial, err),
        "Rcl without Pcl must fail instead of producing a zero translation");
  check(!partial.has_extrinsics && partial.Rcl.empty() && partial.Pcl.empty(),
        "failed partial extrinsics must not leak into merge");

  const std::string bad_r = writeCalib(
      "a_calib_bad_r",
      "Rcl: [1, 0, 0, 0, 1, 0, 0, 0, 2]\nPcl: [0, 0, 0]\n");
  superlivo_common::CalibrationData invalid;
  check(!superlivo_common::loadFastCalib(bad_r, invalid, err),
        "non-orthonormal/scaled Rcl must be rejected: " + err);
  check(!invalid.has_extrinsics, "invalid rotation must not override YAML");

  superlivo_common::CalibrationData yaml;
  yaml.has_extrinsics = true;
  yaml.Rcl = {9, 9, 9, 9, 9, 9, 9, 9, 9};
  yaml.Pcl = {7, 7, 7};
  const auto merged = superlivo_common::mergeCalibration(partial, yaml);
  check(merged.has_extrinsics && merged.Pcl == yaml.Pcl && merged.Rcl == yaml.Rcl,
        "failed FAST-Calib parse must preserve dataset YAML extrinsics");

  std::remove(good_path.c_str());
  std::remove(missing_p.c_str());
  std::remove(bad_r.c_str());
  if (failures == 0) std::puts("test_calibration_source: ALL PASS");
  return failures == 0 ? 0 : 1;
}
