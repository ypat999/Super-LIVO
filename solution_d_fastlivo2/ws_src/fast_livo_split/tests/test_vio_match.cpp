#include "fast_livo_split/vio_match.hpp"

#include <cmath>
#include <iostream>
#include <vector>

using fast_livo_split::VioReuseLimits;
using fast_livo_split::selectVioReuseCandidate;

namespace {
int failures = 0;
void check(bool ok, const char* message) {
  if (!ok) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

Eigen::Isometry3d pose(double x, double yaw = 0.0) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation().x() = x;
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}
}  // namespace

int main() {
  const std::vector<double> cuts{10.0, 10.1};
  auto p = fast_livo_split::matchFl2ImageCut(cuts, 10.001, 0.005, 0.25, true);
  check(p.ok && p.mode == "exact", "near-exact image cut preserved");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.05, 0.005, 0.25, true);
  check(p.ok && p.mode == "interpolated_pose" && p.left_index == 0 &&
            p.right_index == 1,
        "small complete bracket allows pose interpolation");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.05, 0.005, 0.04, true);
  check(!p.ok && p.reason == "bracket_gap_too_large",
        "large state hole rejects interpolation");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.05, 0.005, 0.25, false);
  check(!p.ok && p.reason == "interpolation_disabled",
        "interpolation switch restores strict matching");
  p = fast_livo_split::matchFl2ImageCut(cuts, 9.9, 0.005, 0.25, true);
  check(!p.ok && !p.wait_for_future && p.reason == "before_history",
        "old image never clamps to front");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.2, 0.005, 0.25, true);
  check(!p.ok && p.wait_for_future, "future image remains queued");
  p = fast_livo_split::matchFl2ImageCut({}, 10.2, 0.005, 0.25, true);
  check(!p.ok, "empty history rejected");
  p = fast_livo_split::matchFl2ImageCut(cuts, std::nan(""), 0.005, 0.25, true);
  check(!p.ok, "non-finite image time rejected");
  p = fast_livo_split::matchFl2ImageCut({10.0, 10.0}, 10.001, 0.005, 0.25, true);
  check(!p.ok && p.reason == "duplicate_history_time",
        "duplicate history timestamps never produce a match");
  p = fast_livo_split::matchFl2ImageCut({10.0, 9.9}, 9.95, 0.005, 0.25, true);
  check(!p.ok && p.reason == "non_monotonic_history",
        "out-of-order history is rejected before front/back access");
  p = fast_livo_split::matchFl2ImageCut({10.0, std::nan("")}, 10.001,
                                        0.005, 0.25, true);
  check(!p.ok && p.reason == "invalid_history_time",
        "non-finite history time rejected");

  const std::vector<double> times{10.0, 10.1};
  const std::vector<Eigen::Isometry3d> poses{pose(0.0), pose(0.05)};
  const std::vector<bool> unused{false, false};
  VioReuseLimits limits;

  auto c = selectVioReuseCandidate(times, poses, 10.08, unused, pose(0.04), limits);
  check(c.valid && c.index == 0 && c.image_dt > 0.079,
        "previous bounded scan selected for missing cut");
  std::vector<bool> used{true, false};
  c = selectVioReuseCandidate(times, poses, 10.08, used, pose(0.04), limits);
  check(!c.valid, "used scan is never donated twice");

  c = selectVioReuseCandidate(times, poses, 10.21, unused, pose(0.10), limits);
  check(!c.valid, "scan older than max age rejected");
  c = selectVioReuseCandidate(times, poses, 10.08, unused, pose(0.30), limits);
  check(!c.valid, "excessive translation rejected");
  c = selectVioReuseCandidate(times, poses, 10.08, unused, pose(0.04, 0.1), limits);
  check(!c.valid, "excessive rotation rejected");
  c = selectVioReuseCandidate(times, poses, 9.99, unused, pose(0.0), limits);
  check(!c.valid, "future scan cannot clamp to image");

  auto bad_times = times;
  bad_times[1] = std::nan("");
  c = selectVioReuseCandidate(bad_times, poses, 10.08, unused, pose(0.04), limits);
  check(c.valid, "non-finite unrelated scan skipped");
  bad_times[0] = std::nan("");
  c = selectVioReuseCandidate(bad_times, poses, 10.08, unused, pose(0.04), limits);
  check(!c.valid, "all non-finite times rejected");

  if (failures) {
    std::cerr << failures << " VIO reuse checks failed\n";
    return 1;
  }
  std::cout << "VIO reuse checks passed\n";
  return 0;
}
