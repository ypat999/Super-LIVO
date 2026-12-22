#include "super_livo_b_lite/colored_map_store.hpp"
#include "super_livo_b_lite/types.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

using superlivo_b_lite::BodyPose;
using superlivo_b_lite::ColoredMapStore;
using superlivo_b_lite::PhotometricObservation;

void require(bool condition, const char* expression, int line) {
  if (!condition) {
    std::cerr << "CHECK failed at line " << line << ": " << expression << '\n';
    std::exit(1);
  }
}

Eigen::Matrix3d rotation(const Eigen::Vector3d& axis_angle) {
  return Eigen::AngleAxisd(axis_angle.norm(), axis_angle.normalized())
      .toRotationMatrix();
}

PhotometricObservation makeMapItem(std::uint64_t frame,
                                   const Eigen::Vector3d& p_w) {
  PhotometricObservation item;
  item.source_frame = frame;
  item.map_epoch = 4;
  item.p_w = p_w;
  item.sigma_gray = 3.0;
  item.patch.offsets = {Eigen::Vector2d::Zero(), Eigen::Vector2d::UnitX()};
  item.patch.intensities = {10.0, 20.0};
  return item;
}

}  // namespace

#define CHECK(expression) require((expression), #expression, __LINE__)

int main() {
  constexpr std::uint64_t kFrame = 23;

  // This is the host saved after the LIO delta and before the visual ESKF
  // update, not a hypothetical post-visual-update host.
  BodyPose host_before;
  host_before.R_wb = rotation({0.08, -0.04, 0.12});
  host_before.p_wb = {1.2, -0.7, 0.35};

  // A nonzero visual correction makes accidental second-host/delta use
  // numerically visible instead of passing because both poses coincide.
  BodyPose host_after = host_before;
  host_after.R_wb =
      host_before.R_wb * rotation({0.006, 0.004, -0.005});
  host_after.p_wb += Eigen::Vector3d(0.025, -0.018, 0.012);

  const Eigen::Vector3d p_b(0.4, -0.25, 3.1);
  const Eigen::Vector3d expected_p_w =
      host_before.R_wb * p_b + host_before.p_wb;

  // The production mapping/projection helper receives the same saved host for
  // both uses of the already-deskewed body cloud.
  const Eigen::Vector3d map_p_w =
      superlivo_b_lite::deskewedBodyPointToWorld(host_before, p_b);
  const Eigen::Vector3d projection_p_w =
      superlivo_b_lite::deskewedBodyPointToWorld(host_before, p_b);
  CHECK(map_p_w.isApprox(expected_p_w, 1e-12));
  CHECK(projection_p_w.isApprox(expected_p_w, 1e-12));

  // Explicitly model the two forbidden operations: applying the posterior
  // host instead of the saved host, and composing another delta with p_w.
  const Eigen::Vector3d post_update_host_p_w =
      host_after.R_wb * p_b + host_after.p_wb;
  const Eigen::Vector3d second_delta_p_w =
      host_after.R_wb * map_p_w + host_after.p_wb;
  CHECK((post_update_host_p_w - expected_p_w).norm() > 1e-3);
  CHECK((second_delta_p_w - expected_p_w).norm() > 1.0);

  ColoredMapStore store(8);
  store.resetEpoch(4);
  PhotometricObservation historical =
      makeMapItem(kFrame - 1, Eigen::Vector3d(4.0, 5.0, 6.0));
  CHECK(store.add(historical));

  // Candidate retrieval happens before the ESKF update and before insertion
  // of frame N's newly built item.
  const auto observed_during_update = store.candidates(kFrame, 10);
  CHECK(observed_during_update.size() == 1);
  CHECK(observed_during_update.front().source_frame == kFrame - 1);

  PhotometricObservation current = makeMapItem(kFrame, map_p_w);
  CHECK(store.add(current));

  // Even if candidates are queried again after insertion within frame N, the
  // strict source-frame visibility rule prevents self-observation.
  CHECK(store.candidates(kFrame, 10).size() == 1);
  CHECK(store.candidates(kFrame, 10).front().source_frame == kFrame - 1);

  const auto later = store.candidates(kFrame + 1, 10);
  CHECK(later.size() == 2);
  const auto current_it =
      std::find_if(later.begin(), later.end(), [](const auto& item) {
        return item.source_frame == kFrame;
      });
  CHECK(current_it != later.end());
  CHECK(current_it->p_w.isApprox(expected_p_w, 1e-12));

  // Later host changes must not rewrite the fixed world coordinate. Reading
  // the map at kFrame+2 therefore returns exactly the inserted p_w.
  const auto still_later = store.candidates(kFrame + 2, 10);
  for (const auto& item : still_later) {
    if (item.source_frame == kFrame) {
      CHECK(item.p_w.isApprox(expected_p_w, 1e-12));
    }
  }

  std::cout << "mapping coordinate contract tests PASS\n";
  return 0;
}
