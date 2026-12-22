#include "super_livo_b_lite/colored_map_store.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

void require(bool condition, const char* expression, int line) {
  if (condition) return;
  std::cerr << "CHECK failed at line " << line << ": " << expression << '\n';
  std::exit(1);
}

}  // namespace

#define CHECK(expression) require((expression), #expression, __LINE__)

using superlivo_b_lite::ColoredMapStore;
using superlivo_b_lite::PhotometricObservation;

namespace {

PhotometricObservation makeObservation(std::uint64_t source_frame,
                                       std::uint64_t observation_id) {
  PhotometricObservation item;
  item.observation_id = observation_id;
  item.anchor_id = observation_id + 1000;
  item.map_epoch = 0;
  item.source_frame = source_frame;
  item.source_stamp = static_cast<double>(source_frame) * 0.1;
  item.p_w = Eigen::Vector3d(static_cast<double>(source_frame),
                             2.0 * static_cast<double>(source_frame), -3.0);
  item.patch.offsets = {Eigen::Vector2d::Zero(), Eigen::Vector2d::UnitX()};
  item.patch.intensities = {10.0, 20.0};
  item.sigma_gray = 2.5;
  item.quality = 0.9;
  return item;
}

void checkEmptyAndInvalidAdds() {
  bool threw_invalid_argument = false;
  try {
    ColoredMapStore invalid_capacity(0);
    (void)invalid_capacity;
  } catch (const std::invalid_argument&) {
    threw_invalid_argument = true;
  }
  CHECK(threw_invalid_argument);

  ColoredMapStore store(3);
  CHECK(store.capacity() == 3);
  CHECK(store.size() == 0);
  CHECK(store.epoch() == 0);
  CHECK(store.totalAdded() == 0);
  CHECK(store.rejectedInvalid() == 0);
  CHECK(store.candidates(100, 10).empty());
  CHECK(store.candidates(100, 0).empty());

  CHECK(!store.add(PhotometricObservation{}));
  std::uint64_t rejected = 1;

  PhotometricObservation bad_epoch = makeObservation(1, 1);
  bad_epoch.map_epoch = 9;
  CHECK(!store.add(bad_epoch));
  ++rejected;

  PhotometricObservation empty_patch = makeObservation(1, 2);
  empty_patch.patch.offsets.clear();
  empty_patch.patch.intensities.clear();
  CHECK(!store.add(empty_patch));
  ++rejected;

  PhotometricObservation mismatched_patch = makeObservation(1, 3);
  mismatched_patch.patch.intensities.pop_back();
  CHECK(!store.add(mismatched_patch));
  ++rejected;

  PhotometricObservation non_finite_position = makeObservation(1, 4);
  non_finite_position.p_w.y() =
      std::numeric_limits<double>::quiet_NaN();
  CHECK(!store.add(non_finite_position));
  ++rejected;

  PhotometricObservation zero_frame = makeObservation(0, 5);
  CHECK(!store.add(zero_frame));
  ++rejected;

  PhotometricObservation zero_sigma = makeObservation(1, 6);
  zero_sigma.sigma_gray = 0.0;
  CHECK(!store.add(zero_sigma));
  ++rejected;

  PhotometricObservation negative_sigma = makeObservation(1, 7);
  negative_sigma.sigma_gray = -1.0;
  CHECK(!store.add(negative_sigma));
  ++rejected;

  PhotometricObservation nan_sigma = makeObservation(1, 8);
  nan_sigma.sigma_gray = std::numeric_limits<double>::quiet_NaN();
  CHECK(!store.add(nan_sigma));
  ++rejected;

  CHECK(store.size() == 0);
  CHECK(store.totalAdded() == 0);
  CHECK(store.rejectedInvalid() == rejected);
}

void checkStrictFrameVisibilityAndSnapshot() {
  ColoredMapStore store(4);
  PhotometricObservation original = makeObservation(7, 70);
  CHECK(store.add(original));

  CHECK(store.candidates(0, 10).empty());
  CHECK(store.candidates(7, 10).empty());
  std::vector<PhotometricObservation> visible = store.candidates(8, 10);
  CHECK(visible.size() == 1);
  CHECK(visible.front().observation_id == 70);
  CHECK(visible.front().p_w.isApprox(original.p_w));

  original.p_w = Eigen::Vector3d(99.0, 98.0, 97.0);
  original.patch.intensities[0] = 250.0;
  visible.front().p_w.x() = -123.0;

  visible = store.candidates(8, 10);
  CHECK(visible.size() == 1);
  CHECK(visible.front().p_w.isApprox(Eigen::Vector3d(7.0, 14.0, -3.0)));
  CHECK(visible.front().patch.intensities[0] == 10.0);
  CHECK(store.totalAdded() == 1);
  CHECK(store.rejectedInvalid() == 0);
}

void checkFifoEviction() {
  ColoredMapStore store(2);
  CHECK(store.add(makeObservation(1, 10)));
  CHECK(store.add(makeObservation(2, 20)));
  CHECK(store.size() == 2);
  CHECK(store.add(makeObservation(3, 30)));

  CHECK(store.size() == 2);
  CHECK(store.totalAdded() == 3);
  CHECK(store.rejectedInvalid() == 0);

  std::vector<PhotometricObservation> visible = store.candidates(4, 10);
  CHECK(visible.size() == 2);
  CHECK(visible[0].observation_id == 30);
  CHECK(visible[1].observation_id == 20);
  CHECK(visible[0].source_frame == 3);
  CHECK(visible[1].source_frame == 2);

  visible = store.candidates(3, 10);
  CHECK(visible.size() == 1);
  CHECK(visible.front().observation_id == 20);
}

void checkEpochResetAndClear() {
  ColoredMapStore store(2);
  CHECK(store.add(makeObservation(1, 10)));

  store.resetEpoch(0);
  CHECK(store.epoch() == 0);
  CHECK(store.size() == 1);

  store.resetEpoch(5);
  CHECK(store.epoch() == 5);
  CHECK(store.size() == 0);

  PhotometricObservation old_epoch = makeObservation(2, 20);
  old_epoch.map_epoch = 0;
  CHECK(!store.add(old_epoch));
  CHECK(store.size() == 0);
  CHECK(store.rejectedInvalid() == 1);

  PhotometricObservation current_epoch = makeObservation(2, 30);
  current_epoch.map_epoch = 5;
  CHECK(store.add(current_epoch));
  CHECK(store.size() == 1);

  store.resetEpoch(5);
  CHECK(store.epoch() == 5);
  CHECK(store.size() == 1);

  store.clear();
  CHECK(store.epoch() == 5);
  CHECK(store.size() == 0);
  CHECK(store.capacity() == 2);
  CHECK(store.totalAdded() == 2);
  CHECK(store.rejectedInvalid() == 1);
  CHECK(store.candidates(10, 10).empty());

  PhotometricObservation after_clear = makeObservation(3, 40);
  after_clear.map_epoch = 5;
  CHECK(store.add(after_clear));
  CHECK(store.size() == 1);
  CHECK(store.candidates(4, 10).size() == 1);
}

void checkMaxCandidatesAndRecentFirstOrder() {
  ColoredMapStore store(8);
  for (std::uint64_t frame = 1; frame <= 5; ++frame) {
    CHECK(store.add(makeObservation(frame, frame * 10)));
  }

  CHECK(store.candidates(6, 0).empty());

  std::vector<PhotometricObservation> visible = store.candidates(6, 2);
  CHECK(visible.size() == 2);
  CHECK(visible[0].observation_id == 50);
  CHECK(visible[1].observation_id == 40);

  visible = store.candidates(6, 3);
  CHECK(visible.size() == 3);
  CHECK(visible[0].observation_id == 50);
  CHECK(visible[1].observation_id == 40);
  CHECK(visible[2].observation_id == 30);

  visible = store.candidates(6, 100);
  CHECK(visible.size() == 5);
  for (std::size_t i = 0; i < visible.size(); ++i) {
    CHECK(visible[i].observation_id == (5 - i) * 10);
  }

  visible = store.candidates(3, 100);
  CHECK(visible.size() == 2);
  CHECK(visible[0].observation_id == 20);
  CHECK(visible[1].observation_id == 10);
}

}  // namespace

int main() {
  checkEmptyAndInvalidAdds();
  checkStrictFrameVisibilityAndSnapshot();
  checkFifoEviction();
  checkEpochResetAndClear();
  checkMaxCandidatesAndRecentFirstOrder();
  std::cout << "colored_map_store tests PASS\n";
  return 0;
}
