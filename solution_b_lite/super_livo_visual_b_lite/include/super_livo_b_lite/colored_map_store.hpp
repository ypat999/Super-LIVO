#pragma once

#include "super_livo_b_lite/photometric.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <vector>

namespace superlivo_b_lite {

// Bounded, fixed-world-coordinate photometric map. Observations are retained
// in insertion order and are only visible to strictly later source frames.
// The caller is responsible for anchor-id uniqueness and thread safety.
class ColoredMapStore {
 public:
  explicit ColoredMapStore(std::size_t capacity) : capacity_(capacity) {
    if (capacity == 0) {
      throw std::invalid_argument("ColoredMapStore capacity must be positive");
    }
  }

  void resetEpoch(std::uint64_t epoch) {
    if (epoch == epoch_) return;
    items_.clear();
    epoch_ = epoch;
  }

  bool add(const PhotometricObservation& item) {
    if (item.map_epoch != epoch_ || !item.patch.valid() ||
        !item.p_w.allFinite() || item.source_frame == 0 ||
        !(item.sigma_gray > 0.0)) {
      ++rejected_invalid_;
      return false;
    }

    if (items_.size() == capacity_) items_.pop_front();
    items_.push_back(item);
    ++total_added_;
    return true;
  }

  std::vector<PhotometricObservation> candidates(
      std::uint64_t current_frame, std::size_t max_candidates) const {
    std::vector<PhotometricObservation> result;
    if (max_candidates == 0) return result;

    result.reserve(std::min(max_candidates, items_.size()));
    // Recent scans share more visibility and appearance with the current
    // frame. Old items remain in the bounded map but are considered later.
    for (auto it = items_.rbegin(); it != items_.rend(); ++it) {
      const PhotometricObservation& item = *it;
      if (item.map_epoch != epoch_ || item.source_frame >= current_frame) {
        continue;
      }
      result.push_back(item);
      if (result.size() == max_candidates) break;
    }
    return result;
  }

  std::size_t size() const { return items_.size(); }
  std::uint64_t epoch() const { return epoch_; }
  std::uint64_t totalAdded() const { return total_added_; }
  std::uint64_t rejectedInvalid() const { return rejected_invalid_; }
  std::size_t capacity() const { return capacity_; }

  void clear() { items_.clear(); }

 private:
  std::size_t capacity_;
  std::uint64_t epoch_{0};
  std::uint64_t total_added_{0};
  std::uint64_t rejected_invalid_{0};
  std::deque<PhotometricObservation> items_;
};

}  // namespace superlivo_b_lite
