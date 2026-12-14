#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Core>

namespace super_livo_visual_b {

/// Causal per-scan color view selection.
///
/// Each input point may receive one valid RGB observation from the current
/// image and several already available historical images. Observations are
/// ranked by camera-centre distance, matching the offline KNN selection
/// criterion. No geometry is changed and no future view is involved.
class OnlineViewFusion {
 public:
  static constexpr int kMaxViews = 3;

  OnlineViewFusion(std::size_t point_count, int max_views, int min_views)
      : slots_(point_count), counts_(point_count, 0) {
    max_views_ = std::clamp(max_views, 1, kMaxViews);
    min_views_ = std::clamp(min_views, 1, max_views_);
  }

  void add(std::size_t index, const Eigen::Vector3f& rgb, float distance_sq,
           float quality) {
    if (index >= slots_.size() || !rgb.allFinite() ||
        !std::isfinite(distance_sq) || distance_sq < 0.0F || quality <= 0.0F) {
      return;
    }
    auto& views = slots_[index];
    std::uint8_t count = counts_[index];
    if (count == static_cast<std::uint8_t>(max_views_) &&
        distance_sq >= views[count - 1].distance_sq) {
      return;
    }

    const int pos = count < static_cast<std::uint8_t>(max_views_)
                        ? count
                        : max_views_ - 1;
    views[pos] = Observation{rgb, distance_sq, quality};
    if (count < static_cast<std::uint8_t>(max_views_)) {
      counts_[index] = static_cast<std::uint8_t>(count + 1);
    }

    // Top-K is tiny; insertion sort avoids per-point dynamic allocation.
    for (int i = pos; i > 0; --i) {
      if (views[i - 1].distance_sq <= views[i].distance_sq) break;
      std::swap(views[i - 1], views[i]);
    }
  }

  std::size_t viewCount(std::size_t index) const {
    return index < counts_.size() ? counts_[index] : 0;
  }

  bool enoughViews(std::size_t index) const {
    return viewCount(index) >= static_cast<std::size_t>(min_views_);
  }

  /// Returns the KNN median/average when enough views exist. The caller keeps
  /// the original current-frame color when this returns false.
  bool fusedColor(std::size_t index, Eigen::Vector3f& rgb, float& quality) const {
    if (index >= slots_.size() || !enoughViews(index)) return false;
    const int n = counts_[index];
    std::array<float, kMaxViews> r{};
    std::array<float, kMaxViews> g{};
    std::array<float, kMaxViews> b{};
    float best_quality = 0.0F;
    for (int i = 0; i < n; ++i) {
      const auto& obs = slots_[index][i];
      r[i] = obs.rgb.x();
      g[i] = obs.rgb.y();
      b[i] = obs.rgb.z();
      best_quality = std::max(best_quality, obs.quality);
    }
    rgb = Eigen::Vector3f(medianChannel(r, n), medianChannel(g, n),
                          medianChannel(b, n));
    quality = best_quality;
    return rgb.allFinite() && std::isfinite(quality) && quality > 0.0F;
  }

  int maxViews() const { return max_views_; }
  int minViews() const { return min_views_; }

 private:
  struct Observation {
    Eigen::Vector3f rgb{Eigen::Vector3f::Zero()};
    float distance_sq{std::numeric_limits<float>::infinity()};
    float quality{0.0F};
  };

  static float medianChannel(std::array<float, kMaxViews>& values, int n) {
    std::sort(values.begin(), values.begin() + n);
    if (n % 2 == 1) return values[n / 2];
    return 0.5F * (values[n / 2 - 1] + values[n / 2]);
  }

  std::vector<std::array<Observation, kMaxViews>> slots_;
  std::vector<std::uint8_t> counts_;
  int max_views_{3};
  int min_views_{2};
};

}  // namespace super_livo_visual_b
