#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_a {

// Independent IMU-propagated pose segment after the latest LiDAR posterior.
// It must never be mixed into the posterior history: samples at or before the
// posterior stamp are rejected, and a new posterior clears the whole segment.
// Rotation is interpolated with SO(3) exp/log and translation linearly.
class FuturePoseBuffer {
 public:
  enum class Lookup { kPosterior, kOk, kNoSegment, kTooNew, kGap, kInvalid };

  struct Stats {
    std::uint64_t accepted{0};
    std::uint64_t duplicate{0};
    std::uint64_t reordered{0};
    std::uint64_t before_posterior{0};
    std::uint64_t invalid{0};
    std::uint64_t posterior_reset{0};
  };

  void reset() {
    samples_.clear();
    posterior_stamp_ = -1.0;
    posterior_T_wl_.setIdentity();
  }

  void setPosterior(double stamp, const Eigen::Matrix4d& T_wl) {
    if (!std::isfinite(stamp) || !T_wl.allFinite()) return;
    if (posterior_stamp_ >= 0.0 && stamp <= posterior_stamp_ + kEps) return;
    if (posterior_stamp_ >= 0.0) {
      ++stats_.posterior_reset;
    }
    posterior_stamp_ = stamp;
    posterior_T_wl_ = T_wl;
    samples_.clear();
  }

  bool add(double stamp, const Eigen::Matrix4d& T_wl) {
    if (!std::isfinite(stamp) || !T_wl.allFinite()) {
      ++stats_.invalid;
      return false;
    }
    if (posterior_stamp_ < 0.0) {
      ++stats_.before_posterior;
      return false;
    }
    if (stamp <= posterior_stamp_ + kEps) {
      ++stats_.before_posterior;
      return false;
    }
    if (!samples_.empty() && stamp <= samples_.back().stamp + kEps) {
      if (std::abs(stamp - samples_.back().stamp) <= kEps) {
        ++stats_.duplicate;
      } else {
        ++stats_.reordered;
      }
      return false;
    }
    samples_.push_back({stamp, T_wl});
    // Keep a bounded short future segment. At IMU rate this is still ample for
    // image scheduling; old samples are useless once a posterior arrives.
    while (samples_.size() > 400) samples_.pop_front();
    ++stats_.accepted;
    return true;
  }

  Lookup lookup(double stamp, Eigen::Matrix4d& T_wl,
                double max_gap_s = 0.25) const {
    if (!std::isfinite(stamp) || !std::isfinite(max_gap_s) || max_gap_s <= 0.0) {
      return Lookup::kInvalid;
    }
    if (posterior_stamp_ < 0.0 || stamp <= posterior_stamp_ + kEps) {
      return Lookup::kPosterior;
    }
    if (samples_.empty()) return Lookup::kNoSegment;
    if (stamp > samples_.back().stamp + kEps) return Lookup::kTooNew;
    if (stamp < samples_.front().stamp) {
      if (stamp - posterior_stamp_ > max_gap_s) return Lookup::kGap;
      return interpolate(posterior_stamp_, posterior_T_wl_, samples_.front(),
                         stamp, T_wl, max_gap_s)
                 ? Lookup::kOk
                 : Lookup::kGap;
    }
    for (std::size_t i = 1; i < samples_.size(); ++i) {
      const Sample& b = samples_[i];
      const Sample& a = samples_[i - 1];
      if (stamp > b.stamp + kEps) continue;
      if (stamp < a.stamp - kEps) return Lookup::kGap;
      return interpolate(a.stamp, a.T_wl, b, stamp, T_wl, max_gap_s)
                 ? Lookup::kOk
                 : Lookup::kGap;
    }
    return Lookup::kTooNew;
  }

  double posteriorStamp() const { return posterior_stamp_; }
  double newestStamp() const {
    return samples_.empty() ? posterior_stamp_ : samples_.back().stamp;
  }
  std::size_t size() const { return samples_.size(); }
  const Stats& stats() const { return stats_; }

 private:
  static constexpr double kEps = 1e-7;
  struct Sample {
    double stamp{0.0};
    Eigen::Matrix4d T_wl{Eigen::Matrix4d::Identity()};
  };

  static bool interpolate(double t0, const Eigen::Matrix4d& T0,
                          const Sample& b, double t,
                          Eigen::Matrix4d& out, double max_gap_s) {
    const double dt = b.stamp - t0;
    if (!(dt > kEps) || dt > max_gap_s || t < t0 - kEps ||
        t > b.stamp + kEps || !T0.allFinite() || !b.T_wl.allFinite()) {
      return false;
    }
    const double a = std::clamp((t - t0) / dt, 0.0, 1.0);
    const Eigen::Quaterniond q0(T0.block<3, 3>(0, 0));
    const Eigen::Quaterniond q1(b.T_wl.block<3, 3>(0, 0));
    if (q0.norm() < 1e-12 || q1.norm() < 1e-12) return false;
    out.setIdentity();
    out.block<3, 3>(0, 0) = q0.slerp(a, q1).normalized().toRotationMatrix();
    out.block<3, 1>(0, 3) =
        (1.0 - a) * T0.block<3, 1>(0, 3) + a * b.T_wl.block<3, 1>(0, 3);
    return out.allFinite();
  }

  double posterior_stamp_{-1.0};
  Eigen::Matrix4d posterior_T_wl_{Eigen::Matrix4d::Identity()};
  std::deque<Sample> samples_;
  Stats stats_;
};

}  // namespace superlivo_a
