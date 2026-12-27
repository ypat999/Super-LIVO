#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_a {

/// Lightweight, causal feature-ID anchored world points for navigation.
/// This class performs no image matching itself; callers provide verified
/// feature observations and the current reprojection mismatch.
class PersistentVisualAnchor {
 public:
  enum class Quality : std::uint8_t {
    kPending = 0,   // newly associated / recovering; not a trusted constraint
    kNormal = 1,    // verified in ordinary conditions
    kHealthy = 2,   // verified during healthy LiDAR/visual conditions
    kDegraded = 3,  // created during degeneracy; permanently lower trust
  };

  enum class Source : std::uint8_t {
    kUnknown = 0,
    kCurrentLidarMap = 1,
    kHistorical = 2,
    kInherited = 3,
  };

  struct Options {
    // Conservative initial values for unit tests/experiments. Task 8 must
    // calibrate them from A0 noise, frame rate and memory; NOT copied from B.
    double keep_sec{5.0};
    int max_anchors{4000};
    int mismatch_streak{3};
    int recovery_success_frames{3};
    int verification_frames{3};
    double warn_pixel_error{8.0};
    double recovery_pixel_error{5.0};
    double sigma_anchor_m{0.05};
    double age_sigma_rate{0.002};  // additional position sigma per second
    double degraded_variance_scale{4.0};
    double pending_variance_scale{4.0};
    double mismatch_variance_scale{4.0};
    double global_mismatch_fraction{0.6};
    bool allow_candidate_constraints{false};
    bool allow_normal_geometry_update{true};
  };

  struct Observation {
    int feature_id{-1};
    double stamp{0.0};
    Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
    double pixel_error{0.0};
    /// Reprojection error of the CURRENT LiDAR depth at this feature. <0 means
    /// unavailable; pending promotion then relies on pixel_error only.
    double current_depth_error{-1.0};
    bool valid{false};
    bool lidar_degraded{false};
    bool allow_geometry_update{false};
    Source source{Source::kCurrentLidarMap};
    double anchor_sigma_m{-1.0};  // <0 uses options.sigma_anchor_m
  };

  struct Entry {
    int feature_id{-1};
    Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d base_covariance{Eigen::Matrix3d::Identity()};
    double created{0.0};
    double last_seen{0.0};
    Quality quality{Quality::kPending};
    Source source{Source::kUnknown};
    int mismatch_count{0};
    int consecutive_good{0};
    int good_streak{0};
    bool isolated{false};
    std::uint64_t revision{0};
  };

  struct Result {
    bool accepted{false};       // observation passed validity/global protection
    bool usable{false};         // entry may contribute a constraint this frame
    bool created{false};
    bool isolated_now{false};
    bool recovered{false};
    bool geometry_replaced{false};
    Quality quality{Quality::kPending};
    Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity()};
    double age_s{0.0};
    double variance_scale{1.0};
  };

  struct Diagnostics {
    std::size_t anchors{0};
    std::size_t healthy{0};
    std::size_t normal{0};
    std::size_t degraded{0};
    std::size_t pending{0};
    std::size_t isolated{0};
    std::uint64_t created_total{0};
    std::uint64_t rejected_invalid{0};
    std::uint64_t rejected_global{0};
    std::uint64_t mismatch_total{0};
    std::uint64_t isolated_total{0};
    std::uint64_t recovered_total{0};
    std::uint64_t expired_total{0};
    std::uint64_t evicted_total{0};
    std::uint64_t geometry_replaced_total{0};
    bool global_protected{false};
  };

  explicit PersistentVisualAnchor(const Options& options) : opt_(options) {
    opt_.max_anchors = std::max(1, opt_.max_anchors);
  }

  void setGlobalMismatchFraction(double fraction) {
    global_fraction_ = std::clamp(fraction, 0.0, 1.0);
    global_protected_ = global_fraction_ > opt_.global_mismatch_fraction;
  }
  bool globalProtected() const { return global_protected_; }

  Result observe(const Observation& obs) {
    Result out;
    if (!obs.valid || obs.feature_id <= 0 || !std::isfinite(obs.stamp) ||
        !obs.p_world.allFinite() || !std::isfinite(obs.pixel_error) ||
        (obs.anchor_sigma_m >= 0.0 && !std::isfinite(obs.anchor_sigma_m)) ||
        obs.anchor_sigma_m == 0.0 || obs.pixel_error < 0.0) {
      ++diag_.rejected_invalid;
      return out;
    }
    if (global_protected_) {
      ++diag_.rejected_global;
      diag_.global_protected = true;
      if (const auto existing = anchors_.find(obs.feature_id);
          existing != anchors_.end()) {
        fillResult(out, existing->second, obs.stamp, false);
      } else {
        // Preserve the candidate coordinates in diagnostics without inserting
        // a new entry during a global anomaly.
        out.p_world = obs.p_world;
        out.quality = obs.lidar_degraded ? Quality::kDegraded : Quality::kPending;
      }
      return out;  // Do not isolate/refresh/replace anchors during global anomaly.
    }
    diag_.global_protected = false;

    auto it = anchors_.find(obs.feature_id);
    if (it == anchors_.end()) {
      Entry e;
      e.feature_id = obs.feature_id;
      e.p_world = obs.p_world;
      e.created = e.last_seen = obs.stamp;
      e.source = obs.source;
      e.quality = obs.lidar_degraded ? Quality::kDegraded : Quality::kPending;
      const double s = obs.anchor_sigma_m > 0 ? obs.anchor_sigma_m : opt_.sigma_anchor_m;
      e.base_covariance = Eigen::Matrix3d::Identity()*s*s;
      auto [inserted, ok] = anchors_.emplace(obs.feature_id, e);
      it = inserted;
      out.created = true;
      ++diag_.created_total;
      makeRoom();
    }
    Entry& e = it->second;
    const bool good = obs.pixel_error <= opt_.warn_pixel_error;
    const bool recovery_good = obs.pixel_error <= opt_.recovery_pixel_error;
    out.quality = e.quality;

    if (e.isolated) {
      if (!recovery_good) {
        e.consecutive_good = 0;
        return out;
      }
      ++e.consecutive_good;
      e.last_seen = obs.stamp;
      if (e.consecutive_good >= opt_.recovery_success_frames) {
        e.isolated = false;
        e.mismatch_count = 0;
        e.good_streak = 0;
        e.consecutive_good = 0;
        e.quality = obs.lidar_degraded ? Quality::kDegraded : Quality::kPending;
        ++diag_.recovered_total;
        out.recovered = true;
      } else {
        return out;
      }
    } else if (!good) {
      // A candidate that has never been verified is not a trusted historical
      // anchor: repeated failure resets verification rather than being counted
      // as isolation of a healthy map point.
      if (e.quality == Quality::kPending) {
        e.good_streak = 0;
        e.consecutive_good = 0;
        return out;
      }
      ++e.mismatch_count;
      ++diag_.mismatch_total;
      e.good_streak = 0;
      if (e.mismatch_count >= opt_.mismatch_streak) {
        e.isolated = true;
        e.consecutive_good = 0;
        ++diag_.isolated_total;
        out.isolated_now = true;
      }
      // Mismatched observations neither refresh lifetime nor replace XYZ.
      fillResult(out, e, obs.stamp, false);
      return out;
    } else {
      const bool current_consistent = obs.current_depth_error < 0.0 ||
          obs.current_depth_error <= opt_.recovery_pixel_error;
      if (!current_consistent && e.quality == Quality::kPending) {
        e.good_streak = 0;
        return out;
      }
      e.mismatch_count = 0;
      e.last_seen = obs.stamp;
      if (current_consistent) ++e.good_streak;
      if (e.quality == Quality::kPending &&
          e.good_streak >= opt_.verification_frames) {
        e.quality = obs.lidar_degraded ? Quality::kDegraded : Quality::kNormal;
      } else if (e.quality == Quality::kNormal && !obs.lidar_degraded &&
                 e.good_streak >= opt_.verification_frames) {
        e.quality = Quality::kHealthy;
      }
      // A healthy historical anchor is immutable. Candidate/normal geometry
      // may only be replaced with an explicitly allowed healthy map observation.
      if (obs.allow_geometry_update &&
          opt_.allow_normal_geometry_update && !obs.lidar_degraded &&
          e.quality != Quality::kHealthy && e.quality != Quality::kDegraded &&
          obs.source == Source::kCurrentLidarMap) {
        const double delta = (obs.p_world-e.p_world).norm();
        if (delta <= opt_.sigma_anchor_m*3.0) {
          e.p_world = obs.p_world;
          ++e.revision;
          ++diag_.geometry_replaced_total;
          out.geometry_replaced = true;
        }
      }
    }
    out.accepted = true;
    fillResult(out, e, obs.stamp, true);
    return out;
  }

  std::size_t prune(double stamp) {
    std::size_t removed = 0;
    for (auto it = anchors_.begin(); it != anchors_.end();) {
      if (std::isfinite(stamp) && stamp >= it->second.last_seen &&
          stamp-it->second.last_seen > opt_.keep_sec) {
        it = anchors_.erase(it);
        ++removed;
        ++diag_.expired_total;
      } else {
        ++it;
      }
    }
    refreshDiagnostics();
    return removed;
  }

  void clear() {
    anchors_.clear();
    diag_ = Diagnostics{};
  }

  const Entry* get(int id) const {
    auto it = anchors_.find(id);
    return it == anchors_.end() ? nullptr : &it->second;
  }

  Diagnostics diagnostics() const {
    refreshDiagnostics();
    return diag_;
  }

  const Options& options() const { return opt_; }

 private:
  void makeRoom() {
    while (anchors_.size() > static_cast<std::size_t>(opt_.max_anchors)) {
      auto oldest = anchors_.begin();
      for (auto it = anchors_.begin(); it != anchors_.end(); ++it) {
        if (it->second.last_seen < oldest->second.last_seen ||
            (it->second.last_seen == oldest->second.last_seen &&
             it->first < oldest->first)) {
          oldest = it;
        }
      }
      anchors_.erase(oldest);
      ++diag_.evicted_total;
    }
  }

  void fillResult(Result& out, const Entry& e, double stamp, bool good) const {
    out.quality = e.quality;
    out.p_world = e.p_world;
    out.age_s = std::max(0.0, stamp-e.created);
    double scale = 1.0;
    if (e.quality == Quality::kDegraded) scale = opt_.degraded_variance_scale;
    if (e.quality == Quality::kPending) scale = opt_.pending_variance_scale;
    if (e.mismatch_count > 0) scale *= opt_.mismatch_variance_scale;
    if (e.isolated) scale *= opt_.mismatch_variance_scale;
    out.variance_scale = scale;
    const double age_sigma = opt_.age_sigma_rate*out.age_s;
    out.covariance = e.base_covariance*scale +
        Eigen::Matrix3d::Identity()*age_sigma*age_sigma;
    out.usable = good && !e.isolated && e.mismatch_count == 0 &&
        (e.quality != Quality::kPending || opt_.allow_candidate_constraints) &&
        e.base_covariance.allFinite();
  }

  void refreshDiagnostics() const {
    diag_.anchors = anchors_.size();
    diag_.healthy = diag_.normal = diag_.degraded = diag_.pending = 0;
    diag_.isolated = 0;
    for (const auto& [id, e] : anchors_) {
      switch (e.quality) {
        case Quality::kHealthy: ++diag_.healthy; break;
        case Quality::kNormal: ++diag_.normal; break;
        case Quality::kDegraded: ++diag_.degraded; break;
        case Quality::kPending: ++diag_.pending; break;
      }
      if (e.isolated) ++diag_.isolated;
    }
  }

  Options opt_;
  std::unordered_map<int, Entry> anchors_;
  double global_fraction_{0.0};
  bool global_protected_{false};
  mutable Diagnostics diag_;
};

}  // namespace superlivo_a
