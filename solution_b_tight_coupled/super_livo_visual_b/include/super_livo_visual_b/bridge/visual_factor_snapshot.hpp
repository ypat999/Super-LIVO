#pragma once

#include <cstdint>
#include <mutex>
#include <vector>

#include <Eigen/Core>

#include "super_livo_visual_b/constraint/lidar_visual_constraint.hpp"

namespace superlivo_b {

/// A compact, immutable-by-convention visual factor snapshot. The worker thread
/// writes a new set; the LIO thread only reads it. Points and pixel measurements
/// stay fixed while the host ESKF re-linearizes around its current pose.
struct VisualFactorSnapshot {
  bool valid{false};
  double stamp{0.0};
  double created_wall_s{0.0};
  std::uint64_t sequence{0};
  Eigen::Matrix3d R_wb{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d p_wb{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_bc{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_bc{Eigen::Vector3d::Zero()};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  double quality{1.0};
  double quality_coverage{1.0};
  double quality_diagnostic{1.0};
  double source_median_px{0.0};
  double degen_severity{0.0};
  Eigen::Vector3d degen_dir_w{Eigen::Vector3d::Zero()};
  std::vector<VisualResidual> observations;
};

class VisualFactorMailbox {
 public:
  void push(VisualFactorSnapshot snapshot) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_.valid && latest_.sequence != last_consumed_sequence_) {
      ++overwritten_;
    }
    snapshot.sequence = ++sequence_;
    latest_ = std::move(snapshot);
    ++pushed_;
  }

  /// Returns the latest snapshot if it has not been consumed at this stamp.
  bool takeLatest(std::uint64_t& last_sequence, VisualFactorSnapshot& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_.valid || latest_.sequence == last_sequence) {
      return false;
    }
    out = latest_;
    last_sequence = out.sequence;
    last_consumed_sequence_ = out.sequence;
    ++consumed_;
    return true;
  }

  struct Stats {
    std::uint64_t pushed{0};
    std::uint64_t consumed{0};
    std::uint64_t overwritten{0};
  };
  Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {pushed_, consumed_, overwritten_};
  }

 private:
  mutable std::mutex mutex_;
  VisualFactorSnapshot latest_;
  std::uint64_t sequence_{0};
  std::uint64_t pushed_{0};
  std::uint64_t consumed_{0};
  std::uint64_t overwritten_{0};
  std::uint64_t last_consumed_sequence_{0};
};

}  // namespace superlivo_b
