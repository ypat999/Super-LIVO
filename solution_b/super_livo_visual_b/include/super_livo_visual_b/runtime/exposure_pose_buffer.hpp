#pragma once

#include "super_livo_visual_b/types.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace superlivo_b {
namespace runtime {

struct TimedPoseSample {
  double time{0.0};
  Eigen::Matrix3d R_wb{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d p_wb{Eigen::Vector3d::Zero()};
};

struct ExposurePoseQuery {
  bool ok{false};
  BodyPose pose;
  double queried_stamp{0.0};
  double error{0.0};
  std::string reason;
};

// 曝光时刻位姿查询：对 IMU 传播轨迹做 SO(3) slerp + 位置线性插值。
// 规则与 B-Lite 既有语义一致：禁止外推，仅在端点容差内贴齐；区间间隔超过
// 上限则拒绝，而非静默使用低质量插值。
class ExposurePoseBuffer {
 public:
  struct Options {
    double max_endpoint_error_s{0.02};
    double max_interval_gap_s{0.02};
  };

  struct Stats {
    std::uint64_t queries{0};
    std::uint64_t accepted{0};
    std::uint64_t outside_rejected{0};
    std::uint64_t gap_rejected{0};
    std::uint64_t empty_rejected{0};
  };

  ExposurePoseBuffer() = default;
  explicit ExposurePoseBuffer(Options options) : options_(options) {}

  void setOptions(const Options& options) { options_ = options; }
  const Options& options() const { return options_; }

  // 载入单调递增的传播样本。<2 个样本返回 false 并给出原因字符串。
  bool load(std::vector<TimedPoseSample> samples, std::string& reason) {
    samples_ = std::move(samples);
    if (samples_.size() < 2) {
      reason = "NO_PROPAGATION_STATES";
      return false;
    }
    for (std::size_t i = 1; i < samples_.size(); ++i) {
      if (!(samples_[i].time > samples_[i - 1].time)) {
        reason = "INVALID_PROPAGATION_INTERPOLATION";
        return false;
      }
    }
    return true;
  }

  std::size_t size() const { return samples_.size(); }

  ExposurePoseQuery query(double stamp) const {
    ExposurePoseQuery out;
    out.queried_stamp = stamp;
    ++stats_.queries;
    if (samples_.size() < 2) {
      ++stats_.empty_rejected;
      out.reason = "NO_PROPAGATION_STATES";
      return out;
    }

    double query_stamp = stamp;
    if (stamp < samples_.front().time || stamp > samples_.back().time) {
      const double endpoint = stamp < samples_.front().time
                                  ? samples_.front().time
                                  : samples_.back().time;
      out.error = std::abs(stamp - endpoint);
      if (out.error > options_.max_endpoint_error_s) {
        ++stats_.outside_rejected;
        out.reason = "IMAGE_OUTSIDE_PROPAGATION_INTERVAL";
        return out;
      }
      query_stamp = endpoint;  // 有界端点贴齐，不做外推
    }
    out.queried_stamp = query_stamp;

    for (std::size_t i = 1; i < samples_.size(); ++i) {
      if (query_stamp > samples_[i].time) continue;
      const auto& a = samples_[i - 1];
      const auto& b = samples_[i];
      const double dt = b.time - a.time;
      const double alpha =
          dt > 1e-9 ? (query_stamp - a.time) / dt : 0.0;
      if (alpha < 0.0 || alpha > 1.0 || !std::isfinite(alpha)) {
        out.reason = "INVALID_PROPAGATION_INTERPOLATION";
        return out;
      }
      const Eigen::Quaterniond qa(a.R_wb);
      const Eigen::Quaterniond qb(b.R_wb);
      const Eigen::Quaterniond q = qa.slerp(alpha, qb).normalized();
      out.pose.R_wb = q.toRotationMatrix();
      out.pose.p_wb = a.p_wb * (1.0 - alpha) + b.p_wb * alpha;
      out.error = 0.0;
      if (dt > options_.max_interval_gap_s) {
        ++stats_.gap_rejected;
        out.reason = "PROPAGATION_INTERVAL_TOO_LARGE";
        out.error = dt;
        return out;
      }
      ++stats_.accepted;
      out.ok = true;
      out.reason.clear();
      return out;
    }
    out.reason = "SOURCE_POSE_QUERY_FAILED";
    return out;
  }

  Stats stats() const { return stats_; }

 private:
  Options options_;
  std::vector<TimedPoseSample> samples_;
  mutable Stats stats_;
};

}  // namespace runtime
}  // namespace superlivo_b
