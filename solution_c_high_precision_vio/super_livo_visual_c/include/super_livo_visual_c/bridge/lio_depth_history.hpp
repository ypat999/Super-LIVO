// ============================================================================
// 方案 C · LIO 扫描米制深度历史（不依赖 Super-LIO 点类型）
// ----------------------------------------------------------------------------
// onLioOutput 提供 LIO 世界系扫描点。查询时在 host IMU 位姿对应的相机中做
// z-buffer，返回 host 射线处最近的有效深度。只使用 host 时刻附近已经输出的
// 扫描，不使用当前图像帧或当前帧三角化，避免深度估计泄漏当前观测。
// ============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace superlivo_c {

class LioScanDepthHistory {
 public:
  struct Stats {
    std::uint64_t scans{0};
    std::uint64_t points{0};
    std::uint64_t maps_built{0};
    std::uint64_t lookups{0};
    std::uint64_t hits{0};
  };

  explicit LioScanDepthHistory(double keep_s = 30.0) : keep_s_(keep_s) {}

  void add(double stamp, std::vector<Eigen::Vector3f> points_w) {
    if (!std::isfinite(stamp) || points_w.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scans_.empty() && stamp < scans_.back().stamp - 1e-6) return;
    Scan scan;
    scan.stamp = stamp;
    scan.points = std::move(points_w);
    scans_.push_back(std::move(scan));
    while (scans_.size() > 1 && scans_.front().stamp < stamp - keep_s_) {
      scans_.pop_front();
    }
    ++stats_.scans;
    stats_.points += scans_.back().points.size();
  }

  Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }

  /// Build a host-camera depth image. Returns false if no nearby scan exists.
  bool buildHostDepthMap(double host_stamp, const Eigen::Isometry3d& T_wi_host,
                         const Eigen::Isometry3d& T_ic, double fx, double fy,
                         double cx, double cy, int width, int height,
                         double max_scan_dt, double min_depth, double max_depth,
                         std::vector<float>& depth) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (scans_.empty() || !T_wi_host.matrix().allFinite() ||
        !T_ic.matrix().allFinite()) {
      return false;
    }
    auto it = std::lower_bound(
        scans_.begin(), scans_.end(), host_stamp,
        [](const Scan& s, double t) { return s.stamp < t; });
    auto first = it;
    while (first != scans_.begin()) {
      auto prev = std::prev(first);
      if (prev->stamp < host_stamp - max_scan_dt) break;
      first = prev;
    }
    auto last = it;
    while (last != scans_.end() && last->stamp <= host_stamp + max_scan_dt) {
      ++last;
    }
    if (first == last) return false;

    depth.assign(static_cast<size_t>(width * height),
                 std::numeric_limits<float>::infinity());
    const Eigen::Isometry3d T_wc = T_wi_host * T_ic;
    const Eigen::Isometry3d T_cw = T_wc.inverse();
    auto project_scan = [&](const Scan& scan) {
      for (const auto& p_w : scan.points) {
        if (!p_w.allFinite()) continue;
        const Eigen::Vector3d p_c =
            T_cw * p_w.cast<double>();
        if (p_c.z() < min_depth || p_c.z() > max_depth) continue;
        const double u = fx * p_c.x() / p_c.z() + cx;
        const double v = fy * p_c.y() / p_c.z() + cy;
        const int iu = static_cast<int>(std::lround(u));
        const int iv = static_cast<int>(std::lround(v));
        if (iu < 0 || iv < 0 || iu >= width || iv >= height) continue;
        float& old = depth[static_cast<size_t>(iv * width + iu)];
        if (p_c.z() < old) old = static_cast<float>(p_c.z());
      }
    };
    // Combine all scans in the bounded time window. World points are already
    // de-skewed by Super-LIO and transformed to the world frame at their own
    // scan's posterior pose; the fixed host camera only performs projection.
    for (auto scan_it = first; scan_it != last; ++scan_it) {
      project_scan(*scan_it);
    }
    ++stats_.maps_built;
    return true;
  }

  static float lookup(const std::vector<float>& depth, int width, int height,
                      double u, double v, int radius = 1) {
    if (depth.empty() || !std::isfinite(u) || !std::isfinite(v)) {
      return std::numeric_limits<float>::quiet_NaN();
    }
    const int iu = static_cast<int>(std::lround(u));
    const int iv = static_cast<int>(std::lround(v));
    float best = std::numeric_limits<float>::infinity();
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        const int x = iu + dx, y = iv + dy;
        if (x < 0 || y < 0 || x >= width || y >= height) continue;
        const float d = depth[static_cast<size_t>(y * width + x)];
        if (std::isfinite(d) && d < best) best = d;
      }
    }
    return std::isfinite(best) ? best : std::numeric_limits<float>::quiet_NaN();
  }

  void noteLookup(bool hit) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.lookups;
    if (hit) ++stats_.hits;
  }

 private:
  struct Scan {
    double stamp{0.0};
    std::vector<Eigen::Vector3f> points;
  };
  mutable std::mutex mutex_;
  std::deque<Scan> scans_;
  double keep_s_{30.0};
  Stats stats_;
};

}  // namespace superlivo_c
