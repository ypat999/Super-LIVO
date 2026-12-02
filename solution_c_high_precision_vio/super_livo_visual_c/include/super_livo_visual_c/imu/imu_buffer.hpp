// ============================================================================
// 方案 C · IMU 环形缓冲（真实时间域）
// ============================================================================
#pragma once

#include <algorithm>
#include <deque>
#include <vector>

#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

class ImuBuffer {
 public:
  explicit ImuBuffer(double keep_sec = 5.0) : keep_sec_(keep_sec) {}

  /// 必须按时间递增调用（乱序样本直接丢弃）。
  void add(const ImuSample& s) {
    if (!buf_.empty() && s.stamp < buf_.back().stamp) {
      ++dropped_;
      return;
    }
    buf_.push_back(s);
    while (!buf_.empty() && buf_.front().stamp < s.stamp - keep_sec_) {
      buf_.pop_front();
    }
  }

  size_t size() const { return buf_.size(); }
  double frontStamp() const { return buf_.empty() ? 0.0 : buf_.front().stamp; }
  double backStamp() const { return buf_.empty() ? 0.0 : buf_.back().stamp; }
  long dropped() const { return dropped_; }

  // 杠杆①诊断：放宽裁剪窗口（仅用于确定性实验），使对齐窗口内所有 KF 段
  // 完整可得，消除"5s 裁剪边界恰好切掉/保留段中样本"导致的段样本数抖动。
  void setKeepSec(double s) { keep_sec_ = s; }

  /// [t0, t1] 闭区间内的样本（有序）。缓冲覆盖不足（首尾缺失）返回 false。
  bool range(double t0, double t1, std::vector<ImuSample>& out) const {
    out.clear();
    if (buf_.size() < 2 || t1 < t0) return false;
    if (t0 < buf_.front().stamp || t1 > buf_.back().stamp) return false;
    auto it = std::lower_bound(
        buf_.begin(), buf_.end(), t0,
        [](const ImuSample& s, double t) { return s.stamp < t; });
    // 前插一个插值边界样本，保证积分起点精确
    if (it != buf_.begin() && it->stamp > t0) {
      const ImuSample& a = *(it - 1);
      const ImuSample& b = *it;
      const double alpha = (t0 - a.stamp) / (b.stamp - a.stamp);
      ImuSample s;
      s.stamp = t0;
      s.acc = a.acc + (b.acc - a.acc) * alpha;
      s.gyro = a.gyro + (b.gyro - a.gyro) * alpha;
      out.push_back(s);
    }
    for (; it != buf_.end() && it->stamp <= t1; ++it) {
      out.push_back(*it);
    }
    // 尾插插值边界样本
    if (out.empty() || out.back().stamp < t1) {
      auto jt = std::upper_bound(
          buf_.begin(), buf_.end(), t1,
          [](double t, const ImuSample& s) { return t < s.stamp; });
      if (jt == buf_.begin() || jt == buf_.end()) return false;
      const ImuSample& a = *(jt - 1);
      const ImuSample& b = *jt;
      const double alpha = (t1 - a.stamp) / (b.stamp - a.stamp);
      ImuSample s;
      s.stamp = t1;
      s.acc = a.acc + (b.acc - a.acc) * alpha;
      s.gyro = a.gyro + (b.gyro - a.gyro) * alpha;
      out.push_back(s);
    }
    return !out.empty();
  }

  /// [t0, t1] 内陀螺幅值统计（静止检测 / 激励检测用）。
  bool gyroStats(double t0, double t1, Eigen::Vector3d& mean,
                 double& max_norm) const {
    std::vector<ImuSample> seg;
    if (!range(t0, t1, seg) || seg.size() < 2) return false;
    mean.setZero();
    max_norm = 0.0;
    for (const auto& s : seg) {
      mean += s.gyro;
      max_norm = std::max(max_norm, s.gyro.norm());
    }
    mean /= static_cast<double>(seg.size());
    return true;
  }

 private:
  double keep_sec_;
  std::deque<ImuSample> buf_;
  long dropped_{0};
};

}  // namespace superlivo_c
