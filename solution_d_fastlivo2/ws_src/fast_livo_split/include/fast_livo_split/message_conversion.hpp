#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "fast_livo_split/pose_utils.hpp"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/lio_state.hpp"

namespace fast_livo_split {

using CloudI = pcl::PointCloud<pcl::PointXYZI>;

// GetCov() returns a temporary float matrix. Materialize the double result
// before that temporary dies; `auto P = GetCov().cast<double>()` may otherwise
// retain a lazy Eigen expression referencing dead storage.
inline Eigen::MatrixXd materializeCovarianceDouble(
    const Eigen::MatrixXf& covariance) {
  return covariance.cast<double>();
}

builtin_interfaces::msg::Time stampSeconds(double seconds);
double secondsFromStamp(const builtin_interfaces::msg::Time& stamp);

sensor_msgs::msg::PointCloud2 toCloudMsg(const CloudI& cloud, double stamp,
                                         const std::string& frame_id);
bool fromCloudMsg(const sensor_msgs::msg::PointCloud2& msg, CloudI& cloud,
                  std::string* error = nullptr);

// Bounded cache of dense body clouds keyed by the host's state timestamp.
// Super publishes /lio/cloud_body_dense asynchronously after the corresponding
// LioFrame, so matching must allow either arrival order. The cache stores
// decoded XYZI and never invents points when no matching scan is available.
class DenseBodyCloudCache {
 public:
  explicit DenseBodyCloudCache(std::size_t capacity = 80) : capacity_(capacity) {}

  void put(double stamp, CloudI cloud) {
    if (!(stamp > 0.0) || cloud.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = buffer_.begin(); it != buffer_.end(); ++it) {
      if (it->stamp == stamp) {
        it->cloud = std::move(cloud);
        return;
      }
      if (stamp < it->stamp) {
        buffer_.insert(it, Entry{stamp, std::move(cloud)});
        trim();
        return;
      }
    }
    buffer_.push_back(Entry{stamp, std::move(cloud)});
    trim();
  }

  bool hasNearest(double stamp, double tolerance_s) const {
    if (!(stamp > 0.0) || !(tolerance_s >= 0.0)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& entry : buffer_) {
      if (std::abs(entry.stamp - stamp) <= tolerance_s) return true;
    }
    return false;
  }

  bool takeNearest(double stamp, double tolerance_s, CloudI& cloud,
                   double* matched_stamp = nullptr) {
    if (!(stamp > 0.0) || !(tolerance_s >= 0.0)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    auto best = buffer_.end();
    double best_dt = tolerance_s;
    for (auto it = buffer_.begin(); it != buffer_.end(); ++it) {
      const double dt = std::abs(it->stamp - stamp);
      if (dt <= best_dt) {
        best_dt = dt;
        best = it;
      }
    }
    if (best == buffer_.end()) return false;
    cloud.swap(best->cloud);
    if (matched_stamp) *matched_stamp = best->stamp;
    buffer_.erase(best);
    return true;
  }

 private:
  struct Entry {
    double stamp;
    CloudI cloud;
  };

  void trim() {
    while (buffer_.size() > capacity_) buffer_.pop_front();
  }

  std::size_t capacity_;
  mutable std::mutex mutex_;
  std::deque<Entry> buffer_;
};

// P covariance is row-major. dim=18/19 marks a full-state covariance;
// dim=6 marks only the top-left lidar/IMU pose block and does not assert that
// velocity/bias/gravity are valid. Empty covariance means unavailable.
void fillState(fast_livo_split_msgs::msg::LioState& state,
               const Eigen::Isometry3d& T_wi, double stamp,
               const Eigen::Isometry3d& T_wl,
               const Eigen::Isometry3d& T_wl_prop, bool has_prop,
               const Eigen::Vector3d& v_w, const Eigen::Vector3d& bg,
               const Eigen::Vector3d& ba, const Eigen::Vector3d& gravity,
               double inv_expo, const Eigen::MatrixXd& covariance,
               const std::string& state_kind);

bool validateFrame(const fast_livo_split_msgs::msg::LioFrame& frame,
                  std::string& error);

}  // namespace fast_livo_split
