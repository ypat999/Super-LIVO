#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <rclcpp/time.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "fast_livo_split_msgs/msg/lio_frame.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"

namespace fast_livo_split {

using PoseMsg = geometry_msgs::msg::Pose;
using LioFrameMsg = fast_livo_split_msgs::msg::LioFrame;

constexpr double kDefaultMaxInterpolationGapS = 0.25;

inline bool finite(const Eigen::Isometry3d& T) {
  return T.matrix().allFinite();
}

inline Eigen::Isometry3d fromMsg(const PoseMsg& p) {
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y,
                      p.orientation.z);
  if (!q.coeffs().allFinite() || q.norm() < 1e-12) {
    Eigen::Isometry3d invalid = Eigen::Isometry3d::Identity();
    invalid.matrix().setConstant(std::numeric_limits<double>::quiet_NaN());
    return invalid;
  }
  q.normalize();
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q.toRotationMatrix();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  return T;
}

inline PoseMsg toMsg(const Eigen::Isometry3d& T) {
  PoseMsg p;
  const Eigen::Quaterniond q(T.rotation());
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

inline Eigen::Isometry3d lidarPoseToImu(const Eigen::Isometry3d& T_wl,
                                       const Eigen::Isometry3d& T_il) {
  return T_wl * T_il.inverse();
}

inline Eigen::Isometry3d imuPoseToLidar(const Eigen::Isometry3d& T_wi,
                                        const Eigen::Isometry3d& T_il) {
  return T_wi * T_il;
}

// Convert a producer state whose body is either lidar or IMU into both
// canonical poses. The point cloud contract is always p_w=T_wl*p_lidar.
inline bool lidarImuPosesFromState(const Eigen::Isometry3d& T_state,
                                   bool state_is_lidar,
                                   const Eigen::Isometry3d& T_il,
                                   Eigen::Isometry3d& T_wl,
                                   Eigen::Isometry3d& T_wi) {
  if (!T_state.matrix().allFinite() || !T_il.matrix().allFinite()) return false;
  if (state_is_lidar) {
    T_wl = T_state;
    T_wi = lidarPoseToImu(T_wl, T_il);
  } else {
    T_wi = T_state;
    T_wl = imuPoseToLidar(T_wi, T_il);
  }
  return T_wl.matrix().allFinite() && T_wi.matrix().allFinite();
}

// Error-state covariance transform for T_wi=T_wl*T_il^-1. Both Super and
// FL2 use right-body rotation perturbations and world-additive position:
// dtheta_i=R_il*dtheta_l, dp_i=dp_l+R_wl*skew(R_il^T*t_il)*dtheta_l.
inline Eigen::Matrix3d hat3(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
       -v.y(), v.x(), 0.0;
  return S;
}

// Super integrates IMU measurements after rotating them into the LiDAR axes,
// and its nominal position is the LiDAR origin. FL2 instead propagates the IMU
// origin and IMU-axis biases. body_omega_l is the angular velocity used by the
// LiDAR-body ESKF. Gravity is already expressed in the common world frame and
// needs no rotation.
struct LidarAlignedState {
  Eigen::Vector3d v_w_imu{Eigen::Vector3d::Zero()};
  Eigen::Vector3d bg_i{Eigen::Vector3d::Zero()};
  Eigen::Vector3d ba_i{Eigen::Vector3d::Zero()};
};

inline LidarAlignedState lidarStateToImu(
    const Eigen::Isometry3d& T_wl, const Eigen::Isometry3d& T_il,
    const Eigen::Vector3d& v_w_lidar, const Eigen::Vector3d& body_omega_l,
    const Eigen::Vector3d& bg_lidar, const Eigen::Vector3d& ba_lidar) {
  LidarAlignedState out;
  const Eigen::Vector3d lever_l = T_il.linear().transpose() * T_il.translation();
  // p_wi = p_wl - R_wl * lever_l, hence v_wi = v_wl - omega_w x lever_w.
  out.v_w_imu = v_w_lidar -
      T_wl.linear() * body_omega_l.cross(lever_l);
  out.bg_i = T_il.linear() * bg_lidar;
  out.ba_i = T_il.linear() * ba_lidar;
  return out;
}

inline Eigen::Matrix<double, 6, 6> lidarImuPoseCovarianceJacobian(
    const Eigen::Isometry3d& T_wi, const Eigen::Isometry3d& T_il) {
  Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Matrix3d R_wl = T_wi.linear() * T_il.linear();
  A.block<3, 3>(0, 0) = T_il.linear();
  A.block<3, 3>(3, 0) =
      R_wl * hat3(T_il.linear().transpose() * T_il.translation());
  return A;
}

inline bool validPoseCovariance6(
    const Eigen::Matrix<double, 6, 6>& covariance,
    double* minimum_eigenvalue = nullptr) {
  if (!covariance.allFinite()) return false;
  const double scale = std::max(1.0, covariance.norm());
  if ((covariance - covariance.transpose()).norm() > 1e-6 * scale) return false;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es;
  es.compute(0.5 * (covariance + covariance.transpose()));
  if (es.info() != Eigen::Success) return false;
  const double min_eigenvalue = es.eigenvalues().minCoeff();
  if (minimum_eigenvalue) *minimum_eigenvalue = min_eigenvalue;
  return std::isfinite(min_eigenvalue) && min_eigenvalue > 0.0;
}

inline Eigen::Isometry3d cameraPoseFromLidar(const Eigen::Isometry3d& T_wl,
                                              const Eigen::Isometry3d& T_lc) {
  return T_wl * T_lc;
}

inline Eigen::Vector3d transformPoint(const Eigen::Isometry3d& T_AB,
                                      const Eigen::Vector3d& p_B) {
  return T_AB * p_B;
}

// SE3 interpolation: translation linear, rotation shortest-path slerp.
// t must lie in [t0, t1]; no extrapolation is performed.
inline Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d& T0, double t0,
                                         const Eigen::Isometry3d& T1, double t1,
                                         double t) {
  if (std::abs(t1 - t0) <= 1e-12) return T1;
  const double alpha = std::clamp((t - t0) / (t1 - t0), 0.0, 1.0);
  Eigen::Quaterniond q0(T0.rotation());
  Eigen::Quaterniond q1(T1.rotation());
  if (q0.dot(q1) < 0.0) q1.coeffs() = -q1.coeffs();
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q0.slerp(alpha, q1).toRotationMatrix();
  T.translation() = (1.0 - alpha) * T0.translation() + alpha * T1.translation();
  return T;
}

enum class PoseLookupStatus {
  kOk,
  kNoData,
  kNonFiniteTime,
  kDuplicateTimestamp,
  kOutOfRange,
  kGapTooLarge,
  kInvalidPose
};

inline const char* toString(PoseLookupStatus s) {
  switch (s) {
    case PoseLookupStatus::kOk: return "ok";
    case PoseLookupStatus::kNoData: return "no_data";
    case PoseLookupStatus::kNonFiniteTime: return "non_finite_time";
    case PoseLookupStatus::kDuplicateTimestamp: return "duplicate_timestamp";
    case PoseLookupStatus::kOutOfRange: return "out_of_range_no_extrapolation";
    case PoseLookupStatus::kGapTooLarge: return "gap_too_large";
    case PoseLookupStatus::kInvalidPose: return "invalid_pose";
  }
  return "unknown";
}

struct StampedPose {
  double stamp{0.0};
  Eigen::Isometry3d T_wi{Eigen::Isometry3d::Identity()};
};

// Ordered, bounded pose history. Add() rejects duplicate/out-of-order stamps.
class PoseHistory {
 public:
  explicit PoseHistory(std::size_t capacity = 200) : capacity_(capacity) {}

  bool add(double stamp, const Eigen::Isometry3d& T_wi,
           PoseLookupStatus* status = nullptr) {
    const auto fail = [&](PoseLookupStatus s) {
      if (status) *status = s;
      return false;
    };
    if (!std::isfinite(stamp)) return fail(PoseLookupStatus::kNonFiniteTime);
    if (!finite(T_wi)) return fail(PoseLookupStatus::kInvalidPose);
    if (!buffer_.empty()) {
      if (stamp == buffer_.back().stamp) return fail(PoseLookupStatus::kDuplicateTimestamp);
      if (stamp < buffer_.back().stamp) return fail(PoseLookupStatus::kOutOfRange);
    }
    buffer_.push_back({stamp, T_wi});
    while (buffer_.size() > capacity_) buffer_.pop_front();
    if (status) *status = PoseLookupStatus::kOk;
    return true;
  }

  // FL2's image-cut and LIO callbacks can share a timestamp or arrive slightly
  // out of order within one scan cycle. LIO host state is newer information,
  // so replace an existing anchor at the same stamp when requested.
  bool upsertUnordered(double stamp, const Eigen::Isometry3d& T_wi) {
    if (!std::isfinite(stamp) || !finite(T_wi)) return false;
    for (auto it = buffer_.begin(); it != buffer_.end(); ++it) {
      if (stamp == it->stamp) {
        it->T_wi = T_wi;
        return true;
      }
      if (stamp < it->stamp) {
        buffer_.insert(it, {stamp, T_wi});
        while (buffer_.size() > capacity_) buffer_.pop_front();
        return true;
      }
    }
    return add(stamp, T_wi);
  }

  double newestStamp() const {
    return buffer_.empty() ? std::numeric_limits<double>::quiet_NaN()
                           : buffer_.back().stamp;
  }

  void clear() { buffer_.clear(); }
  bool empty() const { return buffer_.empty(); }
  std::size_t size() const { return buffer_.size(); }

  PoseLookupStatus lookup(double stamp, Eigen::Isometry3d& T_wi,
                          double max_gap_s = kDefaultMaxInterpolationGapS,
                          double* matched_stamp = nullptr) const {
    if (buffer_.empty()) return PoseLookupStatus::kNoData;
    if (!std::isfinite(stamp)) return PoseLookupStatus::kNonFiniteTime;
    if (stamp < buffer_.front().stamp || stamp > buffer_.back().stamp) {
      return PoseLookupStatus::kOutOfRange;
    }
    for (auto it = buffer_.begin(); it != buffer_.end(); ++it) {
      if (stamp == it->stamp) {
        T_wi = it->T_wi;
        if (matched_stamp) *matched_stamp = it->stamp;
        return finite(T_wi) ? PoseLookupStatus::kOk : PoseLookupStatus::kInvalidPose;
      }
      if (stamp < it->stamp) {
        if (it == buffer_.begin()) return PoseLookupStatus::kOutOfRange;
        auto prev = std::prev(it);
        const double gap = it->stamp - prev->stamp;
        if (!std::isfinite(gap) || gap <= 0.0 || gap > max_gap_s) {
          return PoseLookupStatus::kGapTooLarge;
        }
        if (!finite(prev->T_wi) || !finite(it->T_wi)) {
          return PoseLookupStatus::kInvalidPose;
        }
        T_wi = interpolatePose(prev->T_wi, prev->stamp, it->T_wi, it->stamp, stamp);
        if (matched_stamp) *matched_stamp = stamp;
        return PoseLookupStatus::kOk;
      }
    }
    return PoseLookupStatus::kOutOfRange;
  }

 private:
  std::size_t capacity_;
  std::deque<StampedPose> buffer_;
};

// Super's observation clock and ESKF::current_time_ can differ by one IMU
// sample. Cache the same P under both clocks, but only permit a bounded nearest
// match when neither exact key exists. All methods are safe across the LIO and
// output threads; callers must not use a covariance from another frame.
class TimestampedCovarianceCache {
 public:
  void put(double observation_time, double state_time,
           const Eigen::MatrixXd& covariance) {
    if (covariance.rows() != covariance.cols() ||
        (covariance.rows() != 18 && covariance.rows() != 19) ||
        !covariance.topLeftCorner<6, 6>().allFinite()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double newest = std::max(
        finiteTime(observation_time) ? observation_time : -inf_,
        finiteTime(state_time) ? state_time : -inf_);
    if (newest > -inf_) {
      for (auto it = cache_.begin(); it != cache_.end();) {
        if (it->first + 2.0 < newest) it = cache_.erase(it);
        else ++it;
      }
    }
    if (finiteTime(observation_time)) cache_[observation_time] = covariance;
    if (finiteTime(state_time)) cache_[state_time] = covariance;
  }

  bool find(double stamp, Eigen::MatrixXd& covariance,
            double* matched_time = nullptr, double* time_error = nullptr,
            double nearest_tolerance_s = 0.02) const {
    if (!finiteTime(stamp)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = cache_.find(stamp);
    if (it != cache_.end()) {
      assign(it, stamp, covariance, matched_time, time_error);
      return true;
    }
    if (!(nearest_tolerance_s >= 0.0) || !std::isfinite(nearest_tolerance_s)) {
      return false;
    }
    it = cache_.lower_bound(stamp);
    auto nearest = cache_.end();
    double best_dt = std::numeric_limits<double>::infinity();
    if (it != cache_.end()) {
      best_dt = std::abs(it->first - stamp);
      nearest = it;
    }
    if (it != cache_.begin()) {
      auto prev = std::prev(it);
      const double dt = std::abs(prev->first - stamp);
      if (dt < best_dt) {
        best_dt = dt;
        nearest = prev;
      }
    }
    if (nearest == cache_.end() || !std::isfinite(best_dt) ||
        best_dt > nearest_tolerance_s) {
      return false;
    }
    assign(nearest, stamp, covariance, matched_time, time_error);
    return true;
  }

 private:
  static constexpr double inf_ = std::numeric_limits<double>::infinity();

  static bool finiteTime(double stamp) {
    return std::isfinite(stamp) && stamp > 0.0;
  }

  using Iterator = std::map<double, Eigen::MatrixXd>::const_iterator;

  static void assign(Iterator it, double stamp, Eigen::MatrixXd& covariance,
                     double* matched_time, double* time_error) {
    covariance = it->second;
    if (matched_time) *matched_time = it->first;
    if (time_error) *time_error = it->first - stamp;
  }

  mutable std::mutex mutex_;
  std::map<double, Eigen::MatrixXd> cache_;
};

inline double framePoseTime(const LioFrameMsg& frame) {
  // v3 explicitly identifies the state timestamp. Older FL2 messages stored
  // it in state.odom/header; scan_end was only a fallback for generic sources.
  if (frame.schema_version >= 3 && std::isfinite(frame.pose_time) &&
      frame.pose_time > 0.0) {
    return frame.pose_time;
  }
  const double state_stamp = rclcpp::Time(frame.state.odom.header.stamp).seconds();
  if (std::isfinite(state_stamp) && state_stamp > 0.0) return state_stamp;
  const double header = rclcpp::Time(frame.header.stamp).seconds();
  if (std::isfinite(header) && header > 0.0 && frame.source == "fl2") return header;
  if (std::isfinite(frame.scan_end_time) && frame.scan_end_time > 0.0)
    return frame.scan_end_time;
  if (std::isfinite(frame.scan_beg_time) && frame.scan_beg_time > 0.0)
    return frame.scan_beg_time;
  return header;
}

inline double frameImageCutTime(const LioFrameMsg& frame) {
  if (frame.schema_version >= 3 && std::isfinite(frame.image_cut_time) &&
      frame.image_cut_time > 0.0) {
    return frame.image_cut_time;
  }
  if (std::isfinite(frame.image_time) && frame.image_time > 0.0)
    return frame.image_time;
  return framePoseTime(frame);
}

inline double frameStamp(const LioFrameMsg& frame) {
  // Compatibility name: callers that need the image cut must use
  // frameImageCutTime(); pose/state interpolation must use framePoseTime().
  return framePoseTime(frame);
}

inline Eigen::Isometry3d frameImuPose(const LioFrameMsg& frame) {
  return fromMsg(frame.state.odom.pose.pose);
}

inline Eigen::Isometry3d frameLidarPose(const LioFrameMsg& frame) {
  return fromMsg(frame.state.lidar_pose);
}

inline Eigen::Isometry3d frameExtrinsicIl(const LioFrameMsg& frame) {
  Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
  if (frame.state.has_extrinsic_il && frame.state.extrinsic_il.size() == 16) {
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        T_il.matrix()(r, c) = frame.state.extrinsic_il[r * 4 + c];
  }
  return T_il;
}

// Convert a factor whose pose/reprojection geometry is expressed with body b_in
// and camera extrinsic T_bc into the requested body b_out. World points/rays are
// unchanged; only the body/camera relationship is transformed.
inline bool convertFactorBody(fast_livo_split_msgs::msg::VisualFactor& factor,
                              const std::string& target_body,
                              const Eigen::Isometry3d& T_il) {
  if (factor.body_frame.empty() || factor.body_frame == target_body) return true;
  if (!T_il.matrix().allFinite()) return false;
  const bool lidar_to_imu = factor.body_frame == "lidar" && target_body == "imu";
  const bool imu_to_lidar = factor.body_frame == "imu" && target_body == "lidar";
  if (!lidar_to_imu && !imu_to_lidar) return false;

  if (factor.kind == fast_livo_split_msgs::msg::VisualFactor::KIND_POSE_6D) {
    const Eigen::Isometry3d T_delta = fromMsg(factor.pose_wb);
    if (!T_delta.matrix().allFinite()) return false;
    if (factor.factor_convention == "T_target=T_current*T_delta") {
      // Right-body delta: T_delta_i=T_il*T_delta_l*T_il^-1 (and inverse).
      const Eigen::Isometry3d T_out = lidar_to_imu
          ? T_il * T_delta * T_il.inverse()
          : T_il.inverse() * T_delta * T_il;
      factor.pose_wb = toMsg(T_out);
    } else if (factor.factor_convention != "T_target=T_delta*T_current") {
      // Any other pose_wb is treated as an absolute world pose.
      factor.pose_wb = toMsg(lidar_to_imu ? T_delta * T_il.inverse()
                                          : T_delta * T_il);
    }
    // World-left deltas need no lever-arm change:
    // T_delta*T_wi = T_delta*T_wl*T_il^-1.
  }

  Eigen::Isometry3d T_bc = fromMsg(factor.pose_bc);
  if (!T_bc.matrix().allFinite()) return false;
  if (lidar_to_imu) {
    // T_wi=T_wl*T_il^-1; p_i=T_il*p_l, hence T_ic=T_il*T_lc.
    T_bc = T_il * T_bc;
  } else {
    T_bc = T_il.inverse() * T_bc;
  }
  factor.pose_bc = toMsg(T_bc);
  factor.body_frame = target_body;
  return true;
}

}  // namespace fast_livo_split
