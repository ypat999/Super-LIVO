#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <deque>
#include <stdexcept>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace superlivo_b_lite {

constexpr int kErrorStateDim = 18;
constexpr int kPoseDim = 6;

using StateMatrix = Eigen::Matrix<double, kErrorStateDim, kErrorStateDim>;
using StateVector = Eigen::Matrix<double, kErrorStateDim, 1>;
using PixelPoseJacobian = Eigen::Matrix<double, 2, kPoseDim>;
using PoseTransform = Eigen::Matrix<double, kPoseDim, kPoseDim>;
using WorldJacobian = Eigen::Matrix<double, 2, 3>;

struct BodyPose {
  Eigen::Matrix3d R_wb{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d p_wb{Eigen::Vector3d::Zero()};

  bool allFinite() const {
    return R_wb.allFinite() && p_wb.allFinite();
  }
};

// scan_undistort_full_ is already deskewed into the current scan-end/body
// frame. Apply the saved pre-visual-update T_wb exactly once; never apply a
// post-update host or a second delta correction to p_b or the resulting p_w.
inline Eigen::Vector3d deskewedBodyPointToWorld(
    const BodyPose& host_before_visual_update, const Eigen::Vector3d& p_b) {
  return host_before_visual_update.R_wb * p_b +
         host_before_visual_update.p_wb;
}

struct BodyCameraExtrinsic {
  // T_bc: camera origin/axes expressed in the Super-LIO body frame.
  Eigen::Matrix3d R_bc{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_bc{Eigen::Vector3d::Zero()};

  bool allFinite() const {
    return R_bc.allFinite() && t_bc.allFinite();
  }
};

struct CameraIntrinsics {
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  int width{0};
  int height{0};

  bool valid() const {
    return std::isfinite(fx) && std::isfinite(fy) && fx > 0.0 && fy > 0.0 &&
           width > 0 && height > 0;
  }

  bool contains(const Eigen::Vector2d& uv, int margin = 0) const {
    return uv.allFinite() && uv.x() >= margin && uv.y() >= margin &&
           uv.x() < width - margin && uv.y() < height - margin;
  }
};

struct ImageTimeInfo {
  double header_stamp{0.0};
  double image_offset{0.0};
  double exposure_stamp{0.0};
  double source_pose_stamp{0.0};
  double host_stamp{0.0};

  // Returns an empty string when all time semantics pass. Thresholds are
  // explicit run configuration; no constant uniform-motion extrapolation is
  // hidden here.
  std::string validate(double max_host_age_s, double max_future_s,
                       double max_source_query_error_s) const {
    if (!std::isfinite(header_stamp) || !std::isfinite(image_offset) ||
        !std::isfinite(exposure_stamp) || !std::isfinite(source_pose_stamp) ||
        !std::isfinite(host_stamp)) {
      return "NON_FINITE_IMAGE_TIME";
    }
    if (std::abs(exposure_stamp - (header_stamp + image_offset)) > 1e-6) {
      return "EXPOSURE_NOT_HEADER_PLUS_OFFSET";
    }
    if (max_host_age_s < 0.0 || max_future_s < 0.0 ||
        max_source_query_error_s < 0.0) {
      return "INVALID_TIME_THRESHOLD";
    }
    const double host_age = host_stamp - exposure_stamp;
    if (host_age > max_host_age_s) return "IMAGE_TOO_OLD";
    if (-host_age > max_future_s) return "IMAGE_TOO_FAR_IN_FUTURE";
    if (std::abs(source_pose_stamp - exposure_stamp) >
        max_source_query_error_s) {
      return "SOURCE_POSE_QUERY_ERROR";
    }
    return {};
  }
};

// Fixed motion between the image/source pose and the host pose at the first
// linearization point. It is carried with the host correction during ESKF
// iterations; no historical state is updated or re-propagated.
struct RelativeMotion {
  Eigen::Matrix3d R_bs{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_bs{Eigen::Vector3d::Zero()};

  static RelativeMotion fromPoses(const BodyPose& host, const BodyPose& source) {
    RelativeMotion rel;
    rel.R_bs = host.R_wb.transpose() * source.R_wb;
    rel.t_bs = host.R_wb.transpose() * (source.p_wb - host.p_wb);
    return rel;
  }

  BodyPose sourcePose(const BodyPose& host) const {
    BodyPose source;
    source.R_wb = host.R_wb * R_bs;
    source.p_wb = host.p_wb + host.R_wb * t_bs;
    return source;
  }

  // d(source six-dimensional pose error)/d(host right body rotation and
  // world position error). Only the rotation and position blocks are stored.
  PoseTransform stateTransform(const Eigen::Matrix3d& R_wb) const {
    PoseTransform T = PoseTransform::Identity();
    T.block<3, 3>(0, 0) = R_bs.transpose();
    T.block<3, 3>(3, 0) = -R_wb * hat(t_bs);
    return T;
  }

  static Eigen::Matrix3d hat(const Eigen::Vector3d& v) {
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return m;
  }
};

inline bool mapEpochUsable(std::uint64_t anchor_epoch,
                           std::uint64_t current_epoch) {
  return anchor_epoch == current_epoch;
}

// SuperLIO currently invokes ExternalObserve twice per trusted frame: once
// before trust arbitration and once afterward. B-Lite uses only the second
// call. This class is intentionally frame-sequence driven and does not infer
// a new frame from wall time.
class ExternalCallArbiter {
 public:
  enum class Action {
    kBeforeTrust,
    kApply,
    kDuplicateOrUnexpectedCall,
  };

  Action onCall(std::uint64_t lio_frame) {
    if (!have_frame_ || lio_frame != frame_) {
      have_frame_ = true;
      frame_ = lio_frame;
      calls_in_frame_ = 0;
      apply_claimed_ = false;
    }
    ++calls_in_frame_;
    if (calls_in_frame_ == 1) return Action::kBeforeTrust;
    if (calls_in_frame_ == 2 && !apply_claimed_) {
      apply_claimed_ = true;
      return Action::kApply;
    }
    return Action::kDuplicateOrUnexpectedCall;
  }

  int callsInFrame() const { return calls_in_frame_; }

 private:
  bool have_frame_{false};
  std::uint64_t frame_{0};
  int calls_in_frame_{0};
  bool apply_claimed_{false};
};

// Prevents the same image being applied to multiple LIO frames. IDs must be
// monotonic and unique for the process lifetime; bounded memory is retained
// only for recent IDs.
class ImageClaimRegistry {
 public:
  explicit ImageClaimRegistry(std::size_t capacity = 4096)
      : capacity_(capacity) {
    if (capacity == 0) {
      throw std::invalid_argument("ImageClaimRegistry capacity must be positive");
    }
  }

  bool claim(std::uint64_t image_id, std::uint64_t lio_frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (consumed_.find(image_id) != consumed_.end()) return false;
    auto it = frame_to_image_.find(lio_frame);
    if (it != frame_to_image_.end() && it->second != image_id) return false;
    consumed_.insert(image_id);
    order_.push_back({image_id, lio_frame});
    frame_to_image_[lio_frame] = image_id;
    while (order_.size() > capacity_) {
      const auto& [old_image, old_frame] = order_.front();
      consumed_.erase(old_image);
      const auto it = frame_to_image_.find(old_frame);
      if (it != frame_to_image_.end() && it->second == old_image) {
        frame_to_image_.erase(it);
      }
      order_.pop_front();
    }
    return true;
  }

  bool containsForTest(std::uint64_t image_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return consumed_.find(image_id) != consumed_.end();
  }

 private:
  std::size_t capacity_;
  mutable std::mutex mutex_;
  std::unordered_set<std::uint64_t> consumed_;
  std::unordered_map<std::uint64_t, std::uint64_t> frame_to_image_;
  std::deque<std::pair<std::uint64_t, std::uint64_t>> order_;
};

}  // namespace superlivo_b_lite
