#pragma once

#include "super_livo_visual_b/projection.hpp"
#include "super_livo_visual_b/types.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace superlivo_b {

struct PersistentAnchorOptions {
  bool enabled{false};
  // 新锚点由首帧当前 LiDAR 扫描的关联点建立，之后跨帧持久复用。
  double sigma_anchor_m{0.05};
  double anchor_keep_sec{20.0};
  std::size_t max_anchors{20000};
  int max_observations{16};
  // 旧 B LidarVisualConstraint 噪声模型/失配状态机：
  // 锚点投影误差 > max_pixel_error_anchored 直接剔除并累计失配；
  // > mismatch_pixel_error 作为弱约束并按方差放大；连续失配达到
  // mismatch_streak 后隔离；整帧失配比例过高则整批锚点观测不进入更新。
  double max_pixel_error_anchored{60.0};
  double mismatch_pixel_error{12.0};
  int mismatch_streak{3};
  double mismatch_variance_scale{4.0};
  double mismatch_global_fraction{0.6};
  bool recover_isolated_anchors{false};
  double recovery_max_holdout_px{5.0};
  double recovery_variance_scale{4.0};
};

struct PersistentAnchor {
  Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
  double created_stamp{0.0};
  double last_seen_stamp{0.0};
  int observations{0};
  int mismatch_count{0};
  bool isolated{false};
  // 与旧 B anchor_source 语义一致：3 = 当前 LiDAR 地图点关联创建，
  // 4 = 隔离恢复。历史继承（2）与保存锚点（1）由调用方显式指定。
  int anchor_source{3};
};

struct AnchorLookup {
  enum class Status {
    kNoAnchor,
    kAccepted,
    kWeakAccepted,
    kRejectedOutlier,
    kRejectedIsolated,
  };
  Status status{Status::kNoAnchor};
  ReprojectionObservation observation;
  std::string reason;
  double pixel_error{0.0};
  double anchor_age_s{0.0};
};

// 持久 2D-3D 锚点存储（吸收自旧 B FeatureTrack + LidarVisualConstraint）。
// 锚点只在首次观测帧建立一次，之后每帧把同一世界点投影到当前图像并与
// KLT 像素比较，从而产生真实跨帧视觉残差；没有锚点时调用方再用当前
// LiDAR 扫描最近邻建立新锚点。
class PersistentAnchorStore {
 public:
  explicit PersistentAnchorStore(PersistentAnchorOptions options = {})
      : options_(options) {}

  void reset() {
    anchors_.clear();
    active_ids_.clear();
    frame_anchored_ = 0;
    frame_mismatch_ = 0;
  }

  const PersistentAnchorOptions& options() const { return options_; }
  std::size_t size() const { return anchors_.size(); }
  std::size_t isolatedCount() const {
    std::size_t count = 0;
    for (const auto& [id, anchor] : anchors_) {
      (void)id;
      if (anchor.isolated) ++count;
    }
    return count;
  }

  void beginFrame() {
    active_ids_.clear();
    frame_anchored_ = 0;
    frame_mismatch_ = 0;
  }

  bool hasAnchor(std::uint64_t anchor_id) const {
    return anchors_.find(anchor_id) != anchors_.end();
  }

  const PersistentAnchor* find(std::uint64_t anchor_id) const {
    const auto it = anchors_.find(anchor_id);
    return it == anchors_.end() ? nullptr : &it->second;
  }

  // 建立持久锚点；已存在返回 false。
  bool add(std::uint64_t anchor_id, const Eigen::Vector3d& p_w, double stamp,
           int anchor_source = 3) {
    if (anchor_id == 0 || !p_w.allFinite()) return false;
    if (anchors_.find(anchor_id) != anchors_.end()) return false;
    if (anchors_.size() >= options_.max_anchors) {
      evictOldest();
    }
    PersistentAnchor anchor;
    anchor.p_w = p_w;
    anchor.created_stamp = stamp;
    anchor.last_seen_stamp = stamp;
    anchor.observations = 1;
    anchor.anchor_source = anchor_source;
    anchors_.emplace(anchor_id, anchor);
    return true;
  }

  AnchorLookup observe(std::uint64_t anchor_id, const Eigen::Vector2d& uv,
                       double sigma_track_px, double quality,
                       const BodyPose& source_pose,
                       const BodyCameraExtrinsic& extrinsic,
                       const CameraIntrinsics& intrinsics, double stamp,
                       double min_depth = 1e-3, int pixel_margin = 0) {
    AnchorLookup out;
    auto it = anchors_.find(anchor_id);
    if (it == anchors_.end()) {
      out.reason = "NO_ANCHOR";
      return out;
    }
    PersistentAnchor& anchor = it->second;
    active_ids_.insert(anchor_id);
    ++frame_anchored_;

    const double age = std::max(0.0, stamp - anchor.created_stamp);
    out.anchor_age_s = age;
    const auto projection = projectWorldPoint(
        source_pose, extrinsic, anchor.p_w, intrinsics, min_depth, pixel_margin);
    if (!projection.valid) {
      out.reason = "ANCHOR_" + projection.rejection_reason;
      return out;
    }
    const double error = (uv - projection.uv).norm();
    out.pixel_error = error;

    if (error > options_.max_pixel_error_anchored) {
      ++frame_mismatch_;
      ++anchor.mismatch_count;
      if (anchor.mismatch_count >= options_.mismatch_streak) {
        anchor.isolated = true;
      }
      out.status = AnchorLookup::Status::kRejectedOutlier;
      out.reason = "ANCHOR_OUTLIER";
      return out;
    }

    if (anchor.isolated) {
      if (!options_.recover_isolated_anchors ||
          error > options_.recovery_max_holdout_px) {
        out.status = AnchorLookup::Status::kRejectedIsolated;
        out.reason = "ANCHOR_ISOLATED";
        return out;
      }
      anchor.isolated = false;
      anchor.mismatch_count = 0;
      anchor.anchor_source = 4;
      out.status = AnchorLookup::Status::kWeakAccepted;
      out.reason = "ANCHOR_RECOVERED";
      fillObservation(anchor, anchor_id, uv, sigma_track_px, quality, age,
                      options_.recovery_variance_scale, out.observation);
      anchor.last_seen_stamp = stamp;
      ++anchor.observations;
      return out;
    }

    if (error > options_.mismatch_pixel_error) {
      ++frame_mismatch_;
      ++anchor.mismatch_count;
      if (anchor.mismatch_count >= options_.mismatch_streak) {
        anchor.isolated = true;
        out.status = AnchorLookup::Status::kRejectedIsolated;
        out.reason = "ANCHOR_ISOLATED";
        return out;
      }
      out.status = AnchorLookup::Status::kWeakAccepted;
      out.reason = "ANCHOR_WEAK";
      fillObservation(anchor, anchor_id, uv, sigma_track_px, quality, age,
                      options_.mismatch_variance_scale, out.observation);
      anchor.last_seen_stamp = stamp;
      ++anchor.observations;
      return out;
    }

    anchor.mismatch_count = 0;
    out.status = AnchorLookup::Status::kAccepted;
    out.reason = "ANCHOR_ACCEPTED";
    fillObservation(anchor, anchor_id, uv, sigma_track_px, quality, age, 1.0,
                    out.observation);
    anchor.last_seen_stamp = stamp;
    ++anchor.observations;
    return out;
  }

  // 帧末全局失配比例保护：超过阈值时该帧全部锚点观测作废。
  bool globalMismatchActive() const {
    if (frame_anchored_ < 4 || options_.mismatch_global_fraction <= 0.0) {
      return false;
    }
    const double fraction = static_cast<double>(frame_mismatch_) /
                            static_cast<double>(frame_anchored_);
    return fraction > options_.mismatch_global_fraction;
  }

  void endFrame(double stamp) {
    if (options_.anchor_keep_sec > 0.0) {
      for (auto it = anchors_.begin(); it != anchors_.end();) {
        if (stamp - it->second.last_seen_stamp > options_.anchor_keep_sec) {
          it = anchors_.erase(it);
        } else {
          ++it;
        }
      }
    }
    active_ids_.clear();
  }

 private:
  void fillObservation(const PersistentAnchor& anchor,
                       std::uint64_t anchor_id, const Eigen::Vector2d& uv,
                       double sigma_track_px, double quality, double age,
                       double variance_scale,
                       ReprojectionObservation& obs) const {
    const double variance_scale_clamped =
        variance_scale > 0.0 ? variance_scale : 1.0;
    obs.p_w = anchor.p_w;
    obs.uv_observed = uv;
    obs.anchor_id = anchor_id;
    obs.map_covariance_declared = true;
    obs.sigma_world = (options_.sigma_anchor_m * options_.sigma_anchor_m *
                       variance_scale_clamped) *
                      Eigen::Matrix3d::Identity();
    obs.sigma_track_px = sigma_track_px;
    obs.sigma_association_px = 0.5;
    obs.quality = quality;
    obs.anchor_age_s = age;
    obs.anchor_source = anchor.anchor_source;
  }

  void evictOldest() {
    if (anchors_.empty()) return;
    auto oldest = anchors_.begin();
    for (auto it = anchors_.begin(); it != anchors_.end(); ++it) {
      if (it->second.last_seen_stamp < oldest->second.last_seen_stamp) {
        oldest = it;
      }
    }
    anchors_.erase(oldest);
  }

  PersistentAnchorOptions options_;
  std::unordered_map<std::uint64_t, PersistentAnchor> anchors_;
  std::unordered_set<std::uint64_t> active_ids_;
  int frame_anchored_{0};
  int frame_mismatch_{0};
};

}  // namespace superlivo_b
