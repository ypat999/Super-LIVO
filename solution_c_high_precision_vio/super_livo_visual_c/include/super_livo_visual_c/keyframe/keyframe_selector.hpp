// ============================================================================
// 方案 C · 关键帧判据（DSO 口径）
// ----------------------------------------------------------------------------
// 满足任一即建 KF：平均光流 / 旋转角超阈；强制：可见比例不足、曝光大幅漂移。
// ============================================================================
#pragma once

#include "super_livo_visual_c/frontend/direct_tracker.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"

namespace superlivo_c {

struct KeyframeOptions {
  double min_flow_px{25.0};     // 平均光流阈（640 宽）
  double min_rot_deg{6.0};      // 与最近 KF 旋转差阈
  double min_visibility{0.6};   // 参考帧活跃点可见比例（低于则强制）
  double min_inlier_ratio{0.4}; // 跟踪内点比例过低 → 不建 KF（质量太差）
  int exposure_force_frames{3}; // 仿射漂移持续帧数 → 强制
  double affine_gain_thresh{0.35};
  double affine_bias_thresh{25.0};
};

class KeyframeSelector {
 public:
  explicit KeyframeSelector(const KeyframeOptions& opt) : opt_(opt) {}

  /// 输入：跟踪结果、与最近 KF 的旋转差、跟踪总点数。
  /// 输出：是否建 KF。
  /// 注意：强制项（可见性骤降/曝光漂移）必须在质量门之前判定——
  /// 跟踪质量差恰恰说明锚定参考已陈旧，此时更应落新锚，否则死锁
  /// （锚越旧质量越差 → 质量门越拒绝 → 锚永远不更新）。
  bool shouldCreateKeyframe(const TrackResult& tr, double rot_deg,
                            int total_track_points, int prev_ref_points) const {
    if (!tr.ok) return false;
    // 强制项 1：可见性骤降 → 强制落锚
    if (prev_ref_points > 0 &&
        tr.inliers < opt_.min_visibility * prev_ref_points) {
      return true;
    }
    // 强制项 2：曝光漂移连续多帧超阈 → 强制落锚
    if (std::abs(tr.a - 1.0) > opt_.affine_gain_thresh ||
        std::abs(tr.b) > opt_.affine_bias_thresh) {
      ++exposure_count_;
      if (exposure_count_ >= opt_.exposure_force_frames) {
        return true;
      }
    } else {
      exposure_count_ = 0;
    }
    // 质量门：只限制"正常判据"（光流/旋转）触发建 KF
    if (total_track_points > 0 &&
        tr.inliers < opt_.min_inlier_ratio * total_track_points) {
      return false;
    }
    if (tr.mean_flow > opt_.min_flow_px) return true;
    if (rot_deg > opt_.min_rot_deg) return true;
    return false;
  }

 private:
  KeyframeOptions opt_;
  mutable int exposure_count_{0};
};

}  // namespace superlivo_c
