// ============================================================================
// 方案 C · 纯视觉 bootstrap（单目尺度未知阶段的初始化）
// ----------------------------------------------------------------------------
// 等运动 → KLT 长轨迹（锚定帧→当前帧）→ essential（RANSAC）→ recoverPose
// → 两帧三角化首批地标（单位尺度）。失败自动重锚定到最新帧。
// ============================================================================
#pragma once

#include <memory>
#include <vector>

#include <opencv2/core.hpp>

#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"

namespace superlivo_c {

struct BootstrapOptions {
  int max_features{400};
  double min_flow_px{25.0};      // 触发初始化的中位光流
  int min_inliers{30};           // essential 内点数下限
  int min_track_inliers{60};     // 继续跟踪的最低内点数（低于则重锚定）
  double reproj_thresh{2.0};     // 三角化重投影阈值 [px]
  double still_gyro_thresh{0.05};
};

struct BootstrapResult {
  bool ok{false};
  double stamp0{0.0};                                        // 锚定帧时刻
  double median_flow_px{0.0};       // anchor→当前帧中位光流（平移激励门用）
  Eigen::Isometry3d T_w_c1{Eigen::Isometry3d::Identity()};  // 当前帧相机位姿
  std::vector<Eigen::Vector3d> points_cam0;                 // anchor 相机系点
  std::vector<Eigen::Vector2d> uv0, uv1;                    // 两帧像素
  cv::Mat gray0;                                             // anchor 帧灰度图（kf0 金字塔用）
};

class VisualBootstrap {
 public:
  VisualBootstrap(const Pinhole& cam, const BootstrapOptions& opt)
      : cam_(cam), opt_(opt) {}

  /// 每帧喂入（rectified 灰度 + 时刻）。返回 true 表示初始化成功
  /// （result 有效），成功后本对象不再接受帧。
  bool processFrame(const cv::Mat& gray, double stamp, BootstrapResult& out);

  bool anchored() const { return !anchor_gray_.empty(); }
  int framesWaited() const { return frames_; }

  /// 上层判定初始化质量不合格（如平移激励不足）时调用：以当前帧重锚定继续等待。
  void restart(const cv::Mat& gray, double stamp) {
    last_stamp_ = stamp;
    reanchor(gray);
  }

 private:
  void reanchor(const cv::Mat& gray);

  const Pinhole& cam_;
  BootstrapOptions opt_;
  cv::Mat anchor_gray_;
  std::vector<cv::Point2f> anchor_pts_;
  std::vector<cv::Point2f> prev_pts_;
  cv::Mat prev_gray_;
  int frames_{0};
  double last_stamp_{0.0};
  double stamp0_{0.0};
};

}  // namespace superlivo_c
