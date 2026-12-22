#pragma once

#include <vector>

#include <Eigen/Core>

#include "pointcloud_colorizer/image_sync.hpp"
#include "pointcloud_colorizer/occlusion_check.hpp"
#include "pointcloud_colorizer/pose_interpolation.hpp"
#include "pointcloud_colorizer/projection.hpp"
#include "pointcloud_colorizer/rgb_assignment.hpp"

namespace colorizer {

// ============================================================================
// 彩色点云流水线（对应 gpt双方案设计.md §2.4 / §六.2）
// ----------------------------------------------------------------------------
// 目标：为每个 LiDAR 点赋予可靠的图像颜色，输出彩色点云。与视觉定位完全解耦，
//   即使视觉定位关闭也能独立工作（gpt §六.2 强调彩色点云与定位主干不强耦合）。
//
// 处理流程（阶段 1 实现）：
//   1. ImageSync             ：在图像缓存中挑选与扫描窗口对齐的一帧（曝光中点优先）
//   2. LidarPoseInterpolator ：按每点时间戳插值位姿（运动补偿，点云非瞬时完成）
//   3. Projector             ：P_W = T_WL(t_i)·P_L -> P_C = T_CL·P_W -> 针孔投影
//   4. OcclusionChecker      ：视野/深度/遮挡与深度边缘检查
//   5. RgbAssigner           ：从图像采样 RGB，并维护颜色观测质量
//
// 注意：与方案 B 共用本包，方案 B 直接复用，不做重复实现。
// ============================================================================

/// 彩色点云流水线：同步 -> 逐点位姿插值 -> 投影 -> 遮挡检查 -> RGB 赋值。
class ColorizerPipeline {
 public:
  /// 可选的逐帧诊断计数；默认 nullptr，不改变处理逻辑。
  struct Stats {
    std::size_t input{0};
    std::size_t pose_fail{0};
    std::size_t behind_or_outside_frustum{0};
    std::size_t fov_reject{0};
    std::size_t hits{0};
    std::size_t depth_edge_reject{0};
    std::size_t occlusion_reject{0};
    std::size_t low_quality_reject{0};
    std::size_t rgb_assign_fail{0};
    std::size_t assigned{0};
  };

  struct Options {
    CameraIntrinsics intrinsics;                          ///< 相机内参
    Eigen::Matrix4d T_cl{Eigen::Matrix4d::Identity()};    ///< LiDAR -> Camera 外参
    ImageSync::Options sync;
    Projector::Options projector;                          ///< 投影/着色 ROI（含 crop_ratio）
    OcclusionChecker::Options occlusion;
    RgbAssigner::Options rgb;
    /// 位姿插值允许的最大相邻采样间隔（秒）。与 sync.max_offset（图像同步窗口）
    /// 是两件不同的事：/lio/odom 通常 10 Hz，用图像窗口反过来限制位姿间隔会让
    /// 所有点都因"采样间隔过大"被跳过（全部 quality=0）。
    double pose_max_gap{0.5};
  };

  explicit ColorizerPipeline(const Options& options);

  /// 输入一帧点云（含每点时间戳）、图像缓存与位姿缓存，输出带色点云。
  /// @param points_lidar 原始 LiDAR 点（LiDAR 系）
  /// @param point_stamps 与 points_lidar 一一对应的每点采集时间戳
  /// @param images       候选图像缓存（含曝光中点时间戳）
  /// @param poses        LiDAR 位姿采样缓存（用于运动补偿插值）
  /// @param use_provided_image_only 为 true 时 images 必须恰好包含一张有效图，
  ///        跳过图像-扫描时间匹配，用于在线多视角历史图像。点云时间戳仍用于
  ///        位姿插值和运动补偿，不能传入历史图像时刻代替。
  std::vector<ColoredPoint> process(const std::vector<Eigen::Vector3f>& points_lidar,
                                    const std::vector<double>& point_stamps,
                                    const std::vector<TimedImage>& images,
                                    const std::vector<PoseSample>& poses,
                                    Stats* stats,
                                    const std::vector<double>* raw_distortion,
                                    bool use_provided_image_only) const;

  // 六参数兼容符号：默认实参不会生成独立函数，显式声明/定义供旧调用方链接。
  std::vector<ColoredPoint> process(const std::vector<Eigen::Vector3f>& points_lidar,
                                    const std::vector<double>& point_stamps,
                                    const std::vector<TimedImage>& images,
                                    const std::vector<PoseSample>& poses,
                                    Stats* stats,
                                    const std::vector<double>* raw_distortion,
                                    bool use_provided_image_only = false) const;

  /// 兼容已编译调用方的五参数/四参数符号；均等价于 raw_distortion=nullptr。
  std::vector<ColoredPoint> process(const std::vector<Eigen::Vector3f>& points_lidar,
                                    const std::vector<double>& point_stamps,
                                    const std::vector<TimedImage>& images,
                                    const std::vector<PoseSample>& poses,
                                    Stats* stats) const;
  std::vector<ColoredPoint> process(const std::vector<Eigen::Vector3f>& points_lidar,
                                    const std::vector<double>& point_stamps,
                                    const std::vector<TimedImage>& images,
                                    const std::vector<PoseSample>& poses) const;

  const Options& options() const;

 private:
  Options options_;
};

}  // namespace colorizer