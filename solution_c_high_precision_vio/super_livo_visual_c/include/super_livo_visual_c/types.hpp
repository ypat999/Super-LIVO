// ============================================================================
// 方案 C · 公共类型定义
// ----------------------------------------------------------------------------
// 时间约定：所有 stamp 都是"真实采集时刻"（图像 = header.stamp + img_time_offset；
// IMU 无偏移）。单位秒，双精度。
// ============================================================================
#pragma once

#include <cstdint>
#include <memory>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace superlivo_c {

using KfId = std::int64_t;
using LmId = std::int64_t;

/// IMU 样本（body 系 = IMU 系）。
struct ImuSample {
  double stamp{0.0};
  Eigen::Vector3d acc{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};
};

/// 8+1 光度采样图案：中心 + 半径 3 的 8 邻域（level-0 像素偏移）。
inline constexpr int kPatternSize = 9;
inline constexpr float kPatternOffset[kPatternSize][2] = {
    {0.f, 0.f},   {3.f, 0.f},  {2.f, 2.f},  {0.f, 3.f}, {-2.f, 2.f},
    {-3.f, 0.f},  {-2.f, -2.f}, {0.f, -3.f}, {2.f, -2.f},
};

/// 逆深度地标（host 关键帧参数化）。
struct Landmark {
  struct Obs {
    KfId kf{0};           // 观测所在 KF
    Eigen::Vector2d uv{Eigen::Vector2d::Zero()};  // 该 KF 图像上的像素坐标
    double quality{1.0};  // 跟踪质量 [0,1]
  };

  LmId id{0};
  KfId host{0};
  Eigen::Vector3d bearing{Eigen::Vector3d::Zero()};  // host 相机系单位射线
  // Inverse radial distance [1/m]: p_c=bearing/rho. Optical-axis z is
  // bearing.z()/rho, NOT generally 1/rho.
  double rho{0.0};
  double depth_min{0.0};
  double depth_max{0.0};
  float host_color[kPatternSize]{};                  // host 图案灰度（raw）
  std::vector<Obs> obs;                              // 观测列表（含 host 自身）
  bool mature{false};
  // Iteration28：最后一次可计算的世界坐标（退役/清池时归档用）。
  // 仅在 rho 有效且 host 位姿可得时更新；不要求 mature，避免大量仅 1-2
  // 次观测但已成功三角化的点在导出时被丢弃。
  Eigen::Vector3d last_p_w{Eigen::Vector3d::Zero()};
  bool has_last_p_w{false};
  int immaturity{0};
  int outlier_count{0};
  bool in_backend{true};                             // 参与 BA 的活跃地标
};

/// 关键帧状态（滑窗内）。
struct KfState {
  KfId id{0};
  double stamp{0.0};
  // 图像金字塔（rectified 灰度，level 0 = 全分辨率）
  std::shared_ptr<class Pyramid> pyr;
  // 优化状态（工作线程独占）
  Eigen::Isometry3d T_w_i{Eigen::Isometry3d::Identity()};  // IMU 位姿
  // Ceres 参数块存储：[qw, qx, qy, qz, px, py, pz]（体扰动局部参数化）
  double pose_param[7]{1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double v[3]{0.0, 0.0, 0.0};
  double bg[3]{0.0, 0.0, 0.0};
  double ba[3]{0.0, 0.0, 0.0};
  double affine_a{1.0};  // 该帧作为 target 的仿射增益
  double affine_b{0.0};  // 该帧作为 target 的仿射偏置
  bool pose_fixed{false};
  bool affine_fixed{false};
  bool has_velocity{false};  // VIO 模式下为 true
  std::vector<LmId> hosted;  // 本帧作为 host 的地标
  // 跟踪统计（KF 判据用）
  double last_track_flow{0.0};
  int last_track_inliers{0};
};

using KfPtr = std::shared_ptr<KfState>;
using LmPtr = std::shared_ptr<Landmark>;

/// 相机内参（rectified 后口径）。
struct CameraIntrinsics {
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  int width{0}, height{0};
};

/// 输出位姿样本（发布与 TUM 用）。
struct PoseSample {
  double stamp{0.0};
  Eigen::Isometry3d T_w_i{Eigen::Isometry3d::Identity()};
  bool initialized{false};  // false = 还没进入 bootstrap（恒等轨迹）
};

}  // namespace superlivo_c
