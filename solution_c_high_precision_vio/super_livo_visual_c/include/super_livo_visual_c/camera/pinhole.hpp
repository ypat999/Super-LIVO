// ============================================================================
// 方案 C · 针孔相机模型（rectify 口径）
// ----------------------------------------------------------------------------
// 与方案 B 同口径：输入原始内参+畸变，一次性构建 initUndistortRectifyMap，
// 之后所有几何（选点/跟踪/BA）都在 rectified 无畸变图像上按纯针孔推导。
// ============================================================================
#pragma once

#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

class Pinhole {
 public:
  Pinhole() = default;
  /// dist：原始畸变系数（cv::initUndistortRectifyMap 口径，k1..k5 任意长度）。
  Pinhole(double fx, double fy, double cx, double cy, int width, int height,
          const std::vector<double>& dist);

  /// 畸变图 → rectified 灰度（CV_8UC1）。
  cv::Mat rectifyGray(const cv::Mat& bgr_or_gray) const;

  /// rectified 像素 → 归一化平面射线（未归一化，z=1 平面）。
  inline Eigen::Vector3d unproject(double u, double v) const {
    return Eigen::Vector3d((u - cx_) / fx_, (v - cy_) / fy_, 1.0);
  }
  /// rectified 像素 → 单位射线。
  inline Eigen::Vector3d unprojectNormalized(double u, double v) const {
    return unproject(u, v).normalized();
  }
  /// Landmark parameterization is p_c = unit_bearing / rho. Therefore rho is
  /// inverse RADIAL distance and optical-axis camera z is bearing.z()/rho.
  /// Callers must validate bearing/rho before using the returned value.
  static inline double cameraZFromRho(const Eigen::Vector3d& unit_bearing,
                                      double rho) {
    return unit_bearing.z() / rho;
  }
  static inline double rhoFromCameraZ(const Eigen::Vector3d& unit_bearing,
                                      double z) {
    return unit_bearing.z() / z;
  }
  /// 相机系点 → rectified 像素（z 必须为正）。
  inline Eigen::Vector2d project(const Eigen::Vector3d& p) const {
    const double iz = 1.0 / p.z();
    return Eigen::Vector2d(fx_ * p.x() * iz + cx_, fy_ * p.y() * iz + cy_);
  }

  inline double fx() const { return fx_; }
  inline double fy() const { return fy_; }
  inline double cx() const { return cx_; }
  inline double cy() const { return cy_; }
  inline int width() const { return width_; }
  inline int height() const { return height_; }
  inline Eigen::Matrix3d K() const {
    Eigen::Matrix3d k;
    k << fx_, 0, cx_, 0, fy_, cy_, 0, 0, 1;
    return k;
  }

 private:
  void buildMaps(const std::vector<double>& dist);

  double fx_{0}, fy_{0}, cx_{0}, cy_{0};
  int width_{0}, height_{0};
  cv::Mat map1_, map2_;
  bool maps_ready_{false};
};

}  // namespace superlivo_c
