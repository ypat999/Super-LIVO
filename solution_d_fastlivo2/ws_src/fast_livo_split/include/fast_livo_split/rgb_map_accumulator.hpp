#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_livo_split {

// R_il/t_il and R_cl/P_cl map lidar points into IMU and camera respectively.
// The accumulator projects p_c = T_ci * p_i, so T_ci = T_cl * T_il^-1.
inline Eigen::Isometry3d cameraFromImuExtrinsic(
    const Eigen::Matrix3d& R_il, const Eigen::Vector3d& t_il,
    const Eigen::Matrix3d& R_cl, const Eigen::Vector3d& P_cl) {
  Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
  T_il.linear() = R_il;
  T_il.translation() = t_il;
  Eigen::Isometry3d T_cl = Eigen::Isometry3d::Identity();
  T_cl.linear() = R_cl;
  T_cl.translation() = P_cl;
  return T_cl * T_il.inverse();
}

// Colored world-point accumulator. With voxel_size > 0 the key is the integer
// voxel coordinate, the first valid observation wins, and later observations
// may update the color through a running average. With voxel_size == 0 every
// accepted observation is appended unchanged and no spatial merging occurs.
class RgbMapAccumulator {
 public:
  struct RgbMapOptions {
    // voxel_size > 0 merges by world voxel; 0 keeps every accepted projected
    // observation (including repeated points across scans). max_depth_m <= 0
    // disables the maximum-depth gate; the positive camera-z check remains.
    // Zero is the delivery default: preserve every accepted observation.
    double voxel_size = 0.0;
    double max_depth_m = 80.0;
    int min_pixel_margin = 1;
    bool average_colors = true;
    // true: preserve each scan's original world XYZ and project with the
    // image-time T_wi_vio, matching native publish_frame_world(). false keeps
    // the legacy color-only behavior (T_wi_vio also moves output geometry and
    // projection remains in the scan camera frame).
    bool native_world = false;
    double color_crop_ratio = 1.0;
  };

  RgbMapAccumulator() = default;
  explicit RgbMapAccumulator(const RgbMapOptions& options) : options_(options) {}

  void setCamera(double fx, double fy, double cx, double cy,
                 const Eigen::Matrix3d& R_ci, const Eigen::Vector3d& P_ci,
                 int width, int height) {
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
    R_ci_ = R_ci;
    P_ci_ = P_ci;
    width_ = width;
    height_ = height;
  }

  // Raw images use OpenCV/VIKit order k1,k2,p1,p2[,k3]. For an already
  // rectified image pass an empty vector. Distortion affects pixel sampling
  // only; XYZ remains in the output world frame.
  void setDistortion(const std::vector<double>& distortion) {
    distortion_ = distortion;
  }

  // Add one LIO scan. T_wi_lio maps the original Super world points into the
  // LIO IMU frame. T_wi_vio is the FL2 VIO posterior used for the output world
  // frame. Point_b is preferred when available; otherwise p_w is transformed
  // by T_wi_lio.inverse(). T_il is p_i = T_il * p_lidar.
  size_t addFrame(const std::vector<Eigen::Vector3d>& points_world,
                  const std::vector<Eigen::Vector3d>& points_lidar,
                  const std::vector<bool>& has_lidar,
                  const Eigen::Isometry3d& T_wi_lio,
                  const Eigen::Isometry3d& T_wi_vio,
                  const Eigen::Isometry3d& T_il,
                  const cv::Mat& bgr) {
    if (bgr.empty() || bgr.type() != CV_8UC3 ||
        !(fx_ > 0.0) || !(fy_ > 0.0) || width_ <= 0 || height_ <= 0) {
      return 0;
    }
    const Eigen::Isometry3d T_iw_lio = T_wi_lio.inverse();
    const Eigen::Matrix3d R_wi_vio = T_wi_vio.linear();
    const Eigen::Vector3d t_wi_vio = T_wi_vio.translation();
    size_t colored = 0;
    const size_t n = std::min({points_world.size(), points_lidar.size(),
                               has_lidar.size()});
    for (size_t i = 0; i < n; ++i) {
      Eigen::Vector3d p_l;
      if (has_lidar[i] && points_lidar[i].allFinite()) {
        p_l = points_lidar[i];
      } else {
        if (!points_world[i].allFinite()) continue;
        const Eigen::Vector3d p_i = T_iw_lio * points_world[i];
        p_l = T_il.inverse() * p_i;
      }
      if (!p_l.allFinite()) continue;
      const Eigen::Vector3d p_i = T_il * p_l;
      Eigen::Vector3d p_w = R_wi_vio * p_i + t_wi_vio;
      Eigen::Vector3d p_c = R_ci_ * p_i + P_ci_;
      if (options_.native_world) {
        // Native FL2 colors unchanged world points with the image-time pose.
        // Do not move XYZ to that pose or project in the scan camera frame.
        if (!points_world[i].allFinite()) continue;
        p_w = points_world[i];
        const Eigen::Vector3d p_image_i =
            T_wi_vio.linear().transpose() * (p_w - t_wi_vio);
        p_c = R_ci_ * p_image_i + P_ci_;
      }
      if (!p_w.allFinite()) continue;
      if (!p_c.allFinite() || p_c.z() <= 0.1 ||
          (options_.max_depth_m > 0.0 && p_c.z() > options_.max_depth_m)) {
        continue;
      }
      double u = fx_ * p_c.x() / p_c.z() + cx_;
      double v = fy_ * p_c.y() / p_c.z() + cy_;
      if (distortion_.size() >= 4) {
        const double x = p_c.x() / p_c.z();
        const double y = p_c.y() / p_c.z();
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;
        const double k1 = distortion_[0];
        const double k2 = distortion_[1];
        const double p1 = distortion_[2];
        const double p2 = distortion_[3];
        const double k3 = distortion_.size() >= 5 ? distortion_[4] : 0.0;
        const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
        const double xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        const double yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        u = fx_ * xd + cx_;
        v = fy_ * yd + cy_;
      }
      const int margin = options_.min_pixel_margin;
      if (u < margin || v < margin ||
          u > width_ - 1 - margin || v > height_ - 1 - margin) {
        continue;
      }
      if (options_.color_crop_ratio < 1.0) {
        const double roi_hw = 0.5 * width_ * options_.color_crop_ratio;
        const double roi_hh = 0.5 * height_ * options_.color_crop_ratio;
        if (u < 0.5 * width_ - roi_hw || u > 0.5 * width_ + roi_hw ||
            v < 0.5 * height_ - roi_hh || v > 0.5 * height_ + roi_hh) {
          continue;
        }
      }
      const int u0 = static_cast<int>(std::floor(u));
      const int v0 = static_cast<int>(std::floor(v));
      if (u0 < 0 || v0 < 0 || u0 + 1 >= bgr.cols || v0 + 1 >= bgr.rows) {
        continue;
      }
      const double du = u - u0;
      const double dv = v - v0;
      const cv::Vec3b& c00 = bgr.at<cv::Vec3b>(v0, u0);
      const cv::Vec3b& c01 = bgr.at<cv::Vec3b>(v0, u0 + 1);
      const cv::Vec3b& c10 = bgr.at<cv::Vec3b>(v0 + 1, u0);
      const cv::Vec3b& c11 = bgr.at<cv::Vec3b>(v0 + 1, u0 + 1);
      double b = (1 - du) * (1 - dv) * c00[0] + du * (1 - dv) * c01[0] +
                 (1 - du) * dv * c10[0] + du * dv * c11[0];
      double g = (1 - du) * (1 - dv) * c00[1] + du * (1 - dv) * c01[1] +
                 (1 - du) * dv * c10[1] + du * dv * c11[1];
      double r = (1 - du) * (1 - dv) * c00[2] + du * (1 - dv) * c01[2] +
                 (1 - du) * dv * c10[2] + du * dv * c11[2];
      if (!std::isfinite(b + g + r)) continue;

      if (options_.voxel_size <= 0.0) {
        Entry e;
        e.x = static_cast<float>(p_w.x());
        e.y = static_cast<float>(p_w.y());
        e.z = static_cast<float>(p_w.z());
        e.b = b; e.g = g; e.r = r; e.count = 1;
        ordered_points_.push_back(e);
      } else {
        const Voxel key = voxelKey(p_w);
        auto it = voxels_.find(key);
        if (it == voxels_.end()) {
          Entry e;
          e.x = static_cast<float>(p_w.x());
          e.y = static_cast<float>(p_w.y());
          e.z = static_cast<float>(p_w.z());
          e.b = b; e.g = g; e.r = r; e.count = 1;
          voxels_.emplace(key, e);
        } else if (options_.average_colors) {
          Entry& e = it->second;
          const double n_old = static_cast<double>(e.count);
          e.b = (e.b * n_old + b) / (n_old + 1.0);
          e.g = (e.g * n_old + g) / (n_old + 1.0);
          e.r = (e.r * n_old + r) / (n_old + 1.0);
          ++e.count;
        }
      }
      ++colored;
    }
    return colored;
  }

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud() const {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr out(new pcl::PointCloud<pcl::PointXYZRGB>);
    out->reserve(voxels_.size() + ordered_points_.size());
    const auto append = [&](const Entry& e) {
      if (!std::isfinite(e.x) || !std::isfinite(e.y) || !std::isfinite(e.z)) return;
      pcl::PointXYZRGB p;
      p.x = e.x; p.y = e.y; p.z = e.z;
      p.r = static_cast<std::uint8_t>(std::clamp(e.r, 0.0, 255.0));
      p.g = static_cast<std::uint8_t>(std::clamp(e.g, 0.0, 255.0));
      p.b = static_cast<std::uint8_t>(std::clamp(e.b, 0.0, 255.0));
      out->push_back(p);
    };
    for (const Entry& e : ordered_points_) append(e);
    for (const auto& kv : voxels_) append(kv.second);
    out->width = static_cast<std::uint32_t>(out->size());
    out->height = 1;
    out->is_dense = true;
    return out;
  }

  size_t size() const { return voxels_.size() + ordered_points_.size(); }

 private:
  struct Voxel {
    std::int64_t x, y, z;
    bool operator==(const Voxel& o) const { return x == o.x && y == o.y && z == o.z; }
  };
  struct VoxelHash {
    size_t operator()(const Voxel& v) const {
      std::uint64_t h = static_cast<std::uint64_t>(v.x) * 73856093ULL;
      h ^= static_cast<std::uint64_t>(v.y) * 19349663ULL;
      h ^= static_cast<std::uint64_t>(v.z) * 83492791ULL;
      return static_cast<size_t>(h ^ (h >> 29));
    }
  };
  struct Entry {
    float x, y, z;
    double b, g, r;
    uint32_t count;
  };

  Voxel voxelKey(const Eigen::Vector3d& p) const {
    const double inv = 1.0 / std::max(1e-4, options_.voxel_size);
    return {static_cast<std::int64_t>(std::floor(p.x() * inv)),
            static_cast<std::int64_t>(std::floor(p.y() * inv)),
            static_cast<std::int64_t>(std::floor(p.z() * inv))};
  }

  RgbMapOptions options_;
  double fx_{0}, fy_{0}, cx_{0}, cy_{0};
  Eigen::Matrix3d R_ci_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d P_ci_{Eigen::Vector3d::Zero()};
  int width_{0}, height_{0};
  std::vector<double> distortion_;
  std::unordered_map<Voxel, Entry, VoxelHash> voxels_;
  std::vector<Entry> ordered_points_;
};

}  // namespace fast_livo_split
