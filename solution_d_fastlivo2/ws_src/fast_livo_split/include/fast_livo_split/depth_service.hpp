#pragma once

// Independent, header-only metric-depth geometry for host LIO world clouds.
//
// Conventions:
//   * T_wc maps points from the camera frame c to the world frame w.
//   * T_wb * T_bc = T_wc.
//   * A camera point is p_c = (x, y, z), where z is the optical-axis depth
//     in metres. z is NOT the Euclidean distance from the camera centre.
//   * The pinhole projection is u = fx*x/z + cx, v = fy*y/z + cy.
//
// The lookup is deliberately simple: every world point is scanned once and
// the nearest z among projections inside the requested pixel radius wins.
// It is a local nearest-neighbour/z-buffer approximation, not a full
// occlusion-aware reconstruction.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

namespace fast_livo_split {

struct DepthSample {
  bool valid = false;
  double z = 0.0;
  double variance = 0.0;
  double stamp = 0.0;
  double host_stamp = 0.0;
  std::string source;
  std::string reason;
};

struct CameraIntrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
};

struct DepthOptions {
  // Maximum Euclidean distance in pixels between the query pixel and a
  // projected cloud point. Zero permits only the exact projection.
  double max_pixel_radius = 2.0;

  // Inclusive optical-axis depth limits in metres. max_depth may be infinity.
  double min_depth = 0.0;
  double max_depth = std::numeric_limits<double>::infinity();

  // Optional image bounds. When set, a projected point must be inside
  // [0, width - 1] x [0, height - 1] before it can be considered.
  std::optional<int> image_width;
  std::optional<int> image_height;
};

// Provenance copied into successful and unsuccessful samples.
struct DepthMetadata {
  double variance = 0.0;
  double stamp = 0.0;
  double host_stamp = 0.0;
  std::string source = "lio_scan";
};

// Select the host pose for C ref0 metric-depth queries. During synchronous C
// initialization the next LIO frame is usually not available yet, so a target
// slightly newer than the newest received pose may use that newest pose only
// when target-newest_stamp <= max_age_s. There is no extrapolation. Targets
// inside the history require a complete bracket with gaps <= max_age_s.
struct HostPoseSelection {
  bool valid = false;
  bool used_latest = false;
  double host_stamp = 0.0;
  std::string reason;
};

inline HostPoseSelection selectInitHostPose(
    const std::vector<std::pair<double, Eigen::Isometry3d>>& history,
    double target_stamp, double max_age_s) {
  HostPoseSelection out;
  if (history.empty() || !std::isfinite(target_stamp) ||
      !std::isfinite(max_age_s) || max_age_s <= 0.0) {
    out.reason = "invalid_input";
    return out;
  }
  for (std::size_t i = 0; i < history.size(); ++i) {
    if (!std::isfinite(history[i].first) ||
        !history[i].second.matrix().allFinite() ||
        (i > 0 && history[i].first <= history[i - 1].first)) {
      out.reason = "invalid_history";
      return out;
    }
  }
  if (target_stamp < history.front().first) {
    out.reason = "host_pose_not_bracketed";
    return out;
  }
  if (target_stamp > history.back().first) {
    const double age = target_stamp - history.back().first;
    if (age > max_age_s) {
      out.reason = "latest_host_pose_too_old";
      out.host_stamp = history.back().first;
      return out;
    }
    out.valid = true;
    out.used_latest = true;
    out.host_stamp = history.back().first;
    return out;
  }
  const auto upper = std::lower_bound(
      history.begin(), history.end(), target_stamp,
      [](const auto& item, double t) { return item.first < t; });
  if (upper != history.end() && upper->first == target_stamp) {
    out.valid = true;
    out.host_stamp = target_stamp;
    return out;
  }
  if (history.size() < 2 || upper == history.begin() ||
      upper == history.end()) {
    out.reason = "host_pose_boundary";
    return out;
  }
  const auto left = std::prev(upper);
  const double t0 = left->first;
  const double t1 = upper->first;
  if (!(t1 > t0) || t1 - t0 > max_age_s) {
    out.reason = "host_pose_gap";
    return out;
  }
  out.valid = true;
  out.host_stamp = target_stamp;
  return out;
}

namespace depth_service_detail {

inline bool allFinite(const Eigen::Isometry3d& T) {
  return T.matrix().allFinite();
}

inline DepthSample makeSample(bool valid, const std::string& reason,
                              const DepthMetadata& metadata, double z = 0.0) {
  DepthSample sample;
  sample.valid = valid;
  sample.z = z;
  sample.variance = metadata.variance;
  sample.stamp = metadata.stamp;
  sample.host_stamp = metadata.host_stamp;
  sample.source = metadata.source;
  sample.reason = reason;
  return sample;
}

inline DepthSample failure(const std::string& reason,
                           const DepthMetadata& metadata) {
  return makeSample(false, reason, metadata);
}

inline bool validateIntrinsics(const CameraIntrinsics& K,
                               const DepthMetadata& metadata,
                               DepthSample& error) {
  if (!std::isfinite(K.fx) || !std::isfinite(K.fy) ||
      !std::isfinite(K.cx) || !std::isfinite(K.cy)) {
    error = failure("non_finite", metadata);
    return false;
  }
  if (!(K.fx > 0.0) || !(K.fy > 0.0)) {
    error = failure("invalid_input", metadata);
    return false;
  }
  return true;
}

inline bool validateOptions(const DepthOptions& options,
                            const DepthMetadata& metadata,
                            DepthSample& error) {
  if (!std::isfinite(options.max_pixel_radius) ||
      !std::isfinite(options.min_depth) || std::isnan(options.max_depth)) {
    error = failure("non_finite", metadata);
    return false;
  }
  if (options.max_pixel_radius < 0.0 || options.min_depth < 0.0 ||
      options.max_depth < options.min_depth ||
      (options.image_width && *options.image_width <= 0) ||
      (options.image_height && *options.image_height <= 0)) {
    error = failure("invalid_input", metadata);
    return false;
  }
  return true;
}

inline bool insideImage(double u, double v, const DepthOptions& options) {
  if (options.image_width &&
      (u < 0.0 || u > static_cast<double>(*options.image_width - 1))) {
    return false;
  }
  if (options.image_height &&
      (v < 0.0 || v > static_cast<double>(*options.image_height - 1))) {
    return false;
  }
  return true;
}

}  // namespace depth_service_detail

// Look up metric optical-axis depth at a measured pixel.
//
// world_points are fixed world-frame LIO points. Non-finite individual points
// are skipped. If there is no winner, reason is one of:
// non_finite, no_points, behind_camera, out_of_range, no_projection_hit.
inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wc, const Eigen::Vector2d& pixel,
    const CameraIntrinsics& K, const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  using namespace depth_service_detail;

  if (!allFinite(T_wc) || !pixel.allFinite()) {
    return failure("non_finite", metadata);
  }
  DepthSample error;
  if (!validateIntrinsics(K, metadata, error) ||
      !validateOptions(options, metadata, error)) {
    return error;
  }
  if (world_points.empty()) return failure("no_points", metadata);
  if (!insideImage(pixel.x(), pixel.y(), options)) {
    return failure("no_projection_hit", metadata);
  }

  const Eigen::Isometry3d T_cw = T_wc.inverse();

  std::size_t finite_camera_points = 0;
  std::size_t behind_points = 0;
  std::size_t range_rejected_points = 0;
  std::size_t depth_candidates = 0;
  double best_z = std::numeric_limits<double>::infinity();

  for (const Eigen::Vector3d& p_w : world_points) {
    if (!p_w.allFinite()) continue;
    const Eigen::Vector3d p_c = T_cw * p_w;
    if (!p_c.allFinite()) continue;
    ++finite_camera_points;

    const double z = p_c.z();
    if (!(z > 0.0)) {
      ++behind_points;
      continue;
    }
    if (z < options.min_depth || z > options.max_depth) {
      ++range_rejected_points;
      continue;
    }
    ++depth_candidates;

    const double u = K.fx * p_c.x() / z + K.cx;
    const double v = K.fy * p_c.y() / z + K.cy;
    if (!std::isfinite(u) || !std::isfinite(v) ||
        !insideImage(u, v, options)) {
      continue;
    }
    if (std::hypot(u - pixel.x(), v - pixel.y()) <=
            options.max_pixel_radius &&
        z < best_z) {
      best_z = z;
    }
  }

  if (std::isfinite(best_z)) return makeSample(true, "", metadata, best_z);
  if (finite_camera_points == 0) return failure("non_finite", metadata);
  if (depth_candidates == 0) {
    if (range_rejected_points > 0) return failure("out_of_range", metadata);
    if (behind_points > 0) return failure("behind_camera", metadata);
    return failure("no_projection_hit", metadata);
  }
  return failure("no_projection_hit", metadata);
}

// Reusable projection index for many rays into the SAME world cloud, camera
// pose, intrinsics and depth range. It is an acceleration structure only:
// queries apply the same Euclidean pixel radius and nearest-z selection as
// depthFromWorldCloud(). Build once per (host pose, scan), not once per ray.
class ProjectedDepthIndex {
 public:
  ProjectedDepthIndex() = default;

  bool build(const std::vector<Eigen::Vector3d>& world_points,
             const Eigen::Isometry3d& T_wc, const CameraIntrinsics& K,
             const DepthOptions& options = DepthOptions(),
             std::string* error_reason = nullptr) {
    using namespace depth_service_detail;
    clear();
    options_ = options;
    if (!allFinite(T_wc)) return failBuild("non_finite", error_reason);
    DepthMetadata metadata;
    DepthSample validation_error;
    if (!validateIntrinsics(K, metadata, validation_error) ||
        !validateOptions(options, metadata, validation_error)) {
      return failBuild(validation_error.reason.empty()
                           ? "invalid_input"
                           : validation_error.reason,
                       error_reason);
    }
    K_ = K;
    T_cw_ = T_wc.inverse();
    if (world_points.empty()) return failBuild("no_points", error_reason);

    const double radius = options.max_pixel_radius;
    if (!std::isfinite(radius)) return failBuild("invalid_input", error_reason);
    // One-pixel cells are sufficient: a query examines every cell intersecting
    // its circular neighbourhood, then evaluates exact Euclidean distance.
    cell_size_ = std::max(1.0, std::ceil(radius));
    for (const Eigen::Vector3d& p_w : world_points) {
      if (!p_w.allFinite()) continue;
      const Eigen::Vector3d p_c = T_cw_ * p_w;
      if (!p_c.allFinite()) continue;
      ++finite_camera_points_;
      const double z = p_c.z();
      if (!(z > 0.0)) {
        ++behind_points_;
        continue;
      }
      if (z < options.min_depth || z > options.max_depth) {
        ++range_rejected_points_;
        continue;
      }
      ++depth_candidates_;
      const double u = K.fx * p_c.x() / z + K.cx;
      const double v = K.fy * p_c.y() / z + K.cy;
      if (!std::isfinite(u) || !std::isfinite(v) ||
          !insideImage(u, v, options)) {
        continue;
      }
      Entry entry;
      entry.u = u;
      entry.v = v;
      entry.z = z;
      const int64_t cx = cell(u);
      const int64_t cy = cell(v);
      cells_[cellKey(cx, cy)].push_back(entry);
    }
    built_ = true;
    return true;
  }

  // False when converting the query's cell range to int64 could overflow.
  // Callers with unbounded image coordinates should use the legacy full-cloud
  // scan for such non-physical inputs instead of invoking the cell iterator.
  bool queryIsRepresentable(const Eigen::Vector2d& pixel) const {
    if (!built_ || !pixel.allFinite() || options_.max_pixel_radius < 0.0 ||
        !std::isfinite(options_.max_pixel_radius)) {
      return false;
    }
    const double cell_limit =
        static_cast<double>(std::numeric_limits<int64_t>::max() / 4) *
        cell_size_;
    return std::abs(pixel.x()) + options_.max_pixel_radius <= cell_limit &&
           std::abs(pixel.y()) + options_.max_pixel_radius <= cell_limit;
  }

  DepthSample query(const Eigen::Vector2d& pixel,
                    const DepthMetadata& metadata = DepthMetadata()) const {
    using namespace depth_service_detail;
    if (!built_) return failure("invalid_input", metadata);
    if (!pixel.allFinite()) return failure("non_finite", metadata);
    if (!queryIsRepresentable(pixel)) {
      return failure("unrepresentable_query", metadata);
    }
    if (!insideImage(pixel.x(), pixel.y(), options_)) {
      return failure("no_projection_hit", metadata);
    }

    const double radius = options_.max_pixel_radius;
    const int64_t min_cx = cell(pixel.x() - radius);
    const int64_t max_cx = cell(pixel.x() + radius);
    const int64_t min_cy = cell(pixel.y() - radius);
    const int64_t max_cy = cell(pixel.y() + radius);
    const double radius2 = radius * radius;
    double best_z = std::numeric_limits<double>::infinity();
    for (int64_t cx = min_cx; cx <= max_cx; ++cx) {
      for (int64_t cy = min_cy; cy <= max_cy; ++cy) {
        const auto it = cells_.find(cellKey(cx, cy));
        if (it == cells_.end()) continue;
        for (const Entry& entry : it->second) {
          if (entry.z >= best_z) continue;
          const double du = entry.u - pixel.x();
          const double dv = entry.v - pixel.y();
          if (du * du + dv * dv <= radius2) best_z = entry.z;
        }
      }
    }
    if (std::isfinite(best_z)) {
      return makeSample(true, "", metadata, best_z);
    }
    if (finite_camera_points_ == 0) return failure("non_finite", metadata);
    if (depth_candidates_ == 0) {
      if (range_rejected_points_ > 0) return failure("out_of_range", metadata);
      if (behind_points_ > 0) return failure("behind_camera", metadata);
    }
    return failure("no_projection_hit", metadata);
  }

  DepthSample queryRay(const Eigen::Vector3d& ray_camera,
                       const DepthMetadata& metadata = DepthMetadata()) const {
    using namespace depth_service_detail;
    if (!ray_camera.allFinite()) return failure("non_finite", metadata);
    if (!(ray_camera.z() > 0.0)) return failure("behind_camera", metadata);
    const double u = K_.fx * ray_camera.x() / ray_camera.z() + K_.cx;
    const double v = K_.fy * ray_camera.y() / ray_camera.z() + K_.cy;
    if (!std::isfinite(u) || !std::isfinite(v)) {
      return failure("non_finite", metadata);
    }
    return query({u, v}, metadata);
  }

 private:
  struct Entry {
    double u{0.0};
    double v{0.0};
    double z{0.0};
  };
  using CellKey = std::pair<int64_t, int64_t>;
  struct CellHash {
    std::size_t operator()(const CellKey& key) const noexcept {
      const uint64_t x = static_cast<uint64_t>(key.first);
      const uint64_t y = static_cast<uint64_t>(key.second);
      return static_cast<std::size_t>(x ^ (y + 0x9e3779b97f4a7c15ULL +
                                           (x << 6) + (x >> 2)));
    }
  };

  static bool failBuild(const std::string& reason, std::string* out) {
    if (out) *out = reason;
    return false;
  }

  void clear() {
    cells_.clear();
    built_ = false;
    finite_camera_points_ = 0;
    behind_points_ = 0;
    range_rejected_points_ = 0;
    depth_candidates_ = 0;
  }

  int64_t cell(double pixel) const {
    return static_cast<int64_t>(std::floor(pixel / cell_size_));
  }

  static CellKey cellKey(int64_t cx, int64_t cy) { return {cx, cy}; }

  DepthOptions options_;
  CameraIntrinsics K_;
  Eigen::Isometry3d T_cw_{Eigen::Isometry3d::Identity()};
  double cell_size_{1.0};
  bool built_{false};
  std::size_t finite_camera_points_{0};
  std::size_t behind_points_{0};
  std::size_t range_rejected_points_{0};
  std::size_t depth_candidates_{0};
  std::unordered_map<CellKey, std::vector<Entry>, CellHash> cells_;
};

// Scalar-intrinsics convenience overload.
inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wc, const Eigen::Vector2d& pixel, double fx,
    double fy, double cx, double cy,
    const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  return depthFromWorldCloud(world_points, T_wc, pixel,
                             CameraIntrinsics{fx, fy, cx, cy}, options,
                             metadata);
}

// Camera-ray query. The ray may be a unit bearing, a z=1 plane ray, or any
// finite pinhole ray with positive z; only x/z and y/z are used for projection.
inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wc, const Eigen::Vector3d& ray_camera,
    const CameraIntrinsics& K, const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  using namespace depth_service_detail;
  DepthSample error;
  if (!allFinite(T_wc) || !ray_camera.allFinite()) {
    return failure("non_finite", metadata);
  }
  if (!validateIntrinsics(K, metadata, error) ||
      !validateOptions(options, metadata, error)) {
    return error;
  }
  if (!(ray_camera.z() > 0.0)) {
    return failure("behind_camera", metadata);
  }
  const double u = K.fx * ray_camera.x() / ray_camera.z() + K.cx;
  const double v = K.fy * ray_camera.y() / ray_camera.z() + K.cy;
  if (!std::isfinite(u) || !std::isfinite(v)) {
    return depth_service_detail::failure("non_finite", metadata);
  }
  return depthFromWorldCloud(world_points, T_wc, Eigen::Vector2d(u, v), K,
                             options, metadata);
}

inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wc, const Eigen::Vector3d& ray_camera, double fx,
    double fy, double cx, double cy,
    const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  return depthFromWorldCloud(world_points, T_wc, ray_camera,
                             CameraIntrinsics{fx, fy, cx, cy}, options,
                             metadata);
}

// T_wb/T_bc convenience forms: T_wc = T_wb * T_bc.
inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector2d& pixel, const CameraIntrinsics& K,
    const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  return depthFromWorldCloud(world_points, T_wb * T_bc, pixel, K, options,
                             metadata);
}

inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector2d& pixel, double fx, double fy, double cx, double cy,
    const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  return depthFromWorldCloud(world_points, T_wb, T_bc, pixel,
                             CameraIntrinsics{fx, fy, cx, cy}, options,
                             metadata);
}

inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector3d& ray_camera, const CameraIntrinsics& K,
    const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  return depthFromWorldCloud(world_points, T_wb * T_bc, ray_camera, K, options,
                             metadata);
}

inline DepthSample depthFromWorldCloud(
    const std::vector<Eigen::Vector3d>& world_points,
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector3d& ray_camera, double fx, double fy, double cx,
    double cy, const DepthOptions& options = DepthOptions(),
    const DepthMetadata& metadata = DepthMetadata()) {
  return depthFromWorldCloud(world_points, T_wb, T_bc, ray_camera,
                             CameraIntrinsics{fx, fy, cx, cy}, options,
                             metadata);
}

// Convert a camera ray and optical-axis depth z to a fixed world point.
//
// For ANY ray with nonzero positive z (including a unit bearing), the camera
// point is:
//     p_c = ray * (z / ray.z())
// so p_c.z() == z. In particular, do NOT use bearing.normalized() * z here:
// for a unit bearing that would make the optical-axis depth z*bearing.z().
// Returns false with reason non_finite/behind_camera/out_of_range on invalid
// input. On failure p_w is set to NaN.
inline bool worldPointFromBearingAndCameraZ(
    const Eigen::Isometry3d& T_wc, const Eigen::Vector3d& ray_camera,
    double depth_z, Eigen::Vector3d& p_w, std::string* reason = nullptr) {
  const auto fail = [&](const char* why) {
    p_w.setConstant(std::numeric_limits<double>::quiet_NaN());
    if (reason) *reason = why;
    return false;
  };
  if (!depth_service_detail::allFinite(T_wc) || !ray_camera.allFinite() ||
      !std::isfinite(depth_z)) {
    return fail("non_finite");
  }
  if (!(ray_camera.z() > 0.0)) return fail("behind_camera");
  if (!(depth_z > 0.0)) return fail("out_of_range");

  const Eigen::Vector3d p_c = ray_camera * (depth_z / ray_camera.z());
  p_w = T_wc * p_c;
  if (!p_w.allFinite()) return fail("non_finite");
  if (reason) reason->clear();
  return true;
}

// Value-returning convenience overload. Invalid inputs yield an all-NaN p_w.
inline Eigen::Vector3d worldPointFromBearingAndCameraZ(
    const Eigen::Isometry3d& T_wc, const Eigen::Vector3d& ray_camera,
    double depth_z) {
  Eigen::Vector3d p_w;
  std::string reason;
  if (!worldPointFromBearingAndCameraZ(T_wc, ray_camera, depth_z, p_w,
                                        &reason)) {
    p_w.setConstant(std::numeric_limits<double>::quiet_NaN());
  }
  return p_w;
}

// Direct conversion for a ray already expressed on the normalized z=1 image
// plane, e.g. ray=((u-cx)/fx, (v-cy)/fy, 1). Here p_c=ray*depth_z exactly.
// Rays whose z is not 1 are rejected to prevent accidentally mixing this
// convention with a unit bearing.
inline bool worldPointFromZ1RayAndCameraZ(
    const Eigen::Isometry3d& T_wc, const Eigen::Vector3d& ray_z1,
    double depth_z, Eigen::Vector3d& p_w, std::string* reason = nullptr) {
  const auto fail = [&](const char* why) {
    p_w.setConstant(std::numeric_limits<double>::quiet_NaN());
    if (reason) *reason = why;
    return false;
  };
  if (!depth_service_detail::allFinite(T_wc) || !ray_z1.allFinite() ||
      !std::isfinite(depth_z)) {
    return fail("non_finite");
  }
  if (!(depth_z > 0.0)) return fail("out_of_range");
  if (std::abs(ray_z1.z() - 1.0) > 1e-12) return fail("invalid_input");

  p_w = T_wc * (ray_z1 * depth_z);
  if (!p_w.allFinite()) return fail("non_finite");
  if (reason) reason->clear();
  return true;
}

// Radial-range convention: range_m is Euclidean distance along the bearing,
// not optical-axis z. Therefore p_c=bearing.normalized()*range_m. Use this
// only when the supplied depth truly is ray length/range.
inline bool worldPointFromBearingAndRange(
    const Eigen::Isometry3d& T_wc, const Eigen::Vector3d& bearing,
    double range_m, Eigen::Vector3d& p_w, std::string* reason = nullptr) {
  const auto fail = [&](const char* why) {
    p_w.setConstant(std::numeric_limits<double>::quiet_NaN());
    if (reason) *reason = why;
    return false;
  };
  if (!depth_service_detail::allFinite(T_wc) || !bearing.allFinite() ||
      !std::isfinite(range_m)) {
    return fail("non_finite");
  }
  if (!(bearing.z() > 0.0) || !(bearing.norm() > 0.0) ||
      !std::isfinite(bearing.norm())) {
    return fail("behind_camera");
  }
  if (!(range_m > 0.0)) return fail("out_of_range");

  p_w = T_wc * (bearing.normalized() * range_m);
  if (!p_w.allFinite()) return fail("non_finite");
  if (reason) reason->clear();
  return true;
}

inline bool worldPointFromBearingAndCameraZ(
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector3d& ray_camera, double depth_z,
    Eigen::Vector3d& p_w, std::string* reason = nullptr) {
  return worldPointFromBearingAndCameraZ(T_wb * T_bc, ray_camera, depth_z,
                                         p_w, reason);
}

inline bool worldPointFromZ1RayAndCameraZ(
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector3d& ray_z1, double depth_z, Eigen::Vector3d& p_w,
    std::string* reason = nullptr) {
  return worldPointFromZ1RayAndCameraZ(T_wb * T_bc, ray_z1, depth_z, p_w,
                                       reason);
}

inline bool worldPointFromBearingAndRange(
    const Eigen::Isometry3d& T_wb, const Eigen::Isometry3d& T_bc,
    const Eigen::Vector3d& bearing, double range_m, Eigen::Vector3d& p_w,
    std::string* reason = nullptr) {
  return worldPointFromBearingAndRange(T_wb * T_bc, bearing, range_m, p_w,
                                       reason);
}

}  // namespace fast_livo_split
