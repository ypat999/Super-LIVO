#include "super_livo_visual_a/frontend/voxel_patch_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <opencv2/imgproc.hpp>

namespace superlivo_a {

namespace {

double percentile(const std::vector<double>& sorted, double q) {
  if (sorted.empty()) return 0.0;
  const double pos = std::clamp(q, 0.0, 1.0) *
                     static_cast<double>(sorted.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
  const std::size_t hi = std::min(sorted.size() - 1, lo + 1);
  const double w = pos - static_cast<double>(lo);
  return sorted[lo] * (1.0 - w) + sorted[hi] * w;
}

bool makePlaneBasis(const Eigen::Vector3d& normal, Eigen::Vector3d& u,
                    Eigen::Vector3d& v) {
  if (!normal.allFinite() || normal.norm() < 1e-9) return false;
  const Eigen::Vector3d n = normal.normalized();
  Eigen::Vector3d ref = Eigen::Vector3d::UnitZ();
  if (std::fabs(n.dot(ref)) > 0.9) ref = Eigen::Vector3d::UnitX();
  u = ref.cross(n);
  if (!u.allFinite() || u.norm() < 1e-9) return false;
  u.normalize();
  v = n.cross(u);
  if (!v.allFinite() || v.norm() < 1e-9) return false;
  v.normalize();
  return true;
}

bool bilinearSample(const cv::Mat& gray, double u, double v,
                    std::uint8_t& out) {
  if (gray.empty() || gray.type() != CV_8UC1) return false;
  if (!(u >= 0.0 && v >= 0.0 && u <= gray.cols - 1.0 &&
        v <= gray.rows - 1.0)) {
    return false;
  }
  const int x0 = static_cast<int>(std::floor(u));
  const int y0 = static_cast<int>(std::floor(v));
  const int x1 = std::min(x0 + 1, gray.cols - 1);
  const int y1 = std::min(y0 + 1, gray.rows - 1);
  const double ax = u - x0;
  const double ay = v - y0;
  const double v00 = gray.at<std::uint8_t>(y0, x0);
  const double v01 = gray.at<std::uint8_t>(y0, x1);
  const double v10 = gray.at<std::uint8_t>(y1, x0);
  const double v11 = gray.at<std::uint8_t>(y1, x1);
  const double value = (1.0 - ay) * ((1.0 - ax) * v00 + ax * v01) +
                       ay * ((1.0 - ax) * v10 + ax * v11);
  out = static_cast<std::uint8_t>(std::clamp(std::lround(value), 0L, 255L));
  return true;
}

}  // namespace

VoxelPatchMap::VoxelPatchMap(const Options& options) : options_(options) {
  if (!(options_.voxel_size > 0.0) || options_.patch_half_size < 1 ||
      options_.search_radius < 0 || options_.min_peak_separation <= 0.0 ||
      options_.min_distance_px < 0.0 || options_.min_texture_std < 0.0 ||
      options_.max_entries < 1) {
    throw std::invalid_argument("invalid voxel patch map options");
  }
  if (!(options_.min_depth > 0.0) || options_.max_depth <= options_.min_depth) {
    throw std::invalid_argument("invalid voxel patch map depth range");
  }
  if (options_.enable_spatial_cull && !(options_.spatial_cell_size > 0.0)) {
    throw std::invalid_argument("invalid voxel patch map spatial cull options");
  }
}

void VoxelPatchMap::reset() {
  entries_.clear();
  key_by_id_.clear();
  coarse_cells_.clear();
  next_id_ = 1;
}

VoxelPatchMap::VoxelKey VoxelPatchMap::voxelKey(
    const Eigen::Vector3d& p_world) const {
  VoxelKey key;
  key.x = static_cast<std::int32_t>(
      std::floor(p_world.x() / options_.voxel_size));
  key.y = static_cast<std::int32_t>(
      std::floor(p_world.y() / options_.voxel_size));
  key.z = static_cast<std::int32_t>(
      std::floor(p_world.z() / options_.voxel_size));
  return key;
}

VoxelPatchMap::VoxelKey VoxelPatchMap::coarseKey(
    const Eigen::Vector3d& p_world) const {
  VoxelKey key;
  const double cell = options_.spatial_cell_size;
  key.x = static_cast<std::int32_t>(std::floor(p_world.x() / cell));
  key.y = static_cast<std::int32_t>(std::floor(p_world.y() / cell));
  key.z = static_cast<std::int32_t>(std::floor(p_world.z() / cell));
  return key;
}

void VoxelPatchMap::collectEntries(const Eigen::Matrix4d& T_wc, double fx,
                                   double fy, double cx, double cy,
                                   int image_width, int image_height,
                                   std::vector<const Entry*>& out) const {
  if (coarse_cells_.empty() || image_width < 1 || image_height < 1) return;
  const Eigen::Matrix3d R_wc = T_wc.block<3, 3>(0, 0);
  const Eigen::Vector3d t_wc = T_wc.block<3, 1>(0, 3);
  const double z_near = std::max(options_.min_depth, 0.1);
  const double z_far = options_.max_depth;
  const double us[2] = {0.0, static_cast<double>(image_width - 1)};
  const double vs[2] = {0.0, static_cast<double>(image_height - 1)};
  Eigen::Vector3d mn = Eigen::Vector3d::Constant(1e18);
  Eigen::Vector3d mx = Eigen::Vector3d::Constant(-1e18);
  for (const double z : {z_near, z_far}) {
    for (const double v : vs) {
      for (const double u : us) {
        const Eigen::Vector3d p_c(z * (u - cx) / fx,
                                  z * (v - cy) / fy, z);
        const Eigen::Vector3d p_w = R_wc * p_c + t_wc;
        mn = mn.cwiseMin(p_w);
        mx = mx.cwiseMax(p_w);
      }
    }
  }
  if (!mn.allFinite() || !mx.allFinite()) return;
  const double cell = options_.spatial_cell_size;
  const int x0 = static_cast<int>(std::floor(mn.x() / cell));
  const int y0 = static_cast<int>(std::floor(mn.y() / cell));
  const int z0 = static_cast<int>(std::floor(mn.z() / cell));
  const int x1 = static_cast<int>(std::floor(mx.x() / cell));
  const int y1 = static_cast<int>(std::floor(mx.y() / cell));
  const int z1 = static_cast<int>(std::floor(mx.z() / cell));
  const long long nx = static_cast<long long>(x1) - x0 + 1;
  const long long ny = static_cast<long long>(y1) - y0 + 1;
  const long long nz = static_cast<long long>(z1) - z0 + 1;
  if (nx <= 0 || ny <= 0 || nz <= 0 || nx * ny * nz > 20000) {
    // 视野范围异常大时退回全量，保证不漏检。
    out.reserve(entries_.size());
    for (const auto& item : entries_) out.push_back(&item.second);
    return;
  }
  for (int x = x0; x <= x1; ++x) {
    for (int y = y0; y <= y1; ++y) {
      for (int z = z0; z <= z1; ++z) {
        const VoxelKey key{x, y, z};
        const auto it = coarse_cells_.find(key);
        if (it == coarse_cells_.end()) continue;
        for (const Entry* entry : it->second) out.push_back(entry);
      }
    }
  }
}

VoxelPatchMap::InsertStatus VoxelPatchMap::insert(
    int feature_id, const Eigen::Vector3d& p_world, const cv::Mat& gray,
    float u, float v, double stamp, const Eigen::Vector3d* normal_world,
    const Eigen::Matrix4d* T_wc_ref, double fx, double fy, double cx,
    double cy) {
  if (gray.empty() || gray.type() != CV_8UC1 ||
      !p_world.allFinite() || !std::isfinite(u) || !std::isfinite(v) ||
      !std::isfinite(stamp)) {
    return InsertStatus::kRejectedInvalid;
  }
  if (entries_.size() >= static_cast<std::size_t>(options_.max_entries)) {
    return InsertStatus::kRejectedCapacity;
  }
  const int half = options_.patch_half_size;
  const int side = 2 * half + 1;
  const int iu = static_cast<int>(std::lround(u));
  const int iv = static_cast<int>(std::lround(v));
  if (iu - half < 0 || iv - half < 0 || iu + half >= gray.cols ||
      iv + half >= gray.rows) {
    return InsertStatus::kRejectedInvalid;
  }

  const cv::Rect rect(iu - half, iv - half, side, side);
  const cv::Mat patch = gray(rect).clone();
  cv::Scalar mean;
  cv::Scalar stddev;
  cv::meanStdDev(patch, mean, stddev);
  const double texture_std = stddev[0];
  if (!std::isfinite(texture_std) ||
      texture_std < options_.min_texture_std) {
    return InsertStatus::kRejectedTexture;
  }
  int saturated = 0;
  for (int y = 0; y < patch.rows; ++y) {
    const std::uint8_t* row = patch.ptr<std::uint8_t>(y);
    for (int x = 0; x < patch.cols; ++x) {
      if (row[x] >= 250) ++saturated;
    }
  }
  const double saturated_ratio =
      static_cast<double>(saturated) / static_cast<double>(side * side);
  if (saturated_ratio > options_.max_saturated_ratio) {
    return InsertStatus::kRejectedTexture;
  }

  const VoxelKey key = voxelKey(p_world);
  const int canonical_half = options_.canonical_patch_half_size;
  const double canonical_spacing = options_.canonical_spacing_m;
  const bool canonical_usable =
      options_.canonical_patch_enable && canonical_half >= 1 &&
      canonical_spacing > 0.0 && fx > 0.0 && fy > 0.0;
  // 按平面基底把当前观测采样成正面 canonical 模板；只更新模板，不改 p_world。
  auto build_canonical_patch = [&](Entry& target,
                                   const Eigen::Vector3d& candidate_normal,
                                   const Eigen::Matrix4d& T_wc_ref_in,
                                   bool allow_update) -> bool {
    if (!canonical_usable) return false;
    Eigen::Vector3d n_w = target.has_normal ? target.normal_world
                                            : candidate_normal;
    if (!n_w.allFinite() || n_w.norm() < 1e-9) return false;
    n_w.normalize();
    Eigen::Vector3d u_w = target.canonical_u;
    Eigen::Vector3d v_w = target.canonical_v;
    if (!target.has_canonical && !makePlaneBasis(n_w, u_w, v_w)) {
      return false;
    }
    const Eigen::Vector3d camera_center = T_wc_ref_in.block<3, 1>(0, 3);
    const Eigen::Vector3d ray = target.p_world - camera_center;
    if (!ray.allFinite() || ray.norm() < 1e-6) return false;
    const double cos_view = std::fabs(n_w.normalized().dot(ray.normalized()));
    if (cos_view < options_.canonical_update_min_cos) return false;
    if (target.has_canonical) {
      if (!allow_update) return false;
      if (target.canonical_updates >= options_.canonical_update_max_count) {
        return false;
      }
      if (cos_view <=
          static_cast<double>(target.canonical_ref_cos) +
              options_.canonical_update_cos_margin) {
        return false;
      }
    }
    const Eigen::Matrix4d T_cw_ref = T_wc_ref_in.inverse();
    if (!T_cw_ref.allFinite()) return false;
    const Eigen::Matrix3d R_cw_ref = T_cw_ref.block<3, 3>(0, 0);
    const Eigen::Vector3d t_cw_ref = T_cw_ref.block<3, 1>(0, 3);
    const int side = 2 * canonical_half + 1;
    cv::Mat canonical(side, side, CV_8UC1);
    const double spacing = canonical_spacing;
    for (int y = 0; y < side; ++y) {
      std::uint8_t* dst = canonical.ptr<std::uint8_t>(y);
      const double b = static_cast<double>(y - canonical_half) * spacing;
      for (int x = 0; x < side; ++x) {
        const double a = static_cast<double>(x - canonical_half) * spacing;
        const Eigen::Vector3d X =
            target.p_world + a * u_w + b * v_w;
        const Eigen::Vector3d p_c = R_cw_ref * X + t_cw_ref;
        if (!(p_c.z() > 1e-3) || !p_c.allFinite()) return false;
        const double pu = fx * p_c.x() / p_c.z() + cx;
        const double pv = fy * p_c.y() / p_c.z() + cy;
        std::uint8_t value = 0;
        if (!bilinearSample(gray, pu, pv, value)) return false;
        dst[x] = value;
      }
    }
    cv::Scalar mean;
    cv::Scalar stddev;
    cv::meanStdDev(canonical, mean, stddev);
    if (!std::isfinite(stddev[0]) ||
        stddev[0] < options_.min_texture_std) {
      return false;
    }
    int saturated = 0;
    for (int y = 0; y < side; ++y) {
      const std::uint8_t* row = canonical.ptr<std::uint8_t>(y);
      for (int x = 0; x < side; ++x) {
        if (row[x] >= 250) ++saturated;
      }
    }
    if (static_cast<double>(saturated) /
            static_cast<double>(side * side) >
        options_.max_saturated_ratio) {
      return false;
    }
    if (options_.multi_ref_enable && options_.multi_ref_max >= 2 &&
        target.has_canonical && !target.has_alt_canonical) {
      target.alt_canonical_patch = target.canonical_patch.clone();
      target.alt_canonical_ref_cos = target.canonical_ref_cos;
      target.has_alt_canonical = true;
    }
    target.has_canonical = true;
    target.canonical_patch = std::move(canonical);
    target.has_normal = true;
    target.normal_world = n_w.normalized();
    target.canonical_u = u_w;
    target.canonical_v = v_w;
    target.canonical_spacing_m = static_cast<float>(spacing);
    target.canonical_ref_cos = static_cast<float>(cos_view);
    ++target.canonical_updates;
    return true;
  };

  const auto occupied = entries_.find(key);
  if (occupied != entries_.end()) {
    if (options_.canonical_patch_enable && T_wc_ref != nullptr &&
        T_wc_ref->allFinite()) {
      const double anchor_dist = (p_world - occupied->second.p_world).norm();
      if (anchor_dist <= options_.canonical_update_max_anchor_dist &&
          normal_world != nullptr) {
        if (build_canonical_patch(occupied->second, *normal_world,
                                  *T_wc_ref, true)) {
          return InsertStatus::kUpdatedCanonical;
        }
      }
    }
    return InsertStatus::kRejectedVoxelOccupied;
  }

  Entry entry;
  entry.id = next_id_++;
  entry.p_world = p_world;
  entry.patch = patch;
  entry.texture_std = static_cast<float>(texture_std);
  entry.created_stamp = stamp;
  entry.observations = 1;
  entry.source_feature_id = feature_id;
  entry.ref_px_u = static_cast<float>(iu);
  entry.ref_px_v = static_cast<float>(iv);
  if (normal_world != nullptr && normal_world->allFinite() &&
      normal_world->norm() > 1e-9) {
    entry.has_normal = true;
    entry.normal_world = normal_world->normalized();
  }
  if (T_wc_ref != nullptr && T_wc_ref->allFinite()) {
    entry.has_ref_pose = true;
    entry.T_wc_ref = *T_wc_ref;
  }
  if (options_.canonical_patch_enable && normal_world != nullptr &&
      T_wc_ref != nullptr && T_wc_ref->allFinite()) {
    build_canonical_patch(entry, *normal_world, *T_wc_ref, false);
  }
  const int id = entry.id;
  const auto inserted = entries_.emplace(key, std::move(entry));
  key_by_id_[id] = key;
  if (inserted.second) {
    coarse_cells_[coarseKey(inserted.first->second.p_world)].push_back(
        &inserted.first->second);
  }
  return InsertStatus::kInserted;
}

void VoxelPatchMap::noteMatches(
    const std::vector<VoxelPatchMatch>& matches, double stamp) {
  if (!std::isfinite(stamp)) return;
  for (const auto& m : matches) {
    const auto kit = key_by_id_.find(m.id);
    if (kit == key_by_id_.end()) continue;
    const auto eit = entries_.find(kit->second);
    if (eit == entries_.end()) continue;
    ++eit->second.observations;
    eit->second.last_matched_stamp = stamp;
  }
}

std::vector<VoxelPatchMatch> VoxelPatchMap::match(
    const cv::Mat& gray, const Eigen::Matrix4d& T_wc,
    double fx, double fy, double cx, double cy, MatchStats* stats,
    double stamp) {
  const auto t_start = std::chrono::steady_clock::now();
  if (stats != nullptr) *stats = MatchStats{};
  std::vector<VoxelPatchMatch> matched;
  if (stats != nullptr) {
    stats->map_entries = static_cast<int>(entries_.size());
  }
  if (gray.empty() || gray.type() != CV_8UC1 || !T_wc.allFinite() ||
      !(fx > 0.0) || !(fy > 0.0) || entries_.empty()) {
    if (stats != nullptr) {
      stats->match_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    }
    return matched;
  }

  std::vector<const Entry*> scan_entries;
  scan_entries.reserve(entries_.size());
  if (options_.enable_spatial_cull && options_.spatial_cell_size > 0.0) {
    collectEntries(T_wc, fx, fy, cx, cy, gray.cols, gray.rows, scan_entries);
  } else {
    for (const auto& item : entries_) scan_entries.push_back(&item.second);
  }
  if (stats != nullptr) {
    stats->scanned_entries = static_cast<int>(scan_entries.size());
  }

  const int half = options_.patch_half_size;
  const int side = 2 * half + 1;
  const int base_search = options_.search_radius;
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  const Eigen::Matrix3d R_cw = T_cw.block<3, 3>(0, 0);
  const Eigen::Vector3d t_cw = T_cw.block<3, 1>(0, 3);

  // FL2 法向先验：用参考观测时的平面法向与参考相机位姿，计算参考像素到
  // 当前视角的平面单应局部仿射，把参考 patch 重采样成当前视角形状的模板。
  // 任意不可用（无位姿/无法向/几何退化/形变异常）都返回 false 回退原模板。
  auto build_warped_patch = [&](const Entry& entry, cv::Mat& out) -> bool {
    if (!entry.has_normal || !entry.has_ref_pose) return false;
    const Eigen::Matrix3d R_wc_ref = entry.T_wc_ref.block<3, 3>(0, 0);
    const Eigen::Vector3d c_ref = entry.T_wc_ref.block<3, 1>(0, 3);
    const Eigen::Vector3d n_w = entry.normal_world;
    const double plane_d = n_w.dot(entry.p_world - c_ref);
    if (!std::isfinite(plane_d) || std::fabs(plane_d) < 1e-6) return false;
    auto project_to_cur = [&](double u, double v, Eigen::Vector2d& out_px) {
      const Eigen::Vector3d d_ref = R_wc_ref.transpose() *
          Eigen::Vector3d((u - cx) / fx, (v - cy) / fy, 1.0);
      const double denom = n_w.dot(d_ref);
      if (!std::isfinite(denom) || std::fabs(denom) < 1e-6) return false;
      const double t = plane_d / denom;
      if (!(t > 0.0) || !std::isfinite(t)) return false;
      const Eigen::Vector3d X = c_ref + t * d_ref;
      const Eigen::Vector3d p_cur = R_cw * X + t_cw;
      if (!(p_cur.z() > 1e-3) || !p_cur.allFinite()) return false;
      out_px = Eigen::Vector2d(fx * p_cur.x() / p_cur.z() + cx,
                               fy * p_cur.y() / p_cur.z() + cy);
      return true;
    };
    const double u0 = entry.ref_px_u;
    const double v0 = entry.ref_px_v;
    Eigen::Vector2d unused, px_um, px_up, px_vm, px_vp;
    if (!project_to_cur(u0, v0, unused) ||
        !project_to_cur(u0 - 0.5, v0, px_um) ||
        !project_to_cur(u0 + 0.5, v0, px_up) ||
        !project_to_cur(u0, v0 - 0.5, px_vm) ||
        !project_to_cur(u0, v0 + 0.5, px_vp)) {
      return false;
    }
    Eigen::Matrix2d A;
    A.col(0) = px_up - px_um;
    A.col(1) = px_vp - px_vm;
    if (!A.allFinite()) return false;
    const double det = A.determinant();
    if (!(std::fabs(det) > 0.1 && std::fabs(det) < 10.0)) return false;
    if (options_.normal_warp_min_change > 0.0) {
      const double warp_mag =
          std::max({std::fabs(A(0, 0) - 1.0), std::fabs(A(0, 1)),
                    std::fabs(A(1, 0)), std::fabs(A(1, 1) - 1.0)});
      if (warp_mag < options_.normal_warp_min_change) return false;
    }
    const Eigen::Matrix2d inv_a = A.inverse();
    if (!inv_a.allFinite()) return false;
    const cv::Mat& ref = entry.patch;
    out.create(side, side, CV_8UC1);
    const double max_q = static_cast<double>(side - 1);
    for (int y = 0; y < side; ++y) {
      std::uint8_t* dst = out.ptr<std::uint8_t>(y);
      for (int x = 0; x < side; ++x) {
        const Eigen::Vector2d e(static_cast<double>(x - half),
                                static_cast<double>(y - half));
        const Eigen::Vector2d q = Eigen::Vector2d(half, half) + inv_a * e;
        const double qx = std::clamp(q.x(), 0.0, max_q);
        const double qy = std::clamp(q.y(), 0.0, max_q);
        const int x0 = static_cast<int>(std::floor(qx));
        const int y0 = static_cast<int>(std::floor(qy));
        const int x1 = std::min(x0 + 1, side - 1);
        const int y1 = std::min(y0 + 1, side - 1);
        const double ax = qx - x0;
        const double ay = qy - y0;
        const double v00 = ref.at<std::uint8_t>(y0, x0);
        const double v01 = ref.at<std::uint8_t>(y0, x1);
        const double v10 = ref.at<std::uint8_t>(y1, x0);
        const double v11 = ref.at<std::uint8_t>(y1, x1);
        const double value = (1.0 - ay) * ((1.0 - ax) * v00 + ax * v01) +
                             ay * ((1.0 - ax) * v10 + ax * v11);
        dst[x] = static_cast<std::uint8_t>(std::clamp(std::lround(value), 0L, 255L));
      }
    }
    return true;
  };

  // canonical 模板 -> 当前视角像素网格：逐像素从当前视线与墙面平面求交，
  // 再映射回 canonical 网格双线性采样，等价于完整平面单应 warp（非局部仿射）。
  auto build_canonical_view_patch = [&](const Entry& entry, const cv::Mat& tmpl,
                                        float spacing_m, double u_pred,
                                        double v_pred, cv::Mat& out) -> bool {
    if (!entry.has_normal || tmpl.empty()) {
      return false;
    }
    const int c_half = options_.canonical_patch_half_size;
    const int c_side = 2 * c_half + 1;
    if (tmpl.cols != c_side || tmpl.rows != c_side || !(spacing_m > 0.0F)) {
      return false;
    }
    const Eigen::Matrix3d R_wc = T_wc.block<3, 3>(0, 0);
    const Eigen::Vector3d c_w = T_wc.block<3, 1>(0, 3);
    const Eigen::Vector3d n_w = entry.normal_world.normalized();
    const double plane_denom = n_w.dot(entry.p_world - c_w);
    if (!std::isfinite(plane_denom)) return false;
    const double spacing = spacing_m;
    out.create(side, side, CV_8UC1);
    for (int y = 0; y < side; ++y) {
      std::uint8_t* dst = out.ptr<std::uint8_t>(y);
      const double v_cur = v_pred + static_cast<double>(y - half);
      for (int x = 0; x < side; ++x) {
        const double u_cur = u_pred + static_cast<double>(x - half);
        const Eigen::Vector3d d_c((u_cur - cx) / fx,
                                  (v_cur - cy) / fy, 1.0);
        const Eigen::Vector3d d_w = R_wc * d_c;
        const double denom = n_w.dot(d_w);
        if (!std::isfinite(denom) || std::fabs(denom) < 1e-9) return false;
        const double t = plane_denom / denom;
        if (!(t > 0.0) || !std::isfinite(t)) return false;
        const Eigen::Vector3d X = c_w + t * d_w;
        const Eigen::Vector3d rel = X - entry.p_world;
        const double a = rel.dot(entry.canonical_u) / spacing;
        const double b = rel.dot(entry.canonical_v) / spacing;
        const double qx = static_cast<double>(c_half) + a;
        const double qy = static_cast<double>(c_half) + b;
        std::uint8_t value = 0;
        if (!bilinearSample(tmpl, qx, qy, value)) {
          return false;
        }
        dst[x] = value;
      }
    }
    return true;
  };

  struct Candidate {
    VoxelPatchMatch match;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(entries_.size());
  int projected = 0;
  int attempted = 0;
  int rejected_ncc = 0;
  int rejected_margin = 0;
  int rejected_out_of_image = 0;
  int rejected_residual = 0;
  int rejected_normal_gate = 0;
  int rejected_canonical_angle = 0;
  int warped_entries = 0;
  int long_term_attempted = 0;
  int long_term_matched = 0;
  const bool age_valid =
      stamp > 0.0 && options_.long_term_age_sec >= 0.0;
  auto is_long_term = [&](const Entry& entry) {
    return age_valid &&
           (stamp - entry.created_stamp) >= options_.long_term_age_sec;
  };

  struct ProjectedEntry {
    const Entry* entry;
    Eigen::Vector3d p_c;
    double u_pred;
    double v_pred;
    int px;
    int py;
    bool long_term;
  };
  std::vector<ProjectedEntry> projected_entries;
  projected_entries.reserve(scan_entries.size());
  for (const Entry* entry_ptr : scan_entries) {
    const Entry& entry = *entry_ptr;
    const bool long_term = is_long_term(entry);
    if (options_.long_term_only && age_valid && !long_term) {
      continue;
    }
    const Eigen::Vector3d p_c = R_cw * entry.p_world + t_cw;
    if (p_c.z() < options_.min_depth || p_c.z() > options_.max_depth) {
      continue;
    }
    // FL2 法向门控：视线近乎与表面切向时，深度关联与 patch 匹配均不可靠。
    double cos_view = -1.0;
    if (entry.has_normal) {
      const Eigen::Vector3d n_c = R_cw * entry.normal_world;
      cos_view = std::fabs(n_c.normalized().dot(p_c.normalized()));
      if (options_.normal_gate_cos > 0.0 &&
          cos_view < options_.normal_gate_cos) {
        ++rejected_normal_gate;
        continue;
      }
      if (options_.canonical_patch_enable && entry.has_canonical &&
          cos_view < options_.canonical_match_min_cos) {
        ++rejected_canonical_angle;
        continue;
      }
    }
    // 轻量遮挡检查：沿当前相机到条目的射线采样，若中途体素已有更近条目则跳过。
    if (options_.ref_occlusion_enable) {
      const Eigen::Vector3d cam = T_wc.block<3, 1>(0, 3);
      const Eigen::Vector3d ray = entry.p_world - cam;
      const double dist = ray.norm();
      if (dist > 1e-6) {
        const Eigen::Vector3d dir = ray / dist;
        const int steps = std::clamp(
            static_cast<int>(dist / std::max(0.05, options_.voxel_size)), 3, 60);
        bool occluded = false;
        for (int s = 1; s < steps; ++s) {
          const double frac = static_cast<double>(s) / steps;
          const Eigen::Vector3d X = cam + frac * ray;
          const auto oit = entries_.find(voxelKey(X));
          if (oit == entries_.end() || &oit->second == entry_ptr) continue;
          if (frac > options_.ref_occlusion_max_depth_ratio) break;
          const Eigen::Vector3d rel = oit->second.p_world - cam;
          const double perp =
              (rel - rel.dot(dir) * dir).norm();
          if (perp <= options_.ref_occlusion_radius_m) {
            occluded = true;
            break;
          }
        }
        if (occluded) continue;
      }
    }
    ++projected;
    const double inv_z = 1.0 / p_c.z();
    const double u_pred = fx * p_c.x() * inv_z + cx;
    const double v_pred = fy * p_c.y() * inv_z + cy;
    if (u_pred < static_cast<double>(half + 1) ||
        v_pred < static_cast<double>(half + 1) ||
        u_pred > static_cast<double>(gray.cols - half - 2) ||
        v_pred > static_cast<double>(gray.rows - half - 2)) {
      ++rejected_out_of_image;
      continue;
    }
    projected_entries.push_back(ProjectedEntry{
        entry_ptr, p_c, u_pred, v_pred,
        static_cast<int>(std::lround(u_pred)),
        static_cast<int>(std::lround(v_pred)), long_term});
  }

  int rejected_pre_dedup = 0;
  if (options_.pre_dedup_px > 0.0 && projected_entries.size() > 1) {
    std::sort(projected_entries.begin(), projected_entries.end(),
              [](const ProjectedEntry& a, const ProjectedEntry& b) {
                if (a.entry->texture_std != b.entry->texture_std) {
                  return a.entry->texture_std > b.entry->texture_std;
                }
                return a.entry->id < b.entry->id;
              });
    const double min_d2 = options_.pre_dedup_px * options_.pre_dedup_px;
    std::vector<ProjectedEntry> filtered;
    filtered.reserve(projected_entries.size());
    for (const auto& pe : projected_entries) {
      bool close = false;
      for (const auto& kept : filtered) {
        const double du = pe.u_pred - kept.u_pred;
        const double dv = pe.v_pred - kept.v_pred;
        if (du * du + dv * dv < min_d2) {
          close = true;
          break;
        }
      }
      if (close) {
        ++rejected_pre_dedup;
        continue;
      }
      filtered.push_back(pe);
    }
    projected_entries.swap(filtered);
  }

  for (const auto& pe : projected_entries) {
    const Entry& entry = *pe.entry;
    const Eigen::Vector3d& p_c = pe.p_c;
    const double u_pred = pe.u_pred;
    const double v_pred = pe.v_pred;
    const int px = pe.px;
    const int py = pe.py;
    int search = base_search;
    if (options_.adaptive_search_m > 0.0 && p_c.z() > 1e-6) {
      const int metric_px = static_cast<int>(std::lround(
          options_.adaptive_search_m * fx / p_c.z()));
      const int min_px = std::max(base_search, options_.adaptive_search_min_px);
      const int max_px = std::max(min_px, options_.adaptive_search_max_px);
      search = std::clamp(metric_px, min_px, max_px);
    }
    const double max_residual_px =
        options_.adaptive_search_m > 0.0
            ? std::max(options_.max_residual_px, 1.5 * search)
            : options_.max_residual_px;
    const int cx0 = std::max(half, px - search);
    const int cx1 = std::min(gray.cols - 1 - half, px + search);
    const int cy0 = std::max(half, py - search);
    const int cy1 = std::min(gray.rows - 1 - half, py + search);
    if (cx0 > cx1 || cy0 > cy1) {
      ++rejected_out_of_image;
      continue;
    }
    ++attempted;
    if (pe.long_term) ++long_term_attempted;

    struct TemplateEval {
      int status{1};  // 0 ok, 1 ncc/empty, 2 margin, 3 residual
      double best{-2.0};
      double residual_px{0.0};
      cv::Point2f refined{0.0F, 0.0F};
    };
    // matchTemplate 结果 (x, y) 对应 patch 中心 (cx0+x, cy0+y)。
    const cv::Rect window(cx0 - half, cy0 - half,
                          cx1 - cx0 + 2 * half + 1,
                          cy1 - cy0 + 2 * half + 1);
    auto eval_template = [&](const cv::Mat& tmpl) -> TemplateEval {
      TemplateEval out;
      cv::Mat response;
      cv::matchTemplate(gray(window), tmpl, response, cv::TM_CCOEFF_NORMED);
      if (response.empty()) return out;
      double best = -2.0;
      double second = -2.0;
      cv::Point best_loc;
      cv::Point second_loc;
      bool have_best = false;
      bool have_second = false;
      for (int y = 0; y < response.rows; ++y) {
        const float* row = response.ptr<float>(y);
        for (int x = 0; x < response.cols; ++x) {
          const double value = row[x];
          if (!std::isfinite(value)) continue;
          const cv::Point center(cx0 + x, cy0 + y);
          if (!have_best) {
            best = value;
            best_loc = center;
            have_best = true;
          } else if (value > best) {
            if (cv::norm(center - best_loc) >= options_.min_peak_separation) {
              second = best;
              second_loc = best_loc;
              have_second = true;
            }
            best = value;
            best_loc = center;
          } else if (value > second &&
                     cv::norm(center - best_loc) >=
                         options_.min_peak_separation &&
                     (!have_second ||
                      cv::norm(center - second_loc) >=
                          options_.min_peak_separation)) {
            second = value;
            second_loc = center;
            have_second = true;
          }
        }
      }
      if (!have_best || best < options_.ncc_threshold) {
        out.status = 1;
        return out;
      }
      if (options_.peak_margin > 0.0 && have_second &&
          best - second < options_.peak_margin) {
        out.status = 2;
        return out;
      }

      // 3x3 响应面二次插值，仅细化报告像素，不改参考 patch。
      cv::Point2f refined(static_cast<float>(best_loc.x),
                          static_cast<float>(best_loc.y));
      const int rx = best_loc.x - cx0;
      const int ry = best_loc.y - cy0;
      if (rx > 0 && rx + 1 < response.cols && ry > 0 &&
          ry + 1 < response.rows) {
        const float left = response.at<float>(ry, rx - 1);
        const float right = response.at<float>(ry, rx + 1);
        const float up = response.at<float>(ry - 1, rx);
        const float down = response.at<float>(ry + 1, rx);
        const float center_score = response.at<float>(ry, rx);
        auto offset = [center_score](float before, float after) {
          const float denominator = before - 2.0F * center_score + after;
          if (!std::isfinite(denominator) || denominator >= -1e-5F) {
            return 0.0F;
          }
          return std::clamp(0.5F * (before - after) / denominator, -0.5F,
                            0.5F);
        };
        refined.x += offset(left, right);
        refined.y += offset(up, down);
      }

      const double residual_px =
          std::hypot(static_cast<double>(refined.x) - u_pred,
                     static_cast<double>(refined.y) - v_pred);
      if (residual_px > max_residual_px) {
        out.status = 3;
        return out;
      }
      out.status = 0;
      out.best = best;
      out.residual_px = residual_px;
      out.refined = refined;
      return out;
    };

    const bool prefer_raw =
        options_.canonical_patch_enable && entry.has_canonical &&
        options_.canonical_match_prefer_raw;
    TemplateEval eval;
    if (prefer_raw) {
      eval = eval_template(entry.patch);
      if (eval.status != 0) {
        cv::Mat canonical_view;
        if (build_canonical_view_patch(entry, entry.canonical_patch,
                                       entry.canonical_spacing_m, u_pred,
                                       v_pred, canonical_view)) {
          ++warped_entries;
          TemplateEval canonical_eval = eval_template(canonical_view);
          if (canonical_eval.status == 0) eval = canonical_eval;
        }
      }
    } else if (options_.canonical_patch_enable && entry.has_canonical &&
               options_.canonical_match_pick_best) {
      eval = eval_template(entry.patch);
      cv::Mat canonical_view;
      if (build_canonical_view_patch(entry, entry.canonical_patch,
                                     entry.canonical_spacing_m, u_pred, v_pred,
                                     canonical_view)) {
        ++warped_entries;
        TemplateEval canonical_eval = eval_template(canonical_view);
        if (canonical_eval.status == 0 &&
            (eval.status != 0 || canonical_eval.best > eval.best)) {
          eval = canonical_eval;
        }
      }
    } else {
      cv::Mat warped_patch;
      bool use_warped = false;
      if (options_.canonical_patch_enable && entry.has_canonical) {
        use_warped = build_canonical_view_patch(
            entry, entry.canonical_patch, entry.canonical_spacing_m, u_pred,
            v_pred, warped_patch);
        if (use_warped) {
          ++warped_entries;
        } else if (!options_.canonical_match_fallback_raw) {
          continue;
        }
      }
      if (!use_warped && options_.normal_warp) {
        use_warped = build_warped_patch(entry, warped_patch);
        if (use_warped) ++warped_entries;
      }
      eval = eval_template(use_warped ? warped_patch : entry.patch);
    }
    if (options_.multi_ref_enable && entry.has_alt_canonical) {
      cv::Mat alt_view;
      if (build_canonical_view_patch(entry, entry.alt_canonical_patch,
                                     entry.canonical_spacing_m, u_pred, v_pred,
                                     alt_view)) {
        ++warped_entries;
        TemplateEval alt_eval = eval_template(alt_view);
        if (alt_eval.status == 0 &&
            (eval.status != 0 || alt_eval.best > eval.best)) {
          eval = alt_eval;
        }
      }
    }
    if (eval.status == 1) {
      ++rejected_ncc;
      continue;
    }
    if (eval.status == 2) {
      ++rejected_margin;
      continue;
    }
    if (eval.status == 3) {
      ++rejected_residual;
      continue;
    }

    VoxelPatchMatch m;
    m.id = entry.id;
    m.p_world = entry.p_world;
    m.u = eval.refined.x;
    m.v = eval.refined.y;
    m.predicted_u = static_cast<float>(u_pred);
    m.predicted_v = static_cast<float>(v_pred);
    m.ncc = static_cast<float>(eval.best);
    m.residual_px = static_cast<float>(eval.residual_px);
    m.long_term = pe.long_term;
    candidates.push_back(Candidate{m});
  }

  // 同一像素附近只保留 NCC 最高的一个条目，避免相邻体素重复约束。
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.match.ncc != b.match.ncc) {
                return a.match.ncc > b.match.ncc;
              }
              return a.match.id < b.match.id;
            });
  int rejected_too_close = 0;
  matched.reserve(candidates.size());
  for (const auto& candidate : candidates) {
    bool too_close = false;
    for (const auto& kept : matched) {
      if (std::hypot(static_cast<double>(candidate.match.u) - kept.u,
                     static_cast<double>(candidate.match.v) - kept.v) <
          options_.min_distance_px) {
        too_close = true;
        break;
      }
    }
    if (too_close) {
      ++rejected_too_close;
      continue;
    }
    matched.push_back(candidate.match);
    if (candidate.match.long_term) ++long_term_matched;
  }

  if (stats != nullptr) {
    stats->projected = projected;
    stats->attempted = attempted;
    stats->matched = static_cast<int>(matched.size());
    stats->rejected_ncc = rejected_ncc;
    stats->rejected_margin = rejected_margin;
    stats->rejected_out_of_image = rejected_out_of_image;
    stats->rejected_residual = rejected_residual;
    stats->rejected_too_close = rejected_too_close;
    stats->rejected_pre_dedup = rejected_pre_dedup;
    stats->rejected_normal_gate = rejected_normal_gate;
    stats->rejected_canonical_angle = rejected_canonical_angle;
    stats->warped_entries = warped_entries;
    stats->long_term_attempted = long_term_attempted;
    stats->long_term_matched = long_term_matched;
    if (!matched.empty()) {
      std::vector<double> ncc_values;
      std::vector<double> residual_values;
      ncc_values.reserve(matched.size());
      residual_values.reserve(matched.size());
      double ncc_sum = 0.0;
      double residual_sum = 0.0;
      double residual_max = 0.0;
      for (const auto& m : matched) {
        ncc_values.push_back(m.ncc);
        residual_values.push_back(m.residual_px);
        ncc_sum += m.ncc;
        residual_sum += m.residual_px;
        residual_max = std::max(residual_max, static_cast<double>(m.residual_px));
      }
      std::sort(ncc_values.begin(), ncc_values.end());
      std::sort(residual_values.begin(), residual_values.end());
      stats->ncc_mean = ncc_sum / static_cast<double>(matched.size());
      stats->ncc_p10 = percentile(ncc_values, 0.10);
      stats->ncc_p50 = percentile(ncc_values, 0.50);
      stats->ncc_p90 = percentile(ncc_values, 0.90);
      stats->residual_mean_px =
          residual_sum / static_cast<double>(matched.size());
      stats->residual_p50_px = percentile(residual_values, 0.50);
      stats->residual_p90_px = percentile(residual_values, 0.90);
      stats->residual_max_px = residual_max;
    }
    stats->match_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  }
  return matched;
}

namespace {

Eigen::Matrix3d poseRefineSo3Exp(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

Eigen::Vector3d poseRefineSo3Log(const Eigen::Matrix3d& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

Eigen::Matrix3d poseRefineHat(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

}  // namespace

VoxelPoseRefineResult refinePoseWithVoxelPatches(
    const std::vector<VoxelPatchMatch>& matches,
    const Eigen::Matrix4d& T_wl_base, const Eigen::Matrix4d& T_lc,
    double fx, double fy, double cx, double cy, int width, int height,
    const VoxelPoseRefineOptions& options) {
  VoxelPoseRefineResult result;
  result.matches = static_cast<int>(matches.size());
  result.T_wl_refined = T_wl_base;
  result.delta = Eigen::Matrix4d::Identity();
  if (!T_wl_base.allFinite() || !T_lc.allFinite() ||
      !std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) ||
      !std::isfinite(cy) || fx <= 0.0 || fy <= 0.0 || width <= 0 ||
      height <= 0) {
    result.reason = "INVALID_INPUT";
    return result;
  }
  if (result.matches < std::max(1, options.min_matches)) {
    result.reason = "TOO_FEW_MATCHES";
    return result;
  }

  const Eigen::Matrix3d R_wl_base = T_wl_base.block<3, 3>(0, 0);
  const Eigen::Vector3d p_wl_base = T_wl_base.block<3, 1>(0, 3);
  const Eigen::Matrix3d R_lc = T_lc.block<3, 3>(0, 0);
  const Eigen::Vector3d t_lc = T_lc.block<3, 1>(0, 3);
  Eigen::Matrix3d R_wl = R_wl_base;
  Eigen::Vector3d p_wl = p_wl_base;

  const auto project = [&](const Eigen::Vector3d& p_w, Eigen::Vector2d& uv,
                           Eigen::Matrix<double, 2, 6>& J_pose) -> bool {
    const Eigen::Vector3d p_b = R_wl.transpose() * (p_w - p_wl);
    const Eigen::Vector3d p_c = R_lc.transpose() * (p_b - t_lc);
    if (!p_c.allFinite() || p_c.z() <= options.min_depth) return false;
    const double z = p_c.z();
    const double inv_z = 1.0 / z;
    uv.x() = fx * p_c.x() * inv_z + cx;
    uv.y() = fy * p_c.y() * inv_z + cy;
    if (!uv.allFinite() || uv.x() < 0.0 || uv.y() < 0.0 ||
        uv.x() >= static_cast<double>(width) ||
        uv.y() >= static_cast<double>(height)) {
      return false;
    }
    Eigen::Matrix<double, 2, 3> dpi_dpc = Eigen::Matrix<double, 2, 3>::Zero();
    dpi_dpc << fx * inv_z, 0.0, -fx * p_c.x() * inv_z * inv_z, 0.0,
        fy * inv_z, -fy * p_c.y() * inv_z * inv_z;
    Eigen::Matrix<double, 3, 6> dpc_dbody =
        Eigen::Matrix<double, 3, 6>::Zero();
    dpc_dbody.block<3, 3>(0, 0) = R_lc.transpose() * poseRefineHat(p_b);
    dpc_dbody.block<3, 3>(0, 3) = -R_lc.transpose() * R_wl.transpose();
    J_pose = dpi_dpc * dpc_dbody;
    return J_pose.allFinite();
  };

  const double prior_pos_weight =
      options.prior_pos_sigma_m > 1e-9
          ? 1.0 / (options.prior_pos_sigma_m * options.prior_pos_sigma_m)
          : 0.0;
  const double prior_rot_weight =
      options.prior_rot_sigma_rad > 1e-9
          ? 1.0 / (options.prior_rot_sigma_rad * options.prior_rot_sigma_rad)
          : 0.0;
  int last_inliers = 0;
  for (int iter = 0; iter < std::max(1, options.max_iterations); ++iter) {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    if (prior_pos_weight > 0.0 || prior_rot_weight > 0.0) {
      const Eigen::Vector3d total_rot =
          poseRefineSo3Log(R_wl_base.transpose() * R_wl);
      const Eigen::Vector3d total_pos = p_wl - p_wl_base;
      H.block<3, 3>(0, 0) += prior_rot_weight * Eigen::Matrix3d::Identity();
      H.block<3, 3>(3, 3) += prior_pos_weight * Eigen::Matrix3d::Identity();
      g.head<3>() -= prior_rot_weight * total_rot;
      g.tail<3>() -= prior_pos_weight * total_pos;
    }
    int inliers = 0;
    for (const auto& m : matches) {
      if (!m.p_world.allFinite() || !std::isfinite(m.u) ||
          !std::isfinite(m.v)) {
        continue;
      }
      Eigen::Vector2d uv;
      Eigen::Matrix<double, 2, 6> J_pose;
      if (!project(m.p_world, uv, J_pose)) continue;
      const Eigen::Vector2d residual =
          Eigen::Vector2d(m.u, m.v) - uv;
      const double norm = residual.norm();
      if (!std::isfinite(norm) || norm > 20.0) continue;
      double weight = 1.0;
      const double robust = std::max(1e-3, options.robust_px);
      if (norm > robust) weight = robust / norm;
      if (m.ncc > 0.0F) {
        weight *= std::clamp(static_cast<double>(m.ncc), 0.5, 1.0);
      }
      H += weight * J_pose.transpose() * J_pose;
      g += weight * J_pose.transpose() * residual;
      ++inliers;
    }
    last_inliers = inliers;
    if (inliers < std::max(1, options.min_matches)) {
      result.inliers = inliers;
      result.reason = "TOO_FEW_INLIERS";
      return result;
    }
    const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(H);
    if (ldlt.info() != Eigen::Success) {
      result.inliers = inliers;
      result.reason = "SOLVE_FAILED";
      return result;
    }
    Eigen::Matrix<double, 6, 1> delta = ldlt.solve(g);
    if (!delta.allFinite()) {
      result.inliers = inliers;
      result.reason = "NON_FINITE_STEP";
      return result;
    }
    Eigen::Vector3d step_rot = delta.head<3>();
    Eigen::Vector3d step_pos = delta.tail<3>();
    const double rot_norm = step_rot.norm();
    const double pos_norm = step_pos.norm();
    if (rot_norm > 0.05) step_rot *= 0.05 / rot_norm;
    if (pos_norm > 0.10) step_pos *= 0.10 / pos_norm;
    R_wl = R_wl * poseRefineSo3Exp(step_rot);
    p_wl += step_pos;
    result.iterations = iter + 1;
    if (step_rot.norm() < 1e-7 && step_pos.norm() < 1e-6) break;
  }

  const Eigen::Vector3d total_rot =
      poseRefineSo3Log(R_wl_base.transpose() * R_wl);
  Eigen::Vector3d bounded_rot = total_rot;
  const double max_rot = std::max(0.0, options.max_rot_rad);
  if (bounded_rot.norm() > max_rot && bounded_rot.norm() > 1e-12) {
    bounded_rot *= max_rot / bounded_rot.norm();
  }
  Eigen::Vector3d bounded_pos = p_wl - p_wl_base;
  const double max_pos = std::max(0.0, options.max_pos_m);
  if (bounded_pos.norm() > max_pos && bounded_pos.norm() > 1e-12) {
    bounded_pos *= max_pos / bounded_pos.norm();
  }
  R_wl = R_wl_base * poseRefineSo3Exp(bounded_rot);
  p_wl = p_wl_base + bounded_pos;

  double sum_sq = 0.0;
  int rms_count = 0;
  for (const auto& m : matches) {
    if (!m.p_world.allFinite() || !std::isfinite(m.u) ||
        !std::isfinite(m.v)) {
      continue;
    }
    Eigen::Vector2d uv;
    Eigen::Matrix<double, 2, 6> J_pose;
    if (!project(m.p_world, uv, J_pose)) continue;
    const Eigen::Vector2d residual = Eigen::Vector2d(m.u, m.v) - uv;
    if (!residual.allFinite()) continue;
    sum_sq += residual.squaredNorm();
    ++rms_count;
  }
  const double rms =
      rms_count > 0 ? std::sqrt(sum_sq / static_cast<double>(rms_count))
                    : 1e9;
  result.rms_px = rms;
  result.inliers = last_inliers;
  if (last_inliers < std::max(1, options.min_matches) ||
      rms > options.max_rms_px) {
    result.reason = "POOR_FIT";
    return result;
  }

  Eigen::Matrix4d T_refined = Eigen::Matrix4d::Identity();
  T_refined.block<3, 3>(0, 0) = R_wl;
  T_refined.block<3, 1>(0, 3) = p_wl;
  result.valid = true;
  result.reason = "OK";
  result.T_wl_refined = T_refined;
  result.delta = T_refined * T_wl_base.inverse();
  result.dx_pos_m = (p_wl - p_wl_base).norm();
  result.dx_rot_rad = bounded_rot.norm();
  return result;
}

}  // namespace superlivo_a
