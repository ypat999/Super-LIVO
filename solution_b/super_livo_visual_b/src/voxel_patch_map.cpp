#include "super_livo_visual_b/voxel_patch_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/LU>
#include <opencv2/imgproc.hpp>

namespace superlivo_b {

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

bool sampleGrayBilinear(const cv::Mat& gray, double x, double y, double& intensity,
                        double& gx, double& gy) {
  if (x < 1.0 || y < 1.0 || x > static_cast<double>(gray.cols) - 2.0 ||
      y > static_cast<double>(gray.rows) - 2.0) {
    return false;
  }
  const int ix = static_cast<int>(std::floor(x));
  const int iy = static_cast<int>(std::floor(y));
  const double fx = x - static_cast<double>(ix);
  const double fy = y - static_cast<double>(iy);
  const double v00 = gray.at<std::uint8_t>(iy, ix);
  const double v10 = gray.at<std::uint8_t>(iy, ix + 1);
  const double v01 = gray.at<std::uint8_t>(iy + 1, ix);
  const double v11 = gray.at<std::uint8_t>(iy + 1, ix + 1);
  intensity = (1.0 - fx) * (1.0 - fy) * v00 + fx * (1.0 - fy) * v10 +
              (1.0 - fx) * fy * v01 + fx * fy * v11;
  gx = (1.0 - fy) * (v10 - v00) + fy * (v11 - v01);
  gy = (1.0 - fx) * (v01 - v00) + fx * (v11 - v10);
  return std::isfinite(intensity) && std::isfinite(gx) && std::isfinite(gy);
}

// 在固定参考 patch 与当前灰度 patch 之间做带 gain/bias 光度模型的
// Gauss-Newton 平移精修（Huber 鲁棒核），从 ZNCC 亚像素峰出发继续收敛。
bool refinePatchPhotometric(const cv::Mat& gray, const cv::Mat& tmpl, double init_u,
                            double init_v, int iterations, double max_step_px,
                            double max_shift_px, double& out_u, double& out_v) {
  const int side = tmpl.rows;
  if (side < 3 || tmpl.cols != side || tmpl.type() != CV_8UC1) return false;
  const int half = side / 2;
  const int count = side * side;
  std::vector<double> t_vals(count), off_x(count), off_y(count);
  int k = 0;
  for (int iy = 0; iy < side; ++iy) {
    const std::uint8_t* row = tmpl.ptr<std::uint8_t>(iy);
    for (int ix = 0; ix < side; ++ix, ++k) {
      t_vals[k] = static_cast<double>(row[ix]);
      off_x[k] = static_cast<double>(ix - half);
      off_y[k] = static_cast<double>(iy - half);
    }
  }
  double u = init_u;
  double v = init_v;
  for (int iter = 0; iter < iterations; ++iter) {
    double sum_i = 0.0, sum_t = 0.0, sum_ii = 0.0, sum_it = 0.0;
    for (k = 0; k < count; ++k) {
      double intensity = 0.0, gx = 0.0, gy = 0.0;
      if (!sampleGrayBilinear(gray, u + off_x[k], v + off_y[k], intensity, gx, gy)) {
        return false;
      }
      sum_i += intensity;
      sum_t += t_vals[k];
      sum_ii += intensity * intensity;
      sum_it += intensity * t_vals[k];
    }
    const double inv_n = 1.0 / static_cast<double>(count);
    const double var_i = sum_ii - sum_i * sum_i * inv_n;
    const double cov_it = sum_it - sum_i * sum_t * inv_n;
    double gain = 1.0;
    double bias = 0.0;
    if (var_i > 1e-3) {
      gain = cov_it / var_i;
      bias = (sum_t - gain * sum_i) * inv_n;
      if (!std::isfinite(gain) || gain < 0.25 || gain > 4.0) {
        gain = 1.0;
        bias = (sum_t - sum_i) * inv_n;
      }
    } else {
      bias = (sum_t - sum_i) * inv_n;
    }
    double h00 = 0.0, h01 = 0.0, h11 = 0.0, b0 = 0.0, b1 = 0.0;
    for (k = 0; k < count; ++k) {
      double intensity = 0.0, gx = 0.0, gy = 0.0;
      if (!sampleGrayBilinear(gray, u + off_x[k], v + off_y[k], intensity, gx, gy)) {
        return false;
      }
      gx *= gain;
      gy *= gain;
      const double residual = t_vals[k] - (gain * intensity + bias);
      const double abs_r = std::abs(residual);
      const double weight = abs_r <= 20.0 ? 1.0 : 20.0 / abs_r;
      h00 += weight * gx * gx;
      h01 += weight * gx * gy;
      h11 += weight * gy * gy;
      b0 += weight * gx * residual;
      b1 += weight * gy * residual;
    }
    const double det = h00 * h11 - h01 * h01;
    if (!std::isfinite(det) || det < 1e-4) return false;
    double du = (h11 * b0 - h01 * b1) / det;
    double dv = (-h01 * b0 + h00 * b1) / det;
    if (!std::isfinite(du) || !std::isfinite(dv)) return false;
    const double step = std::hypot(du, dv);
    if (step > max_step_px) {
      const double scale = max_step_px / step;
      du *= scale;
      dv *= scale;
    }
    double next_u = u + du;
    double next_v = v + dv;
    const double shift = std::hypot(next_u - init_u, next_v - init_v);
    if (shift > max_shift_px) {
      const double scale = max_shift_px / std::max(shift, 1e-9);
      next_u = init_u + (next_u - init_u) * scale;
      next_v = init_v + (next_v - init_v) * scale;
    }
    u = next_u;
    v = next_v;
    if (std::hypot(du, dv) < 1e-3) break;
  }
  if (!std::isfinite(u) || !std::isfinite(v)) return false;
  out_u = u;
  out_v = v;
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
    float u, float v, double stamp) {
  if (gray.empty() || gray.depth() != CV_8U ||
      (gray.channels() != 1 && gray.channels() != 3) ||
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
  double texture_std = stddev[0];
  for (int c = 1; c < patch.channels(); ++c) {
    texture_std = std::max(texture_std, stddev[c]);
  }
  if (!std::isfinite(texture_std) ||
      texture_std < options_.min_texture_std) {
    return InsertStatus::kRejectedTexture;
  }
  int saturated = 0;
  const int channels = patch.channels();
  for (int y = 0; y < patch.rows; ++y) {
    const std::uint8_t* row = patch.ptr<std::uint8_t>(y);
    for (int x = 0; x < patch.cols * channels; ++x) {
      if (row[x] >= 250) ++saturated;
    }
  }
  const double saturated_ratio =
      static_cast<double>(saturated) /
      static_cast<double>(side * side * channels);
  if (saturated_ratio > options_.max_saturated_ratio) {
    return InsertStatus::kRejectedTexture;
  }

  const VoxelKey key = voxelKey(p_world);
  const auto existing = entries_.find(key);
  if (existing != entries_.end()) {
    if (!options_.refresh_occupied) {
      return InsertStatus::kRejectedVoxelOccupied;
    }
    Entry& entry = existing->second;
    entry.patch = patch;
    entry.texture_std = static_cast<float>(texture_std);
    entry.created_stamp = stamp;
    entry.observations = 1;
    entry.source_feature_id = feature_id;
    entry.last_matched_stamp = 0.0;
    if (options_.refresh_update_world) {
      const VoxelKey old_coarse = coarseKey(entry.p_world);
      entry.p_world = p_world;
      const VoxelKey new_coarse = coarseKey(p_world);
      if (!(old_coarse == new_coarse)) {
        const auto cell_it = coarse_cells_.find(old_coarse);
        if (cell_it != coarse_cells_.end()) {
          auto& vec = cell_it->second;
          vec.erase(std::remove(vec.begin(), vec.end(), &entry), vec.end());
          if (vec.empty()) coarse_cells_.erase(cell_it);
        }
        coarse_cells_[new_coarse].push_back(&entry);
      }
    }
    return InsertStatus::kInserted;
  }

  Entry entry;
  entry.id = next_id_++;
  entry.p_world = p_world;
  entry.patch = patch;
  entry.texture_std = static_cast<float>(texture_std);
  entry.created_stamp = stamp;
  entry.observations = 1;
  entry.source_feature_id = feature_id;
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
    int search_radius_override, double max_residual_override) {
  const auto t_start = std::chrono::steady_clock::now();
  if (stats != nullptr) *stats = MatchStats{};
  std::vector<VoxelPatchMatch> matched;
  if (stats != nullptr) {
    stats->map_entries = static_cast<int>(entries_.size());
  }
  if (gray.empty() || gray.depth() != CV_8U ||
      (gray.channels() != 1 && gray.channels() != 3) ||
      !T_wc.allFinite() || !(fx > 0.0) || !(fy > 0.0) || entries_.empty()) {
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
  const int search_base = search_radius_override >= 0
                              ? search_radius_override
                              : options_.search_radius;
  const double base_max_residual = max_residual_override >= 0.0
                                       ? max_residual_override
                                       : options_.max_residual_px;
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  const Eigen::Matrix3d R_cw = T_cw.block<3, 3>(0, 0);
  const Eigen::Vector3d t_cw = T_cw.block<3, 1>(0, 3);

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

  struct ProjectedEntry {
    const Entry* entry;
    Eigen::Vector3d p_c;
    double u_pred;
    double v_pred;
    int px;
    int py;
  };
  std::vector<ProjectedEntry> projected_entries;
  projected_entries.reserve(scan_entries.size());
  for (const Entry* entry_ptr : scan_entries) {
    const Entry& entry = *entry_ptr;
    if (entry.patch.channels() != gray.channels()) continue;
    const Eigen::Vector3d p_c = R_cw * entry.p_world + t_cw;
    if (p_c.z() < options_.min_depth || p_c.z() > options_.max_depth) {
      continue;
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
        static_cast<int>(std::lround(v_pred))});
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
    const cv::Mat& tmpl = entry.patch;
    int search = search_base;
    double max_residual_px = base_max_residual;
    if (options_.adaptive_search_m > 0.0) {
      const double metric_px =
          options_.adaptive_search_m * fx / std::max(1e-6, p_c.z());
      const int adaptive = std::clamp(
          static_cast<int>(std::lround(metric_px)),
          options_.adaptive_search_min_px, options_.adaptive_search_max_px);
      search = std::max(search, adaptive);
      max_residual_px = std::max(max_residual_px, 1.5 * static_cast<double>(search));
    }
    const int cx0 = std::max(half, px - search);
    const int cx1 = std::min(gray.cols - 1 - half, px + search);
    const int cy0 = std::max(half, py - search);
    const int cy1 = std::min(gray.rows - 1 - half, py + search);
    if (cx0 > cx1 || cy0 > cy1) {
      ++rejected_out_of_image;
      continue;
    }
    ++attempted;

    // matchTemplate 结果 (x, y) 对应 patch 中心 (cx0+x, cy0+y)。
    const cv::Rect window(cx0 - half, cy0 - half,
                          cx1 - cx0 + tmpl.cols,
                          cy1 - cy0 + tmpl.rows);
    cv::Mat response;
    cv::matchTemplate(gray(window), tmpl, response, cv::TM_CCOEFF_NORMED);
    if (response.empty()) {
      ++rejected_ncc;
      continue;
    }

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
                   cv::norm(center - best_loc) >= options_.min_peak_separation &&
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
      ++rejected_ncc;
      continue;
    }
    if (options_.peak_margin > 0.0 && have_second &&
        best - second < options_.peak_margin) {
      ++rejected_margin;
      continue;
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
        if (!std::isfinite(denominator) || denominator >= -1e-5F) return 0.0F;
        return std::clamp(0.5F * (before - after) / denominator, -0.5F, 0.5F);
      };
      refined.x += offset(left, right);
      refined.y += offset(up, down);
    }

    if (options_.photometric_refine) {
      double refined_u = refined.x;
      double refined_v = refined.y;
      if (refinePatchPhotometric(gray, tmpl, refined.x, refined.y,
                                 options_.photometric_refine_iterations,
                                 options_.photometric_refine_max_step_px,
                                 options_.photometric_refine_max_shift_px,
                                 refined_u, refined_v)) {
        refined.x = static_cast<float>(refined_u);
        refined.y = static_cast<float>(refined_v);
      }
    }

    const double residual_px =
        std::hypot(static_cast<double>(refined.x) - u_pred,
                   static_cast<double>(refined.y) - v_pred);
    if (residual_px > max_residual_px) {
      ++rejected_residual;
      continue;
    }

    VoxelPatchMatch m;
    m.id = entry.id;
    m.p_world = entry.p_world;
    m.u = refined.x;
    m.v = refined.y;
    m.predicted_u = static_cast<float>(u_pred);
    m.predicted_v = static_cast<float>(v_pred);
    m.ncc = static_cast<float>(best);
    m.residual_px = static_cast<float>(residual_px);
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

}  // namespace superlivo_b
