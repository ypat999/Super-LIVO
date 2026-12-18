#include "super_livo_visual_a/frontend/voxel_patch_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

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
}

void VoxelPatchMap::reset() {
  entries_.clear();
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

VoxelPatchMap::InsertStatus VoxelPatchMap::insert(
    int feature_id, const Eigen::Vector3d& p_world, const cv::Mat& gray,
    float u, float v, double stamp) {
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
  if (entries_.find(key) != entries_.end()) {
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
  entries_.emplace(key, std::move(entry));
  return InsertStatus::kInserted;
}

std::vector<VoxelPatchMatch> VoxelPatchMap::match(
    const cv::Mat& gray, const Eigen::Matrix4d& T_wc,
    double fx, double fy, double cx, double cy, MatchStats* stats) const {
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

  const int half = options_.patch_half_size;
  const int side = 2 * half + 1;
  const int search = options_.search_radius;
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

  for (const auto& item : entries_) {
    const Entry& entry = item.second;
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

    const int px = static_cast<int>(std::lround(u_pred));
    const int py = static_cast<int>(std::lround(v_pred));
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
    const cv::Rect window(cx0 - half, cy0 - half, cx1 - cx0 + side,
                          cy1 - cy0 + side);
    cv::Mat response;
    cv::matchTemplate(gray(window), entry.patch, response,
                      cv::TM_CCOEFF_NORMED);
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

    const double residual_px =
        std::hypot(static_cast<double>(refined.x) - u_pred,
                   static_cast<double>(refined.y) - v_pred);
    if (residual_px > options_.max_residual_px) {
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

}  // namespace superlivo_a
