#include "super_livo_visual_a/frontend/voxel_patch_map.hpp"

#include <algorithm>
#include <array>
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
  key_by_id_.clear();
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
    float u, float v, double stamp, const Eigen::Matrix4d* T_wc,
    const Eigen::Vector3d* normal_world) {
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
  entry.u_ref = static_cast<float>(iu);
  entry.v_ref = static_cast<float>(iv);
  if (T_wc != nullptr && T_wc->allFinite()) {
    const Eigen::Matrix4d T_cw = T_wc->inverse();
    const double depth = (T_cw.block<3, 3>(0, 0) * p_world +
                          T_cw.block<3, 1>(0, 3)).z();
    if (std::isfinite(depth) && depth > options_.min_depth) {
      entry.T_wc_ref = *T_wc;
      entry.ref_depth = depth;
      entry.has_ref_pose = true;
    }
  }
  if (normal_world != nullptr && normal_world->allFinite() &&
      normal_world->norm() > 1e-6) {
    entry.normal_world = normal_world->normalized();
    entry.has_normal = true;
  }
  const int id = entry.id;
  entries_.emplace(key, std::move(entry));
  key_by_id_[id] = key;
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
    double fx, double fy, double cx, double cy, MatchStats* stats) {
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

  Eigen::Matrix3d Kmat;
  Kmat << fx, 0.0, cx,
          0.0, fy, cy,
          0.0, 0.0, 1.0;
  const Eigen::Matrix3d K_inv = Kmat.inverse();
  int warped = 0;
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
    cv::Mat tmpl = entry.patch;
    bool warped_this = false;
    if (options_.enable_warp && entry.has_ref_pose &&
        entry.ref_depth > options_.min_depth) {
      const Eigen::Matrix4d T_cw_ref = entry.T_wc_ref.inverse();
      const Eigen::Matrix3d R_cw_ref = T_cw_ref.block<3, 3>(0, 0);
      const Eigen::Vector3d t_cw_ref = T_cw_ref.block<3, 1>(0, 3);
      const Eigen::Vector3d p_ref_c = R_cw_ref * entry.p_world + t_cw_ref;
      bool homo_ok = false;
      if (entry.has_normal && p_ref_c.z() > options_.min_depth) {
        const Eigen::Vector3d n_ref = R_cw_ref * entry.normal_world;
        const double d_ref = n_ref.dot(p_ref_c);
        const Eigen::Vector3d n_cur = R_cw * entry.normal_world;
        const double cos_ref =
            std::abs(n_ref.dot(p_ref_c.normalized()));
        const double cos_cur = std::abs(n_cur.dot(p_c.normalized()));
        if (d_ref > 1e-3 && cos_ref >= options_.min_view_cos &&
            cos_cur >= options_.min_view_cos) {
          const Eigen::Matrix3d R_wc_ref = entry.T_wc_ref.block<3, 3>(0, 0);
          const Eigen::Vector3d t_wc_ref = entry.T_wc_ref.block<3, 1>(0, 3);
          const Eigen::Matrix3d R_rel = R_cw * R_wc_ref;
          const Eigen::Vector3d t_rel = R_cw * t_wc_ref + t_cw;
          const Eigen::Matrix3d H_geom =
              R_rel + (t_rel * n_ref.transpose()) / d_ref;
          const Eigen::Matrix3d H_pix = Kmat * H_geom * K_inv;
          if (H_pix.allFinite()) {
            const double off_ref_x =
                static_cast<double>(std::lround(entry.u_ref)) - half;
            const double off_ref_y =
                static_cast<double>(std::lround(entry.v_ref)) - half;
            const double off_cur_x = static_cast<double>(px - half);
            const double off_cur_y = static_cast<double>(py - half);
            std::array<Eigen::Vector2d, 4> corners;
            bool finite = true;
            for (int c = 0; c < 4; ++c) {
              const double xr = off_ref_x + ((c == 1 || c == 3) ? (side - 1) : 0);
              const double yr = off_ref_y + ((c >= 2) ? (side - 1) : 0);
              const Eigen::Vector3d q = H_pix * Eigen::Vector3d(xr, yr, 1.0);
              if (!q.allFinite() || std::abs(q.z()) < 1e-6) {
                finite = false;
                break;
              }
              corners[c] = Eigen::Vector2d(q.x() / q.z(), q.y() / q.z());
              if (!corners[c].allFinite()) {
                finite = false;
                break;
              }
            }
            if (finite) {
              double twice_area = 0.0;
              for (int c = 0; c < 4; ++c) {
                const auto& a = corners[c];
                const auto& b = corners[(c + 1) % 4];
                twice_area += a.x() * b.y() - b.x() * a.y();
              }
              const double area = 0.5 * std::abs(twice_area);
              const double ref_area = static_cast<double>(side * side);
              const double min_area =
                  ref_area / (options_.max_scale_change * options_.max_scale_change);
              const double max_area =
                  ref_area * options_.max_scale_change * options_.max_scale_change;
              if (area >= min_area && area <= max_area) {
                const Eigen::Matrix3d H_pix_inv = H_pix.inverse();
                Eigen::Matrix3d T_off_cur = Eigen::Matrix3d::Identity();
                T_off_cur(0, 2) = off_cur_x;
                T_off_cur(1, 2) = off_cur_y;
                Eigen::Matrix3d T_neg_ref = Eigen::Matrix3d::Identity();
                T_neg_ref(0, 2) = -off_ref_x;
                T_neg_ref(1, 2) = -off_ref_y;
                const Eigen::Matrix3d M_eig = T_neg_ref * H_pix_inv * T_off_cur;
                if (M_eig.allFinite()) {
                  cv::Mat M(3, 3, CV_64F);
                  for (int r = 0; r < 3; ++r) {
                    for (int cc = 0; cc < 3; ++cc) {
                      M.at<double>(r, cc) = M_eig(r, cc);
                    }
                  }
                  cv::Mat warped_patch;
                  cv::warpPerspective(entry.patch, warped_patch, M,
                                      cv::Size(side, side),
                                      cv::INTER_LINEAR | cv::WARP_INVERSE_MAP,
                                      cv::BORDER_REPLICATE, cv::Scalar());
                  if (!warped_patch.empty()) {
                    tmpl = warped_patch;
                    homo_ok = true;
                    warped_this = true;
                  }
                }
              }
            }
          }
        }
      }
      if (!homo_ok) {
        const double scale = std::clamp(entry.ref_depth / p_c.z(),
                                        1.0 / options_.max_scale_change,
                                        options_.max_scale_change);
        if (std::abs(scale - 1.0) > 0.03) {
          int sw = static_cast<int>(std::lround(side * scale));
          if (sw < 3) sw = 3;
          if ((sw % 2) == 0) ++sw;
          cv::Mat scaled;
          cv::resize(entry.patch, scaled, cv::Size(sw, sw), 0.0, 0.0,
                     cv::INTER_LINEAR);
          if (!scaled.empty()) {
            tmpl = scaled;
            warped_this = true;
          }
        }
      }
    }
    if (warped_this) ++warped;
    const int t_half_x = tmpl.cols / 2;
    const int t_half_y = tmpl.rows / 2;
    const int cx0 = std::max(t_half_x, px - search);
    const int cx1 = std::min(gray.cols - 1 - t_half_x, px + search);
    const int cy0 = std::max(t_half_y, py - search);
    const int cy1 = std::min(gray.rows - 1 - t_half_y, py + search);
    if (cx0 > cx1 || cy0 > cy1) {
      ++rejected_out_of_image;
      continue;
    }
    ++attempted;

    // matchTemplate 结果 (x, y) 对应 patch 中心 (cx0+x, cy0+y)。
    const cv::Rect window(cx0 - t_half_x, cy0 - t_half_y,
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

  // 残差鲁棒剔除：去掉明显偏离本帧残差分布的离群匹配。
  int rejected_consensus = 0;
  if (options_.consensus_mad_factor > 0.0 && candidates.size() >= 6) {
    std::vector<double> residuals;
    residuals.reserve(candidates.size());
    for (const auto& c : candidates) residuals.push_back(c.match.residual_px);
    std::sort(residuals.begin(), residuals.end());
    const double med = percentile(residuals, 0.50);
    std::vector<double> deviations;
    deviations.reserve(residuals.size());
    for (double r : residuals) deviations.push_back(std::abs(r - med));
    std::sort(deviations.begin(), deviations.end());
    const double mad = percentile(deviations, 0.50);
    const double limit =
        med + std::max(options_.consensus_min_px,
                       options_.consensus_mad_factor * mad);
    std::vector<Candidate> filtered;
    filtered.reserve(candidates.size());
    for (auto& c : candidates) {
      if (c.match.residual_px <= limit) {
        filtered.push_back(std::move(c));
      } else {
        ++rejected_consensus;
      }
    }
    candidates.swap(filtered);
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
  int rejected_capped = 0;
  if (options_.max_matches_per_frame > 0 &&
      static_cast<int>(matched.size()) > options_.max_matches_per_frame) {
    rejected_capped =
        static_cast<int>(matched.size()) - options_.max_matches_per_frame;
    matched.resize(static_cast<std::size_t>(options_.max_matches_per_frame));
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
    stats->rejected_consensus = rejected_consensus;
    stats->rejected_capped = rejected_capped;
    stats->warped = warped;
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
