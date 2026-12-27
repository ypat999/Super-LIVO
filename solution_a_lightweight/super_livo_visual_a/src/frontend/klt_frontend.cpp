#include "super_livo_visual_a/frontend/klt_frontend.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <stdexcept>
#include <unordered_set>

namespace superlivo_a {

KltFrontend::KltFrontend(const Options& options) : options_(options) {
  if (options_.backend != "klt" && options_.backend != "dis") {
    throw std::invalid_argument("unknown klt.backend=" + options_.backend);
  }
  if (options_.backend == "dis") {
    int preset = cv::DISOpticalFlow::PRESET_MEDIUM;
    if (options_.dis_preset == "ultrafast") {
      preset = cv::DISOpticalFlow::PRESET_ULTRAFAST;
    } else if (options_.dis_preset == "fast") {
      preset = cv::DISOpticalFlow::PRESET_FAST;
    } else if (options_.dis_preset != "medium") {
      throw std::invalid_argument("unknown klt.dis_preset=" + options_.dis_preset);
    }
    dis_ = cv::DISOpticalFlow::create(preset);
  }
  if (options_.patch_mode != "off" && options_.patch_mode != "reconnect") {
    throw std::invalid_argument("unknown klt.patch_mode=" + options_.patch_mode);
  }
  if (options_.patch_mode == "reconnect") {
    if (options_.patch_half_size < 1 || options_.patch_search_radius < 1 ||
        options_.patch_max_gap_frames < 1 ||
        !std::isfinite(options_.patch_ncc_threshold) ||
        options_.patch_ncc_threshold < -1.0 || options_.patch_ncc_threshold > 1.0 ||
        !std::isfinite(options_.patch_peak_margin) || options_.patch_peak_margin < 0.0) {
      throw std::invalid_argument("invalid klt patch reconnect options");
    }
  }
  if (options_.long_term_fusion && options_.backend != "klt") {
    throw std::invalid_argument("klt long_term_fusion currently requires backend=klt");
  }
  if (options_.long_term_fusion &&
      (options_.long_term_window < 2 ||
       !std::isfinite(options_.long_term_fb_threshold) ||
       options_.long_term_fb_threshold <= 0.0 ||
       !std::isfinite(options_.long_term_agreement_px) ||
       options_.long_term_agreement_px <= 0.0 ||
       !std::isfinite(options_.long_term_weight) ||
       options_.long_term_weight < 0.0 || options_.long_term_weight > 1.0)) {
    throw std::invalid_argument("invalid klt long-term fusion options");
  }
}

cv::Rect KltFrontend::roiRect(const cv::Mat& gray) const {
  if (options_.crop_ratio <= 0.0 || options_.crop_ratio >= 1.0) {
    return cv::Rect(0, 0, gray.cols, gray.rows);
  }
  const int w = std::max(1, static_cast<int>(std::lround(gray.cols * options_.crop_ratio)));
  const int h = std::max(1, static_cast<int>(std::lround(gray.rows * options_.crop_ratio)));
  return cv::Rect((gray.cols - w) / 2, (gray.rows - h) / 2, w, h);
}

std::vector<cv::Point2f> KltFrontend::detect(const cv::Mat& gray, std::size_t budget) const {
  std::vector<cv::Point2f> pts;
  if (budget == 0) {
    return pts;
  }

  // 只在跟踪 ROI 内检测：角点坐标相对 ROI，最后统一加回偏移。
  const cv::Rect roi = roiRect(gray);
  const cv::Mat search = gray(roi);
  const cv::Point2f offset(static_cast<float>(roi.x), static_cast<float>(roi.y));

  if (options_.use_fast) {
    // FAST + 手写距离抑制：按响应降序贪心保留。
    std::vector<cv::KeyPoint> keypoints;
    cv::FAST(search, keypoints, options_.fast_threshold, true);
    std::sort(keypoints.begin(), keypoints.end(),
              [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });

    for (const auto& kp : keypoints) {
      if (pts.size() >= budget) {
        break;
      }
      const cv::Point2f c = kp.pt + offset;
      bool ok = true;
      for (const auto& p : pts) {
        if (cv::norm(p - c) < options_.min_distance) {
          ok = false;
          break;
        }
      }
      if (ok) {
        pts.push_back(c);
      }
    }
  } else {
    // Shi-Tomasi（goodFeaturesToTrack 自带 minDistance 抑制）。
    cv::goodFeaturesToTrack(search, pts, static_cast<int>(budget), options_.quality_level,
                            options_.min_distance);
    for (auto& p : pts) {
      p += offset;
    }
  }
  return pts;
}

std::vector<cv::Point2f> KltFrontend::detectGrid(
    const cv::Mat& gray, std::size_t budget,
    const std::vector<FeatureObs>& tracked) const {
  std::vector<cv::Point2f> pts;
  if (budget == 0) return pts;
  const cv::Rect roi = roiRect(gray);
  const cv::Mat search = gray(roi);
  const cv::Point2f offset(static_cast<float>(roi.x), static_cast<float>(roi.y));
  const int cols = std::max(1, options_.fast_grid_cols);
  const int rows = std::max(1, options_.fast_grid_rows);

  std::vector<cv::KeyPoint> keypoints;
  cv::FAST(search, keypoints, options_.fast_threshold, true);
  std::sort(keypoints.begin(), keypoints.end(),
            [](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });
  std::vector<std::vector<cv::Point2f>> buckets(static_cast<std::size_t>(cols * rows));
  for (const auto& kp : keypoints) {
    const int cx = std::clamp(static_cast<int>(kp.pt.x * cols / std::max(1, search.cols)), 0, cols - 1);
    const int cy = std::clamp(static_cast<int>(kp.pt.y * rows / std::max(1, search.rows)), 0, rows - 1);
    buckets[static_cast<std::size_t>(cy * cols + cx)].push_back(kp.pt + offset);
  }
  std::vector<cv::Point2f> existing;
  existing.reserve(tracked.size());
  for (const auto& obs : tracked) existing.emplace_back(obs.u, obs.v);
  std::vector<std::size_t> cursor(buckets.size(), 0);
  bool progress = true;
  while (pts.size() < budget && progress) {
    progress = false;
    for (std::size_t b = 0; b < buckets.size() && pts.size() < budget; ++b) {
      while (cursor[b] < buckets[b].size()) {
        const cv::Point2f c = buckets[b][cursor[b]++];
        bool ok = true;
        for (const auto& p : existing) {
          if (cv::norm(p - c) < options_.min_distance) { ok = false; break; }
        }
        if (ok) {
          for (const auto& p : pts) {
            if (cv::norm(p - c) < options_.min_distance) { ok = false; break; }
          }
        }
        if (ok) {
          pts.push_back(c);
          progress = true;
          break;
        }
      }
    }
  }
  return pts;
}

bool KltFrontend::matchPatch(const cv::Mat& gray, const PatchTemplate& patch,
                             const cv::Point2f& predicted, const cv::Rect& roi,
                             cv::Point2f* matched, float* score) const {
  if (matched == nullptr || score == nullptr) return false;
  const int half = options_.patch_half_size;
  const int side = 2 * half + 1;
  const int search = options_.patch_search_radius;
  const int px = static_cast<int>(std::lround(predicted.x));
  const int py = static_cast<int>(std::lround(predicted.y));
  const cv::Rect search_box(px - search, py - search, 2 * search + 1,
                            2 * search + 1);
  const cv::Rect image_box(half, half, gray.cols - 2 * half,
                          gray.rows - 2 * half);
  cv::Rect allowed = search_box & image_box & roi;
  if (allowed.width < side || allowed.height < side) return false;

  // matchTemplate's result origin corresponds to the top-left patch corner.
  // Center candidates are therefore (result.x + half, result.y + half).
  const cv::Rect image_window(allowed.x - half, allowed.y - half,
                              allowed.width + side - 1,
                              allowed.height + side - 1);
  if (image_window.x < 0 || image_window.y < 0 ||
      image_window.x + image_window.width > gray.cols ||
      image_window.y + image_window.height > gray.rows) {
    return false;
  }
  cv::Mat response;
  cv::matchTemplate(gray(image_window), patch.values, response,
                    cv::TM_CCOEFF_NORMED);
  if (response.empty()) return false;

  double best = -2.0;
  double second = -2.0;
  cv::Point best_loc;
  cv::Point second_loc;
  bool have_best = false;
  bool have_second = false;
  const double peak_separation = options_.min_distance * 0.5;
  for (int y = 0; y < response.rows; ++y) {
    const float* row = response.ptr<float>(y);
    for (int x = 0; x < response.cols; ++x) {
      const double value = row[x];
      if (!std::isfinite(value)) continue;
      const cv::Point center(x + half + image_window.x,
                             y + half + image_window.y);
      if (!roi.contains(center)) continue;
      if (!have_best) {
        best = value;
        best_loc = center;
        have_best = true;
      } else if (value > best) {
        if (cv::norm(center - best_loc) >= peak_separation) {
          second = best;
          second_loc = best_loc;
          have_second = true;
        }
        best = value;
        best_loc = center;
      } else if (value > second &&
                 cv::norm(center - best_loc) >= peak_separation &&
                 (!have_second ||
                  cv::norm(center - second_loc) >= peak_separation)) {
        second = value;
        second_loc = center;
        have_second = true;
      }
    }
  }
  if (!have_best || best < options_.patch_ncc_threshold) return false;
  if (options_.patch_peak_margin > 0.0 && have_second &&
      best - second < options_.patch_peak_margin) {
    return false;
  }

  // Subpixel refinement only changes the reported observation. It does not
  // modify the fixed reference or claim affine/viewpoint invariance.
  cv::Point2f center(static_cast<float>(best_loc.x), static_cast<float>(best_loc.y));
  const int rx = best_loc.x - half - image_window.x;
  const int ry = best_loc.y - half - image_window.y;
  if (rx > 0 && rx + 1 < response.cols && ry > 0 && ry + 1 < response.rows) {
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
    center.x += offset(left, right);
    center.y += offset(up, down);
  }
  *matched = center;
  *score = static_cast<float>(best);
  return true;
}

TrackResult KltFrontend::process(const cv::Mat& image, double stamp,
                                 const cv::Mat& color) {
  ++frame_index_;
  TrackResult result;

  // ---- 0. 统一成单通道灰度图 ----------------------------------------------
  cv::Mat gray;
  if (options_.joint_b_channel && color.type() == CV_8UC3) {
    // 参考 B 的 klt_patch_channel=b：检测、patch 模板与 patch map 都用 B 通道。
    cv::extractChannel(color, gray, 0);
  } else if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = image;
  }
  if (gray.type() != CV_8UC1) {
    cv::Mat converted;
    gray.convertTo(converted, CV_8UC1);
    gray = converted;
  }
  result.gray = gray;

  // 跟踪 ROI：跟踪点漂出中心窗口即丢弃，保证只用中心区域做视觉更新。
  const cv::Rect roi = roiRect(gray);

  const int max_level = std::max(0, options_.pyramid_levels - 1);
  const cv::Size win(options_.lk_window, options_.lk_window);
  // RGB 联合 KLT：仅相邻帧 PyrLK 使用彩色图，检测/模板仍用灰度。
  const bool use_joint_rgb = options_.joint_rgb_klt &&
                             !prev_color_.empty() &&
                             prev_color_.type() == CV_8UC3 &&
                             color.type() == CV_8UC3 &&
                             prev_color_.size() == gray.size() &&
                             color.size() == gray.size();
  const cv::Mat& lk_prev = use_joint_rgb ? prev_color_ : prev_gray_;
  const cv::Mat& lk_curr = use_joint_rgb ? color : gray;
  const cv::Size lk_win = use_joint_rgb
                              ? cv::Size(std::max(1, options_.joint_lk_window),
                                         std::max(1, options_.joint_lk_window))
                              : win;
  const int lk_max_level = use_joint_rgb
                               ? std::max(0, options_.joint_lk_max_level)
                               : max_level;

  std::vector<FeatureObs> tracked;
  tracked.reserve(static_cast<std::size_t>(options_.max_features));
  const bool reconnect = options_.patch_mode == "reconnect";
  std::vector<cv::Point2f> accepted_displacements;
  std::vector<int> reconnect_ids;

  // ---- 1. 相邻帧运动传播 + 可选前后向一致性检查 ---------------------------
  if (!prev_gray_.empty() && !prev_obs_.empty()) {
    std::vector<cv::Point2f> prev_pts;
    prev_pts.reserve(prev_obs_.size());
    for (const auto& obs : prev_obs_) {
      prev_pts.emplace_back(obs.u, obs.v);
    }

    std::vector<cv::Point2f> next_pts;
    std::vector<uchar> status_forward;
    std::vector<uchar> status_backward;
    std::vector<float> err_forward;
    std::vector<cv::Point2f> back_pts;
    cv::Mat dis_forward;
    cv::Mat dis_backward;

    if (options_.backend == "dis") {
      dis_->calc(prev_gray_, gray, dis_forward);
      next_pts.resize(prev_pts.size());
      status_forward.assign(prev_pts.size(), 1);
      auto sample_flow = [](const cv::Mat& flow, const cv::Point2f& p) {
        const float x = std::clamp(p.x, 0.0F, static_cast<float>(flow.cols - 1));
        const float y = std::clamp(p.y, 0.0F, static_cast<float>(flow.rows - 1));
        const int x0 = static_cast<int>(std::floor(x));
        const int y0 = static_cast<int>(std::floor(y));
        const int x1 = std::min(x0 + 1, flow.cols - 1);
        const int y1 = std::min(y0 + 1, flow.rows - 1);
        const float ax = x - x0, ay = y - y0;
        const cv::Vec2f& f00 = flow.at<cv::Vec2f>(y0, x0);
        const cv::Vec2f& f10 = flow.at<cv::Vec2f>(y0, x1);
        const cv::Vec2f& f01 = flow.at<cv::Vec2f>(y1, x0);
        const cv::Vec2f& f11 = flow.at<cv::Vec2f>(y1, x1);
        cv::Vec2f f = (1-ax)*(1-ay)*f00 + ax*(1-ay)*f10 +
                      (1-ax)*ay*f01 + ax*ay*f11;
        return cv::Point2f(f[0], f[1]);
      };
      for (std::size_t i = 0; i < prev_pts.size(); ++i) {
        const cv::Point2f f = sample_flow(dis_forward, prev_pts[i]);
        next_pts[i] = prev_pts[i] + f;
      }
      if (options_.use_backward_check) {
        dis_->calc(gray, prev_gray_, dis_backward);
        back_pts.resize(prev_pts.size());
        status_backward.assign(prev_pts.size(), 1);
        for (std::size_t i = 0; i < prev_pts.size(); ++i) {
          const cv::Point2f f = sample_flow(dis_backward, next_pts[i]);
          back_pts[i] = next_pts[i] + f;
        }
      }
    } else {
      cv::calcOpticalFlowPyrLK(lk_prev, lk_curr, prev_pts, next_pts,
                               status_forward, err_forward, lk_win, lk_max_level);
      if (options_.use_backward_check) {
        std::vector<cv::Point2f> forward_pts = next_pts;
        for (std::size_t i = 0; i < forward_pts.size(); ++i) {
          if (!status_forward[i]) forward_pts[i] = prev_pts[i];
        }
        std::vector<float> err_backward;
        cv::calcOpticalFlowPyrLK(lk_curr, lk_prev, forward_pts, back_pts,
                                 status_backward, err_backward, lk_win, lk_max_level);
      }
    }

    struct LostObservation {
      std::size_t index;
    };
    std::vector<LostObservation> lost;

    for (std::size_t i = 0; i < prev_obs_.size(); ++i) {
      if (!status_forward[i]) {
        ++result.lk_failed;
        lost.push_back({i});
        continue;
      }
      if (options_.max_lk_error > 0.0 && i < err_forward.size() &&
          err_forward[i] > options_.max_lk_error) {
        ++result.lk_failed;
        lost.push_back({i});
        continue;
      }
      if (options_.use_backward_check) {
        if (!status_backward[i]) {
          ++result.backward_failed;
          lost.push_back({i});
          continue;
        }
        const double fb_error = cv::norm(back_pts[i] - prev_pts[i]);
        if (fb_error > options_.fb_error_threshold) {
          ++result.rejected_fb;
          lost.push_back({i});
          continue;
        }
      }
      const cv::Point2f& p = next_pts[i];
      if (p.x < 0.0F || p.y < 0.0F || p.x >= static_cast<float>(gray.cols) ||
          p.y >= static_cast<float>(gray.rows)) {
        ++result.outside_image;
        lost.push_back({i});
        continue;
      }
      if (!roi.contains(cv::Point(static_cast<int>(p.x), static_cast<int>(p.y)))) {
        ++result.outside_roi;
        lost.push_back({i});
        continue;
      }
      if (options_.verify_enable && options_.verify_patch_radius > 0 &&
          !prev_gray_.empty()) {
        const int r = options_.verify_patch_radius;
        const cv::Rect prev_roi(
            static_cast<int>(std::lround(prev_pts[i].x)) - r,
            static_cast<int>(std::lround(prev_pts[i].y)) - r, 2 * r + 1, 2 * r + 1);
        const cv::Rect curr_roi(
            static_cast<int>(std::lround(p.x)) - r,
            static_cast<int>(std::lround(p.y)) - r, 2 * r + 1, 2 * r + 1);
        bool pass = prev_roi.x >= 0 && prev_roi.y >= 0 &&
                    prev_roi.x + prev_roi.width <= prev_gray_.cols &&
                    prev_roi.y + prev_roi.height <= prev_gray_.rows &&
                    curr_roi.x >= 0 && curr_roi.y >= 0 &&
                    curr_roi.x + curr_roi.width <= gray.cols &&
                    curr_roi.y + curr_roi.height <= gray.rows;
        if (pass) {
          // 与 B 的单通道验证一致：相邻帧同位置 patch 的 TM_SQDIFF_NORMED。
          cv::Mat score;
          cv::matchTemplate(prev_gray_(prev_roi), gray(curr_roi), score,
                            cv::TM_SQDIFF_NORMED);
          pass = !score.empty() && std::isfinite(score.at<float>(0, 0)) &&
                 score.at<float>(0, 0) <=
                     static_cast<float>(options_.verify_lssd_threshold);
        }
        if (!pass) {
          ++result.verify_rejected;
          lost.push_back({i});
          continue;
        }
      }

      FeatureObs obs;
      obs.id = prev_obs_[i].id;
      obs.u = p.x;
      obs.v = p.y;
      obs.level = 0;
      obs.stamp = stamp;
      obs.track_age = prev_obs_[i].track_age + 1;
      obs.prev_u = prev_pts[i].x;
      obs.prev_v = prev_pts[i].y;
      obs.has_prev_uv = true;
      tracked.push_back(obs);
      if (reconnect) {
        accepted_displacements.push_back(p - prev_pts[i]);
        auto pit = patches_.find(obs.id);
        if (pit != patches_.end()) {
          pit->second.last_position = p;
          pit->second.velocity = p - prev_pts[i];
          pit->second.has_velocity = true;
          pit->second.last_seen_frame = frame_index_;
        }
      }
    }

    if (reconnect) {
      reconnect_ids.reserve(lost.size() + patches_.size());
      for (const auto& lost_item : lost) {
        reconnect_ids.push_back(prev_obs_[lost_item.index].id);
      }
    }
  }

  if (reconnect) {
    std::vector<int> historical_ids;
    historical_ids.reserve(patches_.size());
    for (const auto& [id, patch] : patches_) {
      if (frame_index_ - patch.last_seen_frame >= 1) {
        historical_ids.push_back(id);
      }
    }
    std::sort(historical_ids.begin(), historical_ids.end());
    reconnect_ids.insert(reconnect_ids.end(), historical_ids.begin(),
                         historical_ids.end());
  }

  if (reconnect && !reconnect_ids.empty()) {
    cv::Point2f median_motion(0.0F, 0.0F);
    if (!accepted_displacements.empty()) {
      std::vector<float> dx;
      std::vector<float> dy;
      dx.reserve(accepted_displacements.size());
      dy.reserve(accepted_displacements.size());
      for (const auto& displacement : accepted_displacements) {
        dx.push_back(displacement.x);
        dy.push_back(displacement.y);
      }
      const std::size_t mid = dx.size() / 2;
      std::nth_element(dx.begin(), dx.begin() + mid, dx.end());
      std::nth_element(dy.begin(), dy.begin() + mid, dy.end());
      median_motion = cv::Point2f(dx[mid], dy[mid]);
    }

    std::unordered_set<int> attempted_ids;
    attempted_ids.reserve(reconnect_ids.size() * 2 + 1);
    for (const int id : reconnect_ids) {
      if (tracked.size() >= static_cast<std::size_t>(options_.max_features)) break;
      if (!attempted_ids.insert(id).second) continue;
      auto pit = patches_.find(id);
      if (pit == patches_.end() || pit->second.values.empty()) continue;
      const int gap = std::max(1, frame_index_ - pit->second.last_seen_frame);
      if (gap > options_.patch_max_gap_frames) continue;
      ++result.patch_reconnect_attempted;
      cv::Point2f prediction = pit->second.has_velocity
                                   ? pit->second.velocity
                                   : median_motion;
      prediction *= static_cast<float>(gap);
      const cv::Point2f predicted = pit->second.last_position + prediction;
      cv::Point2f matched;
      float ncc = -2.0F;
      if (!matchPatch(gray, pit->second, predicted, roi, &matched, &ncc)) {
        ++result.patch_reconnect_rejected;
        continue;
      }
      bool too_close = false;
      for (const auto& obs : tracked) {
        if (cv::norm(cv::Point2f(obs.u, obs.v) - matched) < options_.min_distance) {
          too_close = true;
          break;
        }
      }
      if (too_close) {
        ++result.patch_reconnect_rejected;
        continue;
      }
      FeatureObs obs;
      obs.id = id;
      obs.u = matched.x;
      obs.v = matched.y;
      obs.level = 0;
      obs.stamp = stamp;
      obs.track_age = 1;
      obs.reconnected = true;
      tracked.push_back(obs);
      pit->second.velocity = (matched - pit->second.last_position) /
                             static_cast<float>(gap);
      pit->second.has_velocity = true;
      pit->second.last_position = matched;
      pit->second.last_seen_frame = frame_index_;
      ++result.patch_reconnected;
    }
  }

  // ---- 1.5 长跨距时域一致性与位置融合 -------------------------------------
  if (options_.long_term_fusion && !image_history_.empty() && !tracked.empty()) {
    const int target_frame = frame_index_ - options_.long_term_window;
    auto history_it = std::find_if(image_history_.begin(), image_history_.end(),
                                   [target_frame](const ImageStamp& item) {
                                     return item.frame == target_frame;
                                   });
    if (history_it != image_history_.end()) {
      std::vector<FeatureObs*> candidates;
      std::vector<cv::Point2f> reference_pts;
      std::vector<cv::Point2f> adjacent_pts;
      candidates.reserve(tracked.size());
      reference_pts.reserve(tracked.size());
      adjacent_pts.reserve(tracked.size());
      for (auto& obs : tracked) {
        const auto pit = history_it->positions.find(obs.id);
        if (pit == history_it->positions.end()) continue;
        ++result.long_term_eligible;
        candidates.push_back(&obs);
        reference_pts.push_back(pit->second);
        adjacent_pts.emplace_back(obs.u, obs.v);
      }
      if (!candidates.empty()) {
        std::vector<cv::Point2f> long_pts;
        std::vector<uchar> forward_status;
        std::vector<float> forward_error;
        cv::calcOpticalFlowPyrLK(history_it->gray, gray, reference_pts, long_pts,
                                 forward_status, forward_error, win, max_level);
        std::vector<cv::Point2f> back_pts;
        std::vector<uchar> backward_status;
        std::vector<float> backward_error;
        cv::calcOpticalFlowPyrLK(gray, history_it->gray, long_pts, back_pts,
                                 backward_status, backward_error, win, max_level);
        const double weight = options_.long_term_weight;
        for (std::size_t i = 0; i < candidates.size(); ++i) {
          FeatureObs& obs = *candidates[i];
          const bool valid = forward_status[i] && backward_status[i] &&
              cv::norm(back_pts[i] - reference_pts[i]) <=
                  options_.long_term_fb_threshold &&
              long_pts[i].x >= 0.0F && long_pts[i].y >= 0.0F &&
              long_pts[i].x < static_cast<float>(gray.cols) &&
              long_pts[i].y < static_cast<float>(gray.rows) &&
              roi.contains(cv::Point(static_cast<int>(long_pts[i].x),
                                     static_cast<int>(long_pts[i].y)));
          if (!valid) {
            ++result.long_term_rejected;
            continue;
          }
          ++result.long_term_ok;
          const double disagreement = cv::norm(long_pts[i] - adjacent_pts[i]);
          if (disagreement > options_.long_term_agreement_px) {
            ++result.long_term_rejected;
            continue;
          }
          if (weight > 0.0) {
            const cv::Point2f fused = (1.0F - static_cast<float>(weight)) * adjacent_pts[i] +
                                       static_cast<float>(weight) * long_pts[i];
            obs.u = fused.x;
            obs.v = fused.y;
          }
          ++result.long_term_fused;
        }
      }
    }
  }

  // ---- 2. 补充新检测特征，保持特征数量 -----------------------------------
  std::size_t budget =
      tracked.size() < static_cast<std::size_t>(options_.max_features)
          ? static_cast<std::size_t>(options_.max_features) - tracked.size()
          : 0;
  if (options_.max_new_per_frame > 0 &&
      budget > static_cast<std::size_t>(options_.max_new_per_frame)) {
    budget = static_cast<std::size_t>(options_.max_new_per_frame);
  }
  if (budget > 0) {
    const auto fresh = options_.fast_grid_enable ? detectGrid(gray, budget, tracked)
                                                 : detect(gray, budget);
    for (const auto& c : fresh) {
      bool too_close = false;
      for (const auto& obs : tracked) {
        if (cv::norm(cv::Point2f(obs.u, obs.v) - c) < options_.min_distance) {
          too_close = true;
          break;
        }
      }
      if (too_close) {
        continue;
      }
      FeatureObs obs;
      obs.id = next_id_++;
      obs.u = c.x;
      obs.v = c.y;
      obs.level = 0;
      obs.stamp = stamp;
      obs.track_age = 1;
      tracked.push_back(obs);
      if (reconnect) {
        const int iu = static_cast<int>(std::lround(c.x));
        const int iv = static_cast<int>(std::lround(c.y));
        const int half = options_.patch_half_size;
        if (iu - half >= 0 && iv - half >= 0 &&
            iu + half < gray.cols && iv + half < gray.rows) {
          PatchTemplate patch;
          patch.values = gray(cv::Rect(iu - half, iv - half,
                                       2 * half + 1, 2 * half + 1)).clone();
          patch.last_position = c;
          patch.last_seen_frame = frame_index_;
          patches_[obs.id] = std::move(patch);
        }
      }
      ++result.detected;
    }
  }

  // ---- 3. 更新短期轨迹缓存（最近 trace_window 帧） ------------------------
  const std::size_t window =
      options_.trace_window > 0 ? static_cast<std::size_t>(options_.trace_window) : 1U;

  for (const auto& obs : tracked) {
    auto& trace = traces_[obs.id];
    trace.id = obs.id;
    trace.active = true;
    trace.observations.push_back(obs);
    if (trace.observations.size() > window) {
      trace.observations.erase(trace.observations.begin(),
                               trace.observations.end() - static_cast<long>(window));
    }
    trace.frames_seen += 1;
  }

  // 未在本帧出现的轨迹：标记失效并清理，避免缓存无限增长。
  for (auto it = traces_.begin(); it != traces_.end();) {
    bool present = false;
    for (const auto& obs : tracked) {
      if (obs.id == it->first) {
        present = true;
        break;
      }
    }
    if (!present) {
      it = traces_.erase(it);
    } else {
      ++it;
    }
  }

  if (reconnect) {
    for (auto it = patches_.begin(); it != patches_.end();) {
      if (frame_index_ - it->second.last_seen_frame >
          options_.patch_max_gap_frames) {
        it = patches_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // traces 仅供调试/历史接口；生产路径不再复制整份短期轨迹。
  result.tracked = std::move(tracked);

  // ---- 4. 保存本帧状态，供下一帧跟踪 -------------------------------------
  if (options_.long_term_fusion) {
    ImageStamp current;
    current.frame = frame_index_;
    current.gray = gray.clone();
    current.positions.reserve(result.tracked.size() * 2 + 1);
    for (const auto& obs : result.tracked) {
      current.positions.emplace(obs.id, cv::Point2f(obs.u, obs.v));
    }
    image_history_.push_back(std::move(current));
    const std::size_t max_history =
        static_cast<std::size_t>(options_.long_term_window + 1);
    while (image_history_.size() > max_history) image_history_.erase(image_history_.begin());
  }
  prev_gray_ = gray;
  if (options_.joint_rgb_klt && color.type() == CV_8UC3) {
    prev_color_ = color;
  } else {
    prev_color_.release();
  }
  prev_obs_ = result.tracked;

  return result;
}

void KltFrontend::reset() {
  prev_gray_.release();
  prev_color_.release();
  prev_obs_.clear();
  traces_.clear();
  patches_.clear();
  image_history_.clear();
  next_id_ = 0;
  frame_index_ = 0;
}

const KltFrontend::Options& KltFrontend::options() const { return options_; }

}  // namespace superlivo_a
