#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace superlivo_b {

struct ImageFrame {
  std::uint64_t id{0};
  double header_stamp{0.0};
  double exposure_stamp{0.0};
  cv::Mat gray;  // Owns its image buffer.
  cv::Mat rgb;   // Same geometry/remap as gray; used for dense coloring and color KLT.
  cv::Mat klt;   // Tracking channel selected from gray/rgb; shares data when gray.
  std::chrono::steady_clock::time_point enqueued_wall{};
};

struct TrackedPixel {
  std::uint64_t track_id{0};
  std::uint64_t anchor_id{0};
  cv::Point2f uv;
  float quality{1.0F};
  int age{0};
  // 上一帧（KLK 起点）像素，用于旋转后处理的帧间对应；新建轨迹为 false。
  cv::Point2f previous_uv{0.0F, 0.0F};
  bool has_previous_uv{false};
};

struct FrontendTrack {
  std::uint64_t track_id{0};
  std::uint64_t anchor_id{0};
  cv::Point2f reference_uv;
  cv::Mat reference_patch;
  double reference_stamp{0.0};
  int age{0};
};

struct ImageFrontendOptions {
  int max_features{150};
  int min_distance_px{11};
  int patch_radius{4};
  int max_track_age{12};
  double quality_level{0.01};
  double min_corner_response{20.0};
  double max_lk_error{12.0};
  // 吸收自旧 B PatchTracker 的可选门限与补点策略，默认保持 B-Lite 行为。
  bool patch_verify_enabled{true};
  int verify_patch_radius{3};
  double lssd_threshold{0.55};  // TM_SQDIFF_NORMED：越小越相似，超过即剔除
  bool refill_to_max_features{true};
  // 可选位姿预测引导：用 LIO 位姿把上一帧对应世界点投影到当前帧作为 LK 初值。
  bool pose_prediction_enabled{false};
  bool pose_prediction_fallback_standard{true};
  bool pose_prediction_fallback_only{false};
  // 诊断：统计相邻帧 KLT 前后向一致性误差（不改变跟踪结果）。
  bool forward_backward_check{false};
  // 三通道联合 KLT：特征检测、多通道 LK 与 patch 验证同时使用 RGB。
  bool rgb_joint_klt{false};
  bool rgb_joint_single_feature{false};
  bool rgb_joint_single_verify{false};
  int joint_lk_window{31};
  int joint_lk_max_level{3};
};

// Minimal KLT lifecycle. Reference patches are retained for audit and future
// map anchoring; the current implementation uses LK-corresponded pixels only.
class ImageFrontend {
 public:
  explicit ImageFrontend(ImageFrontendOptions options = {})
      : options_(options) {}

  struct QueueStats {
    std::uint64_t pushed{0};
    std::uint64_t dropped_overflow{0};
    std::uint64_t latest_before_calls{0};
    std::uint64_t selected{0};
    std::uint64_t no_eligible{0};
    std::uint64_t future_candidates_skipped{0};
    std::uint64_t rejected_age{0};
    std::uint64_t rejected_empty{0};
    // Logical constraint lifecycle. latestBefore() remains a non-consuming
    // lookup: claim() records the first use for geometry, while later scans
    // may reuse the same image for coloring. These are not deque removals.
    std::uint64_t claims{0};
    std::uint64_t duplicate_selected{0};
    std::uint64_t applied{0};
    std::uint64_t accepted{0};
    std::uint64_t rolled_back{0};
    std::uint64_t update_rejected{0};
    std::uint64_t shadow_completed{0};
    std::uint64_t time_rejected{0};
    std::uint64_t pose_rejected{0};
    double last_queue_wait_s{0.0};
    double last_header_age_s{0.0};
    double last_selected_exposure_age_s{0.0};
    double last_claim_wait_s{0.0};
  };

  void push(ImageFrame frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.pushed;
    frame.enqueued_wall = std::chrono::steady_clock::now();
    if (frames_.size() >= 8) {
      frames_.pop_front();
      ++stats_.dropped_overflow;
    }
    frames_.push_back(std::move(frame));
  }

  bool latestBefore(double host_stamp, double max_age_s, ImageFrame& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.latest_before_calls;
    if (frames_.empty()) {
      ++stats_.rejected_empty;
      ++stats_.no_eligible;
      return false;
    }
    for (auto it = frames_.rbegin(); it != frames_.rend(); ++it) {
      if (it->exposure_stamp > host_stamp + 0.02) {
        ++stats_.future_candidates_skipped;
        continue;
      }
      if (host_stamp - it->exposure_stamp > max_age_s) {
        ++stats_.rejected_age;
        break;
      }
      out = *it;
      ++stats_.selected;
      if (out.enqueued_wall.time_since_epoch().count() != 0) {
        stats_.last_queue_wait_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - out.enqueued_wall).count();
      }
      stats_.last_header_age_s = host_stamp - out.header_stamp;
      stats_.last_selected_exposure_age_s = host_stamp - out.exposure_stamp;
      return true;
    }
    ++stats_.no_eligible;
    return false;
  }

  QueueStats queueStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }

  // Record the first geometric use of an image. Returns false when the image
  // was already claimed; the caller retains its existing duplicate behavior.
  bool claim(std::uint64_t image_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (image_id == 0 || !claimed_images_.insert(image_id).second) {
      ++stats_.duplicate_selected;
      return false;
    }
    ++stats_.claims;
    for (const auto& frame : frames_) {
      if (frame.id != image_id) continue;
      if (frame.enqueued_wall.time_since_epoch().count() != 0) {
        stats_.last_claim_wait_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - frame.enqueued_wall).count();
      }
      break;
    }
    return true;
  }

  void recordConstraintResult(const std::string& reason, bool attempted,
                              bool applied, bool accepted, bool rolled_back,
                              bool shadow) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shadow) {
      ++stats_.shadow_completed;
      return;
    }
    if (applied) ++stats_.applied;
    if (accepted) ++stats_.accepted;
    if (rolled_back) ++stats_.rolled_back;
    if (attempted && !applied) ++stats_.update_rejected;
    if (!attempted) {
      if (reason.find("TIME") != std::string::npos ||
          reason.find("STAMP") != std::string::npos ||
          reason.find("EXPOSURE") != std::string::npos ||
          reason.find("PROPAGATION") != std::string::npos ||
          reason.find("POSE_QUERY") != std::string::npos ||
          reason.find("OUTSIDE") != std::string::npos) {
        ++stats_.time_rejected;
      } else if (reason.find("PROJECTION") != std::string::npos ||
                 reason.find("OBSERVATION") != std::string::npos ||
                 reason.find("RANK") != std::string::npos ||
                 reason.find("NIS") != std::string::npos ||
                 reason.find("CALIBRATION") != std::string::npos) {
        ++stats_.pose_rejected;
      }
    }
  }

  // Tracks previous gray image into current. New tracks are created only when
  // too few survive. Returned pixels are in current image coordinates.
  // predicted_uv 可选：按 track_id 给出当前帧像素预测（来自 LIO 位姿投影），
  // 启用 pose_prediction_enabled 时作为 LK 初值，失败可选回退普通 LK。
  std::vector<TrackedPixel> track(
      const ImageFrame& current, std::string& status,
      const std::unordered_map<std::uint64_t, cv::Point2f>& predicted_uv = {}) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<TrackedPixel> output;
    const cv::Mat& current_image = activeImage(current);
    if (activeImage(previous_).empty()) {
      initialize(current, current_image);
      status = "INITIALIZED";
      previous_ = current;
      return output;
    }

    std::vector<cv::Point2f> old_uv, new_uv;
    std::vector<std::uint64_t> ids;
    old_uv.reserve(tracks_.size());
    ids.reserve(tracks_.size());
    for (const auto& [id, track] : tracks_) {
      old_uv.push_back(track.reference_uv);
      ids.push_back(id);
    }

    const cv::TermCriteria lk_criteria(cv::TermCriteria::COUNT |
                                           cv::TermCriteria::EPS,
                                       20, 0.01);
    std::vector<uchar> lk_status;
    std::vector<float> err;
    std::vector<bool> has_prediction(ids.size(), false);
    std::vector<cv::Point2f> pred_pt;
    int prediction_used = 0;
    int prediction_fallback = 0;
    if (!old_uv.empty()) {
      new_uv = old_uv;
      pred_pt = old_uv;
      if (options_.pose_prediction_enabled && !predicted_uv.empty()) {
        for (std::size_t i = 0; i < ids.size(); ++i) {
          const auto it = predicted_uv.find(ids[i]);
          if (it == predicted_uv.end()) continue;
          if (!inside(it->second, current_image.size(), 4)) continue;
          pred_pt[i] = it->second;
          has_prediction[i] = true;
        }
      }
      auto lk_ok = [&](std::size_t i) {
        if (i >= lk_status.size() || !lk_status[i]) return false;
        if (i < err.size() && err[i] > options_.max_lk_error) return false;
        if (!inside(new_uv[i], current_image.size(), 4)) return false;
        if (options_.patch_verify_enabled &&
            !patchCentersMatch(old_uv[i], new_uv[i], current_image,
                               current.rgb)) {
          return false;
        }
        return true;
      };
      if (options_.rgb_joint_klt && previous_.rgb.type() == CV_8UC3 &&
          current.rgb.type() == CV_8UC3) {
        new_uv = old_uv;
        lk_status.assign(ids.size(), 0);
        err.assign(ids.size(), 0.0F);
        trackJointRgb(current, old_uv, ids, predicted_uv, new_uv, lk_status,
                      err);
      } else if (options_.pose_prediction_fallback_only) {
        // 普通 LK 优先；仅对失败轨迹用位姿预测初值重试。
        cv::calcOpticalFlowPyrLK(activeImage(previous_), current_image, old_uv,
                                 new_uv, lk_status, err, cv::Size(21, 21), 3,
                                 lk_criteria, 0);
        std::vector<cv::Point2f> retry_old, retry_new;
        std::vector<std::size_t> retry_index;
        for (std::size_t i = 0; i < ids.size(); ++i) {
          if (has_prediction[i] && lk_ok(i)) has_prediction[i] = false;
          if (has_prediction[i] || lk_ok(i)) continue;
          retry_old.push_back(old_uv[i]);
          retry_new.push_back(pred_pt[i]);
          retry_index.push_back(i);
        }
        if (!retry_old.empty()) {
          std::vector<uchar> retry_status;
          std::vector<float> retry_err;
          cv::calcOpticalFlowPyrLK(activeImage(previous_), current_image,
                                   retry_old, retry_new, retry_status,
                                   retry_err, cv::Size(21, 21), 3, lk_criteria,
                                   cv::OPTFLOW_USE_INITIAL_FLOW);
          for (std::size_t k = 0; k < retry_index.size(); ++k) {
            if (k >= retry_status.size() || !retry_status[k]) continue;
            const float e = k < retry_err.size() ? retry_err[k] : 0.0F;
            if (e > options_.max_lk_error) continue;
            const std::size_t i = retry_index[k];
            if (!inside(retry_new[k], current_image.size(), 4)) continue;
            if (options_.patch_verify_enabled &&
                !patchCentersMatch(old_uv[i], retry_new[k], current_image,
                                   current.rgb)) {
              continue;
            }
            new_uv[i] = retry_new[k];
            lk_status[i] = 1;
            if (i < err.size()) err[i] = e;
            ++prediction_used;
            has_prediction[i] = false;
          }
        }
      } else {
        int predicted_init = 0;
        for (std::size_t i = 0; i < ids.size(); ++i) {
          if (!has_prediction[i]) continue;
          new_uv[i] = pred_pt[i];
          ++predicted_init;
        }
        const int lk_flags =
            predicted_init > 0 ? cv::OPTFLOW_USE_INITIAL_FLOW : 0;
        cv::calcOpticalFlowPyrLK(activeImage(previous_), current_image, old_uv,
                                 new_uv, lk_status, err, cv::Size(21, 21), 3,
                                 lk_criteria, lk_flags);

        // 预测初值失败时按需回退普通 LK（从上一帧实测像素重新起算）。
        if (options_.pose_prediction_fallback_standard && predicted_init > 0) {
          std::vector<cv::Point2f> retry_old, retry_new;
          std::vector<std::size_t> retry_index;
          for (std::size_t i = 0; i < ids.size(); ++i) {
            if (!has_prediction[i] || lk_ok(i)) continue;
            retry_old.push_back(old_uv[i]);
            retry_new.push_back(old_uv[i]);
            retry_index.push_back(i);
          }
          if (!retry_old.empty()) {
            std::vector<uchar> retry_status;
            std::vector<float> retry_err;
            cv::calcOpticalFlowPyrLK(activeImage(previous_), current_image,
                                     retry_old, retry_new, retry_status,
                                     retry_err, cv::Size(21, 21), 3, lk_criteria,
                                     0);
            for (std::size_t k = 0; k < retry_index.size(); ++k) {
              const std::size_t i = retry_index[k];
              if (k >= retry_status.size() || !retry_status[k]) continue;
              const float e = k < retry_err.size() ? retry_err[k] : 0.0F;
              if (e > options_.max_lk_error) continue;
              if (!inside(retry_new[k], current_image.size(), 4)) continue;
              if (options_.patch_verify_enabled &&
                  !patchCentersMatch(old_uv[i], retry_new[k], current_image,
                                     current.rgb)) {
                continue;
              }
              new_uv[i] = retry_new[k];
              lk_status[i] = 1;
              if (i < err.size()) err[i] = e;
              has_prediction[i] = false;
              ++prediction_fallback;
            }
          }
        }
        for (std::size_t i = 0; i < ids.size(); ++i) {
          if (has_prediction[i] && lk_ok(i)) ++prediction_used;
        }
      }
    }

    std::unordered_map<std::uint64_t, FrontendTrack> survived;
    std::vector<cv::Point2f> accepted_prev, accepted_curr;
    accepted_prev.reserve(ids.size());
    accepted_curr.reserve(ids.size());
    for (std::size_t i = 0; i < ids.size() && i < new_uv.size(); ++i) {
      if (i >= lk_status.size() || !lk_status[i] ||
          (i < err.size() && err[i] > options_.max_lk_error)) {
        continue;
      }
      if (!inside(new_uv[i], current_image.size(), 4)) continue;
      if (options_.patch_verify_enabled &&
          !patchCentersMatch(old_uv[i], new_uv[i], current_image,
                             current.rgb)) {
        continue;
      }
      auto track_it = tracks_.find(ids[i]);
      if (track_it == tracks_.end()) continue;
      FrontendTrack track = track_it->second;
      track.reference_uv = new_uv[i];  // Current measurement; patch remains original.
      ++track.age;
      if (track.age > options_.max_track_age) continue;
      TrackedPixel measured;
      measured.track_id = track.track_id;
      measured.anchor_id = track.anchor_id;
      measured.uv = new_uv[i];
      measured.quality = std::max(
          0.0F, 1.0F - err[i] /
                        static_cast<float>(std::max(1.0, options_.max_lk_error)));
      measured.age = track.age;
      measured.previous_uv = old_uv[i];
      measured.has_previous_uv = true;
      output.push_back(measured);
      accepted_prev.push_back(old_uv[i]);
      accepted_curr.push_back(new_uv[i]);
      survived.emplace(track.track_id, std::move(track));
    }
    tracks_ = std::move(survived);

    double fb_median = 0.0;
    double fb_p90 = 0.0;
    if (options_.forward_backward_check && !accepted_curr.empty()) {
      std::vector<cv::Point2f> back_uv = accepted_prev;
      std::vector<uchar> back_status;
      std::vector<float> back_err;
      cv::calcOpticalFlowPyrLK(current_image, activeImage(previous_),
                               accepted_curr, back_uv, back_status, back_err,
                               cv::Size(21, 21), 3, lk_criteria, 0);
      std::vector<double> fb_errors;
      fb_errors.reserve(back_uv.size());
      for (std::size_t k = 0; k < back_uv.size(); ++k) {
        if (k >= back_status.size() || !back_status[k]) continue;
        fb_errors.push_back(cv::norm(back_uv[k] - accepted_prev[k]));
      }
      if (!fb_errors.empty()) {
        std::sort(fb_errors.begin(), fb_errors.end());
        fb_median = fb_errors[fb_errors.size() / 2];
        const std::size_t p90_idx = static_cast<std::size_t>(
            0.9 * static_cast<double>(fb_errors.size() - 1));
        fb_p90 = fb_errors[p90_idx];
      }
    }

    const int refill_threshold = options_.refill_to_max_features
                                     ? options_.max_features
                                     : options_.max_features / 2;
    if (static_cast<int>(tracks_.size()) < refill_threshold) {
      const std::vector<cv::Point2f> corners =
          detectCorners(current, current_image);
      for (const auto& uv : corners) {
        if (tracks_.size() >= static_cast<std::size_t>(options_.max_features)) break;
        bool duplicate = false;
        for (const auto& [id, track] : tracks_) {
          if (cv::norm(track.reference_uv - uv) < options_.min_distance_px) {
            duplicate = true;
            break;
          }
        }
        if (duplicate) continue;
        const std::uint64_t id = next_track_id_++;
        FrontendTrack track;
        track.track_id = id;
        track.anchor_id = id;
        track.reference_uv = uv;
        track.reference_stamp = current.exposure_stamp;
        const int r = options_.patch_radius;
        const cv::Rect roi(cvRound(uv.x) - r, cvRound(uv.y) - r,
                           2 * r + 1, 2 * r + 1);
        if (roi.x < 0 || roi.y < 0 ||
            roi.x + roi.width > current_image.cols ||
            roi.y + roi.height > current_image.rows) {
          continue;
        }
        track.reference_patch = current_image(roi).clone();
        tracks_.emplace(id, std::move(track));
        TrackedPixel fresh;
        fresh.track_id = id;
        fresh.anchor_id = id;
        fresh.uv = uv;
        fresh.quality = 1.0F;
        output.push_back(fresh);
      }
    }

    previous_ = current;
    status = "TRACKED=" + std::to_string(output.size());
    if (prediction_used > 0) {
      status += " PRED=" + std::to_string(prediction_used) +
                " FALLBACK=" + std::to_string(prediction_fallback);
    }
    if (options_.forward_backward_check) {
      char fb_buf[96];
      std::snprintf(fb_buf, sizeof(fb_buf), " FBmed=%.3f FBp90=%.3f", fb_median,
                    fb_p90);
      status += fb_buf;
    }
    return output;
  }

 private:
  bool patchCentersMatch(const cv::Point2f& previous_uv,
                         const cv::Point2f& current_uv,
                         const cv::Mat& current_gray,
                         const cv::Mat& current_rgb = cv::Mat()) const {
    if (options_.rgb_joint_klt && !options_.rgb_joint_single_verify &&
        previous_.rgb.type() == CV_8UC3 && current_rgb.type() == CV_8UC3) {
      return rgbPatchCentersMatch(previous_uv, current_uv, current_rgb);
    }
    const int r = options_.verify_patch_radius;
    if (r <= 0) return true;
    const cv::Rect previous_roi(cvRound(previous_uv.x) - r,
                                cvRound(previous_uv.y) - r, 2 * r + 1,
                                2 * r + 1);
    const cv::Rect current_roi(cvRound(current_uv.x) - r,
                               cvRound(current_uv.y) - r, 2 * r + 1,
                               2 * r + 1);
    if (previous_roi.x < 0 || previous_roi.y < 0 ||
        previous_roi.x + previous_roi.width > activeImage(previous_).cols ||
        previous_roi.y + previous_roi.height > activeImage(previous_).rows) {
      return false;
    }
    if (current_roi.x < 0 || current_roi.y < 0 ||
        current_roi.x + current_roi.width > current_gray.cols ||
        current_roi.y + current_roi.height > current_gray.rows) {
      return false;
    }
    if (activeImage(previous_).depth() != CV_8U ||
        current_gray.depth() != CV_8U) {
      return true;
    }
    cv::Mat score;
    cv::matchTemplate(activeImage(previous_)(previous_roi),
                      current_gray(current_roi), score,
                      cv::TM_SQDIFF_NORMED);
    if (score.empty() || !std::isfinite(score.at<float>(0, 0))) return false;
    return score.at<float>(0, 0) <= static_cast<float>(options_.lssd_threshold);
  }

  bool rgbPatchCentersMatch(const cv::Point2f& previous_uv,
                            const cv::Point2f& current_uv,
                            const cv::Mat& current_rgb) const {
    const int r = options_.verify_patch_radius;
    if (r <= 0) return true;
    const cv::Rect previous_roi(cvRound(previous_uv.x) - r,
                                cvRound(previous_uv.y) - r, 2 * r + 1,
                                2 * r + 1);
    const cv::Rect current_roi(cvRound(current_uv.x) - r,
                               cvRound(current_uv.y) - r, 2 * r + 1,
                               2 * r + 1);
    if (previous_roi.x < 0 || previous_roi.y < 0 ||
        previous_roi.x + previous_roi.width > previous_.rgb.cols ||
        previous_roi.y + previous_roi.height > previous_.rgb.rows) {
      return false;
    }
    if (current_roi.x < 0 || current_roi.y < 0 ||
        current_roi.x + current_roi.width > current_rgb.cols ||
        current_roi.y + current_roi.height > current_rgb.rows) {
      return false;
    }
    if (previous_.rgb.depth() != CV_8U || current_rgb.depth() != CV_8U) {
      return true;
    }
    const int side = 2 * r + 1;
    double weight_sum = 0.0;
    double score_sum = 0.0;
    for (int c = 0; c < 3; ++c) {
      cv::Mat prev_patch(side, side, CV_8UC1);
      cv::Mat cur_patch(side, side, CV_8UC1);
      double sum = 0.0;
      double sum2 = 0.0;
      for (int y = 0; y < side; ++y) {
        for (int x = 0; x < side; ++x) {
          const uchar pv =
              previous_.rgb.at<cv::Vec3b>(previous_roi.y + y,
                                          previous_roi.x + x)[c];
          const uchar cv_val =
              current_rgb.at<cv::Vec3b>(current_roi.y + y,
                                        current_roi.x + x)[c];
          prev_patch.at<uchar>(y, x) = pv;
          cur_patch.at<uchar>(y, x) = cv_val;
          sum += pv;
          sum2 += static_cast<double>(pv) * pv;
        }
      }
      const double mean = sum / static_cast<double>(side * side);
      const double var =
          std::max(0.0, sum2 / static_cast<double>(side * side) - mean * mean);
      if (var < 1e-3) continue;
      cv::Mat score;
      cv::matchTemplate(prev_patch, cur_patch, score, cv::TM_SQDIFF_NORMED);
      if (score.empty() || !std::isfinite(score.at<float>(0, 0))) return false;
      weight_sum += var;
      score_sum += var * score.at<float>(0, 0);
    }
    if (weight_sum < 1e-6) return false;
    return (score_sum / weight_sum) <= options_.lssd_threshold;
  }

  std::vector<cv::Point2f> detectCorners(const ImageFrame& frame,
                                         const cv::Mat& fallback_image) const {
    if (options_.rgb_joint_klt && !options_.rgb_joint_single_feature &&
        frame.rgb.type() == CV_8UC3) {
      return detectJointRgbCorners(frame.rgb);
    }
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(fallback_image, corners, options_.max_features,
                            options_.quality_level, options_.min_distance_px);
    return corners;
  }

  std::vector<cv::Point2f> detectJointRgbCorners(const cv::Mat& rgb) const {
    std::vector<cv::Point2f> corners;
    if (rgb.empty() || rgb.type() != CV_8UC3) return corners;
    std::vector<cv::Mat> channels;
    cv::split(rgb, channels);
    // 三通道颜色结构张量：J = sum_c grad(I_c) grad(I_c)^T。
    // 纯直边在颜色通道间即使有亚像素位移，梯度方向仍一致，张量保持秩 1，
    // 不会被误判为角点；只有真正存在两个方向边缘的交点才产生大的最小特征值。
    cv::Mat b11 = cv::Mat::zeros(rgb.size(), CV_32F);
    cv::Mat b12 = cv::Mat::zeros(rgb.size(), CV_32F);
    cv::Mat b22 = cv::Mat::zeros(rgb.size(), CV_32F);
    for (int c = 0; c < 3; ++c) {
      cv::Mat gx, gy;
      cv::Sobel(channels[c], gx, CV_32F, 1, 0, 3);
      cv::Sobel(channels[c], gy, CV_32F, 0, 1, 3);
      cv::Mat p11, p12, p22, c11, c12, c22;
      cv::multiply(gx, gx, p11);
      cv::multiply(gx, gy, p12);
      cv::multiply(gy, gy, p22);
      cv::boxFilter(p11, c11, CV_32F, cv::Size(3, 3));
      cv::boxFilter(p12, c12, CV_32F, cv::Size(3, 3));
      cv::boxFilter(p22, c22, CV_32F, cv::Size(3, 3));
      b11 += c11;
      b12 += c12;
      b22 += c22;
    }
    cv::Mat diff = b11 - b22;
    cv::Mat disc, four_off, tmp, sum;
    cv::multiply(diff, diff, disc);
    cv::multiply(b12, b12, four_off);
    four_off *= 4.0;
    cv::add(disc, four_off, tmp);
    cv::sqrt(tmp, tmp);
    cv::add(b11, b22, sum);
    cv::Mat response;
    cv::subtract(sum, tmp, response);
    response *= 0.5;
    double max_val = 0.0;
    cv::minMaxLoc(response, nullptr, &max_val);
    if (!(max_val > 0.0) || !std::isfinite(max_val)) return corners;
    const double thresh = std::max(1e-6, options_.quality_level * max_val);
    cv::Mat dilated;
    cv::dilate(response, dilated, cv::Mat());
    const int margin = std::max(4, options_.patch_radius);
    struct Candidate {
      float value;
      cv::Point2f pt;
    };
    std::vector<Candidate> candidates;
    for (int y = margin; y < response.rows - margin; ++y) {
      const float* rp = response.ptr<float>(y);
      const float* dp = dilated.ptr<float>(y);
      for (int x = margin; x < response.cols - margin; ++x) {
        const float v = rp[x];
        if (v >= static_cast<float>(thresh) && v >= dp[x] && v > 0.0F) {
          candidates.push_back(
              {v, cv::Point2f(static_cast<float>(x), static_cast<float>(y))});
        }
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) {
                return a.value > b.value;
              });
    for (const auto& cand : candidates) {
      if (static_cast<int>(corners.size()) >= options_.max_features) break;
      bool duplicate = false;
      for (const auto& p : corners) {
        if (cv::norm(p - cand.pt) < options_.min_distance_px) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) corners.push_back(cand.pt);
    }
    return corners;
  }

  bool referenceStructure(const cv::Mat& gx, const cv::Mat& gy,
                          const cv::Point2f& uv, int half, double& a11,
                          double& a12, double& a22) const {
    const int cx = cvRound(uv.x);
    const int cy = cvRound(uv.y);
    const cv::Rect roi(cx - half, cy - half, 2 * half + 1, 2 * half + 1);
    if (roi.x < 0 || roi.y < 0 || roi.x + roi.width > gx.cols ||
        roi.y + roi.height > gx.rows) {
      return false;
    }
    double s11 = 0.0;
    double s12 = 0.0;
    double s22 = 0.0;
    for (int y = roi.y; y < roi.y + roi.height; ++y) {
      const float* gxp = gx.ptr<float>(y) + roi.x;
      const float* gyp = gy.ptr<float>(y) + roi.x;
      for (int x = 0; x < roi.width; ++x) {
        const double dxv = gxp[x];
        const double dyv = gyp[x];
        s11 += dxv * dxv;
        s12 += dxv * dyv;
        s22 += dyv * dyv;
      }
    }
    a11 = s11;
    a12 = s12;
    a22 = s22;
    return true;
  }

  bool channelPatchScore(const cv::Mat& prev_ch, const cv::Mat& cur_ch,
                         const cv::Point2f& previous_uv,
                         const cv::Point2f& current_uv,
                         double& score_out) const {
    score_out = 0.0;
    const int r = options_.verify_patch_radius;
    if (r <= 0) return true;
    const cv::Rect previous_roi(cvRound(previous_uv.x) - r,
                                cvRound(previous_uv.y) - r, 2 * r + 1,
                                2 * r + 1);
    const cv::Rect current_roi(cvRound(current_uv.x) - r,
                               cvRound(current_uv.y) - r, 2 * r + 1,
                               2 * r + 1);
    if (previous_roi.x < 0 || previous_roi.y < 0 ||
        previous_roi.x + previous_roi.width > prev_ch.cols ||
        previous_roi.y + previous_roi.height > prev_ch.rows) {
      return false;
    }
    if (current_roi.x < 0 || current_roi.y < 0 ||
        current_roi.x + current_roi.width > cur_ch.cols ||
        current_roi.y + current_roi.height > cur_ch.rows) {
      return false;
    }
    const cv::Mat ref = prev_ch(previous_roi).clone();
    const cv::Mat cur = cur_ch(current_roi).clone();
    cv::Scalar mean, stddev;
    cv::meanStdDev(ref, mean, stddev);
    if (stddev[0] * stddev[0] < 1e-3) return false;
    cv::Mat score;
    cv::matchTemplate(ref, cur, score, cv::TM_SQDIFF_NORMED);
    if (score.empty() || !std::isfinite(score.at<float>(0, 0))) {
      return false;
    }
    score_out = score.at<float>(0, 0);
    return true;
  }

  void trackJointRgb(
      const ImageFrame& current, const std::vector<cv::Point2f>& old_uv,
      const std::vector<std::uint64_t>& ids,
      const std::unordered_map<std::uint64_t, cv::Point2f>& predicted_uv,
      std::vector<cv::Point2f>& new_uv, std::vector<uchar>& lk_status,
      std::vector<float>& err) const {
    const std::size_t n = old_uv.size();
    if (n == 0 || previous_.rgb.type() != CV_8UC3 ||
        current.rgb.type() != CV_8UC3) {
      return;
    }
    const cv::TermCriteria criteria(
        cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.01);
    const int win = std::max(3, options_.joint_lk_window);
    const cv::Size lk_window(win, win);
    const int lk_levels = std::max(0, options_.joint_lk_max_level);

    std::vector<cv::Point2f> init_uv = old_uv;
    std::vector<bool> has_pred(n, false);
    int pred_count = 0;
    const bool use_prediction = options_.pose_prediction_enabled &&
                                !predicted_uv.empty() &&
                                !options_.pose_prediction_fallback_only;
    if (options_.pose_prediction_enabled && !predicted_uv.empty()) {
      for (std::size_t i = 0; i < n; ++i) {
        const auto it = predicted_uv.find(ids[i]);
        if (it == predicted_uv.end()) continue;
        if (!inside(it->second, current.rgb.size(), 4)) continue;
        init_uv[i] = it->second;
        has_pred[i] = true;
        ++pred_count;
      }
    }

    // OpenCV 4.5 的多通道 LK 会在窗口内联合求导并融合通道残差，
    // 这里直接使用 RGB 三通道作为联合观测，避免“各自收敛后再平均”的偏差。
    auto run_pass = [&](const std::vector<std::size_t>& idxs,
                        const std::vector<cv::Point2f>& start_uv, int flags) {
      if (idxs.empty()) return;
      std::vector<cv::Point2f> from, to;
      from.reserve(idxs.size());
      to.reserve(idxs.size());
      for (std::size_t k = 0; k < idxs.size(); ++k) {
        from.push_back(old_uv[idxs[k]]);
        to.push_back(start_uv[k]);
      }
      std::vector<cv::Point2f> tracked = to;
      std::vector<uchar> status;
      std::vector<float> pass_err;
      cv::calcOpticalFlowPyrLK(previous_.rgb, current.rgb, from, tracked,
                               status, pass_err, lk_window, lk_levels, criteria,
                               flags);
      for (std::size_t k = 0; k < idxs.size(); ++k) {
        const std::size_t i = idxs[k];
        if (k >= status.size() || !status[k]) continue;
        const float e = k < pass_err.size() ? pass_err[k] : 0.0F;
        if (e > options_.max_lk_error) continue;
        if (!inside(tracked[k], current.rgb.size(), 4)) continue;
        new_uv[i] = tracked[k];
        lk_status[i] = 1;
        if (i < err.size()) err[i] = e;
      }
    };

    std::vector<std::size_t> all(n);
    for (std::size_t i = 0; i < n; ++i) all[i] = i;
    const int flags =
        (use_prediction && pred_count > 0) ? cv::OPTFLOW_USE_INITIAL_FLOW : 0;
    run_pass(all, use_prediction ? init_uv : old_uv, flags);
    if (options_.pose_prediction_enabled && pred_count > 0 &&
        (options_.pose_prediction_fallback_standard ||
         options_.pose_prediction_fallback_only)) {
      std::vector<std::size_t> retry;
      std::vector<cv::Point2f> retry_start;
      for (std::size_t i = 0; i < n; ++i) {
        if (!has_pred[i] || lk_status[i]) continue;
        retry.push_back(i);
        retry_start.push_back(use_prediction ? old_uv[i] : init_uv[i]);
      }
      if (!retry.empty()) {
        run_pass(retry, retry_start,
                 use_prediction ? 0 : cv::OPTFLOW_USE_INITIAL_FLOW);
      }
    }
  }

  bool inside(const cv::Point2f& uv, const cv::Size& size, int margin) const {
    return uv.x >= margin && uv.y >= margin && uv.x < size.width - margin &&
           uv.y < size.height - margin;
  }

  const cv::Mat& activeImage(const ImageFrame& frame) const {
    return frame.klt.empty() ? frame.gray : frame.klt;
  }

  void initialize(const ImageFrame& frame, const cv::Mat& frame_image) {
    tracks_.clear();
    const std::vector<cv::Point2f> corners = detectCorners(frame, frame_image);
    const int r = options_.patch_radius;
    for (const auto& uv : corners) {
      const cv::Rect roi(cvRound(uv.x) - r, cvRound(uv.y) - r,
                         2 * r + 1, 2 * r + 1);
      if (roi.x < 0 || roi.y < 0 || roi.x + roi.width > frame_image.cols ||
          roi.y + roi.height > frame_image.rows) {
        continue;
      }
      const std::uint64_t id = next_track_id_++;
      FrontendTrack track{id, id, uv, frame_image(roi).clone(),
                          frame.exposure_stamp, 0};
      tracks_.emplace(id, std::move(track));
    }
  }

  ImageFrontendOptions options_;
  mutable std::mutex mutex_;
  std::deque<ImageFrame> frames_;
  QueueStats stats_;
  std::unordered_set<std::uint64_t> claimed_images_;
  ImageFrame previous_;
  std::unordered_map<std::uint64_t, FrontendTrack> tracks_;
  std::uint64_t next_track_id_{1};
};

}  // namespace superlivo_b
