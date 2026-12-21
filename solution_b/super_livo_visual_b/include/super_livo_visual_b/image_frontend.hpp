#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <chrono>
#include <cstdint>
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
  cv::Mat rgb;   // Same geometry/remap as gray; used only for dense coloring.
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
  std::vector<TrackedPixel> track(const ImageFrame& current,
                                  std::string& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<TrackedPixel> output;
    if (previous_.gray.empty()) {
      initialize(current);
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

    std::vector<uchar> lk_status;
    std::vector<float> err;
    if (!old_uv.empty()) {
      cv::calcOpticalFlowPyrLK(previous_.gray, current.gray, old_uv, new_uv,
                               lk_status, err, cv::Size(21, 21), 3,
                               cv::TermCriteria(cv::TermCriteria::COUNT |
                                                    cv::TermCriteria::EPS,
                                                20, 0.01));
    }

    std::unordered_map<std::uint64_t, FrontendTrack> survived;
    for (std::size_t i = 0; i < ids.size() && i < new_uv.size(); ++i) {
      if (i >= lk_status.size() || !lk_status[i] ||
          (i < err.size() && err[i] > options_.max_lk_error)) {
        continue;
      }
      if (!inside(new_uv[i], current.gray.size(), 4)) continue;
      if (options_.patch_verify_enabled &&
          !patchCentersMatch(old_uv[i], new_uv[i], current.gray)) {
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
      survived.emplace(track.track_id, std::move(track));
    }
    tracks_ = std::move(survived);

    const int refill_threshold = options_.refill_to_max_features
                                     ? options_.max_features
                                     : options_.max_features / 2;
    if (static_cast<int>(tracks_.size()) < refill_threshold) {
      std::vector<cv::Point2f> corners;
      cv::goodFeaturesToTrack(current.gray, corners, options_.max_features,
                              options_.quality_level, options_.min_distance_px);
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
            roi.x + roi.width > current.gray.cols ||
            roi.y + roi.height > current.gray.rows) {
          continue;
        }
        track.reference_patch = current.gray(roi).clone();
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
    return output;
  }

 private:
  bool patchCentersMatch(const cv::Point2f& previous_uv,
                         const cv::Point2f& current_uv,
                         const cv::Mat& current_gray) const {
    const int r = options_.verify_patch_radius;
    if (r <= 0) return true;
    const cv::Rect previous_roi(cvRound(previous_uv.x) - r,
                                cvRound(previous_uv.y) - r, 2 * r + 1,
                                2 * r + 1);
    const cv::Rect current_roi(cvRound(current_uv.x) - r,
                               cvRound(current_uv.y) - r, 2 * r + 1,
                               2 * r + 1);
    if (previous_roi.x < 0 || previous_roi.y < 0 ||
        previous_roi.x + previous_roi.width > previous_.gray.cols ||
        previous_roi.y + previous_roi.height > previous_.gray.rows) {
      return false;
    }
    if (current_roi.x < 0 || current_roi.y < 0 ||
        current_roi.x + current_roi.width > current_gray.cols ||
        current_roi.y + current_roi.height > current_gray.rows) {
      return false;
    }
    if (previous_.gray.depth() != CV_8U || current_gray.depth() != CV_8U) {
      return true;
    }
    cv::Mat score;
    cv::matchTemplate(previous_.gray(previous_roi), current_gray(current_roi),
                      score, cv::TM_SQDIFF_NORMED);
    if (score.empty() || !std::isfinite(score.at<float>(0, 0))) return false;
    return score.at<float>(0, 0) <= static_cast<float>(options_.lssd_threshold);
  }

  bool inside(const cv::Point2f& uv, const cv::Size& size, int margin) const {
    return uv.x >= margin && uv.y >= margin && uv.x < size.width - margin &&
           uv.y < size.height - margin;
  }

  void initialize(const ImageFrame& frame) {
    tracks_.clear();
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(frame.gray, corners, options_.max_features,
                            options_.quality_level, options_.min_distance_px);
    const int r = options_.patch_radius;
    for (const auto& uv : corners) {
      const cv::Rect roi(cvRound(uv.x) - r, cvRound(uv.y) - r,
                         2 * r + 1, 2 * r + 1);
      if (roi.x < 0 || roi.y < 0 || roi.x + roi.width > frame.gray.cols ||
          roi.y + roi.height > frame.gray.rows) {
        continue;
      }
      const std::uint64_t id = next_track_id_++;
      FrontendTrack track{id, id, uv, frame.gray(roi).clone(),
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
