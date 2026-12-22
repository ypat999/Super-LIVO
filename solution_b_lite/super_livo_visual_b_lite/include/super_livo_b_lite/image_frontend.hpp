#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>

#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace superlivo_b_lite {

struct ImageFrame {
  std::uint64_t id{0};
  double header_stamp{0.0};
  double exposure_stamp{0.0};
  cv::Mat gray;  // Owns its image buffer.
  cv::Mat rgb;   // Same geometry/remap as gray; used only for dense coloring.
};

struct TrackedPixel {
  std::uint64_t track_id{0};
  std::uint64_t anchor_id{0};
  cv::Point2f uv;
  float quality{1.0F};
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
  int max_features{120};
  int min_distance_px{18};
  int patch_radius{4};
  int max_track_age{12};
  double quality_level{0.01};
  double min_corner_response{20.0};
  double max_lk_error{12.0};
};

// Minimal KLT lifecycle. Reference patches are retained for audit and future
// map anchoring; the current implementation uses LK-corresponded pixels only.
class ImageFrontend {
 public:
  explicit ImageFrontend(ImageFrontendOptions options = {})
      : options_(options) {}

  void push(ImageFrame frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (frames_.size() >= 8) frames_.pop_front();
    frames_.push_back(std::move(frame));
  }

  bool latestBefore(double host_stamp, double max_age_s, ImageFrame& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = frames_.rbegin(); it != frames_.rend(); ++it) {
      if (it->exposure_stamp > host_stamp + 0.02) continue;
      if (host_stamp - it->exposure_stamp > max_age_s) return false;
      out = *it;
      return true;
    }
    return false;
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
      auto track_it = tracks_.find(ids[i]);
      if (track_it == tracks_.end()) continue;
      FrontendTrack track = track_it->second;
      track.reference_uv = new_uv[i];  // Current measurement; patch remains original.
      ++track.age;
      if (track.age > options_.max_track_age) continue;
      output.push_back({track.track_id, track.anchor_id, new_uv[i],
                        std::max(0.0F, 1.0F - err[i] /
                                               static_cast<float>(std::max(
                                                   1.0, options_.max_lk_error)))});
      survived.emplace(track.track_id, std::move(track));
    }
    tracks_ = std::move(survived);

    if (static_cast<int>(tracks_.size()) < options_.max_features / 2) {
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
        output.push_back({id, id, uv, 1.0F});
      }
    }

    previous_ = current;
    status = "TRACKED=" + std::to_string(output.size());
    return output;
  }

 private:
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
  std::mutex mutex_;
  std::deque<ImageFrame> frames_;
  ImageFrame previous_;
  std::unordered_map<std::uint64_t, FrontendTrack> tracks_;
  std::uint64_t next_track_id_{1};
};

}  // namespace superlivo_b_lite
