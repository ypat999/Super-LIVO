#include "super_livo_mapping_e/frontend/visual_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <string>
#include <unordered_set>
#include <utility>

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace super_livo_mapping_e {
namespace {

constexpr double kMinDepthEpsilon = 1e-8;

bool finitePoint(const cv::Point2f& p) {
  return std::isfinite(p.x) && std::isfinite(p.y);
}

bool insideBorder(const cv::Point2f& p, const cv::Size& size, int margin) {
  return finitePoint(p) && p.x >= static_cast<float>(margin) &&
         p.y >= static_cast<float>(margin) &&
         p.x < static_cast<float>(size.width - margin) &&
         p.y < static_cast<float>(size.height - margin);
}

VisualTrackResult failureResult(VisualTrackerStatus status,
                                const std::string& error,
                                const CameraFrame* frame = nullptr) {
  VisualTrackResult result;
  result.ok = false;
  result.status = status;
  result.error = error;
  if (frame != nullptr) {
    result.frame_id = frame->frame_id;
    result.stamp = frame->stamp;
  }
  return result;
}

bool toGray(const cv::Mat& image, const std::string& encoding, cv::Mat* gray,
            std::string* error) {
  if (image.empty()) {
    *error = "camera frame has no loaded pixels";
    return false;
  }
  if (image.type() == CV_8UC1) {
    *gray = image;
    return true;
  }
  if (image.type() == CV_8UC3) {
    const bool rgb = encoding.find("rgb8") != std::string::npos ||
                     encoding.find("RGB8") != std::string::npos;
    cv::cvtColor(image, *gray, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
    return true;
  }
  if (image.type() == CV_8UC4) {
    const bool rgb = encoding.find("rgb8") != std::string::npos ||
                     encoding.find("RGB8") != std::string::npos;
    cv::cvtColor(image, *gray, rgb ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY);
    return true;
  }
  *error = "unsupported camera image type; expected CV_8UC1/3/4, got type " +
           std::to_string(image.type());
  return false;
}

}  // namespace

VisualTracker::VisualTracker(VisualTrackerOptions options) : options_(options) {}

bool VisualTracker::validateOptions(std::string* error) const {
  const auto invalid = [error](const std::string& message) {
    if (error != nullptr) *error = message;
    return false;
  };
  if (options_.max_features <= 0) return invalid("max_features must be positive");
  if (!(options_.quality_level > 0.0 && options_.quality_level < 1.0)) {
    return invalid("quality_level must be in (0,1)");
  }
  if (!std::isfinite(options_.min_distance) || options_.min_distance < 0.0) {
    return invalid("min_distance must be finite and nonnegative");
  }
  if (options_.win <= 0) return invalid("win must be positive");
  if (options_.max_level < 0) return invalid("max_level must be nonnegative");
  if (!std::isfinite(options_.fb_threshold) || options_.fb_threshold <= 0.0) {
    return invalid("fb_threshold must be finite and positive");
  }
  if (options_.border_margin < 0) return invalid("border_margin must be nonnegative");
  if (options_.lk_max_iterations <= 0) {
    return invalid("lk_max_iterations must be positive");
  }
  if (!(options_.lk_epsilon > 0.0) || !std::isfinite(options_.lk_epsilon)) {
    return invalid("lk_epsilon must be finite and positive");
  }
  return true;
}

void VisualTracker::reset() {
  previous_gray_.release();
  previous_points_.clear();
  active_tracks_.clear();
  keyframe_history_.clear();
  next_id_ = 0;
  has_previous_image_ = false;
}

VisualTrackResult VisualTracker::track(const CameraFrame& frame, KfId kf,
                                        bool is_keyframe) {
  if (frame.image.empty()) {
    if (frame.width > 0 && frame.height > 0) {
      return failureResult(VisualTrackerStatus::kPixelsNotLoaded,
                           "camera frame is metadata-only; load image pixels before tracking",
                           &frame);
    }
    return failureResult(VisualTrackerStatus::kEmptyImage,
                         "camera frame image is empty", &frame);
  }

  std::string gray_error;
  cv::Mat gray;
  if (!toGray(frame.image, frame.encoding, &gray, &gray_error)) {
    VisualTrackerStatus status = VisualTrackerStatus::kUnsupportedImage;
    if (frame.image.empty()) status = VisualTrackerStatus::kEmptyImage;
    return failureResult(status, gray_error, &frame);
  }
  return trackImpl(gray, frame.frame_id, frame.stamp, kf, is_keyframe);
}

VisualTrackResult VisualTracker::track(const cv::Mat& gray,
                                       std::uint64_t frame_id, Timestamp stamp,
                                       KfId kf, bool is_keyframe) {
  if (gray.empty()) {
    CameraFrame frame;
    frame.frame_id = frame_id;
    frame.stamp = stamp;
    return failureResult(VisualTrackerStatus::kEmptyImage,
                         "input gray image is empty", &frame);
  }
  std::string gray_error;
  cv::Mat converted;
  if (!toGray(gray, "", &converted, &gray_error)) {
    CameraFrame frame;
    frame.frame_id = frame_id;
    frame.stamp = stamp;
    return failureResult(VisualTrackerStatus::kUnsupportedImage, gray_error, &frame);
  }
  return trackImpl(converted, frame_id, stamp, kf, is_keyframe);
}

VisualTrackResult VisualTracker::trackImpl(const cv::Mat& gray,
                                           std::uint64_t frame_id,
                                           Timestamp stamp, KfId kf,
                                           bool is_keyframe) {
  std::string option_error;
  if (!validateOptions(&option_error)) {
    CameraFrame frame;
    frame.frame_id = frame_id;
    frame.stamp = stamp;
    return failureResult(VisualTrackerStatus::kInvalidOptions, option_error, &frame);
  }

  VisualTrackResult result;
  result.ok = true;
  result.status = VisualTrackerStatus::kOk;
  result.error.clear();
  result.frame_id = frame_id;
  result.stamp = stamp;

  std::vector<StatePoint> survived;
  survived.reserve(previous_points_.size());

  if (has_previous_image_ && !previous_points_.empty()) {
    std::vector<cv::Point2f> forward;
    std::vector<std::uint8_t> forward_status;
    std::vector<float> forward_error;
    const cv::TermCriteria criteria(
        cv::TermCriteria::COUNT | cv::TermCriteria::EPS,
        options_.lk_max_iterations, options_.lk_epsilon);
    cv::calcOpticalFlowPyrLK(previous_gray_, gray,
                             [&]() {
                               std::vector<cv::Point2f> p;
                               p.reserve(previous_points_.size());
                               for (const auto& point : previous_points_) {
                                 p.push_back(point.uv);
                               }
                               return p;
                             }(),
                             forward, forward_status, forward_error,
                             cv::Size(options_.win, options_.win),
                             options_.max_level, criteria, 0, 1e-4);

    std::vector<cv::Point2f> backward;
    std::vector<std::uint8_t> backward_status;
    std::vector<float> backward_error;
    cv::calcOpticalFlowPyrLK(gray, previous_gray_, forward, backward,
                             backward_status, backward_error,
                             cv::Size(options_.win, options_.win),
                             options_.max_level, criteria, 0, 1e-4);

    for (std::size_t i = 0; i < previous_points_.size(); ++i) {
      const auto& old_point = previous_points_[i];
      bool keep = i < forward.size() && i < backward.size() &&
                  forward_status[i] != 0 && backward_status[i] != 0 &&
                  insideBorder(forward[i], gray.size(), options_.border_margin);
      if (keep) {
        const double fb = cv::norm(old_point.uv - backward[i]);
        keep = std::isfinite(fb) && fb <= options_.fb_threshold;
      }
      if (!keep) {
        result.lost_ids.push_back(old_point.id);
        continue;
      }
      StatePoint point;
      point.uv = forward[i];
      point.id = old_point.id;
      point.age = old_point.age + 1;
      survived.push_back(point);
    }
  } else if (has_previous_image_) {
    for (const auto& point : previous_points_) result.lost_ids.push_back(point.id);
  }

  if (options_.detect_new_features &&
      static_cast<int>(survived.size()) < options_.max_features) {
    cv::Mat mask(gray.size(), CV_8UC1, cv::Scalar(255));
    if (options_.border_margin > 0) {
      const int m = options_.border_margin;
      if (2 * m < gray.cols && 2 * m < gray.rows) {
        mask(cv::Rect(0, 0, gray.cols, m)).setTo(0);
        mask(cv::Rect(0, gray.rows - m, gray.cols, m)).setTo(0);
        mask(cv::Rect(0, m, m, std::max(0, gray.rows - 2 * m))).setTo(0);
        mask(cv::Rect(gray.cols - m, m, m, std::max(0, gray.rows - 2 * m))).setTo(0);
      } else {
        mask.setTo(0);
      }
    }
    for (const auto& point : survived) {
      cv::circle(mask, point.uv, std::max(1, cvRound(options_.min_distance)),
                 cv::Scalar(0), -1, cv::LINE_AA);
    }

    const int wanted = options_.max_features - static_cast<int>(survived.size());
    std::vector<cv::Point2f> detected;
    cv::goodFeaturesToTrack(gray, detected, wanted, options_.quality_level,
                            options_.min_distance, mask, 3, false, 0.04);
    survived.reserve(survived.size() + detected.size());
    for (const auto& uv : detected) {
      if (!insideBorder(uv, gray.size(), options_.border_margin)) continue;
      StatePoint point;
      point.uv = uv;
      point.id = next_id_++;
      point.age = 1;
      survived.push_back(point);
      ++result.newly_detected;
    }
  }

  // ID order makes output independent of OpenCV's internal candidate ordering.
  std::sort(survived.begin(), survived.end(),
            [](const StatePoint& a, const StatePoint& b) { return a.id < b.id; });

  result.tracks.reserve(survived.size());
  for (const auto& point : survived) {
    VisualTrack track;
    track.id = point.id;
    track.uv = Eigen::Vector2d(point.uv.x, point.uv.y);
    track.previous_uv = track.uv;
    track.age = point.age;
    track.newly_detected = point.age == 1;
    if (point.age > 1) {
      const auto old = std::find_if(previous_points_.begin(), previous_points_.end(),
                                    [&](const StatePoint& p) { return p.id == point.id; });
      if (old != previous_points_.end()) {
        track.previous_uv = Eigen::Vector2d(old->uv.x, old->uv.y);
        track.newly_detected = false;
      }
    }
    result.tracks.push_back(track);
  }

  previous_gray_ = gray.clone();
  previous_points_ = survived;
  active_tracks_ = result.tracks;
  has_previous_image_ = true;

  if (is_keyframe && kf != kInvalidId) recordKeyframe(kf, stamp, result.tracks);
  return result;
}

void VisualTracker::recordKeyframe(KfId kf, Timestamp stamp,
                                   const std::vector<VisualTrack>& tracks) {
  // Re-processing a keyframe must replace, never duplicate, its observations.
  for (auto& entry : keyframe_history_) {
    auto& observations = entry.second;
    observations.erase(
        std::remove_if(observations.begin(), observations.end(),
                       [kf](const VisualObservation& obs) { return obs.kf == kf; }),
        observations.end());
  }
  for (const auto& track : tracks) {
    VisualObservation obs;
    obs.kf = kf;
    obs.uv = track.uv;
    obs.train = true;
    obs.weight = 1.0;
    obs.stamp = stamp;
    obs.has_stamp = std::isfinite(stamp);
    obs.track_age = track.age;
    keyframe_history_[track.id].push_back(obs);
  }
}

std::vector<VisualObservation> VisualTracker::toKeyframeObservations(
    KfId kf, const std::vector<VisualTrack>& tracks, bool train, double weight) {
  std::vector<VisualObservation> observations;
  observations.reserve(tracks.size());
  for (const auto& track : tracks) {
    VisualObservation obs;
    obs.kf = kf;
    obs.uv = track.uv;
    obs.train = train;
    obs.weight = weight;
    observations.push_back(obs);
  }
  return observations;
}

std::vector<VisualObservation> VisualTracker::currentKeyframeObservations(
    KfId kf, bool train, double weight) const {
  return toKeyframeObservations(kf, active_tracks_, train, weight);
}

std::vector<VisualLandmark> VisualTracker::exportVisualLandmarks(
    std::size_t min_keyframe_observations) const {
  std::vector<VisualLandmark> landmarks;
  landmarks.reserve(keyframe_history_.size());
  for (const auto& entry : keyframe_history_) {
    if (entry.second.size() < min_keyframe_observations) continue;
    VisualLandmark landmark;
    landmark.id = entry.first;
    landmark.p_w = Vector3d::Zero();
    landmark.optimize_position = true;
    // Zero is only a placeholder; triangulation/BA must set a finite position.
    landmark.valid = false;
    landmark.observations = entry.second;
    landmarks.push_back(std::move(landmark));
  }
  std::sort(landmarks.begin(), landmarks.end(),
            [](const VisualLandmark& a, const VisualLandmark& b) { return a.id < b.id; });
  return landmarks;
}

double evaluateReprojection(const Pose3d& T_wi, const Pose3d& T_ic,
                            const CameraModel& camera, const Vector3d& p_w,
                            const Vector2d& measured, Vector2d* residual) {
  if (residual != nullptr) residual->setConstant(kNaN);
  if (!p_w.allFinite() || !measured.allFinite()) return kNaN;
  const Pose3d T_cw = (T_wi * T_ic).inverse();
  const Vector3d p_c = T_cw * p_w;
  bool valid = false;
  const Vector2d predicted = camera.project(p_c, &valid);
  if (!valid || !predicted.allFinite()) return kNaN;
  const Vector2d r = predicted - measured;
  if (!r.allFinite()) return kNaN;
  if (residual != nullptr) *residual = r;
  return r.norm();
}

namespace {

bool triangulateImpl(const std::vector<Pose3d>& T_wi_poses, const Pose3d& T_ic,
                     const CameraModel& camera,
                     const std::vector<VisualObservation>& observations,
                     Vector3d* p_w, double* mean_error, double min_depth) {
  if (p_w == nullptr || observations.size() < 2 ||
      T_wi_poses.size() != observations.size() || !camera.valid() ||
      !T_ic.matrix().allFinite() || !(min_depth > kMinDepthEpsilon)) {
    return false;
  }

  const double inv_fx = 1.0 / camera.fx;
  const double inv_fy = 1.0 / camera.fy;
  Eigen::MatrixXd A(2 * observations.size(), 4);
  for (std::size_t i = 0; i < observations.size(); ++i) {
    if (!observations[i].uv.allFinite() || !T_wi_poses[i].matrix().allFinite()) {
      return false;
    }
    const Pose3d T_wc = T_wi_poses[i] * T_ic;
    const Matrix3d R_cw = T_wc.linear().transpose();
    const Vector3d t_cw = -R_cw * T_wc.translation();
    Eigen::Matrix<double, 3, 4> P;
    P.block<3, 3>(0, 0) = R_cw;
    P.block<3, 1>(0, 3) = t_cw;
    const double x = (observations[i].uv.x() - camera.cx) * inv_fx;
    const double y = (observations[i].uv.y() - camera.cy) * inv_fy;
    A.row(2 * i) = x * P.row(2) - P.row(0);
    A.row(2 * i + 1) = y * P.row(2) - P.row(1);
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
  const Eigen::Vector4d solution = svd.matrixV().col(3);
  if (std::abs(solution.w()) < 1e-12) return false;
  const Vector3d point = solution.head<3>() / solution.w();
  if (!point.allFinite()) return false;

  double error_sum = 0.0;
  for (std::size_t i = 0; i < observations.size(); ++i) {
    const Vector3d p_c = (T_wi_poses[i] * T_ic).inverse() * point;
    if (!p_c.allFinite() || p_c.z() < min_depth) return false;
    const double error = evaluateReprojection(T_wi_poses[i], T_ic, camera, point,
                                               observations[i].uv);
    if (!std::isfinite(error)) return false;
    error_sum += error;
  }

  *p_w = point;
  if (mean_error != nullptr) {
    *mean_error = error_sum / static_cast<double>(observations.size());
  }
  return true;
}

}  // namespace

bool analyzeTriangulationGeometry(const std::vector<Pose3d>& T_wi_poses,
                                  const Pose3d& T_ic, const CameraModel& camera,
                                  const Vector3d& p_w,
                                  TriangulationGeometry* geometry) {
  if (geometry == nullptr || T_wi_poses.size() < 2 || !p_w.allFinite() ||
      !T_ic.matrix().allFinite() || !camera.valid()) {
    return false;
  }
  Eigen::MatrixXd jacobian(2 * T_wi_poses.size(), 3);
  std::vector<Vector3d> centers;
  std::vector<Vector3d> rays;
  centers.reserve(T_wi_poses.size());
  rays.reserve(T_wi_poses.size());
  for (std::size_t i = 0; i < T_wi_poses.size(); ++i) {
    if (!T_wi_poses[i].matrix().allFinite()) return false;
    const Pose3d T_wc = T_wi_poses[i] * T_ic;
    const Matrix3d R_cw = T_wc.linear().transpose();
    const Vector3d center = T_wc.translation();
    const Vector3d p_c = R_cw * (p_w - center);
    if (!p_c.allFinite() || p_c.z() <= kMinDepthEpsilon) return false;
    const double x = p_c.x() / p_c.z();
    const double y = p_c.y() / p_c.z();
    Eigen::Matrix<double, 2, 3> d_normalized;
    d_normalized << 1.0 / p_c.z(), 0.0, -x / p_c.z(),
                    0.0, 1.0 / p_c.z(), -y / p_c.z();
    const Eigen::Matrix2d focal = Eigen::Vector2d(camera.fx, camera.fy).asDiagonal();
    jacobian.block<2, 3>(2 * i, 0) = focal * d_normalized * R_cw;
    const double ray_norm = (p_w - center).norm();
    if (!(ray_norm > kMinDepthEpsilon)) return false;
    centers.push_back(center);
    rays.push_back((p_w - center) / ray_norm);
  }

  const Matrix3d information = jacobian.transpose() * jacobian;
  Eigen::SelfAdjointEigenSolver<Matrix3d> eigen_solver(information);
  if (eigen_solver.info() != Eigen::Success) return false;
  const Vector3d eigenvalues = eigen_solver.eigenvalues();
  const double largest = eigenvalues.maxCoeff();
  const double smallest = eigenvalues.minCoeff();
  if (!(largest > 0.0) || !(smallest > largest * 1e-12)) {
    geometry->depth_sigma_1px_m = std::numeric_limits<double>::infinity();
  } else {
    const Vector3d inverse_eigenvalues = eigenvalues.cwiseInverse();
    const Matrix3d covariance = eigen_solver.eigenvectors() *
                                inverse_eigenvalues.asDiagonal() *
                                eigen_solver.eigenvectors().transpose();
    const double depth_variance = rays.front().dot(covariance * rays.front());
    if (!std::isfinite(depth_variance) || depth_variance < -1e-9) return false;
    geometry->depth_sigma_1px_m = std::sqrt(std::max(0.0, depth_variance));
  }
  geometry->baseline_m = (centers.front() - centers.back()).norm();
  const double cosine = std::clamp(rays.front().dot(rays.back()), -1.0, 1.0);
  constexpr double kRadToDeg = 57.2957795130823208768;
  geometry->angle_deg = std::acos(cosine) * kRadToDeg;
  return true;
}

bool triangulateLandmark(const std::vector<Pose3d>& T_wi_poses,
                         const Pose3d& T_ic, const CameraModel& camera,
                         const std::vector<VisualObservation>& observations,
                         Vector3d* p_w, double* mean_reprojection_error_px,
                         double min_camera_depth_m) {
  return triangulateImpl(T_wi_poses, T_ic, camera, observations, p_w,
                         mean_reprojection_error_px, min_camera_depth_m);
}

bool triangulateLandmark(const std::vector<KeyFrameState>& states,
                         const Pose3d& T_ic, const CameraModel& camera,
                         const std::vector<VisualObservation>& observations,
                         Vector3d* p_w, double* mean_reprojection_error_px,
                         double min_camera_depth_m) {
  if (observations.size() < 2) return false;
  std::unordered_map<KfId, Pose3d> poses;
  poses.reserve(states.size());
  for (const auto& state : states) {
    if (state.valid) poses[state.id] = state.T_wi;
  }
  return triangulateLandmark(poses, T_ic, camera, observations, p_w,
                             mean_reprojection_error_px, min_camera_depth_m);
}

bool triangulateLandmark(const std::unordered_map<KfId, Pose3d>& T_wi_by_kf,
                         const Pose3d& T_ic, const CameraModel& camera,
                         const std::vector<VisualObservation>& observations,
                         Vector3d* p_w, double* mean_reprojection_error_px,
                         double min_camera_depth_m) {
  if (observations.size() < 2) return false;
  std::vector<Pose3d> poses;
  poses.reserve(observations.size());
  for (const auto& observation : observations) {
    const auto it = T_wi_by_kf.find(observation.kf);
    if (it == T_wi_by_kf.end()) return false;
    poses.push_back(it->second);
  }
  return triangulateImpl(poses, T_ic, camera, observations, p_w,
                         mean_reprojection_error_px, min_camera_depth_m);
}

double evaluateReprojection(const std::vector<Pose3d>& T_wi_poses,
                            const Pose3d& T_ic, const CameraModel& camera,
                            const Vector3d& p_w,
                            const std::vector<VisualObservation>& observations,
                            double* mean_error_px) {
  if (mean_error_px != nullptr) *mean_error_px = kNaN;
  if (observations.empty() || T_wi_poses.size() != observations.size()) return kNaN;
  double squared_sum = 0.0;
  double error_sum = 0.0;
  for (std::size_t i = 0; i < observations.size(); ++i) {
    const double error = evaluateReprojection(
        T_wi_poses[i], T_ic, camera, p_w, observations[i].uv);
    if (!std::isfinite(error)) return kNaN;
    squared_sum += error * error;
    error_sum += error;
  }
  const double n = static_cast<double>(observations.size());
  if (mean_error_px != nullptr) *mean_error_px = error_sum / n;
  return std::sqrt(squared_sum / n);
}

}  // namespace super_livo_mapping_e
