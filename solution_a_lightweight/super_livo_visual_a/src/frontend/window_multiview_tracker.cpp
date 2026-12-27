#include "super_livo_visual_a/frontend/window_multiview_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <unordered_map>
#include <utility>

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace superlivo_a {
namespace {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat34 = Eigen::Matrix<double, 3, 4>;

constexpr double kPi = 3.14159265358979323846;

struct PoseState {
  // World-to-camera Rodrigues and camera-to-world translation. This is the
  // inverse of T_wc, chosen to match Ceres projection conventions.
  double rotation[3]{0.0, 0.0, 0.0};
  double translation[3]{0.0, 0.0, 0.0};
};

struct PosePriorResidual {
  PosePriorResidual(const Mat3& R_cw_prior, const Vec3& t_cw_prior,
                    double trans_weight, double rot_weight)
      : trans_weight_(trans_weight), rot_weight_(rot_weight) {
    const Eigen::AngleAxisd aa(R_cw_prior);
    const Vec3 r = aa.angle() * aa.axis();
    for (int i = 0; i < 3; ++i) rotation_[i] = r[i];
    for (int i = 0; i < 3; ++i) translation_[i] = t_cw_prior[i];
  }

  template <typename T>
  bool operator()(const T* const rotation, const T* const translation,
                  T* residual) const {
    T prior_r[3] = {T(rotation_[0]), T(rotation_[1]), T(rotation_[2])};
    T q_current[4], q_prior[4], q_delta[4];
    ceres::AngleAxisToQuaternion(rotation, q_current);
    ceres::AngleAxisToQuaternion(prior_r, q_prior);
    q_prior[1] = -q_prior[1];  // conjugate: prior inverse, w stays unchanged
    q_prior[2] = -q_prior[2];
    q_prior[3] = -q_prior[3];
    ceres::QuaternionProduct(q_current, q_prior, q_delta);
    T delta_angle_axis[3];
    ceres::QuaternionToAngleAxis(q_delta, delta_angle_axis);
    for (int i = 0; i < 3; ++i) {
      residual[i] = rot_weight_ * delta_angle_axis[i];
      residual[3 + i] = trans_weight_ * (translation[i] - T(translation_[i]));
    }
    return true;
  }

  static ceres::CostFunction* Create(const Mat3& R_prior, const Vec3& t_prior,
                                     double trans_weight, double rot_weight) {
    return new ceres::AutoDiffCostFunction<PosePriorResidual, 6, 3, 3>(
        new PosePriorResidual(R_prior, t_prior, trans_weight, rot_weight));
  }

  double rotation_[3];
  double translation_[3];
  double trans_weight_;
  double rot_weight_;
};

struct WorldResidual {
  WorldResidual(double fx, double fy, double cx, double cy, double u, double v,
                double weight)
      : fx_(fx), fy_(fy), cx_(cx), cy_(cy), u_(u), v_(v), weight_(weight) {}

  template <typename T>
  bool operator()(const T* const r, const T* const t, const T* const world,
                  T* out) const {
    T p[3];
    ceres::AngleAxisRotatePoint(r, world, p);
    p[0] += t[0];
    p[1] += t[1];
    p[2] += t[2];
    if (p[2] <= T(0.05)) return false;
    out[0] = weight_ * (T(fx_) * p[0] / p[2] + T(cx_) - T(u_));
    out[1] = weight_ * (T(fy_) * p[1] / p[2] + T(cy_) - T(v_));
    return true;
  }

  static ceres::CostFunction* Create(double fx, double fy, double cx, double cy,
                                     double u, double v, double weight) {
    return new ceres::AutoDiffCostFunction<WorldResidual, 2, 3, 3, 3>(
        new WorldResidual(fx, fy, cx, cy, u, v, weight));
  }

  double fx_, fy_, cx_, cy_, u_, v_, weight_;
};

struct MatchCandidate {
  int current_node{-1};
  int old_node{-1};
  double fb{0.0};
};

struct WorldPriorResidual {
  explicit WorldPriorResidual(const Vec3& p_prior, double weight)
      : weight_(weight) {
    for (int i = 0; i < 3; ++i) prior_[i] = p_prior[i];
  }

  template <typename T>
  bool operator()(const T* const world, T* residual) const {
    for (int i = 0; i < 3; ++i) {
      residual[i] = weight_ * (world[i] - T(prior_[i]));
    }
    return true;
  }

  static ceres::CostFunction* Create(const Vec3& p_prior, double weight) {
    return new ceres::AutoDiffCostFunction<WorldPriorResidual, 3, 3>(
        new WorldPriorResidual(p_prior, weight));
  }

  double prior_[3];
  double weight_;
};

PoseState poseStateFromTwc(const Eigen::Matrix4d& T_wc) {
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  PoseState state;
  const Eigen::AngleAxisd aa(T_cw.block<3, 3>(0, 0));
  const Vec3 r = aa.angle() * aa.axis();
  for (int i = 0; i < 3; ++i) {
    state.rotation[i] = r[i];
    state.translation[i] = T_cw(i, 3);
  }
  return state;
}

Eigen::Matrix4d twcFromPoseState(const PoseState& state) {
  Eigen::Matrix4d T_cw = Eigen::Matrix4d::Identity();
  double R[9];
  ceres::AngleAxisToRotationMatrix(state.rotation, R);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) T_cw(r, c) = R[r + 3 * c];
    T_cw(r, 3) = state.translation[r];
  }
  return T_cw.inverse();
}

double rotationDifferenceDeg(const Mat3& a, const Mat3& b) {
  const Eigen::AngleAxisd aa(a * b.transpose());
  return std::abs(aa.angle()) * 180.0 / kPi;
}

bool project(const Eigen::Matrix4d& T_wc, const Vec3& p_world,
             const Eigen::Matrix3d& K, cv::Point2f* uv) {
  const Vec3 p_cam = T_wc.block<3, 3>(0, 0).transpose() *
                     (p_world - T_wc.block<3, 1>(0, 3));
  if (p_cam.z() <= 0.1) return false;
  const Vec3 p = K * p_cam;
  uv->x = static_cast<float>(p.x() / p.z());
  uv->y = static_cast<float>(p.y() / p.z());
  return std::isfinite(uv->x) && std::isfinite(uv->y);
}

double reprojectionError(const Eigen::Matrix4d& T_wc, const Vec3& p_world,
                         const Eigen::Matrix3d& K, const WindowTrackObservation& obs) {
  cv::Point2f projected;
  if (!project(T_wc, p_world, K, &projected)) {
    return std::numeric_limits<double>::infinity();
  }
  return cv::norm(projected - cv::Point2f(obs.u, obs.v));
}

int nearestKeypoint(const std::vector<cv::Point2f>& points, const cv::Point2f& p,
                    double max_distance) {
  int best = -1;
  double best_sq = max_distance * max_distance;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double dx = points[i].x - p.x;
    const double dy = points[i].y - p.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 <= best_sq) {
      best_sq = d2;
      best = static_cast<int>(i);
    }
  }
  return best;
}

std::vector<cv::Point2f> detectKeypoints(const cv::Mat& gray, int max_features,
                                         double quality_level, double min_distance) {
  std::vector<cv::Point2f> points;
  if (gray.empty() || max_features <= 0) return points;
  cv::goodFeaturesToTrack(gray, points, max_features, quality_level, min_distance,
                          cv::noArray(), 3, false, 0.04);
  if (!points.empty()) {
    cv::cornerSubPix(gray, points, cv::Size(5, 5), cv::Size(-1, -1),
                     cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT,
                                      20, 0.01));
  }
  return points;
}

Mat34 projectionMatrix(const Eigen::Matrix4d& T_wc, const Eigen::Matrix3d& K) {
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  Mat34 P;
  P.topLeftCorner<3, 3>() = T_cw.block<3, 3>(0, 0);
  P.topRightCorner<3, 1>() = T_cw.block<3, 1>(0, 3);
  return K * P;
}

bool triangulatePair(const Eigen::Matrix4d& T_wc_a, const Eigen::Matrix4d& T_wc_b,
                     const Eigen::Matrix3d& K, const WindowTrackObservation& a,
                     const WindowTrackObservation& b, Vec3* p_world,
                     double* parallax_deg) {
  const Mat34 Pa = projectionMatrix(T_wc_a, K);
  const Mat34 Pb = projectionMatrix(T_wc_b, K);
  Eigen::Matrix4d A;
  A.row(0) = a.u * Pa.row(2) - Pa.row(0);
  A.row(1) = a.v * Pa.row(2) - Pa.row(1);
  A.row(2) = b.u * Pb.row(2) - Pb.row(0);
  A.row(3) = b.v * Pb.row(2) - Pb.row(1);
  Eigen::JacobiSVD<Eigen::Matrix4d> svd(A, Eigen::ComputeFullV);
  const Eigen::Vector4d X = svd.matrixV().col(3);
  if (std::abs(X.w()) < 1e-12) return false;
  *p_world = X.head<3>() / X.w();
  if (!p_world->allFinite()) return false;

  const auto cameraDepth = [&](const Eigen::Matrix4d& T_wc) {
    const Vec3 p_cam = T_wc.block<3, 3>(0, 0).transpose() *
                       (*p_world - T_wc.block<3, 1>(0, 3));
    return p_cam.z();
  };
  if (cameraDepth(T_wc_a) <= 0.1 || cameraDepth(T_wc_b) <= 0.1) return false;

  const Vec3 ca = T_wc_a.block<3, 1>(0, 3);
  const Vec3 cb = T_wc_b.block<3, 1>(0, 3);
  const Vec3 va = (ca - *p_world).normalized();
  const Vec3 vb = (cb - *p_world).normalized();
  const double cos_angle = std::clamp(va.dot(vb), -1.0, 1.0);
  *parallax_deg = std::acos(cos_angle) * 180.0 / kPi;
  return std::isfinite(*parallax_deg);
}

}  // namespace

WindowMultiviewTracker::WindowMultiviewTracker(WindowTrackerOptions options)
    : options_(std::move(options)) {
  options_.history_frames = std::max(1, options_.history_frames);
  options_.max_features = std::max(1, options_.max_features);
  options_.max_iterations = std::max(1, options_.max_iterations);
}

void WindowMultiviewTracker::reset() {
  history_.clear();
  tracks_.clear();
  next_window_id_ = 0;
}

WindowTrackerStats WindowMultiviewTracker::process(
    const WindowFrame& current, const std::vector<WindowSeed>& seeds,
    const Eigen::Matrix3d& K, Eigen::Matrix4d& T_wc_optimized) {
  WindowTrackerStats stats;
  stats.frames = static_cast<int>(history_.size()) + 1;
  stats.current_candidates = static_cast<int>(seeds.size());
  T_wc_optimized = current.T_wc_lio;
  if (!options_.enabled) {
    stats.message = "disabled";
    return stats;
  }
  if (current.gray.empty() || !current.T_wc_lio.allFinite() ||
      !K.allFinite() || K(0, 0) <= 0.0 || K(1, 1) <= 0.0) {
    stats.message = "invalid current frame, pose or intrinsics";
    return stats;
  }

  const auto match_start = std::chrono::steady_clock::now();
  WindowFrame stored = current;
  if (!stored.T_wc_estimate.allFinite()) stored.T_wc_estimate = stored.T_wc_lio;

  // Full-image independent detection. Existing KLT seeds are also retained so
  // their LiDAR associations are not lost merely because corner detection did
  // not return exactly the same pixel.
  stored.keypoints = detectKeypoints(stored.gray, options_.max_features,
                                     options_.quality_level, options_.min_distance);
  stats.current_detected = static_cast<int>(stored.keypoints.size());
  stored.has_lidar.assign(stored.keypoints.size(), 0);
  stored.lidar_world.assign(stored.keypoints.size(), Vec3::Zero());
  std::vector<unsigned char> seed_claimed(stored.keypoints.size(), 0);
  for (const auto& seed : seeds) {
    cv::Point2f p(seed.u, seed.v);
    int index = nearestKeypoint(stored.keypoints, p, options_.seed_merge_radius_px);
    if (index >= 0 && seed_claimed[index]) index = -1;
    if (index >= 0) seed_claimed[index] = 1;
    if (index < 0) {
      index = static_cast<int>(stored.keypoints.size());
      stored.keypoints.push_back(p);
      stored.has_lidar.push_back(0);
      stored.lidar_world.emplace_back(Vec3::Zero());
      seed_claimed.push_back(1);
    }
    if (seed.has_lidar_point && seed.p_world.allFinite() && !stored.has_lidar[index]) {
      stored.has_lidar[index] = 1;
      stored.lidar_world[index] = seed.p_world;
    }
  }

  history_.push_back(stored);
  const int remove_count = std::max(
      0, static_cast<int>(history_.size()) - options_.history_frames - 1);
  if (remove_count > 0) {
    history_.erase(history_.begin(), history_.begin() + remove_count);
  }
  const int current_index = static_cast<int>(history_.size()) - 1;

  // Keep historical pairwise edges inside the window. Their frame indices are
  // shifted by the rollout trim; observations outside the window are removed.
  std::vector<WindowTrack> shifted_tracks;
  shifted_tracks.reserve(tracks_.size());
  for (auto old_track : tracks_) {
    WindowTrack track;
    track.window_id = old_track.window_id;
    // Observations survive the roll; metric 3D points do not. A new current
    // seed can reattach scale after association.
    for (auto obs : old_track.observations) {
      obs.frame_index -= remove_count;
      if (obs.frame_index >= 0 && obs.frame_index < current_index) {
        track.observations.push_back(obs);
      }
    }
    if (!track.observations.empty()) shifted_tracks.push_back(std::move(track));
  }
  tracks_ = std::move(shifted_tracks);
  for (auto& frame : history_) frame.T_wc_estimate = frame.T_wc_lio;

  const int old_node_count = static_cast<int>(tracks_.size());
  const int current_point_count = static_cast<int>(history_.back().keypoints.size());
  for (int ki = 0; ki < current_point_count; ++ki) {
    WindowTrack track;
    track.window_id = static_cast<int>(next_window_id_++);
    track.observations.push_back({current_index, history_.back().keypoints[ki].x,
                                  history_.back().keypoints[ki].y, ki});
    if (ki < static_cast<int>(history_.back().has_lidar.size()) &&
        history_.back().has_lidar[ki]) {
      track.has_lidar_point = true;
      track.p_world = history_.back().lidar_world[ki];
      track.lidar_frame = current_index;
    }
    tracks_.push_back(std::move(track));
  }

  std::vector<MatchCandidate> candidates;
  const cv::Size lk_window(options_.lk_window, options_.lk_window);
  for (int h = 0; h < current_index; ++h) {
    const WindowFrame& old_frame = history_[h];
    if (old_frame.gray.size() != stored.gray.size()) continue;

    const std::vector<cv::Point2f> current_points = history_.back().keypoints;
    std::vector<cv::Point2f> old_predictions = current_points;
    const Eigen::Matrix4d T_wc_current = history_.back().T_wc_lio;
    const Eigen::Matrix4d T_cw_old = old_frame.T_wc_lio.inverse();
    const Mat3 R_cw_old = T_cw_old.block<3, 3>(0, 0);
    const Mat3 R_wc_current = T_wc_current.block<3, 3>(0, 0);
    for (int ci = 0; ci < current_point_count; ++ci) {
      bool predicted = false;
      if (ci < static_cast<int>(history_.back().has_lidar.size()) &&
          history_.back().has_lidar[ci]) {
        cv::Point2f uv;
        if (project(old_frame.T_wc_lio, history_.back().lidar_world[ci], K, &uv)) {
          old_predictions[ci] = uv;
          predicted = true;
        }
      }
      if (!predicted) {
        // Translation-free rotational initialization for unmatched-depth points.
        const Vec3 ray_c(
            (current_points[ci].x - K(0, 2)) / K(0, 0),
            (current_points[ci].y - K(1, 2)) / K(1, 1), 1.0);
        const Vec3 r = R_cw_old * R_wc_current * ray_c;
        if (r.z() > 0.1) {
          old_predictions[ci].x = static_cast<float>(K(0, 0) * r.x() / r.z() + K(0, 2));
          old_predictions[ci].y = static_cast<float>(K(1, 1) * r.y() / r.z() + K(1, 2));
        }
      }
    }
    std::vector<cv::Point2f> old_result = old_predictions;
    std::vector<uchar> current_to_old_status;
    std::vector<float> current_to_old_error;
    cv::calcOpticalFlowPyrLK(stored.gray, old_frame.gray, current_points, old_result,
                             current_to_old_status, current_to_old_error,
                             lk_window, options_.lk_levels,
                             cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS,
                                              30, 0.01),
                             cv::OPTFLOW_USE_INITIAL_FLOW, 1e-4);

    std::vector<cv::Point2f> current_result = current_points;
    std::vector<uchar> old_to_current_status;
    std::vector<float> old_to_current_error;
    cv::calcOpticalFlowPyrLK(old_frame.gray, stored.gray, old_result, current_result,
                             old_to_current_status, old_to_current_error,
                             lk_window, options_.lk_levels,
                             cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS,
                                              30, 0.01),
                             cv::OPTFLOW_USE_INITIAL_FLOW, 1e-4);

    for (int ci = 0; ci < current_point_count; ++ci) {
      if (!current_to_old_status[ci] || !old_to_current_status[ci]) continue;
      const cv::Point2f& old_uv = old_result[ci];
      const cv::Point2f& roundtrip = current_result[ci];
      const double fb = cv::norm(roundtrip - current_points[ci]);
      if (!std::isfinite(fb) || fb > options_.fb_threshold) continue;
      if (old_uv.x < 0 || old_uv.y < 0 || old_uv.x >= stored.gray.cols ||
          old_uv.y >= stored.gray.rows) {
        continue;
      }

      const auto& current_node = tracks_[old_node_count + ci];
      if (current_node.has_lidar_point) {
        cv::Point2f prediction;
        if (!project(old_frame.T_wc_lio, current_node.p_world, K, &prediction) ||
            cv::norm(prediction - old_uv) > options_.max_lk_lio_prediction_error_px) {
          ++stats.rejected_reproj;
          continue;
        }
      }
      int old_node = -1;
      double best_distance_sq = options_.feature_association_radius_px *
                                options_.feature_association_radius_px;
      for (int ti = 0; ti < old_node_count; ++ti) {
        for (const auto& obs : tracks_[ti].observations) {
          if (obs.frame_index != h) continue;
          const double dx = obs.u - old_uv.x;
          const double dy = obs.v - old_uv.y;
          const double d2 = dx * dx + dy * dy;
          if (d2 <= best_distance_sq) {
            best_distance_sq = d2;
            old_node = ti;
          }
        }
      }
      if (old_node < 0) {
        old_node = static_cast<int>(tracks_.size());
        WindowTrack old_track;
        old_track.window_id = static_cast<int>(next_window_id_++);
        old_track.lidar_frame = -1;
        old_track.observations.push_back(
            {h, old_uv.x, old_uv.y,
             nearestKeypoint(old_frame.keypoints, old_uv,
                             options_.feature_association_radius_px)});
        tracks_.push_back(std::move(old_track));
      }
      candidates.push_back({old_node_count + ci, old_node, fb});
      ++stats.pairwise_matches;
    }
  }

  const int node_count = static_cast<int>(tracks_.size());
  std::vector<int> parent(node_count);
  std::vector<int> rank(node_count, 0);
  std::vector<std::uint32_t> frame_mask(node_count, 0);
  std::iota(parent.begin(), parent.end(), 0);
  auto find_root = [&](int x) {
    while (parent[x] != x) {
      parent[x] = parent[parent[x]];
      x = parent[x];
    }
    return x;
  };
  for (int i = 0; i < node_count; ++i) {
    for (const auto& obs : tracks_[i].observations) {
      if (obs.frame_index >= 0 && obs.frame_index < 32) {
        frame_mask[i] |= (1u << obs.frame_index);
      }
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const MatchCandidate& a, const MatchCandidate& b) { return a.fb < b.fb; });
  for (const auto& edge : candidates) {
    int a = find_root(edge.current_node);
    int b = find_root(edge.old_node);
    if (a == b) continue;
    if ((frame_mask[a] & frame_mask[b]) != 0) {
      ++stats.duplicate_observations_dropped;
      continue;
    }
    if (rank[a] < rank[b]) std::swap(a, b);
    parent[b] = a;
    frame_mask[a] |= frame_mask[b];
    if (rank[a] == rank[b]) ++rank[a];
    ++stats.feature_associations;
  }

  std::vector<std::vector<int>> members(node_count);
  for (int i = 0; i < node_count; ++i) members[find_root(i)].push_back(i);
  std::vector<WindowTrack> merged;
  for (const auto& group : members) {
    if (group.empty()) continue;
    WindowTrack track;
    track.window_id = std::numeric_limits<int>::max();
    for (int ni : group) {
      const auto& source = tracks_[ni];
      track.window_id = std::min(track.window_id, source.window_id);
      track.observations.insert(track.observations.end(), source.observations.begin(),
                                source.observations.end());
      // Metric scale is attached only to a directly associated current-frame
      // seed. Old world points are not carried as fresh LiDAR measurements:
      // after rolling, their frame index and depth source may be stale.
      if (source.has_lidar_point && source.lidar_frame == current_index) {
        track.has_lidar_point = true;
        track.p_world = source.p_world;
        track.lidar_frame = current_index;
        track.triangulated = source.triangulated;
      }
    }
    std::sort(track.observations.begin(), track.observations.end(),
              [](const WindowTrackObservation& a, const WindowTrackObservation& b) {
                return a.frame_index < b.frame_index;
              });
    for (std::size_t oi = 1; oi < track.observations.size(); ++oi) {
      if (track.observations[oi - 1].frame_index == track.observations[oi].frame_index) {
        track.ambiguous = true;
        break;
      }
    }
    track.observations.erase(
        std::unique(track.observations.begin(), track.observations.end(),
                    [](const WindowTrackObservation& a, const WindowTrackObservation& b) {
                      return a.frame_index == b.frame_index;
                    }),
        track.observations.end());
    merged.push_back(std::move(track));
  }
  tracks_ = std::move(merged);

  stats.tracks = static_cast<int>(tracks_.size());
  int lidar_tracks = 0;
  for (const auto& track : tracks_) {
    stats.observations += static_cast<int>(track.observations.size());
    if (track.observations.size() >= 2) ++stats.tracks_with_current_and_history;
    if (!track.ambiguous && track.has_lidar_point && track.p_world.allFinite()) ++lidar_tracks;
  }
  stats.lidar_initialized = lidar_tracks;
  stats.frames = static_cast<int>(history_.size());
  stats.match_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - match_start).count();

  if (lidar_tracks < options_.min_lidar_tracks_for_free_pose) {
    stats.message = "not enough LiDAR-initialized tracks";
    return stats;
  }

  const auto triangulate_start = std::chrono::steady_clock::now();
  for (auto& track : tracks_) {
    if (!options_.enable_triangulation) break;
    if (track.ambiguous) continue;
    if (track.has_lidar_point || track.observations.size() < 2) continue;
    double best_parallax = 0.0;
    int best_inliers = 0;
    double best_error_sum = std::numeric_limits<double>::infinity();
    Vec3 best_world = Vec3::Zero();
    for (std::size_t i = 0; i < track.observations.size(); ++i) {
      const auto& a = track.observations[i];
      if (a.frame_index < 0 || a.frame_index >= current_index) continue;
      for (std::size_t j = i + 1; j < track.observations.size(); ++j) {
        const auto& b = track.observations[j];
        if (b.frame_index < 0 || b.frame_index > current_index) continue;
        Vec3 world;
        double parallax = 0.0;
        if (!triangulatePair(history_[a.frame_index].T_wc_estimate,
                             history_[b.frame_index].T_wc_estimate, K, a, b,
                             &world, &parallax)) {
          continue;
        }
        if (parallax < options_.min_triangulation_parallax_deg) continue;
        int inliers = 0;
        double error_sum = 0.0;
        for (const auto& obs : track.observations) {
          if (obs.frame_index < 0 || obs.frame_index > current_index) continue;
          const double error = reprojectionError(
              history_[obs.frame_index].T_wc_estimate, world, K, obs);
          if (error <= options_.triangulation_reproj_error_px) {
            ++inliers;
            error_sum += error;
          }
        }
        if (inliers < 2) continue;
        if (inliers > best_inliers ||
            (inliers == best_inliers && error_sum < best_error_sum) ||
            (inliers == best_inliers && std::abs(error_sum - best_error_sum) < 1e-9 &&
             parallax > best_parallax)) {
          best_inliers = inliers;
          best_error_sum = error_sum;
          best_parallax = parallax;
          best_world = world;
        }
      }
    }
    if (best_inliers >= 2 && best_world.allFinite()) {
      track.has_lidar_point = true;  // BA has a 3D initializer; not a LiDAR measurement.
      track.triangulated = true;
      track.p_world = best_world;
      track.lidar_frame = -1;
      ++stats.triangulated;
    }
  }
  stats.triangulate_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - triangulate_start).count();

  WindowTrackerStats optimize_stats = optimize(K);
  optimize_stats.frames = stats.frames;
  optimize_stats.current_candidates = stats.current_candidates;
  optimize_stats.current_detected = stats.current_detected;
  optimize_stats.pairwise_matches = stats.pairwise_matches;
  optimize_stats.feature_associations = stats.feature_associations;
  optimize_stats.duplicate_observations_dropped = stats.duplicate_observations_dropped;
  optimize_stats.tracks = stats.tracks;
  optimize_stats.tracks_with_current_and_history = stats.tracks_with_current_and_history;
  optimize_stats.observations = stats.observations;
  optimize_stats.lidar_initialized = stats.lidar_initialized;
  optimize_stats.triangulated = stats.triangulated;
  optimize_stats.match_ms = stats.match_ms;
  optimize_stats.triangulate_ms = stats.triangulate_ms;
  if (optimize_stats.solved && optimize_stats.message == "ok") {
    T_wc_optimized = history_.back().T_wc_estimate;
  }
  return optimize_stats;
}

WindowTrackerStats WindowMultiviewTracker::optimize(const Eigen::Matrix3d& K) {
  WindowTrackerStats stats;
  stats.frames = static_cast<int>(history_.size());
  const int current_index = static_cast<int>(history_.size()) - 1;
  if (current_index < 0) {
    stats.message = "empty window";
    return stats;
  }

  int metric_tracks = 0;
  for (const auto& track : tracks_) {
    if (!track.ambiguous && track.has_lidar_point && track.p_world.allFinite()) ++metric_tracks;
  }
  if (metric_tracks < options_.min_lidar_tracks_for_free_pose) {
    stats.message = "not enough LiDAR-initialized tracks";
    return stats;
  }

  const auto opt_start = std::chrono::steady_clock::now();
  std::vector<PoseState> poses(history_.size());
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (!history_[i].T_wc_estimate.allFinite()) {
      history_[i].T_wc_estimate = history_[i].T_wc_lio;
    }
    poses[i] = poseStateFromTwc(history_[i].T_wc_estimate);
  }

  double initial_squared = 0.0;
  double initial_current_squared = 0.0;
  double initial_history_squared = 0.0;
  int initial_count = 0;
  int initial_current_count = 0;
  int initial_history_count = 0;
  for (int ti = 0; ti < static_cast<int>(tracks_.size()); ++ti) {
    const auto& track = tracks_[ti];
    if (track.ambiguous || !track.has_lidar_point || !track.p_world.allFinite()) continue;
    for (const auto& obs : track.observations) {
      if (obs.frame_index < 0 || obs.frame_index > current_index) continue;
      cv::Point2f uv;
      if (!project(history_[obs.frame_index].T_wc_estimate, track.p_world, K, &uv)) {
        continue;
      }
      const double dx = uv.x - obs.u;
      const double dy = uv.y - obs.v;
      const double squared = dx * dx + dy * dy;
      initial_squared += squared;
      ++initial_count;
      if (obs.frame_index == current_index) {
        initial_current_squared += squared;
        ++initial_current_count;
      } else {
        initial_history_squared += squared;
        ++initial_history_count;
      }
    }
  }
  stats.initial_rmse_px = initial_count ? std::sqrt(initial_squared / initial_count) : 0.0;
  stats.initial_current_rmse_px = initial_current_count
      ? std::sqrt(initial_current_squared / initial_current_count) : 0.0;
  stats.initial_history_rmse_px = initial_history_count
      ? std::sqrt(initial_history_squared / initial_history_count) : 0.0;

  struct ObservationUse {
    int track_index{-1};
    int observation_index{-1};
  };
  std::vector<std::vector<int>> accepted_indices(tracks_.size());
  std::vector<unsigned char> whole_track_holdout(tracks_.size(), 0);
  std::vector<ObservationUse> used_observations;
  std::vector<ObservationUse> observation_holdout;
  std::vector<ObservationUse> track_holdout;
  int optimized_points = 0;
  double initial_accepted_squared = 0.0;
  double initial_holdout_squared = 0.0;
  double initial_track_holdout_squared = 0.0;
  int initial_accepted_count = 0;
  int initial_holdout_count = 0;
  int initial_track_holdout_count = 0;

  for (int ti = 0; ti < static_cast<int>(tracks_.size()); ++ti) {
    const auto& track = tracks_[ti];
    if (track.ambiguous || !track.has_lidar_point || !track.p_world.allFinite()) continue;
    bool current_accepted = false;
    for (int oi = 0; oi < static_cast<int>(track.observations.size()); ++oi) {
      const auto& obs = track.observations[oi];
      if (obs.frame_index < 0 || obs.frame_index > current_index) continue;
      const double error = reprojectionError(
          history_[obs.frame_index].T_wc_estimate, track.p_world, K, obs);
      if (!std::isfinite(error) || error > options_.max_initial_reproj_error_px) {
        ++stats.rejected_reproj;
        continue;
      }
      accepted_indices[ti].push_back(oi);
      if (obs.frame_index == current_index) current_accepted = true;
    }
    if (accepted_indices[ti].size() < 2 || !current_accepted) continue;

    whole_track_holdout[ti] = options_.holdout_modulo > 0 &&
                              track.window_id % options_.holdout_modulo == 0 &&
                              accepted_indices[ti].size() >= 3;
    if (whole_track_holdout[ti]) {
      ++stats.track_holdout_tracks;
      for (int oi : accepted_indices[ti]) {
        const auto& obs = track.observations[oi];
        const double error = reprojectionError(
            history_[obs.frame_index].T_wc_estimate, track.p_world, K, obs);
        track_holdout.push_back({ti, oi});
        initial_track_holdout_squared += error * error;
        ++initial_track_holdout_count;
      }
      continue;
    }

    bool any_used = false;
    int history_counter = 0;
    for (int oi : accepted_indices[ti]) {
      const auto& obs = track.observations[oi];
      const double error = reprojectionError(
          history_[obs.frame_index].T_wc_estimate, track.p_world, K, obs);
      const bool is_current = obs.frame_index == current_index;
      const bool holdout = options_.holdout_modulo > 0 && !is_current &&
                           (history_counter++ % options_.holdout_modulo ==
                            options_.holdout_modulo - 1);
      if (holdout) {
        observation_holdout.push_back({ti, oi});
        initial_holdout_squared += error * error;
        ++initial_holdout_count;
      } else {
        used_observations.push_back({ti, oi});
        initial_accepted_squared += error * error;
        ++initial_accepted_count;
        any_used = true;
      }
    }
    if (any_used) ++optimized_points;
  }
  stats.initial_accepted_rmse_px = initial_accepted_count
      ? std::sqrt(initial_accepted_squared / initial_accepted_count) : 0.0;
  stats.initial_holdout_rmse_px = initial_holdout_count
      ? std::sqrt(initial_holdout_squared / initial_holdout_count) : 0.0;
  stats.initial_track_holdout_rmse_px = initial_track_holdout_count
      ? std::sqrt(initial_track_holdout_squared / initial_track_holdout_count) : 0.0;
  stats.observation_holdout_count = initial_holdout_count;
  stats.track_holdout_observations = initial_track_holdout_count;

  if (optimized_points < options_.min_tracks_for_ba) {
    stats.message = "not enough multi-view LiDAR tracks";
    return stats;
  }

  std::vector<Vec3> worlds(tracks_.size());
  for (std::size_t i = 0; i < tracks_.size(); ++i) worlds[i] = tracks_[i].p_world;

  ceres::Problem problem;
  ceres::LossFunction* loss = new ceres::HuberLoss(options_.huber_delta_px);
  const double fx = K(0, 0), fy = K(1, 1), cx = K(0, 2), cy = K(1, 2);
  const double focal_weight = 1.0 / std::max(0.2, options_.focal_prior_sigma_px);
  for (const auto& use : used_observations) {
    const auto& obs = tracks_[use.track_index].observations[use.observation_index];
    auto* cost = WorldResidual::Create(fx, fy, cx, cy, obs.u, obs.v, focal_weight);
    problem.AddResidualBlock(cost, loss, poses[obs.frame_index].rotation,
                             poses[obs.frame_index].translation,
                             worlds[use.track_index].data());
    ++stats.accepted_observations;
  }
  for (int ti = 0; ti < static_cast<int>(tracks_.size()); ++ti) {
    if (accepted_indices[ti].empty() || whole_track_holdout[ti]) continue;
    const auto& track = tracks_[ti];
    if (!track.triangulated && track.lidar_frame >= 0) {
      auto* prior = WorldPriorResidual::Create(
          track.p_world, 1.0 / std::max(0.01, options_.lidar_point_prior_sigma_m));
      problem.AddResidualBlock(prior, nullptr, worlds[ti].data());
    }
  }
  for (int i = 0; i <= current_index; ++i) {
    const Eigen::Matrix4d T_cw = history_[i].T_wc_lio.inverse();
    const bool is_current = i == current_index;
    const double sigma_t = std::max(
        1e-4, is_current ? options_.current_prior_sigma_trans_m
                         : options_.history_prior_sigma_trans_m);
    const double sigma_r = std::max(
        1e-4, (is_current ? options_.current_prior_sigma_rot_deg
                          : options_.history_prior_sigma_rot_deg) * kPi / 180.0);
    auto* prior = PosePriorResidual::Create(
        T_cw.block<3, 3>(0, 0), T_cw.block<3, 1>(0, 3),
        1.0 / sigma_t, 1.0 / sigma_r);
    problem.AddResidualBlock(prior, nullptr, poses[i].rotation, poses[i].translation);
  }

  ceres::Solver::Options solver_options;
  solver_options.max_num_iterations = options_.max_iterations;
  solver_options.linear_solver_type = ceres::DENSE_SCHUR;
  solver_options.num_threads = 1;
  solver_options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(solver_options, &problem, &summary);

  stats.optimize_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - opt_start).count();
  stats.iterations = static_cast<int>(summary.iterations.size());
  stats.solved = summary.termination_type == ceres::CONVERGENCE ||
                 summary.termination_type == ceres::USER_SUCCESS ||
                 (summary.termination_type == ceres::NO_CONVERGENCE &&
                  summary.final_cost < summary.initial_cost * 0.95);
  stats.optimized_points = optimized_points;
  stats.optimized_poses = current_index + 1;
  if (!stats.solved) {
    stats.message = summary.BriefReport();
    return stats;
  }

  std::vector<Eigen::Matrix4d> optimized_wc(history_.size());
  for (int i = 0; i <= current_index; ++i) {
    optimized_wc[i] = twcFromPoseState(poses[i]);
    if (!optimized_wc[i].allFinite()) {
      stats.message = "non-finite optimized state";
      return stats;
    }
  }

  const Eigen::Matrix4d& T_current_lio = history_[current_index].T_wc_lio;
  const Vec3 current_delta = optimized_wc[current_index].block<3, 1>(0, 3) -
                             T_current_lio.block<3, 1>(0, 3);
  stats.current_prior_shift_trans_m = current_delta.norm();
  stats.current_prior_shift_rot_deg = rotationDifferenceDeg(
      optimized_wc[current_index].block<3, 3>(0, 0),
      T_current_lio.block<3, 3>(0, 0));
  for (int i = 0; i < current_index; ++i) {
    const double dt = (optimized_wc[i].block<3, 1>(0, 3) -
                       history_[i].T_wc_lio.block<3, 1>(0, 3)).norm();
    const double dr = rotationDifferenceDeg(
        optimized_wc[i].block<3, 3>(0, 0), history_[i].T_wc_lio.block<3, 3>(0, 0));
    stats.max_history_prior_shift_trans_m =
        std::max(stats.max_history_prior_shift_trans_m, dt);
    stats.max_history_prior_shift_rot_deg =
        std::max(stats.max_history_prior_shift_rot_deg, dr);
  }

  double final_accepted_squared = 0.0;
  double final_holdout_squared = 0.0;
  double final_track_holdout_squared = 0.0;
  int final_accepted_count = 0;
  int final_holdout_count = 0;
  int final_track_holdout_count = 0;
  for (const auto& use : used_observations) {
    const auto& obs = tracks_[use.track_index].observations[use.observation_index];
    const double error = reprojectionError(
        optimized_wc[obs.frame_index], worlds[use.track_index], K, obs);
    if (std::isfinite(error)) {
      final_accepted_squared += error * error;
      ++final_accepted_count;
    }
  }
  for (const auto& use : observation_holdout) {
    const auto& obs = tracks_[use.track_index].observations[use.observation_index];
    const double error = reprojectionError(
        optimized_wc[obs.frame_index], worlds[use.track_index], K, obs);
    if (std::isfinite(error)) {
      final_holdout_squared += error * error;
      ++final_holdout_count;
    }
  }
  for (const auto& use : track_holdout) {
    const auto& track = tracks_[use.track_index];
    const auto& obs = track.observations[use.observation_index];
    // This point was not optimized and has no world prior in the problem.
    const double error = reprojectionError(
        optimized_wc[obs.frame_index], track.p_world, K, obs);
    if (std::isfinite(error)) {
      final_track_holdout_squared += error * error;
      ++final_track_holdout_count;
    }
  }
  stats.final_rmse_px = final_accepted_count
      ? std::sqrt(final_accepted_squared / final_accepted_count) : 0.0;
  stats.final_holdout_rmse_px = final_holdout_count
      ? std::sqrt(final_holdout_squared / final_holdout_count) : 0.0;
  stats.final_track_holdout_rmse_px = final_track_holdout_count
      ? std::sqrt(final_track_holdout_squared / final_track_holdout_count) : 0.0;
  stats.holdout_observations = final_holdout_count + final_track_holdout_count;
  stats.observation_holdout_count = final_holdout_count;
  stats.track_holdout_observations = final_track_holdout_count;

  bool exceeds_bound =
      stats.current_prior_shift_trans_m > options_.max_current_translation_correction_m ||
      stats.current_prior_shift_rot_deg > options_.max_current_rotation_correction_deg ||
      stats.max_history_prior_shift_trans_m > options_.max_history_translation_correction_m ||
      stats.max_history_prior_shift_rot_deg > options_.max_history_rotation_correction_deg;
  if (exceeds_bound) {
    stats.message = "pose correction exceeds safety bound; prior retained";
    return stats;
  }

  for (int i = 0; i <= current_index; ++i) {
    history_[i].T_wc_estimate = optimized_wc[i];
  }
  for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
    if (!tracks_[ti].has_lidar_point) continue;
    tracks_[ti].p_world = worlds[ti];
  }
  stats.message = "ok";
  return stats;
}

}  // namespace superlivo_a
