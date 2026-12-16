#include "super_livo_mapping_e/frontend/metric_depth_prior.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <unordered_map>
#include <utility>

namespace super_livo_mapping_e {
namespace {

struct PixelPoint {
  Vector2d uv{Vector2d::Zero()};
  double depth_m{0.0};
};

struct PixelCloud {
  std::vector<PixelPoint> points;
  std::unordered_map<std::int64_t, std::vector<std::size_t>> buckets;
};

std::int64_t pixelCellKey(int x, int y) {
  return (static_cast<std::int64_t>(x) << 32) |
         static_cast<std::uint32_t>(y);
}

struct ViewHypothesis {
  KfId kf{kInvalidId};
  double depth_m{0.0};
  int support{0};
  double median_pixel_distance_px{0.0};
  Vector3d p_w{Vector3d::Zero()};
};

Vector3d cameraRayToWorld(const KeyFrameState& state, const Calibration& cal,
                          const Vector2d& uv, double z) {
  const double x = (uv.x() - cal.camera.cx) / cal.camera.fx;
  const double y = (uv.y() - cal.camera.cy) / cal.camera.fy;
  return state.T_wi * (cal.T_ic * Vector3d(x * z, y * z, z));
}

double median(std::vector<double> values) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  const double upper = values[mid];
  if (values.size() % 2 != 0) return upper;
  const double lower = *std::max_element(values.begin(), values.begin() + mid);
  return 0.5 * (lower + upper);
}

// Exact local scan-line search. Real windows contain about 1.3M source points
// and only a few thousand training observations; no spatial reduction is used.
// A candidate scan is selected by projection, not by voxel/downsampled map.
bool depthAtObservation(const PixelCloud& cloud,
                        const Vector2d& uv,
                        const MetricDepthPriorOptions& options,
                        double* depth, int* support,
                        double* median_distance) {
  struct Candidate {
    double depth;
    double distance;
  };
  std::vector<Candidate> candidates;
  const double r2 = options.pixel_radius_px * options.pixel_radius_px;
  const int radius = static_cast<int>(std::ceil(options.pixel_radius_px));
  const int cx = static_cast<int>(std::floor(uv.x()));
  const int cy = static_cast<int>(std::floor(uv.y()));
  for (int x = cx - radius; x <= cx + radius; ++x) {
    for (int y = cy - radius; y <= cy + radius; ++y) {
      const auto bucket = cloud.buckets.find(pixelCellKey(x, y));
      if (bucket == cloud.buckets.end()) continue;
      for (const std::size_t index : bucket->second) {
        const auto& p = cloud.points[index];
        const double dx = p.uv.x() - uv.x();
        const double dy = p.uv.y() - uv.y();
        const double d2 = dx * dx + dy * dy;
        if (d2 > r2) continue;
        candidates.push_back({p.depth_m, std::sqrt(d2)});
      }
    }
  }
  // Match cKDTree.query(k=16, distance_upper_bound=3): at most 16 nearest
  // neighbors participate in the local depth-consensus search.
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.distance != b.distance) return a.distance < b.distance;
              return a.depth < b.depth;
            });
  if (options.neighbor_count > 0 &&
      candidates.size() > static_cast<std::size_t>(options.neighbor_count)) {
    candidates.resize(static_cast<std::size_t>(options.neighbor_count));
  }
  *support = 0;
  if (candidates.empty()) return false;
  if (static_cast<int>(candidates.size()) < options.min_local_points) {
    *support = static_cast<int>(candidates.size());
    return false;
  }

  bool found = false;
  std::size_t best_support = 0;
  double best_median_distance = std::numeric_limits<double>::infinity();
  double best_depth = 0.0;
  for (const auto& center : candidates) {
    std::vector<Candidate> cluster;
    for (const auto& candidate : candidates) {
      const double tolerance = options.depth_cluster_abs_m +
          options.depth_cluster_rel * std::abs(center.depth);
      if (std::abs(candidate.depth - center.depth) <= tolerance)
        cluster.push_back(candidate);
    }
    if (cluster.size() < static_cast<std::size_t>(options.min_local_points)) continue;
    std::vector<double> depths, distances;
    depths.reserve(cluster.size());
    distances.reserve(cluster.size());
    for (const auto& c : cluster) {
      depths.push_back(c.depth);
      distances.push_back(c.distance);
    }
    const double candidate_depth = median(depths);
    const double candidate_distance = median(distances);
    if (!found || cluster.size() > best_support ||
        (cluster.size() == best_support && candidate_distance < best_median_distance)) {
      found = true;
      best_support = cluster.size();
      best_median_distance = candidate_distance;
      best_depth = candidate_depth;
    }
  }
  if (!found) return false;
  *depth = best_depth;
  *support = static_cast<int>(best_support);
  *median_distance = best_median_distance;
  return true;
}

}  // namespace

MetricDepthPriorReport attachMetricDepthPriors(
    BaInput* input, const Dataset& dataset,
    const TrajectoryEvaluator& initial_trajectory, const Calibration& cal,
    const MetricDepthPriorOptions& options) {
  MetricDepthPriorReport report;
  report.options = options;
  if (input == nullptr) throw std::runtime_error("metric-depth input is null");
  if (!cal.camera.valid()) throw std::runtime_error("metric-depth prior requires valid camera intrinsics");
  if (!(options.pixel_radius_px > 0.0) || options.min_local_points < 1 ||
      options.multiview_abs_m < 0.0 || options.multiview_rel < 0.0 ||
      options.sigma_floor_m <= 0.0 || options.sigma_rel < 0.0)
    throw std::runtime_error("invalid metric-depth association options");

  std::unordered_map<KfId, const KeyFrameState*> states;
  for (const auto& state : input->states) states[state.id] = &state;
  std::map<KfId, PixelCloud> clouds;
  report.source_scans = dataset.scans.size();
  report.bag_path = dataset.bag_path;
  if (!dataset.scans.empty()) {
    report.first_scan_stamp = dataset.scans.front().header_stamp;
    report.last_scan_stamp = dataset.scans.back().header_stamp;
  }

  // Clear previous associations even if this run accepts no new landmarks.
  for (auto& lm : input->landmarks) {
    if (lm.has_metric_depth_prior) ++report.preexisting_priors_replaced;
    lm.has_metric_depth_prior = false;
    lm.metric_depth_kf = kInvalidId;
    lm.metric_depth_m = 0.0;
    lm.metric_depth_sigma_m = 1.0;
  }

  for (const RawScan& scan : dataset.scans) {
    for (const LidarPoint& point : scan.points) {
      ++report.source_points;
      if (!point.p_l.allFinite()) {
        ++report.nonfinite_rejected_points;
        continue;
      }
      const double range = point.p_l.norm();
      if (!std::isfinite(range) || range < options.min_lidar_range_m ||
          range > options.max_lidar_range_m) {
        ++report.range_rejected_points;
        continue;
      }
      Pose3d T_wi;
      const auto status = initial_trajectory.query(point.stamp, &T_wi);
      if (status != TrajectoryQueryStatus::kOk) {
        ++report.trajectory_rejected_points;
        if (status == TrajectoryQueryStatus::kBeforeStart)
          ++report.trajectory_before_start_points;
        else if (status == TrajectoryQueryStatus::kAfterEnd)
          ++report.trajectory_after_end_points;
        else if (status == TrajectoryQueryStatus::kGap)
          ++report.trajectory_gap_points;
        else
          ++report.trajectory_other_failure_points;
        continue;
      }
      const Vector3d p_w = T_wi * (cal.T_il * point.p_l);
      if (!p_w.allFinite()) {
        ++report.nonfinite_rejected_points;
        continue;
      }
      for (const auto& [kf, state] : states) {
        const Pose3d T_cw = (state->T_wi * cal.T_ic).inverse();
        const Vector3d p_c = T_cw * p_w;
        if (!(p_c.z() > options.min_camera_depth_m) ||
            p_c.z() > options.max_camera_depth_m ||
            !p_c.allFinite())
          continue;
        const double u = cal.camera.fx * p_c.x() / p_c.z() + cal.camera.cx;
        const double v = cal.camera.fy * p_c.y() / p_c.z() + cal.camera.cy;
        if (!std::isfinite(u) || !std::isfinite(v) || u < 0.0 || v < 0.0 ||
            u >= cal.camera.width || v >= cal.camera.height)
          continue;
        auto& cloud = clouds[kf];
        const std::size_t index = cloud.points.size();
        cloud.points.push_back({{u, v}, p_c.z()});
        cloud.buckets[pixelCellKey(static_cast<int>(std::floor(u)),
                                   static_cast<int>(std::floor(v)))].push_back(index);
        ++report.projected_points;
      }
    }
  }
  report.keyframe_clouds = clouds.size();

  for (auto& lm : input->landmarks) {
    if (!lm.valid) continue;
    std::vector<const VisualObservation*> training;
    for (const auto& obs : lm.observations) {
      if (obs.train && !obs.held_out_frame) training.push_back(&obs);
    }
    if (training.size() < 2) continue;
    ++report.candidate_landmarks;
    std::vector<ViewHypothesis> hypotheses;
    for (const VisualObservation* obs : training) {
      ++report.candidate_training_observations;
      const auto state_it = states.find(obs->kf);
      const auto cloud_it = clouds.find(obs->kf);
      if (state_it == states.end() || cloud_it == clouds.end()) {
        ++report.rejected_missing_state;
        continue;
      }
      double z = 0.0, median_distance = 0.0;
      int support = 0;
      if (!depthAtObservation(cloud_it->second, obs->uv, options,
                              &z, &support, &median_distance)) {
        if (support > 0) ++report.rejected_low_cluster_support;
        else ++report.rejected_no_neighbors;
        continue;
      }
      ++report.supported_observations;
      hypotheses.push_back({obs->kf, z, support, median_distance,
                            cameraRayToWorld(*state_it->second, cal, obs->uv, z)});
    }
    if (hypotheses.size() < 2) {
      ++report.rejected_fewer_than_two_views;
      continue;
    }

    std::vector<Vector3d> world;
    world.reserve(hypotheses.size());
    for (const auto& h : hypotheses) world.push_back(h.p_w);
    Vector3d p_median;
    for (int axis = 0; axis < 3; ++axis) {
      std::vector<double> values;
      for (const auto& p : world) values.push_back(p[axis]);
      p_median[axis] = median(values);
    }
    std::vector<ViewHypothesis> good;
    for (const auto& h : hypotheses) {
      const double tolerance = options.multiview_abs_m + options.multiview_rel * h.depth_m;
      if ((h.p_w - p_median).norm() <= tolerance) good.push_back(h);
    }
    if (good.size() < 2) {
      ++report.rejected_multiview;
      continue;
    }

    MetricDepthLandmarkAudit audit;
    audit.landmark_id = lm.id;
    audit.reference_kf = good.front().kf;
    audit.depth_m = good.front().depth_m;
    audit.sigma_m = std::max(options.sigma_floor_m, options.sigma_rel * audit.depth_m);
    audit.view_count = static_cast<int>(good.size());
    audit.initial_p_w = lm.p_w;
    std::vector<Vector3d> good_world;
    for (const auto& h : good) {
      good_world.push_back(h.p_w);
      audit.views.push_back({h.kf, h.depth_m, h.support, h.median_pixel_distance_px});
    }
    for (int axis = 0; axis < 3; ++axis) {
      std::vector<double> values;
      for (const auto& p : good_world) values.push_back(p[axis]);
      audit.consensus_p_w[axis] = median(values);
    }
    audit.initial_to_consensus_m = (audit.consensus_p_w - lm.p_w).norm();

    // Mutate only after every acceptance gate. In particular, do not move p_w.
    lm.has_metric_depth_prior = true;
    lm.metric_depth_kf = audit.reference_kf;
    lm.metric_depth_m = audit.depth_m;
    lm.metric_depth_sigma_m = audit.sigma_m;
    ++report.attached_priors;
    if (lm.participate_in_ba && lm.valid) ++report.accepted_landmarks;
    else ++report.accepted_nonparticipating_landmarks;
    report.landmarks.push_back(std::move(audit));
  }
  std::sort(report.landmarks.begin(), report.landmarks.end(),
            [](const auto& a, const auto& b) { return a.landmark_id < b.landmark_id; });
  return report;
}

nlohmann::json metricDepthPriorJson(const MetricDepthPriorReport& r, bool include_landmarks) {
  nlohmann::json j;
  j["schema"] = "metric_depth_prior_association/v1";
  j["semantics"] =
      "Training keyframe observations only; full source points projected at initial "
      "per-point trajectory; one z residual in the reference camera; landmark p_w "
      "unchanged; holdout never used. Pixel/depth indexes are association-only and "
      "are not PCD voxelization, merging, deduplication or output filtering.";
  j["source"] = {
      {"bag_path", r.bag_path}, {"scan_count", r.source_scans},
      {"source_points", r.source_points}, {"first_scan_stamp", r.first_scan_stamp},
      {"last_scan_stamp", r.last_scan_stamp},
      {"range_rejected_points", r.range_rejected_points},
      {"trajectory_rejected_points", r.trajectory_rejected_points},
      {"trajectory_before_start_points", r.trajectory_before_start_points},
      {"trajectory_after_end_points", r.trajectory_after_end_points},
      {"trajectory_gap_points", r.trajectory_gap_points},
      {"trajectory_other_failure_points", r.trajectory_other_failure_points},
      {"nonfinite_rejected_points", r.nonfinite_rejected_points},
      {"projected_point_keyframe_pairs", r.projected_points},
      {"keyframe_clouds", r.keyframe_clouds},
  };
  j["counts"] = {
      {"preexisting_priors_replaced", r.preexisting_priors_replaced},
      {"candidate_landmarks", r.candidate_landmarks},
      {"candidate_training_observations", r.candidate_training_observations},
      {"supported_observations", r.supported_observations},
      {"rejected_missing_state", r.rejected_missing_state},
      {"rejected_no_neighbors", r.rejected_no_neighbors},
      {"rejected_low_cluster_support", r.rejected_low_cluster_support},
      {"rejected_fewer_than_two_views", r.rejected_fewer_than_two_views},
      {"rejected_multiview", r.rejected_multiview},
      {"accepted_landmarks", r.accepted_landmarks},
      {"accepted_nonparticipating_landmarks", r.accepted_nonparticipating_landmarks},
      {"attached_priors", r.attached_priors},
  };
  j["options"] = {
      {"pixel_radius_px", r.options.pixel_radius_px},
      {"neighbor_count", r.options.neighbor_count},
      {"min_local_points", r.options.min_local_points},
      {"depth_cluster_abs_m", r.options.depth_cluster_abs_m},
      {"depth_cluster_rel", r.options.depth_cluster_rel},
      {"multiview_abs_m", r.options.multiview_abs_m},
      {"multiview_rel", r.options.multiview_rel},
      {"sigma_floor_m", r.options.sigma_floor_m},
      {"sigma_rel", r.options.sigma_rel},
      {"min_camera_depth_m", r.options.min_camera_depth_m},
      {"max_camera_depth_m", r.options.max_camera_depth_m},
      {"min_lidar_range_m", r.options.min_lidar_range_m},
      {"max_lidar_range_m", r.options.max_lidar_range_m},
      {"landmark_positions_changed", false}, {"holdout_used", false},
  };
  if (include_landmarks) {
    j["landmarks"] = nlohmann::json::array();
    for (const auto& a : r.landmarks) {
      nlohmann::json views = nlohmann::json::array();
      for (const auto& v : a.views) {
        views.push_back({{"kf", v.kf}, {"depth_m", v.depth_m},
                         {"support", v.support},
                         {"median_pixel_distance_px", v.median_pixel_distance_px}});
      }
      j["landmarks"].push_back({
          {"landmark_id", a.landmark_id}, {"reference_kf", a.reference_kf},
          {"depth_m", a.depth_m}, {"sigma_m", a.sigma_m},
          {"view_count", a.view_count}, {"views", std::move(views)},
          {"initial_p_w", a.initial_p_w}, {"consensus_p_w", a.consensus_p_w},
          {"initial_to_consensus_m", a.initial_to_consensus_m},
          {"initial_p_w_modified", false},
      });
    }
  }
  return j;
}

}  // namespace super_livo_mapping_e
