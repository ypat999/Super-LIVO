#include "super_livo_visual_c/frontend/metric_tracking.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

#include "super_livo_visual_c/geometry/se3.hpp"

namespace superlivo_c {
namespace {

Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d& T0,
                                   const Eigen::Isometry3d& T1, double alpha) {
  Eigen::Quaterniond q0(T0.linear());
  Eigen::Quaterniond q1(T1.linear());
  if (q0.dot(q1) < 0.0) q1.coeffs() = -q1.coeffs();
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = q0.slerp(alpha, q1).toRotationMatrix();
  out.translation() =
      (1.0 - alpha) * T0.translation() + alpha * T1.translation();
  return out;
}

}  // namespace

bool interpolateMetricPoseHistory(
    const std::vector<std::pair<double, Eigen::Isometry3d>>& history,
    double stamp, double max_gap_s, Eigen::Isometry3d& T_wi) {
  if (!std::isfinite(stamp) || !std::isfinite(max_gap_s) || max_gap_s <= 0.0 ||
      history.size() < 2 || !std::isfinite(history.front().first) ||
      !std::isfinite(history.back().first) ||
      stamp < history.front().first || stamp > history.back().first) {
    return false;
  }
  for (size_t i = 1; i < history.size(); ++i) {
    const double t0 = history[i - 1].first;
    const double t1 = history[i].first;
    if (!(t1 > t0) || !std::isfinite(t0) || !std::isfinite(t1) ||
        !history[i - 1].second.matrix().allFinite() ||
        !history[i].second.matrix().allFinite()) {
      return false;
    }
    if (stamp > t1) continue;
    if (stamp < t0 || t1 - t0 > max_gap_s) return false;
    const double alpha = std::clamp((stamp - t0) / (t1 - t0), 0.0, 1.0);
    T_wi = interpolatePose(history[i - 1].second, history[i].second, alpha);
    return T_wi.matrix().allFinite();
  }
  return false;
}

MetricFrontend::MetricFrontend(const Pinhole& cam,
                               const Eigen::Isometry3d& T_i_c,
                               const TrackerOptions& tracker_opt,
                               const SelectorOptions& selector_opt,
                               const KeyframeOptions& kf_opt,
                               const StereoDepthOptions& stereo_opt,
                               const MetricTrackingOptions& metric_opt)
    : cam_(cam),
      T_i_c_(T_i_c),
      tracker_opt_(tracker_opt),
      selector_(selector_opt),
      kf_selector_(kf_opt),
      stereo_opt_(stereo_opt),
      opt_(metric_opt),
      tracker_(std::make_unique<DirectTracker>(cam, tracker_opt)) {}

void MetricFrontend::resetMap(std::uint64_t lio_generation,
                              const char* reason) {
  hosts_.clear();
  points_.clear();
  last_pose_stamp_ = 0.0;
  last_host_stamp_ = 0.0;
  last_host_reference_points_ = 0;
  consecutive_tracking_failures_ = 0;
  last_a_ = 1.0;
  last_b_ = 0.0;
  lio_generation_ = lio_generation;
  ++map_generation_;
  has_lio_generation_ = true;
  std::fprintf(stderr,
               "[c-metric] map-reset generation=%llu lio_generation=%llu "
               "reason=%s\n",
               static_cast<unsigned long long>(map_generation_),
               static_cast<unsigned long long>(lio_generation),
               reason == nullptr ? "unknown" : reason);
}

bool MetricFrontend::poseIsConsistent(
    const Eigen::Isometry3d& T_wc_anchor,
    const Eigen::Isometry3d& T_wc_visual, double dt, double& rotation_deg,
    double& position_delta) const {
  const Eigen::Matrix3d dR =
      T_wc_anchor.linear().transpose() * T_wc_visual.linear();
  rotation_deg = logR(dR).norm() * 180.0 / M_PI;
  position_delta =
      (T_wc_visual.translation() - T_wc_anchor.translation()).norm();
  if (!std::isfinite(rotation_deg) || !std::isfinite(position_delta)) {
    return false;
  }
  if (rotation_deg > opt_.max_visual_rot_deg) return false;
  const double allowed =
      opt_.max_visual_speed_mps * std::max(0.0, dt) +
      opt_.visual_gate_position_bias_m;
  return position_delta <= allowed;
}

std::vector<MetricFrontend::HostReference>
MetricFrontend::selectHostReferences(double stamp,
                                     const Eigen::Isometry3d& T_wc,
                                     std::uint64_t generation) const {
  std::vector<HostReference> refs;
  for (const auto& old : hosts_) {
    if (!old || old->stamp >= stamp || !old->pyr ||
        old->lio_generation != generation ||
        stamp - old->stamp > opt_.max_ref_age_s) {
      continue;
    }
    const double baseline =
        (old->T_w_c.translation() - T_wc.translation()).norm();
    if (baseline < opt_.min_ref_baseline_m ||
        baseline > opt_.max_ref_baseline_m) {
      continue;
    }
    refs.push_back({old, baseline});
  }
  std::sort(refs.begin(), refs.end(), [&](const HostReference& a,
                                          const HostReference& b) {
    return std::abs(a.baseline - opt_.preferred_ref_baseline_m) <
           std::abs(b.baseline - opt_.preferred_ref_baseline_m);
  });
  if (refs.size() > static_cast<size_t>(std::max(1, opt_.max_references))) {
    refs.resize(static_cast<size_t>(opt_.max_references));
  }
  return refs;
}

int MetricFrontend::createHostAndPoints(
    double stamp, const PyramidPtr& pyr, const Eigen::Isometry3d& T_wc,
    std::uint64_t generation, MetricFrameReport& report) {
  auto host = std::make_shared<Host>();
  host->stamp = stamp;
  host->lio_generation = generation;
  host->T_w_c = T_wc;
  host->pyr = pyr;

  const auto refs = selectHostReferences(stamp, T_wc, generation);

  const auto selected = selector_.select(pyr);
  std::vector<Eigen::Vector2d> occupied;
  occupied.reserve(points_.size());
  for (const auto& point : points_) {
    if (!point.host || !(point.rho > 1e-9)) continue;
    const Eigen::Isometry3d T_c_host_c_cur =
        T_wc.inverse() * point.host->T_w_c;
    const Eigen::Vector3d p_host = point.bearing / point.rho;
    const Eigen::Vector3d p_cur = T_c_host_c_cur * p_host;
    if (!p_cur.allFinite() || p_cur.z() <= 1e-6) continue;
    const Eigen::Vector2d uv_cur = cam_.project(p_cur);
    if (uv_cur.allFinite() && uv_cur.x() >= 0.0 &&
        uv_cur.x() < cam_.width() && uv_cur.y() >= 0.0 &&
        uv_cur.y() < cam_.height()) {
      occupied.push_back(uv_cur);
    }
  }
  report.selected = static_cast<int>(selected.size());
  const int previous_reference_points = static_cast<int>(points_.size());
  int created = 0;
  int external_hits = 0;
  int external_queries = 0;
  for (const auto& sp : selected) {
    if (!sp.uv.allFinite()) continue;
    const double suppression_radius_sq =
        opt_.duplicate_radius_px * opt_.duplicate_radius_px;
    bool duplicate = false;
    for (const auto& uv : occupied) {
      if ((uv - sp.uv).squaredNorm() < suppression_radius_sq) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) continue;
    double rho = 0.0;
    double quality = 0.0;
    double err = 1e18;
    bool initialized = false;
    PointDepthSource depth_source = PointDepthSource::kMetricStereo;
    bool external_depth_valid = false;

    if (opt_.use_external_depth && depth_cb_) {
      ++external_queries;
      double z = std::numeric_limits<double>::quiet_NaN();
      double variance = std::numeric_limits<double>::quiet_NaN();
      if (depth_cb_(stamp, sp.uv, z, variance)) {
        const Eigen::Vector3d ray =
            cam_.unprojectNormalized(sp.uv.x(), sp.uv.y());
        const ExternalDepthCheck metric =
            checkExternalMetricDepth(z, variance, ray.z(), stereo_opt_);
        if (metric.valid) {
          ++external_hits;
          external_depth_valid = true;
          // The host image supplies the patch, but an existing reference is
          // still used to reject a geometrically inconsistent depth. The very
          // first seed host has no reference and is validated later by tracking.
          if (refs.empty()) {
            rho = metric.rho;
            initialized = true;
            depth_source = PointDepthSource::kLioScan;
          } else {
            for (const auto& ref : refs) {
              if (scoreDepthHypothesis(cam_, ref.host->pyr, ref.host->T_w_c,
                                       T_wc, stereo_opt_, sp, metric.rho, err,
                                       quality)) {
                rho = metric.rho;
                initialized = true;
                depth_source = PointDepthSource::kLioScan;
                break;
              }
            }
            if (!initialized) {
              // A valid metric scan is the physical anchor. Do not replace it
              // with an arbitrary small-baseline stereo minimum when photo-
              // metric verification fails; that silently changes the point
              // tracked by C from metres to decimetres.
              continue;
            }
          }
        }
      }
    }

    if (!initialized && !external_depth_valid) {
      for (const auto& ref : refs) {
        if (searchDepth(cam_, ref.host->pyr, ref.host->T_w_c, T_wc,
                        stereo_opt_, sp, rho, quality, &err)) {
          initialized = true;
          break;
        }
      }
    }
    if (!initialized || !(rho > 1e-9) || !std::isfinite(rho)) continue;
    const Eigen::Vector3d bearing =
        cam_.unprojectNormalized(sp.uv.x(), sp.uv.y());
    const double z = Pinhole::cameraZFromRho(bearing, rho);
    if (!(z >= stereo_opt_.min_depth && z <= stereo_opt_.max_depth)) continue;

    Point point;
    if (next_point_id_ == std::numeric_limits<std::int64_t>::max()) continue;
    point.id = next_point_id_++;
    point.depth_source = depth_source;
    point.host = host;
    point.uv = sp.uv;
    point.bearing = bearing;
    point.rho = rho;
    std::copy(std::begin(sp.color), std::end(sp.color),
              std::begin(point.color));
    occupied.push_back(sp.uv);
    points_.push_back(std::move(point));
    ++created;
  }

  // Empty hosts are retained only as stereo reference seeds. Points keep their
  // own shared host alive even after the reference list is trimmed.
  hosts_.push_back(std::move(host));
  const double oldest = stamp - opt_.max_ref_age_s;
  hosts_.erase(
      std::remove_if(hosts_.begin(), hosts_.end(),
                     [&](const std::shared_ptr<Host>& h) {
                       return !h || h->stamp < oldest ||
                              h->lio_generation != generation;
                     }),
      hosts_.end());
  constexpr size_t kMaxReferenceHosts = 12;
  if (hosts_.size() > kMaxReferenceHosts) {
    hosts_.erase(hosts_.begin(), hosts_.begin() +
                                      (hosts_.size() - kMaxReferenceHosts));
  }
  last_host_stamp_ = stamp;
  last_host_reference_points_ = previous_reference_points;
  report.depth_queries += external_queries;
  report.depth_hits += external_hits;
  report.new_points += created;
  report.new_host = true;
  report.hosts = static_cast<int>(hosts_.size());
  return created;
}

MetricFrameReport MetricFrontend::processFrame(
    double stamp, const PyramidPtr& pyr) {
  MetricFrameReport report;
  report.stamp = stamp;
  report.map_generation = map_generation_;
  if (!pyr) {
    report.reason = "missing_pyramid";
    return report;
  }

  MetricPose pose;
  if (!pose_cb_ || !pose_cb_(stamp, pose) || !pose.T_w_i.matrix().allFinite() ||
      !pose.T_i_c.matrix().allFinite() ||
      std::abs(pose.stamp - stamp) > 1e-3) {
    report.reason = "metric_pose_unavailable";
    return report;
  }
  report.pose_valid = true;
  report.processed = true;
  report.T_w_i = pose.T_w_i;
  report.T_i_c = pose.T_i_c;
  if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
    const Eigen::Isometry3d T_wc_check = pose.T_w_i * pose.T_i_c;
    std::fprintf(stderr,
                 "[cpose] t=%.17g T_wi_p=(%.6f,%.6f,%.6f) "
                 "T_wc_p=(%.6f,%.6f,%.6f) q=(%.6f,%.6f,%.6f,%.6f)\n",
                 stamp, pose.T_w_i.translation().x(),
                 pose.T_w_i.translation().y(), pose.T_w_i.translation().z(),
                 T_wc_check.translation().x(), T_wc_check.translation().y(),
                 T_wc_check.translation().z(), T_wc_check.linear()(0, 0),
                 T_wc_check.linear()(1, 0), T_wc_check.linear()(2, 0),
                 T_wc_check.linear()(2, 2));
  }
  report.lio_generation = pose.generation;
  if (!has_lio_generation_) {
    lio_generation_ = pose.generation;
    has_lio_generation_ = true;
    T_i_c_ = pose.T_i_c;
    ++map_generation_;
    report.map_generation = map_generation_;
  } else if (pose.generation != lio_generation_) {
    resetMap(pose.generation, "lio_history_generation_changed");
    report.map_reset = true;
    T_i_c_ = pose.T_i_c;
  } else {
    const double extrinsic_rotation =
        logR(T_i_c_.linear().transpose() * pose.T_i_c.linear()).norm();
    const double extrinsic_translation =
        (T_i_c_.translation() - pose.T_i_c.translation()).norm();
    constexpr double kExtrinsicRotationResetRad = 1e-4;
    constexpr double kExtrinsicTranslationResetM = 1e-4;
    if (extrinsic_rotation > kExtrinsicRotationResetRad ||
        extrinsic_translation > kExtrinsicTranslationResetM) {
      resetMap(pose.generation, "camera_extrinsic_generation_changed");
      report.map_reset = true;
      T_i_c_ = pose.T_i_c;
    }
  }
  report.map_generation = map_generation_;

  // Signed landmark IDs must never overflow. Normal map resets retain the
  // monotonic counter; only exhaustion discards all old hosts/points and
  // recycles IDs under a NEW map generation. Reset before tracking so no
  // observation from the pre-exhaustion map can survive into this frame.
  if (next_point_id_ == std::numeric_limits<std::int64_t>::max()) {
    resetMap(pose.generation, "landmark_id_exhausted");
    next_point_id_ = 0;
    report.map_reset = true;
    report.map_generation = map_generation_;
  }

  const Eigen::Isometry3d T_wc = pose.T_w_i * pose.T_i_c;
  std::vector<DirectTracker::TrackPoint> track_points;
  // DirectTracker returns flags/uvs in exactly track_points order. Keep the
  // original point indices in the SAME visibility-filtered pass; a second,
  // age-only filter would misattribute one point's pixels to another point's
  // host/rho whenever an out-of-view point was skipped.
  std::vector<size_t> point_indices;
  track_points.reserve(points_.size());
  point_indices.reserve(points_.size());
  for (size_t point_index = 0; point_index < points_.size(); ++point_index) {
    const auto& point = points_[point_index];
    if (!point.host || point.host->lio_generation != pose.generation ||
        !(point.rho > 1e-9) ||
        stamp - point.host->stamp > opt_.max_point_age_s) {
      continue;
    }
    if (opt_.max_track_baseline_m > 0.0 &&
        (T_wc.translation() - point.host->T_w_c.translation()).norm() >
            opt_.max_track_baseline_m) {
      ++report.stale_baseline;
      continue;
    }
    // Do not spend the tracker's bounded sample on points that cannot be
    // observed from the current LIO pose. This is visibility scheduling, not
    // a relaxation of photometric, depth or inlier acceptance thresholds.
    const Eigen::Vector3d p_cur =
        T_wc.inverse() * point.host->T_w_c * (point.bearing / point.rho);
    if (!p_cur.allFinite() || p_cur.z() <= 1e-6) {
      ++report.out_of_view;
      continue;
    }
    const Eigen::Vector2d uv_pred = cam_.project(p_cur);
    // Allow a generous margin around the image because the LIO pose is only
    // the initial guess; rejecting points at the exact predicted boundary
    // would hide the measurements needed to correct that guess.
    constexpr double kVisibilityMarginPx = 100.0;
    if (!uv_pred.allFinite() || uv_pred.x() < -kVisibilityMarginPx ||
        uv_pred.x() >= cam_.width() + kVisibilityMarginPx ||
        uv_pred.y() < -kVisibilityMarginPx ||
        uv_pred.y() >= cam_.height() + kVisibilityMarginPx) {
      ++report.out_of_view;
      continue;
    }
    DirectTracker::TrackPoint tp;
    tp.T_w_c = point.host->T_w_c;
    tp.bearing = point.bearing;
    tp.rho = point.rho;
    tp.uv_ref = point.uv;
    tp.host_pyr = point.host->pyr.get();
    std::copy(std::begin(point.color), std::end(point.color),
              std::begin(tp.color));
    track_points.push_back(std::move(tp));
    point_indices.push_back(point_index);
  }
  report.candidates = static_cast<int>(track_points.size());

  // A backward image timestamp invalidates all captured host geometry. Do not
  // retain any candidate indices across the reset.
  const bool backward_time = last_pose_stamp_ > 0.0 &&
                             stamp < last_pose_stamp_;
  if (backward_time) {
    resetMap(pose.generation, "image_time_went_backward");
    track_points.clear();
    point_indices.clear();
  }
  const double oldest_host = stamp - opt_.max_ref_age_s;
  hosts_.erase(
      std::remove_if(hosts_.begin(), hosts_.end(),
                     [&](const std::shared_ptr<Host>& h) {
                       return !h || h->stamp < oldest_host ||
                              h->lio_generation != pose.generation;
                     }),
      hosts_.end());

  TrackResult tr;
  if (!track_points.empty()) {
    const double rotation_lambda =
        opt_.rotation_prior_weight > 0.0
            ? opt_.rotation_prior_weight / (0.01 * 0.01)
            : 0.0;
    tr = tracker_->track(track_points, pyr, T_wc, last_a_, last_b_,
                         rotation_lambda);
  }
  report.inliers = tr.inliers;
  last_a_ = tr.a;
  last_b_ = tr.b;

  double rotation_delta = 0.0;
  double position_delta = 0.0;
  const double dt = last_pose_stamp_ > 0.0 ? stamp - last_pose_stamp_ : 0.0;
  const bool geometry_ok = poseIsConsistent(T_wc, tr.T_w_c, dt, rotation_delta,
                                            position_delta);
  report.geometry_gated = !geometry_ok;
  // imu_dominant means the photometric system was ill-conditioned and the
  // tracker fell back to the rotation prior. Such a frame must not be exported
  // as an independent visual observation even though its pose is finite.
  const bool visual_valid =
      tr.ok && !tr.imu_dominant && geometry_ok && tr.inliers >= 10;
  report.tracking_valid = visual_valid;

  const bool point_trace = std::getenv("VC_C_METRIC_POINT_TRACE") != nullptr;
  double worst_lio_error = -1.0;
  std::int64_t worst_id = -1;
  double worst_visual_error = 0.0;
  double worst_age = 0.0;
  double worst_z = 0.0;
  if (visual_valid) {
    report.snapshot.stamp = stamp;
    report.snapshot.tracking_valid = true;
    report.snapshot.scale_valid = true;
    report.snapshot.sequence = 0;  // pipeline assigns the public sequence.
    report.snapshot.generation = map_generation_;
    report.snapshot.lio_generation = pose.generation;
    report.snapshot.T_w_i = pose.T_w_i;
    report.snapshot.T_i_c = pose.T_i_c;
    report.snapshot.metric_anchored = true;
    report.snapshot.observations.reserve(tr.inliers);
    for (size_t i = 0; i < track_points.size() && i < tr.inlier.size(); ++i) {
      if (!tr.inlier[i] || i >= point_indices.size()) continue;
      Point& point = points_[point_indices[i]];
      if (!point.host || stamp - point.host->stamp > opt_.max_point_age_s) {
        continue;
      }
      ReprojectionObservation out;
      out.stamp = stamp;
      out.landmark_id = point.id;
      out.host_stamp = point.host->stamp;
      out.bearing = point.bearing;
      out.rho = point.rho;
      out.uv = tr.uvs[i];
      out.quality = -1.0;
      out.scale_valid = true;
      out.depth_valid = true;
      out.depth_source =
          point.depth_source == PointDepthSource::kLioScan
              ? "lio_scan"
              : "metric_stereo";
      out.generation = map_generation_;
      if (point_trace) {
        const Eigen::Vector3d p_w =
            point.host->T_w_c * (point.bearing / point.rho);
        const Eigen::Vector3d p_visual = tr.T_w_c.inverse() * p_w;
        const Eigen::Vector3d p_lio = T_wc.inverse() * p_w;
        if (p_visual.z() > 1e-6 && p_lio.z() > 1e-6) {
          const double visual_error =
              (cam_.project(p_visual) - tr.uvs[i]).norm();
          const double lio_error =
              (cam_.project(p_lio) - tr.uvs[i]).norm();
          if (lio_error > worst_lio_error) {
            worst_lio_error = lio_error;
            worst_visual_error = visual_error;
            worst_id = point.id;
            worst_age = stamp - point.host->stamp;
            worst_z = p_lio.z();
          }
        }
      }
      report.snapshot.observations.push_back(out);
      point.consecutive_failures = 0;
    }
    if (report.snapshot.observations.size() < 10) {
      report.snapshot.observations.clear();
      report.snapshot.tracking_valid = false;
      report.tracking_valid = false;
    }
  }

  // Count failed observations on every processed frame, not only healthy
  // ones. Otherwise bad points survive indefinitely during a long outage.
  if (!track_points.empty()) {
    for (size_t i = 0; i < track_points.size() && i < point_indices.size();
         ++i) {
      Point& point = points_[point_indices[i]];
      if (i >= tr.inlier.size() || !tr.inlier[i]) {
        ++point.consecutive_failures;
      }
    }
  }

  // All indexed access is complete; removal cannot invalidate the tracking
  // indices used above. Age and failure retirement apply on failed frames too.
  for (auto it = points_.begin(); it != points_.end();) {
    const bool expired =
        !it->host || it->host->lio_generation != pose.generation ||
        stamp - it->host->stamp > opt_.max_point_age_s;
    if (expired ||
        it->consecutive_failures >= opt_.retire_after_consecutive_failures) {
      it = points_.erase(it);
      ++report.retired_points;
    } else {
      ++it;
    }
  }

  if (visual_valid) {
    consecutive_tracking_failures_ = 0;
  } else {
    ++consecutive_tracking_failures_;
  }
  bool rebuilt_after_failure = false;
  if (consecutive_tracking_failures_ >=
          std::max(1, opt_.reset_after_consecutive_tracking_failures) &&
      !points_.empty()) {
    const int remaining_points = static_cast<int>(points_.size());
    resetMap(pose.generation, "persistent_visual_tracking_failure");
    report.map_generation = map_generation_;
    report.map_reset = true;
    report.retired_points += remaining_points;
    consecutive_tracking_failures_ = 0;
    rebuilt_after_failure = true;
  }

  report.active_points = static_cast<int>(points_.size());
  report.hosts = static_cast<int>(hosts_.size());

  double host_rotation = 0.0;
  if (!hosts_.empty()) {
    host_rotation =
        logR(hosts_.back()->T_w_c.linear().transpose() * T_wc.linear())
            .norm() *
        180.0 / M_PI;
  }
  const bool enough_for_kf =
      visual_valid &&
      kf_selector_.shouldCreateKeyframe(tr, host_rotation,
                                        static_cast<int>(track_points.size()),
                                        last_host_reference_points_);
  const bool map_starved =
      track_points.size() < static_cast<size_t>(opt_.min_active_points);
  const bool tracking_starved =
      !visual_valid || tr.inliers < opt_.min_active_points;
  const bool interval_ok =
      last_host_stamp_ <= 0.0 || stamp - last_host_stamp_ >= opt_.min_host_interval_s;
  // Never seed another map layer on a failed frame. A forced reset above starts
  // a fresh LIO-anchored map immediately; otherwise supplement only healthy
  // tracking coverage or normal KF criteria.
  const bool initial_seed = track_points.empty() && points_.empty();
  const bool coverage_needs_host =
      visual_valid &&
      (map_starved || tr.inliers < opt_.target_coverage);
  if ((initial_seed || rebuilt_after_failure || coverage_needs_host ||
       enough_for_kf) && interval_ok) {
    createHostAndPoints(stamp, pyr, T_wc, pose.generation, report);
  }

  last_pose_stamp_ = stamp;
  report.active_points = static_cast<int>(points_.size());
  report.hosts = static_cast<int>(hosts_.size());
  if (!report.tracking_valid) {
    report.reason = rebuilt_after_failure
                        ? "map_rebuilt_after_tracking_failure"
                        : (!geometry_ok
                               ? "visual_lio_geometry_gate"
                               : (tr.imu_dominant
                                      ? "rotation_prior_fallback"
                                      : (tr.ok ? "insufficient_inliers"
                                               : "track_fail")));
  } else if (report.new_points > 0) {
    report.reason = "tracked_and_mapped";
  } else {
    report.reason = "tracked";
  }

  if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
    std::fprintf(stderr,
                 "[cmf] t=%.17g lio_gen=%llu map_gen=%llu pose=1 pool=%d "
                 "cand=%d oov=%d base=%d inl=%d ok=%d geom=%d drot=%.3f dp=%.3f host_new=%d "
                 "sel=%d dq=%d dhit=%d new=%d retired=%d hosts=%d reason=%s\n",
                 stamp,
                 static_cast<unsigned long long>(pose.generation),
                 static_cast<unsigned long long>(map_generation_),
                 report.active_points, report.candidates, report.out_of_view,
                 report.stale_baseline, report.inliers,
                 static_cast<int>(report.tracking_valid),
                 static_cast<int>(geometry_ok), rotation_delta,
                 position_delta, static_cast<int>(report.new_host),
                 report.selected, report.depth_queries, report.depth_hits,
                 report.new_points, report.retired_points, report.hosts,
                 report.reason.c_str());
    if (point_trace && worst_id >= 0) {
      std::fprintf(stderr,
                   "[cmf-point] t=%.17g id=%ld age=%.3f z=%.3f "
                   "e_visual=%.4f e_lio=%.4f\n",
                   stamp, static_cast<long>(worst_id), worst_age, worst_z,
                   worst_visual_error, worst_lio_error);
    }
  }
  return report;
}

}  // namespace superlivo_c
