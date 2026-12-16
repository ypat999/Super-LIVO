#include "super_livo_mapping_e/reconstruction/multi_view_color.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace super_livo_mapping_e {
namespace {

constexpr double kEdgeRejectGradient = 180.0;
constexpr double kMinExposureGray = 0.02;
constexpr double kMaxExposureGray = 0.98;

double pixelGray(const cv::Mat& image, int x, int y) {
  if (image.type() == CV_8UC1) return image.at<std::uint8_t>(y, x);
  const cv::Vec3b bgr = image.at<cv::Vec3b>(y, x);
  return 0.114 * bgr[0] + 0.587 * bgr[1] + 0.299 * bgr[2];
}

cv::Vec3b pixelBgr(const cv::Mat& image, int x, int y) {
  if (image.type() == CV_8UC1) {
    const auto v = image.at<std::uint8_t>(y, x);
    return cv::Vec3b(v, v, v);
  }
  if (image.type() == CV_8UC3) return image.at<cv::Vec3b>(y, x);
  return cv::Vec3b(0, 0, 0);
}

struct Observation {
  cv::Vec3d rgb{0, 0, 0};
  double score{0.0};
  double time_delta_s{0.0};
  std::size_t camera_index{0};
  double stamp{0.0};
  double u{0.0}, v{0.0}, depth{0.0};
};

cv::Vec3d channelMedian(const std::array<Observation, 64>& observations, int n) {
  cv::Vec3d median(0, 0, 0);
  std::array<double, 64> values{};
  if (n <= 0 || n > static_cast<int>(values.size())) return median;
  for (int ch = 0; ch < 3; ++ch) {
    for (int i = 0; i < n; ++i) values[i] = observations[i].rgb[ch];
    std::sort(values.begin(), values.begin() + n);
    median[ch] = n % 2 ? values[n / 2]
                       : 0.5 * (values[n / 2 - 1] + values[n / 2]);
  }
  return median;
}

bool supportedSelection(const std::string& selection) {
  return selection == "best" || selection == "nearest" ||
         selection == "medoid" || selection == "medoid_conflict";
}

}  // namespace

ColorReport colorizePoints(std::vector<WorldPoint>* points,
                            const std::vector<CameraFrame>& cameras,
                            const TrajectoryEvaluator& trajectory,
                            const Calibration& calibration,
                            const ReconstructionConfig& config,
                            const std::vector<WorldPoint>* depth_source_points,
                            const ColorPassOptions& pass_options) {
  ColorReport report;
  if (points == nullptr) return report;
  const std::vector<WorldPoint>& depth_points =
      depth_source_points != nullptr ? *depth_source_points : *points;
  report.points = points->size();
  const std::string selection = supportedSelection(config.color_selection)
                                    ? config.color_selection
                                    : std::string("medoid_conflict");
  const int max_views = std::clamp(config.color_max_views, 1, 64);
  const int min_consensus = std::max(1, config.color_consensus_min_views);

  std::vector<cv::Mat> gray;
  gray.reserve(cameras.size());
  for (const auto& frame : cameras) {
    if (frame.image.empty()) { gray.emplace_back(); continue; }
    cv::Mat g;
    if (frame.image.channels() == 3) cv::cvtColor(frame.image, g, cv::COLOR_BGR2GRAY);
    else if (frame.image.channels() == 4) cv::cvtColor(frame.image, g, cv::COLOR_BGRA2GRAY);
    else g = frame.image;
    gray.push_back(g);
  }

  std::vector<std::size_t> image_order(cameras.size());
  for (std::size_t i = 0; i < cameras.size(); ++i) image_order[i] = i;
  std::stable_sort(image_order.begin(), image_order.end(), [&](std::size_t a, std::size_t b) {
    return cameras[a].stamp < cameras[b].stamp;
  });

  struct CameraProjection {
    Matrix3d R_cw{Matrix3d::Identity()};
    Vector3d t_cw{Vector3d::Zero()};
    bool valid{false};
  };
  std::vector<CameraProjection> projections(cameras.size());
  for (std::size_t ci = 0; ci < cameras.size(); ++ci) {
    if (cameras[ci].image.empty() || gray[ci].empty()) continue;
    if (pass_options.requested_time_window_only &&
        !cameras[ci].in_requested_time_window) continue;
    Pose3d T_wi;
    if (trajectory.query(cameras[ci].stamp, &T_wi) != TrajectoryQueryStatus::kOk) continue;
    const Pose3d T_wc = T_wi * calibration.T_ic;
    projections[ci].R_cw = T_wc.linear().transpose();
    projections[ci].t_cw = -projections[ci].R_cw * T_wc.translation();
    projections[ci].valid = true;
  }

  struct DepthBuffer {
    cv::Mat z;
    cv::Mat support;
  };
  std::vector<DepthBuffer> depth_buffers(cameras.size());
  const double occlusion_margin = config.color_occlusion_check
                                       ? std::max(0.0, config.color_occlusion_margin_m)
                                       : 0.0;
  if (occlusion_margin > 0.0) {
    const double local_window = std::max(0.0, config.color_occlusion_local_window_s);
    std::vector<const WorldPoint*> time_ordered;
    time_ordered.reserve(depth_points.size());
    for (const WorldPoint& point : depth_points) time_ordered.push_back(&point);
    std::sort(time_ordered.begin(), time_ordered.end(),
              [](const WorldPoint* a, const WorldPoint* b) {
                return a->timestamp < b->timestamp;
              });
    for (std::size_t ci = 0; ci < cameras.size(); ++ci) {
      if (!projections[ci].valid) continue;
      cv::Mat z = cv::Mat::ones(cameras[ci].image.rows, cameras[ci].image.cols, CV_32F) *
                  std::numeric_limits<float>::infinity();
      const double lower = cameras[ci].stamp - local_window;
      const double upper = cameras[ci].stamp + local_window;
      auto first = std::lower_bound(
          time_ordered.begin(), time_ordered.end(), lower,
          [](const WorldPoint* point, double t) { return point->timestamp < t; });
      auto last = std::upper_bound(
          time_ordered.begin(), time_ordered.end(), upper,
          [](double t, const WorldPoint* point) { return t < point->timestamp; });
      for (auto it = first; it != last; ++it) {
        const WorldPoint& source = **it;
        const Vector3d p_c = projections[ci].R_cw * source.p_w + projections[ci].t_cw;
        bool valid = false;
        const Vector2d uv = calibration.camera.project(p_c, &valid);
        if (!valid || p_c.z() > config.color_max_depth_m) continue;
        const int u = static_cast<int>(std::lround(uv.x()));
        const int v = static_cast<int>(std::lround(uv.y()));
        if (u < 1 || v < 1 || u >= z.cols - 1 || v >= z.rows - 1) continue;
        float& pixel = z.at<float>(v, u);
        pixel = std::min(pixel, static_cast<float>(p_c.z()));
      }
      // A 3x3 minimum makes the buffer tolerant to LiDAR/camera footprint
      // differences. Pixels with no local source depth remain unsupported.
      cv::Mat local_min;
      cv::erode(z, local_min, cv::getStructuringElement(cv::MORPH_RECT, {3, 3}));
      cv::Mat support(local_min.size(), CV_8U, cv::Scalar(0));
      for (int y = 0; y < local_min.rows; ++y) {
        const float* depth_row = local_min.ptr<float>(y);
        std::uint8_t* support_row = support.ptr<std::uint8_t>(y);
        for (int x = 0; x < local_min.cols; ++x) {
          if (std::isfinite(depth_row[x])) support_row[x] = 1;
        }
      }
      depth_buffers[ci] = {local_min, support};
    }
  }

  for (auto& point : *points) {
    std::array<Observation, 64> observations{};
    int observation_count = 0;
    bool have_best = false;
    Observation best;
    bool have_nearest = false;
    Observation nearest;
    bool have_fallback = false;
    Observation fallback;
    bool fallback_edge = false;
    bool fallback_overexposed = false;
    bool fallback_underexposed = false;
    std::uint64_t views = 0;

    bool saw_camera = false;
    bool saw_valid_projection = false;
    bool saw_in_frame = false;
    bool saw_depth = false;
    bool saw_incidence = false;

    const double time_window = config.color_candidate_time_window_s;
    std::size_t begin = 0, end = image_order.size();
    if (time_window > 0.0 && !image_order.empty()) {
      const double lower = point.timestamp - time_window;
      const double upper = point.timestamp + time_window;
      const auto lower_it = std::lower_bound(
          image_order.begin(), image_order.end(), lower,
          [&](std::size_t index, double t) { return cameras[index].stamp < t; });
      const auto upper_it = std::upper_bound(
          image_order.begin(), image_order.end(), upper,
          [&](double t, std::size_t index) { return t < cameras[index].stamp; });
      begin = static_cast<std::size_t>(lower_it - image_order.begin());
      end = static_cast<std::size_t>(upper_it - image_order.begin());
    }
    for (std::size_t oi = begin; oi < end; ++oi) {
      const std::size_t ci = image_order[oi];
      const CameraFrame& camera = cameras[ci];
      if (pass_options.requested_time_window_only &&
          !camera.in_requested_time_window) continue;
      if (camera.image.empty() || gray[ci].empty() || !projections[ci].valid) continue;
      saw_camera = true;
      const Vector3d p_c = projections[ci].R_cw * point.p_w + projections[ci].t_cw;
      bool valid = false;
      const Vector2d uv = calibration.camera.project(p_c, &valid);
      if (!valid) {
        ++report.rejected_outside;
        continue;
      }
      saw_valid_projection = true;
      if (std::isfinite(p_c.z()) && p_c.z() > config.color_max_depth_m) {
        ++report.rejected_depth;
        saw_depth = true;
        continue;
      }
      if (uv.x() < 2.0 || uv.y() < 2.0 ||
          uv.x() >= static_cast<double>(camera.image.cols - 2) ||
          uv.y() >= static_cast<double>(camera.image.rows - 2)) {
        ++report.rejected_outside;
        continue;
      }
      saw_in_frame = true;

      const int u = static_cast<int>(std::lround(uv.x()));
      const int v = static_cast<int>(std::lround(uv.y()));
      if (occlusion_margin > 0.0 && !depth_buffers[ci].z.empty()) {
        const float front_z = depth_buffers[ci].z.at<float>(v, u);
        if (std::isfinite(front_z) && p_c.z() - front_z > occlusion_margin) {
          ++report.rejected_occlusion;
          continue;
        }
        if (std::isfinite(front_z)) ++report.occlusion_supported_candidate_views;
        else ++report.occlusion_unsupported_candidate_views;
      }
      const double distance_score = 1.0 / (1.0 + 0.03 * p_c.z());
      const double center_u = (uv.x() - calibration.camera.cx) / calibration.camera.fx;
      const double center_v = (uv.y() - calibration.camera.cy) / calibration.camera.fy;
      const double incidence_cos = 1.0 / std::sqrt(1.0 + center_u * center_u + center_v * center_v);
      if (incidence_cos < config.color_incidence_min_cos) {
        ++report.rejected_quality;
        saw_incidence = true;
        continue;
      }

      const double gx = pixelGray(gray[ci], u + 1, v) - pixelGray(gray[ci], u - 1, v);
      const double gy = pixelGray(gray[ci], u, v + 1) - pixelGray(gray[ci], u, v - 1);
      const double gradient = std::hypot(gx, gy);
      const double exposure = pixelGray(gray[ci], u, v) / 255.0;
      const bool edge_rejected = gradient > kEdgeRejectGradient;
      const bool overexposed = exposure > kMaxExposureGray;
      const bool underexposed = exposure < kMinExposureGray;
      const bool exposure_rejected = overexposed || underexposed;
      if (edge_rejected) ++report.rejected_edge;
      if (overexposed) ++report.rejected_overexposure;
      if (underexposed) ++report.rejected_underexposure;

      const double sharpness = std::min(1.0, gradient / 40.0);
      const double score = distance_score * (0.5 + 0.5 * incidence_cos) *
                           (0.7 + 0.3 * sharpness) *
                           (0.8 + 0.2 * (1.0 - std::abs(exposure - 0.5)));
      const cv::Vec3b bgr = pixelBgr(camera.image, u, v);
      Observation obs;
      obs.rgb = cv::Vec3d(bgr[2], bgr[1], bgr[0]);
      obs.score = score;
      obs.time_delta_s = std::abs(camera.stamp - point.timestamp);
      obs.camera_index = ci;
      obs.stamp = camera.stamp;
      obs.u = uv.x(); obs.v = uv.y(); obs.depth = p_c.z();
      ++report.candidates;
      ++views;

      if (edge_rejected || exposure_rejected) {
        // Last-resort actual pixel color. Saturated pixels contain no recovered
        // texture; another normal view is always preferred when available.
        if (!have_fallback || obs.score > fallback.score) {
          fallback = obs;
          have_fallback = true;
          fallback_edge = edge_rejected;
          fallback_overexposed = overexposed;
          fallback_underexposed = underexposed;
        }
        continue;
      }

      if (!have_best || obs.score > best.score) {
        best = obs;
        have_best = true;
      }
      if (!have_nearest || obs.time_delta_s < nearest.time_delta_s ||
          (obs.time_delta_s == nearest.time_delta_s && obs.score > nearest.score)) {
        nearest = obs;
        have_nearest = true;
      }

      if (observation_count < max_views) {
        observations[observation_count++] = obs;
      } else {
        int worst = 0;
        for (int i = 1; i < observation_count; ++i) {
          if (observations[i].score < observations[worst].score) worst = i;
        }
        if (obs.score > observations[worst].score) observations[worst] = obs;
      }
    }

    cv::Vec3d selected(0, 0, 0);
    Observation selected_observation;
    std::uint8_t selection_path = 1;
    bool colored = false;
    bool consensus = false;
    bool used_fallback = false;
    if (have_best) {
      selected = best.rgb;
      selected_observation = best;
      selection_path = 1;
      colored = true;
      if (selection == "nearest" && have_nearest) {
        selected = nearest.rgb;
        selected_observation = nearest;
        selection_path = 2;
      } else if (selection == "medoid" || selection == "medoid_conflict") {
        const int n = observation_count;
        cv::Vec3d median = channelMedian(observations, n);
        int medoid = 0;
        double best_distance = std::numeric_limits<double>::infinity();
        for (int i = 0; i < n; ++i) {
          const cv::Vec3d delta = observations[i].rgb - median;
          const double distance = delta.dot(delta);
          const double score_key = distance - 1e-6 * observations[i].score;
          if (score_key < best_distance) {
            best_distance = score_key;
            medoid = i;
          }
        }
        if (n >= min_consensus) {
          const double best_median_distance = cv::norm(best.rgb - median);
          report.conflict_eligible_points++;
          report.best_median_distance_sum_rgb += best_median_distance;
          const bool conflict = best_median_distance > config.color_conflict_distance_rgb;
          if (selection == "medoid" || conflict) {
            if (selection == "medoid") {
              selected = observations[medoid].rgb;
              selected_observation = observations[medoid];
              selection_path = 3;
              consensus = n >= 3;
            } else if (conflict) {
              ++report.conflict_triggered_points;
              const cv::Vec3d previous = selected;
              selected = observations[medoid].rgb;
              selected_observation = observations[medoid];
              selection_path = 3;
              if (cv::norm(selected - previous) > 0.5) ++report.conflict_corrected_points;
              consensus = true;
            }
          }
        } else if (selection == "medoid" && n > 0) {
          selected = observations[medoid].rgb;
          selected_observation = observations[medoid];
          selection_path = 3;
        }
      }
    } else if (have_fallback) {
      selected = fallback.rgb;
      selected_observation = fallback;
      selection_path = 4;
      colored = true;
      used_fallback = true;
      ++report.highlight_fallback_colored;
      if (fallback_edge) ++report.fallback_edge_colored;
      if (fallback_overexposed) ++report.fallback_overexposed_colored;
      if (fallback_underexposed) ++report.fallback_underexposed_colored;
    }

    point.selected_camera_index = -1;
    point.selected_frame_id = 0;
    point.selection_path = 0;
    if (colored) {
      point.r = static_cast<std::uint8_t>(std::clamp(selected[0], 0.0, 255.0));
      point.g = static_cast<std::uint8_t>(std::clamp(selected[1], 0.0, 255.0));
      point.b = static_cast<std::uint8_t>(std::clamp(selected[2], 0.0, 255.0));
      point.has_color = true;
      point.selected_camera_index = static_cast<std::int32_t>(selected_observation.camera_index);
      point.selected_frame_id = cameras[selected_observation.camera_index].frame_id;
      point.selected_image_stamp = selected_observation.stamp;
      point.selected_u = selected_observation.u;
      point.selected_v = selected_observation.v;
      point.selected_depth_m = selected_observation.depth;
      point.selected_score = selected_observation.score;
      point.selection_path = selection_path;
      ++report.colored;
      if (consensus) ++report.consensus_medoid_colored;
      if (used_fallback) {
        // Counts are additionally split by the rejection reason above.
      }
    } else if (saw_in_frame && saw_incidence) {
      ++report.uncolored_in_frame_incidence;
    } else if (saw_depth) {
      ++report.uncolored_depth_no_in_frame;
    } else if (saw_valid_projection) {
      ++report.uncolored_outside_no_depth;
    } else if (saw_camera) {
      ++report.uncolored_behind_or_invalid_projection;
    } else {
      ++report.uncolored_no_pose_or_image;
    }
    report.mean_views += static_cast<double>(views);
  }

  if (report.points > 0) {
    report.mean_views /= static_cast<double>(report.points);
    if (report.conflict_eligible_points > 0) {
      report.mean_best_median_distance_rgb =
          report.best_median_distance_sum_rgb /
          static_cast<double>(report.conflict_eligible_points);
    }
  }
  return report;
}

}  // namespace super_livo_mapping_e
