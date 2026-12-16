#pragma once

#include "super_livo_b_lite/photometric.hpp"

#include <cstdint>

namespace superlivo_b_lite {

struct PatchMapBuildOptions {
  int patch_radius{2};
  double min_mean_gradient{8.0};
  double max_reference_rms{60.0};
  double sigma_gray{3.0};
  bool inflate_variance_by_sample_count{true};
};

inline bool makePhotometricMapItem(
    const cv::Mat& reference_gray, const cv::Mat& reference_rgb,
    const BodyPose& source_pose, const BodyCameraExtrinsic& extrinsic,
    const CameraIntrinsics& intrinsics, const Eigen::Vector3d& p_w,
    std::uint64_t frame, double stamp, std::uint64_t map_epoch,
    std::uint64_t anchor_id, const PatchMapBuildOptions& options,
    PhotometricObservation& item) {
  if (reference_gray.empty() || reference_gray.type() != CV_8UC1 ||
      options.patch_radius < 1 || options.patch_radius > 8 ||
      frame == 0 || !p_w.allFinite()) {
    return false;
  }
  const Projection center = projectWorldPoint(
      source_pose, extrinsic, p_w, intrinsics, 1e-3,
      options.patch_radius + 2);
  if (!center.valid) return false;

  PhotometricObservation candidate;
  candidate.anchor_id = anchor_id;
  candidate.observation_id = anchor_id;
  candidate.map_epoch = map_epoch;
  candidate.source_frame = frame;
  candidate.source_stamp = stamp;
  candidate.p_w = p_w;
  candidate.sigma_gray = options.sigma_gray;
  candidate.correlation_inflation =
      options.inflate_variance_by_sample_count
          ? static_cast<double>((2 * options.patch_radius + 1) *
                                (2 * options.patch_radius + 1))
          : 1.0;
  double gradient_sum = 0.0;
  double mean = 0.0;
  for (int dy = -options.patch_radius; dy <= options.patch_radius; ++dy) {
    for (int dx = -options.patch_radius; dx <= options.patch_radius; ++dx) {
      const Eigen::Vector2d offset(dx, dy);
      double intensity = 0, du = 0, dv = 0;
      if (!sampleGrayWithDerivative(reference_gray, center.uv + offset,
                                    intensity, du, dv)) {
        return false;
      }
      candidate.patch.offsets.push_back(offset);
      candidate.patch.intensities.push_back(intensity);
      gradient_sum += std::hypot(du, dv);
      mean += intensity;
    }
  }
  const double n = static_cast<double>(candidate.patch.intensities.size());
  mean /= n;
  double variance = 0.0;
  for (double value : candidate.patch.intensities) {
    variance += (value - mean) * (value - mean);
  }
  const double rms = std::sqrt(variance / n);
  if (gradient_sum / n < options.min_mean_gradient ||
      rms > options.max_reference_rms) {
    return false;
  }
  // RGB is retained with the map item's source projection for audit/debug.
  // It is deliberately not used by the grayscale photometric residual.
  (void)reference_rgb;
  item = std::move(candidate);
  return true;
}

}  // namespace superlivo_b_lite
