#pragma once

#include "super_livo_b_lite/projection.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace superlivo_b_lite {

struct GrayPatch {
  // Offset of each sample relative to the projected map-point center.
  std::vector<Eigen::Vector2d> offsets;
  std::vector<double> intensities;  // Reference grayscale in [0,255].

  bool valid() const {
    return !offsets.empty() && offsets.size() == intensities.size();
  }
};

struct PhotometricObservation {
  std::uint64_t observation_id{0};
  std::uint64_t anchor_id{0};
  std::uint64_t map_epoch{0};
  std::uint64_t source_frame{0};
  double source_stamp{0.0};

  Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
  GrayPatch patch;
  double sigma_gray{3.0};
  // Pixels in one patch are correlated. Inflate each pixel's variance by the
  // patch sample count before rank-aware information compression; this is a
  // declared correlation model, not a global information cap.
  double correlation_inflation{1.0};
  double quality{1.0};
};

struct ExposureParameters {
  // Current intensity model: I_model = gain * I_current + bias.
  // Estimated and frozen for the first linearization; never part of ESKF state.
  double gain{1.0};
  double bias{0.0};
  bool frozen{false};
};

// Pre-registered, source-frame-disjoint evaluation split. Every patch from a
// held-out source frame is excluded from exposure fitting, gating, information
// construction and the ESKF update. The modulo rule is fixed before replay.
struct PhotometricSplit {
  bool enabled{false};
  std::uint64_t source_frame_modulus{5};
  std::uint64_t holdout_remainder{0};

  bool isValid() const {
    return source_frame_modulus > 0 &&
           holdout_remainder < source_frame_modulus;
  }

  bool isHoldout(std::uint64_t source_frame) const {
    return enabled && source_frame_modulus > 0 &&
           source_frame % source_frame_modulus == holdout_remainder;
  }
};

struct LinearizedPhotometricSample {
  bool valid{false};
  std::string rejection_reason;
  std::size_t patch_index{0};
  std::size_t sample_index{0};
  Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
  double reference{0.0};
  double current{0.0};
  double r{0.0};  // reference - (gain * current + bias)
  double innovation_nis{0.0};
  Eigen::Matrix<double, 1, kErrorStateDim> H{
      Eigen::Matrix<double, 1, kErrorStateDim>::Zero()};
  double variance{9.0};
};

struct PhotometricPatchResult {
  bool valid{false};
  std::string rejection_reason;
  std::uint64_t anchor_id{0};
  std::uint64_t source_frame{0};
  std::uint64_t map_epoch{0};
  Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
  std::vector<LinearizedPhotometricSample> samples;
  double reference_mean{0.0};
  double current_mean{0.0};
  double rms{0.0};
  double gradient_mean{0.0};
};

// Independent per-pixel audit. These values never feed residuals, Jacobians,
// gating, cost accumulation or ESKF updates. Invalid/unprojectable coordinates
// remain NaN rather than being serialized as the default (0,0).
struct PhotometricSampleStageAudit {
  bool center_valid{false};
  bool valid{false};
  std::string rejection_reason;
  Eigen::Vector2d uv{Eigen::Vector2d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  double depth{std::numeric_limits<double>::quiet_NaN()};
  double current{std::numeric_limits<double>::quiet_NaN()};
  double residual{std::numeric_limits<double>::quiet_NaN()};
};

inline bool sampleGrayWithDerivative(const cv::Mat& gray,
                                     const Eigen::Vector2d& uv,
                                     double& intensity, double& du,
                                     double& dv);

struct PhotometricSampleRecord {
  std::size_t observation_index{0};
  std::size_t patch_index{0};
  std::size_t sample_index{0};
  std::uint64_t anchor_id{0};
  std::uint64_t source_frame{0};
  std::uint64_t map_epoch{0};
  Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
  Eigen::Vector2d offset{Eigen::Vector2d::Zero()};
  double reference{0.0};
  bool before_patch_valid{false};
  bool after_patch_valid{false};
  std::string after_state{"not_evaluated"};
  std::string before_patch_rejection_reason;
  std::string after_patch_rejection_reason;
  PhotometricSampleStageAudit before;
  PhotometricSampleStageAudit after;
};

// Computes the exact center+offset geometry and raw intensity/residual for
// every fixed patch sample, including samples whose patch is later rejected.
// This is diagnostic-only and has no effect on the optimization path.
inline std::vector<PhotometricSampleStageAudit> auditPhotometricSampleStages(
    const PhotometricObservation& obs, const cv::Mat& gray,
    const BodyPose& host, const BodyCameraExtrinsic& extrinsic,
    const CameraIntrinsics& intrinsics, const RelativeMotion* rel,
    const ExposureParameters& exposure, double min_depth, int pixel_margin) {
  std::vector<PhotometricSampleStageAudit> stages(obs.patch.offsets.size());
  if (!obs.patch.valid() || !obs.p_w.allFinite()) {
    for (auto& stage : stages) {
      stage.rejection_reason = "INVALID_PHOTOMETRIC_INPUT";
    }
    return stages;
  }
  const BodyPose source = rel == nullptr ? host : rel->sourcePose(host);
  const Projection center = projectWorldPoint(
      source, extrinsic, obs.p_w, intrinsics, min_depth, pixel_margin + 1);
  const bool has_geometry = center.p_c.allFinite() &&
                            center.p_c.z() > min_depth;
  for (std::size_t k = 0; k < stages.size(); ++k) {
    auto& stage = stages[k];
    if (!has_geometry) {
      stage.rejection_reason = center.rejection_reason.empty()
                                   ? "CENTER_PROJECTION_INVALID"
                                   : center.rejection_reason;
      continue;
    }
    stage.depth = center.p_c.z();
    stage.uv = center.uv + obs.patch.offsets[k];
    stage.center_valid = center.valid;
    if (!center.valid) {
      stage.rejection_reason = center.rejection_reason.empty()
                                   ? "CENTER_PROJECTION_INVALID"
                                   : center.rejection_reason;
      continue;
    }
    double du = 0.0;
    double dv = 0.0;
    double intensity = 0.0;
    if (!sampleGrayWithDerivative(gray, stage.uv, intensity, du, dv)) {
      stage.rejection_reason = "PATCH_SAMPLE_OUTSIDE_IMAGE";
      continue;
    }
    stage.current = intensity;
    stage.residual = obs.patch.intensities[k] -
                     (exposure.gain * intensity + exposure.bias);
    stage.valid = std::isfinite(stage.residual);
    if (!stage.valid) stage.rejection_reason = "NON_FINITE_RESIDUAL";
  }
  return stages;
}

inline bool sampleGrayWithDerivative(const cv::Mat& gray,
                                     const Eigen::Vector2d& uv,
                                     double& intensity, double& du,
                                     double& dv) {
  if (gray.empty() || gray.type() != CV_8UC1 || !uv.allFinite()) return false;
  // A one-pixel margin is required for central differences and patch samples.
  if (uv.x() < 1.0 || uv.y() < 1.0 || uv.x() >= gray.cols - 1.0 ||
      uv.y() >= gray.rows - 1.0) {
    return false;
  }
  const int x0 = static_cast<int>(std::floor(uv.x()));
  const int y0 = static_cast<int>(std::floor(uv.y()));
  const double ax = uv.x() - x0;
  const double ay = uv.y() - y0;
  const auto at = [&](int x, int y) -> double {
    return static_cast<double>(gray.at<std::uint8_t>(y, x));
  };
  const double i00 = at(x0, y0);
  const double i10 = at(x0 + 1, y0);
  const double i01 = at(x0, y0 + 1);
  const double i11 = at(x0 + 1, y0 + 1);
  intensity = (1 - ax) * (1 - ay) * i00 + ax * (1 - ay) * i10 +
              (1 - ax) * ay * i01 + ax * ay * i11;
  du = (1 - ay) * (i10 - i00) + ay * (i11 - i01);
  dv = (1 - ax) * (i01 - i00) + ax * (i11 - i10);
  return std::isfinite(intensity) && std::isfinite(du) && std::isfinite(dv);
}

inline ExposureParameters fitFrozenExposure(
    const cv::Mat& gray, const BodyPose& host,
    const BodyCameraExtrinsic& extrinsic, const CameraIntrinsics& intrinsics,
    const RelativeMotion* rel, const std::vector<PhotometricObservation>& map,
    double min_depth, int patch_radius,
    const PhotometricSplit* split = nullptr) {
  ExposureParameters exposure;
  exposure.frozen = true;
  double gz = 0.0;
  double zz = 0.0;
  double z = 0.0;
  double sum_reference = 0.0;
  int n = 0;
  for (const auto& item : map) {
    if (split != nullptr && split->isHoldout(item.source_frame)) continue;
    const BodyPose source = rel == nullptr ? host : rel->sourcePose(host);
    const Projection center = projectWorldPoint(
        source, extrinsic, item.p_w, intrinsics, min_depth, patch_radius + 2);
    if (!center.valid) continue;
    for (std::size_t k = 0; k < item.patch.offsets.size(); ++k) {
      double intensity = 0, du = 0, dv = 0;
      if (!sampleGrayWithDerivative(gray, center.uv + item.patch.offsets[k],
                                    intensity, du, dv)) {
        continue;
      }
      const double reference = item.patch.intensities[k];
      gz += reference * intensity;
      zz += intensity * intensity;
      z += intensity;
      sum_reference += reference;
      ++n;
    }
  }
  if (n < 16 || zz <= 1e-6) return exposure;
  // reference ~= gain*current + bias. Ridge only resolves a nearly constant
  // image; it is not a pose-information weight or an update cap.
  const double n_d = static_cast<double>(n);
  const double det = n_d * zz - z * z;
  if (std::abs(det) <= 1e-9 * std::max(1.0, n_d * zz)) return exposure;
  // S = [[zz,z],[z,n]], b=[gz,sum_reference].
  exposure.gain = (n_d * gz - z * sum_reference) / det;
  exposure.bias = (zz * sum_reference - z * gz) / det;
  if (!std::isfinite(exposure.gain) || exposure.gain <= 0.0 ||
      !std::isfinite(exposure.bias) || exposure.bias < -255.0 ||
      exposure.bias > 255.0) {
    exposure.gain = 1.0;
    exposure.bias = 0.0;
  }
  return exposure;
}

// Linearizes one fixed map patch. All samples share the center projection's
// pose Jacobian under the first-order translation-only patch model.
inline PhotometricPatchResult linearizePhotometricPatch(
    const PhotometricObservation& obs, const cv::Mat& gray,
    const BodyPose& host, const BodyCameraExtrinsic& extrinsic,
    const CameraIntrinsics& intrinsics, const RelativeMotion* rel,
    const ExposureParameters& exposure, double min_depth, int pixel_margin,
    double max_rms) {
  PhotometricPatchResult result;
  result.anchor_id = obs.anchor_id;
  result.source_frame = obs.source_frame;
  result.map_epoch = obs.map_epoch;
  result.p_w = obs.p_w;
  if (!obs.patch.valid() || !obs.p_w.allFinite() ||
      !std::isfinite(obs.sigma_gray) || obs.sigma_gray <= 0.0 ||
      !std::isfinite(exposure.gain) || exposure.gain <= 0.0 ||
      !std::isfinite(exposure.bias)) {
    result.rejection_reason = "INVALID_PHOTOMETRIC_INPUT";
    return result;
  }
  const BodyPose source = rel == nullptr ? host : rel->sourcePose(host);
  const Projection center = projectWorldPoint(
      source, extrinsic, obs.p_w, intrinsics, min_depth, pixel_margin + 1);
  if (!center.valid) {
    result.rejection_reason = center.rejection_reason;
    return result;
  }

  Eigen::Matrix<double, kPoseDim, kPoseDim> T_source_host =
      Eigen::Matrix<double, kPoseDim, kPoseDim>::Identity();
  if (rel != nullptr) T_source_host = rel->stateTransform(host.R_wb);
  const Eigen::Matrix<double, 2, kPoseDim> J_center =
      center.J_pose * T_source_host;

  const double variance_inflation =
      std::max(1.0, obs.correlation_inflation);
  result.samples.reserve(obs.patch.offsets.size());
  double squared_error = 0.0;
  double reference_sum = 0.0;
  double current_sum = 0.0;
  double gradient_sum = 0.0;
  for (std::size_t k = 0; k < obs.patch.offsets.size(); ++k) {
    const Eigen::Vector2d uv = center.uv + obs.patch.offsets[k];
    double intensity = 0, du = 0, dv = 0;
    if (!sampleGrayWithDerivative(gray, uv, intensity, du, dv)) {
      result.samples.clear();
      result.rejection_reason = "PATCH_SAMPLE_OUTSIDE_IMAGE";
      return result;
    }
    const double reference = obs.patch.intensities[k];
    LinearizedPhotometricSample sample;
    sample.valid = true;
    sample.patch_index = 0;
    sample.sample_index = k;
    sample.uv = uv;
    sample.reference = reference;
    sample.current = intensity;
    sample.r = reference - (exposure.gain * intensity + exposure.bias);
    Eigen::RowVector2d dI_du(du, dv);
    // ESKF contract: r = z - h and H = dh/dx. Here z is the reference
    // intensity and h = gain*I_current(uv(x)) + bias, hence the positive sign.
    sample.H.block<1, kPoseDim>(0, 0) =
        exposure.gain * dI_du * J_center;
    sample.variance = obs.sigma_gray * obs.sigma_gray * variance_inflation;
    if (!std::isfinite(sample.r) || !sample.H.allFinite()) {
      result.samples.clear();
      result.rejection_reason = "NON_FINITE_PHOTOMETRIC_JACOBIAN";
      return result;
    }
    squared_error += sample.r * sample.r;
    reference_sum += reference;
    current_sum += intensity;
    gradient_sum += std::hypot(du, dv);
    result.samples.push_back(std::move(sample));
  }
  const double n = static_cast<double>(result.samples.size());
  result.reference_mean = reference_sum / n;
  result.current_mean = current_sum / n;
  result.rms = std::sqrt(squared_error / n);
  result.gradient_mean = gradient_sum / n;
  if (!std::isfinite(result.rms) || result.rms > max_rms) {
    result.samples.clear();
    result.rejection_reason = "PATCH_RMS_ABOVE_LIMIT";
    return result;
  }
  result.valid = true;
  return result;
}

struct PhotometricInformationBlock {
  std::uint64_t anchor_id{0};
  std::uint64_t source_frame{0};
  int dimensions{0};
  Eigen::Matrix<double, 6, kErrorStateDim> H{
      Eigen::Matrix<double, 6, kErrorStateDim>::Zero()};
  Eigen::Matrix<double, 6, 1> r{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Matrix<double, 6, 6> R{Eigen::Matrix<double, 6, 6>::Identity()};
  double raw_cost{0.0};
};

// Rank-aware whitening of one patch's independent pixel rows. With R=I, the
// retained rows reproduce the original H^T H and H^T r on the 6 pose columns.
inline bool compressPhotometricPatch(const PhotometricPatchResult& patch,
                                     PhotometricInformationBlock& block) {
  const int n = static_cast<int>(patch.samples.size());
  if (n == 0) return false;
  // Only the six pose columns are nonzero. Keep A at n x 6 so the eigenvector
  // projection A*v has matching dimensions in debug and release builds.
  Eigen::MatrixXd A(n, kPoseDim);
  Eigen::VectorXd r(n);
  for (int i = 0; i < n; ++i) {
    const auto& sample = patch.samples[i];
    const double inv_sigma = 1.0 / std::sqrt(sample.variance);
    A.row(i) = sample.H.head<6>() * inv_sigma;
    r(i) = sample.r * inv_sigma;
  }
  const Eigen::Matrix<double, 6, 6> info = A.transpose() * A;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(info);
  if (eig.info() != Eigen::Success) return false;
  const double max_eig = std::max(1.0, eig.eigenvalues().maxCoeff());
  block = PhotometricInformationBlock{};
  block.anchor_id = patch.anchor_id;
  block.source_frame = patch.source_frame;
  block.raw_cost = r.squaredNorm();
  for (int k = 0; k < 6; ++k) {
    const double lambda = eig.eigenvalues()[k];
    if (lambda <= 1e-10 * max_eig) continue;
    const double root = std::sqrt(lambda);
    const auto v = eig.eigenvectors().col(k);
    block.H.row(block.dimensions).head<6>() = root * v.transpose();
    block.r(block.dimensions) = (A * v).dot(r) / root;
    block.R(block.dimensions, block.dimensions) = 1.0;
    ++block.dimensions;
  }
  return block.dimensions > 0 && block.H.allFinite() && block.r.allFinite();
}

}  // namespace superlivo_b_lite
