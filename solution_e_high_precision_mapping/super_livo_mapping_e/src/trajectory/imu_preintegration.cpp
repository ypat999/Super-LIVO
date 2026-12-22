#include "super_livo_mapping_e/trajectory/imu_preintegration.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {
namespace {

constexpr double kTimeToleranceS = 1e-10;

bool finiteVector(const Vector3d& v) { return v.allFinite(); }

bool validNoise(double sigma) {
  return std::isfinite(sigma) && sigma >= 0.0;
}

ImuSample interpolateSample(const ImuSample& a, const ImuSample& b,
                            Timestamp t) {
  const double dt = b.stamp - a.stamp;
  const double alpha = (t - a.stamp) / dt;
  ImuSample out;
  out.stamp = t;
  out.raw_stamp = t;
  out.gyro = a.gyro + alpha * (b.gyro - a.gyro);
  out.acc = a.acc + alpha * (b.acc - a.acc);
  out.bag_index = a.bag_index;
  return out;
}

}  // namespace

PreintParams::PreintParams(const OptimizationConfig& config)
    : gyro_noise(config.imu_gyro_noise),
      acc_noise(config.imu_acc_noise),
      bias_gyro_noise(config.imu_gyro_bias_noise),
      bias_acc_noise(config.imu_acc_bias_noise) {}

PreintParams::PreintParams(const MappingConfig& config)
    : PreintParams(config.optimization) {
  max_imu_gap_s = config.time.max_imu_gap_s;
}

const char* toString(PreintegrationStatus status) {
  switch (status) {
    case PreintegrationStatus::kOk: return "ok";
    case PreintegrationStatus::kEmpty: return "empty";
    case PreintegrationStatus::kTooFewSamples: return "too_few_samples";
    case PreintegrationStatus::kNonFinite: return "nonfinite";
    case PreintegrationStatus::kNonPositiveDt: return "nonpositive_dt";
    case PreintegrationStatus::kGap: return "gap";
    case PreintegrationStatus::kMissingCoverage: return "missing_coverage";
    case PreintegrationStatus::kInvalidInterval: return "invalid_interval";
    case PreintegrationStatus::kInvalidParameters: return "invalid_parameters";
    case PreintegrationStatus::kNumericalFailure: return "numerical_failure";
  }
  return "unknown";
}

Preintegration::Preintegration(const PreintParams& params, const Vector3d& bg,
                               const Vector3d& ba)
    : params_(params), bg0_(bg), ba0_(ba), applied_bg_(bg), applied_ba_(ba) {}

void Preintegration::resetIntegrals() {
  dR.setIdentity();
  dv.setZero();
  dp.setZero();
  Jr_bg.setZero();
  Jv_bg.setZero();
  Jv_ba.setZero();
  Jp_bg.setZero();
  Jp_ba.setZero();
  cov.setZero();
  base_ = BiasCorrectedState();
}

bool Preintegration::fail(PreintegrationStatus status,
                          const std::string& message) {
  resetIntegrals();
  valid_ = false;
  status_ = status;
  error_ = message;
  duration_ = 0.0;
  intervals_ = 0;
  return false;
}

bool Preintegration::integrate(const std::vector<ImuSample>& samples) {
  has_explicit_range_ = false;
  requested_start_ = 0.0;
  requested_end_ = 0.0;
  samples_ = samples;
  return runIntegration(applied_bg_, applied_ba_);
}

bool Preintegration::integrateRange(const std::vector<ImuSample>& source_samples,
                                    Timestamp t_i, Timestamp t_j) {
  if (!std::isfinite(t_i) || !std::isfinite(t_j) || t_j - t_i <= 0.0) {
    has_explicit_range_ = true;
    requested_start_ = t_i;
    requested_end_ = t_j;
    samples_.clear();
    return fail(PreintegrationStatus::kInvalidInterval,
                "integration interval must be finite and have positive length");
  }

  // Sort a local copy deterministically. The bag audit retains the original
  // out-of-order events; integration must not reject every later interval for
  // two sub-millisecond reorderings elsewhere in a 66 s stream.
  std::vector<ImuSample> samples = source_samples;
  for (const auto& sample : samples) {
    if (!std::isfinite(sample.stamp)) {
      samples_.clear();
      return fail(PreintegrationStatus::kNonFinite,
                  "non-finite IMU timestamp in source buffer");
    }
  }
  std::stable_sort(samples.begin(), samples.end(),
                   [](const ImuSample& a, const ImuSample& b) { return a.stamp < b.stamp; });
  if (samples.empty()) {
    samples_.clear();
    return fail(PreintegrationStatus::kMissingCoverage,
                "no IMU samples for requested interval");
  }
  if (t_i < samples.front().stamp - kTimeToleranceS ||
      t_j > samples.back().stamp + kTimeToleranceS) {
    samples_.clear();
    return fail(PreintegrationStatus::kMissingCoverage,
                "requested interval exceeds IMU sample coverage");
  }

  std::size_t first_at_or_after = samples.size();
  for (std::size_t k = 0; k < samples.size(); ++k) {
    if (samples[k].stamp >= t_i) {
      first_at_or_after = k;
      break;
    }
  }
  if (first_at_or_after == samples.size()) {
    samples_.clear();
    return fail(PreintegrationStatus::kMissingCoverage,
                "no sample at or before interval start");
  }

  std::size_t begin = first_at_or_after;
  if (samples[first_at_or_after].stamp > t_i) {
    if (first_at_or_after == 0) {
      samples_.clear();
      return fail(PreintegrationStatus::kMissingCoverage,
                  "interval start is before first IMU sample");
    }
    begin = first_at_or_after - 1;
  }

  std::size_t end = first_at_or_after;
  while (end < samples.size() && samples[end].stamp < t_j) ++end;
  if (end == samples.size()) {
    samples_.clear();
    return fail(PreintegrationStatus::kMissingCoverage,
                "no sample at or after interval end");
  }

  samples_.assign(samples.begin() + static_cast<std::ptrdiff_t>(begin),
                  samples.begin() + static_cast<std::ptrdiff_t>(end + 1));
  has_explicit_range_ = true;
  requested_start_ = t_i;
  requested_end_ = t_j;
  return runIntegration(applied_bg_, applied_ba_);
}

bool Preintegration::validateRawSamples() {
  if (samples_.empty()) {
    return fail(PreintegrationStatus::kEmpty, "no IMU samples");
  }
  if (samples_.size() < 2) {
    return fail(PreintegrationStatus::kTooFewSamples,
                "at least two IMU samples are required");
  }
  for (const auto& sample : samples_) {
    if (!std::isfinite(sample.stamp) || !finiteVector(sample.gyro) ||
        !finiteVector(sample.acc)) {
      return fail(PreintegrationStatus::kNonFinite,
                  "IMU timestamp, gyro or acc contains NaN/Inf");
    }
  }
  for (std::size_t k = 1; k < samples_.size(); ++k) {
    const double dt = samples_[k].stamp - samples_[k - 1].stamp;
    if (!std::isfinite(dt)) {
      return fail(PreintegrationStatus::kNonFinite,
                  "non-finite IMU sample interval");
    }
    if (dt <= 0.0) {
      std::ostringstream oss;
      oss << "non-positive IMU dt at sample " << k << ": " << dt;
      return fail(PreintegrationStatus::kNonPositiveDt, oss.str());
    }
  }
  return true;
}

bool Preintegration::buildIntegrationSamples(
    std::vector<ImuSample>* integration) const {
  if (!has_explicit_range_) {
    *integration = samples_;
    return true;
  }

  const double t_i = requested_start_;
  const double t_j = requested_end_;
  integration->clear();
  integration->reserve(samples_.size() + 2);

  auto appendEndpoint = [&](Timestamp t) -> bool {
    for (const auto& sample : samples_) {
      if (std::abs(sample.stamp - t) <= kTimeToleranceS) {
        ImuSample exact = sample;
        exact.stamp = t;
        integration->push_back(exact);
        return true;
      }
    }
    for (std::size_t k = 1; k < samples_.size(); ++k) {
      const ImuSample& a = samples_[k - 1];
      const ImuSample& b = samples_[k];
      if (a.stamp < t && b.stamp > t) {
        integration->push_back(interpolateSample(a, b, t));
        return true;
      }
    }
    return false;
  };

  if (!appendEndpoint(t_i)) {
    return false;
  }
  for (const auto& sample : samples_) {
    if (sample.stamp > t_i + kTimeToleranceS &&
        sample.stamp < t_j - kTimeToleranceS) {
      integration->push_back(sample);
    }
  }
  if (!appendEndpoint(t_j)) {
    return false;
  }

  // Do not allow an interpolation endpoint to produce a zero/negative dt.
  for (std::size_t k = 1; k < integration->size(); ++k) {
    if ((*integration)[k].stamp <= (*integration)[k - 1].stamp) return false;
  }
  return integration->size() >= 2;
}

bool Preintegration::runIntegration(const Vector3d& bg, const Vector3d& ba) {
  resetIntegrals();
  t_start_ = requested_start_;
  t_end_ = requested_end_;
  duration_ = 0.0;
  intervals_ = 0;

  if (!finiteVector(bg) || !finiteVector(ba)) {
    return fail(PreintegrationStatus::kNonFinite,
                "bias linearization point contains NaN/Inf");
  }
  if (!validNoise(params_.gyro_noise) || !validNoise(params_.acc_noise) ||
      !validNoise(params_.bias_gyro_noise) ||
      !validNoise(params_.bias_acc_noise) ||
      !std::isfinite(params_.max_imu_gap_s) || params_.max_imu_gap_s < 0.0 ||
      !std::isfinite(params_.gyro_reintegrate_threshold) ||
      params_.gyro_reintegrate_threshold <= 0.0 ||
      !std::isfinite(params_.acc_reintegrate_threshold) ||
      params_.acc_reintegrate_threshold <= 0.0) {
    return fail(PreintegrationStatus::kInvalidParameters,
                "invalid IMU noise, gap or reintegration parameters");
  }
  if (!validateRawSamples()) return false;

  std::vector<ImuSample> samples;
  if (!buildIntegrationSamples(&samples)) {
    return fail(PreintegrationStatus::kMissingCoverage,
                "cannot interpolate requested IMU interval endpoints");
  }

  t_start_ = samples.front().stamp;
  t_end_ = samples.back().stamp;
  duration_ = t_end_ - t_start_;
  intervals_ = samples.size() - 1;
  if (!(duration_ > 0.0) || !std::isfinite(duration_)) {
    return fail(PreintegrationStatus::kInvalidInterval,
                "integrated IMU duration must be positive and finite");
  }

  bg0_ = bg;
  ba0_ = ba;
  applied_bg_ = bg;
  applied_ba_ = ba;

  const Matrix3d I3 = Matrix3d::Identity();
  const Covariance9 I9 = Covariance9::Identity();
  Eigen::Matrix<double, 6, 6> Qc = Eigen::Matrix<double, 6, 6>::Zero();
  Qc.block<3, 3>(0, 0) =
      I3 * (params_.gyro_noise * params_.gyro_noise);
  Qc.block<3, 3>(3, 3) = I3 * (params_.acc_noise * params_.acc_noise);

  for (std::size_t k = 0; k + 1 < samples.size(); ++k) {
    const ImuSample& s = samples[k];
    const double dt = samples[k + 1].stamp - s.stamp;
    if (!(dt > 0.0) || !std::isfinite(dt)) {
      return fail(PreintegrationStatus::kNonPositiveDt,
                  "integration interval has non-positive/non-finite dt");
    }
    if (params_.max_imu_gap_s > 0.0 && dt > params_.max_imu_gap_s) {
      std::ostringstream oss;
      oss << "IMU gap " << dt << " s exceeds maximum "
          << params_.max_imu_gap_s << " s before sample " << k + 1;
      return fail(PreintegrationStatus::kGap, oss.str());
    }

    const Vector3d wm = s.gyro - bg0_;
    const Vector3d am = s.acc - ba0_;
    const Vector3d w_dt = wm * dt;
    const Matrix3d R = dR;
    const Matrix3d A = expSO3(w_dt);
    const Matrix3d Jr = rightJacobianSO3(w_dt);

    // The old Jacobians must be used throughout this interval.
    const Matrix3d Jr_bg_old = Jr_bg;
    const Matrix3d Jv_bg_old = Jv_bg;
    const Matrix3d Jv_ba_old = Jv_ba;

    Jr_bg = A.transpose() * Jr_bg_old - Jr * dt;
    Jv_bg = Jv_bg_old - R * hat(am) * Jr_bg_old * dt;
    Jv_ba = Jv_ba_old - R * dt;
    Jp_bg = Jp_bg + Jv_bg_old * dt -
            0.5 * R * hat(am) * Jr_bg_old * dt * dt;
    Jp_ba = Jp_ba + Jv_ba_old * dt - 0.5 * R * dt * dt;

    dp += dv * dt + 0.5 * R * am * dt * dt;
    dv += R * am * dt;
    dR = R * A;

    // Error-state covariance propagation in (theta, v, p) order.
    Eigen::Matrix<double, 9, 9> Fc = Eigen::Matrix<double, 9, 9>::Zero();
    Fc.block<3, 3>(0, 0) = -hat(wm);
    Fc.block<3, 3>(3, 0) = -R * hat(am);
    Fc.block<3, 3>(6, 3) = I3;
    Eigen::Matrix<double, 9, 6> Gc = Eigen::Matrix<double, 9, 6>::Zero();
    Gc.block<3, 3>(0, 0) = I3;
    Gc.block<3, 3>(3, 3) = -R;
    const Covariance9 Fd = I9 + Fc * dt;
    cov = Fd * cov * Fd.transpose() +
          Gc * Qc * Gc.transpose() * dt;
    cov = 0.5 * (cov + cov.transpose());

    if (!dR.allFinite() || !dv.allFinite() || !dp.allFinite() ||
        !Jr_bg.allFinite() || !Jv_bg.allFinite() || !Jv_ba.allFinite() ||
        !Jp_bg.allFinite() || !Jp_ba.allFinite() || !cov.allFinite()) {
      return fail(PreintegrationStatus::kNumericalFailure,
                  "non-finite intermediate preintegration result");
    }
  }

  Eigen::Quaterniond q(dR);
  if (!std::isfinite(q.norm()) || q.norm() < 1e-12) {
    return fail(PreintegrationStatus::kNumericalFailure,
                "invalid integrated rotation");
  }
  q.normalize();
  dR = q.toRotationMatrix();
  base_ = BiasCorrectedState{dR, dv, dp};
  status_ = PreintegrationStatus::kOk;
  error_.clear();
  valid_ = true;
  return true;
}

bool Preintegration::reintegrate(const Vector3d& bg, const Vector3d& ba) {
  return runIntegration(bg, ba);
}

bool Preintegration::correctedAt(const Vector3d& bg, const Vector3d& ba,
                                 BiasCorrectedState* out) const {
  if (out == nullptr || !valid_ || !finiteVector(bg) || !finiteVector(ba)) {
    return false;
  }
  const Vector3d dbg = bg - bg0_;
  const Vector3d dba = ba - ba0_;
  if (!dbg.allFinite() || !dba.allFinite()) return false;

  BiasCorrectedState corrected;
  corrected.dR = base_.dR * expSO3(Jr_bg * dbg);
  corrected.dv = base_.dv + Jv_bg * dbg + Jv_ba * dba;
  corrected.dp = base_.dp + Jp_bg * dbg + Jp_ba * dba;
  if (!corrected.dR.allFinite() || !corrected.dv.allFinite() ||
      !corrected.dp.allFinite()) {
    return false;
  }
  *out = corrected;
  return true;
}

bool Preintegration::applyBiasUpdate(const Vector3d& bg, const Vector3d& ba) {
  BiasCorrectedState corrected;
  if (!correctedAt(bg, ba, &corrected)) return false;
  dR = corrected.dR;
  dv = corrected.dv;
  dp = corrected.dp;
  applied_bg_ = bg;
  applied_ba_ = ba;
  return true;
}

bool Preintegration::needsReintegration(const Vector3d& bg,
                                        const Vector3d& ba) const {
  if (!finiteVector(bg) || !finiteVector(ba)) return true;
  return (bg - bg0_).norm() > params_.gyro_reintegrate_threshold ||
         (ba - ba0_).norm() > params_.acc_reintegrate_threshold;
}

bool Preintegration::needsReintegration() const {
  return !valid_ || needsReintegration(applied_bg_, applied_ba_);
}

}  // namespace super_livo_mapping_e
