#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct OptimizationConfig;
struct MappingConfig;

// Continuous-time IMU noise densities:
//   gyro_noise      [rad/s/sqrt(s)]
//   acc_noise       [m/s^2/sqrt(s)]
//   bias_*_noise    [bias-unit/sqrt(s)] for the bias random walk.
// The random-walk standard deviation over dt is bias_*_noise * sqrt(dt).
struct PreintParams {
  double gyro_noise{0.01};
  double acc_noise{0.1};
  double bias_gyro_noise{1e-4};
  double bias_acc_noise{1e-3};
  // A non-positive value disables the inter-sample gap check. MappingConfig
  // also supplies time.max_imu_gap_s; OptimizationConfig alone cannot.
  // Maximum gap between consecutive IMU samples. This is NOT the keyframe
  // interval: a valid 2.4 s keyframe span contains many ~5 ms IMU samples.
  double max_imu_gap_s{0.05};
  double max_integration_duration_s{30.0};
  double gyro_reintegrate_threshold{0.5};  // rad/s
  double acc_reintegrate_threshold{0.5};   // m/s^2

  PreintParams() = default;
  explicit PreintParams(const OptimizationConfig& config);
  explicit PreintParams(const MappingConfig& config);
};

enum class PreintegrationStatus {
  kOk,
  kEmpty,
  kTooFewSamples,
  kNonFinite,
  kNonPositiveDt,
  kGap,
  kMissingCoverage,
  kInvalidInterval,
  kInvalidParameters,
  kNumericalFailure
};

const char* toString(PreintegrationStatus status);

struct BiasCorrectedState {
  Matrix3d dR{Matrix3d::Identity()};
  Vector3d dv{Vector3d::Zero()};
  Vector3d dp{Vector3d::Zero()};
};

// IMU measurements are specific force and angular rate in the IMU/body frame.
// Integral conventions, with all delta quantities expressed in the first IMU
// frame i:
//   R_{k+1} = R_k Exp((gyro_k - bg) dt)
//   v_{k+1} = v_k + R_k (acc_k - ba) dt
//   p_{k+1} = p_k + v_k dt + 0.5 R_k (acc_k - ba) dt^2.
// Gravity is intentionally absent here and is added by ImuFactor in world.
class Preintegration {
 public:
  using Covariance9 = Eigen::Matrix<double, 9, 9>;

  Preintegration() = default;
  Preintegration(const PreintParams& params,
                 const Vector3d& bg = Vector3d::Zero(),
                 const Vector3d& ba = Vector3d::Zero());

  // Uses the first and last supplied samples as interval endpoints. The whole
  // input is validated; invalid data rejects the integration instead of being
  // silently skipped.
  bool integrate(const std::vector<ImuSample>& samples);

  // Integrates [t_i, t_j], linearly interpolating gyro/acc at the endpoints
  // when necessary. All original samples are retained for reintegration.
  bool integrateRange(const std::vector<ImuSample>& samples, Timestamp t_i,
                     Timestamp t_j);

  // Recomputes exactly at a new bias linearization point using cached samples.
  bool reintegrate(const Vector3d& bg, const Vector3d& ba);

  // Computes the standard first-order correction from the fixed linearization
  // point. Repeated calls are idempotent. On success, the public dR/dv/dp are
  // replaced by the corrected values; linearized() and the Jacobians remain at
  // the original bias point. Returns false for non-finite input or invalid
  // preintegration. Use needsReintegration() to decide whether the correction
  // left its trusted range.
  bool applyBiasUpdate(const Vector3d& bg, const Vector3d& ba);

  bool needsReintegration(const Vector3d& bg, const Vector3d& ba) const;
  bool needsReintegration() const;
  bool correctedAt(const Vector3d& bg, const Vector3d& ba,
                   BiasCorrectedState* out) const;

  bool valid() const { return valid_; }
  bool ok() const { return valid_; }
  bool empty() const { return !valid_ || duration_ <= 0.0; }
  PreintegrationStatus status() const { return status_; }
  const std::string& error() const { return error_; }

  double duration() const { return duration_; }
  double tStart() const { return t_start_; }
  double tEnd() const { return t_end_; }
  std::size_t intervals() const { return intervals_; }

  const PreintParams& params() const { return params_; }
  const std::vector<ImuSample>& samples() const { return samples_; }
  const std::vector<ImuSample>& rawSamples() const { return samples_; }

  // biasGyro()/biasAcc() are the last applied biases. The factor explicitly
  // uses the separate linearization accessors below.
  const Vector3d& biasGyro() const { return applied_bg_; }
  const Vector3d& biasAcc() const { return applied_ba_; }
  const Vector3d& linearizedBiasGyro() const { return bg0_; }
  const Vector3d& linearizedBiasAcc() const { return ba0_; }
  const BiasCorrectedState& linearized() const { return base_; }

  // Public compatibility view: after applyBiasUpdate() these are corrected;
  // immediately after integrate/reintegrate they equal linearized().
  Matrix3d dR{Matrix3d::Identity()};
  Vector3d dv{Vector3d::Zero()};
  Vector3d dp{Vector3d::Zero()};

  // Right-local rotation Jacobian and velocity/position Jacobians with
  // respect to bias perturbations at the linearization point:
  //   dR(bg0+dbg) ~= dR0 Exp(Jr_bg dbg)
  //   dv          ~= dv0 + Jv_bg dbg + Jv_ba dba
  //   dp          ~= dp0 + Jp_bg dbg + Jp_ba dba.
  Matrix3d Jr_bg{Matrix3d::Zero()};
  Matrix3d Jv_bg{Matrix3d::Zero()};
  Matrix3d Jv_ba{Matrix3d::Zero()};
  Matrix3d Jp_bg{Matrix3d::Zero()};
  Matrix3d Jp_ba{Matrix3d::Zero()};

  // Covariance order is (rotation, velocity, position), matching the first
  // nine residual rows. Bias random walk is not included.
  Covariance9 cov{Covariance9::Zero()};

 private:
  bool runIntegration(const Vector3d& bg, const Vector3d& ba);
  bool buildIntegrationSamples(std::vector<ImuSample>* integration) const;
  bool validateRawSamples();
  void resetIntegrals();
  bool fail(PreintegrationStatus status, const std::string& message);

  PreintParams params_;
  std::vector<ImuSample> samples_;
  bool has_explicit_range_{false};
  Timestamp requested_start_{0.0};
  Timestamp requested_end_{0.0};

  Vector3d bg0_{Vector3d::Zero()};
  Vector3d ba0_{Vector3d::Zero()};
  Vector3d applied_bg_{Vector3d::Zero()};
  Vector3d applied_ba_{Vector3d::Zero()};
  BiasCorrectedState base_;

  double t_start_{0.0};
  double t_end_{0.0};
  double duration_{0.0};
  std::size_t intervals_{0};
  bool valid_{false};
  PreintegrationStatus status_{PreintegrationStatus::kEmpty};
  std::string error_{"no samples"};
};

}  // namespace super_livo_mapping_e
