#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"

namespace super_livo_c_split {

constexpr int kFl2StateDim = 19;
using Cov19 = Eigen::Matrix<double, kFl2StateDim, kFl2StateDim>;
using Pose6 = Eigen::Matrix<double, 6, 1>;
using Info6 = Eigen::Matrix<double, 6, 6>;

struct Fl2Pose6State {
  Eigen::Isometry3d T_wi{Eigen::Isometry3d::Identity()};
  Cov19 cov{Cov19::Identity() * 0.01};
  // Non-pose blocks are carried here only to make the no-write contract
  // executable in tests and explicit at the host adapter boundary.
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d bias_gyro{Eigen::Vector3d::Zero()};
  Eigen::Vector3d bias_accel{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gravity{Eigen::Vector3d::Zero()};
  double exposure{1.0};
};

struct Fl2Pose6Options {
  double max_age_s{0.20};
  double max_future_s{0.02};
  double max_residual_px{60.0};
  int min_observations{8};
  double min_variance{0.25};
  double max_information{1e12};
  double max_translation_m{0.05};
  double max_rotation_deg{2.0};
};

// Sequence 0 means "no sequence" and is never deduplicated. A future factor
// is not consumed; every completed attempt (applied/rejected/stale/zero) is.
class Fl2SequenceGate {
 public:
  bool duplicate(uint64_t sequence) const {
    return sequence != 0 && sequence <= last_consumed_;
  }
  void consume(uint64_t sequence) {
    if (sequence != 0) last_consumed_ = sequence;
  }
  uint64_t last_consumed() const { return last_consumed_; }

 private:
  uint64_t last_consumed_{0};
};

struct Fl2Pose6Result {
  bool applied{false};
  std::string reason{"not_run"};
  int rows{0};
  Pose6 dx{Pose6::Zero()};
  Eigen::Isometry3d T_before{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_after{Eigen::Isometry3d::Identity()};
};

inline Eigen::Matrix3d expRotation(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) return Eigen::Matrix3d::Identity() + fast_livo_split::skew(w);
  const Eigen::Vector3d axis = w / angle;
  return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

// Apply one factor to FL2's IMU pose and covariance. No velocity, bias,
// gravity or exposure value is modified. This is deliberately a pose-6 update,
// not a reconstruction of FL2's original photometric 19D update.
inline Fl2Pose6Result applyFl2Pose6Factor(
    const fast_livo_split_msgs::msg::VisualFactor& factor, double host_stamp,
    Fl2Pose6State& state, const Fl2Pose6Options& options = {}) {
  using Msg = fast_livo_split_msgs::msg::VisualFactor;
  Fl2Pose6Result result;
  result.T_before = state.T_wi;
  result.T_after = state.T_wi;

  const auto reject = [&](const std::string& reason) {
    result.reason = reason;
    result.T_after = state.T_wi;
    return result;
  };
  if (factor.schema_version < 2 || factor.schema_version > Msg::SCHEMA_VERSION) {
    return reject("bad_schema");
  }
  if (factor.body_frame != "imu") return reject("body_frame_mismatch");
  if (!fast_livo_split::factorFresh(factor.stamp, host_stamp, options.max_age_s)) {
    return reject("stale_or_clock");
  }
  if (factor.stamp > host_stamp + options.max_future_s) return reject("future_stamp");
  if (!state.T_wi.matrix().allFinite() || !state.cov.allFinite()) {
    return reject("non_finite_state");
  }

  Info6 H = Info6::Zero();
  Pose6 b = Pose6::Zero();
  if (factor.kind == Msg::KIND_REPROJECTION_M) {
    fast_livo_split::FactorGateConfig gate;
    gate.max_age_s = options.max_age_s;
    gate.max_residual_px = options.max_residual_px;
    gate.min_observations = options.min_observations;
    gate.min_variance = options.min_variance;
    gate.max_information = options.max_information;
    auto acc = fast_livo_split::accumulateReprojection(
        factor, state.T_wi, host_stamp, gate);
    if (!acc.valid) return reject(acc.reason.empty() ? "invalid_reprojection" : acc.reason);
    H = acc.H;
    b = acc.b;
    result.rows = acc.used;
  } else if (factor.kind == Msg::KIND_POSE_6D) {
    auto obs = fast_livo_split::poseObservation(factor, state.T_wi, host_stamp);
    if (!obs.valid) return reject(obs.reason.empty() ? "invalid_pose" : obs.reason);
    H = obs.information;
    b = H * obs.residual;
    result.rows = 6;
  } else {
    return reject("unsupported_kind");
  }

  if (!H.allFinite() || !b.allFinite() ||
      H.diagonal().minCoeff() < 0.0 || H.norm() <= 1e-12) {
    return reject("invalid_information");
  }
  if (b.norm() <= 1e-15) {
    result.reason = "zero_residual";
    return result;
  }
  const double hnorm = H.norm();
  if (hnorm > options.max_information) {
    const double scale = options.max_information / hnorm;
    H *= scale;
    b *= scale;
  }
  H = 0.5 * (H + H.transpose());

  const Info6 P66 = state.cov.block<6, 6>(0, 0);
  const Info6 A = Info6::Identity() + P66 * H;
  Eigen::FullPivLU<Info6> lu(A);
  if (!lu.isInvertible()) return reject("singular_prior_information");
  result.dx = lu.solve(P66 * b);
  if (!result.dx.allFinite()) return reject("non_finite_update");

  const double dt = result.dx.tail<3>().norm();
  const double dr = result.dx.head<3>().norm() * 180.0 / M_PI;
  if (dt > options.max_translation_m || dr > options.max_rotation_deg) {
    return reject("update_limit_exceeded");
  }

  // Covariance update with a square root of the PSD information matrix. Each
  // nonzero eigencomponent is treated as a unit-noise virtual measurement.
  // Joseph form remains valid even when the sign of the mean correction is
  // handled separately in information form above.
  Eigen::SelfAdjointEigenSolver<Info6> eig(H);
  if (eig.info() != Eigen::Success) return reject("information_eigen_failure");
  std::vector<int> positive;
  for (int i = 0; i < 6; ++i) {
    if (eig.eigenvalues()[i] > 1e-10 * std::max(1.0, eig.eigenvalues().maxCoeff())) {
      positive.push_back(i);
    }
  }
  if (positive.empty()) return reject("rank_deficient_information");
  Eigen::MatrixXd L(static_cast<int>(positive.size()), 6);
  for (int row = 0; row < static_cast<int>(positive.size()); ++row) {
    const int i = positive[row];
    L.row(row) = std::sqrt(std::max(0.0, eig.eigenvalues()[i])) *
                 eig.eigenvectors().col(i).transpose();
  }
  const int m = static_cast<int>(positive.size());
  const Eigen::MatrixXd LP = L * P66;
  const Eigen::MatrixXd S = Eigen::MatrixXd::Identity(m, m) + LP * L.transpose();
  const Eigen::MatrixXd K =
      state.cov.block<kFl2StateDim, 6>(0, 0) * L.transpose() * S.inverse();
  if (!K.allFinite()) return reject("non_finite_gain");
  Eigen::Matrix<double, kFl2StateDim, 6> KL = K * L;
  Cov19 KH = Cov19::Zero();
  KH.block<kFl2StateDim, 6>(0, 0) = KL;
  const Cov19 I = Cov19::Identity();
  const Cov19 I_KH = I - KH;
  Cov19 cov_new = I_KH * state.cov * I_KH.transpose() + K * K.transpose();
  cov_new = 0.5 * (cov_new + cov_new.transpose());
  if (!cov_new.allFinite()) return reject("non_finite_covariance");

  state.T_wi.linear() = state.T_wi.linear() * expRotation(result.dx.head<3>());
  state.T_wi.translation() += result.dx.tail<3>();
  state.cov = cov_new;
  result.T_after = state.T_wi;
  result.applied = true;
  result.reason = "applied";
  return result;
}

}  // namespace super_livo_c_split
