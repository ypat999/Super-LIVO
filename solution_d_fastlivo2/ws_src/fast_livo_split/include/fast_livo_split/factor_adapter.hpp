#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "fast_livo_split/factor_math.hpp"
#include "fast_livo_split/pose_utils.hpp"
#include "fast_livo_split_msgs/msg/visual_factor.hpp"

namespace fast_livo_split {

using VisualFactorMsg = fast_livo_split_msgs::msg::VisualFactor;

struct PoseObservation6 {
  bool valid{false};
  std::string reason;
  Eigen::Matrix<double, 6, 6> information{Eigen::Matrix<double, 6, 6>::Zero()};
  Eigen::Matrix<double, 6, 1> residual{Eigen::Matrix<double, 6, 1>::Zero()};
};

inline Eigen::Matrix<double, 6, 1> absolutePoseResidual(
    const Eigen::Isometry3d& T_current, const Eigen::Isometry3d& T_target) {
  Eigen::Matrix<double, 6, 1> r;
  const Eigen::Matrix3d R_err = T_current.linear().transpose() * T_target.linear();
  Eigen::AngleAxisd aa(R_err);
  double angle = aa.angle();
  Eigen::Vector3d axis = aa.axis();
  if (!std::isfinite(angle) || !axis.allFinite()) {
    angle = 0.0;
    axis.setZero();
  }
  r.head<3>() = angle * axis;
  r.tail<3>() = T_target.translation() - T_current.translation();
  return r;
}

inline PoseObservation6 poseObservation(const VisualFactorMsg& msg,
                                        const Eigen::Isometry3d& T_current,
                                        double host_stamp) {
  PoseObservation6 out;
  if (msg.kind != VisualFactorMsg::KIND_POSE_6D) {
    out.reason = "not_pose_factor";
    return out;
  }
  if (!factorFresh(msg.stamp, host_stamp, msg.max_age_s)) {
    out.reason = "stale";
    return out;
  }
  if (msg.h.size() != 36) {
    out.reason = "missing_information";
    return out;
  }
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 6; ++c)
      out.information(r, c) = msg.h[r * 6 + c];
  if (!out.information.allFinite() ||
      out.information.diagonal().minCoeff() <= 0.0) {
    out.reason = "invalid_information";
    return out;
  }
  Eigen::Isometry3d T_target = fromMsg(msg.pose_wb);
  if (msg.factor_convention == "T_target=T_delta*T_current") {
    T_target = T_target * T_current;
  } else if (msg.factor_convention == "T_target=T_current*T_delta") {
    T_target = T_current * T_target;
  }
  out.residual = absolutePoseResidual(T_current, T_target);
  if (!out.residual.allFinite()) {
    out.reason = "non_finite_residual";
    return out;
  }
  out.valid = true;
  return out;
}

struct ReprojectionAccumulator {
  bool valid{false};
  std::string reason;
  int used{0}, rejected{0};
  Eigen::Matrix<double, 6, 6> H{Eigen::Matrix<double, 6, 6>::Zero()};
  Eigen::Matrix<double, 6, 1> b{Eigen::Matrix<double, 6, 1>::Zero()};
  std::vector<Eigen::Matrix<double, 1, 6>> J_rows;
  std::vector<double> r_rows;
  std::vector<size_t> used_observation_indices;
  // sqrt(weight) for UpdateObserveFull with R=I; H/b aggregates use weight.
  std::vector<double> sqrt_weights;
  // Diagnostic counts for the first rejected reason. These do not affect
  // gating or numerical updates and are reset for each linearization attempt.
  int behind_or_invalid{0}, residual_outliers{0}, invalid_variance{0},
      invalid_weight{0}, stale_observations{0};
  double last_residual_px{0.0};
  double variance_min{0.0}, variance_median{0.0}, variance_max{0.0};
  double weight_median{0.0}, huber_median{0.0}, obs_weight_median{0.0};
};

// Convert a fixed-world-point factor from LiDAR-body to IMU-body convention.
// T_wi=T_wl*T_il^-1 and T_ic=T_il*T_lc. World points and pixels stay unchanged.
inline bool lidarFactorToImu(const Eigen::Isometry3d& T_il,
                             VisualFactorMsg& factor) {
  if (!T_il.matrix().allFinite() || factor.body_frame != "lidar") return false;
  const Eigen::Isometry3d T_wl = fromMsg(factor.pose_wb);
  const Eigen::Isometry3d T_lc = fromMsg(factor.pose_bc);
  if (!T_wl.matrix().allFinite() || !T_lc.matrix().allFinite()) return false;
  factor.pose_wb = toMsg(T_wl * T_il.inverse());
  factor.pose_bc = toMsg(T_il * T_lc);
  factor.body_frame = "imu";
  return true;
}

inline ReprojectionAccumulator accumulateReprojection(
    const VisualFactorMsg& msg, const Eigen::Isometry3d& T_wb,
    double host_stamp, const FactorGateConfig& gate = {}) {
  ReprojectionAccumulator out;
  if (msg.kind != VisualFactorMsg::KIND_REPROJECTION_M) {
    out.reason = "not_reprojection_factor";
    return out;
  }
  if (!factorFresh(msg.stamp, host_stamp,
                   std::min(gate.max_age_s, msg.max_age_s > 0 ? msg.max_age_s : gate.max_age_s))) {
    out.reason = "stale";
    return out;
  }
  const int min_observations =
      std::max(gate.min_observations, static_cast<int>(msg.min_observations));
  if (static_cast<int>(msg.observations.size()) < min_observations) {
    out.reason = "too_few_observations";
    return out;
  }

  ReprojectionModel model;
  model.T_wb = T_wb;
  model.T_bc = fromMsg(msg.pose_bc);
  model.fx = msg.fx;
  model.fy = msg.fy;
  model.cx = msg.cx;
  model.cy = msg.cy;

  std::vector<double> diagnostic_variances;
  std::vector<double> diagnostic_weights;
  std::vector<double> diagnostic_hubers;
  std::vector<double> diagnostic_obs_weights;
  double relative_outlier_threshold = 0.0;
  if (gate.relative_outlier_min_excess_px > 0.0) {
    std::vector<double> residual_norms;
    residual_norms.reserve(msg.observations.size());
    for (const auto& obs : msg.observations) {
      if (!obs.valid) continue;
      const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
      const Eigen::Vector2d uv(obs.u, obs.v);
      const auto projected = reproject(p_w, uv, model);
      if (projected.valid &&
          projected.residual.norm() <= gate.max_residual_px) {
        residual_norms.push_back(projected.residual.norm());
      }
    }
    if (residual_norms.size() >= 8) {
      const size_t mid = residual_norms.size() / 2;
      std::nth_element(residual_norms.begin(), residual_norms.begin() + mid,
                       residual_norms.end());
      const double median = residual_norms[mid];
      std::vector<double> deviations;
      deviations.reserve(residual_norms.size());
      for (double value : residual_norms) {
        deviations.push_back(std::abs(value - median));
      }
      std::nth_element(deviations.begin(), deviations.begin() + mid,
                       deviations.end());
      const double mad = deviations[mid];
      const double robust_sigma = 1.4826 * mad;
      relative_outlier_threshold =
          median + std::max(gate.relative_outlier_min_excess_px,
                            gate.relative_outlier_mad_scale * robust_sigma);
    }
  }
  for (size_t observation_index = 0;
       observation_index < msg.observations.size(); ++observation_index) {
    const auto& obs = msg.observations[observation_index];
    if (!obs.valid) { ++out.rejected; continue; }
    // obs.stamp is the fixed map anchor's last support time for B, not a
    // separate image factor. Its age inflates variance below; it must not be
    // rejected by the factor transport-latency gate.
    const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
    const Eigen::Vector2d uv(obs.u, obs.v);
    auto projected = reproject(p_w, uv, model);
    if (!projected.valid || projected.residual.norm() > gate.max_residual_px ||
        (relative_outlier_threshold > 0.0 &&
         projected.residual.norm() > relative_outlier_threshold)) {
      ++out.rejected;
      if (projected.valid) {
        ++out.residual_outliers;
        out.last_residual_px = projected.residual.norm();
      } else {
        ++out.behind_or_invalid;
      }
      continue;
    }
    double variance = std::max(gate.min_variance, obs.variance);
    if (gate.anchor_age_inflation && obs.stamp > 0.0) {
      // For B, obs.stamp carries the fixed LiDAR anchor's last successful
      // observation time. Do not confuse it with the factor exposure stamp.
      const double age = std::max(0.0, msg.stamp - obs.stamp);
      const double inflation = 1.0 + std::min(
          gate.max_age_inflation, age / std::max(1e-3, gate.anchor_age_scale_s));
      variance *= inflation * inflation;
    }
    if (!std::isfinite(variance) || variance <= 0.0) {
      ++out.rejected;
      ++out.invalid_variance;
      continue;
    }
    const double norm = projected.residual.norm();
    const double delta = std::max(1e-6, gate.huber_delta_px);
    const double current_huber =
        std::min(1.0, delta / std::max(delta, norm));
    const double huber = gate.recompute_huber
        ? current_huber
        : (gate.reuse_source_huber
               ? std::clamp(obs.weight, 0.0, 1.0)
               : current_huber);
    // In either single-Huber mode obs.weight is not multiplied again. Other
    // producers keep the legacy quality*obs.weight semantics.
    const bool single_source_weight =
        gate.reuse_source_huber || gate.recompute_huber;
    const double quality = single_source_weight
        ? std::clamp(msg.quality, 0.0, 1.0)
        : std::clamp(msg.quality * obs.weight, 0.0, 1.0);
    const double weight = quality * huber / variance;
    if (!std::isfinite(weight) || weight <= 0.0) {
      ++out.rejected;
      ++out.invalid_weight;
      continue;
    }

    const auto& J6 = projected.J_proj;
    // J6 is d(predicted projection)/d(pose), while residual=observed-predicted.
    // For minimize 0.5*||r||^2, grad=-J6^T r and H=J6^T J6; the descent
    // normal equation H dx = b therefore uses b=+J6^T r.
    out.H += weight * J6.transpose() * J6;
    out.b += weight * J6.transpose() * projected.residual;
    out.J_rows.emplace_back(J6.row(0));
    out.J_rows.emplace_back(J6.row(1));
    out.r_rows.push_back(projected.residual.x());
    out.r_rows.push_back(projected.residual.y());
    out.used_observation_indices.push_back(observation_index);
    out.sqrt_weights.push_back(std::sqrt(weight));
    out.sqrt_weights.push_back(std::sqrt(weight));
    diagnostic_variances.push_back(variance);
    diagnostic_weights.push_back(weight);
    diagnostic_hubers.push_back(huber);
    diagnostic_obs_weights.push_back(obs.weight);
    ++out.used;
  }

  const auto median_diagnostic = [](std::vector<double> values) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
  };
  out.variance_min = diagnostic_variances.empty() ? 0.0
      : *std::min_element(diagnostic_variances.begin(), diagnostic_variances.end());
  out.variance_max = diagnostic_variances.empty() ? 0.0
      : *std::max_element(diagnostic_variances.begin(), diagnostic_variances.end());
  out.variance_median = median_diagnostic(diagnostic_variances);
  out.weight_median = median_diagnostic(diagnostic_weights);
  out.huber_median = median_diagnostic(diagnostic_hubers);
  out.obs_weight_median = median_diagnostic(diagnostic_obs_weights);

  if (out.used < min_observations || !out.H.allFinite() || !out.b.allFinite()) {
    out.reason = "insufficient_valid_observations";
    out.H.setZero();
    out.b.setZero();
    return out;
  }

  if (!(gate.max_information > 0.0) || !std::isfinite(gate.max_information)) {
    out.reason = "invalid_information_cap";
    out.H.setZero();
    out.b.setZero();
    return out;
  }
  const double hnorm = out.H.norm();
  if (hnorm > gate.max_information) {
    const double scale = gate.max_information / hnorm;
    out.H *= scale;
    out.b *= scale;
    // UpdateObserveFull consumes whitened rows. Scaling each sqrt(weight) by
    // sqrt(scale) produces exactly the same H and b as the capped aggregate.
    const double row_scale = std::sqrt(scale);
    for (double& w : out.sqrt_weights) w *= row_scale;
  }
  out.valid = true;
  return out;
}

// One sequential information-form EKF update after the host's LIO update.
// The current posterior is the prior mean, hence dx_prior=0; only a joint
// in-LIO iteration would need the pre-LIO state_propagat residual term.
// H6/b6 are J^T J and +J^T r (J=d(predicted)/d(pose), r=observed-predicted),
// already whitened by accumulateReprojection. The host owns state/time semantics.
// FL2's state layout is R(0..2), p(3..5), exposure(6), velocity(7..9),
// gyro bias(10..12), accel bias(13..15), gravity(16..18). A pose-6 measurement
// must not add the solve's zeros/coupling values to slots 6..18.
template <int N>
inline Eigen::Matrix<double, N, 1> fl2PoseOnlyDelta(
    const Eigen::Matrix<double, N, 1>& full_dx) {
  static_assert(N >= 7, "FL2 pose state must contain exposure slot 6");
  Eigen::Matrix<double, N, 1> out = full_dx;
  out[6] = 0.0;
  if constexpr (N > 7) out.tail(N - 7).setZero();
  return out;
}

// Apply only the modelled pose block without FL2's third-party Exp(v1,v2,v3)
// shortcut: that helper returns I for angles <= 1e-5 rad, silently discarding
// typical deferred visual rotations. FL2 uses right-multiplied body rotation
// and world-frame additive position. Other state slots are copied unchanged.
template <typename State>
inline void applyFl2PoseOnlyDelta(State& state,
                                  const Eigen::Matrix<double, 19, 1>& full_dx) {
  const auto dx_pose = fl2PoseOnlyDelta<19>(full_dx);
  const double inv_expo_before = state.inv_expo_time;
  const Eigen::Vector3d vel_before = state.vel_end;
  const Eigen::Vector3d bg_before = state.bias_g;
  const Eigen::Vector3d ba_before = state.bias_a;
  const Eigen::Vector3d gravity_before = state.gravity;
  const double dr_norm = dx_pose.template head<3>().norm();
  if (dr_norm > 0.0) {
    state.rot_end = state.rot_end *
        Eigen::AngleAxisd(dr_norm, dx_pose.template head<3>() / dr_norm)
            .toRotationMatrix();
  }
  state.pos_end += dx_pose.template segment<3>(3);
  state.inv_expo_time = inv_expo_before;
  state.vel_end = vel_before;
  state.bias_g = bg_before;
  state.bias_a = ba_before;
  state.gravity = gravity_before;
}

// Experimental full-state counterpart. Pose uses the same small-angle-safe
// commit as above; all other modelled error slots are applied additively.
template <typename State>
inline void applyFl2FullStateDelta(
    State& state, const Eigen::Matrix<double, 19, 1>& dx) {
  applyFl2PoseOnlyDelta(state, dx);
  state.inv_expo_time += dx[6];
  state.vel_end += dx.template segment<3>(7);
  state.bias_g += dx.template segment<3>(10);
  state.bias_a += dx.template segment<3>(13);
  state.gravity += dx.template segment<3>(16);
}

template <int N>
inline bool poseInformationUpdate(
    const Eigen::Matrix<double, N, N>& prior_cov,
    const Eigen::Matrix<double, 6, 6>& H6,
    const Eigen::Matrix<double, 6, 1>& b6,
    Eigen::Matrix<double, N, 1>& dx,
    Eigen::Matrix<double, N, N>& posterior_cov,
    const Eigen::Matrix<double, N, 1>* prior_error = nullptr) {
  if (!prior_cov.allFinite() || !H6.allFinite() || !b6.allFinite()) return false;
  if (prior_error && !prior_error->allFinite()) return false;
  const Eigen::Matrix<double, N, N> P0 = 0.5 * (prior_cov + prior_cov.transpose());
  Eigen::LDLT<Eigen::Matrix<double, N, N>> ldlt(P0);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return false;
  const Eigen::Matrix<double, N, N> Y0 = P0.inverse();
  if (!Y0.allFinite()) return false;
  Eigen::Matrix<double, N, N> Y = Y0;
  Y.template topLeftCorner<6, 6>() += H6;
  const Eigen::Matrix<double, N, N> P = Y.inverse();
  if (!P.allFinite()) return false;
  // Iterated EKF around x_i=x0+e_i:
  //   (P0^-1 + H^T H) delta = H^T r - P0^-1 e_i.
  // At the first iteration e_i=0 and this reduces to the original sequential
  // post-LIO update. Omitting the prior term on later iterations would treat
  // the accumulated correction as unconstrained by the LIO prior.
  Eigen::Matrix<double, N, 1> information = Eigen::Matrix<double, N, 1>::Zero();
  if (prior_error) information = -Y0 * (*prior_error);
  information.template head<6>() += b6;
  dx = P * information;
  posterior_cov = 0.5 * (P + P.transpose());
  return dx.allFinite() && posterior_cov.allFinite();
}

// Covariance for committing only the six pose rows of the Kalman gain.
// H6 = L^T L is the 6x6 pose information matrix. The full gain is
// K = P0[:,0:6] L^T (I + L P0pp L^T)^-1; this function retains only K's
// pose rows for the mean commit and uses the Joseph form over all N states.
template <int N>
inline bool poseOnlyJosephCovariance(
    const Eigen::Matrix<double, N, N>& prior_cov,
    const Eigen::Matrix<double, 6, 6>& H6,
    Eigen::Matrix<double, N, N>& posterior_cov) {
  const Eigen::Matrix<double, N, N> P0 = 0.5 * (prior_cov + prior_cov.transpose());
  Eigen::LDLT<Eigen::Matrix<double, N, N>> ldlt(P0);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return false;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(H6);
  const double eigen_scale = std::max(1.0, es.eigenvalues().cwiseAbs().maxCoeff());
  if (es.info() != Eigen::Success ||
      es.eigenvalues().minCoeff() < -1e-10 * eigen_scale) return false;
  Eigen::Matrix<double, 6, 6> L = Eigen::Matrix<double, 6, 6>::Zero();
  for (int i = 0; i < 6; ++i) {
    if (es.eigenvalues()[i] <= 0.0) continue;
    L.row(i) = std::sqrt(es.eigenvalues()[i]) * es.eigenvectors().col(i).transpose();
  }
  const Eigen::Matrix<double, 6, 6> P0pp = P0.template topLeftCorner<6, 6>();
  const Eigen::Matrix<double, 6, 6> S =
      Eigen::Matrix<double, 6, 6>::Identity() + L * P0pp * L.transpose();
  const Eigen::Matrix<double, 6, 6> Sinv = S.inverse();
  if (!Sinv.allFinite()) return false;
  const Eigen::Matrix<double, N, 6> K_full =
      P0.template leftCols<6>() * L.transpose() * Sinv;
  Eigen::Matrix<double, N, 6> K = Eigen::Matrix<double, N, 6>::Zero();
  K.template topRows<6>() = K_full.template topRows<6>();
  Eigen::Matrix<double, N, N> KH = Eigen::Matrix<double, N, N>::Zero();
  KH.template leftCols<6>() = K * L;
  const Eigen::Matrix<double, N, N> I_KH =
      Eigen::Matrix<double, N, N>::Identity() - KH;
  posterior_cov = I_KH * P0 * I_KH.transpose() + K * K.transpose();
  posterior_cov = 0.5 * (posterior_cov + posterior_cov.transpose());
  return posterior_cov.allFinite();
}

}  // namespace fast_livo_split
