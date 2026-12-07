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
  for (const auto& obs : msg.observations) {
    if (!obs.valid) { ++out.rejected; continue; }
    if (!factorFresh(msg.stamp, obs.stamp > 0.0 ? obs.stamp : msg.stamp,
                     gate.max_age_s)) {
      ++out.rejected;
      ++out.stale_observations;
      continue;
    }
    const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
    const Eigen::Vector2d uv(obs.u, obs.v);
    auto projected = reproject(p_w, uv, model);
    if (!projected.valid || projected.residual.norm() > gate.max_residual_px) {
      ++out.rejected;
      if (projected.valid) {
        ++out.residual_outliers;
        out.last_residual_px = projected.residual.norm();
      } else {
        ++out.behind_or_invalid;
      }
      continue;
    }
    const double variance = std::max(gate.min_variance, obs.variance);
    if (!std::isfinite(variance) || variance <= 0.0) {
      ++out.rejected;
      ++out.invalid_variance;
      continue;
    }
    const double norm = projected.residual.norm();
    const double huber = norm <= 1.0 ? 1.0 : 1.0 / std::max(1.0, norm);
    const double quality = std::clamp(msg.quality * obs.weight, 0.0, 1.0);
    const double weight = quality * huber / variance;
    if (!std::isfinite(weight) || weight <= 0.0) {
      ++out.rejected;
      ++out.invalid_weight;
      continue;
    }

    const auto& J6 = projected.J_proj;
    out.H += weight * J6.transpose() * J6;
    out.b += weight * J6.transpose() * projected.residual;
    out.J_rows.emplace_back(J6.row(0));
    out.J_rows.emplace_back(J6.row(1));
    out.r_rows.push_back(projected.residual.x());
    out.r_rows.push_back(projected.residual.y());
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
// H6/b6 are J^T J and J^T r (r=observed-predicted), already whitened by
// accumulateReprojection. The host owns state/time semantics.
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

template <int N>
inline bool poseInformationUpdate(const Eigen::Matrix<double, N, N>& prior_cov,
                                  const Eigen::Matrix<double, 6, 6>& H6,
                                  const Eigen::Matrix<double, 6, 1>& b6,
                                  Eigen::Matrix<double, N, 1>& dx,
                                  Eigen::Matrix<double, N, N>& posterior_cov) {
  if (!prior_cov.allFinite() || !H6.allFinite() || !b6.allFinite()) return false;
  const Eigen::Matrix<double, N, N> P0 = 0.5 * (prior_cov + prior_cov.transpose());
  Eigen::LDLT<Eigen::Matrix<double, N, N>> ldlt(P0);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return false;
  const Eigen::Matrix<double, N, N> Y0 = P0.inverse();
  if (!Y0.allFinite()) return false;
  Eigen::Matrix<double, N, N> Y = Y0;
  Y.template topLeftCorner<6, 6>() += H6;
  const Eigen::Matrix<double, N, N> P = Y.inverse();
  if (!P.allFinite()) return false;
  Eigen::Matrix<double, N, 1> information = Eigen::Matrix<double, N, 1>::Zero();
  information.template head<6>() = b6;
  dx = P * information;
  posterior_cov = 0.5 * (P + P.transpose());
  return dx.allFinite() && posterior_cov.allFinite();
}

}  // namespace fast_livo_split
