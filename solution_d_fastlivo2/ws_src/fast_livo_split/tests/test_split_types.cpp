#include <cmath>
#include <cstdlib>
#include <iostream>

#include <Eigen/Core>
#include <Eigen/src/Core/util/Memory.h>
#include <pcl/filters/voxel_grid.h>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/factor_math.hpp"
#include "fast_livo_split/message_conversion.hpp"
#include "fast_livo_split/point_geometry.hpp"

using namespace fast_livo_split;

namespace {

int failures = 0;

void check(bool condition, const std::string& what) {
  if (!condition) {
    std::cerr << "FAIL: " << what << "\n";
    ++failures;
  }
}

Eigen::Isometry3d pose(const Eigen::Vector3d& t, const Eigen::Vector3d& axis,
                       double angle) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
  T.translation() = t;
  return T;
}

void testCoordinates() {
  struct Group {
    Eigen::Vector3d t_il, axis_il;
    double angle_il;
    Eigen::Vector3d t_lc, axis_lc;
    double angle_lc;
  };
  const Group groups[3] = {
      {{0.011, 0.023, -0.044}, {1, 0, 0}, 0.02,
       {0.018, -0.15, -0.04}, {0.2, 0.8, 0.1}, -0.4},
      {{-0.041, 0.007, 0.019}, {0.4, -0.7, 0.2}, 0.31,
       {0.052, 0.031, 0.006}, {-0.3, 0.5, 0.8}, 0.77},
      {{0.0, -0.028, 0.063}, {0.8, 0.1, -0.4}, -0.63,
       {-0.025, 0.09, 0.014}, {0.7, 0.2, -0.5}, -1.08},
  };
  for (int i = 0; i < 3; ++i) {
    const auto& g = groups[i];
    const Eigen::Isometry3d T_wi = pose(
        {1.0 + i, -2.0 + 0.4 * i, 0.5 - 0.2 * i}, {0.3, -0.2, 0.9}, 0.7);
    const Eigen::Isometry3d T_il = pose(g.t_il, g.axis_il, g.angle_il);
    const Eigen::Isometry3d T_lc = pose(g.t_lc, g.axis_lc, g.angle_lc);
    const Eigen::Isometry3d T_wl = imuPoseToLidar(T_wi, T_il);
    check((lidarPoseToImu(T_wl, T_il).matrix() - T_wi.matrix()).norm() < 1e-12,
          "T_wl -> T_wi round trip group " + std::to_string(i));
    const Eigen::Isometry3d T_wc_from_l = cameraPoseFromLidar(T_wl, T_lc);
    const Eigen::Isometry3d T_wc_from_i = T_wi * T_il * T_lc;
    check((T_wc_from_l.matrix() - T_wc_from_i.matrix()).norm() < 1e-12,
          "T_wc = T_wi*T_il*T_lc group " + std::to_string(i));

    Eigen::Isometry3d out_wl, out_wi;
    check(lidarImuPosesFromState(T_wl, true, T_il, out_wl, out_wi),
          "lidar state conversion valid group " + std::to_string(i));
    check((out_wl.matrix() - T_wl.matrix()).isZero(1e-12),
          "Super T_state=T_wl preserved group " + std::to_string(i));
    check((out_wi.matrix() - T_wi.matrix()).isZero(1e-12),
          "T_wi=T_wl*T_il^-1 group " + std::to_string(i));
    check(lidarImuPosesFromState(T_wi, false, T_il, out_wl, out_wi),
          "imu state conversion valid group " + std::to_string(i));
    check((out_wl.matrix() - T_wl.matrix()).isZero(1e-12),
          "legacy imu state still derives T_wl group " + std::to_string(i));

    const Eigen::Vector3d v_l(0.8, -0.3, 0.15);
    const Eigen::Vector3d omega_l(0.2, -0.1, 0.45);
    const Eigen::Vector3d bg_l(0.01, -0.02, 0.03);
    const Eigen::Vector3d ba_l(0.11, -0.07, 0.05);
    const auto imu_state = lidarStateToImu(
        T_wl, T_il, v_l, omega_l, bg_l, ba_l);
    const Eigen::Vector3d lever_l =
        T_il.linear().transpose() * T_il.translation();
    const Eigen::Vector3d expected_v = v_l -
        T_wl.linear() * omega_l.cross(lever_l);
    check((imu_state.v_w_imu - expected_v).norm() < 1e-12 &&
              (imu_state.bg_i - T_il.linear() * bg_l).norm() < 1e-12 &&
              (imu_state.ba_i - T_il.linear() * ba_l).norm() < 1e-12,
          "lidar-aligned velocity origin and bias axes converted group " +
              std::to_string(i));
    // Differentiate p_wi=p_wl-R_wl*lever for a pure body angular velocity.
    const Eigen::Vector3d expected_origin_velocity =
        -T_wl.linear() * omega_l.cross(lever_l);
    const double eps = 1e-6;
    const Eigen::Matrix3d dR_l = Eigen::AngleAxisd(
        (omega_l * eps).norm(),
        (omega_l * eps).normalized()).toRotationMatrix();
    Eigen::Isometry3d T_wl_dt = T_wl;
    T_wl_dt.linear() = T_wl.linear() * dR_l;
    const Eigen::Vector3d finite_difference =
        (lidarPoseToImu(T_wl_dt, T_il).translation() -
         T_wi.translation()) / eps;
    check((finite_difference - expected_origin_velocity).norm() < 2e-6,
          "IMU-origin velocity sign agrees with pose finite difference " +
              std::to_string(i));

    const Eigen::Vector3d p_l(0.4, -0.2, 3.0);
    const Eigen::Vector3d p_w = transformPoint(T_wl, p_l);
    const Eigen::Vector3d p_l_back = T_wl.inverse() * p_w;
    check((p_l - p_l_back).norm() < 1e-12,
          "body-world point round trip group " + std::to_string(i));

    const Eigen::Isometry3d msg_roundtrip = fromMsg(toMsg(T_wi));
    check((msg_roundtrip.matrix() - T_wi.matrix()).norm() < 1e-10,
          "pose/quaternion xyzw round trip group " + std::to_string(i));

    // Finite-difference check of d(T_wi=T_wl*T_il^-1) in the two interfaces'
    // right-body rotation / world-additive position error coordinates.
    const Eigen::Matrix<double, 6, 6> A_cov =
        lidarImuPoseCovarianceJacobian(T_wi, T_il);
    const double h = 1e-7;
    for (int col = 0; col < 6; ++col) {
      Eigen::Vector3d dr = Eigen::Vector3d::Zero();
      Eigen::Vector3d dp = Eigen::Vector3d::Zero();
      if (col < 3) dr[col] = h; else dp[col - 3] = h;
      Eigen::Isometry3d T_wl_plus = T_wl;
      T_wl_plus.linear() = T_wl.linear() *
          Eigen::AngleAxisd(dr.norm(), dr.normalized()).toRotationMatrix();
      T_wl_plus.translation() += dp;
      const Eigen::Isometry3d T_wi_plus = lidarPoseToImu(T_wl_plus, T_il);
      const Eigen::Matrix3d dR =
          T_wi.linear().transpose() * T_wi_plus.linear();
      const Eigen::AngleAxisd daa(dR);
      const Eigen::Vector3d dtheta = daa.angle() * daa.axis();
      const Eigen::Vector3d dpos = T_wi_plus.translation() - T_wi.translation();
      if ((dtheta - h * A_cov.block<3, 1>(0, col)).norm() > 2e-6 ||
          (dpos - h * A_cov.block<3, 1>(3, col)).norm() > 2e-6) {
        check(false, "lidar->imu covariance Jacobian col " + std::to_string(col));
      }
    }
  }
}

void testPoseHistory() {
  PoseHistory history(8);
  const auto T0 = pose({0, 0, 0}, {0, 0, 1}, 0.0);
  const auto T1 = pose({1, 0, 0}, {0, 0, 1}, M_PI_2);
  check(history.add(10.0, T0), "history add t0");
  check(history.add(11.0, T1), "history add t1");
  Eigen::Isometry3d T;
  check(history.lookup(10.5, T, 2.0) == PoseLookupStatus::kOk, "interpolate middle");
  check(std::abs(T.translation().x() - 0.5) < 1e-12, "linear translation interpolation");
  const double yaw = std::atan2(T.linear()(1, 0), T.linear()(0, 0));
  check(std::abs(yaw - M_PI_4) < 1e-10, "shortest slerp interpolation");
  check(history.lookup(9.9, T) == PoseLookupStatus::kOutOfRange,
        "no extrapolation before");
  check(history.lookup(11.1, T) == PoseLookupStatus::kOutOfRange,
        "no extrapolation after");
  check(history.lookup(10.5, T, 0.2) == PoseLookupStatus::kGapTooLarge,
        "maximum interpolation gap");
  check(!history.add(11.0, T1), "duplicate timestamp rejected");
  check(!history.add(10.9, T1), "out-of-order timestamp rejected");
  check(!history.add(std::numeric_limits<double>::quiet_NaN(), T1),
        "NaN timestamp rejected");
}

void testMessages() {
  fast_livo_split_msgs::msg::LioFrame frame;
  frame.schema_version = fast_livo_split_msgs::msg::LioFrame::SCHEMA_VERSION;
  const auto T_wi = pose({1, 2, 3}, {0, 1, 0}, 0.3);
  const auto T_wl = imuPoseToLidar(T_wi, Eigen::Isometry3d::Identity());
  Eigen::MatrixXd P = Eigen::MatrixXd::Identity(19, 19);
  fillState(frame.state, T_wi, 123.25, T_wl, T_wl, true, {0, 0, 0},
            {0, 0, 0}, {0, 0, 0}, {0, 0, -9.81}, 1.0, P, "fl2-19");
  frame.header.stamp = stampSeconds(123.25);
  frame.pose_time = 123.25;
  frame.image_cut_time = 123.10;
  frame.image_time = 123.10;
  frame.map_mode = frame.MAP_POINT_VARS;
  std::string error;
  check(validateFrame(frame, error), "valid LioFrame: " + error);
  check(std::abs(framePoseTime(frame) - 123.25) < 1e-9,
        "explicit pose_time used");
  check(std::abs(frameImageCutTime(frame) - 123.10) < 1e-9,
        "image cut differs from pose/scan time");
  check(frame.state.covariance.size() == 19 * 19, "19x19 covariance serialized");
  check(!frame.state.has_full_state,
        "fillState does not infer full navigation state from covariance");
  Eigen::MatrixXd bad_full = P;
  bad_full(15, 15) = std::numeric_limits<double>::quiet_NaN();
  fillState(frame.state, T_wi, 123.25, T_wl, T_wl, true, {0, 0, 0},
            {0, 0, 0}, {0, 0, 0}, {0, 0, -9.81}, 1.0, bad_full, "superlio-18");
  check(frame.state.covariance_dim == 6 && frame.state.covariance.size() == 36,
        "invalid non-pose block degrades to 6x6 pose covariance");
  check(!frame.state.has_full_state, "degraded covariance is not full state");
  bad_full.setIdentity();
  bad_full(3, 4) = std::numeric_limits<double>::infinity();
  fillState(frame.state, T_wi, 123.25, T_wl, T_wl, true, {0, 0, 0},
            {0, 0, 0}, {0, 0, 0}, {0, 0, -9.81}, 1.0, bad_full, "superlio-18");
  check(frame.state.covariance_dim == 0 && frame.state.covariance.empty(),
        "invalid pose block emits no covariance");
  check(fromMsg(frame.state.odom.pose.pose).translation().z() == 3.0,
        "message state translation");

  CloudI cloud;
  cloud.push_back(pcl::PointXYZI(1.f, 2.f, 3.f, 4.f));
  const auto cloud_msg = toCloudMsg(cloud, 123.25, "body");
  CloudI decoded;
  check(fromCloudMsg(cloud_msg, decoded, &error), "PointCloud2 conversion: " + error);
  check(decoded.size() == 1 && decoded[0].x == 1.f && decoded[0].intensity == 4.f,
        "point fields preserved");

  frame.schema_version = 2;
  frame.pose_time = 0.0;
  check(validateFrame(frame, error), "v2 state-header fallback accepted: " + error);
  check(std::abs(framePoseTime(frame) - 123.25) < 1e-9,
        "v2 pose time falls back to state odom header");
  frame.schema_version = 3;
  check(!validateFrame(frame, error), "v3 missing explicit pose_time rejected");
  frame.pose_time = 123.25;
  check(validateFrame(frame, error), "v3 pose_time restored");
  frame.schema_version = 999;
  check(!validateFrame(frame, error), "schema version rejected");

  fast_livo_split_msgs::msg::VisualFactor left;
  left.kind = left.KIND_POSE_6D;
  left.body_frame = "lidar";
  left.factor_convention = "T_target=T_delta*T_current";
  left.pose_wb = toMsg(pose({0.1, 0.2, -0.05}, {0, 0, 1}, 0.02));
  const Eigen::Isometry3d T_il = pose({0.01, 0.02, -0.04}, {0, 0, 1}, 0.03);
  const Eigen::Isometry3d T_lc = pose({0.05, -0.03, 0.08}, {0, 1, 0}, 0.1);
  left.pose_bc = toMsg(T_lc);
  const auto left_before = fromMsg(left.pose_wb);
  check(convertFactorBody(left, "imu", T_il), "left pose body conversion");
  check((fromMsg(left.pose_wb).matrix() - left_before.matrix()).isZero(1e-12),
        "world-left delta unchanged by lever arm");
  check((fromMsg(left.pose_bc).matrix() - (T_il * T_lc).matrix()).isZero(1e-12),
        "T_ic=T_il*T_lc");

  fast_livo_split_msgs::msg::VisualFactor right = left;
  right.body_frame = "lidar";
  right.factor_convention = "T_target=T_current*T_delta";
  right.pose_wb = left.pose_wb;
  const auto right_delta = fromMsg(right.pose_wb);
  check(convertFactorBody(right, "imu", T_il), "right pose body conversion");
  check((fromMsg(right.pose_wb).matrix() -
         (T_il * right_delta * T_il.inverse()).matrix()).isZero(1e-12),
        "right-body delta conjugated");

  Eigen::Matrix<double, 19, 1> full_dx;
  for (int i = 0; i < 19; ++i) full_dx[i] = static_cast<double>(i + 1);
  const auto pose_dx = fl2PoseOnlyDelta<19>(full_dx);
  check(pose_dx.head<6>() == full_dx.head<6>(), "FL2 pose dx preserves slots 0..5");
  check(pose_dx.segment<13>(6).isZero(0.0),
        "FL2 pose dx freezes exposure/velocity/bias/gravity");
}

void testReprojectionJacobian() {
  for (int sample = 0; sample < 3; ++sample) {
    ReprojectionModel model;
    model.T_wb = pose({sample * 0.4, -0.3, 0.2},
                      {0.2, -0.5, 0.8}, 0.25 * sample - 0.2);
    model.T_bc = pose({0.02, -0.1, 0.03}, {0.1, 0.9, 0.2}, -0.15);
    model.fx = 700.0;
    model.fy = 705.0;
    model.cx = 640.0;
    model.cy = 512.0;
    const double depth = 2.0 + sample * 5.0;
    const Eigen::Vector3d p_w =
        model.T_wb * (Eigen::Vector3d(0.3, -0.2, 0.0) +
                      Eigen::Vector3d(0, 0, depth));
    const Eigen::Vector2d observed(640 + 20 * sample, 512 - 10 * sample);
    const auto result = reproject(p_w, observed, model);
    check(result.valid, "reprojection valid sample " + std::to_string(sample));

    const double h = 1e-6;
    for (int col = 0; col < 6; ++col) {
      ReprojectionModel plus = model, minus = model;
      Eigen::Vector3d d = Eigen::Vector3d::Zero();
      if (col < 3) d[col] = 1.0;
      if (col < 3) {
        plus.T_wb.linear() = model.T_wb.linear() * Eigen::AngleAxisd(h, d).toRotationMatrix();
        minus.T_wb.linear() = model.T_wb.linear() * Eigen::AngleAxisd(-h, d).toRotationMatrix();
      } else {
        d[col - 3] = h;
        plus.T_wb.translation() += d;
        minus.T_wb.translation() -= d;
      }
      const auto rp = reproject(p_w, observed, plus);
      const auto rm = reproject(p_w, observed, minus);
      check(rp.valid && rm.valid, "finite difference states valid");
      const Eigen::Vector2d numerical = (rp.uv - rm.uv) / (2 * h);
      for (int row = 0; row < 2; ++row) {
        const double analytic = result.J_proj(row, col);
        const double tol = std::max(1e-5, 1e-3 * std::abs(analytic));
        check(std::abs(numerical[row] - analytic) <= tol,
              "projection Jacobian sample=" + std::to_string(sample) +
                  " row=" + std::to_string(row) + " col=" + std::to_string(col) +
                  " numeric=" + std::to_string(numerical[row]) +
                  " analytic=" + std::to_string(analytic));
      }
    }
  }

  ReprojectionModel model;
  model.fx = model.fy = 700;
  Eigen::Vector3d behind(0, 0, -1);
  check(!reproject(behind, {0, 0}, model).valid, "behind camera rejected");
  check(!reproject({std::numeric_limits<double>::quiet_NaN(), 0, 1}, {0, 0}, model).valid,
        "NaN point rejected");
  check(factorFresh(10.0, 10.1, 0.2), "fresh factor boundary");
  check(!factorFresh(10.0, 10.3, 0.2), "stale factor rejected");
}

void testFactorAdapter() {
  const auto T = pose({0.2, -0.1, 0.3}, {0.2, 0.4, 0.8}, 0.35);
  VisualFactorMsg pose_factor;
  pose_factor.kind = VisualFactorMsg::KIND_POSE_6D;
  pose_factor.stamp = 10.0;
  pose_factor.max_age_s = 0.2;
  pose_factor.pose_wb = toMsg(T);
  for (int i = 0; i < 6; ++i) pose_factor.h[i * 6 + i] = 100.0;
  auto pose_obs = poseObservation(pose_factor, T, 10.1);
  check(pose_obs.valid, "6D pose factor accepted");
  check(pose_obs.residual.norm() < 1e-10, "zero residual at identical pose");
  check(!poseObservation(pose_factor, T, 10.5).valid, "stale 6D pose factor rejected");

  VisualFactorMsg factor;
  factor.kind = VisualFactorMsg::KIND_REPROJECTION_M;
  factor.stamp = 20.0;
  factor.max_age_s = 0.2;
  const Eigen::Isometry3d T_bc =
      pose({0.04, -0.02, 0.07}, {0.3, -0.8, 0.5}, 0.21);
  factor.pose_bc = toMsg(T_bc);
  factor.fx = factor.fy = 700.0;
  factor.cx = 640.0;
  factor.cy = 512.0;
  factor.quality = 1.0;
  ReprojectionModel model{T, T_bc, 700, 700, 640, 512};
  for (int i = 0; i < 12; ++i) {
    const Eigen::Vector3d p_w = T * Eigen::Vector3d(
        -1.0 + 0.15 * i, -0.5 + 0.08 * (i % 4), 3.0 + 0.2 * (i % 3));
    const auto projected = reproject(p_w, {640, 512}, model);
    if (!projected.valid) continue;
    fast_livo_split_msgs::msg::VisualObservation obs;
    obs.valid = true;
    obs.stamp = obs.host_stamp = 20.0;
    obs.point_w.x = p_w.x();
    obs.point_w.y = p_w.y();
    obs.point_w.z = p_w.z();
    obs.u = projected.uv.x();
    obs.v = projected.uv.y();
    obs.variance = 1.0;
    obs.weight = 1.0;
    factor.observations.push_back(obs);
  }
  FactorGateConfig gate;
  gate.min_observations = 8;
  auto accumulated = accumulateReprojection(factor, T, 20.05, gate);
  check(accumulated.valid && accumulated.used >= 8, "m-dimensional factor accepted");
  check(accumulated.b.norm() < 1e-6, "zero reprojection residuals give b=0");
  check(accumulated.J_rows.size() == static_cast<size_t>(2 * accumulated.used) &&
        accumulated.r_rows.size() == accumulated.J_rows.size() &&
        accumulated.sqrt_weights.size() == accumulated.J_rows.size(),
        "per-row Jacobians/residuals/variances exported for UpdateObserveFull");

  const auto original_obs0 = factor.observations[0];
  factor.observations[0].point_w.x = std::numeric_limits<double>::quiet_NaN();
  auto nan_result = accumulateReprojection(factor, T, 20.05, gate);
  check(nan_result.used == accumulated.used - 1, "NaN observation rejected independently");

  // The message can require more valid points than the host gate. The final
  // count after per-observation rejection must enforce that same threshold.
  factor.min_observations = static_cast<uint32_t>(nan_result.used + 1);
  auto min_result = accumulateReprojection(factor, T, 20.05, gate);
  check(!min_result.valid && min_result.reason == "insufficient_valid_observations",
        "message min_observations enforced after invalid point rejection");
  factor.min_observations = 0;
  factor.observations[0] = original_obs0;

  // UpdateObserveFull consumes whitened rows rather than aggregate H/b. Its
  // information cap must therefore scale those rows consistently with H/b.
  factor.observations[1].u += 3.0;
  gate.max_information = 1e12;
  auto uncapped = accumulateReprojection(factor, T, 20.05, gate);
  gate.max_information = 1.0;
  auto capped = accumulateReprojection(factor, T, 20.05, gate);
  check(uncapped.valid && uncapped.b.norm() > 1e-6 && capped.valid &&
            capped.b.norm() > 0.0 && capped.H.norm() < uncapped.H.norm(),
        "information cap scales a nonzero residual");
  Eigen::Matrix<double, 6, 6> row_h = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 1> row_b = Eigen::Matrix<double, 6, 1>::Zero();
  for (size_t i = 0; i < capped.J_rows.size(); ++i) {
    const double w2 = capped.sqrt_weights[i] * capped.sqrt_weights[i];
    row_h += w2 * capped.J_rows[i].transpose() * capped.J_rows[i];
    row_b += w2 * capped.J_rows[i].transpose() * capped.r_rows[i];
  }
  check((capped.H - row_h).norm() <= 1e-9 * std::max(1.0, capped.H.norm()) &&
        (capped.b - row_b).norm() <= 1e-9 * std::max(1.0, capped.b.norm()),
        "row-wise whitening matches capped aggregate H/b");
  const double raw_hnorm = uncapped.H.norm();
  check(raw_hnorm > 1.0 && capped.J_rows.size() == uncapped.J_rows.size(),
        "cap regression exercises actual rescaling with the same rows");
  if (raw_hnorm > 1.0 && capped.J_rows.size() == uncapped.J_rows.size()) {
    const double cap_scale = 1.0 / raw_hnorm;
    check((capped.H - cap_scale * uncapped.H).norm() <=
              1e-12 * std::max(1.0, capped.H.norm()) &&
          (capped.b - cap_scale * uncapped.b).norm() <=
              1e-12 * std::max(1.0, capped.b.norm()),
          "information cap scales H and b by the same factor");
    bool sqrt_scale_ok = true;
    for (size_t i = 0; i < capped.sqrt_weights.size(); ++i) {
      const double expected = uncapped.sqrt_weights[i] * std::sqrt(cap_scale);
      if (std::abs(capped.sqrt_weights[i] - expected) >
          1e-12 * std::max(1.0, expected)) sqrt_scale_ok = false;
    }
    check(sqrt_scale_ok, "information cap scales every whitened row uniformly");
  }

  // Sign regression: J is d(prediction)/d(pose), r=observed-predicted, so
  // grad(0.5||r||^2)=-J^T r and the Gauss-Newton RHS is b=+J^T r.
  Eigen::Matrix<double, 6, 6> sign_A = uncapped.H;
  const double damping = 1e-3 * sign_A.diagonal().cwiseAbs().maxCoeff();
  sign_A.diagonal().array() += damping;
  Eigen::Matrix<double, 6, 1> sign_dx = sign_A.ldlt().solve(uncapped.b);
  check(sign_dx.allFinite() && sign_dx.norm() < 0.2,
        "reprojection sign test produces a bounded step");
  Eigen::Isometry3d sign_T = T;
  sign_T.linear() = sign_T.linear() *
      Eigen::AngleAxisd(sign_dx.head<3>().norm(),
                        sign_dx.head<3>().normalized()).toRotationMatrix();
  sign_T.translation() += sign_dx.tail<3>();
  auto sse_on_used = [&](const Eigen::Isometry3d& T_wb, bool* all_valid) {
    double total = 0.0;
    *all_valid = true;
    ReprojectionModel at_pose = model;
    at_pose.T_wb = T_wb;
    for (size_t index : capped.used_observation_indices) {
      const auto& obs = factor.observations[index];
      const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
      const Eigen::Vector2d uv(obs.u, obs.v);
      const auto projected = reproject(p_w, uv, at_pose);
      if (!projected.valid) { *all_valid = false; continue; }
      total += projected.residual.squaredNorm();
    }
    return total;
  };
  bool before_valid = false, after_valid = false;
  const double before_sq = sse_on_used(T, &before_valid);
  const double after_sq = sse_on_used(sign_T, &after_valid);
  // Check the gradient of the same fixed-weight objective as uncapped.b.
  // Recomputing Huber weights at +/-eps would differentiate the gate as well;
  // capped.b additionally includes the information-cap scale.
  std::vector<double> fixed_weights(factor.observations.size(), 0.0);
  for (size_t k = 0; k < uncapped.used_observation_indices.size(); ++k) {
    const size_t index = uncapped.used_observation_indices[k];
    if (2 * k + 1 >= uncapped.sqrt_weights.size()) continue;
    fixed_weights[index] = uncapped.sqrt_weights[2 * k] *
                           uncapped.sqrt_weights[2 * k];
  }
  for (int col = 0; col < 6; ++col) {
    const double eps = 1e-6;
    Eigen::Isometry3d tp = T, tm = T;
    Eigen::Vector3d d = Eigen::Vector3d::Zero();
    d[col < 3 ? col : col - 3] = 1.0;
    if (col < 3) {
      tp.linear() = T.linear() * Eigen::AngleAxisd(eps, d).toRotationMatrix();
      tm.linear() = T.linear() * Eigen::AngleAxisd(-eps, d).toRotationMatrix();
    } else {
      tp.translation() += eps * d;
      tm.translation() -= eps * d;
    }
    double sp = 0.0, sm = 0.0;
    for (size_t k = 0; k < uncapped.used_observation_indices.size(); ++k) {
      const size_t index = uncapped.used_observation_indices[k];
      const double weight = fixed_weights[index];
      if (weight <= 0.0) continue;
      const auto& obs = factor.observations[index];
      const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
      const Eigen::Vector2d uv(obs.u, obs.v);
      auto model_plus = model; model_plus.T_wb = tp;
      auto model_minus = model; model_minus.T_wb = tm;
      const auto pa = reproject(p_w, uv, model_plus);
      const auto pb = reproject(p_w, uv, model_minus);
      check(pa.valid && pb.valid, "gradient difference keeps the same valid set");
      if (pa.valid && pb.valid) {
        sp += weight * pa.residual.squaredNorm();
        sm += weight * pb.residual.squaredNorm();
      }
    }
    const double numeric_grad = (sp - sm) / (2 * eps);
    const double analytic_grad = -2.0 * uncapped.b[col];
    const double tolerance = std::max(2e-4, 2e-4 * std::abs(numeric_grad));
    check(std::abs(numeric_grad - analytic_grad) <= tolerance,
          "fixed-weight reprojection objective gradient col=" +
              std::to_string(col) + " numeric=" + std::to_string(numeric_grad) +
              " analytic=" + std::to_string(analytic_grad));
  }
  // Eleven points have zero residual and one has only a 3 px perturbation;
  // one damped 6D step cannot fit that outlier by 20%, but must descend.
  check(before_valid && after_valid && before_sq > 0.0 && after_sq < before_sq,
        "normal-equation step lowers same-point residual squared error: " +
            std::to_string(before_sq) + " -> " + std::to_string(after_sq));

  // Emulate the host's prior-constrained pose-only commit. The prior is weak
  // enough for the visual information to dominate but still exercises the
  // full 19-state solve and the actual FL2 state-application helper.
  Eigen::Matrix<double, 19, 19> host_cov =
      Eigen::Matrix<double, 19, 19>::Identity();
  host_cov.block<6, 6>(0, 0) *= 1e-5;
  Eigen::Matrix<double, 19, 1> host_delta;
  const Eigen::Matrix<double, 19, 1> prior_error =
      Eigen::Matrix<double, 19, 1>::Zero();
  Eigen::Matrix<double, 19, 19> host_cov_post;
  check(poseInformationUpdate<19>(host_cov, capped.H, capped.b,
                                  host_delta, host_cov_post, &prior_error),
        "prior-constrained reprojection update solves");
  struct HostState {
    Eigen::Matrix3d rot_end = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pos_end = Eigen::Vector3d::Zero();
    double inv_expo_time = 1.0;
    Eigen::Vector3d vel_end = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_g = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_a = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity{0.0, 0.0, -9.81};
  };
  HostState host_state;
  host_state.rot_end = T.linear();
  host_state.pos_end = T.translation();
  applyFl2PoseOnlyDelta(host_state, host_delta);
  Eigen::Isometry3d host_after = T;
  host_after.linear() = host_state.rot_end;
  host_after.translation() = host_state.pos_end;
  bool host_before_valid = false, host_after_valid = false;
  const double host_before_sq = sse_on_used(T, &host_before_valid);
  const double host_after_sq = sse_on_used(host_after, &host_after_valid);
  check(host_before_valid && host_after_valid && host_after_sq < host_before_sq,
        "full-state prior solve plus FL2 commit lowers residuals: " +
            std::to_string(host_before_sq) + " -> " +
            std::to_string(host_after_sq));

  // Anchor support time is not factor transport age: old fixed map points
  // inflate variance instead of being rejected as stale image observations.
  gate.max_information = 1e12;
  factor.max_age_s = 100.0;
  gate.max_age_s = 100.0;
  for (auto& obs : factor.observations) obs.stamp = 19.0;
  gate.anchor_age_inflation = false;
  auto fresh_anchors = accumulateReprojection(factor, T, 20.05, gate);
  gate.anchor_age_inflation = true;
  gate.anchor_age_scale_s = 20.0;
  auto old_anchors = accumulateReprojection(factor, T, 20.05, gate);
  check(old_anchors.valid && old_anchors.used == fresh_anchors.used &&
            old_anchors.H.norm() < fresh_anchors.H.norm() &&
            old_anchors.variance_median > fresh_anchors.variance_median,
        "old B anchors inflate variance without transport rejection");
  gate.anchor_age_inflation = false;
  factor.observations[1].weight = 0.1;
  gate.reuse_source_huber = false;
  auto double_huber = accumulateReprojection(factor, T, 20.05, gate);
  gate.reuse_source_huber = true;
  auto source_huber = accumulateReprojection(factor, T, 20.05, gate);
  check(source_huber.valid && double_huber.valid &&
            source_huber.H.norm() > double_huber.H.norm(),
        "B source Huber reuse avoids extra obs.weight quality multiply");
  gate.reuse_source_huber = false;
  gate.recompute_huber = true;
  auto current_huber = accumulateReprojection(factor, T, 20.05, gate);
  check(current_huber.valid &&
            current_huber.H.norm() > double_huber.H.norm(),
        "current-residual Huber is not multiplied by stale source weight");
  factor.observations[1].weight = 0.9;
  auto current_huber_changed_source_weight =
      accumulateReprojection(factor, T, 20.05, gate);
  check(current_huber_changed_source_weight.valid &&
            current_huber_changed_source_weight.H.isApprox(current_huber.H, 1e-12),
        "single current Huber ignores per-observation source weight");
  factor.observations[1].weight = 0.1;
  for (size_t oi = 0; oi < factor.observations.size(); ++oi) {
    factor.observations[oi].u += 8.0 + static_cast<double>(oi % 3);
  }
  auto large_residual_delta1 = accumulateReprojection(factor, T, 20.05, gate);
  gate.huber_delta_px = 2.0;
  auto delta2_huber = accumulateReprojection(factor, T, 20.05, gate);
  check(delta2_huber.valid && large_residual_delta1.valid &&
            delta2_huber.huber_median > large_residual_delta1.huber_median,
        "configurable Huber delta changes only the intended robustness scale");
  gate.huber_delta_px = 1.0;

  // A large majority-consistent residual common to all points must not be
  // mistaken for a map outlier. One extreme point is removed relative to the
  // frame median even when it is still below the absolute 60 px gate.
  gate.recompute_huber = false;
  gate.max_residual_px = 60.0;
  gate.relative_outlier_min_excess_px = 10.0;
  gate.relative_outlier_mad_scale = 6.0;
  auto relative_filtered = accumulateReprojection(factor, T, 20.05, gate);
  factor.observations[2].u += 35.0;
  auto with_outlier = accumulateReprojection(factor, T, 20.05, gate);
  check(relative_filtered.valid && with_outlier.valid &&
            with_outlier.used == relative_filtered.used - 1,
        "relative map consistency filter removes only the extreme anchor");
  gate.relative_outlier_min_excess_px = 0.0;
  auto without_relative_filter = accumulateReprojection(factor, T, 20.05, gate);
  check(without_relative_filter.used == with_outlier.used + 1,
        "relative map consistency filter defaults to disabled");
}

void testPoseInformationUpdate() {
  Eigen::Matrix<double, 19, 19> P0 =
      Eigen::Matrix<double, 19, 19>::Identity();
  P0.block<3, 3>(0, 0) *= 1e-4;
  P0.block<3, 3>(3, 3) *= 1e-2;
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H(3, 3) = 400.0;
  const Eigen::Vector3d residual_world(0.2, -0.1, 0.05);
  Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
  b.tail<3>() = H.block<3, 3>(3, 3) * residual_world;
  Eigen::Matrix<double, 19, 1> dx = Eigen::Matrix<double, 19, 1>::Zero();
  Eigen::Matrix<double, 19, 19> P1;
  check(poseInformationUpdate<19>(P0, H, b, dx, P1),
        "positive definite pose information update succeeds");
  check(dx.segment<3>(3).dot(residual_world) > 0.0,
        "position correction follows observed-minus-predicted residual");
  check(P1(3, 3) < P0(3, 3) && P1(4, 4) == P0(4, 4),
        "information decreases only observed covariance block");
  check(dx.head<3>().norm() < 1e-15,
        "unobserved rotation receives no direct correction");

  // A nonzero prior-relative error must produce a restoring prior term. This
  // is what prevents repeated relinearization from becoming N independent
  // unconstrained sequential updates.
  Eigen::Matrix<double, 19, 1> prior_error =
      Eigen::Matrix<double, 19, 1>::Zero();
  prior_error.segment<3>(3).x() = 0.01;
  Eigen::Matrix<double, 19, 1> iterative_dx;
  Eigen::Matrix<double, 19, 19> iterative_P;
  check(poseInformationUpdate<19>(P0, H, b, iterative_dx, iterative_P,
                                  &prior_error),
        "iterated update accepts prior-relative error");
  check(iterative_dx.segment<3>(3).x() < dx.segment<3>(3).x(),
        "prior error opposes accumulated visual correction");

  Eigen::Matrix<double, 19, 19> coupled_P =
      Eigen::Matrix<double, 19, 19>::Identity();
  coupled_P.topLeftCorner<6, 6>() *= 1e-4;
  coupled_P.block<3, 3>(3, 3).setIdentity() *= 1e-2;
  coupled_P.block<3, 3>(7, 7).setIdentity() *= 1e-2;
  coupled_P(3, 7) = coupled_P(7, 3) = 1e-4;
  Eigen::Matrix<double, 6, 6> info6 = Eigen::Matrix<double, 6, 6>::Zero();
  info6(3, 3) = 400.0;
  Eigen::Matrix<double, 19, 19> pose_P1;
  check(poseOnlyJosephCovariance<19>(coupled_P, info6, pose_P1),
        "pose-only Joseph covariance succeeds");
  check(pose_P1(3, 3) < coupled_P(3, 3),
        "pose-only update reduces observed position variance");
  check(std::abs(pose_P1(7, 7) - coupled_P(7, 7)) < 1e-12,
        "uncommitted velocity row keeps its prior variance");
  check(std::abs(pose_P1(7, 3) - coupled_P(7, 3)) > 0.0 &&
            std::abs(pose_P1(7, 3)) <= std::abs(coupled_P(7, 3)) + 1e-12,
        "cross covariance reflects the retained pose gain");
  check((pose_P1 - pose_P1.transpose()).norm() < 1e-12 &&
            pose_P1.allFinite(),
        "pose-only Joseph covariance remains symmetric and finite");
}

void testPclEigenAllocationAbi() {
  std::cout << "Eigen allocation: max_align=" << EIGEN_MAX_ALIGN_BYTES
            << " default_align=" << EIGEN_DEFAULT_ALIGN_BYTES
            << " malloc_already_aligned=" << EIGEN_MALLOC_ALREADY_ALIGNED
            << "\n";
#if defined(FL2_TEST_SYSTEM_PCL_EIGEN16) && !defined(FL2_TEST_NATIVE_FLAGS)
  // Ubuntu's PCL filter instantiations and Eigen use malloc-compatible
  // 16-byte storage. A native AVX build of FL2 otherwise releases a
  // PCL-produced point vector through Eigen's 32-byte aligned free path.
  check(EIGEN_MAX_ALIGN_BYTES == 16 && EIGEN_DEFAULT_ALIGN_BYTES == 16 &&
            EIGEN_MALLOC_ALREADY_ALIGNED,
        "default x86_64 build matches system PCL/Eigen allocation ABI");
#endif
  pcl::VoxelGrid<pcl::PointXYZI> voxel;
  CloudI::Ptr input(new CloudI);
  for (int i = 0; i < 256; ++i) {
    input->push_back(pcl::PointXYZI(0.01f * static_cast<float>(i % 16),
                                    0.02f * static_cast<float>(i / 16),
                                    1.0f + 0.001f * static_cast<float>(i),
                                    static_cast<float>(i)));
  }
  CloudI filtered;
  voxel.setInputCloud(input);
  voxel.setLeafSize(0.05f, 0.05f, 0.05f);
  voxel.filter(filtered);
  check(!filtered.empty(), "PCL VoxelGrid output allocation exercised");
  // Match the host's cloud-replacement pattern. The old native/portable
  // mismatch crashed while releasing exactly this kind of temporary storage.
  CloudI::Ptr replacement(new CloudI);
  *replacement = std::move(filtered);
  input = replacement;
  check(!input->empty(), "PCL filtered cloud move/replacement stays valid");
}

void testImageTimeTransport() {
  const Eigen::Isometry3d T_h = pose(
      {1.7, -2.1, 0.4}, {0.3, -0.8, 0.5}, 0.63);
  const Eigen::Isometry3d A = pose(
      {0.42, -0.17, 0.09}, {-0.7, 0.2, 0.4}, 0.11);
  const Eigen::Isometry3d T_i = T_h * A;
  const Eigen::Matrix<double, 6, 6> M =
      imageErrorFromHostPerturbation(T_h, T_i);
  check((imageErrorFromHostPerturbation(T_h, T_h) -
         Eigen::Matrix<double, 6, 6>::Identity()).norm() < 1e-12,
        "identical image/host poses use identity transport");

  const double h = 1e-7;
  ReprojectionModel model;
  model.T_wb = T_i;
  model.T_bc = pose({0.03, -0.02, 0.01}, {0.1, -0.2, 0.3}, 0.07);
  model.fx = 700;
  model.fy = 701;
  model.cx = 640;
  model.cy = 360;
  const Eigen::Vector3d p_w(2.1, -0.7, 4.2);
  const Eigen::Vector2d observed(610, 330);
  const auto base = reproject(p_w, observed, model);
  check(base.valid, "transport projection fixture is visible");
  const Eigen::Matrix<double, 2, 6> J_total =
      base.J_proj * M.template topLeftCorner<6, 6>();

  for (int col = 0; col < 6; ++col) {
    Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
    delta[col] = h;
    Eigen::Isometry3d T_h_plus = T_h;
    if (col < 3) {
      const Eigen::Vector3d dr = delta.head<3>();
      T_h_plus.linear() = T_h.linear() *
          Eigen::AngleAxisd(dr.norm(), dr.normalized()).toRotationMatrix();
    } else {
      T_h_plus.translation() += delta.tail<3>();
    }
    const Eigen::Isometry3d T_i_plus = T_h_plus * A;
    const Eigen::Matrix3d R_err = T_i.linear().transpose() * T_i_plus.linear();
    const Eigen::AngleAxisd aa(R_err);
    Eigen::Vector3d dr_i = aa.axis() * aa.angle();
    if (dr_i.norm() > M_PI) dr_i = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 6, 1> numerical;
    numerical.head<3>() = dr_i / h;
    numerical.tail<3>() = (T_i_plus.translation() - T_i.translation()) / h;
    check((numerical - M.col(col)).norm() <=
              2e-5 * std::max(1.0, M.col(col).norm()),
          "image-time transport finite difference col=" + std::to_string(col));

    auto model_plus = model;
    model_plus.T_wb = T_i_plus;
    const auto projected_plus = reproject(p_w, observed, model_plus);
    check(projected_plus.valid, "perturbed transport projection remains visible");
    const Eigen::Vector2d projected_numeric =
        (projected_plus.uv - base.uv) / h;
    check((projected_numeric - J_total.col(col)).norm() <=
              3e-4 * std::max(1.0, J_total.col(col).norm()),
          "host perturbation projection Jacobian col=" + std::to_string(col) +
              " numeric=" + std::to_string(projected_numeric.norm()) +
              " analytic=" + std::to_string(J_total.col(col).norm()));
  }
}

void testNonUnitExtrinsicHostChain() {
  const Eigen::Isometry3d T_wi = pose(
      {0.7, -1.2, 0.35}, {0.4, -0.2, 0.8}, 0.31);
  const Eigen::Isometry3d T_il = pose(
      {0.04165, 0.02326, -0.0284}, {0.2, 0.5, -0.3}, 0.13);
  const Eigen::Isometry3d T_lc = pose(
      {0.0257, -0.1048, 0.0194}, {-0.6, 0.2, 0.7}, -0.42);
  const Eigen::Isometry3d T_wl = imuPoseToLidar(T_wi, T_il);
  const Eigen::Isometry3d T_ic = T_il * T_lc;
  check((T_wl * T_lc).matrix().isApprox((T_wi * T_ic).matrix(), 1e-12),
        "non-unit T_il/T_lc preserve T_wc chain");

  VisualFactorMsg factor;
  factor.kind = VisualFactorMsg::KIND_REPROJECTION_M;
  factor.stamp = 30.0;
  factor.max_age_s = 1.0;
  factor.body_frame = "lidar";
  factor.pose_wb = toMsg(T_wl);
  factor.pose_bc = toMsg(T_lc);
  factor.fx = 646.78472;
  factor.fy = 646.65775;
  factor.cx = 313.456795;
  factor.cy = 261.399612;
  factor.quality = 1.0;
  check(lidarFactorToImu(T_il, factor) && factor.body_frame == "imu",
        "non-unit LiDAR factor converted to IMU");
  check((fromMsg(factor.pose_wb) * fromMsg(factor.pose_bc)).matrix()
            .isApprox((T_wi * T_ic).matrix(), 1e-12),
        "converted T_wi*T_ic equals original T_wl*T_lc");

  const Eigen::Isometry3d T_image = T_wi * pose(
      {0.12, -0.04, 0.03}, {-0.3, 0.7, 0.2}, 0.19);
  const Eigen::Isometry3d T_image_from_host = T_wi.inverse() * T_image;
  const Eigen::Matrix<double, 6, 6> M =
      imageErrorFromHostPerturbation(T_wi, T_image);
  ReprojectionModel model{T_image, T_ic, factor.fx, factor.fy,
                          factor.cx, factor.cy};
  for (int i = 0; i < 10; ++i) {
    const Eigen::Vector3d p_c(-0.8 + 0.16 * i, -0.35 + 0.09 * (i % 3),
                               4.0 + 0.5 * (i % 4));
    const Eigen::Vector3d p_w = T_image * T_ic * p_c;
    const auto projected = reproject(p_w, {313, 261}, model);
    fast_livo_split_msgs::msg::VisualObservation obs;
    obs.valid = true;
    obs.point_w.x = p_w.x();
    obs.point_w.y = p_w.y();
    obs.point_w.z = p_w.z();
    obs.u = projected.uv.x() + (i == 2 ? 0.7 : 0.0);
    obs.v = projected.uv.y() - (i == 5 ? 0.5 : 0.0);
    obs.variance = 4.0;
    obs.weight = 1.0;
    factor.observations.push_back(obs);
  }
  FactorGateConfig gate;
  gate.min_observations = 8;
  gate.max_age_s = 1.0;
  gate.max_information = 1e12;
  const auto image_acc = accumulateReprojection(factor, T_image, 30.0, gate);
  check(image_acc.valid && image_acc.used >= 8,
        "non-unit extrinsics image factor accumulates");
  const Eigen::Matrix<double, 6, 6> H_host =
      M.transpose() * image_acc.H * M;
  const Eigen::Matrix<double, 6, 1> b_host = M.transpose() * image_acc.b;

  Eigen::Matrix<double, 19, 19> P = Eigen::Matrix<double, 19, 19>::Identity();
  P.topLeftCorner<6, 6>() *= 1e-5;
  Eigen::Matrix<double, 19, 1> dx, P0_error = Eigen::Matrix<double, 19, 1>::Zero();
  Eigen::Matrix<double, 19, 19> P_post;
  check(poseInformationUpdate<19>(P, H_host, b_host, dx, P_post, &P0_error),
        "non-unit extrinsic host prior solve");
  struct HostState {
    Eigen::Matrix3d rot_end = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pos_end = Eigen::Vector3d::Zero();
    double inv_expo_time = 1.0;
    Eigen::Vector3d vel_end = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_g = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_a = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity{0, 0, -9.81};
  } state;
  state.rot_end = T_wi.linear();
  state.pos_end = T_wi.translation();
  applyFl2PoseOnlyDelta(state, dx);
  const Eigen::Isometry3d T_host_after = [&] {
    Eigen::Isometry3d T = T_wi;
    T.linear() = state.rot_end;
    T.translation() = state.pos_end;
    return T;
  }();
  const Eigen::Isometry3d T_image_after = T_host_after * T_image_from_host;
  auto image_sse = [&](const Eigen::Isometry3d& T_image_pose, bool* all_valid) {
    double total = 0.0;
    *all_valid = true;
    auto at_pose = model;
    at_pose.T_wb = T_image_pose;
    for (size_t index : image_acc.used_observation_indices) {
      const auto& obs = factor.observations[index];
      const Eigen::Vector3d p_w(obs.point_w.x, obs.point_w.y, obs.point_w.z);
      const Eigen::Vector2d uv(obs.u, obs.v);
      const auto projected = reproject(p_w, uv, at_pose);
      if (!projected.valid) { *all_valid = false; continue; }
      total += projected.residual.squaredNorm();
    }
    return total;
  };
  bool before_valid = false, after_valid = false;
  const double before_sq = image_sse(T_image, &before_valid);
  const double after_sq = image_sse(T_image_after, &after_valid);
  check(before_valid && after_valid && before_sq > 0.0 && after_sq < before_sq,
        "host prior solve and FL2 commit lower image residuals through T_bc chain");
}

void testMailboxAndFaults() {
  LatestFactorMailbox<VisualFactorMsg> mailbox;
  uint64_t seq = 0;
  VisualFactorMsg factor;
  factor.sequence = 1;
  factor.stamp = 10;
  factor.kind = VisualFactorMsg::KIND_POSE_6D;
  mailbox.push(factor);
  factor.sequence = 2;
  mailbox.push(factor);  // overwrite unconsumed latest
  VisualFactorMsg out;
  check(mailbox.consumeLatest(seq, out), "mailbox consumes latest factor");
  check(out.sequence == 2, "latest-only mailbox overwrites stale factor");
  check(!mailbox.consumeLatest(seq, out), "mailbox does not double-consume");
  check(mailbox.stats().overwritten == 1, "overwrite count observable");

  PoseHistory history(4);
  for (int i = 0; i < 4; ++i)
    history.add(i, pose({i, 0, 0}, {0, 0, 1}, 0));
  Eigen::Isometry3d T;
  check(history.lookup(-1, T) == PoseLookupStatus::kOutOfRange,
        "empty/out-of-range history fails safely");
  check(history.lookup(100, T) == PoseLookupStatus::kOutOfRange,
        "future pose never extrapolated");

  PoseHistory cycle(8);
  cycle.add(10.0, pose({0, 0, 0}, {0, 0, 0}, 0));
  cycle.add(10.1, pose({1, 0, 0}, {0, 0, 0}, 0));
  cycle.add(10.2, pose({2, 0, 0}, {0, 0, 0}, 0));
  check(cycle.upsertUnordered(10.1, pose({1.25, 0, 0}, {0, 0, 0}, 0)),
        "host can replace same-stamp pre-LIO anchor");
  check(cycle.lookup(10.1, T) == PoseLookupStatus::kOk &&
            std::abs(T.translation().x() - 1.25) < 1e-12,
        "image-time lookup uses post-LIO host anchor");
  check(cycle.upsertUnordered(10.15, pose({1.6, 0, 0}, {0, 0, 0}, 0)),
        "minor within-cycle timestamp reorder inserted sorted");
  check(cycle.lookup(10.15, T) == PoseLookupStatus::kOk &&
            std::abs(T.translation().x() - 1.6) < 1e-12,
        "inserted historical anchor directly queryable");
}

void testSmallAnglePoseCommit() {
  struct State {
    Eigen::Matrix3d rot_end = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pos_end = Eigen::Vector3d::Zero();
    double inv_expo_time = 1.25;
    Eigen::Vector3d vel_end{0.1, -0.2, 0.3};
    Eigen::Vector3d bias_g{0.01, 0.02, 0.03};
    Eigen::Vector3d bias_a{0.11, 0.12, 0.13};
    Eigen::Vector3d gravity{0.0, 0.0, -9.81};
  };
  for (double angle : {1e-7, 2.2e-6, 1e-5, 0.03}) {
    State state;
    state.rot_end = pose({0, 0, 0}, {0.2, -0.3, 0.9}, 0.4).linear();
    const Eigen::Matrix3d R0 = state.rot_end;
    const Eigen::Vector3d p0(1.0, 2.0, 3.0);
    state.pos_end = p0;
    Eigen::Matrix<double, 19, 1> dx = Eigen::Matrix<double, 19, 1>::Zero();
    const Eigen::Vector3d axis(0.3, -0.4, 0.8660254037844386);
    dx.head<3>() = axis * angle;
    dx.segment<3>(3) = Eigen::Vector3d(1e-6, -2e-6, 3e-6);
    dx[6] = 4.0;
    dx.segment<3>(7).setConstant(5.0);
    dx.tail(9).setConstant(7.0);
    applyFl2PoseOnlyDelta(state, dx);
    const double applied = Eigen::AngleAxisd(
        R0.transpose() * state.rot_end).angle();
    check(std::abs(applied - angle) < 1e-12,
          "small rotation survives FL2 Exp threshold: " + std::to_string(angle));
    check((state.pos_end - p0 - dx.segment<3>(3)).norm() < 1e-15,
          "pose-only position commit");
    check(state.inv_expo_time == 1.25 && state.vel_end.isApprox(
              Eigen::Vector3d(0.1, -0.2, 0.3)),
          "exposure and velocity unchanged by pose-only commit");
    check(state.bias_g.isApprox(Eigen::Vector3d(0.01, 0.02, 0.03)) &&
              state.bias_a.isApprox(Eigen::Vector3d(0.11, 0.12, 0.13)) &&
              state.gravity.isApprox(Eigen::Vector3d(0, 0, -9.81)),
          "biases and gravity unchanged by pose-only commit");
  }
}

void testDenseBodyCloudCache() {
  DenseBodyCloudCache cache(2);
  CloudI cloud;
  cloud.push_back(pcl::PointXYZI(1.f, 2.f, 3.f, 0.5f));
  cache.put(100.0, cloud);
  CloudI out;
  double matched = 0.0;
  check(cache.hasNearest(100.01, 0.02), "dense cloud availability peek");
  check(cache.takeNearest(100.01, 0.02, out, &matched) && out.size() == 1,
        "dense body cloud bounded late match");
  check(std::abs(matched - 100.0) < 1e-12, "dense body cloud matched timestamp");
  check(!cache.takeNearest(100.0, 0.02, out), "dense cloud consumed only once");
  cache.put(101.0, cloud);
  check(!cache.takeNearest(101.1, 0.02, out), "dense cloud rejects wrong scan");
  cache.put(102.0, cloud);
  cache.put(103.0, cloud);
  cache.put(104.0, cloud);
  check(!cache.takeNearest(101.0, 0.02, out), "dense cloud cache bounded");
}

void testCovarianceTimestampCache() {
  TimestampedCovarianceCache cache;
  Eigen::MatrixXd P = Eigen::MatrixXd::Identity(18, 18);
  P(0, 0) = 0.002;
  cache.put(100.10, 100.08, P);
  Eigen::MatrixXd out;
  double matched = 0.0;
  double dt = 0.0;
  check(cache.find(100.08, out, &matched, &dt), "covariance ESKF-time exact hit");
  check(matched == 100.08 && dt == 0.0 && out(0, 0) == 0.002,
        "covariance exact key returns same P");
  check(cache.find(100.10, out), "covariance observation-time exact hit");
  check(cache.find(100.095, out, &matched, &dt, 0.02),
        "covariance bounded nearest hit");
  check(std::abs(matched - 100.10) < 1e-12 && std::abs(dt - 0.005) < 1e-12,
        "covariance nearest reports signed time error");
  check(!cache.find(100.50, out, nullptr, nullptr, 0.02),
        "covariance refuses another frame beyond tolerance");
  check(cache.find(100.10, out, nullptr, nullptr, 0.0),
        "covariance exact lookup still works with nearest disabled");
  check(!cache.find(100.095, out, nullptr, nullptr, 0.0),
        "covariance nearest lookup disabled when tolerance is zero");
  Eigen::MatrixXd bad = P;
  bad(3, 4) = std::numeric_limits<double>::quiet_NaN();
  cache.put(101.0, 101.0, bad);
  check(!cache.find(101.0, out), "non-finite pose covariance rejected");
  bad = P;
  bad(15, 15) = std::numeric_limits<double>::quiet_NaN();
  cache.put(102.0, 102.0, bad);
  check(cache.find(102.0, out), "non-finite non-pose block still cached for 6x6 export");

  Eigen::Matrix<double, 6, 6> valid6 = Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;
  double min_eig = 0.0;
  check(validPoseCovariance6(valid6, &min_eig) && min_eig > 0.0,
        "positive symmetric pose covariance accepted");
  Eigen::Matrix<double, 6, 6> invalid6 = valid6;
  invalid6(2, 2) = -1e-6;
  check(!validPoseCovariance6(invalid6), "negative pose variance rejected");
  invalid6 = valid6;
  invalid6(0, 1) += 1e-3;
  check(!validPoseCovariance6(invalid6), "asymmetric pose covariance rejected");
  invalid6 = valid6;
  invalid6(3, 4) = std::numeric_limits<double>::quiet_NaN();
  check(!validPoseCovariance6(invalid6), "non-finite pose covariance rejected");
}

void testPointGeometry() {
  const Eigen::Vector3d p(3.0, 0.0, 0.0);
  const double range_var = 0.05 * 0.05;
  const double beam_var = std::pow(std::sin(0.02 * M_PI / 180.0) * 3.0, 2);
  const auto cov = lidarMeasurementCovariance(p, 0.05, 0.02);
  check(std::abs(cov(0, 0) - range_var) < 1e-12 &&
            std::abs(cov(1, 1) - beam_var) < 1e-12 &&
            std::abs(cov(2, 2) - beam_var) < 1e-12 &&
            std::abs(cov(0, 1)) < 1e-12,
        "FL2 range/bearing covariance is anisotropic in LiDAR axes");
  const Eigen::Matrix3d R =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, 3.0).normalized())
          .toRotationMatrix();
  const auto rotated = lidarMeasurementCovariance(R * p, 0.05, 0.02);
  check((rotated - R * cov * R.transpose()).norm() < 1e-11,
        "range/bearing covariance rotates with the point and LiDAR orientation");

  PoseCovariance6 pose;
  pose.rotation = Eigen::Matrix3d::Identity() * 1e-4;
  pose.position = Eigen::Matrix3d::Identity() * 1e-6;
  const Eigen::Vector3d p_i(5.0, 0.0, 0.0);
  const auto near_var = worldPointCovariance(
      p_i, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero(), pose, false);
  const auto far_var = worldPointCovariance(
      2.0 * p_i, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero(), pose, false);
  check(std::abs(near_var(1, 1) - (1e-6 + 25e-4)) < 1e-12 &&
            far_var(1, 1) - 1e-6 >=
                4.0 * (near_var(1, 1) - 1e-6) - 1e-12,
        "rotation uncertainty produces the IMU lever-arm point variance");

  pose.rotation_position.setZero();
  pose.rotation_position(2, 1) = 2e-5;
  const auto with_cross = worldPointCovariance(
      p_i, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero(), pose, true);
  const auto without_cross = worldPointCovariance(
      p_i, Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero(), pose, false);
  check(std::abs(with_cross(1, 1) - without_cross(1, 1)) > 1e-8 &&
            (with_cross - with_cross.transpose()).norm() < 1e-12,
        "pose rotation-position cross term is retained and symmetrized");

  // The helper consumes IMU-frame measurement noise. Rotating LiDAR noise
  // into IMU axes must therefore commute with the extrinsic rotation; using
  // body_var directly would be wrong when R_il is not identity.
  const Eigen::Matrix3d R_il = Eigen::AngleAxisd(
      0.6, Eigen::Vector3d(0.0, 0.0, 1.0)).toRotationMatrix();
  pose.rotation.setZero();
  pose.position.setZero();
  pose.rotation_position.setZero();
  const Eigen::Vector3d p_i_extrinsic = R_il * p;
  const auto imu_noise = R_il * cov * R_il.transpose();
  const auto through_imu = worldPointCovariance(
      p_i_extrinsic, R, imu_noise, pose, false);
  const Eigen::Matrix3d R_wl = R * R_il;
  const auto in_lidar_world = R_wl * cov * R_wl.transpose();
  check((through_imu - in_lidar_world).norm() < 1e-11,
        "LiDAR measurement covariance is rotated into IMU axes before pose composition");
}

}  // namespace

int main() {
  testCoordinates();
  testDenseBodyCloudCache();
  testCovarianceTimestampCache();
  testPoseHistory();
  testMessages();
  testReprojectionJacobian();
  testFactorAdapter();
  testPoseInformationUpdate();
  testPclEigenAllocationAbi();
  testImageTimeTransport();
  testNonUnitExtrinsicHostChain();
  testSmallAnglePoseCommit();
  testMailboxAndFaults();
  testPointGeometry();
  if (failures != 0) {
    std::cerr << failures << " checks failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "all split type checks passed\n";
  return EXIT_SUCCESS;
}
