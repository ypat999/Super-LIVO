#include <cmath>
#include <cstdlib>
#include <iostream>

#include "fast_livo_split/factor_adapter.hpp"
#include "fast_livo_split/factor_math.hpp"
#include "fast_livo_split/message_conversion.hpp"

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
  factor.pose_bc = toMsg(Eigen::Isometry3d::Identity());
  factor.fx = factor.fy = 700.0;
  factor.cx = 640.0;
  factor.cy = 512.0;
  factor.quality = 1.0;
  ReprojectionModel model{T, Eigen::Isometry3d::Identity(), 700, 700, 640, 512};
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
  testImageTimeTransport();
  testSmallAnglePoseCommit();
  testMailboxAndFaults();
  if (failures != 0) {
    std::cerr << failures << " checks failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "all split type checks passed\n";
  return EXIT_SUCCESS;
}
