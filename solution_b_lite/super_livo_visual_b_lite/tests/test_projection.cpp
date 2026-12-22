#include "super_livo_b_lite/projection.hpp"

#include <cmath>
#include <iostream>

using namespace superlivo_b_lite;

namespace {
int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

Eigen::Matrix3d expR(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(angle, w.normalized()).toRotationMatrix();
}

BodyPose perturb(const BodyPose& p, const Eigen::Vector3d& dtheta,
                 const Eigen::Vector3d& dp) {
  return {p.R_wb * expR(dtheta), p.p_wb + dp};
}

double maxScaledDifference(const Eigen::MatrixXd& a,
                           const Eigen::MatrixXd& b) {
  double result = 0.0;
  for (int r = 0; r < a.rows(); ++r) {
    for (int c = 0; c < a.cols(); ++c) {
      result = std::max(result, std::abs(a(r, c) - b(r, c)) /
                                    std::max(1.0, std::abs(a(r, c))));
    }
  }
  return result;
}

}  // namespace

int main() {
  CameraIntrinsics cam;
  cam.fx = 720.0;
  cam.fy = 735.0;
  cam.cx = 640.0;
  cam.cy = 512.0;
  cam.width = 1280;
  cam.height = 1024;

  BodyPose host;
  host.R_wb = expR({0.12, -0.08, 0.20});
  host.p_wb = {1.2, -0.7, 0.4};
  BodyCameraExtrinsic bc;
  bc.R_bc = expR({0.03, -0.02, 0.08});
  bc.t_bc = {0.04, -0.03, 0.025};

  std::vector<Eigen::Vector3d> points;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 4; ++col) {
      const double x = -0.9 + 0.6 * col;
      const double y = -0.6 + 0.55 * row;
      const double z = 4.0 + 0.35 * row + 0.1 * col;
      const Eigen::Vector3d p_c(x, y, z);
      const Eigen::Vector3d p_b = bc.R_bc * p_c + bc.t_bc;
      points.push_back(host.R_wb * p_b + host.p_wb);
    }
  }

  double max_pose_error = 0.0;
  double max_world_error = 0.0;
  constexpr double eps = 1e-6;
  for (const auto& p_w : points) {
    const auto base = projectWorldPoint(host, bc, p_w, cam);
    check(base.valid, "test point projects inside image");
    if (!base.valid) continue;

    for (int j = 0; j < 6; ++j) {
      Eigen::Vector3d dtheta = Eigen::Vector3d::Zero();
      Eigen::Vector3d dp = Eigen::Vector3d::Zero();
      if (j < 3) dtheta[j] = eps;
      else dp[j - 3] = eps;
      const auto plus = projectWorldPoint(
          perturb(host, dtheta, dp), bc, p_w, cam);
      const auto minus = projectWorldPoint(
          perturb(host, -dtheta, -dp), bc, p_w, cam);
      if (!plus.valid || !minus.valid) {
        check(false, "perturbed projection remains valid");
        continue;
      }
      const Eigen::Vector2d fd = (plus.uv - minus.uv) / (2.0 * eps);
      for (int r = 0; r < 2; ++r) {
        max_pose_error = std::max(
            max_pose_error,
            std::abs(fd[r] - base.J_pose(r, j)) /
                std::max(1.0, std::abs(fd[r])));
      }
    }

    for (int j = 0; j < 3; ++j) {
      Eigen::Vector3d dp = Eigen::Vector3d::Zero();
      dp[j] = eps;
      const auto plus = projectWorldPoint(host, bc, p_w + dp, cam);
      const auto minus = projectWorldPoint(host, bc, p_w - dp, cam);
      const Eigen::Vector2d fd = (plus.uv - minus.uv) / (2.0 * eps);
      for (int r = 0; r < 2; ++r) {
        max_world_error = std::max(
            max_world_error,
            std::abs(fd[r] - base.J_world(r, j)) /
                std::max(1.0, std::abs(fd[r])));
      }
    }
  }
  check(max_pose_error < 2e-5, "pose Jacobian matches central differences");
  check(max_world_error < 2e-5, "world-point Jacobian matches central differences");
  std::cout << "max pose Jacobian scaled error " << max_pose_error << '\n';
  std::cout << "max world Jacobian scaled error " << max_world_error << '\n';

  BodyPose source;
  source.R_wb = expR({-0.04, 0.06, 0.11});
  source.p_wb = {1.5, -0.4, 0.55};
  RelativeMotion rel = RelativeMotion::fromPoses(host, source);
  const PoseTransform T = rel.stateTransform(host.R_wb);
  double max_relative_error = 0.0;
  for (int j = 0; j < 6; ++j) {
    Eigen::Vector3d dtheta = Eigen::Vector3d::Zero();
    Eigen::Vector3d dp = Eigen::Vector3d::Zero();
    if (j < 3) dtheta[j] = eps;
    else dp[j - 3] = eps;
    const BodyPose hp = perturb(host, dtheta, dp);
    const BodyPose hm = perturb(host, -dtheta, -dp);
    const BodyPose sp = rel.sourcePose(hp);
    const BodyPose sm = rel.sourcePose(hm);

    const Eigen::Matrix3d Ep = source.R_wb.transpose() * sp.R_wb;
    const Eigen::Matrix3d Em = source.R_wb.transpose() * sm.R_wb;
    const Eigen::AngleAxisd aap(Ep);
    const Eigen::AngleAxisd aam(Em);
    Eigen::Vector3d phi_p = aap.axis() * aap.angle();
    Eigen::Vector3d phi_m = aam.axis() * aam.angle();
    const Eigen::Vector3d fdr = (phi_p - phi_m) / (2.0 * eps);
    const Eigen::Vector3d fdp = (sp.p_wb - sm.p_wb) / (2.0 * eps);
    for (int r = 0; r < 3; ++r) {
      max_relative_error = std::max(
          max_relative_error,
          std::abs(fdr[r] - T(r, j)) / std::max(1.0, std::abs(fdr[r])));
      max_relative_error = std::max(
          max_relative_error,
          std::abs(fdp[r] - T(r + 3, j)) /
              std::max(1.0, std::abs(fdp[r])));
    }
  }
  check(max_relative_error < 2e-5,
        "fixed-relative-motion transform includes rotation and lever arm");
  check((rel.sourcePose(host).p_wb - source.p_wb).norm() < 1e-12,
        "relative motion reconstructs original source position");
  std::cout << "max relative-motion Jacobian scaled error "
            << max_relative_error << '\n';

  ReprojectionObservation obs;
  obs.p_w = points.front();
  obs.uv_observed = projectWorldPoint(host, bc, obs.p_w, cam).uv;
  obs.sigma_world = 0.02 * 0.02 * Eigen::Matrix3d::Identity();
  obs.map_covariance_declared = true;
  auto linearized = linearizeReprojection(obs, host, bc, cam);
  check(linearized.valid && linearized.r.norm() < 1e-9,
        "zero reprojection residual at generating pose");
  check(linearized.H.block<2, 12>(0, 6).norm() == 0.0,
        "visual projection touches only pose columns 0..5");
  check(linearized.R.norm() > 0.0, "observation covariance is populated");

  ReprojectionObservation anisotropic = obs;
  anisotropic.sigma_world = Eigen::Vector3d(0.09, 0.01, 0.04)
                                .asDiagonal();
  const auto anisotropic_result =
      linearizeReprojection(anisotropic, host, bc, cam);
  const Eigen::Matrix2d expected_R =
      2.25 * Eigen::Matrix2d::Identity() +
      0.25 * Eigen::Matrix2d::Identity() +
      anisotropic_result.projection.J_world * anisotropic.sigma_world *
          anisotropic_result.projection.J_world.transpose();
  check((anisotropic_result.R - expected_R).norm() < 1e-10,
        "anisotropic map covariance propagates through J_world into R");
  check(anisotropic_result.R != linearized.R,
        "map uncertainty is not collapsed to isotropic pixel noise");

  auto undeclared = obs;
  undeclared.map_covariance_declared = false;
  check(!linearizeReprojection(undeclared, host, bc, cam).valid,
        "undeclared zero map covariance is rejected");
  auto asymmetric = obs;
  asymmetric.map_covariance_declared = true;
  asymmetric.sigma_world << 0.01, 0.02, 0.0,
                            0.0, 0.01, 0.0,
                            0.0, 0.0, 0.01;
  check(!linearizeReprojection(asymmetric, host, bc, cam).valid,
        "asymmetric map covariance is rejected");
  auto singular = obs;
  singular.sigma_world = Eigen::Vector3d(0.0, 0.01, 0.01).asDiagonal();
  check(!linearizeReprojection(singular, host, bc, cam).valid,
        "singular map covariance is rejected");

  ImageTimeInfo time{100.0, 0.1, 100.1, 100.1, 100.25};
  check(time.validate(0.2, 0.05, 0.02).empty(), "valid image timing passes");
  time.host_stamp = 100.4;
  check(time.validate(0.2, 0.05, 0.02) == "IMAGE_TOO_OLD",
        "stale image is explicitly rejected");
  time = {100.0, 0.1, 100.1, 100.15, 100.1};
  check(time.validate(0.2, 0.05, 0.02) == "SOURCE_POSE_QUERY_ERROR",
        "source pose query tolerance is enforced");
  check(mapEpochUsable(7, 7), "matching map epoch accepted");
  check(!mapEpochUsable(7, 8), "changed map epoch rejected");

  ExternalCallArbiter arbiter;
  check(arbiter.onCall(42) == ExternalCallArbiter::Action::kBeforeTrust,
        "first ExternalObserve is pre-trust");
  check(arbiter.onCall(42) == ExternalCallArbiter::Action::kApply,
        "second ExternalObserve is post-trust apply");
  check(arbiter.onCall(42) ==
            ExternalCallArbiter::Action::kDuplicateOrUnexpectedCall,
        "third ExternalObserve cannot apply twice");

  bool zero_capacity_rejected = false;
  try {
    ImageClaimRegistry zero(0);
  } catch (const std::invalid_argument&) {
    zero_capacity_rejected = true;
  }
  check(zero_capacity_rejected, "zero image-history capacity is rejected");

  ImageClaimRegistry claims;
  check(claims.claim(9, 42), "new image claimed once");
  check(!claims.claim(9, 43), "same image cannot be applied to another frame");
  check(!claims.claim(10, 42), "one LIO frame cannot claim a second image");

  if (failures) {
    std::cerr << failures << " projection/time failures\n";
    return 1;
  }
  std::cout << "test_projection PASS\n";
  return 0;
}
