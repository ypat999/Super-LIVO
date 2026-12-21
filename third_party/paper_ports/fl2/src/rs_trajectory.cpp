#include "rs_trajectory.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>

namespace paper_ports {
namespace fl2 {
namespace {

constexpr double kEps = 1e-12;

bool finiteVec(const Vec3 &v) { return v.allFinite(); }

double finiteOr(double value, double fallback, double lo, double hi) {
  if (!std::isfinite(value)) return fallback;
  return std::min(hi, std::max(lo, value));
}

}  // namespace

const char *toString(RowFailure failure) {
  switch (failure) {
    case RowFailure::None: return "none";
    case RowFailure::InvalidConfiguration: return "invalid_configuration";
    case RowFailure::InvalidTrajectory: return "invalid_trajectory";
    case RowFailure::NonFinite: return "nonfinite";
    case RowFailure::BehindCamera: return "behind_camera";
    case RowFailure::OutsideImage: return "outside_image";
    case RowFailure::NonConverged: return "nonconverged";
    case RowFailure::SegmentOutOfRange: return "segment_out_of_range";
  }
  return "unknown";
}

ConfigValidation validateRsConfig(const RsConfig &input) {
  ConfigValidation out;
  out.value = input;
  RsConfig &c = out.value;

  if (c.readout_time_sec < 0.0 || !std::isfinite(c.readout_time_sec)) {
    out.warnings.push_back("readout_time_sec invalid; clamped to 0");
    c.readout_time_sec = 0.0;
  }
  c.base_row_s = finiteOr(c.base_row_s, 0.5, 0.0, 1.0);
  c.kmax = static_cast<int>(finiteOr(c.kmax, 4, 0, kHardMaxIntervals));
  c.theta_tol_rad = finiteOr(c.theta_tol_rad, 0.03490658503988659, 1e-6, 3.141592653589793);
  c.d_tol_m = finiteOr(c.d_tol_m, 0.02, 1e-5, 100.0);
  c.dt_min_sec = finiteOr(c.dt_min_sec, 0.002, 1e-5, 10.0);
  c.projection_max_iterations = static_cast<int>(finiteOr(
      c.projection_max_iterations, 5, 1, 20));
  c.projection_tol_px = finiteOr(c.projection_tol_px, 0.05, 1e-4, 10.0);

  if (c.augmented && (!c.row_enable || !c.residual_enable ||
                      c.readout_time_sec <= 0.0 || c.kmax <= 0)) {
    // There is no row-time observation to which clones can be attached.  Keep
    // the request visible as blocked and run the validated non-augmented path.
    out.augmented_blocked = true;
    out.warnings.push_back(
        "rs_augmented requires row_enable=true, residual_enable=true, "
        "readout_time_sec>0 and kmax>0; request disabled for this configuration");
    c.augmented = false;
  }
  return out;
}

std::vector<double> adaptiveKnotTimes(double t_start, double t_end,
                                       double omega_dot_norm,
                                       double accel_norm,
                                       const KnotBudget &budget,
                                       KnotBuildStats *stats) {
  KnotBuildStats local;
  KnotBuildStats *out_stats = stats ? stats : &local;
  *out_stats = KnotBuildStats();

  if (!std::isfinite(t_start) || !std::isfinite(t_end) || t_end < t_start) {
    return {};
  }
  const double duration = t_end - t_start;
  const int kmax = std::min(kHardMaxIntervals, std::max(0, budget.kmax));
  const double theta_tol = finiteOr(budget.theta_tol_rad, 0.03490658503988659,
                                    1e-6, 3.141592653589793);
  const double d_tol = finiteOr(budget.d_tol_m, 0.02, 1e-5, 100.0);
  const double dt_min = finiteOr(budget.dt_min_sec, 0.002, 1e-5, 10.0);
  const double wdot = std::isfinite(omega_dot_norm) ? std::max(0.0, omega_dot_norm) : 0.0;
  const double acc = std::isfinite(accel_norm) ? std::max(0.0, accel_norm) : 0.0;

  const double dt_omega = std::max(
      dt_min, std::sqrt(8.0 * theta_tol / (wdot + kEps)));
  const double dt_acc = std::max(
      dt_min, std::sqrt(8.0 * d_tol / (acc + kEps)));
  const double dt_limit = std::max(1e-6, std::min(dt_omega, dt_acc));
  out_stats->dt_limit_sec = dt_limit;

  int intervals = 1;
  if (duration > 1e-12 && dt_limit > 0.0) {
    const double required = std::ceil(duration / dt_limit - 1e-12);
    intervals = static_cast<int>(finiteOr(required, 1.0, 1.0,
                                          static_cast<double>(kHardMaxIntervals)));
  }
  out_stats->requested_intervals = intervals;
  if (intervals > kmax) {
    intervals = std::max(1, kmax);
    // kmax=0 still needs one segment joining the first and last knot.
    if (kmax == 0) intervals = 1;
    out_stats->budget_capped = true;
  }
  intervals = std::max(1, std::min(kHardMaxIntervals, intervals));
  out_stats->intervals = intervals;

  std::vector<double> times;
  times.reserve(intervals + 1);
  for (int k = 0; k < intervals; ++k) {
    times.push_back(t_start + duration * static_cast<double>(k) / intervals);
  }
  times.push_back(t_end);
  return times;
}

Mat3 so3Exp(const Vec3 &phi) {
  const double theta2 = phi.squaredNorm();
  if (!std::isfinite(theta2)) return Mat3::Identity();
  Mat3 X;
  X << 0.0, -phi.z(), phi.y(),
       phi.z(), 0.0, -phi.x(),
       -phi.y(), phi.x(), 0.0;
  if (theta2 < 1e-12) {
    return Mat3::Identity() + X + 0.5 * X * X;
  }
  const double theta = std::sqrt(theta2);
  return Mat3::Identity() + std::sin(theta) / theta * X +
         (1.0 - std::cos(theta)) / theta2 * X * X;
}

Mat3 so3RightJacobian(const Vec3 &phi) {
  const double theta2 = phi.squaredNorm();
  Mat3 X;
  X << 0.0, -phi.z(), phi.y(),
       phi.z(), 0.0, -phi.x(),
       -phi.y(), phi.x(), 0.0;
  if (theta2 < 1e-12) return Mat3::Identity() - 0.5 * X + X * X / 6.0;
  const double theta = std::sqrt(theta2);
  return Mat3::Identity() - (1.0 - std::cos(theta)) / theta2 * X +
         (theta - std::sin(theta)) / (theta2 * theta) * X * X;
}

Mat3 so3RightJacobianInverse(const Vec3 &phi) {
  const double theta2 = phi.squaredNorm();
  Mat3 X;
  X << 0.0, -phi.z(), phi.y(),
       phi.z(), 0.0, -phi.x(),
       -phi.y(), phi.x(), 0.0;
  double c2 = 1.0 / 12.0;
  if (theta2 > 1e-10) {
    const double theta = std::sqrt(theta2);
    const double sin_theta = std::sin(theta);
    c2 = 1.0 / theta2 - (1.0 + std::cos(theta)) / (2.0 * theta * sin_theta);
  }
  return Mat3::Identity() + 0.5 * X + c2 * X * X;
}

Mat3 slerpEndpointRotationJacobian(const Mat3 &R_wi0, const Mat3 &R_wi1,
                                   double lambda, bool second_endpoint) {
  const double s = std::max(0.0, std::min(1.0, lambda));
  const Mat3 D = R_wi0.transpose() * R_wi1;
  const Vec3 phi = so3Log(D);
  // These follow the implementation's actual Log(D Exp(eta)) convention,
  // checked by central differences: dphi = Jr^-1(phi) eta and
  // d Exp(s phi) in the row tangent is s Jr(s phi) dphi.
  const Mat3 B = s * so3RightJacobian(s * phi) * so3RightJacobianInverse(phi);
  if (second_endpoint) return B;
  // R0 contributes directly and through the left perturbation of D,
  // equivalent to a right perturbation -D^T eta0.
  return so3Exp(-s * phi) - B * D.transpose();
}

Vec3 so3Log(const Mat3 &R) {
  const double cos_theta = std::max(-1.0, std::min(1.0, 0.5 * (R.trace() - 1.0)));
  const double theta = std::acos(cos_theta);
  Vec3 v(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  if (theta < 1e-8) return 0.5 * v;
  constexpr double kPi = 3.14159265358979323846;
  if (kPi - theta < 1e-6) {
    // Robust near-pi extraction.  This branch is only used for diagnostics or
    // very large relative rotations; row knots are expected to be local.
    Eigen::SelfAdjointEigenSolver<Mat3> es((R + Mat3::Identity()) * 0.5);
    Vec3 axis = Vec3::UnitX();
    double best = -1.0;
    for (int i = 0; i < 3; ++i) {
      const double score = es.eigenvectors().col(i).norm();
      if (es.eigenvalues()[i] > best && score > 0.0) {
        best = es.eigenvalues()[i];
        axis = es.eigenvectors().col(i).normalized();
      }
    }
    if (v.dot(axis) < 0.0) axis = -axis;
    return theta * axis;
  }
  return theta / (2.0 * std::sin(theta)) * v;
}

Trajectory makeLocalMotionTrajectory(double t_start, double t_end,
                                     double t_base, double base_s,
                                     const Mat3 &R_wi_base,
                                     const Vec3 &p_wi_base,
                                     const Vec3 &v_wi_base,
                                     const MotionSample &motion,
                                     double omega_dot_norm,
                                     const KnotBudget &budget) {
  Trajectory trajectory;
  trajectory.t_start = t_start;
  trajectory.t_end = t_end;
  const std::vector<double> times = adaptiveKnotTimes(
      t_start, t_end, omega_dot_norm, motion.accel_world.norm(), budget,
      &trajectory.build_stats);
  if (times.size() < 2 || !finiteVec(p_wi_base) || !R_wi_base.allFinite() ||
      !finiteVec(motion.omega_wi_body) || !finiteVec(motion.accel_world)) {
    return trajectory;
  }

  base_s = std::max(0.0, std::min(1.0, base_s));
  trajectory.knots.reserve(times.size());
  for (double t : times) {
    const double s = (t_end > t_start) ? (t - t_start) / (t_end - t_start) : base_s;
    const double dt = t - t_base;
    Knot knot;
    knot.t = t;
    knot.s = s;
    knot.R_wi = R_wi_base * so3Exp(motion.omega_wi_body * dt);
    knot.p_wi = p_wi_base + v_wi_base * dt + 0.5 * motion.accel_world * dt * dt;
    if (!knot.R_wi.allFinite() || !knot.p_wi.allFinite()) {
      trajectory.knots.clear();
      return trajectory;
    }
    trajectory.knots.push_back(knot);
  }
  // Normalize the endpoint rotation to avoid slow drift over a long run.
  for (Knot &k : trajectory.knots) {
    Eigen::Quaterniond q(k.R_wi);
    if (!q.coeffs().allFinite()) return Trajectory();
    q.normalize();
    k.R_wi = q.toRotationMatrix();
  }
  trajectory.knots.front().s = 0.0;
  trajectory.knots.back().s = 1.0;
  trajectory.valid = true;
  return trajectory;
}

bool locateSegment(const Trajectory &trajectory, double s, int *segment,
                   double *lambda) {
  if (!segment || !lambda || !trajectory.valid || trajectory.intervals() < 1 ||
      !std::isfinite(s) || s < -1e-9 || s > 1.0 + 1e-9) {
    return false;
  }
  s = std::max(0.0, std::min(1.0, s));
  const int n = trajectory.intervals();
  int m = n - 1;
  if (s < 1.0) {
    for (int k = 0; k < n; ++k) {
      if (s >= trajectory.knots[k].s - 1e-12 &&
          s < trajectory.knots[k + 1].s - 1e-12) {
        m = k;
        break;
      }
    }
  }
  const double s0 = trajectory.knots[m].s;
  const double s1 = trajectory.knots[m + 1].s;
  if (!(s1 > s0 + 1e-12)) return false;
  double l = (s - s0) / (s1 - s0);
  if (m == n - 1 && s >= s1 - 1e-12) l = 1.0;
  l = std::max(0.0, std::min(1.0, l));
  *segment = m;
  *lambda = l;
  return true;
}

bool poseAtS(const Trajectory &trajectory, double s, PoseSample *out) {
  if (!out) return false;
  int m = 0;
  double lambda = 0.0;
  if (!locateSegment(trajectory, s, &m, &lambda)) return false;
  if (!poseAtSegment(trajectory, m, lambda, out)) return false;
  out->s = std::max(0.0, std::min(1.0, s));
  return true;
}

bool poseAtSegment(const Trajectory &trajectory, int m, double lambda,
                   PoseSample *out) {
  if (!out || trajectory.empty() || m < 0 ||
      m + 1 >= static_cast<int>(trajectory.knots.size()) ||
      !std::isfinite(lambda) || lambda < 0.0 || lambda > 1.0) {
    return false;
  }
  const Knot &a = trajectory.knots[m];
  const Knot &b = trajectory.knots[m + 1];

  Eigen::Quaterniond qa(a.R_wi);
  Eigen::Quaterniond qb(b.R_wi);
  if (qa.dot(qb) < 0.0) qb.coeffs() = -qb.coeffs();
  qa.normalize();
  qb.normalize();
  const Eigen::Quaterniond q = qa.slerp(lambda, qb).normalized();

  out->R_wi = q.toRotationMatrix();
  out->p_wi = (1.0 - lambda) * a.p_wi + lambda * b.p_wi;
  out->s = static_cast<double>(m + lambda) /
           static_cast<double>(std::max(1, static_cast<int>(trajectory.knots.size()) - 1));
  out->t = (1.0 - lambda) * a.t + lambda * b.t;
  out->segment = m;
  out->lambda = lambda;
  out->knot_indices = {{m, m + 1}};
  return out->R_wi.allFinite() && out->p_wi.allFinite();
}

bool projectPinhole(const Vec3 &p_world, const PoseSample &pose,
                    const CameraExtrinsic &extrinsic,
                    const CameraIntrinsics &intrinsics, Vec3 *p_cam,
                    Vec2 *pixel) {
  if (!p_cam || !pixel) return false;
  const Vec3 y = pose.R_wi.transpose() * (p_world - pose.p_wi);
  *p_cam = extrinsic.R_ci * y + extrinsic.p_ci;
  if (!p_cam->allFinite() || std::abs(p_cam->z()) < 1e-8 || p_cam->z() <= 1e-6) {
    return false;
  }
  pixel->x() = intrinsics.fx * p_cam->x() / p_cam->z() + intrinsics.cx;
  pixel->y() = intrinsics.fy * p_cam->y() / p_cam->z() + intrinsics.cy;
  return pixel->allFinite();
}

RowProjection solveRowProjection(const Vec3 &p_world,
                                 const Trajectory &trajectory,
                                 const CameraExtrinsic &extrinsic,
                                 const RowProjectionOptions &options,
                                 const PoseProjectFunction &project) {
  RowProjection result;
  if (!p_world.allFinite() || !extrinsic.R_ci.allFinite() ||
      !extrinsic.p_ci.allFinite()) {
    result.failure = RowFailure::NonFinite;
    return result;
  }
  if (!trajectory.valid || trajectory.knots.size() < 2) {
    result.failure = RowFailure::InvalidTrajectory;
    return result;
  }
  if (!project || options.image_height <= 1 || options.image_width <= 0 ||
      options.max_iterations <= 0) {
    result.failure = RowFailure::InvalidConfiguration;
    return result;
  }

  double s = 1.0;  // paper initialization at the terminal row
  Vec2 previous_pixel = Vec2::Zero();
  bool have_previous = false;

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    PoseSample pose;
    if (!poseAtS(trajectory, s, &pose)) {
      result.failure = RowFailure::SegmentOutOfRange;
      return result;
    }
    Vec3 p_cam;
    Vec2 pixel;
    ++result.projection_calls;
    if (!project(pose, &p_cam, &pixel) || !p_cam.allFinite() || !pixel.allFinite()) {
      result.failure = p_cam.allFinite() ? RowFailure::BehindCamera
                                         : RowFailure::NonFinite;
      result.pose = pose;
      result.iterations = iter + 1;
      return result;
    }
    if (p_cam.z() <= 1e-6) {
      result.failure = RowFailure::BehindCamera;
      result.pose = pose;
      result.p_cam = p_cam;
      result.pixel = pixel;
      result.iterations = iter + 1;
      return result;
    }

    result.iterations = iter + 1;
    result.row_used = true;
    result.pose = pose;
    result.p_cam = p_cam;
    result.pixel = pixel;

    const double row = std::max(0.0, std::min(1.0, pixel.y() /
                                                  static_cast<double>(options.image_height - 1)));
    const double row_change_px = std::abs(row - s) *
                                 static_cast<double>(options.image_height - 1);
    const double pixel_change_px = have_previous ? (pixel - previous_pixel).norm()
                                                 : std::numeric_limits<double>::infinity();
    if (row_change_px <= options.convergence_px &&
        (!have_previous || pixel_change_px <= options.convergence_px * 4.0)) {
      // Keep the pose/camera coordinates used to generate this pixel; their
      // row-time mismatch is bounded by convergence_px / (H-1).
      result.valid = true;
      result.failure = RowFailure::None;
      break;
    }
    previous_pixel = pixel;
    have_previous = true;
    s = row;
    if (iter + 1 == options.max_iterations) {
      result.failure = RowFailure::NonConverged;
      return result;
    }
  }

  if (!result.valid) {
    if (result.failure == RowFailure::None) result.failure = RowFailure::NonConverged;
    return result;
  }

  const double b = static_cast<double>(options.border);
  const double w = static_cast<double>(options.image_width);
  const double h = static_cast<double>(options.image_height);
  if (options.reject_outside &&
      (result.pixel.x() < b || result.pixel.y() < b ||
       result.pixel.x() >= w - b || result.pixel.y() >= h - b)) {
    result.valid = false;
    result.failure = RowFailure::OutsideImage;
  }
  return result;
}

Mat26 rowImuJacobian(const Vec3 &p_world, const RowProjection &projection,
                     const CameraExtrinsic &extrinsic,
                     const CameraIntrinsics &intrinsics) {
  Mat26 out = Mat26::Zero();
  if (!projection.valid) return out;
  const Vec3 &pf = projection.p_cam;
  if (!pf.allFinite() || pf.z() <= 1e-6) return out;

  Mat23 j_pi = Mat23::Zero();
  const double z = pf.z();
  const double z2 = z * z;
  j_pi(0, 0) = intrinsics.fx / z;
  j_pi(0, 2) = -intrinsics.fx * pf.x() / z2;
  j_pi(1, 1) = intrinsics.fy / z;
  j_pi(1, 2) = -intrinsics.fy * pf.y() / z2;

  const Vec3 y_imu = projection.pose.R_wi.transpose() *
                     (p_world - projection.pose.p_wi);
  Mat3 y_hat;
  y_hat << 0.0, -y_imu.z(), y_imu.y(),
           y_imu.z(), 0.0, -y_imu.x(),
           -y_imu.y(), y_imu.x(), 0.0;
  out.block<2, 3>(0, 0) = j_pi * extrinsic.R_ci * y_hat;
  out.block<2, 3>(0, 3) = -j_pi * extrinsic.R_ci * projection.pose.R_wi.transpose();
  return out;
}

EndpointJacobians endpointKnotJacobians(
    const Vec3 &p_world, const RowProjection &projection,
    const Trajectory &trajectory, const CameraExtrinsic &extrinsic,
    const CameraIntrinsics &intrinsics) {
  EndpointJacobians out;
  if (!projection.valid || trajectory.empty()) return out;
  const int m = projection.pose.segment;
  if (m < 0 || m + 1 >= static_cast<int>(trajectory.knots.size())) return out;
  const double s = projection.pose.lambda;
  out.segment = m;
  out.lambda = s;

  const Mat26 j_row = rowImuJacobian(p_world, projection, extrinsic, intrinsics);
  const Mat3 A0 = slerpEndpointRotationJacobian(
      trajectory.knots[m].R_wi, trajectory.knots[m + 1].R_wi, s, false);
  const Mat3 A1 = slerpEndpointRotationJacobian(
      trajectory.knots[m].R_wi, trajectory.knots[m + 1].R_wi, s, true);

  // Jrow maps row-pose right/translation perturbations to pixels.  A0/A1
  // map endpoint right perturbations to the row-pose right perturbation.
  out.j0.block<2, 3>(0, 0) = j_row.block<2, 3>(0, 0) * A0;
  out.j1.block<2, 3>(0, 0) = j_row.block<2, 3>(0, 0) * A1;
  out.j0.block<2, 3>(0, 3) = (1.0 - s) * j_row.block<2, 3>(0, 3);
  out.j1.block<2, 3>(0, 3) = s * j_row.block<2, 3>(0, 3);
  out.rotation0 = trajectory.knots[m].R_wi;
  out.rotation1 = trajectory.knots[m + 1].R_wi;
  return out;
}

EndpointJacobians distributeRowJacobian(const Mat26 &j_row, int segment,
                                        double lambda) {
  EndpointJacobians out;
  out.segment = segment;
  out.lambda = std::max(0.0, std::min(1.0, lambda));
  out.j0 = (1.0 - out.lambda) * j_row;
  out.j1 = out.lambda * j_row;
  return out;
}

Mat26 reduceEndpointJacobiansToBase(const EndpointJacobians &endpoints) {
  return endpoints.j0 + endpoints.j1;
}

Mat26 reduceEndpointJacobiansToBase(const EndpointJacobians &endpoints,
                                    const Trajectory &trajectory,
                                    const Mat3 &R_wi_base) {
  Mat26 out = Mat26::Zero();
  if (endpoints.segment < 0 ||
      endpoints.segment + 1 >= static_cast<int>(trajectory.knots.size()))
    return out;
  const Mat3 B0 = R_wi_base.transpose() * trajectory.knots[endpoints.segment].R_wi;
  const Mat3 B1 = R_wi_base.transpose() * trajectory.knots[endpoints.segment + 1].R_wi;
  const Mat3 Ad0 = B0.transpose();
  const Mat3 Ad1 = B1.transpose();
  out.block<2, 3>(0, 0) = endpoints.j0.block<2, 3>(0, 0) * Ad0 +
                          endpoints.j1.block<2, 3>(0, 0) * Ad1;
  out.block<2, 3>(0, 3) = endpoints.j0.block<2, 3>(0, 3) +
                          endpoints.j1.block<2, 3>(0, 3);
  return out;
}

void FrameRsStats::merge(const FrameRsStats &other) {
  projection_calls += other.projection_calls;
  projection_iterations += other.projection_iterations;
  converged += other.converged;
  rejected_outside += other.rejected_outside;
  rejected_behind += other.rejected_behind;
  rejected_nonfinite += other.rejected_nonfinite;
  rejected_nonconverged += other.rejected_nonconverged;
  rejected_invalid += other.rejected_invalid;
  for (int i = 0; i < kHardMaxIntervals; ++i) segment_usage[i] += other.segment_usage[i];
  max_iterations_observed = std::max(max_iterations_observed,
                                     other.max_iterations_observed);
}

void FrameRsStats::add(const RowProjection &projection) {
  ++projection_calls;
  projection_iterations += static_cast<std::size_t>(std::max(0, projection.iterations));
  max_iterations_observed = std::max(max_iterations_observed, projection.iterations);
  if (projection.valid) {
    ++converged;
    if (projection.pose.segment >= 0 && projection.pose.segment < kHardMaxIntervals) {
      ++segment_usage[projection.pose.segment];
    }
    return;
  }
  switch (projection.failure) {
    case RowFailure::OutsideImage: ++rejected_outside; break;
    case RowFailure::BehindCamera: ++rejected_behind; break;
    case RowFailure::NonFinite: ++rejected_nonfinite; break;
    case RowFailure::NonConverged: ++rejected_nonconverged; break;
    case RowFailure::InvalidTrajectory:
    case RowFailure::InvalidConfiguration:
    case RowFailure::SegmentOutOfRange: ++rejected_invalid; break;
    case RowFailure::None: ++rejected_invalid; break;
  }
}

}  // namespace fl2
}  // namespace paper_ports
