// FAST-LIVO-RS experiment: bounded row-time trajectory and projection math.
//
// This module intentionally has no ROS, Sophus or PCL dependency.  It models
// normalized image-row time, adaptive knot spacing, SO(3) interpolation and
// the two-endpoint first-order Jacobian allocation from the paper.
//
// IMPORTANT: the online row-only integration in this port treats the nominal
// knot trajectory as rigidly attached to the current 19D base state.  The
// endpoint blocks are accumulated and reduced to the common base error; this
// is NOT covariance-coupled clone augmentation.  See rs_augmented.h for the
// independently tested covariance primitives and the integration blocker.

#ifndef PAPER_PORTS_FL2_RS_TRAJECTORY_H_
#define PAPER_PORTS_FL2_RS_TRAJECTORY_H_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace paper_ports {
namespace fl2 {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat23 = Eigen::Matrix<double, 2, 3>;
using Mat26 = Eigen::Matrix<double, 2, 6>;

constexpr int kBaseStateDim = 19;
constexpr int kHardMaxIntervals = 16;

enum class RowFailure {
  None = 0,
  InvalidConfiguration,
  InvalidTrajectory,
  NonFinite,
  BehindCamera,
  OutsideImage,
  NonConverged,
  SegmentOutOfRange
};

const char *toString(RowFailure failure);

struct RsConfig {
  // New paper-port switches.  Every online path is off by default; the legacy
  // rolling_shutter.* path remains untouched unless explicitly enabled.
  bool row_enable = false;
  bool query_enable = false;
  bool residual_enable = false;
  bool map_create_enable = false;
  bool reference_warp_enable = false;
  bool color_enable = false;
  bool augmented = false;

  double readout_time_sec = 0.0;
  double base_row_s = 0.5;  // normalized row corresponding to base/image time
  int kmax = 4;
  double theta_tol_rad = 0.03490658503988659;  // 2 degrees
  double d_tol_m = 0.02;
  double dt_min_sec = 0.002;
  int projection_max_iterations = 5;
  double projection_tol_px = 0.05;

  bool diagnostic_enable = false;
  std::string diagnostic_dir;
};

struct ConfigValidation {
  RsConfig value;
  std::vector<std::string> warnings;
  bool augmented_blocked = false;
};

// Clamps numeric values to finite, bounded ranges.  rs_augmented is deliberately
// not accepted as an online mode: validate() reports augmented_blocked.
ConfigValidation validateRsConfig(const RsConfig &input);

struct KnotBudget {
  int kmax = 4;
  double theta_tol_rad = 0.03490658503988659;
  double d_tol_m = 0.02;
  double dt_min_sec = 0.002;
};

struct KnotBuildStats {
  int requested_intervals = 0;
  int intervals = 0;
  bool budget_capped = false;
  double dt_limit_sec = 0.0;
};

// Eq. (9)-(13), with an explicit epsilon and dt_min.  The returned absolute
// times contain Ts and Te and have at most kmax intervals (kmax+1 knots).
// A final shorter interval is allowed so that Te is always covered.
std::vector<double> adaptiveKnotTimes(double t_start, double t_end,
                                       double omega_dot_norm,
                                       double accel_norm,
                                       const KnotBudget &budget,
                                       KnotBuildStats *stats = nullptr);

struct Knot {
  double s = 0.0;  // normalized row time, [0,1]
  double t = 0.0;  // seconds in the same clock domain as the exposure window
  Mat3 R_wi = Mat3::Identity();
  Vec3 p_wi = Vec3::Zero();
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct Trajectory {
  double t_start = 0.0;
  double t_end = 0.0;
  std::vector<Knot> knots;
  bool valid = false;
  KnotBuildStats build_stats;

  bool empty() const { return knots.size() < 2; }
  int intervals() const { return empty() ? 0 : static_cast<int>(knots.size()) - 1; }
};

struct MotionSample {
  Vec3 omega_wi_body = Vec3::Zero();  // bias-corrected body angular rate
  Vec3 accel_world = Vec3::Zero();    // gravity-compensated world acceleration
};

// Build the documented engineering approximation: knot positions/rotations are
// sampled from the current base plus constant body omega and world acceleration,
// then linearly/SLERP interpolated by poseAtS().  t_base/base_s locate the
// current 19D state inside the exposure window (the existing synchronization
// shifts the image cut to the middle row, hence base_s=0.5 for this port).
// This is not an IMU-history clone trajectory and not covariance augmentation.
Trajectory makeLocalMotionTrajectory(double t_start, double t_end,
                                     double t_base, double base_s,
                                     const Mat3 &R_wi_base,
                                     const Vec3 &p_wi_base,
                                     const Vec3 &v_wi_base,
                                     const MotionSample &motion,
                                     double omega_dot_norm,
                                     const KnotBudget &budget);

struct PoseSample {
  Mat3 R_wi = Mat3::Identity();
  Vec3 p_wi = Vec3::Zero();
  double s = 0.0;
  double t = 0.0;
  int segment = 0;
  double lambda = 0.0;  // weight of knot segment+1
  std::array<int, 2> knot_indices{{0, 1}};
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// Interior knot s_m belongs to the preceding segment (lambda=1), except the
// terminal row which is fixed to the last segment with lambda=1.
bool locateSegment(const Trajectory &trajectory, double s, int *segment,
                   double *lambda);

bool poseAtS(const Trajectory &trajectory, double s, PoseSample *out);
// Evaluate a known segment/weight directly.  This is required for adaptive,
// non-uniform knot times where a normalized time cannot encode both segment
// and lambda by a single index fraction.
bool poseAtSegment(const Trajectory &trajectory, int segment, double lambda,
                   PoseSample *out);

Mat3 so3Exp(const Vec3 &phi);
Vec3 so3Log(const Mat3 &R);
Mat3 so3RightJacobian(const Vec3 &phi);
Mat3 so3RightJacobianInverse(const Vec3 &phi);

// Right-tangent derivative d(delta q(s))/d(delta q0/q1) for q(s)=SLERP(q0,q1,s).
// The returned matrices multiply local right perturbations at the endpoints.
Mat3 slerpEndpointRotationJacobian(const Mat3 &R_wi0, const Mat3 &R_wi1,
                                   double lambda, bool second_endpoint);

struct CameraExtrinsic {
  // p_cam = R_ci p_imu + p_ci.  This is the FL2 Rci/Pci convention.
  Mat3 R_ci = Mat3::Identity();
  Vec3 p_ci = Vec3::Zero();
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct CameraIntrinsics {
  double fx = 1.0;
  double fy = 1.0;
  double cx = 0.0;
  double cy = 0.0;
};

struct RowProjectionOptions {
  int image_width = 0;
  int image_height = 0;
  int border = 0;
  int max_iterations = 5;
  double convergence_px = 0.05;
  bool reject_outside = true;
};

struct RowProjection {
  bool valid = false;
  bool row_used = false;
  RowFailure failure = RowFailure::InvalidConfiguration;
  Vec2 pixel = Vec2::Zero();
  Vec3 p_cam = Vec3::Zero();
  PoseSample pose;
  int iterations = 0;
  int projection_calls = 0;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using PoseProjectFunction =
    std::function<bool(const PoseSample &pose, Vec3 *p_cam, Vec2 *pixel)>;

// Fixed-point iteration u^(j) = pi(T(s(v^(j-1))) p_w), v^(j)=pixel.y.
// The callback supplies the camera projection so vikit camera models can be
// used by VIO.  A failed projection or non-finite row is a hard rejection.
RowProjection solveRowProjection(const Vec3 &p_world,
                                 const Trajectory &trajectory,
                                 const CameraExtrinsic &extrinsic,
                                 const RowProjectionOptions &options,
                                 const PoseProjectFunction &project);

// Pinhole callback used by unit tests and by the Jacobian helper.
bool projectPinhole(const Vec3 &p_world, const PoseSample &pose,
                    const CameraExtrinsic &extrinsic,
                    const CameraIntrinsics &intrinsics, Vec3 *p_cam,
                    Vec2 *pixel);

// Jacobian of pixel projection with respect to a right-multiplied IMU rotation
// error (R_wi <- R_wi Exp(dtheta)) and additive world position error.  This
// includes the calibrated IMU-camera lever arm.
Mat26 rowImuJacobian(const Vec3 &p_world, const RowProjection &projection,
                     const CameraExtrinsic &extrinsic,
                     const CameraIntrinsics &intrinsics);

struct EndpointJacobians {
  Mat26 j0 = Mat26::Zero();  // actual derivative wrt knot 0 right pose error
  Mat26 j1 = Mat26::Zero();  // actual derivative wrt knot 1 right pose error
  double lambda = 0.0;
  int segment = 0;
  Mat3 rotation0 = Mat3::Identity();  // Ad_{R_k0^-1 R_base} filled by reducer
  Mat3 rotation1 = Mat3::Identity();
};

// Exact first-order SLERP rotation blocks and exact linear position weights.
// j0/j1 each have at most one adjacent knot pair (segment, segment+1).
EndpointJacobians endpointKnotJacobians(
    const Vec3 &p_world, const RowProjection &projection,
    const Trajectory &trajectory, const CameraExtrinsic &extrinsic,
    const CameraIntrinsics &intrinsics);

// Deprecated simple allocation helper retained for testing the paper weights.
// It returns (1-lambda)Jrow / lambda Jrow, not the full SLERP rotation map.
EndpointJacobians distributeRowJacobian(const Mat26 &j_row, int segment,
                                        double lambda);

// Paper Eq. (26)-(27): (1-lambda) Jrow and lambda Jrow.  For SLERP rotation
// these are the documented first-order small-relative-rotation endpoint
// factors; translation interpolation is exact.
EndpointJacobians distributeRowJacobian(const Mat26 &j_row, int segment,
                                        double lambda);

// Common-base reduction for row-only mode.  Every knot is rigidly attached to
// the current base, so at first order the two endpoint blocks sum to Jrow.
Mat26 reduceEndpointJacobiansToBase(const EndpointJacobians &endpoints);

// Rigid-base reduction for R_k = R_base B_k and p_k = p_base + ...:
// delta_k = Ad_{B_k^-1} delta_base for local right rotation errors.
Mat26 reduceEndpointJacobiansToBase(const EndpointJacobians &endpoints,
                                    const Trajectory &trajectory,
                                    const Mat3 &R_wi_base);

struct FrameRsStats {
  std::size_t projection_calls = 0;
  std::size_t projection_iterations = 0;
  std::size_t converged = 0;
  std::size_t rejected_outside = 0;
  std::size_t rejected_behind = 0;
  std::size_t rejected_nonfinite = 0;
  std::size_t rejected_nonconverged = 0;
  std::size_t rejected_invalid = 0;
  std::size_t segment_usage[kHardMaxIntervals]{};
  int max_iterations_observed = 0;

  void reset() { *this = FrameRsStats(); }
  void add(const RowProjection &projection);
  void merge(const FrameRsStats &other);
};

}  // namespace fl2
}  // namespace paper_ports

#endif  // PAPER_PORTS_FL2_RS_TRAJECTORY_H_
