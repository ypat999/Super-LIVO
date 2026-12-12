#include "rs_lidar.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

namespace paper_ports {
namespace fl2 {
namespace {

bool validSegment(const Trajectory &trajectory, int segment, double lambda) {
  return trajectory.valid && !trajectory.empty() && segment >= 0 &&
         segment + 1 < static_cast<int>(trajectory.knots.size()) &&
         std::isfinite(lambda) && lambda >= 0.0 && lambda <= 1.0;
}

}  // namespace

bool locateLidarRowTime(const Trajectory &trajectory, double t_sec,
                        int *segment, double *lambda) {
  if (!segment || !lambda || !trajectory.valid || trajectory.empty() ||
      !std::isfinite(t_sec)) {
    return false;
  }
  constexpr double kTimeEps = 1e-9;
  if (t_sec < trajectory.t_start - kTimeEps ||
      t_sec > trajectory.t_end + kTimeEps) {
    return false;
  }
  const int intervals = trajectory.intervals();
  if (intervals <= 0) return false;

  // Knot times are strictly increasing.  Binary search also handles the
  // adaptive non-uniform intervals used by the IMU lifecycle.
  int lo = 0;
  int hi = intervals;
  while (lo + 1 < hi) {
    const int mid = (lo + hi) / 2;
    if (trajectory.knots[mid].t <= t_sec)
      lo = mid;
    else
      hi = mid;
  }
  int m = lo;
  if (m >= intervals) m = intervals - 1;
  const double t0 = trajectory.knots[m].t;
  const double t1 = trajectory.knots[m + 1].t;
  if (!(t1 > t0)) return false;
  double s = (t_sec - t0) / (t1 - t0);
  s = std::max(0.0, std::min(1.0, s));
  // Keep an interior knot on the preceding segment, consistent with
  // locateSegment() for image rows.
  if (s <= kTimeEps && m > 0 && std::abs(t_sec - t0) <= kTimeEps) {
    --m;
    s = 1.0;
  }
  *segment = m;
  *lambda = s;
  return true;
}

LidarEndpointJacobians lidarEndpointJacobians(
    const Vec3 &p_imu, const Vec3 &normal_world,
    const Trajectory &trajectory, int segment, double lambda) {
  LidarEndpointJacobians out;
  if (!validSegment(trajectory, segment, lambda) || !p_imu.allFinite() ||
      !normal_world.allFinite() || normal_world.norm() < 1e-12) {
    return out;
  }
  out.segment = segment;
  out.lambda = lambda;
  // Preserve the map normal's original scale: the legacy residual and H both
  // use plane.normal_ directly, so renormalizing only H would weight the same
  // row inconsistently.  degenerate normals are rejected above.
  const Vec3 &n = normal_world;
  const Mat3 A0 = slerpEndpointRotationJacobian(
      trajectory.knots[segment].R_wi,
      trajectory.knots[segment + 1].R_wi, lambda, false);
  const Mat3 A1 = slerpEndpointRotationJacobian(
      trajectory.knots[segment].R_wi,
      trajectory.knots[segment + 1].R_wi, lambda, true);

  // p_w = R_wi p_imu + p_wi.  Right perturbation R <- R Exp(dtheta)
  // gives d(R p_imu) = -R [p_imu]_x dtheta.
  const Mat3 R_row = [&]() {
    Eigen::Quaterniond q0(trajectory.knots[segment].R_wi);
    Eigen::Quaterniond q1(trajectory.knots[segment + 1].R_wi);
    if (q0.dot(q1) < 0.0) q1.coeffs() = -q1.coeffs();
    q0.normalize();
    q1.normalize();
    return q0.slerp(lambda, q1).normalized().toRotationMatrix();
  }();
  Mat3 p_hat;
  p_hat << 0.0, -p_imu.z(), p_imu.y(),
           p_imu.z(), 0.0, -p_imu.x(),
           -p_imu.y(), p_imu.x(), 0.0;
  const Eigen::RowVector3d j_row_rot =
      -(n.transpose() * R_row * p_hat);
  out.j0.block<1, 3>(0, 0) = j_row_rot * A0;
  out.j1.block<1, 3>(0, 0) = j_row_rot * A1;
  out.j0.block<1, 3>(0, 3) = (1.0 - lambda) * n.transpose();
  out.j1.block<1, 3>(0, 3) = lambda * n.transpose();

  // Clone m is state 19+6m.  The last knot is the current terminal base; its
  // pose-error block is the original six columns at state 0.
  const int clones = static_cast<int>(trajectory.knots.size()) - 1;
  out.first_state = kDefaultBaseStateDim + 6 * segment;
  out.second_state = (segment + 1 == clones)
                         ? 0
                         : kDefaultBaseStateDim + 6 * (segment + 1);
  return out;
}

LidarEndpointJacobians lidarEndpointJacobians(
    const LidarRowObservation &observation, const Vec3 &normal_world,
    const Trajectory &trajectory) {
  if (!observation.row_coupled) return {};
  return lidarEndpointJacobians(observation.p_imu, normal_world, trajectory,
                                observation.segment, observation.lambda);
}

bool selectLidarRepresentatives(
    const std::vector<Vec3> &deskewed_points,
    const std::vector<LidarRowObservation> &metadata, double voxel_size,
    std::vector<size_t> *selected_indices) {
  if (!selected_indices || deskewed_points.size() != metadata.size() ||
      !std::isfinite(voxel_size) || voxel_size <= 0.0) {
    return false;
  }
  using Cell = std::tuple<int64_t, int64_t, int64_t>;
  std::map<Cell, size_t> first_by_cell;
  for (size_t i = 0; i < deskewed_points.size(); ++i) {
    const Vec3 &p = deskewed_points[i];
    if (!p.allFinite()) continue;
    const Cell cell(
        static_cast<int64_t>(std::floor(p.x() / voxel_size)),
        static_cast<int64_t>(std::floor(p.y() / voxel_size)),
        static_cast<int64_t>(std::floor(p.z() / voxel_size)));
    first_by_cell.emplace(cell, i);
  }
  selected_indices->clear();
  selected_indices->reserve(first_by_cell.size());
  for (const auto &entry : first_by_cell)
    selected_indices->push_back(entry.second);
  return true;
}

}  // namespace fl2
}  // namespace paper_ports
