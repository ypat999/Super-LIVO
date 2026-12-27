#ifndef PAPER_PORTS_FL2_RS_LIDAR_H_
#define PAPER_PORTS_FL2_RS_LIDAR_H_

#include "rs_augmented.h"
#include "rs_trajectory.h"

#include <cstddef>
#include <vector>

namespace paper_ports {
namespace fl2 {

// LIO's historical points are deskewed to the propagation endpoint.  For a
// row-time observation we instead retain the original LiDAR-frame point and
// evaluate the world point at its acquisition-time IMU pose.  Calibration:
// p_imu = R_il p_lidar + p_il.
struct LidarRowObservation {
  Vec3 p_lidar = Vec3::Zero();
  Vec3 p_imu = Vec3::Zero();  // after Lidar_R_to_IMU / Lidar_offset_to_IMU
  double t_sec = 0.0;
  bool row_coupled = false;
  int segment = -1;
  double lambda = 0.0;
  Mat3 R_row_wi = Mat3::Identity();
  Vec3 p_row_wi = Vec3::Zero();
};

using Mat16 = Eigen::Matrix<double, 1, 6>;

struct LidarEndpointJacobians {
  Mat16 j0 = Mat16::Zero();  // first 3 rotation, last 3 position columns
  Mat16 j1 = Mat16::Zero();
  int first_state = -1;   // error-state index, or 0 for terminal base
  int second_state = -1;
  int segment = -1;
  double lambda = 0.0;
};

// Locate an absolute acquisition time in the K+1 knot trajectory.  Times at
// the terminal endpoint belong to the last segment with lambda=1.  No clamp
// is performed outside [t_start,t_end]: out-of-window LiDAR points must remain
// on the explicit base-only observation model.
bool locateLidarRowTime(const Trajectory &trajectory, double t_sec,
                        int *segment, double *lambda);

// Point-to-plane residual r=n^T(p_world-q).  j0/j1 are derivatives with
// respect to right-multiplied endpoint IMU rotations and additive endpoint
// world positions.  Rotation blocks include the exact first-order SLERP map;
// position interpolation is linear.  The plane normal is treated as fixed by
// the current map correspondence, matching the legacy LIO H.
LidarEndpointJacobians lidarEndpointJacobians(
    const Vec3 &p_imu, const Vec3 &normal_world,
    const Trajectory &trajectory, int segment, double lambda);

// Convenience overload using a located observation.
LidarEndpointJacobians lidarEndpointJacobians(
    const LidarRowObservation &observation, const Vec3 &normal_world,
    const Trajectory &trajectory);

// Generic voxel representative selection.  Coordinates are the deskewed body
// points used by LIO.  The first input point in each voxel is retained so its
// raw acquisition geometry/time metadata stay mutually consistent.  Input and
// metadata sizes must match.  Outputs are ordered by integer voxel coordinates.
bool selectLidarRepresentatives(
    const std::vector<Vec3> &deskewed_points,
    const std::vector<LidarRowObservation> &metadata, double voxel_size,
    std::vector<size_t> *selected_indices);

}  // namespace fl2
}  // namespace paper_ports

#endif  // PAPER_PORTS_FL2_RS_LIDAR_H_
