#pragma once

#include "super_livo_visual_b/types.hpp"
#include "super_livo_visual_b/voxel_patch_map.hpp"

#include <string>
#include <vector>

namespace superlivo_b {

struct VoxelPoseRefinerOptions {
  int min_matches{8};
  int max_iterations{4};
  double robust_px{2.0};
  double max_rms_px{6.0};
  double max_pos_m{0.03};
  double max_rot_rad{0.00872664626};
  double min_depth{0.3};
  // 0 disables the corresponding prior. Priors regularize near-degenerate
  // directions (e.g. planar walls) relative to the raw LIO source pose.
  double prior_pos_sigma_m{0.0};
  double prior_rot_sigma_rad{0.0};
};

struct VoxelPoseRefinement {
  bool valid{false};
  std::string reason;
  BodyPose refined_source;
  Eigen::Matrix3d R_delta{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_delta{Eigen::Vector3d::Zero()};
  int matches{0};
  int inliers{0};
  double rms_px{0.0};
  double dx_pos_m{0.0};
  double dx_rot_rad{0.0};
  int iterations{0};
};

// Robust Gauss-Newton pose refinement on persistent 2D-3D patch matches.
// The returned correction is bounded relative to the raw source pose so it
// can be used as a coloring/geometry factor pose without altering LIO.
VoxelPoseRefinement refinePoseWithVoxelPatches(
    const std::vector<VoxelPatchMatch>& matches, const BodyPose& raw_source,
    const BodyCameraExtrinsic& extrinsic, const CameraIntrinsics& intrinsics,
    const VoxelPoseRefinerOptions& options);

}  // namespace superlivo_b
