#pragma once

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct SyntheticScene {
  Dataset dataset;
  std::vector<KeyFrameState> truth;
  std::vector<VisualLandmark> landmarks;
  std::vector<PlaneLandmark> planes;
  CameraModel camera;
};

struct SyntheticOptions {
  int frames{8};
  double dt_s{0.5};
  int points_per_plane{80};
  int visual_points{40};
  bool images{false};
  unsigned seed{7};
};

// A wall at z=6 in the world and a moving/rotating IMU trajectory. All times,
// point order and observations are deterministic and independent of ROS.
SyntheticScene makeSyntheticScene(const SyntheticOptions& options = {});

}  // namespace super_livo_mapping_e
