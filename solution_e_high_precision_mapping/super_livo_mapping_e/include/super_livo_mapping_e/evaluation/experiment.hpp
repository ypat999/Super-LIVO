#pragma once

#include <map>
#include <string>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct TrajectoryMetrics {
  bool has_ground_truth{false};
  std::string alignment{"none"};  // none or SE3; never Sim3 for map claims
  std::size_t matched_poses{0};
  double ate_rmse{0.0};
  double ate_median{0.0};
  double ate_p95{0.0};
  double rpe_trans_rmse{0.0};
  double rpe_rot_rmse{0.0};
  std::string note;
};

TrajectoryMetrics evaluateTrajectory(const std::vector<KeyFrameState>& estimated,
                                     const std::vector<KeyFrameState>& ground_truth,
                                     bool align_se3 = false);

double pointToPlaneRmse(const std::vector<LidarObservation>& observations,
                        const std::vector<KeyFrameState>& states,
                        const Pose3d& T_il, double* median = nullptr,
                        double* p95 = nullptr);

// Creates run_dir and standard subdirectories. Existing nonempty run dirs are
// never silently deleted; callers must provide a new run id or explicit reuse.
std::string createRunDirectory(const std::string& root, const std::string& dataset,
                               const std::string& stage, const std::string& run_id);

bool writeJson(const std::string& path, const std::string& json_text);
std::string makeRunManifest(const std::string& run_dir, const std::string& status,
                            const std::string& stage, const MappingConfig& config,
                            const std::vector<std::string>& input_paths = {});

}  // namespace super_livo_mapping_e
