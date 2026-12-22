#pragma once

#include <limits>
#include <string>
#include <vector>

#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct LoopAuditEntry {
  std::size_t input_index{0};
  KfId from{0};
  KfId to{0};
  bool accepted{false};
  std::string reason;
};

struct PoseGraphReport {
  bool ok{false};
  std::string message;
  int iterations{0};
  double initial_cost{0.0};
  double final_cost{0.0};
  std::size_t accepted_loops{0};
  std::size_t rejected_loops{0};
  std::vector<LoopAuditEntry> loop_audits;
};

// T_from_to is the measured pose of the 'to' frame in the 'from' frame:
// T_w_from^{-1} T_w_to = T_from_to.
PoseGraphReport optimizePoseGraph(std::vector<KeyFrameState>* states,
                                  const std::vector<LoopConstraint>& loops,
                                  int max_iterations = 30);

// Geometric verification against corresponding plane/point summaries. The
// initial implementation checks finite transforms, translation bounds and
// information matrix positivity; callers must additionally run ICP or an
// explicit overlap test before marking a loop verified.
bool validateLoopConstraint(const LoopConstraint& loop, double max_translation_m = 100.0,
                            double max_fitness = 1.0);

// Empty string means valid. Information matrices are square-root factors:
// R^T R must be positive definite; their full values whiten the residuals.
std::string loopConstraintValidationError(const LoopConstraint& loop,
                                          double max_translation_m = 100.0,
                                          double max_fitness = 1.0);

// Unrobustified whitened residual, exposed for factor-level tests and audits.
Eigen::Matrix<double, 6, 1> evaluateBetweenFactorResidual(
    const Pose3d& T_from_to, const Matrix3d& rotation_root,
    const Matrix3d& translation_root, const Pose3d& T_w_from,
    const Pose3d& T_w_to);

}  // namespace super_livo_mapping_e
