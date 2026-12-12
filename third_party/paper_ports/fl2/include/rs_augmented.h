// Bounded base+pose-clone state and covariance primitives for RS experiments.
//
// Error ordering: [19D base (rot 0:3, pos 3:6, expo 6, vel 7:10, ...),
//                  clone0 (rot,pos), clone1 (rot,pos), ...].
// Clone rotations use the same right perturbation as StatesGroup.
// The online frame-local implementation intentionally discards clones at the
// end of a frame; see RsAugmentedState for the explicit lifetime contract.

#ifndef PAPER_PORTS_FL2_RS_AUGMENTED_H_
#define PAPER_PORTS_FL2_RS_AUGMENTED_H_

#include <Eigen/Dense>

#include <cstdint>
#include <string>
#include <vector>

namespace paper_ports {
namespace fl2 {

constexpr int kPoseErrorDim = 6;
constexpr int kDefaultBaseStateDim = 19;
constexpr int kHardMaxClones = 16;

struct EndpointStateIndices {
  int first = -1;
  int second = -1;  // 0 denotes the terminal base state.
  bool valid = false;
};

// VIO trajectories contain K internal clones followed by one terminal base
// knot.  Segment m therefore joins clone m to clone m+1, except the last
// segment which joins clone K-1 to the current base.
inline EndpointStateIndices endpointStateIndices(int clone_count, int segment,
                                                 int base_dim = 19) {
  EndpointStateIndices out;
  if (clone_count <= 0 || segment < 0 || segment >= clone_count ||
      base_dim < kPoseErrorDim) {
    return out;
  }
  out.first = base_dim + kPoseErrorDim * segment;
  out.second = (segment + 1 == clone_count)
                   ? 0
                   : base_dim + kPoseErrorDim * (segment + 1);
  out.valid = true;
  return out;
}

// VIO keeps only the exposure suffix of a possibly scan-wide clone trajectory.
// Its local segment m must be shifted into the global clone layout before H is
// scattered; the global terminal base remains state 0.
inline EndpointStateIndices globalEndpointStateIndices(
    int clone_count, int exposure_offset, int local_segment,
    int base_dim = 19) {
  if (exposure_offset < 0 || local_segment < 0) return {};
  return endpointStateIndices(clone_count, exposure_offset + local_segment,
                              base_dim);
}

struct PoseClone {
  double t_sec = 0.0;
  Eigen::Matrix3d R_wi = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_wi = Eigen::Vector3d::Zero();
  // Propagated prior nominal used by every iterated-MAP relinearization.
  Eigen::Matrix3d prior_R_wi = Eigen::Matrix3d::Identity();
  Eigen::Vector3d prior_p_wi = Eigen::Vector3d::Zero();
  bool valid = false;
  // Index in the row trajectory, when the clone corresponds to a knot.
  int knot_index = -1;
};

class RsAugmentedState {
 public:
  RsAugmentedState() = default;
  explicit RsAugmentedState(int base_dim, int max_clones = kHardMaxClones);

  void reset();
  bool empty() const { return clones_.empty(); }
  int baseDim() const { return base_dim_; }
  int maxClones() const { return max_clones_; }
  // Raise the frame-local ceiling up to kHardMaxClones.  Existing clone/P
  // storage is unchanged until a clone is actually appended.  Returns false
  // (and leaves the old ceiling) for invalid or lower requested limits.
  bool raiseCloneCapacity(int max_clones);
  int cloneCount() const { return static_cast<int>(clones_.size()); }
  int dim() const { return base_dim_ + kPoseErrorDim * cloneCount(); }
  const std::vector<PoseClone> &clones() const { return clones_; }
  const PoseClone &clone(int index) const { return clones_.at(index); }
  PoseClone *mutableClone(int index);
  bool restoreClones(const std::vector<PoseClone> &clones);
  bool applyCloneDelta(int index, const Eigen::Matrix<double, 6, 1> &dx);
  // Start a new sequential update segment: current clone means become the
  // prior nominal states paired with the current covariance.
  void commitClonePriorsToCurrent();

  // Initializes from the propagated 19D covariance and appends a clone whose
  // cross-covariance is the current base pose block.  If a knot already exists,
  // its nominal is refreshed but no duplicate block is appended.
  bool initialize(const Eigen::MatrixXd &base_P);
  int findKnot(int knot_index) const;
  bool appendClone(const PoseClone &clone, const Eigen::MatrixXd &base_P);
  bool setBaseCovariance(const Eigen::MatrixXd &base_P);

  // Propagates P_II and P_IC with the same F/Q used by the base ESKF.  Frozen
  // clone nominals and P_CC are unchanged.
  bool propagate(const Eigen::MatrixXd &F, const Eigen::MatrixXd &Q);

  // Joint update.  dx is the error-space correction at the current linearization
  // point.  The caller applies it to base and clone nominals and then calls
  // acceptUpdate(); rollback restores a previously saved nominal/covariance.
  bool solveUpdate(const Eigen::MatrixXd &H, const Eigen::VectorXd &z,
                   const Eigen::VectorXd &r_inv_diag,
                   const Eigen::VectorXd &prior_error,
                   Eigen::VectorXd *dx, Eigen::MatrixXd *P_post = nullptr) const;
  // Full x_prior-x at current nominals.  Base order is the original 19D;
  // clone blocks are Log(R_prior^T R_current), p_prior-p_current.
  Eigen::VectorXd priorError(const Eigen::Matrix3d &base_R,
                             const Eigen::Vector3d &base_p,
                             double base_expo, const Eigen::Vector3d &base_v,
                             const Eigen::Vector3d &base_bg,
                             const Eigen::Vector3d &base_ba,
                             const Eigen::Vector3d &base_g,
                             const Eigen::Matrix3d &base_prior_R,
                             const Eigen::Vector3d &base_prior_p,
                             double base_prior_expo,
                             const Eigen::Vector3d &base_prior_v,
                             const Eigen::Vector3d &base_prior_bg,
                             const Eigen::Vector3d &base_prior_ba,
                             const Eigen::Vector3d &base_prior_g) const;
  bool applyDelta(const Eigen::VectorXd &dx,
                  Eigen::Matrix3d *base_R, Eigen::Vector3d *base_p,
                  double *base_expo, Eigen::Vector3d *base_v,
                  Eigen::Vector3d *base_bg, Eigen::Vector3d *base_ba,
                  Eigen::Vector3d *base_g);
  void acceptUpdate(const Eigen::MatrixXd &P_post);

  // Drops every clone and returns the updated 19D base covariance.  This is the
  // explicit frame-local marginalization policy: no old clone survives.
  Eigen::MatrixXd marginalizeAll() const;
  bool removeLastClone();

  const Eigen::MatrixXd &P() const { return P_; }
  Eigen::MatrixXd &mutableP() { return P_; }
  void setP(const Eigen::MatrixXd &P) { P_ = P; }
  std::string lastError() const { return last_error_; }
  uint64_t propagationCount() const { return propagation_count_; }
  uint64_t jointUpdateCount() const { return joint_update_count_; }
  uint64_t rejectedUpdateCount() const { return rejected_update_count_; }
  double lastInverseCondition() const { return last_inverse_condition_; }

  // Test-only one-shot fault seam.  The next solveUpdate call returns false
  // before touching dx/P; production code arms it only under an explicit env
  // trigger.  It is never enabled by configuration or default execution.
  void armSolveFailureForTest() const { fail_next_solve_for_test_ = true; }

 private:
  bool validDimensions() const;
  bool checkP(const Eigen::MatrixXd &P, int expected_dim = -1) const;

  int base_dim_ = kDefaultBaseStateDim;
  int max_clones_ = kHardMaxClones;
  Eigen::MatrixXd P_;
  std::vector<PoseClone> clones_;
  mutable std::string last_error_;
  mutable double last_inverse_condition_ = 1.0;
  uint64_t propagation_count_ = 0;
  uint64_t joint_update_count_ = 0;
  uint64_t rejected_update_count_ = 0;
  mutable bool fail_next_solve_for_test_ = false;
};

// Low-level functions retained for independent matrix tests.
Eigen::MatrixXd appendPoseCloneCovariance(const Eigen::MatrixXd &P,
                                          int base_state_dim);
bool propagateFrozenClones(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &F,
                           const Eigen::MatrixXd &Q,
                           int base_state_dim,
                           Eigen::MatrixXd *P_out);
bool jointCovarianceUpdate(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &H,
                           const Eigen::MatrixXd &R,
                           int base_state_dim,
                           Eigen::MatrixXd *P_out);
Eigen::MatrixXd marginalizeClones(const Eigen::MatrixXd &P,
                                  int base_state_dim);
bool isSymmetricFinite(const Eigen::MatrixXd &P, double tolerance = 1e-9);
bool spdSolve(const Eigen::MatrixXd &A, const Eigen::VectorXd &b,
              Eigen::VectorXd *x, double *inverse_condition = nullptr);

// Now returns an empty string after the frame-local runtime is connected.
std::string augmentedIntegrationBlocker();

}  // namespace fl2
}  // namespace paper_ports

#endif  // PAPER_PORTS_FL2_RS_AUGMENTED_H_
