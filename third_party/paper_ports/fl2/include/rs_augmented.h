// Covariance primitives for covariance-coupled RS clones.
//
// These formulas are unit-testable independently of FAST-LIVO2's 19D ESKF.
// They are NOT connected to ImuProcess/LIVMapper: see integrationBlocker().

#ifndef PAPER_PORTS_FL2_RS_AUGMENTED_H_
#define PAPER_PORTS_FL2_RS_AUGMENTED_H_

#include <Eigen/Dense>
#include <Eigen/Core>

#include <string>

namespace paper_ports {
namespace fl2 {

constexpr int kPoseErrorDim = 6;

// Selection S=[I_6 0] from the current augmented vector to base pose error.
// Appending a clone yields P_aug=[[P, P S^T],[S P, S P S^T]].
Eigen::MatrixXd appendPoseCloneCovariance(const Eigen::MatrixXd &P,
                                          int base_state_dim);

// F is the base error transition (usually 19x19), Q the base process noise.
// Clone nominals are frozen, so only P_II and P_IC change:
//   P_II' = F P_II F^T + Q,  P_IC' = F P_IC,  P_CC' = P_CC.
bool propagateFrozenClones(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &F,
                           const Eigen::MatrixXd &Q,
                           int base_state_dim,
                           Eigen::MatrixXd *P_out);

// Joseph-form joint update for base+clones.  H columns follow the same block
// ordering as P.  No state nominal is updated by this covariance-only helper.
bool jointCovarianceUpdate(const Eigen::MatrixXd &P,
                           const Eigen::MatrixXd &H,
                           const Eigen::MatrixXd &R,
                           int base_state_dim,
                           Eigen::MatrixXd *P_out);

// Discard every clone row/column and return the base covariance.
Eigen::MatrixXd marginalizeClones(const Eigen::MatrixXd &P,
                                  int base_state_dim);

bool isSymmetricFinite(const Eigen::MatrixXd &P, double tolerance = 1e-9);

// Exact integration status.  rs_augmented must remain rejected until all items
// are implemented in the live propagation, LIO update, VIO update and reset.
std::string augmentedIntegrationBlocker();

}  // namespace fl2
}  // namespace paper_ports

#endif  // PAPER_PORTS_FL2_RS_AUGMENTED_H_
