#include "super_livo_mapping_e/optimizer/pose_graph_optimizer.hpp"

#include <array>
#include <cmath>
#include <map>
#include <string>
#include <utility>

#include <ceres/ceres.h>
#include <Eigen/Cholesky>

#include "super_livo_mapping_e/factors/ceres_pose.hpp"

namespace super_livo_mapping_e {
namespace {

struct BetweenFactor {
  BetweenFactor(const Pose3d& T_from_to, const Matrix3d& Ri, const Matrix3d& ti)
      : T_(T_from_to), Ri_(Ri), ti_(ti) {}

  template <typename T>
  bool operator()(const T* const from, const T* const to, T* residual) const {
    const T fw = from[0], fx = from[1], fy = from[2], fz = from[3];
    const T tw = to[0], txq = to[1], tyq = to[2], tzq = to[3];
    const Eigen::Quaterniond qm(T_.linear());
    // q_err = q_meas^{-1} * q_from^{-1} * q_to, expanded for Jets.
    const T mw = T(qm.w()), mx = T(-qm.x()), my = T(-qm.y()), mz = T(-qm.z());
    const T iw = fw, ix = -fx, iy = -fy, iz = -fz;
    const T aw = iw * tw - ix * txq - iy * tyq - iz * tzq;
    const T ax = iw * txq + ix * tw + iy * tzq - iz * tyq;
    const T ay = iw * tyq - ix * tzq + iy * tw + iz * txq;
    const T az = iw * tzq + ix * tyq - iy * txq + iz * tw;
    const T ew = mw * aw - mx * ax - my * ay - mz * az;
    const T ex = mw * ax + mx * aw + my * az - mz * ay;
    const T ey = mw * ay - mx * az + my * aw + mz * ax;
    const T ez = mw * az + mx * ay - my * ax + mz * aw;
    (void)ew;

    const T dx = to[4] - from[4];
    const T dy = to[5] - from[5];
    const T dz = to[6] - from[6];
    // R_wf^T (p_wt-p_wf), expanded for Jet compatibility.
    const T qw = fw, qx = fx, qy = fy, qz = fz;
    const T tx = (T(1) - T(2) * (qy * qy + qz * qz)) * dx +
                 T(2) * (qx * qy + qz * qw) * dy +
                 T(2) * (qx * qz - qy * qw) * dz;
    const T ty = T(2) * (qx * qy - qz * qw) * dx +
                 (T(1) - T(2) * (qx * qx + qz * qz)) * dy +
                 T(2) * (qy * qz + qx * qw) * dz;
    const T tz = T(2) * (qx * qz + qy * qw) * dx +
                 T(2) * (qy * qz - qx * qw) * dy +
                 (T(1) - T(2) * (qx * qx + qy * qy)) * dz;

    Eigen::Matrix<T, 3, 1> rotation_error(T(2) * ex, T(2) * ey, T(2) * ez);
    Eigen::Matrix<T, 3, 1> translation_error(tx - T(T_.translation().x()),
                                              ty - T(T_.translation().y()),
                                              tz - T(T_.translation().z()));
    // Inputs are square-root information matrices, not covariance matrices.
    // Use every entry: Omega = Ri^T Ri and Omega_t = ti^T ti.
    rotation_error = Ri_.cast<T>() * rotation_error;
    translation_error = ti_.cast<T>() * translation_error;
    for (int i = 0; i < 3; ++i) {
      residual[i] = rotation_error[i];
      residual[i + 3] = translation_error[i];
    }
    return true;
  }

  static ceres::CostFunction* Create(const Pose3d& T, const Matrix3d& Ri,
                                     const Matrix3d& ti) {
    return new ceres::AutoDiffCostFunction<BetweenFactor, 6, 7, 7>(
        new BetweenFactor(T, Ri, ti));
  }
  Pose3d T_;
  Matrix3d Ri_, ti_;
};

std::string checkSquareRootInformation(const Matrix3d& root, const char* name) {
  if (!root.allFinite()) {
    return std::string(name) + " contains non-finite entries";
  }
  const double root_norm = root.norm();
  const double symmetry_error = (root - root.transpose()).norm();
  if (symmetry_error <= 1e-12 * std::max(1.0, root_norm)) {
    Eigen::LLT<Matrix3d> direct_llt(root);
    if (direct_llt.info() != Eigen::Success) {
      return std::string(name) + " must be symmetric positive-definite for direct LLT";
    }
    const Matrix3d& direct_L = direct_llt.matrixL();
    for (int i = 0; i < 3; ++i) {
      if (!(direct_L(i, i) > 0.0) || !std::isfinite(direct_L(i, i))) {
        return std::string(name) + " is not positive-definite (non-positive LLT pivot)";
      }
    }
  }

  const Matrix3d information = root.transpose() * root;
  if (!information.allFinite()) {
    return std::string(name) + " produces non-finite information R^T R";
  }
  Eigen::LLT<Matrix3d> llt(information);
  if (llt.info() != Eigen::Success) {
    return std::string(name) +
           " failed positive-definite LLT validation of R^T R (singular or indefinite root)";
  }
  const Matrix3d& L = llt.matrixL();
  for (int i = 0; i < 3; ++i) {
    if (!(L(i, i) > 0.0) || !std::isfinite(L(i, i))) {
      return std::string(name) + " is not positive-definite (non-positive LLT pivot)";
    }
  }
  return {};
}

std::string checkNumericalLoop(const LoopConstraint& loop, double max_translation_m,
                               double max_fitness) {
  const Eigen::Matrix4d raw = loop.T_from_to.matrix();
  if (!raw.allFinite()) return "T_from_to contains non-finite entries";
  const Eigen::RowVector4d expected_bottom(0.0, 0.0, 0.0, 1.0);
  if ((raw.row(3) - expected_bottom).norm() > 1e-9) {
    return "T_from_to matrix bottom row must be [0, 0, 0, 1]";
  }

  const Matrix3d& R = loop.T_from_to.linear();
  const Matrix3d orthogonality_error = R.transpose() * R - Matrix3d::Identity();
  constexpr double kRotationTolerance = 1e-6;
  if (orthogonality_error.norm() > kRotationTolerance) {
    return "T_from_to rotation is not orthonormal (not a valid SE3 pose)";
  }
  if (!(R.determinant() > 0.0) || std::abs(R.determinant() - 1.0) > kRotationTolerance) {
    return "T_from_to rotation determinant is not +1 (not a valid SE3 pose)";
  }

  std::string error = checkSquareRootInformation(loop.rotation_information,
                                                  "rotation_information");
  if (!error.empty()) return error;
  error = checkSquareRootInformation(loop.translation_information,
                                      "translation_information");
  if (!error.empty()) return error;

  if (!std::isfinite(loop.fitness) || loop.fitness < 0.0 ||
      loop.fitness > max_fitness) {
    return "fitness must be finite and within [0, " + std::to_string(max_fitness) + "]";
  }
  if (std::isfinite(max_translation_m) &&
      loop.T_from_to.translation().norm() > max_translation_m) {
    return "T_from_to translation norm exceeds max_translation_m";
  }
  return {};
}

}  // namespace

Eigen::Matrix<double, 6, 1> evaluateBetweenFactorResidual(
    const Pose3d& T_from_to, const Matrix3d& rotation_root,
    const Matrix3d& translation_root, const Pose3d& T_w_from,
    const Pose3d& T_w_to) {
  std::array<double, 7> from;
  std::array<double, 7> to;
  poseToParameters(T_w_from, from.data());
  poseToParameters(T_w_to, to.data());
  BetweenFactor factor(T_from_to, rotation_root, translation_root);
  Eigen::Matrix<double, 6, 1> residual;
  factor(from.data(), to.data(), residual.data());
  return residual;
}

std::string loopConstraintValidationError(const LoopConstraint& loop,
                                          double max_translation_m,
                                          double max_fitness) {
  if (!loop.geometrically_verified) {
    return "geometrically_verified must be true";
  }
  return checkNumericalLoop(loop, max_translation_m, max_fitness);
}

bool validateLoopConstraint(const LoopConstraint& loop, double max_translation_m,
                            double max_fitness) {
  // Preserve the original helper's scope: geometric verification is checked by
  // optimizePoseGraph separately.
  return checkNumericalLoop(loop, max_translation_m, max_fitness).empty();
}

PoseGraphReport optimizePoseGraph(std::vector<KeyFrameState>* states,
                                  const std::vector<LoopConstraint>& loops,
                                  int max_iterations) {
  PoseGraphReport report;
  if (states == nullptr || states->empty()) {
    report.message = "No trajectory states";
    return report;
  }
  std::map<KfId, int> index;
  for (std::size_t i = 0; i < states->size(); ++i) index[(*states)[i].id] = static_cast<int>(i);

  report.loop_audits.reserve(loops.size());
  std::vector<std::pair<int, int>> loop_endpoints(loops.size(), {-1, -1});
  for (std::size_t i = 0; i < loops.size(); ++i) {
    const auto& loop = loops[i];
    LoopAuditEntry audit;
    audit.input_index = i;
    audit.from = loop.from;
    audit.to = loop.to;

    const auto a = index.find(loop.from);
    const auto b = index.find(loop.to);
    std::string reason;
    if (!loop.geometrically_verified) {
      reason = "geometrically_verified must be true";
    }
    if (a == index.end()) {
      if (!reason.empty()) reason += "; ";
      reason += "unknown from id " + std::to_string(loop.from);
    }
    if (b == index.end()) {
      if (!reason.empty()) reason += "; ";
      reason += "unknown to id " + std::to_string(loop.to);
    }
    if (a != index.end() && b != index.end() && a->second == b->second) {
      if (!reason.empty()) reason += "; ";
      reason += "from and to must be different states";
    }
    const std::string numerical_error = checkNumericalLoop(loop, 100.0, 1.0);
    if (!numerical_error.empty()) {
      if (!reason.empty()) reason += "; ";
      reason += numerical_error;
    }

    audit.accepted = reason.empty();
    audit.reason = reason;
    if (audit.accepted) {
      loop_endpoints[i] = {a->second, b->second};
      ++report.accepted_loops;
    } else {
      ++report.rejected_loops;
    }
    report.loop_audits.push_back(std::move(audit));
  }

  if (max_iterations <= 0) {
    report.message = "max_iterations must be positive";
    return report;
  }
  if (states->size() == 1) {
    const Pose3d first = (*states)[0].T_wi;
    if (!first.matrix().allFinite()) {
      report.message = "Initial state is not finite";
      return report;
    }
    report.ok = true;
    report.message = "Single fixed state; no optimization required";
    return report;
  }

  if (report.accepted_loops == 0) {
    for (const auto& state : *states) {
      if (!state.T_wi.matrix().allFinite()) {
        report.message = "Initial trajectory contains a non-finite pose";
        return report;
      }
    }
    report.ok = true;
    report.message = report.rejected_loops == 0
                         ? "No loop constraints; trajectory unchanged"
                         : "No accepted loop constraints; trajectory unchanged";
    return report;
  }

  std::vector<std::array<double, 7>> x(states->size());
  ceres::Problem problem;
  for (std::size_t i = 0; i < states->size(); ++i) {
    if (!(*states)[i].T_wi.matrix().allFinite()) {
      report.message = "Initial pose is non-finite at state index " + std::to_string(i);
      return report;
    }
    poseToParameters((*states)[i].T_wi, x[i].data());
    problem.AddParameterBlock(x[i].data(), 7, new WorldPoseParameterization());
    if (i == 0 || (*states)[i].fixed) problem.SetParameterBlockConstant(x[i].data());
  }
  // Sequential odometry edges use the current initial relative measurements.
  // They are a trajectory prior for global registration, not new sensor data.
  for (std::size_t i = 1; i < states->size(); ++i) {
    const Pose3d T = (*states)[i - 1].T_wi.inverse() * (*states)[i].T_wi;
    problem.AddResidualBlock(BetweenFactor::Create(T, Matrix3d::Identity() * 50.0,
                                                    Matrix3d::Identity() * 20.0),
                             nullptr, x[i - 1].data(), x[i].data());
  }

  for (std::size_t i = 0; i < loops.size(); ++i) {
    if (!report.loop_audits[i].accepted) continue;
    const auto [a, b] = loop_endpoints[i];
    problem.AddResidualBlock(BetweenFactor::Create(loops[i].T_from_to,
                                                    loops[i].rotation_information,
                                                    loops[i].translation_information),
                             new ceres::HuberLoss(1.0), x[a].data(), x[b].data());
  }

  ceres::Solver::Options options;
  options.max_num_iterations = max_iterations;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  report.ok = summary.termination_type == ceres::CONVERGENCE ||
              summary.termination_type == ceres::USER_SUCCESS;
  report.message = summary.message;
  report.iterations = static_cast<int>(summary.iterations.size());
  report.initial_cost = summary.initial_cost;
  report.final_cost = summary.final_cost;
  for (std::size_t i = 0; i < states->size(); ++i) {
    (*states)[i].T_wi = poseFromParameters(x[i].data());
    if (!(*states)[i].T_wi.matrix().allFinite()) report.ok = false;
  }
  if (!std::isfinite(report.final_cost)) report.ok = false;
  return report;
}

}  // namespace super_livo_mapping_e
