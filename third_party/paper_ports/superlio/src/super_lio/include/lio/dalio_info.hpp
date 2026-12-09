#pragma once

// DALIO-style pose information geometry for Super-LIO.
//
// Error-state order is [rotation(3), translation(3)] and HTVH follows the
// existing convention H^T W H.  Eigen analysis is performed in scaled
// coordinates y = S^{-1} x, S=diag(L,L,L,1,1,1), so the absolute eigenvalue
// threshold has a stable rotation/translation scale.  The projection is
// mapped back to physical coordinates with Q = S Vf Vf^T S^{-1}:
//
//   Jbar = J Q,                         Jtilde = J (I-Q)
//   Hbar = Q^T H Q,                     rbar   = Q^T r
//   Rtilde_j = R_j + Jtilde Phat Jtilde^T
//   wtilde_j = 1 / (1/w_j + Jtilde Phat Jtilde^T)
//
// This is an engineering adaptation of DALIO Eqs. (13)-(21), not a claim of
// source-level equivalence to the unpublished reference implementation.

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace LI2Sup {
namespace dalio {

using Mat6 = Eigen::Matrix<double, 6, 6>;
using Vec6 = Eigen::Matrix<double, 6, 1>;

struct Scale {
  double rotation_length = 1.0;  // metres per radian used only for conditioning

  Vec6 diagonal() const {
    const double l = (std::isfinite(rotation_length) && rotation_length > 1e-9)
                         ? rotation_length
                         : 1.0;
    Vec6 s;
    s << l, l, l, 1.0, 1.0, 1.0;
    return s;
  }
};

struct Geometry {
  bool ok = false;
  bool degenerate = false;
  int healthy_rank = 0;
  double lambda_min = 0.0;
  double lambda_max = 0.0;
  Vec6 eigenvalues = Vec6::Zero();
  Mat6 eigenvectors = Mat6::Zero();  // scaled coordinates, ascending eigenvalues
  Mat6 Q = Mat6::Identity();         // physical-coordinate sensitivity projector
  Mat6 weak_scaled_projector = Mat6::Zero();  // Vu Vu^T in scaled coordinates
  Vec6 scale_diagonal = Vec6::Ones();
};

inline Geometry analyze(const Mat6& H, double epsilon, const Scale& scale) {
  Geometry out;
  if (!H.allFinite() || !std::isfinite(epsilon) || epsilon < 0.0) return out;

  const Vec6 s = scale.diagonal();
  out.scale_diagonal = s;
  const Mat6 sn = s.asDiagonal();
  const Mat6 Hn = sn * H * sn;
  Eigen::SelfAdjointEigenSolver<Mat6> es(Hn);
  if (es.info() != Eigen::Success || !es.eigenvalues().allFinite()) return out;

  out.ok = true;
  out.eigenvalues = es.eigenvalues();
  out.eigenvectors = es.eigenvectors();
  out.lambda_min = out.eigenvalues(0);
  out.lambda_max = out.eigenvalues(5);

  Eigen::Matrix<double, 6, Eigen::Dynamic> vf(6, 6);
  int rank = 0;
  for (int i = 0; i < 6; ++i) {
    // Tiny negative round-off eigenvalues are still weak; epsilon=0 is a
    // special diagnostics-only value meaning "retain every direction".
    if (out.eigenvalues(i) >= epsilon) {
      vf.col(rank++) = out.eigenvectors.col(i);
    }
  }
  out.healthy_rank = rank;
  out.degenerate = rank < 6;

  out.weak_scaled_projector = Mat6::Identity();
  Mat6 pv = Mat6::Zero();
  if (rank > 0) {
    const auto healthy = vf.leftCols(rank);
    pv = healthy * healthy.transpose();
  }
  const Vec6 sinv = s.cwiseInverse();
  // y = S^-1 x, so a scaled projector Pv maps to physical coordinates as
  // Q = S Pv S^-1.  Q^T J then retains the healthy measurement sensitivity.
  out.Q = s.asDiagonal() * pv * sinv.asDiagonal();
  out.weak_scaled_projector = Mat6::Identity() - pv;
  if (!out.Q.allFinite()) {
    out.ok = false;
    return out;
  }
  return out;
}

struct Observation {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Vec6 J = Vec6::Zero();  // physical measurement Jacobian row (column vector)
  double w = 0.0;         // Huber/normal/distance weight, R^{-1}
  double error = 0.0;     // plane error used by existing HTVr = -J w error
};

struct WeightedUpdate {
  Mat6 H = Mat6::Zero();
  Vec6 r = Vec6::Zero();
  int used = 0;
  int nonfinite_cov = 0;
  double max_noise_inflation = 0.0;
};

inline WeightedUpdate buildProjectedUpdate(
    const std::vector<Observation, Eigen::aligned_allocator<Observation>>& observations,
    const Geometry& geometry,
    const Mat6& prior_cov,
    bool inflate_noise) {
  WeightedUpdate out;
  if (!geometry.ok || !geometry.Q.allFinite()) return out;

  const Mat6 IminusQ = Mat6::Identity() - geometry.Q;
  for (const auto& obs : observations) {
    if (!obs.J.allFinite() || !std::isfinite(obs.error) ||
        !std::isfinite(obs.w) || obs.w <= 0.0) {
      continue;
    }
    const Vec6 jbar = geometry.Q.transpose() * obs.J;  // (J Q)^T = Q^T J
    const Vec6 jtilde = IminusQ.transpose() * obs.J;
    double variance = 1.0 / obs.w;
    if (inflate_noise) {
      if (!prior_cov.allFinite()) {
        ++out.nonfinite_cov;
        continue;
      }
      const double extra = jtilde.transpose() * prior_cov * jtilde;
      if (!std::isfinite(extra) || extra < -1e-9) {
        ++out.nonfinite_cov;
        continue;
      }
      const double added = std::max(0.0, extra);
      out.max_noise_inflation = std::max(out.max_noise_inflation, added);
      variance += added;
    }
    if (!std::isfinite(variance) || variance <= 0.0) continue;
    const double w_eff = 1.0 / variance;
    out.H += jbar * w_eff * jbar.transpose();
    out.r -= jbar * w_eff * obs.error;
    ++out.used;
  }
  return out;
}

struct Counterfactual {
  bool ok = false;
  Vec6 dx = Vec6::Zero();
  Mat6 cov = Mat6::Zero();
  double dx_norm = 0.0;
  double weak_var_before = 0.0;
  double weak_var_after = 0.0;
};

// First-step 6D MAP counterfactual with a Gaussian pose prior.  Bias, gravity,
// external observations and prior manifold corrections are intentionally
// excluded; callers must label these fields as 6D-only shadow estimates.
inline bool validPriorCovariance(const Mat6& P) {
  if (!P.allFinite()) return false;
  const double scale = P.norm();
  if (!std::isfinite(scale) || scale <= 1e-12 || scale > 1e12) return false;
  if ((P - P.transpose()).norm() > 1e-6 * std::max(1.0, scale)) return false;
  Eigen::SelfAdjointEigenSolver<Mat6> ps(0.5 * (P + P.transpose()));
  if (ps.info() != Eigen::Success) return false;
  const double lo = ps.eigenvalues().minCoeff();
  const double hi = ps.eigenvalues().maxCoeff();
  return std::isfinite(lo) && std::isfinite(hi) && lo > 1e-12 && hi < 1e6 &&
         hi / std::max(lo, 1e-12) < 1e12;
}

inline Counterfactual solve6D(const Mat6& H, const Vec6& r, const Mat6& prior_cov,
                              const Geometry& geometry,
                              const Geometry& variance_geometry = Geometry{}) {
  Counterfactual out;
  if (!H.allFinite() || !r.allFinite() || !validPriorCovariance(prior_cov)) return out;
  const Mat6 prior_info = prior_cov.inverse();
  Mat6 post_info = prior_info + H;
  post_info = 0.5 * (post_info + post_info.transpose());
  Eigen::LDLT<Mat6> ldlt(post_info);
  if (ldlt.info() != Eigen::Success) return out;
  const Mat6 post_cov = ldlt.solve(Mat6::Identity());
  const Vec6 dx = ldlt.solve(r);
  if (!dx.allFinite() || !post_cov.allFinite()) return out;

  out.dx = dx;
  out.dx_norm = dx.norm();
  out.cov = 0.5 * (post_cov + post_cov.transpose());
  if (variance_geometry.ok && variance_geometry.healthy_rank < 6) {
    // x_phys = S y_scaled, hence P_y = S^{-1} P_x S^{-T}.
    const Mat6 sinv = variance_geometry.scale_diagonal.cwiseInverse().asDiagonal();
    const Mat6 py_before = sinv * prior_cov * sinv.transpose();
    const Mat6 py_after = sinv * out.cov * sinv.transpose();
    const Mat6 weak = variance_geometry.weak_scaled_projector;
    out.weak_var_before = (weak * py_before * weak.transpose()).trace();
    out.weak_var_after = (weak * py_after * weak.transpose()).trace();
  }
  // Norm/trace can overflow even when every input matrix element is finite.
  if (!std::isfinite(out.dx_norm) || !std::isfinite(out.weak_var_before) ||
      !std::isfinite(out.weak_var_after)) {
    out = Counterfactual{};
    return out;
  }
  out.ok = true;
  return out;
}

struct FrameSummary {
  bool valid = false;
  bool all_batches_processed = true;
  bool early_stopped = false;
  bool suppression_applied = false;
  int processed_points = 0;
  int selected_points = 0;
  int healthy_rank = 0;
  double lambda_min = 0.0;
  double lambda_max = 0.0;
  double max_noise_inflation = 0.0;
  Vec6 eigenvalues = Vec6::Zero();

  bool shadow_ok = false;
  int prior_rejected = 0;
  double prior_cov_trace = 0.0;
  double dx_raw = 0.0;
  double dx_trunc = 0.0;
  double dx_project = 0.0;
  double dx_statistical = 0.0;
  double weak_var_raw = 0.0;
  double weak_var_trunc = 0.0;
  double weak_var_project = 0.0;
  double weak_var_statistical = 0.0;
};

struct BatchPolicy {
  int batch_count = 8;

  std::size_t batchSize(std::size_t point_count) const {
    const int n = std::max(1, batch_count);
    return std::max<std::size_t>(
        1, (point_count + static_cast<std::size_t>(n) - 1) /
               static_cast<std::size_t>(n));
  }

  bool isBoundary(std::size_t index, std::size_t point_count) const {
    if (point_count == 0 || index >= point_count) return false;
    const std::size_t next = index + 1;
    return next == point_count || next % batchSize(point_count) == 0;
  }

  bool shouldStop(const Mat6& accumulated_H, double epsilon,
                  const Scale& scale) const {
    const auto g = analyze(accumulated_H, epsilon, scale);
    return g.ok && g.lambda_min >= epsilon;
  }
};

struct BatchStat {
  int batch = 0;
  std::size_t begin = 0;
  std::size_t end = 0;
  int points = 0;
  int effective = 0;
  double batch_lambda_min = 0.0;
  double cumulative_lambda_min = 0.0;
  double cumulative_lambda_max = 0.0;
  bool threshold_reached = false;
};

}  // namespace dalio
}  // namespace LI2Sup
