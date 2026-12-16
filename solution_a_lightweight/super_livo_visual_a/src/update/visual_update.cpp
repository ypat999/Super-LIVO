#include "super_livo_visual_a/update/visual_update.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

#include "super_livo_common/anisotropic_prior.hpp"

namespace superlivo_a {

VisualUpdate::VisualUpdate(const Options& options) : options_(options) {}

VisualUpdateOutput VisualUpdate::apply(const VisualUpdateInput& input,
                                       const GateDecision& decision) const {
  VisualUpdateOutput output;

  // 总开关关闭，或门控判定视觉不参与更新。
  if (!options_.enable) {
    output.rejection_reason = "update-disabled";
    return output;
  }
  if (decision.mode == VisualMode::kTrackingOnly || decision.mode == VisualMode::kRejected) {
    output.rejection_reason = "gate:" + decision.reason;
    return output;
  }
  if (decision.visual_weight <= 0.0) {
    output.rejection_reason = "zero-visual-weight";
    return output;
  }
  if (input.valid_constraints < std::max(1, input.min_constraints)) {
    output.rejection_reason = "insufficient-visual-constraints";
    return output;
  }

  if (!solveRegularized6D(input, decision.visual_weight, options_, &output.dx)) {
    output.rejection_reason = "solve-failed";
    return output;
  }
  output.solved_dx_norm = output.dx.norm();
  if (output.solved_dx_norm > options_.max_dx_norm) {
    output.rejection_reason = "dx-norm-too-large";
    return output;
  }

  output.accepted = true;
  output.cost = input.cost;
  return output;
}

bool VisualUpdate::solveRegularized6D(const VisualUpdateInput& input,
                                     double visual_weight,
                                     const Options& options,
                                     Eigen::VectorXd* dx) {
  if (dx == nullptr || !std::isfinite(visual_weight) || visual_weight <= 0.0 ||
      input.H.rows() != 6 || input.H.cols() != 6 || input.b.size() != 6 ||
      !input.H.allFinite() || !input.b.allFinite()) {
    return false;
  }

  // 权重 = 门控权重 * 视觉质量（质量限制在 [0.1, 1.0]，避免完全失效）。
  const double quality = std::min(1.0, std::max(0.1, input.quality));
  const double weight = visual_weight * quality;

  Eigen::MatrixXd H = weight * input.H;
  Eigen::VectorXd b = weight * input.b;

  // LiDAR 先验正则：把"当前位姿即 LiDAR 位姿"当成一个信息量为
  // diag(1/σ_rot², 1/σ_pos²) 的高斯先验（残差为 0）叠加进来。
  // 没有它，dx 就是无正则最小二乘解，门控权重 w 会被左右同时约掉、
  // 视觉一旦接受就一步全量接管位姿。有了它，w 才真正插值两种传感器。
  const double kp_rot = 1.0 / std::max(1e-12, options.prior_rot_sigma *
                                                  options.prior_rot_sigma);
  const double kp_pos = 1.0 / std::max(1e-12, options.prior_pos_sigma *
                                                  options.prior_pos_sigma);
  for (int i = 0; i < 3; ++i) {
    H(i, i) += kp_rot;
  }

  // 位置先验：健康场景各向同性；退化时沿退化方向松开、垂直方向收紧。
  Eigen::Matrix3d info_pos = Eigen::Matrix3d::Identity() * kp_pos;
  if (options.directional_prior_en) {
    // A/B 共用：info = (1-sev)·base + sev·(kd·u·uᵀ + kh·(I−u·uᵀ))。
    info_pos = superlivo_common::directionalPositionInformation(
        info_pos, input.degen_severity, input.degen_dir_w,
        options.prior_pos_sigma_healthy, options.prior_pos_sigma_degen);
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      H(3 + i, 3 + j) += info_pos(i, j);
    }
  }

  // 阻尼项：防止退化方向上的病态求解。
  const double damping = 1e-6 * std::max(1.0, H.diagonal().cwiseAbs().maxCoeff());
  H.diagonal().array() += damping;

  // 求解 H * dx = -b（法方程形式）。
  Eigen::LDLT<Eigen::MatrixXd> ldlt(H);
  if (ldlt.info() != Eigen::Success) {
    return false;
  }
  const Eigen::VectorXd solution = ldlt.solve(-b);
  if (ldlt.info() != Eigen::Success || !solution.allFinite()) {
    return false;
  }
  *dx = solution;
  return true;
}

const VisualUpdate::Options& VisualUpdate::options() const { return options_; }

}  // namespace superlivo_a
