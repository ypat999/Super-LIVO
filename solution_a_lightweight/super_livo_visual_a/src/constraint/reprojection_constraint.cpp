#include "super_livo_visual_a/constraint/reprojection_constraint.hpp"

#include <cmath>

// Matrix4d::inverse() 需要 LU 模块的 Inverse 求值特化，否则运行期无限递归。
#include <Eigen/LU>

#include "super_livo_common/measurement_noise.hpp"

namespace superlivo_a {

namespace {
/// 反对称矩阵（李代数 so(3) 的 hat 算子）。
Eigen::Matrix3d skew(const Eigen::Vector3d& p) {
  Eigen::Matrix3d m;
  m << 0.0, -p.z(), p.y(),
       p.z(), 0.0, -p.x(),
       -p.y(), p.x(), 0.0;
  return m;
}

/// Huber 核权重：小残差保持二次，大残差降为线性。
double huberWeight(double norm, double delta) {
  if (delta <= 0.0 || norm <= delta) {
    return 1.0;
  }
  return delta / norm;
}
}  // namespace

ReprojectionConstraint::ReprojectionConstraint(const Options& options) : options_(options) {}

std::vector<VisualResidualBlock> ReprojectionConstraint::build(
    const std::vector<FeatureObs>& features,
    const std::vector<FeatureDepth>& depths, const Eigen::Matrix4d& T_wc,
    ReprojectionBuildStats* stats) const {
  if (stats) *stats = ReprojectionBuildStats{};
  std::vector<VisualResidualBlock> blocks;
  if (options_.fx <= 0.0 || options_.fy <= 0.0) {
    return blocks;  // 内参未配置
  }

  // 残差按特征 id 配对（depth 与 feature 顺序可能不一致）。
  auto findDepth = [&depths](int id) -> const FeatureDepth* {
    for (const auto& d : depths) {
      if (d.id == id) {
        return d.valid ? &d : nullptr;
      }
    }
    return nullptr;
  };

  // T_CW = T_WC^{-1}
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  const Eigen::Matrix3d R_cw = T_cw.block<3, 3>(0, 0);
  const Eigen::Vector3d t_cw = T_cw.block<3, 1>(0, 3);

  blocks.reserve(features.size());
  for (const auto& feature : features) {
    if (feature.track_age < options_.min_track_age) {
      if (stats) ++stats->age_rejected;
      continue;
    }
    const FeatureDepth* depth = findDepth(feature.id);
    if (depth == nullptr) {
      if (stats) ++stats->depth_missing;
      continue;
    }

    // 世界点 -> 相机系
    const Eigen::Vector3d p_c = R_cw * depth->xyz_world + t_cw;
    if (p_c.z() <= 1e-3) {
      if (stats) ++stats->behind_camera;
      continue;
    }

    // 预测像素
    const double inv_z = 1.0 / p_c.z();
    const double u_pred = options_.fx * p_c.x() * inv_z + options_.cx;
    const double v_pred = options_.fy * p_c.y() * inv_z + options_.cy;

    // 残差 r = z - pi(...)
    const Eigen::Vector2d residual(feature.u - u_pred, feature.v - v_pred);
    const double pixel_error = residual.norm();
    if (pixel_error > options_.max_pixel_error) {
      if (stats) {
        ++stats->pixel_outliers;
        const std::string source = depth->source;
        if (source == "local_map") {
          ++stats->pixel_outliers_local_map;
        } else if (source == "sweep") {
          ++stats->pixel_outliers_sweep;
        } else if (source == "recent_anchor") {
          ++stats->pixel_outliers_recent_anchor;
        }
      }
      continue;  // 外点（可能来自错误深度关联）
    }

    // d(pi)/d(P_C)
    Eigen::Matrix<double, 2, 3> dpi_dpc;
    dpi_dpc << options_.fx * inv_z, 0.0, -options_.fx * p_c.x() * inv_z * inv_z,
               0.0, options_.fy * inv_z, -options_.fy * p_c.y() * inv_z * inv_z;

    // 对相机位姿左扰动 δ = [φ; ρ]（旋转在前、平移在后）：
    //   ∂P_C/∂φ = R_cw·[P_W]×，∂P_C/∂ρ = -R_cw
    // 故 dr/dδ = -dpi_dPc · [∂P_C/∂φ, ∂P_C/∂ρ]
    Eigen::Matrix<double, 3, 6> dPc_ddelta;
    dPc_ddelta.block<3, 3>(0, 0) = R_cw * skew(depth->xyz_world);
    dPc_ddelta.block<3, 3>(0, 3) = -R_cw;
    const Eigen::Matrix<double, 2, 6> jacobian = -dpi_dpc * dPc_ddelta;

    VisualResidualBlock block;
    block.id = feature.id;
    block.residual = residual;
    block.jacobian = jacobian;
    block.weight = huberWeight(pixel_error, options_.huber_delta);
    // 测量方差：像素噪声 ⊕ 深度关联锚点不确定度投影（f·σ_anchor/z）。
    // 缺这一项等价于宣称每个特征能把位姿约束到 1 px（z=5 m 处仅 0.8 cm），
    // 80 个特征叠加后位姿"精度"达毫米级，视觉会盖过 LiDAR 先验、把位姿
    // 直接拉到拟合地图上，实测表现为修正量忽大忽小、不可信。
    const double f_mean = 0.5 * (options_.fx + options_.fy);
    block.variance = superlivo_common::reprojectionVariance(
        options_.sigma_pix, f_mean, options_.sigma_anchor, inv_z);
    if (stats && depth->has_normal) ++stats->lidar_normal_available;
    if (stats && depth->has_covariance) ++stats->lidar_covariance_available;
    if (options_.use_lidar_normal && depth->has_normal) {
      // A viewing ray nearly tangent to a planar surface makes the associated
      // depth unstable. This is a conservative quality gate, not patch warping.
      const Eigen::Vector3d ray_c = -p_c.normalized();
      const Eigen::Vector3d normal_c = R_cw * depth->normal_world;
      if (std::abs(normal_c.dot(ray_c)) < 0.15) continue;
    }
    if (options_.use_lidar_covariance && depth->has_covariance) {
      const Eigen::Matrix<double, 2, 3> projection_jac = dpi_dpc;
      const Eigen::Matrix3d cov_c =
          R_cw * depth->covariance_world * R_cw.transpose();
      const Eigen::Matrix2d cov_px =
          projection_jac * cov_c * projection_jac.transpose();
      const double trace_var = std::max(0.0, cov_px.trace());
      if (std::isfinite(trace_var) && trace_var > 1e-10 &&
          trace_var < 1.0e6) {
        block.variance = std::max(options_.sigma_pix * options_.sigma_pix,
                                  options_.sigma_pix * options_.sigma_pix + trace_var);
      }
    }
    if (depth->source == "voxel_patch" &&
        options_.voxel_patch_variance_scale > 0.0) {
      block.variance *= options_.voxel_patch_variance_scale;
    }
    block.depth_source = depth->source;
    block.valid = true;
    blocks.push_back(block);
    if (stats) {
      if (depth->source == "local_map") {
        ++stats->variance_samples_local_map;
        stats->variance_sum_local_map += block.variance;
      } else if (depth->source == "sweep") {
        ++stats->variance_samples_sweep;
        stats->variance_sum_sweep += block.variance;
      } else if (depth->source == "recent_anchor") {
        ++stats->variance_samples_recent_anchor;
        stats->variance_sum_recent_anchor += block.variance;
      }
    }
  }

  if (stats) stats->blocks_before_min_constraints = static_cast<int>(blocks.size());
  // 约束太少时不参与更新，避免病态解。
  if (static_cast<int>(blocks.size()) < options_.min_constraints) {
    if (stats) stats->returned_blocks = 0;
    return {};
  }
  if (stats) {
    stats->returned_blocks = static_cast<int>(blocks.size());
    for (const auto& block : blocks) {
      if (block.depth_source == "local_map") {
        ++stats->returned_blocks_local_map;
      } else if (block.depth_source == "sweep") {
        ++stats->returned_blocks_sweep;
      } else if (block.depth_source == "recent_anchor") {
        ++stats->returned_blocks_recent_anchor;
      }
    }
  }
  return blocks;
}

void ReprojectionConstraint::accumulate(const std::vector<VisualResidualBlock>& blocks,
                                        Eigen::MatrixXd& H,
                                        Eigen::VectorXd& b,
                                        double& cost) const {
  constexpr int kDim = 6;  // 相机位姿 se3 维度
  H = Eigen::MatrixXd::Zero(kDim, kDim);
  b = Eigen::VectorXd::Zero(kDim);
  cost = 0.0;

  for (const auto& block : blocks) {
    if (!block.valid) {
      continue;
    }
    // 注意：jacobian 是 dr/dδ，法方程使用 J^T R^-1 J 与 J^T R^-1 r。
    // Huber 权重仍在像素空间计算（语义不变），噪声归一化单独按 1/variance 施加。
    const double w = block.weight / std::max(1e-9, block.variance);
    H += w * block.jacobian.transpose() * block.jacobian;
    b += w * block.jacobian.transpose() * block.residual;
    cost += block.weight * block.residual.squaredNorm();
  }
}

const ReprojectionConstraint::Options& ReprojectionConstraint::options() const { return options_; }

}  // namespace superlivo_a
