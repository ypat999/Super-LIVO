// ============================================================================
// 方案 C · 新点深度初始化（1D 极线光度搜索，DSO 风格）
// ----------------------------------------------------------------------------
// 新 KF 的选点沿"新 KF→参考 KF"的极线做逆深度一维光度搜索（9 点图案 SSD），
// 抛物线亚像素细化；失败（误差过大 / 落在搜索边界）返回 false。
// ============================================================================
#pragma once

#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/point_selector.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"

namespace superlivo_c {

struct StereoDepthOptions {
  int n_hypotheses{64};
  double min_depth{0.4};        // 搜索深度下界 [m]
  double max_depth{30.0};       // 上界 [m]
  double accept_err{14.0};      // 最小 SSD 均值阈（灰度²）
  double boundary_guard{0.05};  // 最优解距搜索边界比例阈
};

/// 在参考帧（通常是上一 KF）中搜索新点的逆深度。
/// T_w_c_ref / T_w_c_new：两帧相机位姿（tracking 给出的当前估计）。
bool searchDepth(const Pinhole& cam, const PyramidPtr& ref_pyr,
                 const Eigen::Isometry3d& T_w_c_ref,
                 const Eigen::Isometry3d& T_w_c_new,
                 const StereoDepthOptions& opt, const SelectedPoint& p,
                 double& rho_out, double& quality_out,
                 double* best_err_out = nullptr);

}  // namespace superlivo_c
