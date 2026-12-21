// ============================================================================
// 方案 C · 新点深度初始化（1D 极线光度搜索，DSO 风格）
// ----------------------------------------------------------------------------
// 新 KF 的选点沿"新 KF→参考 KF"的极线做逆深度一维光度搜索（9 点图案 SSD），
// 抛物线亚像素细化；失败（误差过大 / 落在搜索边界）返回 false。
// ============================================================================
#pragma once

#include <functional>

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

/// Result of checking one externally supplied camera-z depth.
struct ExternalDepthCheck {
  bool valid{false};
  bool photo_ok{false};
  bool in_range{false};
  double z{0.0};
  double rho{0.0};
  double photo_err{1e18};
};

/// Pure metric gate for a queried optical-axis camera depth. `unit_ray_z` is
/// the z component of C's unit bearing at the same pixel. Since this map stores
/// p_c=bearing/rho, the correct conversion is rho=unit_ray_z/z (not generally
/// 1/z). No world-frame coordinates or extrinsics are involved.
ExternalDepthCheck checkExternalMetricDepth(double z, double variance,
                                             double unit_ray_z,
                                             const StereoDepthOptions& opt);

using ExternalDepthCallback =
    std::function<bool(double stamp, const Eigen::Vector2d& uv, double& z,
                       double& variance)>;

struct Ref0DepthResult {
  bool initialized{false};
  bool query_called{false};
  bool callback_miss{false};
  bool external_valid{false};
  bool metric_rejected{false};
  bool external_used{false};
  bool photo_rejected{false};
  bool legacy_search_called{false};
  bool fallback_success{false};
  double external_photo_err{1e18};
};

/// Ref0-only policy shared by the pipeline and ROS-free tests. Queries happen
/// in VIO with the explicit parameter enabled and a non-empty callback. The
/// opt-in VC_EXT_DEPTH_VO experiment also enables queries before alignment;
/// its default-off behavior is unchanged. Every rejected/missing external
/// sample goes through the unchanged legacy searchDepth() path. No far-reference
/// or mapping-only initialization uses it.
Ref0DepthResult initializeRef0Depth(
    const Pinhole& cam, const PyramidPtr& ref_pyr,
    const Eigen::Isometry3d& T_w_c_ref,
    const Eigen::Isometry3d& T_w_c_new, const StereoDepthOptions& opt,
    const SelectedPoint& p, double stamp, bool vio_stage,
    bool external_enabled, const ExternalDepthCallback& external_cb,
    double& rho_out, double& quality_out, double& best_err_out);

/// Score a fixed inverse-depth hypothesis with the exact projection, patch,
/// exposure normalization and acceptance threshold used by searchDepth().
/// This does not perform a search, parabolic refinement or boundary test.
/// `rho` must use searchDepth()'s existing parameterization.
bool scoreDepthHypothesis(const Pinhole& cam, const PyramidPtr& ref_pyr,
                          const Eigen::Isometry3d& T_w_c_ref,
                          const Eigen::Isometry3d& T_w_c_new,
                          const StereoDepthOptions& opt, const SelectedPoint& p,
                          double rho, double& err_out, double& quality_out);

/// 在参考帧（通常是上一 KF）中搜索新点的逆深度。
/// T_w_c_ref / T_w_c_new：两帧相机位姿（tracking 给出的当前估计）。
bool searchDepth(const Pinhole& cam, const PyramidPtr& ref_pyr,
                 const Eigen::Isometry3d& T_w_c_ref,
                 const Eigen::Isometry3d& T_w_c_new,
                 const StereoDepthOptions& opt, const SelectedPoint& p,
                 double& rho_out, double& quality_out,
                 double* best_err_out = nullptr);

}  // namespace superlivo_c
