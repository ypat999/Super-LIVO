#include "super_livo_visual_c/map/stereo_depth.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace superlivo_c {

ExternalDepthCheck checkExternalMetricDepth(double z, double variance,
                                             double unit_ray_z,
                                             const StereoDepthOptions& opt) {
  (void)variance;  // Provenance/diagnostic only; no unvalidated noise gate.
  ExternalDepthCheck out;
  out.z = z;
  if (!std::isfinite(z) || !std::isfinite(unit_ray_z) || unit_ray_z <= 0.0 ||
      !std::isfinite(opt.min_depth) || !std::isfinite(opt.max_depth) ||
      opt.min_depth <= 0.0 || opt.max_depth < opt.min_depth) {
    return out;
  }
  out.in_range = z >= opt.min_depth && z <= opt.max_depth;
  if (!out.in_range) return out;
  out.rho = unit_ray_z / z;
  out.valid = std::isfinite(out.rho) && out.rho > 0.0;
  return out;
}

namespace {

// Shared by exhaustive search and fixed external-rho validation. It performs
// exactly one existing projection, nine-patch sample and exposure-normalized
// error evaluation; acceptance/boundary decisions stay with each caller.
bool scoreHypothesis(const Pinhole& cam, const PyramidPtr& ref_pyr,
                     const Eigen::Isometry3d& T_c_ref_w,
                     const Eigen::Isometry3d& T_w_c_new,
                     const Eigen::Vector3d& ray,
                     const double cur_pat[kPatternSize], double cur_mean,
                     double rho, double& e) {
  const Eigen::Vector3d p_w = T_w_c_new * (ray / rho);
  const Eigen::Vector3d p_ref = T_c_ref_w * p_w;
  if (p_ref.z() < 0.05) return false;
  const Eigen::Vector2d uv = cam.project(p_ref);
  double ref_pat[kPatternSize];
  double ref_mean = 0.0;
  for (int j = 0; j < kPatternSize; ++j) {
    float val;
    const float px = static_cast<float>(uv.x() + kPatternOffset[j][0]);
    const float py = static_cast<float>(uv.y() + kPatternOffset[j][1]);
    if (!ref_pyr->sample(0, px, py, val, nullptr, nullptr, 0)) {
      return false;
    }
    ref_pat[j] = static_cast<double>(val);
    ref_mean += ref_pat[j];
  }
  ref_mean /= kPatternSize;

  // 去均值后的方差/协方差：Svv=参考图案对比度，Scc=当前图案对比度
  double Svv = 0.0, Svc = 0.0, Scc = 0.0;
  for (int j = 0; j < kPatternSize; ++j) {
    const double dv = ref_pat[j] - ref_mean;
    const double dc = cur_pat[j] - cur_mean;
    Svv += dv * dv;
    Svc += dv * dc;
    Scc += dc * dc;
  }
  if (Svv > 4.0) {
    // Same gain-normalization rule as the original search: g in (0.25,4),
    // otherwise bias-normalized SSE. This is not a looser acceptance path.
    double sse;
    if (Scc > 1e-9) {
      const double g = Svc / Scc;
      if (g > 0.25 && g < 4.0) {
        sse = Svv - Svc * Svc / Scc;
      } else {
        sse = Svv + Scc - 2.0 * Svc;
      }
    } else {
      sse = Svv + Scc - 2.0 * Svc;
    }
    if (sse < 0.0) sse = 0.0;
    e = sse / kPatternSize;
  } else {
    // 平坦图案无法定深度：退回 raw SSD
    double ssd = 0.0;
    for (int j = 0; j < kPatternSize; ++j) {
      const double r = ref_pat[j] - cur_pat[j];
      ssd += r * r;
    }
    e = ssd / kPatternSize;
  }
  return true;
}

}  // namespace

bool scoreDepthHypothesis(const Pinhole& cam, const PyramidPtr& ref_pyr,
                          const Eigen::Isometry3d& T_w_c_ref,
                          const Eigen::Isometry3d& T_w_c_new,
                          const StereoDepthOptions& opt, const SelectedPoint& p,
                          double rho, double& err_out, double& quality_out) {
  err_out = 1e18;
  quality_out = 0.0;
  if (!ref_pyr || !std::isfinite(rho) || rho <= 0.0) return false;

  double cur_pat[kPatternSize];
  double cur_mean = 0.0;
  for (int j = 0; j < kPatternSize; ++j) {
    cur_pat[j] = static_cast<double>(p.color[j]);
    cur_mean += cur_pat[j];
  }
  cur_mean /= kPatternSize;

  const Eigen::Isometry3d T_c_ref_w = T_w_c_ref.inverse();
  const Eigen::Vector3d ray = cam.unprojectNormalized(p.uv.x(), p.uv.y());
  double e = 1e18;
  if (!scoreHypothesis(cam, ref_pyr, T_c_ref_w, T_w_c_new, ray, cur_pat,
                       cur_mean, rho, e)) {
    return false;
  }
  err_out = e;
  if (!(e <= opt.accept_err)) return false;
  quality_out = std::max(
      0.05, std::min(1.0, 1.0 - e / std::max(opt.accept_err, 1e-12)));
  return true;
}

Ref0DepthResult initializeRef0Depth(
    const Pinhole& cam, const PyramidPtr& ref_pyr,
    const Eigen::Isometry3d& T_w_c_ref,
    const Eigen::Isometry3d& T_w_c_new, const StereoDepthOptions& opt,
    const SelectedPoint& p, double stamp, bool vio_stage,
    bool external_enabled, const ExternalDepthCallback& external_cb,
    double& rho_out, double& quality_out, double& best_err_out) {
  Ref0DepthResult result;
  const bool query_in_vo =
      !vio_stage && std::getenv("VC_EXT_DEPTH_VO") != nullptr;
  if ((vio_stage || query_in_vo) && external_enabled && external_cb) {
    result.query_called = true;
    double z = std::numeric_limits<double>::quiet_NaN();
    double variance = std::numeric_limits<double>::quiet_NaN();
    if (external_cb(stamp, p.uv, z, variance)) {
      const double unit_ray_z =
          cam.unprojectNormalized(p.uv.x(), p.uv.y()).z();
      const ExternalDepthCheck metric =
          checkExternalMetricDepth(z, variance, unit_ray_z, opt);
      if (metric.valid) {
        result.external_valid = true;
        double err = 1e18;
        double quality = 0.0;
        result.external_photo_err = err;
        if (scoreDepthHypothesis(cam, ref_pyr, T_w_c_ref, T_w_c_new, opt, p,
                                 metric.rho, err, quality)) {
          result.initialized = true;
          result.external_used = true;
          result.external_photo_err = err;
          rho_out = metric.rho;
          quality_out = quality;
          best_err_out = err;
          return result;
        }
        result.photo_rejected = true;
        result.external_photo_err = err;
      } else {
        result.metric_rejected = true;
      }
    } else {
      result.callback_miss = true;
    }
  }

  result.legacy_search_called = true;
  result.initialized =
      searchDepth(cam, ref_pyr, T_w_c_ref, T_w_c_new, opt, p, rho_out,
                  quality_out, &best_err_out);
  // Count only an actual attempted external lookup followed by legacy success;
  // the default/no-callback path remains outside this diagnostic counter.
  result.fallback_success = result.initialized && result.query_called;
  return result;
}

bool searchDepth(const Pinhole& cam, const PyramidPtr& ref_pyr,
                 const Eigen::Isometry3d& T_w_c_ref,
                 const Eigen::Isometry3d& T_w_c_new,
                 const StereoDepthOptions& opt, const SelectedPoint& p,
                 double& rho_out, double& quality_out, double* best_err_out) {
  if (!ref_pyr) return false;
  const Eigen::Isometry3d T_c_ref_w = T_w_c_ref.inverse();
  const Eigen::Vector3d ray = cam.unprojectNormalized(p.uv.x(), p.uv.y());

  // ray is unit-length and p_c=ray/rho, so optical-axis z=ray.z()/rho.
  // Convert the z-bounds to inverse radial depth per candidate.
  const double ray_z = ray.z();
  if (!(ray_z > 0.0) || !std::isfinite(ray_z)) return false;
  const double rho_min = ray_z / opt.max_depth;
  const double rho_max = ray_z / opt.min_depth;
  const double step = (rho_max - rho_min) / (opt.n_hypotheses - 1);

  // 当前帧图案（固定）。曝光/光照变化（Retail_Street 中途亮度阶跃实测）会让
  // raw SSD 的地板整体抬升到 accept_err 之上，导致最优深度假设也被拒 → 新地标
  // n_new 塌缩 → 点池失血 → 位姿漂移 → 速度发散。
  // 方案：偏置归一（增益 a 固定=1，只移除两图案的全局亮度偏置）。仅消去 raw
  // SSD 的常数地板 b²，保留对比度判别力——accept_err=14 的判别语义与 raw SSD
  // 一致（不同于全仿射 a,b 都拟合会变相放宽判别力）。
  double cur_pat[kPatternSize];
  double cur_mean = 0.0;
  for (int j = 0; j < kPatternSize; ++j) {
    cur_pat[j] = static_cast<double>(p.color[j]);
    cur_mean += cur_pat[j];
  }
  cur_mean /= kPatternSize;

  std::vector<double> errs(static_cast<size_t>(opt.n_hypotheses), 1e18);
  int best = -1;
  double best_err = 1e18;
  for (int k = 0; k < opt.n_hypotheses; ++k) {
    const double rho = rho_min + step * k;
    double e = 1e18;
    if (!scoreHypothesis(cam, ref_pyr, T_c_ref_w, T_w_c_new, ray, cur_pat,
                         cur_mean, rho, e)) {
      continue;
    }
    errs[static_cast<size_t>(k)] = e;
    if (e < best_err) {
      best_err = e;
      best = k;
    }
  }
  if (best_err_out) *best_err_out = best_err;
  if (best < 0 || best_err > opt.accept_err) return false;

  // 亚像素细化（ρ 方向抛物线）
  double rho = rho_min + step * best;
  if (best > 0 && best < opt.n_hypotheses - 1) {
    const double el = errs[static_cast<size_t>(best - 1)];
    const double ec = errs[static_cast<size_t>(best)];
    const double er = errs[static_cast<size_t>(best + 1)];
    const double denom = el - 2.0 * ec + er;
    if (denom > 1e-9) {
      const double delta = 0.5 * (el - er) / denom;
      if (std::abs(delta) < 1.0) {
        rho += delta * step;
      }
    }
  }
  // 边界保护：最优解落在搜索范围两端 5% 内 → 深度不可信
  const double t = (rho - rho_min) / (rho_max - rho_min);
  if (t < opt.boundary_guard || t > 1.0 - opt.boundary_guard) return false;
  if (rho <= rho_min || rho >= rho_max) return false;

  // 质量：最小误差相对中位误差越低越好
  std::vector<double> finite_errs;
  for (double e : errs) {
    if (e < 1e17) finite_errs.push_back(e);
  }
  double q = 0.5;
  if (finite_errs.size() > 4) {
    std::nth_element(finite_errs.begin(), finite_errs.begin() + finite_errs.size() / 2,
                     finite_errs.end());
    const double median = finite_errs[finite_errs.size() / 2];
    q = std::max(0.05, std::min(1.0, median > 1e-9 ? best_err / median : 0.5));
    q = 1.0 - q;  // 越小越好 → 转 [0,1]
  }
  rho_out = rho;
  quality_out = q;
  return true;
}

}  // namespace superlivo_c
