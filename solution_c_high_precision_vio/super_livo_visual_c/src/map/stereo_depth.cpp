#include "super_livo_visual_c/map/stereo_depth.hpp"

#include <algorithm>
#include <cmath>

namespace superlivo_c {

bool searchDepth(const Pinhole& cam, const PyramidPtr& ref_pyr,
                 const Eigen::Isometry3d& T_w_c_ref,
                 const Eigen::Isometry3d& T_w_c_new,
                 const StereoDepthOptions& opt, const SelectedPoint& p,
                 double& rho_out, double& quality_out, double* best_err_out) {
  if (!ref_pyr) return false;
  const Eigen::Isometry3d T_c_ref_w = T_w_c_ref.inverse();
  const Eigen::Vector3d ray = cam.unprojectNormalized(p.uv.x(), p.uv.y());

  const double rho_min = 1.0 / opt.max_depth;
  const double rho_max = 1.0 / opt.min_depth;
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
    const Eigen::Vector3d p_w = T_w_c_new * (ray / rho);
    const Eigen::Vector3d p_ref = T_c_ref_w * p_w;
    if (p_ref.z() < 0.05) continue;
    const Eigen::Vector2d uv = cam.project(p_ref);
    double ref_pat[kPatternSize];
    double ref_mean = 0.0;
    bool valid = true;
    for (int j = 0; j < kPatternSize; ++j) {
      float val;
      const float px = static_cast<float>(uv.x() + kPatternOffset[j][0]);
      const float py = static_cast<float>(uv.y() + kPatternOffset[j][1]);
      if (!ref_pyr->sample(0, px, py, val, nullptr, nullptr, 0)) {
        valid = false;
        break;
      }
      ref_pat[j] = static_cast<double>(val);
      ref_mean += ref_pat[j];
    }
    if (!valid) continue;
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
    double e;
    if (Svv > 4.0) {  // 参考图案有足够纹理
      // Iteration10：曝光跳变段（Retail 实测 a=0.300 b=80.0）当前图案对比度是
      // 参考的 0.3 倍，偏置归一残差 = (1−a)²·对比度² 抬升 err 到 21-216
      // （阈值 14）→ n_new 全灭 → 强制低产重建清空 3241 健康地标加 0 点 →
      // 点池空 → points=0 全帧失败 → 死推速度冻结（日志实锤）。补增益归一：
      // 最小二乘拟合 a=Svc/Scc，SSE = Svv − Svc²/Scc（ZNSSD），a 合理
      // （[0.25,4]，覆盖正常曝光范围）才采用；增益异常退回偏置归一。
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
    } else {  // 平坦图案无法定深度：退回 raw SSD
      double ssd = 0.0;
      for (int j = 0; j < kPatternSize; ++j) {
        const double r = ref_pat[j] - cur_pat[j];
        ssd += r * r;
      }
      e = ssd / kPatternSize;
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
