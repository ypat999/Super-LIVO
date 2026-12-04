#include "super_livo_visual_c/init/vio_aligner.hpp"

#include <cmath>
#include <limits>

#include <Eigen/SVD>

namespace superlivo_c {

Eigen::Vector3d VioAligner::estimateGyroBias(
    const std::deque<KfPtr>& window) const {
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  std::vector<std::pair<KfPtr, KfPtr>> pairs;
  std::vector<std::vector<ImuSample>> segs;
  for (size_t k = 0; k + 1 < window.size(); ++k) {
    std::vector<ImuSample> seg;
    if (imu_.range(window[k]->stamp, window[k + 1]->stamp, seg) && seg.size() > 3) {
      pairs.emplace_back(window[k], window[k + 1]);
      segs.push_back(std::move(seg));
    }
  }
  if (pairs.empty()) {
    return bg;
  }
  // 数值 GN：min Σ ‖Log(ΔR(bg)ᵀ R_iᵀ R_j)‖²
  auto cost = [&](const Eigen::Vector3d& b) {
    double c = 0.0;
    for (size_t k = 0; k < pairs.size(); ++k) {
      Preintegration pre(opt_.imu, b, Eigen::Vector3d::Zero());
      pre.integrate(segs[k]);
      const Eigen::Matrix3d dR_vis =
          pairs[k].first->T_w_i.linear().transpose() *
          pairs[k].second->T_w_i.linear();
      const Eigen::Vector3d e = logR(pre.dR.transpose() * dR_vis);
      c += e.squaredNorm();
    }
    return c;
  };
  const double eps = 1e-4;
  for (int it = 0; it < opt_.bg_gn_iterations; ++it) {
    const double c0 = cost(bg);
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    for (int d = 0; d < 3; ++d) {
      Eigen::Vector3d bp = bg, bm = bg;
      bp(d) += eps;
      bm(d) -= eps;
      const double cp = cost(bp);
      const double cm = cost(bm);
      const double grad = (cp - cm) / (2.0 * eps);
      g(d) = grad;
      H(d, d) += std::max(1e-9, std::abs(grad) * 1e-3);  // 数值稳定项
      // 近似曲率：用 (cp − 2c0 + cm)/eps²
      const double curv = std::max((cp - 2.0 * c0 + cm) / (eps * eps), 1e-6);
      H(d, d) = curv;
    }
    const Eigen::Vector3d dx = H.ldlt().solve(-g);
    if (!dx.allFinite()) break;
    bg += dx;
    if (dx.norm() < 1e-6) break;
  }
  return bg;
}

AlignResult VioAligner::align(const std::deque<KfPtr>& window) const {
  AlignResult out;
  if (static_cast<int>(window.size()) < opt_.min_pairs + 1) {
    out.fail_reason = "not enough keyframes";
    return out;
  }

  // ---- ① 陀螺零偏 ----
  const Eigen::Vector3d bg = estimateGyroBias(window);

  // ---- ② 线性对齐 ----
  struct Pair {
    int vi{0};  // 窗口内 v_k 的未知量起始列
    int vj{0};
    Eigen::Matrix3d RiT;
    Eigen::Vector3d pi, pj;
    std::shared_ptr<Preintegration> pre;
    double dt{0.0};
  };
  std::vector<Pair> pairs;
  for (size_t k = 0; k + 1 < window.size(); ++k) {
    std::vector<ImuSample> seg;
    if (!imu_.range(window[k]->stamp, window[k + 1]->stamp, seg) || seg.size() < 3) {
      continue;
    }
    auto pre = std::make_shared<Preintegration>(opt_.imu, bg, Eigen::Vector3d::Zero());
    pre->integrate(seg);
    Pair p;
    p.vi = 3 + 3 * static_cast<int>(k);
    p.vj = 3 + 3 * static_cast<int>(k + 1);
    p.RiT = window[k]->T_w_i.linear().transpose();
    p.pi = window[k]->T_w_i.translation();
    p.pj = window[k + 1]->T_w_i.translation();
    p.pre = pre;
    p.dt = pre->duration();
    if (p.dt > 0.05) {
      pairs.push_back(std::move(p));
    }
  }
  if (static_cast<int>(pairs.size()) < opt_.min_pairs) {
    out.fail_reason = "not enough imu pairs";
    return out;
  }

  const int m = static_cast<int>(window.size());
  // 未知量：[g_vo(3), v_0..v_{m-1}]，全部在 VO 单位/世界系下。
  // 关键：不要把尺度 s 作为未知量与速度一起解。匀速直线运动下
  //   Δp 方程 R_iᵀ(sΔp_vo − v_iΔt − ½gΔt²) = Δp_pre
  // 存在精确零空间 δs·Δp_vo = δv·Δt（s 与速度可互换），Eigen 的 min-norm
  // 解会把 s 塌到噪声量级（实测 0.032，真实约 1.4，差 40 倍），随后 IMU
  // 因子按错尺度强制位姿、光度跟踪崩解（Iteration4 ab8：深度中位 7.5cm、
  // 相邻 KF 位移≈0）。改为在 VO 单位下先解重力向量，再用重力幅度反解尺度
  //   s = g_norm / |g_vo|，
  // Δv 方程中的 g·Δt 项会解除速度-重力简并，使该解唯一。
  // 注意：弱激励窗口下 g_vo 方向近秩亏（i15 实测 cond=inf），min-norm 解的
  // 方向由数值噪声决定——诊断字段 g_vo/cond 用于事后核查方向残差。
  const int nx = 3 + 3 * m;  // [g_vo(3), v_0..v_{m-1}]
  Eigen::MatrixXd A(6 * static_cast<int>(pairs.size()), nx);
  Eigen::VectorXd b(6 * static_cast<int>(pairs.size()));
  A.setZero();
  b.setZero();
  int row = 0;
  for (const auto& p : pairs) {
    // Δp 方程：R_iᵀ (p_j − p_i − v_i Δt − ½ g_vo Δt²) = Δp_pre
    A.block<3, 3>(row, 0) = -0.5 * p.dt * p.dt * p.RiT;
    A.block<3, 3>(row, p.vi) = -p.dt * p.RiT;
    b.segment<3>(row) = p.pre->dp - p.RiT * (p.pj - p.pi);
    row += 3;
    // Δv 方程：R_iᵀ (v_j − v_i − g_vo Δt) = Δv_pre
    A.block<3, 3>(row, 0) = -p.dt * p.RiT;
    A.block<3, 3>(row, p.vi) = -p.RiT;
    A.block<3, 3>(row, p.vj) = p.RiT;
    b.segment<3>(row) = p.pre->dv;
    row += 3;
  }

  if (row < 6 * opt_.min_pairs) {
    out.fail_reason = "not enough linear pairs";
    return out;
  }

  // ---- SVD 最小二乘 ----
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A.topRows(row),
                                        Eigen::ComputeThinU | Eigen::ComputeThinV);
  const Eigen::VectorXd x = svd.solve(b.topRows(row));
  const Eigen::Vector3d g_vo = x.segment<3>(0);
  const double gnorm_vo = g_vo.norm();
  if (!g_vo.allFinite() || !std::isfinite(gnorm_vo) || gnorm_vo < 1e-3) {
    out.fail_reason = "bad gravity";
    return out;
  }
  // Iteration15 诊断导出：g_vo 与条件数（σmax/σmin）。
  out.g_vo = g_vo;
  {
    const auto& sv = svd.singularValues();
    if (sv.size() > 0) {
      const double smin = sv(sv.size() - 1);
      out.cond = smin > 1e-12 ? sv(0) / smin : std::numeric_limits<double>::infinity();
    }
  }
  // 尺度由重力幅度反解：VO 单位下重力为 g_vo，真实重力为 gravity_norm ⇒
  // 1 VO 长度单位 = gravity_norm/|g_vo| 米。
  const double s = opt_.gravity_norm / gnorm_vo;
  // 下限 0.02：VO 单位≈初始基线，真实场景基线 0.1-1m、深度 2-30m，
  // s 若塌到 0.01 量级说明窗口退化（近直线/短窗），解是数值噪声。
  if (!std::isfinite(s) || s < 0.02 || s > 100.0) {
    out.fail_reason = "bad scale";
    return out;
  }
  // 检查速度有限（v_vo 为 VO 单位；换成米制 v = s·v_vo）
  for (int k = 0; k < m; ++k) {
    const Eigen::Vector3d v_vo = x.segment<3>(3 + 3 * k);
    if (!v_vo.allFinite() || (s * v_vo).norm() > 50.0) {
      out.fail_reason = "bad velocity";
      return out;
    }
  }

  out.ok = true;
  out.s = s;
  out.bg = bg;
  out.R_g = rotationBetween(g_vo, Eigen::Vector3d(0.0, 0.0, -1.0));
  // 导出闭式解的速度（VO 世界系、米制），供 applyAlignment 初始化 KF 状态
  out.v.resize(static_cast<size_t>(m));
  for (int k = 0; k < m; ++k) {
    out.v[static_cast<size_t>(k)] = s * x.segment<3>(3 + 3 * k);
  }

  // ---- 方向约束重解（Iteration15 根因修复）----
  // 自由解的方向被起步行走的重力-加速度简并污染（实测倾斜 8.78°，参照精度
  // ~1°）。固定 g 方向为陀螺传播参照，未知量改为 [α, v_0..v_{m-1}]：
  //   Δp 方程系数：α 列 = −½Δt²·R_iᵀ·ĝ_ref；Δv 方程：α 列 = −Δt·R_iᵀ·ĝ_ref
  // 验证 α 与自由解幅值一致性（>25% 偏差=参照或数据异常，回退自由解）。
  if (opt_.has_g_dir_ref) {
    const Eigen::Vector3d g_hat = opt_.g_dir_ref.normalized();
    const int nxc = 1 + 3 * m;  // [α, v_0..v_{m-1}]
    Eigen::MatrixXd Ac(row, nxc);
    Eigen::VectorXd bc(row);
    Ac.setZero();
    bc.setZero();
    int rr = 0;
    for (const auto& p : pairs) {
      const Eigen::Vector3d giT = p.RiT * g_hat;
      const int cvi = p.vi - 2;  // v_k 在 [α, v...] 布局中的起始列
      const int cvj = p.vj - 2;
      Ac.block<3, 1>(rr, 0) = -0.5 * p.dt * p.dt * giT;
      Ac.block<3, 3>(rr, cvi) = -p.dt * p.RiT;
      bc.segment<3>(rr) = p.pre->dp - p.RiT * (p.pj - p.pi);
      rr += 3;
      Ac.block<3, 1>(rr, 0) = -p.dt * giT;
      Ac.block<3, 3>(rr, cvi) = -p.RiT;
      Ac.block<3, 3>(rr, cvj) = p.RiT;
      bc.segment<3>(rr) = p.pre->dv;
      rr += 3;
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svdc(Ac,
                                           Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd xc = svdc.solve(bc);
    const double alpha = xc(0);
    const bool alpha_ok = xc.allFinite() && std::isfinite(alpha) &&
                          alpha > 5.0 && alpha < 20.0 &&
                          std::abs(alpha - gnorm_vo) / gnorm_vo < 0.25;
    if (alpha_ok) {
      const double s_c = opt_.gravity_norm / alpha;
      if (std::isfinite(s_c) && s_c > 0.02 && s_c < 100.0) {
        bool v_ok = true;
        for (int k = 0; k < m; ++k) {
          const Eigen::Vector3d v_vo = xc.segment<3>(1 + 3 * k);
          if (!v_vo.allFinite() || (s_c * v_vo).norm() > 50.0) {
            v_ok = false;
            break;
          }
        }
        if (v_ok) {
          out.g_vo_free = g_vo;
          out.s = s_c;
          out.g_vo = alpha * g_hat;
          out.R_g = rotationBetween(out.g_vo, Eigen::Vector3d(0.0, 0.0, -1.0));
          for (int k = 0; k < m; ++k) {
            out.v[static_cast<size_t>(k)] = s_c * xc.segment<3>(1 + 3 * k);
          }
        }
      }
    }
  }
  return out;
}

}  // namespace superlivo_c
