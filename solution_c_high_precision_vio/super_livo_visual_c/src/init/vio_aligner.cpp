#include "super_livo_visual_c/init/vio_aligner.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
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
  const bool bg_trace = std::getenv("VC_ALIGN_TRACE") != nullptr;
  if (bg_trace) {
    std::fprintf(stderr, "[align-fp3] bg-init=(%.17g,%.17g,%.17g) cost=%.17g pairs=%zu\n",
                 bg.x(), bg.y(), bg.z(), cost(bg), pairs.size());
  }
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
    if (bg_trace) {
      std::fprintf(stderr,
                   "[align-fp3] bg-it=%d dx=(%.17g,%.17g,%.17g) "
                   "bg=(%.17g,%.17g,%.17g) cost=%.17g\n",
                   it, dx.x(), dx.y(), dx.z(), bg.x(), bg.y(), bg.z(), cost(bg));
    }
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
  const bool use_bg_prior =
      opt_.has_bg_prior && opt_.bg_prior.allFinite() &&
      std::getenv("VC_ALIGN_BG_PRIOR") == nullptr;
  const Eigen::Vector3d bg =
      use_bg_prior ? opt_.bg_prior : estimateGyroBias(window);
  if (std::getenv("VC_ALIGN_TRACE") != nullptr && use_bg_prior) {
    std::fprintf(stderr,
                 "[align-fp3] bg-prior=(%.17g,%.17g,%.17g) source=stationary\n",
                 bg.x(), bg.y(), bg.z());
  }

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
    // Layout: [s, g_m(3), v_m_0..v_m_{m-1}].
    p.vi = 4 + 3 * static_cast<int>(k);
    p.vj = 4 + 3 * static_cast<int>(k + 1);
    p.RiT = window[k]->T_w_i.linear().transpose();
    p.pi = window[k]->T_w_i.translation();
    p.pj = window[k + 1]->T_w_i.translation();
    p.pre = pre;
    p.dt = pre->duration();
    // Experimental isolation for the normalized bootstrap kf0->kf1 baseline.
    // k is the window KF index, not the filtered pair index. This does not
    // change any observations or poses; it only removes that pair from the
    // linear alignment solve when explicitly enabled.
    const bool skip_bootstrap_pair =
        k == 0 && std::getenv("VC_ALIGN_SKIP_FIRST") != nullptr;
    if (p.dt > 0.05 && !skip_bootstrap_pair) {
      pairs.push_back(std::move(p));
    }
  }
  if (static_cast<int>(pairs.size()) < opt_.min_pairs) {
    out.fail_reason = "not enough imu pairs";
    return out;
  }

  const int m = static_cast<int>(window.size());
  // Unknowns are [s, g_m(3), v_m_0..v_m_{m-1}], where g_m and v_m are
  // metric-frame quantities. VO translations enter ONLY through the explicit
  // s*Δp_vo column. The previous layout omitted that s coefficient and then
  // inferred s=g_norm/|g_vo|; its position equation was therefore correct only
  // near s=1. Unit tests with s_true=2 exposed the inconsistency.
  // Uniform acceleration can still leave scale/velocity weakly observable;
  // the existing conditioning and velocity gates remain necessary.
  const int nx = 4 + 3 * m;
  Eigen::MatrixXd A(6 * static_cast<int>(pairs.size()), nx);
  Eigen::VectorXd b(6 * static_cast<int>(pairs.size()));
  A.setZero();
  b.setZero();
  int row = 0;
  for (const auto& p : pairs) {
    // Δp: R_iᵀ(sΔp_vo − v_iΔt − ½g_mΔt²) = Δp_pre.
    A.block<3, 1>(row, 0) = p.RiT * (p.pj - p.pi);
    A.block<3, 3>(row, 1) = -0.5 * p.dt * p.dt * p.RiT;
    A.block<3, 3>(row, p.vi) = -p.dt * p.RiT;
    b.segment<3>(row) = p.pre->dp;
    row += 3;
    // Δv: R_iᵀ(v_j − v_i − g_mΔt) = Δv_pre.
    A.block<3, 3>(row, 1) = -p.dt * p.RiT;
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
  const bool align_trace = std::getenv("VC_ALIGN_TRACE") != nullptr;
  if (align_trace) {
    const auto& sv = svd.singularValues();
    std::fprintf(stderr,
                 "[align-fp3] enter win=%zu pairs=%d nx=%d rank=%d "
                 "svmax=%.17g svmin=%.17g bg=(%.17g,%.17g,%.17g)\n",
                 window.size(), static_cast<int>(pairs.size()), nx,
                 static_cast<int>(svd.rank()),
                 sv.size() ? sv(0) : 0.0,
                 sv.size() ? sv(sv.size() - 1) : 0.0,
                 bg.x(), bg.y(), bg.z());
    for (int k = 0; k < m; ++k) {
      const Eigen::Vector3d p = window[k]->T_w_i.translation();
      std::fprintf(stderr,
                   "[align-fp3] kf=%d stamp=%.17g p=(%.17g,%.17g,%.17g)\n",
                   k, window[k]->stamp, p.x(), p.y(), p.z());
    }
    for (size_t k = 0; k < pairs.size(); ++k) {
      const auto& p = pairs[k];
      std::fprintf(stderr,
                   "[align-fp3] pair=%zu dt=%.17g dp=(%.17g,%.17g,%.17g) "
                   "dv=(%.17g,%.17g,%.17g) dvo=(%.17g,%.17g,%.17g)\n",
                   k, p.dt, p.pre->dp.x(), p.pre->dp.y(), p.pre->dp.z(),
                   p.pre->dv.x(), p.pre->dv.y(), p.pre->dv.z(),
                   (p.pj - p.pi).x(), (p.pj - p.pi).y(),
                   (p.pj - p.pi).z());
    }
  }
  const double s = x(0);
  // Despite its historical name in diagnostics, g_vo is now a metric-world
  // gravity vector; its direction and norm are directly comparable to the
  // IMU reference and to gravity_norm.
  const Eigen::Vector3d g_vo = x.segment<3>(1);
  const double gnorm_vo = g_vo.norm();
  if (align_trace) {
    std::fprintf(stderr,
                 "[align-fp3] free s=%.17g g=(%.17g,%.17g,%.17g) "
                 "|g|=%.17g xfinite=%d",
                 s, g_vo.x(), g_vo.y(), g_vo.z(), gnorm_vo,
                 static_cast<int>(x.allFinite()));
    for (int k = 0; k < m; ++k) {
      const Eigen::Vector3d v = x.segment<3>(4 + 3 * k);
      std::fprintf(stderr, " v%d=(%.17g,%.17g,%.17g)", k, v.x(), v.y(), v.z());
    }
    std::fprintf(stderr, "\n");
    // Legacy-model comparison on exactly the same pairs. Old layout is
    // [g_vo(3), v_vo...], with b_pos=dp-RiT*dvo and b_vel=dv.
    {
      const Eigen::MatrixXd Arow = A.topRows(row);
      const Eigen::VectorXd b_row = b.topRows(row);
      const Eigen::MatrixXd Ao = Arow.rightCols(nx - 1);
      const Eigen::VectorXd bo = b_row - Arow.col(0);
      Eigen::JacobiSVD<Eigen::MatrixXd> svdo(
          Ao, Eigen::ComputeThinU | Eigen::ComputeThinV);
      const Eigen::VectorXd xo = svdo.solve(bo);
      const double go_norm = xo.segment<3>(0).norm();
      const double so = go_norm > 1e-12 ? opt_.gravity_norm / go_norm : 0.0;
      const Eigen::VectorXd en = Arow * x - b_row;
      const Eigen::VectorXd eo = Ao * xo - bo;
      const double rn = en.norm() / std::max(1, static_cast<int>(en.size()));
      const double ro = eo.norm() / std::max(1, static_cast<int>(eo.size()));
      double rpn = 0.0, rvn = 0.0, rpo = 0.0, rvo = 0.0;
      for (int r = 0; r < row; r += 6) {
        if (r + 2 < en.size()) rpn += en.segment<3>(r).squaredNorm();
        if (r + 5 < en.size()) rvn += en.segment<3>(r + 3).squaredNorm();
        if (r + 2 < eo.size()) rpo += eo.segment<3>(r).squaredNorm();
        if (r + 5 < eo.size()) rvo += eo.segment<3>(r + 3).squaredNorm();
      }
      const int npair = std::max(1, static_cast<int>(pairs.size()));
      std::fprintf(stderr,
                   "[align-fp3] legacy s=%.17g |g_vo|=%.17g "
                   "g=(%.17g,%.17g,%.17g) residual_new=%.17g "
                   "residual_old=%.17g rp_new=%.17g rv_new=%.17g "
                   "rp_old=%.17g rv_old=%.17g\n",
                   so, go_norm, xo.x(), xo.y(), xo.z(), rn, ro,
                   std::sqrt(rpn / npair), std::sqrt(rvn / npair),
                   std::sqrt(rpo / npair), std::sqrt(rvo / npair));
      static constexpr double kScaleProfile[] = {
          -0.02, 0.0, 0.02, 0.05, 0.1, 0.2, 0.5, 0.94, 1.0, 2.0, 5.0};
      for (double sfixed : kScaleProfile) {
        const Eigen::VectorXd xs =
            svdo.solve(b_row - sfixed * Arow.col(0));
        const Eigen::VectorXd es = Ao * xs -
                                   (b_row - sfixed * Arow.col(0));
        std::fprintf(stderr,
                     "[align-fp3] scale-profile s=%.17g |g|=%.17g "
                     "residual=%.17g\n",
                     sfixed, xs.segment<3>(0).norm(),
                     es.norm() / std::max(1, static_cast<int>(es.size())));
      }
    }
    // Trace-only subset solves identify whether a single corrupt bootstrap
    // pair dominates the explicit scale estimate. They never affect output.
    auto subset_solve = [&](const std::vector<int>& kept, const char* tag, int idx) {
      if (kept.size() < static_cast<size_t>(opt_.min_pairs)) return;
      Eigen::MatrixXd As(6 * static_cast<int>(kept.size()), nx);
      Eigen::VectorXd bs(6 * static_cast<int>(kept.size()));
      for (size_t j = 0; j < kept.size(); ++j) {
        As.middleRows(6 * static_cast<int>(j), 6) =
            A.middleRows(6 * kept[j], 6);
        bs.segment<6>(6 * static_cast<int>(j)) = b.segment<6>(6 * kept[j]);
      }
      Eigen::JacobiSVD<Eigen::MatrixXd> svs(
          As, Eigen::ComputeThinU | Eigen::ComputeThinV);
      const Eigen::VectorXd xs = svs.solve(bs);
      const auto& ssv = svs.singularValues();
      std::fprintf(stderr,
                   "[align-fp3] subset=%s idx=%d pairs=%zu s=%.17g "
                   "|g|=%.17g cond=%.17g finite=%d\n",
                   tag, idx, kept.size(), xs(0), xs.segment<3>(1).norm(),
                   ssv.size() && ssv(ssv.size()-1) > 1e-12
                       ? ssv(0) / ssv(ssv.size()-1)
                       : std::numeric_limits<double>::infinity(),
                   static_cast<int>(xs.allFinite()));
    };
    for (int drop = 1; drop <= 3 && drop < static_cast<int>(pairs.size()); ++drop) {
      std::vector<int> kept;
      for (int k = drop; k < static_cast<int>(pairs.size()); ++k) kept.push_back(k);
      subset_solve(kept, "drop_first", drop);
    }
    for (int excluded = 0; excluded < static_cast<int>(pairs.size()); ++excluded) {
      std::vector<int> kept;
      for (int k = 0; k < static_cast<int>(pairs.size()); ++k) {
        if (k != excluded) kept.push_back(k);
      }
      subset_solve(kept, "exclude_one", excluded);
    }
  }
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
  // Check the jointly solved scale and metric velocities.
  if (!std::isfinite(s) || s < 0.02 || s > 100.0) {
    out.fail_reason = "bad scale";
    return out;
  }
  for (int k = 0; k < m; ++k) {
    const Eigen::Vector3d v_m = x.segment<3>(4 + 3 * k);
    if (!v_m.allFinite() || v_m.norm() > 50.0) {
      out.fail_reason = "bad velocity";
      return out;
    }
  }

  out.ok = true;
  out.s = s;
  out.bg = bg;
  out.R_g = rotationBetween(g_vo, Eigen::Vector3d(0.0, 0.0, -1.0));
  // x already stores metric velocities; applyAlignment only rotates them.
  out.v.resize(static_cast<size_t>(m));
  for (int k = 0; k < m; ++k) {
    out.v[static_cast<size_t>(k)] = x.segment<3>(4 + 3 * k);
  }

  // ---- 方向约束重解（Iteration15 根因修复）----
  // Optional fixed gravity-direction solve uses [s, alpha, v_m_0..]. Here
  // g_m=alpha*g_hat, and s retains the explicit Δp_vo coefficient. Validate
  // alpha against the free solve; any failure leaves the free result intact.
  if (opt_.has_g_dir_ref) {
    const Eigen::Vector3d g_hat = opt_.g_dir_ref.normalized();
    const int nxc = 2 + 3 * m;  // [s, α, v_m_0..v_m_{m-1}]
    Eigen::MatrixXd Ac(row, nxc);
    Eigen::VectorXd bc(row);
    Ac.setZero();
    bc.setZero();
    int rr = 0;
    for (const auto& p : pairs) {
      const Eigen::Vector3d giT = p.RiT * g_hat;
      const int cvi = p.vi - 2;  // v_k starts at column 2 in [s, α, v...].
      const int cvj = p.vj - 2;
      Ac.block<3, 1>(rr, 0) = p.RiT * (p.pj - p.pi);
      Ac.block<3, 1>(rr, 1) = -0.5 * p.dt * p.dt * giT;
      Ac.block<3, 3>(rr, cvi) = -p.dt * p.RiT;
      bc.segment<3>(rr) = p.pre->dp;
      rr += 3;
      Ac.block<3, 1>(rr, 1) = -p.dt * giT;
      Ac.block<3, 3>(rr, cvi) = -p.RiT;
      Ac.block<3, 3>(rr, cvj) = p.RiT;
      bc.segment<3>(rr) = p.pre->dv;
      rr += 3;
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svdc(Ac,
                                           Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd xc = svdc.solve(bc);
    const double s_c = xc(0);
    const double alpha = xc(1);
    const bool alpha_ok = xc.allFinite() && std::isfinite(alpha) &&
                          alpha > 5.0 && alpha < 20.0 &&
                          std::abs(alpha - gnorm_vo) / gnorm_vo < 0.25;
    if (alpha_ok) {
      if (std::isfinite(s_c) && s_c > 0.02 && s_c < 100.0) {
        bool v_ok = true;
        for (int k = 0; k < m; ++k) {
          const Eigen::Vector3d v_m = xc.segment<3>(2 + 3 * k);
          if (!v_m.allFinite() || v_m.norm() > 50.0) {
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
            out.v[static_cast<size_t>(k)] = xc.segment<3>(2 + 3 * k);
          }
        }
      }
    }
  }
  return out;
}

}  // namespace superlivo_c
