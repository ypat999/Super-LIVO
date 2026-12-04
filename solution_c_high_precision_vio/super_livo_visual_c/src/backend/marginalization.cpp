#include "super_livo_visual_c/backend/marginalization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <glog/logging.h>

#include "super_livo_visual_c/backend/se3_param.hpp"

namespace superlivo_c {

// ---------------------------------------------------------------------------
// PriorData
// ---------------------------------------------------------------------------
void PriorData::dropBlock(const double* ptr) {
  auto it = std::find_if(blocks.begin(), blocks.end(),
                         [ptr](const MargBlock& b) { return b.ptr == ptr; });
  if (it == blocks.end()) return;
  const size_t idx = static_cast<size_t>(it - blocks.begin());
  // x0 按“全局维”拼接（pose=7），H/b 按“切空间维”排列（pose=6），必须分别裁剪，
  // 否则地标退役时会漏裁/越界，造成堆损坏与先验维度错配。
  int start_t = 0;
  int start_g = 0;
  for (size_t k = 0; k < idx; ++k) {
    start_t += blocks[k].tangent_size;
    start_g += blocks[k].global_size;
  }
  const int n_t = blocks[idx].tangent_size;
  const int n_g = blocks[idx].global_size;

  const int total_g = static_cast<int>(x0.size());
  Eigen::VectorXd x02(total_g - n_g);
  x02 << x0.head(start_g), x0.tail(total_g - start_g - n_g);
  x0 = std::move(x02);

  const int total = static_cast<int>(H.rows());
  const int tail = total - start_t - n_t;
  Eigen::VectorXd b2(total - n_t);
  b2 << b.head(start_t), b.tail(tail);
  Eigen::MatrixXd Hnew(total - n_t, total - n_t);
  Hnew.topLeftCorner(start_t, start_t) = H.topLeftCorner(start_t, start_t);
  Hnew.topRightCorner(start_t, tail) = H.block(0, start_t + n_t, start_t, tail);
  Hnew.bottomLeftCorner(tail, start_t) = H.block(start_t + n_t, 0, tail, start_t);
  Hnew.bottomRightCorner(tail, tail) = H.bottomRightCorner(tail, tail);
  H = std::move(Hnew);
  b = std::move(b2);
  blocks.erase(it);
}

// ---------------------------------------------------------------------------
// MarginalizationPriorFactor
// ---------------------------------------------------------------------------
MarginalizationPriorFactor::MarginalizationPriorFactor(
    std::shared_ptr<const PriorData> data)
    : data_(std::move(data)) {
  int sum_t = 0, sum_g = 0;
  int n_pose = 0, n1 = 0, n3 = 0, n_other = 0;
  for (const auto& blk : data_->blocks) {
    AddParameterBlock(blk.global_size);
    sum_t += blk.tangent_size;
    sum_g += blk.global_size;
    if (blk.is_pose) ++n_pose;
    else if (blk.global_size == 1) ++n1;
    else if (blk.global_size == 3) ++n3;
    else ++n_other;
  }
  SetNumResiduals(static_cast<int>(data_->H.rows()));
  LOG(INFO) << "[marg-prior] 构造 blocks=" << data_->blocks.size()
            << " rows=" << data_->H.rows() << " sum_t=" << sum_t
            << " sum_g=" << sum_g << " x0=" << data_->x0.size()
            << " H_finite=" << data_->H.allFinite()
            << " b_finite=" << data_->b.allFinite() << " | pose=" << n_pose
            << " s1=" << n1 << " s3=" << n3 << " other=" << n_other;
}

bool MarginalizationPriorFactor::Evaluate(double const* const* params,
                                          double* residuals,
                                          double** jacobians) const {
  const int rows = static_cast<int>(data_->H.rows());

  // ---- 结构与有限性自检 ----
  // 若块切空间维之和 != 先验行数（或 x0 长度 != 全局维之和），则 e 的尾部
  // 未初始化 → 残差/雅可比是堆垃圾；若 H/b 含 nan 同样会污染整个 Solve。
  // 此处一律置零并报错，避免把 NaN 灌进 Ceres 破坏状态。
  int sum_t = 0, sum_g = 0;
  for (const auto& blk : data_->blocks) {
    sum_t += blk.tangent_size;
    sum_g += blk.global_size;
  }
  auto zeroOut = [&](const char* why) {
    LOG_EVERY_N(ERROR, 50) << "[marg-prior] 非法先验(" << why << ") blocks="
                           << data_->blocks.size() << " rows=" << rows
                           << " sum_t=" << sum_t << " sum_g=" << sum_g
                           << " x0=" << data_->x0.size();
    for (int k = 0; k < rows; ++k) residuals[k] = 0.0;
    if (jacobians != nullptr) {
      for (size_t i = 0; i < data_->blocks.size(); ++i) {
        if (jacobians[i] == nullptr) continue;
        const int n = data_->blocks[i].global_size;
        for (int k = 0; k < rows * n; ++k) jacobians[i][k] = 0.0;
      }
    }
  };
  if (sum_t != rows || sum_g != static_cast<int>(data_->x0.size()) ||
      !data_->H.allFinite() || !data_->b.allFinite() ||
      !data_->x0.allFinite()) {
    zeroOut("dim/nan");
    return true;
  }

  // ---- 切空间误差 e（沿 x0⊕δ 流形，de/dδ = I）----
  // 注意：e/H 是切空间（pose 6），x0 是全局维（pose 7），偏移量必须分开推进。
  Eigen::VectorXd e(rows);
  {
    int off_t = 0;
    int off_g = 0;
    for (size_t i = 0; i < data_->blocks.size(); ++i) {
      const auto& blk = data_->blocks[i];
      const double* x = params[i];
      if (blk.is_pose) {
        const Eigen::Quaterniond q(x[0], x[1], x[2], x[3]);
        const Eigen::Quaterniond q0(data_->x0(off_g), data_->x0(off_g + 1),
                                    data_->x0(off_g + 2), data_->x0(off_g + 3));
        const Eigen::Matrix3d R = q.toRotationMatrix();
        const Eigen::Matrix3d R0 = q0.toRotationMatrix();
        // 与 SE3Param::Minus 一致的误差：e_θ = log(R0ᵀR)，e_p = R0ᵀ(p − p0)
        e.segment<3>(off_t) = superlivo_c::logR(R0.transpose() * R);
        e.segment<3>(off_t + 3) =
            R0.transpose() * (Eigen::Map<const Eigen::Vector3d>(x + 4) -
                              Eigen::Map<const Eigen::Vector3d>(&data_->x0(off_g + 4)));
      } else {
        for (int k = 0; k < blk.global_size; ++k) {
          e(off_t + k) = x[k] - data_->x0(off_g + k);
        }
      }
      off_t += blk.tangent_size;
      off_g += blk.global_size;
    }
  }

  // ---- 白化 L（缓存）----
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!llt_ready_) {
      llt_cache_.compute(data_->H);
      llt_ready_ = true;
    }
  }
  if (llt_cache_.info() != Eigen::Success) {
    zeroOut("llt-fail");
    return true;
  }
  // 注意：从三角视图构造稠密矩阵只会写下半三角，必须显式清零上半部分
  Eigen::MatrixXd L = Eigen::MatrixXd::Zero(rows, rows);
  L.triangularView<Eigen::Lower>() = llt_cache_.matrixL();
  // L⁻¹ b：解 L y = b（L 下三角）。H = L·Lᵀ，因此 ‖Lᵀe − L⁻¹b‖²
  // = eᵀHe − 2eᵀb + const，最优 e* = H⁻¹b（与原系统解一致）。
  Eigen::VectorXd Linv_b =
      L.triangularView<Eigen::Lower>().solve(data_->b);
  Eigen::Map<Eigen::VectorXd> r_out(residuals, rows);
  // 边缘化二次型 ½δᵀHδ − δᵀb 的残差形式：r = Lᵀ·e − L⁻¹b
  r_out = L.transpose() * e - Linv_b;
  if (!r_out.allFinite()) {
    zeroOut("residual-nan");
    return true;
  }
  for (int k = 0; k < rows; ++k) {
    if (!std::isfinite(residuals[k])) {
      LOG(ERROR) << "[marg-prior] residual[" << k << "]=" << residuals[k];
      break;
    }
  }

  if (jacobians == nullptr) {
    return true;
  }

  // ---- 全局雅可比：J_global · PlusJacobian(x) = L·I（切空间），逐块推导 ----
  int col_off = 0;
  for (size_t i = 0; i < data_->blocks.size(); ++i) {
    const auto& blk = data_->blocks[i];
    if (jacobians[i] == nullptr) {
      col_off += blk.tangent_size;
      continue;
    }
    // r = Lᵀ·e − c → dr/de = Lᵀ；本块的切空间列为 Lᵀ 的对应列 = L 的对应行转置
    const Eigen::MatrixXd Ltcols =
        L.middleRows(col_off, blk.tangent_size).transpose();
    if (blk.is_pose) {
      const double* x = params[i];
      const int off = [&]() {
        int s = 0;
        for (size_t k = 0; k < i; ++k) s += data_->blocks[k].global_size;
        return s;
      }();
      const Eigen::Quaterniond q0(data_->x0(off), data_->x0(off + 1),
                                  data_->x0(off + 2), data_->x0(off + 3));
      const Eigen::Quaterniond q(x[0], x[1], x[2], x[3]);
      const Eigen::Matrix3d R0 = q0.toRotationMatrix();
      const Eigen::Matrix3d R = q.toRotationMatrix();
      const Eigen::Vector3d e0 = superlivo_c::logR(R0.transpose() * R);
      // 误差对切空间扰动的一阶映射（在当前点展开）：
      //   de_θ/dδθ = Jr⁻¹(e_θ)，de_p/dδp = R0ᵀR
      Eigen::Matrix<double, 6, 6> D = Eigen::Matrix<double, 6, 6>::Zero();
      D.block<3, 3>(0, 0) = jacobianRightInvSO3(e0);
      D.block<3, 3>(3, 3) = R0.transpose() * R;
      // J_global = Ltcols · D · P⁺（保证 J_global·PlusJacobian = Ltcols·D）
      Eigen::Matrix<double, 7, 6, Eigen::RowMajor> P;
      se3PlusJacobian(x, P.data());
      const Eigen::Matrix<double, 6, 7> Pplus =
          (P.transpose() * P).ldlt().solve(P.transpose());
      // 注意：Jerr 是 rows×7（rows = 先验残差行数），绝不能写成固定 6×7。
      // 固定尺寸会让 Release 下的 Jm = Jerr 变成越界读（断言被 NDEBUG 关掉），
      // 第 6 行之后的行拿到堆垃圾（Iteration4 观测到的 at=25,6 即 181>42），
      // 再被 Ceres 判为 "Error in evaluating the ResidualBlock" 污染整次求解。
      const Eigen::MatrixXd Jerr = (Ltcols * D).eval() * Pplus;
      Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, 7, Eigen::RowMajor>> Jm(
          jacobians[i], rows, 7);
      if (Jerr.allFinite()) {
        Jm = Jerr;
      } else {
        LOG_EVERY_N(ERROR, 100) << "[marg-prior] pose 雅可比非有限 idx=" << i
                                << " |q|=" << q.norm() << " |q0|=" << q0.norm()
                                << " |e0|=" << e0.norm()
                                << " |P|=" << P.norm()
                                << " |Pplus|=" << Pplus.norm()
                                << " |Ltcols|=" << Ltcols.norm()
                                << " |D|=" << D.norm();
        Jm.setZero();
      }
    } else {
      Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                               Eigen::RowMajor>>
          Jm(jacobians[i], rows, blk.global_size);
      Jm = Ltcols;
    }
    col_off += blk.tangent_size;
  }
  // 逐块有限性定位（Ceres 报错时直接指出是哪一类块）
  for (size_t i = 0; i < data_->blocks.size(); ++i) {
    if (jacobians[i] == nullptr) continue;
    const int n = data_->blocks[i].global_size;
    for (int k = 0; k < rows * n; ++k) {
      if (!std::isfinite(jacobians[i][k])) {
        LOG(ERROR) << "[marg-prior] jac 非有限 idx=" << i
                   << " global=" << n << " tangent=" << data_->blocks[i].tangent_size
                   << " is_pose=" << data_->blocks[i].is_pose
                   << " at=" << k / n << "," << k % n;
        break;
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Marginalizer
// ---------------------------------------------------------------------------
std::shared_ptr<PriorData> Marginalizer::marginalize(const Input& in) {
  auto out = std::make_shared<PriorData>();
  // leaving KF 可能没有任何残差触及（hosted 地标已全部退役/无共视）：
  // 其参数块未注册进 Problem，直接 Evaluate 会 CHECK-fail。剔除未注册的
  // marg 块——无信息可消元，等价于跳过该变量。
  std::vector<MargBlock> marg_blocks;
  for (const auto& b : in.marg_blocks) {
    if (in.problem->HasParameterBlock(const_cast<double*>(b.ptr))) {
      marg_blocks.push_back(b);
    }
  }
  if (marg_blocks.empty() || in.residual_ids.empty()) {
    return out;
  }

  int marg_tangent = 0;
  int keep_tangent = 0;
  for (const auto& b : marg_blocks) marg_tangent += b.tangent_size;
  for (const auto& b : in.keep_blocks) keep_tangent += b.tangent_size;
  if (marg_tangent <= 0 || keep_tangent <= 0) {
    LOG(WARNING) << "[marg-in] 维度非法 marg_t=" << marg_tangent
                 << " keep_t=" << keep_tangent
                 << " marg_blocks=" << marg_blocks.size()
                 << " keep_blocks=" << in.keep_blocks.size()
                 << " n_res_req=" << in.residual_ids.size();
    return out;
  }

  // ---- Evaluate：ordered [marg | keep] ----
  const auto t0 = std::chrono::steady_clock::now();
  ceres::Problem::EvaluateOptions opts;
  std::vector<double*> ordered_ptrs;
  for (const auto& b : marg_blocks) ordered_ptrs.push_back(const_cast<double*>(b.ptr));
  for (const auto& b : in.keep_blocks) ordered_ptrs.push_back(const_cast<double*>(b.ptr));
  opts.parameter_blocks = ordered_ptrs;
  opts.residual_blocks = in.residual_ids;
  opts.apply_loss_function = true;

  double cost = 0.0;
  std::vector<double> residuals_vec;
  ceres::CRSMatrix jacobian_crs;
  // [marg-fp] 输入状态指纹：定位首个 ULP 分歧在 marg 输入（solve 后状态）还是
  // marg 内部（J/H 拼装）。pose/v/bg/ba/affine/rho 全量累加（%.17g）。
  {
    double sm = 0.0, sk = 0.0;
    // 逐块指纹：定位首个 ULP 分歧落在哪一类参数块。
    // Iteration11：off 累加 snprintf 返回值（欲写入长度）而非实际写入长度，
    // marg 块多时（leaving KF 托管 ~116 地标 → 120 块）off 溢出 2048 缓冲 →
    // line+off 越界 + sizeof(line)-off 下溢成巨大 size_t → snprintf 砸栈 →
    // segfault（实测 nmblk=120 崩溃，后续 nkblk 读出 6.17e18 垃圾值）。
    // 改为检查剩余空间，不足则截断。
    std::string mk, kk;
    char tmp[48];
    for (const auto& b : marg_blocks) {
      double s = 0.0;
      for (int k = 0; k < b.global_size; ++k) {
        sm += b.ptr[k];
        s += b.ptr[k];
      }
      std::snprintf(tmp, sizeof(tmp), "%.17g,", s);
      mk += tmp;
      if (mk.size() > 1600) {
        mk += "...";
        break;
      }
    }
    for (const auto& b : in.keep_blocks) {
      double s = 0.0;
      for (int k = 0; k < b.global_size; ++k) {
        sk += b.ptr[k];
        s += b.ptr[k];
      }
      std::snprintf(tmp, sizeof(tmp), "%.17g,", s);
      kk += tmp;
      if (kk.size() > 1600) {
        kk += "...";
        break;
      }
    }
    LOG(INFO) << "[marg-fp] mk=" << mk << " | kk=" << kk;
    LOG(INFO) << "[marg-fp] in marg_sum=" << sm << " keep_sum=" << sk
              << " nmblk=" << marg_blocks.size()
              << " nkblk=" << in.keep_blocks.size()
              << " nres_req=" << in.residual_ids.size();
  }
  // Ceres 2.0：带 options 的 Evaluate 只提供 CRS 稀疏雅可比（列序 =
  // opts.parameter_blocks 顺序，行序 = opts.residual_blocks 顺序）。
  if (!in.problem->Evaluate(opts, &cost, &residuals_vec, nullptr, &jacobian_crs)) {
    return out;
  }
  // [marg-fp] J/残差指纹：行序或数值差异在此可见
  {
    double sr = 0.0;
    for (double v : residuals_vec) sr += v;
    double sj = 0.0;
    for (double v : jacobian_crs.values) sj += v;
    char buf2[160];
    std::snprintf(buf2, sizeof(buf2),
                  "[marg-fp] J sum=%.17g r_sum=%.17g nvals=%zu nres=%zu", sj,
                  sr, jacobian_crs.values.size(), residuals_vec.size());
    LOG(INFO) << buf2;
  }
  const int n_res = static_cast<int>(residuals_vec.size());
  if (n_res == 0) {
    return out;
  }
  // CRS（行压缩）→ 稠密
  // 列宽必须以 Ceres 实际输出的切空间维度为准：marg/keep 清单的 tangent_size
  // 之和偶尔会比 Ceres 的 num_cols 少 1（某参数块切空间登记不一致），旧实现按
  // 清单和分配 J 列宽，随后写入 col=num_cols-1 → J 越界写 → 堆损坏
  // （Iteration4 实测 malloc(): invalid size）。此处校验一致性，不一致时安全
  // 跳过本次边缘化并打印块明细，避免越界。
  const int expect_cols = marg_tangent + keep_tangent;
  const int crs_cols = static_cast<int>(jacobian_crs.num_cols);
  if (crs_cols != expect_cols) {
    LOG(ERROR) << "[marg-skip] 雅可比列数不一致 crs_cols=" << crs_cols
               << " 期望=" << expect_cols << "（marg_t=" << marg_tangent
               << " keep_t=" << keep_tangent << " mag_blocks="
               << marg_blocks.size() << " keep_blocks=" << in.keep_blocks.size()
               << "）→ 跳过本次边缘化（防越界堆损坏）";
    return out;
  }
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(n_res, expect_cols);
  const int crs_rows = static_cast<int>(jacobian_crs.rows.size()) - 1;
  CHECK_EQ(crs_rows, n_res);
  for (int r = 0; r < crs_rows; ++r) {
    for (int k = jacobian_crs.rows[r]; k < jacobian_crs.rows[r + 1]; ++k) {
      J(r, jacobian_crs.cols[k]) = jacobian_crs.values[k];
    }
  }
  int max_col = -1;
  for (int c : jacobian_crs.cols) max_col = std::max(max_col, c);
  LOG(INFO) << "[marg-eval] n_res=" << n_res << " marg_t=" << marg_tangent
            << " keep_t=" << keep_tangent << " J=" << J.rows() << "x" << J.cols()
            << " crs_cols=" << jacobian_crs.num_cols << " max_col=" << max_col
            << " crs_rows=" << crs_rows;
  Eigen::Map<Eigen::VectorXd> r(residuals_vec.data(), n_res);

  const Eigen::MatrixXd Jm = J.leftCols(marg_tangent);
  const Eigen::MatrixXd Jk = J.rightCols(keep_tangent);
  const Eigen::MatrixXd H_mm = Jm.transpose() * Jm;
  const Eigen::MatrixXd H_km = Jk.transpose() * Jm;
  const Eigen::MatrixXd H_kk = Jk.transpose() * Jk;
  const Eigen::VectorXd b_m = -Jm.transpose() * r;
  const Eigen::VectorXd b_k = -Jk.transpose() * r;
  const auto t1 = std::chrono::steady_clock::now();

  // 阻尼 + Schur
  Eigen::MatrixXd H_mm_d = H_mm;
  const double mean_diag = std::max(H_mm.diagonal().mean(), 1e-9);
  H_mm_d.diagonal().array() += 1e-6 * mean_diag + 1e-12;
  const Eigen::LDLT<Eigen::MatrixXd> llt(H_mm_d);
  if (llt.info() != Eigen::Success) {
    return out;
  }
  const Eigen::MatrixXd A = H_km * llt.solve(Eigen::MatrixXd::Identity(marg_tangent, marg_tangent));
  Eigen::MatrixXd Hp = H_kk - A * H_km.transpose();
  Eigen::VectorXd bp = b_k - A * b_m;
  const auto t2 = std::chrono::steady_clock::now();

  // 特征值抬升（防退化方向信息爆炸）
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(Hp);
  if (es.info() != Eigen::Success) {
    return out;
  }
  Eigen::VectorXd lam = es.eigenvalues();
  const double lam_min = lam(0);
  const double lam_med = lam(lam.size() / 2);
  const double lam_max = std::max(lam.maxCoeff(), 1e-9);
  const double floor_v = 1e-6 * lam_max;
  int lifted_n = 0;
  for (int k = 0; k < lam.size(); ++k) {
    if (lam(k) < floor_v) {
      lam(k) = floor_v;
      ++lifted_n;
    }
  }
  if (lifted_n > 0) {
    Hp = es.eigenvectors() * lam.asDiagonal() * es.eigenvectors().transpose();
    Hp = 0.5 * (Hp + Hp.transpose());
  }
  const auto t3 = std::chrono::steady_clock::now();
  auto ms = [](auto a, auto b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };

  if (!Hp.allFinite() || !bp.allFinite() || Hp.rows() != keep_tangent) {
    LOG(ERROR) << "[marg] 先验数值非法，本次不生成先验 rows=" << Hp.rows()
               << " keep_t=" << keep_tangent
               << " Hp_finite=" << Hp.allFinite()
               << " bp_finite=" << bp.allFinite() << " n_res=" << n_res;
    return out;  // valid=false
  }

  const double diag_mean = Hp.diagonal().mean();
  out->blocks = in.keep_blocks;
  out->H = std::move(Hp);
  out->b = std::move(bp);
  // x0 存“全局维”当前值（pose 7 维：q + p），与 H 的切空间维（pose 6）不同。
  int keep_global = 0;
  for (const auto& blk : in.keep_blocks) keep_global += blk.global_size;
  out->x0.resize(keep_global);
  int off = 0;
  for (const auto& blk : in.keep_blocks) {
    for (int k = 0; k < blk.global_size; ++k) {
      out->x0(off + k) = blk.ptr[k];
    }
    off += blk.global_size;
  }
  out->valid = true;
  LOG(INFO) << "[marg] 生成先验 blocks=" << out->blocks.size()
            << " rows=" << out->H.rows()
            << " lam_min=" << lam_min << " lam_med=" << lam_med
            << " lam_max=" << lam_max << " diag_mean=" << diag_mean
            << " lifted=" << lifted_n << " n_res=" << n_res
            << " eval_ms=" << ms(t0, t1) << " schur_ms=" << ms(t1, t2)
            << " eig_ms=" << ms(t2, t3);
  return out;
}

}  // namespace superlivo_c
