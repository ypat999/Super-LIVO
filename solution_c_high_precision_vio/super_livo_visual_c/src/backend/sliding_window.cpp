#include "super_livo_visual_c/backend/sliding_window.hpp"

#include <ceres/ceres.h>
#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <set>

#include "super_livo_visual_c/backend/affine_prior.hpp"
#include "super_livo_visual_c/backend/ceres_compat.hpp"
#include "super_livo_visual_c/backend/imu_factor.hpp"
#include "super_livo_visual_c/backend/marginalization.hpp"
#include "super_livo_visual_c/backend/photometric_factor.hpp"
#include "super_livo_visual_c/backend/se3_param.hpp"

namespace superlivo_c {

namespace {
struct KfInWindow {
  KfPtr kf;
  int index;
};

// 光度观测几何有效性预检查（与 PhotometricFactor::Evaluate 非法路径同口径：
// rho≤1e-6 或 target 系深度 z<0.05）。非法观测在 Ceres 里只会产生"残差巨大
// （1e4×inv_sigma≈1250/行）但雅可比全零"的伪残差——不提供任何几何信息，
// 却抬高 trust region λ、压制有效优化步长（Iteration15 实证：对齐后首解
// photo=1.06e8、BA 速度被压到 0.14、IMU 速度约束失效 → [10,20) 欠速）。
// 预过滤跳过并计数，由 pruneLandmarks 的既有 outlier_count>3 逻辑退役。
bool photoObsValid(const Eigen::Isometry3d& T_w_c_target,
                   const Eigen::Isometry3d& T_w_c_host,
                   const Eigen::Vector3d& bearing, double rho) {
  if (!(rho > 1e-6) || !std::isfinite(rho)) return false;
  const Eigen::Vector3d p_w = T_w_c_host * (bearing / rho);
  const Eigen::Vector3d p_cam = T_w_c_target.inverse() * p_w;
  return p_cam.allFinite() && p_cam.z() >= 0.05;
}
}  // namespace

SlidingWindowEstimator::SlidingWindowEstimator(const Pinhole& cam,
                                               const Eigen::Isometry3d& T_i_c,
                                               const EstimatorOptions& opt)
    : cam_(cam), T_i_c_(T_i_c), opt_(opt) {
  gravity_w = Eigen::Vector3d(0.0, 0.0, -opt_.gravity_norm);
}

LmPtr SlidingWindowEstimator::findLandmark(LmId id) const {
  auto it = landmarks.find(id);
  return it == landmarks.end() ? nullptr : it->second;
}

void SlidingWindowEstimator::refreshLandmarkWorldPoints() {
  for (auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    if (!lm || !(lm->rho > 1e-6) || !std::isfinite(lm->rho)) continue;
    for (const auto& kf : window) {
      if (!kf || kf->id != lm->host) continue;
      const double depth = 1.0 / lm->rho;
      const Eigen::Vector3d p_w =
          paramToIso(kf->pose_param) * (T_i_c_ * (lm->bearing * depth));
      if (p_w.allFinite()) {
        lm->last_p_w = p_w;
        lm->has_last_p_w = true;
      }
      break;
    }
  }
}

bool SlidingWindowEstimator::retireLandmark(LmId id) {
  auto it = landmarks.find(id);
  if (it == landmarks.end()) return false;
  // 退役前保留最后有效世界点，供 PCD 累积（不要求 mature）。
  if (it->second->rho > 1e-6) {
    for (const auto& kf : window) {
      if (kf && kf->id == it->second->host) {
        const double depth = 1.0 / it->second->rho;
        const Eigen::Vector3d p_w =
            paramToIso(kf->pose_param) *
            (T_i_c_ * (it->second->bearing * depth));
        if (p_w.allFinite()) {
          it->second->last_p_w = p_w;
          it->second->has_last_p_w = true;
          archived_world_points_.emplace_back(it->second->id, p_w);
        }
        break;
      }
    }
  }
  it->second->in_backend = false;
  // 保活对象：边缘化先验按参数地址身份过滤，若地址被新地标复用会误保留陈旧
  // rho（与 pruneStaleLandmarks 同一约定）。
  parked_landmarks_.push_back(it->second);
  landmarks.erase(it);
  ++stat_retired_;
  return true;
}

void SlidingWindowEstimator::addKeyframe(const KfPtr& kf) {
  isoToParam(kf->T_w_i, kf->pose_param);
  if (!window.empty()) {
    const KfPtr& prev = window.back();
    for (int k = 0; k < 3; ++k) {
      kf->v[k] = prev->v[k];
      kf->bg[k] = prev->bg[k];
      kf->ba[k] = prev->ba[k];
    }
    kf->has_velocity = prev->has_velocity;
  }
  if (window.empty()) {
    kf->pose_fixed = true;
    kf->affine_fixed = true;  // 锚定帧：规范固定
  }
  window.push_back(kf);
}

LmPtr SlidingWindowEstimator::addLandmarkFromPoint(const KfPtr& host,
                                                   const SelectedPoint& p,
                                                   double rho,
                                                   double depth_min,
                                                   double depth_max) {
  auto lm = std::make_shared<Landmark>();
  lm->id = next_lm_id++;
  lm->host = host->id;
  lm->bearing = cam_.unprojectNormalized(p.uv.x(), p.uv.y());
  lm->rho = rho;
  lm->depth_min = depth_min;
  lm->depth_max = depth_max;
  for (int k = 0; k < kPatternSize; ++k) lm->host_color[k] = p.color[k];
  Landmark::Obs obs;
  obs.kf = host->id;
  obs.uv = p.uv;
  obs.quality = 1.0;
  lm->obs.push_back(obs);
  host->hosted.push_back(lm->id);
  landmarks[lm->id] = lm;
  return lm;
}

void SlidingWindowEstimator::addObservation(const LmPtr& lm, const KfPtr& kf,
                                            const Eigen::Vector2d& uv,
                                            double quality) {
  if (!lm) return;
  for (auto& o : lm->obs) {
    if (o.kf == kf->id) {
      o.uv = uv;
      o.quality = quality;
      return;
    }
  }
  Landmark::Obs obs;
  obs.kf = kf->id;
  obs.uv = uv;
  obs.quality = quality;
  lm->obs.push_back(obs);
  if (static_cast<int>(lm->obs.size()) >= opt_.min_obs_mature) {
    lm->mature = true;
  }
}

// ---------------------------------------------------------------------------
// 预积分缓存
// ---------------------------------------------------------------------------
const Preintegration* SlidingWindowEstimator::preintFor(const KfPtr& ki,
                                                        const KfPtr& kj) {
  if (imu == nullptr) return nullptr;
  const auto key = std::make_pair(ki->id, kj->id);
  auto it = preint_cache_.find(key);
  const bool need_build = (it == preint_cache_.end());
  if (!need_build) {
    const Eigen::Vector3d bg(ki->bg);
    const Eigen::Vector3d ba(ki->ba);
    // 杠杆②（诊断）：冻结缓存预积分，跳过一阶修正/漂移重积分。这样每个 KF 段
    // 的 IMU 因子在首次积分后即锁定，切断"优化中 bg/ba 的 ULP 漂移 → 重积分
    // → dv/dp 跨 run 抖动 → IMU 残差分支"这条放大链。
    if (std::getenv("VC_LEVER_VEL") != nullptr) {
      return it->second.preint.get();
    }
    // bias 漂移超阈值 → 重积分
    const Eigen::Vector3d d = it->second.bg - bg;
    if (d.norm() > opt_.lin_bias_thresh) {
      preint_cache_.erase(it);
      return preintFor(ki, kj);
    }
    // 一阶修正（残差因子里按当前积分值使用）
    const bool too_far = const_cast<Preintegration*>(it->second.preint.get())
                             ->applyBiasUpdate(bg, ba);
    it->second.bg = bg;
    it->second.ba = ba;
    if (too_far) {
      it->second.preint->reintegrate(bg, ba);
    }
    return it->second.preint.get();
  }

  std::vector<ImuSample> seg;
  if (imu == nullptr || !imu->range(ki->stamp, kj->stamp, seg) || seg.size() < 3) {
    return nullptr;
  }
  auto pre = std::make_shared<Preintegration>(opt_.imu,
                                              Eigen::Vector3d(ki->bg),
                                              Eigen::Vector3d(ki->ba));
  pre->integrate(seg);
  PreintEntry e;
  e.preint = pre;
  e.bg = Eigen::Vector3d(ki->bg);
  e.ba = Eigen::Vector3d(ki->ba);
  preint_cache_[key] = std::move(e);
  return preint_cache_[key].preint.get();
}

// ---------------------------------------------------------------------------
// 建 Problem
// ---------------------------------------------------------------------------
void SlidingWindowEstimator::buildProblem(
    ceres::Problem& problem, bool with_prior,
    std::vector<ceres::ResidualBlockId>* residual_ids,
    std::vector<const double*>* involved_params) {
  auto se3_param = []() { return new SE3Param(); };
  const double fx = cam_.fx(), fy = cam_.fy(), cx = cam_.cx(), cy = cam_.cy();
  const bool vio = (stage == EstStage::kVio);

  // ---- 参数块 ----
  std::vector<KfPtr> kfs(window.begin(), window.end());
  for (const auto& kf : kfs) {
    // Ceres 2.0：SetParameterization 要求参数块已加入 problem（先 Add 再挂参数化）
    problem.AddParameterBlock(kf->pose_param, 7);
    compat::setParam(problem, kf->pose_param, se3_param());
    problem.AddParameterBlock(&kf->affine_a, 1);
    problem.AddParameterBlock(&kf->affine_b, 1);
    if (involved_params) {
      involved_params->push_back(kf->pose_param);
      involved_params->push_back(&kf->affine_a);
      involved_params->push_back(&kf->affine_b);
    }
    if (vio) {
      problem.AddParameterBlock(kf->v, 3);
      problem.AddParameterBlock(kf->bg, 3);
      // Iteration11：bg 物理上界（视觉全灭段 bg 无约束爆炸 → 见 EstimatorOptions::max_bg）
      for (int k = 0; k < 3; ++k) {
        problem.SetParameterLowerBound(kf->bg, k, -opt_.max_bg);
        problem.SetParameterUpperBound(kf->bg, k, opt_.max_bg);
      }
      // Iteration19 实验开关 VC_FIX_BG：冻结陀螺零偏。LIO 参考与原始陀螺
      // 对照证明本 bag 真实零偏全程稳定（等效漂移 <0.004 rad/s），而 VIO
      // 后端把 bg 从静止段 0.003 拉到 0.0187，90s 后产生 0.072 rad/s 的
      // 恒定假角速度误差（重力倾斜至 89°）。冻结后切断该污染通道。
      if (std::getenv("VC_FIX_BG") != nullptr) {
        problem.SetParameterBlockConstant(kf->bg);
      }
      problem.AddParameterBlock(kf->ba, 3);
      for (int k = 0; k < 3; ++k) {
        problem.SetParameterLowerBound(kf->ba, k, -opt_.max_ba);
        problem.SetParameterUpperBound(kf->ba, k, opt_.max_ba);
      }
      if (involved_params) {
        involved_params->push_back(kf->v);
        involved_params->push_back(kf->bg);
        involved_params->push_back(kf->ba);
      }
    }
    if (kf->pose_fixed) {
      problem.SetParameterBlockConstant(kf->pose_param);
    }
    if (kf->affine_fixed) {
      problem.SetParameterBlockConstant(&kf->affine_a);
      problem.SetParameterBlockConstant(&kf->affine_b);
    }
  }

  // ---- 光度因子 ----
  for (const auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    if (!lm->in_backend) continue;
    const KfPtr host = [&]() -> KfPtr {
      for (const auto& kf : kfs) {
        if (kf->id == lm->host) return kf;
      }
      return nullptr;
    }();
    if (!host) continue;
    const Eigen::Isometry3d T_w_c_h = paramToIso(host->pose_param) * T_i_c_;
    for (const auto& o : lm->obs) {
      if (o.kf == lm->host) continue;
      const KfPtr target = [&]() -> KfPtr {
        for (const auto& kf : kfs) {
          if (kf->id == o.kf) return kf;
        }
        return nullptr;
      }();
      if (!target) continue;
      // 预过滤：跳过当前参数下投影非法的观测（瞬态几何不一致，位姿修正后
      // 自动恢复）。不计数退役——i15v1 实证：起步段 KF 间距 3mm、深度病态
      // （p90=12m），大量观测瞬态非法，计数退役 1275 个地标 → 点池枯竭 →
      // 中段 720 帧前端失败 → 死推 50s → 路径 2 倍。
      if (!photoObsValid(paramToIso(target->pose_param) * T_i_c_, T_w_c_h,
                         lm->bearing, lm->rho)) {
        continue;
      }
      auto cost = std::make_unique<PhotometricFactor>(
          target->pyr, lm->host_color, lm->bearing, o.quality, T_i_c_,
          opt_.sigma_photo, fx, fy, cx, cy);
      auto block = problem.AddResidualBlock(
          cost.release(), new ceres::HuberLoss(opt_.huber_delta),
          target->pose_param, host->pose_param, &lm->rho, &target->affine_a,
          &target->affine_b);
      if (residual_ids) residual_ids->push_back(block);
    }
    if (involved_params) involved_params->push_back(&lm->rho);
  }

  // ---- 仿射弱先验 ----
  for (const auto& kf : kfs) {
    if (kf->affine_fixed) continue;
    auto block = problem.AddResidualBlock(new AffinePriorFactor(), nullptr,
                                          &kf->affine_a, &kf->affine_b);
    if (residual_ids) residual_ids->push_back(block);
  }

  // ---- IMU 因子 ----
  if (vio) {
    for (size_t k = 0; k + 1 < kfs.size(); ++k) {
      const Preintegration* pre = preintFor(kfs[k], kfs[k + 1]);
      if (pre == nullptr) continue;
      if (std::getenv("VC_FP") != nullptr && stat_solves_ <= 9) {
        std::fprintf(
            stderr,
            "[imu-factor] solve=%d k=%zu dv=(%.17g,%.17g,%.17g) "
            "vi=(%.17g,%.17g,%.17g) bi=(%.17g,%.17g,%.17g) "
            "vj=(%.17g,%.17g,%.17g)\n",
            stat_solves_, k, pre->dv.x(), pre->dv.y(), pre->dv.z(),
            kfs[k]->v[0], kfs[k]->v[1], kfs[k]->v[2], kfs[k]->bg[0],
            kfs[k]->bg[1], kfs[k]->bg[2], kfs[k + 1]->v[0],
            kfs[k + 1]->v[1], kfs[k + 1]->v[2]);
      }
      auto cost = std::make_unique<ImuFactor>(
          std::shared_ptr<const Preintegration>(
              pre, [](const Preintegration*) {}),  // 非拥有共享
          gravity_w, opt_.imu);
      auto block = problem.AddResidualBlock(
          cost.release(), nullptr, kfs[k]->pose_param, kfs[k]->v, kfs[k]->bg,
          kfs[k]->ba, kfs[k + 1]->pose_param, kfs[k + 1]->v, kfs[k + 1]->bg,
          kfs[k + 1]->ba);
      if (residual_ids) residual_ids->push_back(block);
    }
  }

  // ---- 先验因子 ----
  if (with_prior && prior_ && prior_->valid) {
    // 过滤已失效的块（退役地标等）。
    // 注意：dropBlock() 会 erase blocks 并重排 H/x0/b，绝不能在遍历期间调用
    // （迭代器失效 → 堆损坏，Iteration4 实测 malloc(): invalid size）。
    std::vector<const double*> to_drop;
    for (const auto& blk : prior_->blocks) {
      bool found = false;
      for (const auto& kf : kfs) {
        if (blk.ptr == kf->pose_param || blk.ptr == kf->v ||
            blk.ptr == kf->bg || blk.ptr == kf->ba ||
            blk.ptr == &kf->affine_a || blk.ptr == &kf->affine_b) {
          found = true;
          break;
        }
      }
      if (!found) {
        for (const auto& kv : landmarks) {
          if (blk.ptr == &kv.second->rho) {
            found = true;
            break;
          }
        }
      }
      if (!found) to_drop.push_back(blk.ptr);
    }
    for (const double* p : to_drop) prior_->dropBlock(p);
    if (prior_->blocks.empty() || prior_->H.rows() == 0) {
      prior_.reset();
    } else {
      std::vector<double*> prior_param_ptrs;
      for (const auto& blk : prior_->blocks) {
        prior_param_ptrs.push_back(const_cast<double*>(blk.ptr));
      }
      problem.AddResidualBlock(new MarginalizationPriorFactor(prior_), nullptr,
                               prior_param_ptrs);
      if (involved_params) {
        for (const auto& blk : prior_->blocks) {
          involved_params->push_back(blk.ptr);
        }
      }
    }
  }
}

void SlidingWindowEstimator::pruneStaleLandmarks() {
  if (std::getenv("VC_NO_PRUNE") != nullptr) return;  // A/B 对照开关
  // 判据：host 已出窗 且 窗口内没有任何观测。
  // 这类地标既不会产生光度因子（buildProblem 只处理窗口内 obs），也不可能被
  // 再次跟踪（跟踪只遍历带 latest KF 观测的地标），但其 rho 仍被边缘化先验
  // 保留为 keep 块 → keep_tangent 随运行时间线性膨胀，触发 O(n³) 特征分解，
  // 单个 KF 的处理时间被拉到秒级，进而丢帧/大位移/眼踪退化。
  std::set<KfId> win_ids;
  for (const auto& kf : window) win_ids.insert(kf->id);
  std::vector<LmId> dead;
  for (const auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    if (win_ids.count(lm->host)) continue;  // host 在窗口内：仍可被跟踪
    bool seen = false;
    for (const auto& o : lm->obs) {
      if (win_ids.count(o.kf)) {
        seen = true;
        break;
      }
    }
    if (!seen) dead.push_back(kv.first);
  }
  for (LmId id : dead) {
    auto it = landmarks.find(id);
    if (it == landmarks.end()) continue;
    parked_landmarks_.push_back(it->second);  // 保活，避免先验块地址被复用
    landmarks.erase(it);
    ++stat_stale_;
  }
}

bool SlidingWindowEstimator::optimize() {
  if (window.size() < 2) {
    return false;
  }
  pruneStaleLandmarks();
  // ---- Iteration4 诊断：地标活跃度（判定先验 rho 块是否大量陈旧可剪枝）----
  if (stat_solves_ < 12 || stat_solves_ % 10 == 0) {
    std::set<KfId> win_ids;
    for (const auto& kf : window) win_ids.insert(kf->id);
    int lm_total = 0, lm_active = 0, lm_obs2 = 0, lm_obs0 = 0, lm_host_out = 0;
    for (const auto& kv : landmarks) {
      const LmPtr& lm = kv.second;
      ++lm_total;
      if (!lm->in_backend) continue;
      ++lm_active;
      int nobs = 0;
      for (const auto& o : lm->obs) {
        if (win_ids.count(o.kf)) ++nobs;
      }
      if (nobs == 0) ++lm_obs0;
      if (nobs >= 2) ++lm_obs2;
      if (win_ids.count(lm->host) == 0) ++lm_host_out;
    }
    LOG(INFO) << "[landmark-stat] stage=" << (stage == EstStage::kVio ? "vio" : "vo")
              << " solve=" << stat_solves_ << " total=" << lm_total
              << " active=" << lm_active << " win_obs>=2=" << lm_obs2
              << " win_obs=0=" << lm_obs0 << " host_out=" << lm_host_out
              << " stale_pruned=" << stat_stale_ << " prior_blocks="
              << (prior_ && prior_->valid
                      ? static_cast<int>(prior_->blocks.size())
                      : 0)
              << " window=" << window.size();
  }
  ceres::Problem problem;
  buildProblem(problem, true);

  ceres::Solver::Options so;
  so.linear_solver_type = ceres::DENSE_SCHUR;
  so.max_num_iterations = opt_.max_iterations;
  so.num_threads = opt_.num_threads;
  so.minimizer_progress_to_stdout = opt_.verbose;
  so.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  const auto t_solve0 = std::chrono::steady_clock::now();
  ceres::Solve(so, &problem, &summary);
  stat_last_solve_ms_ = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_solve0)
                            .count();
  stat_solves_++;
  stat_last_cost_ = summary.final_cost;
  stat_last_initial_cost_ = summary.initial_cost;
  if (std::getenv("VC_FP") != nullptr && stat_solves_ <= 40) {
    // 确定性取证：全精度 initial/final cost（%.17g）。
    // icost 相同而 cost 不同 => 求解器内部差异；icost 就已不同 =>
    // 组装的 problem/初值不同（aligned 状态或预积分/地标非法读）。
    char buf[128];
    std::snprintf(buf, sizeof(buf), "icost=%.17g cost=%.17g",
                  summary.initial_cost, summary.final_cost);
    LOG(INFO) << "[fp] solve=" << stat_solves_
              << " stage=" << (stage == EstStage::kVio ? "vio" : "vo")
              << " solve_ms=" << stat_last_solve_ms_
              << " iterations=" << static_cast<int>(summary.iterations.size())
              << " " << buf;
  }

  // ---- Iteration4 诊断：IMU 残差分项（白化后）----
  // 用于判定 ICost 爆炸源于旋转/速度/位置/偏置哪一项，以及是否缺 IMU 对。
  if (stage == EstStage::kVio && (stat_solves_ <= 45 || stat_solves_ % 5 == 0)) {
    double c_rot = 0, c_vel = 0, c_pos = 0, c_bg = 0, c_ba = 0;
    double raw_rot = 0, raw_vel = 0, raw_pos = 0, raw_dp = 0;
    double vmin = 1e9, vmax = -1e9, dbgmax = 0.0;
    int np = 0, nmiss = 0;
    for (size_t k = 0; k + 1 < window.size(); ++k) {
      const Preintegration* pre = preintFor(window[k], window[k + 1]);
      if (pre == nullptr) {
        ++nmiss;
        continue;
      }
      ImuFactor f(std::shared_ptr<const Preintegration>(
                      pre, [](const Preintegration*) {}),
                  gravity_w, opt_.imu);
      double const* params[8] = {
          window[k]->pose_param, window[k]->v, window[k]->bg, window[k]->ba,
          window[k + 1]->pose_param, window[k + 1]->v, window[k + 1]->bg,
          window[k + 1]->ba};
      double r[15];
      f.Evaluate(params, r, nullptr);
      c_rot += 0.5 * Eigen::Map<const Eigen::Vector3d>(r).squaredNorm();
      c_vel += 0.5 * Eigen::Map<const Eigen::Vector3d>(r + 3).squaredNorm();
      c_pos += 0.5 * Eigen::Map<const Eigen::Vector3d>(r + 6).squaredNorm();
      c_bg += 0.5 * Eigen::Map<const Eigen::Vector3d>(r + 9).squaredNorm();
      c_ba += 0.5 * Eigen::Map<const Eigen::Vector3d>(r + 12).squaredNorm();
      // 原始（未白化）残差：区分“预积分量不一致”与“白化/协方差问题”
      const Eigen::Isometry3d Ti = paramToIso(params[0]);
      const Eigen::Isometry3d Tj = paramToIso(params[4]);
      const Eigen::Vector3d vi(params[1]);
      const Eigen::Vector3d vj(params[5]);
      const double dt = pre->duration();
      const Eigen::Vector3d rR =
          logR(pre->dR.transpose() * Ti.linear().transpose() * Tj.linear());
      const Eigen::Vector3d rv =
          Ti.linear().transpose() * (vj - vi - gravity_w * dt) - pre->dv;
      const Eigen::Vector3d rp =
          Ti.linear().transpose() *
              (Tj.translation() - Ti.translation() - vi * dt -
               0.5 * gravity_w * dt * dt) -
          pre->dp;
      raw_rot += rR.norm();
      raw_vel += rv.norm();
      raw_pos += rp.norm();
      raw_dp += pre->dp.norm();
      const double vn = Eigen::Map<const Eigen::Vector3d>(window[k]->v).norm();
      vmin = std::min(vmin, vn);
      vmax = std::max(vmax, vn);
      dbgmax = std::max(
          dbgmax, (Eigen::Map<const Eigen::Vector3d>(window[k + 1]->bg) -
                   Eigen::Map<const Eigen::Vector3d>(window[k]->bg))
                      .norm());
      ++np;
    }
    LOG(INFO) << "[imu-cost] n=" << np << " miss=" << nmiss
              << " rot=" << c_rot << " vel=" << c_vel << " pos=" << c_pos
              << " bg=" << c_bg << " ba=" << c_ba
              << " | sum=" << (c_rot + c_vel + c_pos + c_bg + c_ba)
              << " total_cost=" << summary.final_cost << " |v|=[" << vmin
              << "," << vmax << "] dgb_max=" << dbgmax
              << " | raw rot=" << raw_rot << " vel=" << raw_vel
              << " pos=" << raw_pos << " |dp|=" << raw_dp;

    // ---- 光度代价手工复算（确认“视觉 vs 先验”谁是大头）----
    {
      double photo = 0.0;
      int nres = 0;
      const double fx = cam_.fx(), fy = cam_.fy(), cx = cam_.cx(),
                   cy = cam_.cy();
      for (const auto& kv : landmarks) {
        const LmPtr& lm = kv.second;
        if (!lm->in_backend) continue;
        const KfPtr host = [&]() -> KfPtr {
          for (const auto& kf : window) {
            if (kf->id == lm->host) return kf;
          }
          return nullptr;
        }();
        if (!host) continue;
        for (const auto& o : lm->obs) {
          if (o.kf == lm->host) continue;
          const KfPtr target = [&]() -> KfPtr {
            for (const auto& kf : window) {
              if (kf->id == o.kf) return kf;
            }
            return nullptr;
          }();
          if (!target) continue;
          PhotometricFactor f(target->pyr, lm->host_color, lm->bearing,
                              o.quality, T_i_c_, opt_.sigma_photo, fx, fy, cx,
                              cy);
          double const* params[5] = {target->pose_param, host->pose_param,
                                     &lm->rho, &target->affine_a,
                                     &target->affine_b};
          double rr[kPatternSize];
          if (f.Evaluate(params, rr, nullptr)) {
            double ssum = 0.0;
            for (int t = 0; t < kPatternSize; ++t) ssum += rr[t] * rr[t];
            if (std::isfinite(ssum)) {
              photo += 0.5 * ssum;
              ++nres;
            }
          }
        }
      }
      LOG(INFO) << "[cost-split] photo=" << photo << " nres=" << nres
                << " prior=" << (prior_ && prior_->valid ? 1 : 0)
                << " nkf=" << window.size()
                << " initial_cost=" << summary.initial_cost
                << " final_cost=" << summary.final_cost
                << " term=" << static_cast<int>(summary.termination_type)
                << " steps=" << summary.num_successful_steps;
    }
  }

  // ---- 写回 ----
  for (const auto& kf : window) {
    kf->T_w_i = paramToIso(kf->pose_param);
  }
  // 先刷新世界点再退役，确保被 prune 的点带着本次优化后的坐标进归档。
  refreshLandmarkWorldPoints();
  // 退役低质量地标
  pruneLandmarks();
  return summary.IsSolutionUsable();
}

void SlidingWindowEstimator::setVioMode(const Eigen::Vector3d& gravity_w_in) {
  stage = EstStage::kVio;
  gravity_w = gravity_w_in;
  // 预积分缓存的线性化 bias 已随窗口状态更新，无需清空
}

void SlidingWindowEstimator::trimWindowForVio(int keep_n) {
  if (keep_n < 3) keep_n = 3;
  if (static_cast<int>(window.size()) <= keep_n) return;
  const size_t before = window.size();
  // 先验块引用的是即将被移出/退役的参数块，先整体丢弃
  prior_.reset();
  while (static_cast<int>(window.size()) > keep_n) {
    const KfPtr drop = window.front();
    const std::vector<LmId> hosted = drop->hosted;
    for (LmId id : hosted) {
      auto it = landmarks.find(id);
      if (it == landmarks.end()) continue;
      const LmPtr& lm = it->second;
      if (!reanchorLandmark(lm, drop)) {
        // 无可用新 host：归档最后世界点后退役并保活对象
        if (lm->rho > 1e-6 && std::isfinite(lm->rho)) {
          const double depth = 1.0 / lm->rho;
          const Eigen::Vector3d p_w =
              paramToIso(drop->pose_param) *
              (T_i_c_ * (lm->bearing * depth));
          if (p_w.allFinite()) {
            archived_world_points_.emplace_back(lm->id, p_w);
          }
        }
        lm->in_backend = false;
        parked_landmarks_.push_back(lm);
        landmarks.erase(it);
      }
    }
    drop->hosted.clear();
    window.erase(window.begin());
  }
  // 折叠后以最早的保留帧为锚（规范固定）
  window.front()->pose_fixed = true;
  window.front()->affine_fixed = true;
  LOG(INFO) << "[align] 窗口折叠 " << before << " -> " << window.size()
            << " KF（保留位姿/速度/Bias/尺度；视觉关联已换锚）";
}

void SlidingWindowEstimator::pruneLandmarks() {
  std::vector<LmId> remove;
  for (const auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    if (lm->rho <= 1e-6 || !std::isfinite(lm->rho)) {
      lm->in_backend = false;
    }
    if (lm->outlier_count > 3) {
      lm->in_backend = false;
    }
    if (!lm->in_backend) {
      remove.push_back(kv.first);
    }
  }
  for (LmId id : remove) {
    auto it = landmarks.find(id);
    if (it != landmarks.end() && it->second && it->second->has_last_p_w) {
      archived_world_points_.emplace_back(it->second->id,
                                          it->second->last_p_w);
    }
    landmarks.erase(id);
    stat_retired_++;
  }
}

// ---------------------------------------------------------------------------
// 换锚
// ---------------------------------------------------------------------------
bool SlidingWindowEstimator::reanchorLandmark(const LmPtr& lm,
                                              const KfPtr& leaving) {
  // 选窗口内最新的有效观测作为新 host
  KfPtr new_host;
  Eigen::Vector2d uv_new;
  for (auto it = lm->obs.rbegin(); it != lm->obs.rend(); ++it) {
    if (it->kf == leaving->id) continue;
    for (const auto& kf : window) {
      if (kf->id == it->kf) {
        new_host = kf;
        uv_new = it->uv;
        break;
      }
    }
    if (new_host) break;
  }
  if (!new_host || !new_host->pyr) return false;

  // 旧 host 当前估计下的世界点
  const KfPtr old_host = [&]() -> KfPtr {
    for (const auto& kf : window) {
      if (kf->id == lm->host) return kf;
    }
    return nullptr;
  }();
  if (!old_host) return false;
  const Eigen::Isometry3d T_w_c_old =
      paramToIso(old_host->pose_param) * T_i_c_;
  const Eigen::Isometry3d T_c_w_new =
      (paramToIso(new_host->pose_param) * T_i_c_).inverse();
  const Eigen::Vector3d p_w = T_w_c_old * (lm->bearing / lm->rho);
  const Eigen::Vector3d p_new = T_c_w_new * p_w;
  const Eigen::Vector3d bearing_new =
      cam_.unprojectNormalized(uv_new.x(), uv_new.y());
  // depth_min/max are optical-axis camera-z bounds, matching external LIO
  // depth and candidate tracking gates. rho itself remains inverse radial
  // distance because bearing_new is unit length.
  const double radial_depth = p_new.dot(bearing_new);
  const double depth = p_new.z();
  if (radial_depth <= 0.05 || depth <= 0.0 ||
      depth > lm->depth_max * 2.0 || depth < lm->depth_min * 0.5) {
    return false;
  }
  // 采样新 host 图案灰度
  const Eigen::Vector2d uv = cam_.project(p_new);
  float color[kPatternSize];
  for (int k = 0; k < kPatternSize; ++k) {
    float val;
    if (!new_host->pyr->sample(0, static_cast<float>(uv.x() + kPatternOffset[k][0]),
                               static_cast<float>(uv.y() + kPatternOffset[k][1]),
                               val, nullptr, nullptr, 0)) {
      return false;
    }
    color[k] = val;
  }
  // 更新地标
  lm->host = new_host->id;
  lm->bearing = bearing_new;
  lm->rho = bearing_new.z() / depth;
  for (int k = 0; k < kPatternSize; ++k) lm->host_color[k] = color[k];
  lm->obs.erase(std::remove_if(lm->obs.begin(), lm->obs.end(),
                               [&](const Landmark::Obs& o) {
                                 return o.kf == leaving->id;
                               }),
                lm->obs.end());
  // 新 host 的自观测
  Landmark::Obs self_obs;
  self_obs.kf = new_host->id;
  self_obs.uv = uv;
  self_obs.quality = 1.0;
  bool has_self = false;
  for (const auto& o : lm->obs) {
    if (o.kf == new_host->id) has_self = true;
  }
  if (!has_self) {
    lm->obs.push_back(self_obs);
  }
  new_host->hosted.push_back(lm->id);
  stat_reanchored_++;
  return true;
}

// ---------------------------------------------------------------------------
// 边缘化
// ---------------------------------------------------------------------------
bool SlidingWindowEstimator::marginalizeOne(std::string* why) {
  if (window.size() < 3) {
    if (why) *why = "window too small";
    return false;
  }
  const bool vio = (stage == EstStage::kVio);

  // ---- 选被边缘化的 KF：排除锚定帧与最新两帧，host 活跃地标最少者优先 ----
  size_t marg_idx = window.size();
  size_t best_count = SIZE_MAX;
  for (size_t k = 1; k + 2 < window.size(); ++k) {
    size_t n = 0;
    for (LmId id : window[k]->hosted) {
      auto it = landmarks.find(id);
      if (it != landmarks.end() && it->second->in_backend) ++n;
    }
    if (n < best_count) {
      best_count = n;
      marg_idx = k;
    }
  }
  if (marg_idx == window.size()) {
    if (why) *why = "no eligible kf (anchor or young frames only)";
    return false;
  }
  const KfPtr leaving = window[marg_idx];

  // ---- 换锚 / 退役 ----
  std::vector<LmId> retired;
  std::vector<LmId> hosted_copy = leaving->hosted;
  for (LmId id : hosted_copy) {
    auto it = landmarks.find(id);
    if (it == landmarks.end()) continue;
    const LmPtr& lm = it->second;
    if (!reanchorLandmark(lm, leaving)) {
      // host 即将出窗且无法换锚：用 leaving 当前（BA 后）位姿归档最后世界点。
      if (lm->rho > 1e-6 && std::isfinite(lm->rho)) {
        const double depth = 1.0 / lm->rho;
        const Eigen::Vector3d p_w =
            paramToIso(leaving->pose_param) *
            (T_i_c_ * (lm->bearing * depth));
        if (p_w.allFinite()) {
          lm->last_p_w = p_w;
          lm->has_last_p_w = true;
          archived_world_points_.emplace_back(lm->id, p_w);
        }
      }
      lm->in_backend = false;
      retired.push_back(id);
    }
  }
  leaving->hosted.clear();

  // ---- 收集触及 marg 变量的残差（重建临时 Problem）----
  ceres::Problem tmp;
  std::vector<ceres::ResidualBlockId> residual_ids;
  const double fx = cam_.fx(), fy = cam_.fy(), cx = cam_.cx(), cy = cam_.cy();
  auto addPoseParam = [&](const KfPtr& kf) {
    if (tmp.HasParameterBlock(kf->pose_param)) return;
    tmp.AddParameterBlock(kf->pose_param, 7, new SE3Param());
  };
  // 1) target == leaving 的光度残差：仅退役地标（换锚后的老参数化直接丢弃）
  for (const auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    const bool was_hosted_by_leaving =
        std::find(retired.begin(), retired.end(), lm->id) != retired.end();
    if (!was_hosted_by_leaving) continue;
    // 旧 host = leaving：用 leaving 的当前 pose 参数
    const Eigen::Isometry3d T_w_c_leaving =
        paramToIso(leaving->pose_param) * T_i_c_;
    for (const auto& o : lm->obs) {
      if (o.kf == leaving->id) continue;
      const KfPtr target = [&]() -> KfPtr {
        for (const auto& kf : window) {
          if (kf->id == o.kf) return kf;
        }
        return nullptr;
      }();
      if (!target || !target->pyr) continue;
      // 非法投影观测不进边缘化（零雅可比伪残差会污染消元矩阵，与 buildProblem 同口径）
      if (!photoObsValid(paramToIso(target->pose_param) * T_i_c_,
                         T_w_c_leaving, lm->bearing, lm->rho)) {
        continue;
      }
      addPoseParam(target);
      addPoseParam(leaving);
      if (!tmp.HasParameterBlock(&lm->rho)) tmp.AddParameterBlock(&lm->rho, 1);
      if (!tmp.HasParameterBlock(&target->affine_a)) {
        tmp.AddParameterBlock(&target->affine_a, 1);
        tmp.AddParameterBlock(&target->affine_b, 1);
      }
      auto cost = std::make_unique<PhotometricFactor>(
          target->pyr, lm->host_color, lm->bearing, o.quality, T_i_c_,
          opt_.sigma_photo, fx, fy, cx, cy);
      residual_ids.push_back(tmp.AddResidualBlock(
          cost.release(), new ceres::HuberLoss(opt_.huber_delta),
          target->pose_param, leaving->pose_param, &lm->rho, &target->affine_a,
          &target->affine_b));
    }
  }
  // 2) keep 地标（host 在窗口其余帧）在 leaving 里的观测：直接丢弃，不建残差。
  //    根因修复（Iteration4）：旧实现把 ~1000 个 keep 地标的 rho 放进 keep 块，
  //    先验变成千维稠密 → Ceres DENSE_SCHUR 与特征值抬升都是 O(n³)
  //    （实测 solve_ms=8787、eig_ms=900~1368）。地标深度由窗口内其余帧的
  //    光度残差继续约束，不需要跨窗深度先验，故 rho 一律不进先验。
  size_t dropped_keep = 0;
  for (const auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    if (!lm->in_backend) continue;  // 退役地标已在第 1 步处理
    KfPtr host;
    for (const auto& kf : window) {
      if (kf->id == lm->host) {
        host = kf;
        break;
      }
    }
    if (!host || host->id == leaving->id) continue;
    const size_t before = lm->obs.size();
    lm->obs.erase(std::remove_if(lm->obs.begin(), lm->obs.end(),
                                 [&](const Landmark::Obs& o) {
                                   return o.kf == leaving->id;
                                 }),
                  lm->obs.end());
    dropped_keep += before - lm->obs.size();
  }
  LOG(INFO) << "[marg-keep] 丢弃 keep 地标在 leaving 的观测 n=" << dropped_keep
            << "（rho 不进先验）";
  // 3) IMU 因子（leaving 与相邻帧）
  if (vio) {
    auto addImuPair = [&](const KfPtr& a, const KfPtr& b) {
      const Preintegration* pre = preintFor(a, b);
      if (pre == nullptr) return;
      auto addKfParams = [&](const KfPtr& kf) {
        addPoseParam(kf);
        if (!tmp.HasParameterBlock(kf->v)) {
          tmp.AddParameterBlock(kf->v, 3);
          tmp.AddParameterBlock(kf->bg, 3);
          tmp.AddParameterBlock(kf->ba, 3);
        }
      };
      addKfParams(a);
      addKfParams(b);
      auto cost = std::make_unique<ImuFactor>(
          std::shared_ptr<const Preintegration>(pre, [](const Preintegration*) {}),
          gravity_w, opt_.imu);
      residual_ids.push_back(tmp.AddResidualBlock(
          cost.release(), nullptr, a->pose_param, a->v, a->bg, a->ba,
          b->pose_param, b->v, b->bg, b->ba));
    };
    if (marg_idx > 0) addImuPair(window[marg_idx - 1], leaving);
    if (marg_idx + 1 < window.size()) addImuPair(leaving, window[marg_idx + 1]);
  }

  // ---- marg / keep 参数块清单 ----
  std::vector<MargBlock> marg_blocks;
  auto pushBlock = [&](std::vector<MargBlock>& v, const double* ptr, int g,
                       int t, bool pose) {
    for (const auto& b : v) {
      if (b.ptr == ptr) return;
    }
    v.push_back({ptr, g, t, pose});
  };
  pushBlock(marg_blocks, leaving->pose_param, 7, 6, true);
  pushBlock(marg_blocks, &leaving->affine_a, 1, 1, false);
  pushBlock(marg_blocks, &leaving->affine_b, 1, 1, false);
  if (vio) {
    pushBlock(marg_blocks, leaving->v, 3, 3, false);
    pushBlock(marg_blocks, leaving->bg, 3, 3, false);
    pushBlock(marg_blocks, leaving->ba, 3, 3, false);
  }
  for (LmId id : retired) {
    auto it = landmarks.find(id);
    if (it != landmarks.end()) {
      pushBlock(marg_blocks, &it->second->rho, 1, 1, false);
    }
  }

  // keep 块：临时 problem 里所有已注册参数 − marg。
  // 注意：不能用 tmp.GetParameterBlocks() 的返回顺序——Ceres 的 ProblemImpl
  // 用 unordered_map<double*,…> 存参数块，遍历序随指针地址变化（run 间不同），
  // 块排列不同 → 先验 H 行列序/累加序不同 → ULP 级混沌分叉（[marg-fp] 实证：
  // 数值集合一致而排列不同）。改为按 window 的确定顺序重建。
  std::vector<MargBlock> keep_blocks;
  auto addKeep = [&](double* p, int g, bool pose) {
    if (!tmp.HasParameterBlock(p)) return;
    for (const auto& mb : marg_blocks) {
      if (mb.ptr == p) return;
    }
    for (const auto& kb : keep_blocks) {
      if (kb.ptr == p) return;
    }
    keep_blocks.push_back({p, g, pose ? 6 : g, pose});
  };
  for (const auto& kf : window) {
    if (kf == leaving) continue;
    addKeep(kf->pose_param, 7, true);
    addKeep(&kf->affine_a, 1, false);
    addKeep(&kf->affine_b, 1, false);
    if (vio) {
      addKeep(kf->v, 3, false);
      addKeep(kf->bg, 3, false);
      addKeep(kf->ba, 3, false);
    }
  }
  // 旧先验里的地标 rho 块一律移除（先验只保留 KF 状态）；退役/地址失效的
  // 陈旧块也一并移除。否则 keep 维度会随地图增长无限膨胀（根因之一）。
  if (prior_ && prior_->valid) {
    auto is_window_kf_state = [&](const double* p) {
      for (const auto& kf : window) {
        if (p == kf->pose_param || p == kf->v || p == kf->bg ||
            p == kf->ba || p == &kf->affine_a || p == &kf->affine_b) {
          return true;
        }
      }
      return false;
    };
    std::vector<const double*> drop_prior;
    for (const auto& blk : prior_->blocks) {
      if (!is_window_kf_state(blk.ptr)) drop_prior.push_back(blk.ptr);
    }
    for (const double* p : drop_prior) prior_->dropBlock(p);
  }
  // 先验因子的 keep 块也需补进 keep 清单（可能不在 tmp 参数里）
  if (prior_ && prior_->valid) {
    for (const auto& blk : prior_->blocks) {
      bool present = false;
      for (const auto& kb : keep_blocks) {
        if (kb.ptr == blk.ptr) present = true;
      }
      bool is_marg = false;
      for (const auto& mb : marg_blocks) {
        if (mb.ptr == blk.ptr) is_marg = true;
      }
      if (!present && !is_marg) {
        // 先验因子需要加入临时 problem
        if (!tmp.HasParameterBlock(const_cast<double*>(blk.ptr))) {
          tmp.AddParameterBlock(const_cast<double*>(blk.ptr), blk.global_size);
          if (blk.is_pose) {
            tmp.SetParameterization(const_cast<double*>(blk.ptr), new SE3Param());
          }
        }
        keep_blocks.push_back(blk);
      }
    }
    // 重新收集 tmp 参数（加入了先验块）
    // 加入先验残差
    std::vector<double*> prior_param_ptrs;
    for (const auto& blk : prior_->blocks) {
      prior_param_ptrs.push_back(const_cast<double*>(blk.ptr));
    }
    residual_ids.push_back(tmp.AddResidualBlock(
        new MarginalizationPriorFactor(prior_), nullptr, prior_param_ptrs));
  }

  // ---- 执行边缘化 ----
  Marginalizer::Input in;
  in.problem = &tmp;
  in.residual_ids = residual_ids;
  in.marg_blocks = marg_blocks;
  in.keep_blocks = keep_blocks;
  auto new_prior = Marginalizer::marginalize(in);

  // ---- 应用结果 ----
  if (new_prior->valid) {
    prior_ = new_prior;
  } else {
    prior_.reset();
    stat_retired_ += 0;
  }
  // 从窗口移除 leaving；退役地标删除
  window.erase(window.begin() + static_cast<long>(marg_idx));
  for (LmId id : retired) {
    landmarks.erase(id);
  }
  stat_marg_++;
  return new_prior->valid;
}

std::string SlidingWindowEstimator::statsString() const {
  char buf[256];
  snprintf(buf, sizeof(buf),
           "solves=%ld marg=%ld retired=%ld stale=%ld reanchored=%ld cost=%.1f "
           "icost=%.1f solve_ms=%.0f",
           stat_solves_, stat_marg_, stat_retired_, stat_stale_,
           stat_reanchored_, stat_last_cost_, stat_last_initial_cost_,
           stat_last_solve_ms_);
  return std::string(buf);
}

int SlidingWindowEstimator::exportLandmarksPcd(
    const std::string& path, const Eigen::Isometry3d& T_i_c, double depth_min,
    double depth_max) const {
  // 先收集世界系点：成熟 + 深度在界内 + host 仍在窗口（出窗 host 位姿已不可用，
  // 未换锚的地标由 reanchorLandmark 保证大多换到窗内 KF）
  std::vector<Eigen::Vector3f> pts;
  for (const auto& kv : landmarks) {
    const LmPtr& lm = kv.second;
    if (!lm || !lm->in_backend || !lm->mature || lm->rho <= 0.0) continue;
    const double depth = 1.0 / lm->rho;
    if (depth < depth_min || depth > depth_max) continue;
    const KfPtr host = [&]() -> KfPtr {
      for (const auto& kf : window) {
        if (kf->id == lm->host) return kf;
      }
      return nullptr;
    }();
    if (!host) continue;
    const Eigen::Vector3d p_c = lm->bearing * depth;
    pts.emplace_back((host->T_w_i * (T_i_c * p_c)).cast<float>());
  }

  std::ofstream ofs(path, std::ios::trunc);
  if (!ofs.is_open()) return -1;
  ofs << "# .PCD v0.7 - Point Cloud Data file format\n"
      << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
      << "WIDTH " << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << pts.size() << "\nDATA ascii\n";
  for (const auto& p : pts) {
    ofs << p.x() << " " << p.y() << " " << p.z() << "\n";
  }
  return static_cast<int>(pts.size());
}

}  // namespace superlivo_c
