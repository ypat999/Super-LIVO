#include "super_livo_visual_c/frontend/direct_tracker.hpp"

#include <Eigen/Dense>
#include <algorithm>

#include "super_livo_visual_c/geometry/projection.hpp"
#include "super_livo_visual_c/geometry/se3.hpp"

namespace superlivo_c {

namespace {

struct TrackObs {
  Eigen::Isometry3d T_c_w;      // host 相机位姿的逆（camera→world 的逆）
  Eigen::Vector3d p_h;          // host 系点（bearing/ρ）
  Eigen::Vector3d p_w;          // world 系点
  float color[kPatternSize]{};
  Eigen::Vector2d uv_ref{Eigen::Vector2d::Zero()};   // latest KF 观测像素（流统计用）
  Eigen::Vector2d uv_host{Eigen::Vector2d::Zero()};  // host 帧像素（图案采样用，
                                                     // = project(p_h)；host≠latest
                                                     // 时二者不同，绝不能用 uv_ref）
  const Pyramid* host_pyr{nullptr};  // host 金字塔（按层采样图案色）
  bool outlier{false};
  int in_idx{-1};  // 回原始 points[] 的下标（失败原因/输出映射用）
};

/// 单次 GN 迭代的残差与雅可比累加（8 维：[δθ(3), δp(3), a, b]）。
struct GaussSystem {
  Eigen::Matrix<double, 8, 8> H{Eigen::Matrix<double, 8, 8>::Zero()};
  Eigen::Matrix<double, 8, 1> g{Eigen::Matrix<double, 8, 1>::Zero()};
  double err_sum{0.0};
  int obs_count{0};

  void solve(Eigen::Matrix<double, 8, 1>& dx, double lambda) const {
    Eigen::Matrix<double, 8, 8> Hd = H;
    Hd.diagonal().array() += lambda;
    dx = Hd.ldlt().solve(-g);
  }
};

}  // namespace

TrackResult DirectTracker::track(const std::vector<TrackPoint>& points,
                                 const PyramidPtr& cur_pyr,
                                 const Eigen::Isometry3d& T_w_c_init,
                                 double a_init, double b_init,
                                 double lambda_rot) const {
  TrackResult result;
  result.T_w_c = T_w_c_init;
  result.a = a_init;
  result.b = b_init;
  result.dbg_behind = 0;
  result.dbg_oob = 0;
  result.dbg_photo = 0;
  result.dbg_used0 = 0;
  if (points.empty() || !cur_pyr) {
    return result;
  }
  // 旋转 IMU 先验基准：初值旋转（= 陀螺预积分预测）。先验残差
  // r_rot = log(R_prior^T · R_cur)，随体扰动更新 T ← T·Exp(δξ) 有
  // ∂r_rot/∂δθ ≈ I，故 GN 贡献为 H 旋转块 += λ·I、g += λ·r_rot。
  const Eigen::Matrix3d R_prior = T_w_c_init.linear();

  const int kCount = static_cast<int>(TrackFailReason::kCount);
  // 注意：resize 会对 Eigen::Vector2d 走用户默认构造（系数不清零），非内点
  // 的 uv 是未初始化垃圾 → 诊断指纹被污染。改 assign 零填充。
  result.uvs.assign(points.size(), Eigen::Vector2d::Zero());
  result.inlier.assign(points.size(), false);
  result.fail_reason.assign(points.size(),
                            static_cast<std::uint8_t>(TrackFailReason::kNone));

  // 记录某点的首个失败原因（内点初值为 kNone，只覆盖一次）
  auto set_reason = [&result](int idx, TrackFailReason r) {
    if (idx >= 0 && idx < static_cast<int>(result.fail_reason.size()) &&
        result.fail_reason[idx] == static_cast<std::uint8_t>(TrackFailReason::kNone)) {
      result.fail_reason[idx] = static_cast<std::uint8_t>(r);
    }
  };
  // 收尾：未成为内点且无原因的点归为 kSkipped；统计逐原因直方图与帧级主导原因
  auto finalize = [&result, kCount]() {
    for (size_t i = 0; i < result.fail_reason.size(); ++i) {
      if (!result.inlier[i] &&
          result.fail_reason[i] == static_cast<std::uint8_t>(TrackFailReason::kNone)) {
        result.fail_reason[i] = static_cast<std::uint8_t>(TrackFailReason::kSkipped);
      }
    }
    for (int r = 0; r < kCount; ++r) result.reason_count[r] = 0;
    for (size_t i = 0; i < result.fail_reason.size(); ++i) {
      ++result.reason_count[result.fail_reason[i]];
    }
    if (result.ok) {
      result.frame_reason = TrackFailReason::kNone;
      return;
    }
    int best = -1, bestc = 0;
    for (int r = 1; r < kCount; ++r) {
      if (r == static_cast<int>(TrackFailReason::kInsufficient)) continue;
      if (result.reason_count[r] > bestc) {
        bestc = result.reason_count[r];
        best = r;
      }
    }
    result.frame_reason =
        best >= 0 ? static_cast<TrackFailReason>(best) : TrackFailReason::kInsufficient;
  };

  // ---- 构造观测（当前状态下的 3D 点）----
  std::vector<TrackObs> obs;
  obs.reserve(points.size());
  for (size_t pi = 0; pi < points.size(); ++pi) {
    const auto& p = points[pi];
    if (p.rho <= 1e-6) {
      set_reason(static_cast<int>(pi), TrackFailReason::kNoCandidate);
      continue;
    }
    TrackObs o;
    o.in_idx = static_cast<int>(pi);
    o.T_c_w = p.T_w_c.inverse();
    o.p_h = p.bearing / p.rho;
    o.p_w = p.T_w_c * o.p_h;
    o.uv_host = cam_.project(o.p_h);
    std::copy(std::begin(p.color), std::end(p.color), std::begin(o.color));
    o.uv_ref = p.uv_ref;
    o.host_pyr = p.host_pyr;
    obs.push_back(std::move(o));
  }
  if (obs.empty()) {
    finalize();
    return result;
  }
  // 抽样截断（保序）：未进入 obs 的点保持 kNone → finalize 归为 kSkipped
  const size_t n_obs = obs.size();
  if (n_obs > static_cast<size_t>(opt_.max_track_points)) {
    const double stride = static_cast<double>(n_obs) / opt_.max_track_points;
    std::vector<TrackObs> sub;
    sub.reserve(opt_.max_track_points);
    for (double i = 0.0; i < static_cast<double>(n_obs); i += stride) {
      sub.push_back(obs[static_cast<size_t>(i)]);
    }
    obs = std::move(sub);
  }

  Eigen::Isometry3d T_w_c = T_w_c_init;
  // 仿射增益/偏置绝对有界：GN 中 a,b 仅受步长限幅，跨帧可漂到 a≈0（预测≈常数
  // b 的退化拟合），使跟踪结果失去意义并污染位姿→发散。此处对初值 + 每步更新
  // 做绝对 clamp，拒绝退化常数解；真实曝光差超出范围时宁可按高残差干净失败。
  auto clamp_ab = [](double& av, double& bv) {
    av = std::max(0.3, std::min(3.0, av));
    bv = std::max(-80.0, std::min(80.0, bv));
  };
  double a = a_init;
  double b = b_init;
  clamp_ab(a, b);
  const int levels = cur_pyr->levels;
  double lambda = 1e-4;

  // ---- 仿射曝光初值：粗层投影 + 两轮 LS（自动曝光相机 a≠1 场景）----
  // 在 GN 迭代前吸收全局亮度漂移，避免粗层光度预剔除把大差点全杀光
  {
    const int lv = levels - 1;
    const double sc = std::pow(0.5, lv);
    const Eigen::Isometry3d T_c_w0 = T_w_c.inverse();
    double a_fit = 1.0, b_fit = 0.0;
    for (int round = 0; round < 2; ++round) {
      double sxx = 0, sxy = 0, sx = 0, sy = 0;
      int n = 0;
      for (const auto& o : obs) {
        if (o.outlier) continue;
        const Eigen::Vector3d p_cam = T_c_w0 * o.p_w;
        if (p_cam.z() < 0.05) continue;
        const Eigen::Vector2d uv = cam_.project(p_cam);
        float val;
        if (!cur_pyr->sample(lv, static_cast<float>(uv.x() * sc),
                             static_cast<float>(uv.y() * sc), val, nullptr,
                             nullptr, 0)) {
          continue;
        }
        double cm = 0.0;
        if (o.host_pyr) {
          // host 侧同层采样：两侧同等模糊，粗层光度拟合口径一致
          bool ok_c = true;
          for (int k = 0; k < kPatternSize; ++k) {
            float hv;
            if (!o.host_pyr->sample(
                    lv, static_cast<float>((o.uv_host.x() + kPatternOffset[k][0]) * sc),
                    static_cast<float>((o.uv_host.y() + kPatternOffset[k][1]) * sc), hv,
                    nullptr, nullptr, 0)) {
              ok_c = false;
              break;
            }
            cm += hv;
          }
          if (!ok_c) continue;
          cm /= kPatternSize;
        } else {
          for (int k = 0; k < kPatternSize; ++k) cm += o.color[k];
          cm /= kPatternSize;
        }
        const double pred = a_fit * cm + b_fit;
        if (std::abs(val - pred) > 40.0) continue;  // 本轮不拟合离群点
        sxx += cm * cm;
        sxy += cm * val;
        sx += cm;
        sy += val;
        ++n;
      }
      if (n < 10) break;
      const double det = n * sxx - sx * sx;
      if (std::abs(det) < 1e-3) break;
      double anew = (n * sxy - sx * sy) / det;
      double bnew = (sy - anew * sx) / n;
      anew = std::max(0.5, std::min(2.0, anew));
      bnew = std::max(-60.0, std::min(60.0, bnew));
      a_fit = anew;
      b_fit = bnew;
    }
    if (std::getenv("TRACK_DEBUG")) {
      // 诊断：光度关系实际形态（cm=锚定色均值，val=当前帧采样均值）
      double cm_med = 0, val_med = 0;
      int nd = 0;
      const double sc_d = std::pow(0.5, lv);
      for (const auto& o : obs) {
        double cm = 0.0;
        bool ok_c = true;
        for (int k = 0; k < kPatternSize; ++k) {
          float hv = o.color[k];
          if (o.host_pyr &&
              !o.host_pyr->sample(
                  lv, static_cast<float>((o.uv_host.x() + kPatternOffset[k][0]) * sc_d),
                  static_cast<float>((o.uv_host.y() + kPatternOffset[k][1]) * sc_d), hv,
                  nullptr, nullptr, 0)) {
            ok_c = false;
            break;
          }
          cm += hv;
        }
        if (!ok_c) continue;
        cm /= kPatternSize;
        const Eigen::Vector3d p_cam = T_c_w0 * o.p_w;
        if (p_cam.z() < 0.05) continue;
        const Eigen::Vector2d uv = cam_.project(p_cam);
        float val;
        if (!cur_pyr->sample(lv, static_cast<float>(uv.x() * sc_d),
                             static_cast<float>(uv.y() * sc_d), val, nullptr,
                             nullptr, 0)) {
          continue;
        }
        cm_med += cm;
        val_med += val;
        ++nd;
      }
      if (nd > 0) {
        fprintf(stderr, "[aff] a=%.3f b=%.1f cm_med=%.1f val_med=%.1f n=%d\n",
                a_fit, b_fit, cm_med / nd, val_med / nd, nd);
      }
    }
    a = a_fit;
    b = b_fit;
  }

  bool stop_descend = false;
  for (int lvl = levels - 1; lvl >= 0 && !stop_descend; --lvl) {
    const double scale = std::pow(0.5, lvl);
    for (int it = 0; it < opt_.iterations_per_level; ++it) {
      GaussSystem sys;
      const Eigen::Isometry3d T_c_w = T_w_c.inverse();
      int used = 0;
      for (auto& o : obs) {
        if (o.outlier) continue;
        const Eigen::Vector3d p_cam = T_c_w * o.p_w;
        if (p_cam.z() < 0.05) {
          o.outlier = true;
          ++result.dbg_behind;
          set_reason(o.in_idx, TrackFailReason::kBehind);
          continue;
        }
        const Eigen::Vector2d uv0 = cam_.project(p_cam);
        if (it == 0 && lvl == levels - 1) {
          // uv0 是全分辨率坐标，边界判定必须用 level-0 尺寸；用粗层尺寸
          // （cols/4）会把大量正常点误判为出界，污染失败分类统计。
          const cv::Mat& img0 = cur_pyr->gray[0];
          if (!std::isfinite(uv0.x()) || !std::isfinite(uv0.y())) {
            ++result.dbg_uv_nan;
          } else {
            if (uv0.x() < 0 || uv0.y() < 0 || uv0.x() >= img0.cols ||
                uv0.y() >= img0.rows) {
              ++result.dbg_uv_out;
            }
            if (result.dbg_z_min == 0.f || p_cam.z() < result.dbg_z_min)
              result.dbg_z_min = static_cast<float>(p_cam.z());
            if (p_cam.z() > result.dbg_z_max) result.dbg_z_max = static_cast<float>(p_cam.z());
            if (result.dbg_uv_x_min == 0.f || uv0.x() < result.dbg_uv_x_min)
              result.dbg_uv_x_min = static_cast<float>(uv0.x());
            if (uv0.x() > result.dbg_uv_x_max) result.dbg_uv_x_max = static_cast<float>(uv0.x());
            if (result.dbg_uv_y_min == 0.f || uv0.y() < result.dbg_uv_y_min)
              result.dbg_uv_y_min = static_cast<float>(uv0.y());
            if (uv0.y() > result.dbg_uv_y_max) result.dbg_uv_y_max = static_cast<float>(uv0.y());
          }
        }
        // 9 点图案残差
        double ssd = 0.0;
        float vals[kPatternSize];
        float hvals[kPatternSize];  // host 图案色（按层采样，两侧同等模糊）
        float gxs[kPatternSize];
        float gys[kPatternSize];
        Eigen::Vector2d uvs[kPatternSize];
        bool valid = true;
        for (int k = 0; k < kPatternSize; ++k) {
          // uv0 是全分辨率坐标；采样第 lvl 层必须整体按 scale 缩放
          const float px = static_cast<float>((uv0.x() + kPatternOffset[k][0]) * scale);
          const float py = static_cast<float>((uv0.y() + kPatternOffset[k][1]) * scale);
          hvals[k] = o.color[k];
          if (o.host_pyr) {
            const float hx =
                static_cast<float>((o.uv_host.x() + kPatternOffset[k][0]) * scale);
            const float hy =
                static_cast<float>((o.uv_host.y() + kPatternOffset[k][1]) * scale);
            if (!o.host_pyr->sample(lvl, hx, hy, hvals[k], nullptr, nullptr, 0)) {
              valid = false;
              ++result.dbg_oob;
              set_reason(o.in_idx, TrackFailReason::kHostPatch);
              break;
            }
          }
          if (!cur_pyr->sample(lvl, px, py, vals[k], &gxs[k], &gys[k], 0)) {
            valid = false;
            ++result.dbg_oob;
            set_reason(o.in_idx, TrackFailReason::kProjection);
            break;
          }
          uvs[k] << px, py;
          const float pred = static_cast<float>(a * hvals[k] + b);
          const float r = vals[k] - pred;
          ssd += static_cast<double>(r) * r;
        }
        if (!valid) {
          o.outlier = true;
          continue;
        }
        if (it == 0 && lvl == levels - 1 && ssd > opt_.outlier_photo_ssd * 9.0 * 16.0) {
          o.outlier = true;  // 最粗层就完全对不上的点提前剔除
          ++result.dbg_photo;
          set_reason(o.in_idx, TrackFailReason::kPhotometric);
          continue;
        }
        if (it == 0 && lvl == levels - 1) ++result.dbg_used0;

        // 雅可比：∂r/∂p_cam（通过 ∂uv/∂p_cam 与图像梯度链）
        Eigen::Matrix<double, 2, 3> jac_proj;
        projectionJacobian(p_cam, cam_.fx() * scale, cam_.fy() * scale, jac_proj);
        Eigen::Matrix<double, 3, 6> jac_pose;
        Eigen::Vector3d p_cam_j;
        targetPointJacobian(T_w_c.linear(), T_w_c.translation(), o.p_w,
                            p_cam_j, &jac_pose);
        for (int k = 0; k < kPatternSize; ++k) {
          const float r = vals[k] - static_cast<float>(a * hvals[k] + b);
          const double w = 1.0 / opt_.sigma_photo;
          Eigen::RowVector2d grad(gxs[k], gys[k]);
          Eigen::Matrix<double, 1, 6> jr = w * grad * jac_proj * jac_pose;
          sys.H.block<6, 6>(0, 0).noalias() += jr.transpose() * jr;
          const double da = -w * o.color[k];
          const double db = -w;
          sys.H.block<6, 2>(0, 6).noalias() += jr.transpose() * Eigen::Vector2d(da, db).transpose();
          sys.H.block<2, 6>(6, 0).noalias() += Eigen::Vector2d(da, db) * jr;
          sys.H(6, 6) += da * da;
          sys.H(6, 7) += da * db;
          sys.H(7, 6) += db * da;
          sys.H(7, 7) += db * db;
          Eigen::Matrix<double, 8, 1> gr;
          // 残差同样按 1/σ 白化：雅可比是 w·∂r/∂ξ 口径，梯度必须用 w·r，
          // 否则 H 与 g 尺度失配，GN 步长被放大 1/w 倍（实机 b 参数每步撞钳位）
          const double rw = w * static_cast<double>(r);
          gr.head<6>() = jr.transpose() * rw;
          gr(6) = da * rw;
          gr(7) = db * rw;
          sys.g += gr;
          sys.err_sum += std::abs(static_cast<double>(r));
        }
        ++used;
      }
      // 旋转 IMU 先验（DM-VIO coarse tracking 精神）：光度差时旋转被拉回
      // 陀螺预测，光度强时仍可修正。∂r_rot/∂δθ ≈ I（体扰动约定）。
      if (lambda_rot > 0.0) {
        const Eigen::Vector3d r_rot = logR(R_prior.transpose() * T_w_c.linear());
        sys.H.block<3, 3>(0, 0).noalias() +=
            Eigen::Matrix3d::Identity() * lambda_rot;
        sys.g.head<3>() += lambda_rot * r_rot;
      }
      if (used < 10) {
        if (std::getenv("TRACK_DEBUG")) {
          fprintf(stderr, "[gn] FAIL lvl=%d it=%d used=%d (obs=%zu cand<10)\n", lvl,
                  it, used, obs.size());
        }
        if (lvl == levels - 1) {
          if (lambda_rot > 0.0) {
            // IMU 先验兜底：最粗层光度可用点不足，光度解不可信 → 返回先验
            // 位姿（旋转=陀螺、平移=匀速外推初值），判 IMU 主导 ok（分级判定）。
            result.ok = true;
            result.imu_dominant = true;
            result.T_w_c = T_w_c;
            result.inliers = used;
            finalize();
            return result;
          }
          result.ok = false;
          result.inliers = used;
          finalize();
          return result;
        }
        // 细层点几乎全灭：沿用上一层已收敛的位姿结果，不再下探
        stop_descend = true;
        break;
      }
      sys.obs_count = used;
      Eigen::Matrix<double, 8, 1> dx;
      sys.solve(dx, lambda);
      if (it == 0 && lvl == levels - 1) {
        result.dbg_dx0 = dx.norm();
        result.dbg_r0 = sys.err_sum / std::max(1, sys.obs_count);
      }
      // 步长限幅（旋转 0.2 rad、平移 0.5 m、亮度 (0.3, 30)）
      dx.head<3>() = dx.head<3>().cwiseMax(-0.3).cwiseMin(0.3);
      dx.segment<3>(3) = dx.segment<3>(3).cwiseMax(-0.6).cwiseMin(0.6);
      dx(6) = std::max(-0.5, std::min(0.5, dx(6)));
      dx(7) = std::max(-60.0, std::min(60.0, dx(7)));

      // 应用体扰动增量：T ← T * Exp(δξ)
      Eigen::Matrix<double, 6, 1> dxi = dx.head<6>();
      T_w_c = T_w_c * expSE3(dxi);
      a += dx(6);
      b += dx(7);
      clamp_ab(a, b);
      if (std::getenv("TRACK_DEBUG")) {
        fprintf(stderr, "[gn] lvl=%d it=%d used=%d err=%.1f dxn=%.3f "
                        "T=[%.3f,%.3f,%.3f]\n",
                lvl, it, used, sys.err_sum / std::max(1, sys.obs_count),
                dx.norm(), T_w_c.translation().x(), T_w_c.translation().y(),
                T_w_c.translation().z());
      }

      if (dx.norm() < 1e-4) {
        break;
      }
    }
    // 每层结束做一次外点复审
    if (lvl <= 1 && !stop_descend) {
      int kept = 0;
      double err = 0.0;
      const Eigen::Isometry3d T_c_w = T_w_c.inverse();
      for (auto& o : obs) {
        if (o.outlier) continue;
        const Eigen::Vector3d p_cam = T_c_w * o.p_w;
        if (p_cam.z() < 0.05) {
          o.outlier = true;
          set_reason(o.in_idx, TrackFailReason::kBehind);
          continue;
        }
        const Eigen::Vector2d uv0 = cam_.project(p_cam);
        double ssd = 0.0;
        bool valid = true;
        for (int k = 0; k < kPatternSize; ++k) {
          float val;
          const float px = static_cast<float>((uv0.x() + kPatternOffset[k][0]) * scale);
          const float py = static_cast<float>((uv0.y() + kPatternOffset[k][1]) * scale);
          if (!cur_pyr->sample(lvl, px, py, val, nullptr, nullptr, 0)) {
            valid = false;
            break;
          }
          const float r = val - static_cast<float>(a * o.color[k] + b);
          ssd += static_cast<double>(r) * r;
        }
        if (!valid || ssd > opt_.outlier_photo_ssd * 9.0) {
          o.outlier = true;
          set_reason(o.in_idx, valid ? TrackFailReason::kPhotometric
                                     : TrackFailReason::kProjection);
          continue;
        }
        ++kept;
        err += std::sqrt(ssd / 9.0);
      }
      result.inliers = kept;
      result.mean_err = kept > 0 ? err / kept : 0.0;
    }
  }

  // ---- 输出统计 ----
  int kept = 0;
  double flow = 0.0;
  double err_sum = 0.0;
  const Eigen::Isometry3d T_c_w = T_w_c.inverse();
  for (size_t oi = 0; oi < obs.size(); ++oi) {
    const auto& o = obs[oi];
    const int in_idx = o.in_idx;
    if (in_idx < 0) continue;
    if (o.outlier) continue;
    const Eigen::Vector3d p_cam = T_c_w * o.p_w;
    if (p_cam.z() < 0.05) {
      set_reason(in_idx, TrackFailReason::kBehind);
      continue;
    }
    const Eigen::Vector2d uv0 = cam_.project(p_cam);
    result.uvs[in_idx] = uv0;
    result.inlier[in_idx] = true;
    flow += (uv0 - o.uv_ref).norm();
    // 平均光度误差
    double ssd = 0.0;
    for (int k = 0; k < kPatternSize; ++k) {
      float val;
      const float px = static_cast<float>(uv0.x() + kPatternOffset[k][0]);
      const float py = static_cast<float>(uv0.y() + kPatternOffset[k][1]);
      if (cur_pyr->sample(0, px, py, val, nullptr, nullptr, 0)) {
        const float r = val - static_cast<float>(a * o.color[k] + b);
        ssd += std::abs(static_cast<double>(r));
      }
    }
    err_sum += ssd / kPatternSize;
    ++kept;
  }
  if (kept >= 10) {
    result.ok = true;
  } else if (lambda_rot > 0.0) {
    // 分级判定：光度内点不足但 IMU 先验有效 → IMU 主导仍 ok。kept==0 时
    // 平移同样不可信，整体回退初值（旋转=陀螺、平移=匀速外推）。
    result.ok = true;
    result.imu_dominant = true;
    if (kept == 0) {
      result.T_w_c = T_w_c_init;
      result.a = a_init;
      result.b = b_init;
    }
  }
  result.inliers = kept;
  result.mean_flow = kept > 0 ? flow / kept : 0.0;
  result.mean_err = kept > 0 ? err_sum / kept : 0.0;
  result.T_w_c = T_w_c;
  result.a = a;
  result.b = b;
  finalize();
  return result;
}

}  // namespace superlivo_c
