#include "super_livo_visual_b/constraint/lidar_visual_constraint.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

// Matrix4d::inverse() 需要 LU 模块的 Inverse 求值特化，否则运行期无限递归。
#include <Eigen/LU>
#include <Eigen/SVD>

#include "super_livo_common/measurement_noise.hpp"

namespace superlivo_b {

namespace {
constexpr int kCellSize = 8;

Eigen::Matrix3d skew(const Eigen::Vector3d& p) {
  Eigen::Matrix3d m;
  m << 0.0, -p.z(), p.y(),
       p.z(), 0.0, -p.x(),
       -p.y(), p.x(), 0.0;
  return m;
}

double huberWeight(double norm, double delta) {
  if (delta <= 0.0 || norm <= delta) {
    return 1.0;
  }
  return delta / norm;
}

bool projectObservation(const Eigen::Vector3d& xyz_world,
                        const FeatureObservation& observation,
                        const LidarVisualConstraint::Options& options,
                        Eigen::Vector2d& uv, double& depth) {
  const Eigen::Matrix4d T_cw = observation.T_wc.inverse();
  const Eigen::Vector3d p_c =
      T_cw.block<3, 3>(0, 0) * xyz_world + T_cw.block<3, 1>(0, 3);
  depth = p_c.z();
  if (depth <= 1e-3 || !p_c.allFinite()) {
    return false;
  }
  uv = {options.fx * p_c.x() / depth + options.cx,
        options.fy * p_c.y() / depth + options.cy};
  return uv.allFinite();
}

// Fits only the mismatched observations before the current frame, then checks
// the current observation as an independent holdout. The current pixel must
// never enter the DLT; doing so would make every pose look self-consistent.
bool recoverTriangulatedAnchor(
    const FeatureTrack& history, double healthy_seen_stamp,
    const FeatureObservation& current,
    const LidarVisualConstraint::Options& options,
    Eigen::Vector3d& recovered_xyz) {
  std::vector<FeatureObservation> fit;
  fit.reserve(history.observations.size());
  for (const auto& observation : history.observations) {
    if (observation.stamp > healthy_seen_stamp + 1e-6 &&
        observation.stamp < current.stamp - 1e-6) {
      fit.push_back(observation);
    }
  }
  if (static_cast<int>(fit.size()) < options.recovery_min_observations) {
    return false;
  }

  FeatureTrack fit_track;
  fit_track.id = history.id;
  fit_track.observations = fit;
  if (fit_track.parallaxDeg(options.fx, options.fy, options.cx, options.cy) <
      options.recovery_min_parallax_deg) {
    return false;
  }

  const long rows = static_cast<long>(2 * fit.size());
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(rows, 4);
  for (std::size_t i = 0; i < fit.size(); ++i) {
    const Eigen::Matrix4d T_cw = fit[i].T_wc.inverse();
    Eigen::Matrix<double, 3, 4> P;
    P.block<3, 3>(0, 0) = T_cw.block<3, 3>(0, 0);
    P.block<3, 1>(0, 3) = T_cw.block<3, 1>(0, 3);
    P.row(0) = options.fx * P.row(0) + options.cx * P.row(2);
    P.row(1) = options.fy * P.row(1) + options.cy * P.row(2);
    const double u = fit[i].pixel.x();
    const double v = fit[i].pixel.y();
    A.row(static_cast<long>(2 * i)) = u * P.row(2) - P.row(0);
    A.row(static_cast<long>(2 * i + 1)) = v * P.row(2) - P.row(1);
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
  const Eigen::Vector4d X = svd.matrixV().col(3);
  if (!X.allFinite() || std::abs(X.w()) < 1e-9) {
    return false;
  }
  const Eigen::Vector3d xyz = X.head<3>() / X.w();
  if (!xyz.allFinite()) {
    return false;
  }

  std::vector<double> errors;
  errors.reserve(fit.size());
  for (const auto& observation : fit) {
    Eigen::Vector2d uv;
    double depth = 0.0;
    if (!projectObservation(xyz, observation, options, uv, depth) ||
        (options.recovery_max_depth_m > 0.0 &&
         depth > options.recovery_max_depth_m)) {
      return false;
    }
    errors.push_back((observation.pixel - uv).norm());
  }
  std::sort(errors.begin(), errors.end());
  const std::size_t p80_index = static_cast<std::size_t>(
      0.8 * static_cast<double>(errors.size() - 1));
  if (errors[p80_index] > options.recovery_max_fit_p80_px ||
      errors.back() > options.recovery_max_fit_max_px) {
    return false;
  }

  Eigen::Vector2d current_uv;
  double current_depth = 0.0;
  if (!projectObservation(xyz, current, options, current_uv, current_depth) ||
      (options.recovery_max_depth_m > 0.0 &&
       current_depth > options.recovery_max_depth_m)) {
    return false;
  }
  const double holdout_limit =
      options.mismatch_pixel_error > 0.0
          ? std::min(options.recovery_max_holdout_px,
                     options.mismatch_pixel_error)
          : options.recovery_max_holdout_px;
  if ((current.pixel - current_uv).norm() > holdout_limit) {
    return false;
  }

  recovered_xyz = xyz;
  return true;
}
}  // namespace

LidarVisualConstraint::LidarVisualConstraint(const Options& options) : options_(options) {}

void LidarVisualConstraint::setMapPoints(std::vector<Eigen::Vector3d> points_world) {
  map_points_ = std::move(points_world);
}

std::vector<VisualResidual> LidarVisualConstraint::build(
    const std::vector<FeatureTrack>& tracks, const Eigen::Matrix4d& T_wc,
    const std::unordered_map<int, FeatureTrack>& observation_history) {
  std::vector<VisualResidual> residuals;
  if (options_.fx <= 0.0 || options_.fy <= 0.0) {
    return residuals;  // 内参未配置
  }

  // 世界 -> 相机
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  const Eigen::Matrix3d R_cw = T_cw.block<3, 3>(0, 0);
  const Eigen::Vector3d t_cw = T_cw.block<3, 1>(0, 3);

  // ---- 1. 把地图点投影到图像，建像素栅格 ---------------------------------
  struct Projected {
    double u{0.0};
    double v{0.0};
    double depth{0.0};
    Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()};
  };
  std::vector<Projected> projected;
  projected.reserve(map_points_.size());
  std::unordered_map<long long, std::vector<int>> grid;

  for (const auto& p_w : map_points_) {
    const Eigen::Vector3d p_c = R_cw * p_w + t_cw;
    if (p_c.z() <= 1e-3) {
      continue;
    }
    const double u = options_.fx * p_c.x() / p_c.z() + options_.cx;
    const double v = options_.fy * p_c.y() / p_c.z() + options_.cy;
    if (options_.image_width > 0 && options_.image_height > 0 &&
        (u < 0.0 || v < 0.0 || u >= options_.image_width || v >= options_.image_height)) {
      continue;
    }
    const long long key = (static_cast<long long>(u) / kCellSize) * 100000 +
                          (static_cast<long long>(v) / kCellSize);
    grid[key].push_back(static_cast<int>(projected.size()));
    projected.push_back(Projected{u, v, p_c.z(), p_w});
  }

  // ---- 2. 为每条轨迹建立残差 ---------------------------------------------
  const double pixel_radius = std::max(0.5, static_cast<double>(options_.pixel_radius));
  residuals.reserve(tracks.size());

  // 本帧的时刻基准：所有轨迹里最新的观测时刻，用于历史锚点过期判断。
  double frame_stamp = 0.0;
  for (const auto& track : tracks) {
    if (!track.observations.empty()) {
      frame_stamp = std::max(frame_stamp, track.observations.back().stamp);
    }
  }

  // 历史锚点栅格：把全部持久锚点（含本帧没跟住的）投影进图像。新建特征的锚点
  // 优先继承这些历史点——它们是在更早（往往更健康）的时刻建立的绝对坐标，
  // 而当前地图点已随 LIO 漂移。温和漂移段的纠正力就来自这种跨代传递。
  std::vector<Projected> hprojected;
  hprojected.reserve(anchors_.size());
  std::unordered_map<long long, std::vector<int>> hgrid;
  for (const auto& kv : anchors_) {
    if (kv.second.isolated) {
      continue;  // 失配锚点不得通过历史栅格传播给新的 feature_id。
    }
    const Eigen::Vector3d p_c = R_cw * kv.second.xyz + t_cw;
    if (p_c.z() <= 1e-3) {
      continue;
    }
    const double u = options_.fx * p_c.x() / p_c.z() + options_.cx;
    const double v = options_.fy * p_c.y() / p_c.z() + options_.cy;
    if (options_.image_width > 0 && options_.image_height > 0 &&
        (u < 0.0 || v < 0.0 || u >= options_.image_width || v >= options_.image_height)) {
      continue;
    }
    const long long key = (static_cast<long long>(u) / kCellSize) * 100000 +
                          (static_cast<long long>(v) / kCellSize);
    hgrid[key].push_back(static_cast<int>(hprojected.size()));
    hprojected.push_back(Projected{u, v, p_c.z(), kv.second.xyz});
  }

  // 全局失配保护：先只统计已有持久锚点，不修改任何状态。多数老点同时
  // 越线通常意味着当前 T_wc/图像时刻整体异常，不能按局部坏点批量隔离。
  bool global_mismatch_suspend = false;
  if (options_.mismatch_global_fraction > 0.0 &&
      options_.mismatch_pixel_error > 0.0) {
    int active_anchors = 0;
    int mismatched_anchors = 0;
    for (const auto& track : tracks) {
      if (track.observations.empty()) {
        continue;
      }
      auto it = anchors_.find(track.id);
      if (it == anchors_.end() || it->second.isolated) {
        continue;
      }
      const Eigen::Vector3d p_c = R_cw * it->second.xyz + t_cw;
      if (p_c.z() <= 1e-3) {
        continue;
      }
      const double u = options_.fx * p_c.x() / p_c.z() + options_.cx;
      const double v = options_.fy * p_c.y() / p_c.z() + options_.cy;
      const double error = (track.observations.back().pixel - Eigen::Vector2d(u, v)).norm();
      ++active_anchors;
      if (error > options_.mismatch_pixel_error) {
        ++mismatched_anchors;
      }
    }
    if (active_anchors >= 8) {
      global_mismatch_suspend =
          static_cast<double>(mismatched_anchors) / active_anchors >
          options_.mismatch_global_fraction;
    }
  }

  for (const auto& track : tracks) {
    if (track.observations.empty()) {
      continue;
    }
    const FeatureObservation& last = track.observations.back();
    bool recovered_this_frame = false;

    // 绝对锚定：优先复用持久锚点（首次观测帧建立，之后不再随当前位姿/地图重关联）。
    // 仅当没有持久锚点时才新建：优先用已有的三维锚点（三角化或 LiDAR 关联结果），
    // 否则在投影点栅格中找最近的地图点作为锚点。
    // 注意：track.valid 只表示轨迹本身可用，并不代表有三维锚点，
    // 这里必须看 triangulated（xyz_world 是否有效），否则会用 (0,0,0) 当锚点。
    Eigen::Vector3d anchor = track.xyz_world;
    bool has_anchor = track.triangulated;
    bool anchor_from_grid = false;
    bool anchored = false;
    int anchor_source = has_anchor ? 0 : -1;

    auto saved = anchors_.find(track.id);
    if (saved == anchors_.end() && options_.recover_unanchored_tracks) {
      // Independent visual geometry for a track that has no persistent anchor.
      // Unlike grid association, the current observation is holdout-only and
      // cannot make its own 3D point self-consistent. Do not create an anchor
      // when global mismatch protection suggests a frame-wide pose/time fault.
      auto history_it = observation_history.find(track.id);
      Eigen::Vector3d recovered = Eigen::Vector3d::Zero();
      if (!global_mismatch_suspend && history_it != observation_history.end() &&
          recoverTriangulatedAnchor(history_it->second, -1e300, last, options_, recovered)) {
        // The very low healthy cutoff includes every strictly prior row; the
        // helper separately excludes the current stamp from the fit.
        anchor = recovered;
        has_anchor = true;
        anchored = true;
        recovered_this_frame = true;
        anchor_source = 5;
      }
    }
    if (saved != anchors_.end()) {
      anchor = saved->second.xyz;
      has_anchor = true;
      anchored = true;
      anchor_source = 1;
      if (options_.refine_map_anchors && !global_mismatch_suspend &&
          (saved->second.creation_source == 2 || saved->second.creation_source == 3) &&
          !saved->second.map_refined &&
          last.stamp - saved->second.last_refinement_attempt >=
              options_.refinement_retry_interval_s) {
        // Refinement is considered only after the current projection shows a
        // meaningful discrepancy. Compute it before isolation/gating so the
        // current pixel remains a holdout; fit only strictly prior history.
        Eigen::Vector2d initial_uv;
        double initial_depth = 0.0;
        const bool initial_project_ok = projectObservation(
            saved->second.xyz, last, options_, initial_uv, initial_depth);
        const double initial_error = initial_project_ok
            ? (last.pixel - initial_uv).norm() : std::numeric_limits<double>::infinity();
        if (initial_error > options_.refinement_min_initial_error_px) {
          saved->second.last_refinement_attempt = last.stamp;
          auto history_it = observation_history.find(track.id);
          Eigen::Vector3d refined = Eigen::Vector3d::Zero();
          if (history_it != observation_history.end() &&
              recoverTriangulatedAnchor(history_it->second, -1e300,
                                        last, options_, refined)) {
            saved->second.xyz = refined;
            saved->second.map_refined = true;
            saved->second.isolated = false;
            saved->second.mismatch_count = 0;
            anchor = refined;
            anchor_source = 6;
            recovered_this_frame = true;
          }
        }
      }
      if (saved->second.isolated && options_.recover_isolated_anchors &&
          !global_mismatch_suspend) {
        auto history_it = observation_history.find(track.id);
        Eigen::Vector3d recovered = Eigen::Vector3d::Zero();
        if (history_it != observation_history.end() &&
            recoverTriangulatedAnchor(history_it->second, saved->second.last_seen,
                                      last, options_, recovered)) {
          saved->second.xyz = recovered;
          saved->second.stamp = last.stamp;
          saved->second.last_seen = last.stamp;
          saved->second.mismatch_count = 0;
          saved->second.isolated = false;
          anchor = recovered;
          recovered_this_frame = true;
          anchor_source = 4;
        }
      }
    } else if (!has_anchor) {
      const long long cx = static_cast<long long>(last.pixel.x()) / kCellSize;
      const long long cy = static_cast<long long>(last.pixel.y()) / kCellSize;
      // 先试历史锚点：命中即继承其绝对坐标（按持久锚点走宽门限）。
      double best_distance = pixel_radius;
      for (long long dx = -1; dx <= 1; ++dx) {
        for (long long dy = -1; dy <= 1; ++dy) {
          auto it = hgrid.find((cx + dx) * 100000 + (cy + dy));
          if (it == hgrid.end()) {
            continue;
          }
          for (int index : it->second) {
            const Projected& p = hprojected[index];
            const double du = p.u - last.pixel.x();
            const double dv = p.v - last.pixel.y();
            const double distance = std::sqrt(du * du + dv * dv);
            if (distance <= best_distance) {
              best_distance = distance;
              anchor = p.xyz_world;
              has_anchor = true;
              anchored = true;
              anchor_source = 2;
            }
          }
        }
      }
      if (!has_anchor) {
        // 再退回当前地图栅格关联（坐标来自漂移中的地图，仅在创建帧自洽）。
        best_distance = pixel_radius;
        for (long long dx = -1; dx <= 1; ++dx) {
          for (long long dy = -1; dy <= 1; ++dy) {
            auto it = grid.find((cx + dx) * 100000 + (cy + dy));
            if (it == grid.end()) {
              continue;
            }
            for (int index : it->second) {
              const Projected& p = projected[index];
              const double du = p.u - last.pixel.x();
              const double dv = p.v - last.pixel.y();
              const double distance = std::sqrt(du * du + dv * dv);
              if (distance <= best_distance) {
                best_distance = distance;
                anchor = p.xyz_world;
                has_anchor = true;
                anchor_from_grid = true;
                anchor_source = 3;
              }
            }
          }
        }
      }
    }
    if (!has_anchor) {
      continue;
    }

    const Eigen::Vector3d p_c = R_cw * anchor + t_cw;
    if (p_c.z() <= 1e-3) {
      continue;
    }
    const double inv_z = 1.0 / p_c.z();
    const double u_pred = options_.fx * p_c.x() * inv_z + options_.cx;
    const double v_pred = options_.fy * p_c.y() * inv_z + options_.cy;

    // ---- 测量方差 R = variance·I（像素²） --------------------------------
    // 此前没有这一项，等价于假定 σ=1 px 且地图点是精确真值。43 个特征在
    // z≈4 m 处会给出 (f/z)²·43 ≈ 1e7 的信息量，即 ~0.3 mm 的等效位置精度，
    // 一帧就把位置协方差压塌，之后 LiDAR 先验再也拉不动（实测状态冻结在初值）。
    // 现在按"像素噪声 ⊕ 锚点三维不确定度投影"给出量级正确的 R。
    const double f_mean = 0.5 * (options_.fx + options_.fy);
    double variance = superlivo_common::reprojectionVariance(
        options_.sigma_pix, f_mean, options_.sigma_anchor, inv_z);
    if (anchor_from_grid || anchored) {
      // 栅格内最近点关联：锚点可能取到同一栅格里的另一个物理点，
      // 横向偏差最多 pixel_radius 个像素，按均匀分布折算标准差。
      // 持久锚点同样保留这份建立时刻的关联不确定度。
      variance += superlivo_common::associationVariance(options_.pixel_radius);
    }
    if (recovered_this_frame) {
      variance *= std::max(1.0, options_.recovery_variance_scale);
    }

    const Eigen::Vector2d residual(last.pixel.x() - u_pred, last.pixel.y() - v_pred);
    const double pixel_error = residual.norm();
    const double gate =
        anchored ? options_.max_pixel_error_anchored : options_.max_pixel_error;
    const bool warning_enabled = options_.mismatch_pixel_error > 0.0;
    const bool over_warning = warning_enabled &&
                              pixel_error > options_.mismatch_pixel_error;
    const bool mismatch_enabled = options_.mismatch_streak > 0 &&
                                  !global_mismatch_suspend;
    const bool mismatched = mismatch_enabled && over_warning;

    auto register_mismatch = [&]() {
      if (saved == anchors_.end() || !mismatch_enabled) {
        return;
      }
      ++saved->second.mismatch_count;
      if (saved->second.mismatch_count >= options_.mismatch_streak) {
        saved->second.isolated = true;
      }
    };

    // 已隔离的老锚点只接受重新回到警戒线内的观测，或通过独立多视恢复。
    // 全局异常保护只豁免其他老点的计数/降权，不能把已隔离坏点重新放回。
    if (saved != anchors_.end() && saved->second.isolated && over_warning) {
      register_mismatch();
      continue;
    }
    if (pixel_error > gate) {
      register_mismatch();
      continue;  // 硬外点：锚点保留，下一帧再试。
    }
    if (over_warning) {
      if (saved == anchors_.end()) {
        // 新继承的历史锚点尚未建立本轨迹状态，不在宽门限下直接固化；
        // 即使当前是全局异常帧，也不把大残差写成新的持久锚点。
        continue;
      }
      if (mismatched) {
        register_mismatch();
        if (saved->second.isolated) {
          continue;
        }
        // 观察期保留一个弱约束，但不把这次观测记为“健康见过”。
        variance *= std::max(1.0, options_.mismatch_variance_scale);
      }
    }

    Eigen::Matrix<double, 2, 3> dpi_dpc;
    dpi_dpc << options_.fx * inv_z, 0.0, -options_.fx * p_c.x() * inv_z * inv_z,
               0.0, options_.fy * inv_z, -options_.fy * p_c.y() * inv_z * inv_z;

    // 相机位姿左扰动 δ = [φ; ρ]：∂P_C/∂φ = R_cw·[P_W]×，∂P_C/∂ρ = -R_cw
    Eigen::Matrix<double, 3, 6> dPc_ddelta;
    dPc_ddelta.block<3, 3>(0, 0) = R_cw * skew(anchor);
    dPc_ddelta.block<3, 3>(0, 3) = -R_cw;

    VisualResidual out;
    out.feature_id = track.id;
    out.residual = residual;
    out.jacobian = -dpi_dpc * dPc_ddelta;
    out.weight = huberWeight(pixel_error, options_.huber_delta);
    out.variance = variance;
    out.p_world = anchor;
    out.uv_observed = last.pixel;
    out.sigma_pix = options_.sigma_pix;
    out.depth_c = p_c.z();
    out.anchor_source = anchor_source;
    out.anchor_age_s =
        saved != anchors_.end() ? std::max(0.0, last.stamp - saved->second.stamp) : 0.0;
    out.valid = true;
    // 只有警戒线内的观测才算“健康见过”：推进 last_seen 并解除隔离。
    // 观察期的大残差因子仍发送，但不能延长错误锚点的寿命。
    if (saved != anchors_.end()) {
      if (!over_warning) {
        saved->second.last_seen = last.stamp;
        saved->second.mismatch_count = 0;
        saved->second.isolated = false;
      }
    } else {
      AnchorEntry entry;
      entry.xyz = anchor;
      entry.stamp = last.stamp;
      entry.last_seen = last.stamp;
      entry.creation_source = anchor_source;
      anchors_.emplace(track.id, entry);
    }
    residuals.push_back(out);
  }

  // 历史锚点过期：超过 anchor_keep_sec 未被任何轨迹成功观测的才清除；
  // 超过总量上限时按最久未观测的先淘汰（罕见，一次性 O(n) 即可）。
  const double keep = std::max(0.0, options_.anchor_keep_sec);
  for (auto it = anchors_.begin(); it != anchors_.end();) {
    if (frame_stamp - it->second.last_seen > keep) {
      it = anchors_.erase(it);
    } else {
      ++it;
    }
  }
  const int max_anchors = std::max(1, options_.max_anchors);
  if (static_cast<int>(anchors_.size()) > max_anchors) {
    std::vector<std::pair<double, int>> by_age;
    by_age.reserve(anchors_.size());
    for (const auto& kv : anchors_) {
      by_age.emplace_back(kv.second.last_seen, kv.first);
    }
    const auto cut = static_cast<std::ptrdiff_t>(by_age.size()) - max_anchors;
    std::nth_element(by_age.begin(), by_age.begin() + cut, by_age.end());
    for (std::ptrdiff_t i = 0; i < cut; ++i) {
      anchors_.erase(by_age[i].second);
    }
  }

  if (static_cast<int>(residuals.size()) < options_.min_constraints) {
    return {};
  }
  return residuals;
}

void LidarVisualConstraint::accumulate(const std::vector<VisualResidual>& residuals,
                                       Eigen::MatrixXd& H,
                                       Eigen::VectorXd& b,
                                       double& cost) const {
  constexpr int kDim = 6;
  H = Eigen::MatrixXd::Zero(kDim, kDim);
  b = Eigen::VectorXd::Zero(kDim);
  cost = 0.0;

  for (const auto& r : residuals) {
    if (!r.valid) {
      continue;
    }
    // Huber 权重仍在像素空间起作用（语义不变），噪声归一化单独按 1/variance
    // 施加，即 H = Σ w·Jᵀ R⁻¹ J、b = Σ w·Jᵀ R⁻¹ r。cost 保持像素²便于诊断。
    const double w = r.weight / std::max(1e-9, r.variance);
    H += w * r.jacobian.transpose() * r.jacobian;
    b += w * r.jacobian.transpose() * r.residual;
    cost += r.weight * r.residual.squaredNorm();
  }
}

const LidarVisualConstraint::Options& LidarVisualConstraint::options() const { return options_; }

}  // namespace superlivo_b
