#include "super_livo_visual_b/constraint/msckf_constraint.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>

namespace superlivo_b {

namespace {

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

// T_cw_cache 可选：build() 会在三角化、深度统计和雅可比阶段复用同一组逆矩阵。
// 为空时与公开 triangulate() 一样逐观测求逆，不改变任何数值或检查顺序。
bool triangulateImpl(const MsckfConstraint::Options& options, const FeatureTrack& track,
                     const std::vector<Eigen::Matrix4d>* T_cw_cache, Eigen::Vector3d& xyz) {
  if (options.fx <= 0.0 || options.fy <= 0.0) {
    return false;
  }
  if (track.observations.size() < 2) {
    return false;
  }
  if (track.parallaxDeg(options.fx, options.fy, options.cx, options.cy) <
      options.min_parallax_deg) {
    return false;  // 归一化视差太小，三角化不稳定
  }

  const Eigen::Matrix3d K = (Eigen::Matrix3d() << options.fx, 0.0, options.cx, 0.0, options.fy,
                             options.cy, 0.0, 0.0, 1.0)
                                .finished();

  // 多视图线性三角化：每个观测贡献两个方程 x·P3 - P1 = 0, y·P3 - P2 = 0。
  const std::size_t n = track.observations.size();
  Eigen::MatrixXd A(static_cast<long>(2 * n), 4);
  for (std::size_t i = 0; i < n; ++i) {
    const auto& obs = track.observations[i];
    const Eigen::Matrix4d T_cw =
        T_cw_cache != nullptr ? (*T_cw_cache)[i] : obs.T_wc.inverse();
    Eigen::Matrix<double, 3, 4> P;
    P.block<3, 3>(0, 0) = K * T_cw.block<3, 3>(0, 0);
    P.block<3, 1>(0, 3) = K * T_cw.block<3, 1>(0, 3);

    const double x = obs.pixel.x();
    const double y = obs.pixel.y();
    A.row(static_cast<long>(2 * i)) = x * P.row(2) - P.row(0);
    A.row(static_cast<long>(2 * i + 1)) = y * P.row(2) - P.row(1);
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
  const Eigen::Vector4d X = svd.matrixV().col(3);
  if (std::fabs(X(3)) < 1e-9) {
    return false;  // 无穷远点
  }
  xyz = X.head<3>() / X(3);
  if (!xyz.allFinite()) {
    return false;
  }

  // 一致性检查：所有观测都应看到该点在相机前方、深度合理，且重投影误差可控。
  // RMS 按每帧二维残差计算（2n 个分量）；阈值 <=0 时只保留正深度检查。
  double squared_error_sum = 0.0;
  std::size_t residual_count = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const auto& obs = track.observations[i];
    const Eigen::Matrix4d T_cw =
        T_cw_cache != nullptr ? (*T_cw_cache)[i] : obs.T_wc.inverse();
    const Eigen::Vector3d p_c = T_cw.block<3, 3>(0, 0) * xyz + T_cw.block<3, 1>(0, 3);
    if (p_c.z() <= 1e-3 ||
        (options.max_triangulation_depth_m > 0.0 &&
         p_c.z() > options.max_triangulation_depth_m)) {
      return false;
    }

    const double inv_z = 1.0 / p_c.z();
    const double u_pred = options.fx * p_c.x() * inv_z + options.cx;
    const double v_pred = options.fy * p_c.y() * inv_z + options.cy;
    const double dx = obs.pixel.x() - u_pred;
    const double dy = obs.pixel.y() - v_pred;
    squared_error_sum += dx * dx + dy * dy;
    residual_count += 2;
  }
  if (options.max_triangulation_error_px > 0.0 && residual_count > 0) {
    const double rms = std::sqrt(squared_error_sum / static_cast<double>(residual_count));
    if (!std::isfinite(rms) || rms > options.max_triangulation_error_px) {
      return false;
    }
  }
  return true;
}
}  // namespace

MsckfConstraint::MsckfConstraint(const Options& options) : options_(options) {}

bool MsckfConstraint::triangulate(const FeatureTrack& track, Eigen::Vector3d& xyz) const {
  return triangulateImpl(options_, track, nullptr, xyz);
}

MultiFrameNormalEquations MsckfConstraint::build(const std::vector<FeatureTrack>& tracks) const {
  MultiFrameNormalEquations result;
  result.H = Eigen::MatrixXd::Zero(6, 6);
  result.b = Eigen::VectorXd::Zero(6);

  if (options_.fx <= 0.0 || options_.fy <= 0.0) {
    return result;
  }

  // 跨轨迹复用缓存容量；每个轨迹内的 T_cw 只计算一次。
  std::vector<Eigen::Matrix4d> T_cw_cache;
  for (const auto& track : tracks) {
    if (static_cast<int>(track.observations.size()) < options_.min_observations) {
      continue;
    }

    // 只保留最近 max_track_length 次观测，避免轨迹过长导致数值问题。
    // 未超限时直接读原轨迹，避免每条成熟轨迹都深拷贝一次观测和 Eigen 位姿。
    const FeatureTrack* active_track = &track;
    FeatureTrack trimmed;
    if (static_cast<int>(track.observations.size()) > options_.max_track_length) {
      trimmed.id = track.id;
      trimmed.observations = track.observations;
      trimmed.observations.erase(
          trimmed.observations.begin(),
          trimmed.observations.end() - static_cast<long>(options_.max_track_length));
      active_track = &trimmed;
    }
    const auto& observations = active_track->observations;
    if (observations.size() < 2 ||
        active_track->parallaxDeg(options_.fx, options_.fy, options_.cx, options_.cy) <
            options_.min_parallax_deg) {
      continue;
    }

    T_cw_cache.resize(observations.size());
    for (std::size_t i = 0; i < observations.size(); ++i) {
      T_cw_cache[i] = observations[i].T_wc.inverse();
    }

    Eigen::Vector3d xyz_world = Eigen::Vector3d::Zero();
    if (!triangulateImpl(options_, *active_track, &T_cw_cache, xyz_world)) {
      continue;
    }

    // ---- 该轨迹的测量标准差（像素） ------------------------------------
    // 与 LV 约束同一思路：σ² = σ_pix² + (f·σ_kf/z̄)²。z̄ 取各观测平均深度。
    double sum_depth = 0.0;
    int depth_count = 0;
    for (std::size_t i = 0; i < observations.size(); ++i) {
      const Eigen::Matrix4d& T_cw = T_cw_cache[i];
      const double z = (T_cw.block<3, 3>(0, 0) * xyz_world + T_cw.block<3, 1>(0, 3)).z();
      if (z > 1e-3) {
        sum_depth += z;
        ++depth_count;
      }
    }
    if (depth_count == 0) {
      continue;
    }
    const double f_mean = 0.5 * (options_.fx + options_.fy);
    const double mean_depth = sum_depth / static_cast<double>(depth_count);
    const double pose_pix = f_mean * options_.sigma_track_pose / mean_depth;
    const double inv_sigma =
        1.0 / std::max(1e-6, std::sqrt(options_.sigma_pix * options_.sigma_pix +
                                       pose_pix * pose_pix));

    const std::size_t n = observations.size();
    const long rows = static_cast<long>(2 * n);

    Eigen::MatrixXd J_x = Eigen::MatrixXd::Zero(rows, 6);  // 当前位姿（最后一个观测）
    Eigen::MatrixXd J_f = Eigen::MatrixXd::Zero(rows, 3);  // 特征位置
    Eigen::VectorXd r = Eigen::VectorXd::Zero(rows);

    bool valid = true;
    for (std::size_t i = 0; i < n; ++i) {
      const auto& obs = observations[i];
      const Eigen::Matrix4d& T_cw = T_cw_cache[i];
      const Eigen::Vector3d p_c = T_cw.block<3, 3>(0, 0) * xyz_world + T_cw.block<3, 1>(0, 3);
      if (p_c.z() <= 1e-3) {
        valid = false;
        break;
      }
      const double inv_z = 1.0 / p_c.z();
      const double u_pred = options_.fx * p_c.x() * inv_z + options_.cx;
      const double v_pred = options_.fy * p_c.y() * inv_z + options_.cy;

      Eigen::Vector2d residual(obs.pixel.x() - u_pred, obs.pixel.y() - v_pred);
      const double norm = residual.norm();
      const double weight = huberWeight(norm, options_.huber_delta);

      Eigen::Matrix<double, 2, 3> dpi_dpc;
      dpi_dpc << options_.fx * inv_z, 0.0, -options_.fx * p_c.x() * inv_z * inv_z,
                 0.0, options_.fy * inv_z, -options_.fy * p_c.y() * inv_z * inv_z;

      const Eigen::Matrix<double, 2, 3> dr_df = -dpi_dpc * T_cw.block<3, 3>(0, 0);

      r.segment<2>(static_cast<long>(2 * i)) = weight * inv_sigma * residual;
      J_f.block<2, 3>(static_cast<long>(2 * i), 0) = weight * inv_sigma * dr_df;

      // 只有最后一个观测（当前位姿）参与状态更新，历史位姿视为固定。
      if (i + 1 == n) {
        // 左扰动 δ = [φ; ρ]：∂P_C/∂φ = R_cw·[X_W]×，∂P_C/∂ρ = -R_cw
        Eigen::Matrix<double, 3, 6> dPc_ddelta;
        dPc_ddelta.block<3, 3>(0, 0) = T_cw.block<3, 3>(0, 0) * skew(xyz_world);
        dPc_ddelta.block<3, 3>(0, 3) = -T_cw.block<3, 3>(0, 0);
        J_x.block<2, 6>(static_cast<long>(2 * i), 0) =
            weight * inv_sigma * (-dpi_dpc * dPc_ddelta);
      }
    }
    if (!valid) {
      continue;
    }

    Eigen::MatrixXd J_x_proj = J_x;
    Eigen::VectorXd r_proj = r;

    if (options_.use_nullspace_projection && J_f.rows() == rows && J_f.cols() == 3 &&
        J_x.rows() == rows && J_x.cols() == 6 && r.size() == rows && rows > 0) {
      // J_f 可能因观测退化而秩小于 3。固定取 3 列会把不属于特征列空间的方向
      // 也投影掉；这里用 SVD 的数值秩只保留真正的特征雅可比列空间基。
      Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_f, Eigen::ComputeThinU | Eigen::ComputeThinV);
      const Eigen::VectorXd singular_values = svd.singularValues();
      const double smax = singular_values.size() > 0 ? singular_values(0) : 0.0;
      const double rank_threshold = 1e-8 * std::max(smax, 1e-12);
      Eigen::Index rank = 0;
      while (rank < singular_values.size() && singular_values(rank) > rank_threshold) {
        ++rank;
      }

      const Eigen::MatrixXd& U = svd.matrixU();
      if (rank > 0 && U.rows() == rows && U.cols() >= rank) {
        const Eigen::MatrixXd Q1 = U.leftCols(rank);
        const Eigen::MatrixXd P = Eigen::MatrixXd::Identity(rows, rows) - Q1 * Q1.transpose();
        J_x_proj = P * J_x;
        r_proj = P * r;
      }
      // rank == 0：J_f 数值为零，不做投影，避免误删位姿约束方向。
    }

    result.H += J_x_proj.transpose() * J_x_proj;
    result.b += J_x_proj.transpose() * r_proj;
    result.cost += r_proj.squaredNorm();
    result.used_features += 1;
  }

  result.valid = result.used_features > 0;
  return result;
}

const MsckfConstraint::Options& MsckfConstraint::options() const { return options_; }

}  // namespace superlivo_b
