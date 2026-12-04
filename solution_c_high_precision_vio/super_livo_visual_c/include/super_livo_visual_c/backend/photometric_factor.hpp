// ============================================================================
// 方案 C · 光度残差因子（解析雅可比，9 行残差）
// ----------------------------------------------------------------------------
// 对 host KF 的一个逆深度点在 target KF 上的一次观测：
//   r_k = I_t(u_t + Δ_k) − (a_t · I_h,k + b_t)，缩放 w = quality / σ_photo
// 参数块：[pose_t(7), pose_h(7), ρ(1), a(1), b(1)]
// 位姿为 IMU 位姿 T_w_i；内部经固定外参 T_i_c 合成相机位姿，雅可比经
// imuToCameraJacobian 链到 IMU 位姿体扰动切空间。
// ============================================================================
#pragma once

#include <cmath>

#include <ceres/ceres.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/backend/se3_param.hpp"
#include "super_livo_visual_c/geometry/projection.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

class PhotometricFactor
    : public ceres::SizedCostFunction<kPatternSize, 7, 7, 1, 1, 1> {
 public:
  PhotometricFactor(const PyramidPtr& target_pyr, const float* host_color,
                    const Eigen::Vector3d& bearing, double quality,
                    const Eigen::Isometry3d& T_i_c, double sigma_photo,
                    double fx, double fy, double cx, double cy)
      : pyr_(target_pyr),
        bearing_(bearing),
        T_i_c_(T_i_c),
        fx_(fx),
        fy_(fy),
        cx_(cx),
        cy_(cy),
        inv_sigma_(quality > 1e-4 ? quality / sigma_photo : 0.0) {
    for (int k = 0; k < kPatternSize; ++k) color_[k] = host_color[k];
    R_i_c_ = T_i_c_.linear();
    t_i_c_ = T_i_c_.translation();
  }

  bool Evaluate(double const* const* params, double* residuals,
                double** jacobians) const override {
    const bool want_jac = (jacobians != nullptr);
    // 非法路径（rho≤1e-6 / 深度退化 / 参数非法）：残差与雅可比全零——该观测
    // 无信息。历史上这里写 1e4/1e3 级伪残差（零雅可比）：不提供几何信息，却
    // 抬高 trust region λ、压制有效步长，导致 BA 速度约束失效（Iteration15
    // 根因）。非法观测应在 buildProblem/marginalizeOne 预过滤（outlier_count++），
    // 此处仅兜底保证零贡献。
    auto fillInvalid = [&](double /*value*/) {
      for (int k = 0; k < kPatternSize; ++k) {
        residuals[k] = 0.0;
        if (!want_jac) continue;
        if (jacobians[0]) {
          Eigen::Map<Eigen::Matrix<double, kPatternSize, 7, Eigen::RowMajor>>(
              jacobians[0])
              .setZero();
        }
        if (jacobians[1]) {
          Eigen::Map<Eigen::Matrix<double, kPatternSize, 7, Eigen::RowMajor>>(
              jacobians[1])
              .setZero();
        }
        for (int j = 2; j < 5; ++j) {
          if (jacobians[j]) {
            for (int k2 = 0; k2 < kPatternSize; ++k2) jacobians[j][k2] = 0.0;
          }
        }
      }
    };

    const Eigen::Quaterniond q_t(params[0][0], params[0][1], params[0][2],
                                 params[0][3]);
    const Eigen::Vector3d p_t(params[0][4], params[0][5], params[0][6]);
    const Eigen::Quaterniond q_h(params[1][0], params[1][1], params[1][2],
                                 params[1][3]);
    const Eigen::Vector3d p_h_kf(params[1][4], params[1][5], params[1][6]);
    const double rho = params[2][0];
    const double a = params[3][0];
    const double b = params[4][0];

    if (rho < 1e-6 || p_cam_invalid_guard(params)) {
      fillInvalid(1e4);
      return true;
    }

    const Eigen::Matrix3d R_t = q_t.toRotationMatrix();
    const Eigen::Matrix3d R_h = q_h.toRotationMatrix();
    // 相机位姿：T_w_c = T_w_i · T_i_c（外参固定）
    const Eigen::Matrix3d R_c_t = R_t * R_i_c_;
    const Eigen::Vector3d p_c_t = R_t * t_i_c_ + p_t;
    const Eigen::Matrix3d R_c_h = R_h * R_i_c_;
    const Eigen::Vector3d p_c_h = R_h * t_i_c_ + p_h_kf;
    const Eigen::Vector3d p_h = bearing_ / rho;      // host 相机系点
    const Eigen::Vector3d p_w = R_c_h * p_h + p_c_h; // world 点
    Eigen::Vector3d p_cam;
    Eigen::Matrix<double, 3, 6> jac_pose_cam;  // ∂p_cam/∂δξ_target_cam
    targetPointJacobian(R_c_t, p_c_t, p_w, p_cam, &jac_pose_cam);
    if (p_cam.z() < 0.05) {
      fillInvalid(1e3);
      return true;
    }

    Eigen::Matrix<double, 3, 6> jac_host_cam;  // ∂p_w/∂δξ_host_cam
    hostPointJacobian(R_c_h, p_h, &jac_host_cam);
    Eigen::Matrix<double, 6, 6> M_t, M_h;
    imuToCameraJacobian(R_t, R_i_c_, t_i_c_, M_t);
    imuToCameraJacobian(R_h, R_i_c_, t_i_c_, M_h);
    const Eigen::Matrix<double, 3, 6> jac_t = jac_pose_cam * M_t;
    const Eigen::Matrix<double, 3, 6> jac_h =
        R_c_t.transpose() * (jac_host_cam * M_h);
    const Eigen::Vector3d jac_rho =
        R_c_t.transpose() * R_c_h * (-bearing_ / (rho * rho));

    Eigen::Matrix<double, 2, 3> jac_proj;
    projectionJacobian(p_cam, fx_, fy_, jac_proj);

    // 切空间雅可比（9×6 行主序，[δθ, δp] 体扰动），逐 pattern 点累积
    Eigen::Matrix<double, kPatternSize, 6, Eigen::RowMajor> Jtan_t =
        Eigen::Matrix<double, kPatternSize, 6, Eigen::RowMajor>::Zero();
    Eigen::Matrix<double, kPatternSize, 6, Eigen::RowMajor> Jtan_h =
        Eigen::Matrix<double, kPatternSize, 6, Eigen::RowMajor>::Zero();
    Eigen::Matrix<double, kPatternSize, 1> J_rho, J_a, J_b;

    const int cols = pyr_->cols(0);
    const int rows = pyr_->rows(0);
    for (int k = 0; k < kPatternSize; ++k) {
      const double ux = fx_ * p_cam.x() / p_cam.z() + cx_ + kPatternOffset[k][0];
      const double uy = fy_ * p_cam.y() / p_cam.z() + cy_ + kPatternOffset[k][1];
      // 双精度钳位与采样：位置不经 float 量化，保证解析雅可比与残差在
      // double 精度下一致（数值差分校验的前提）。
      const double px = std::max(1.0, std::min(static_cast<double>(cols - 2), ux));
      const double py = std::max(1.0, std::min(static_cast<double>(rows - 2), uy));
      double val, gx = 0.0, gy = 0.0;
      if (!pyr_->sampleDouble(0, px, py, val, &gx, &gy, 0)) {
        // 出界钳位后仍失败（极端情况）：残差置 0，雅可比置 0（该观测无信息）
        val = a * color_[k] + b;
        gx = gy = 0.0;
      }
      const double w = inv_sigma_;
      residuals[k] = (val - (a * color_[k] + b)) * w;
      if (!want_jac) continue;

      const Eigen::RowVector2d grad(gx, gy);
      Jtan_t.block<1, 6>(k, 0) = w * grad * jac_proj * jac_t;
      Jtan_h.block<1, 6>(k, 0) = w * grad * jac_proj * jac_h;
      const Eigen::Vector2d duv_drho = jac_proj * jac_rho;
      J_rho(k) = w * grad.dot(duv_drho);
      J_a(k) = -w * color_[k];
      J_b(k) = -w;
    }
    if (want_jac) {
      // 位姿块：切空间 → 全局雅可比（ceres 内部自行乘 PlusJacobian 转回切空间）
      if (jacobians[0] != nullptr) {
        se3TangentToGlobal(params[0], kPatternSize, Jtan_t.data(), jacobians[0]);
      }
      if (jacobians[1] != nullptr) {
        se3TangentToGlobal(params[1], kPatternSize, Jtan_h.data(), jacobians[1]);
      }
      if (jacobians[2] != nullptr) {
        for (int k = 0; k < kPatternSize; ++k) jacobians[2][k] = J_rho(k);
      }
      if (jacobians[3] != nullptr) {
        for (int k = 0; k < kPatternSize; ++k) jacobians[3][k] = J_a(k);
      }
      if (jacobians[4] != nullptr) {
        for (int k = 0; k < kPatternSize; ++k) jacobians[4][k] = J_b(k);
      }
    }
    return true;
  }

 private:
  // 退化/非法参数快速路径（q 非有限等）
  static bool p_cam_invalid_guard(double const* const* params) {
    for (int i = 0; i < 7; ++i) {
      if (!std::isfinite(params[0][i]) || !std::isfinite(params[1][i])) {
        return true;
      }
    }
    return false;
  }

  PyramidPtr pyr_;
  float color_[kPatternSize]{};
  Eigen::Vector3d bearing_;
  Eigen::Isometry3d T_i_c_;
  Eigen::Matrix3d R_i_c_;
  Eigen::Vector3d t_i_c_;
  double inv_sigma_{1.0};
  double fx_{0}, fy_{0}, cx_{0}, cy_{0};
};

}  // namespace superlivo_c
