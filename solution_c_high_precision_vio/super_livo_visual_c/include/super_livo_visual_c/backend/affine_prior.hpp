// ============================================================================
// 方案 C · 仿射亮度弱先验（a → 1，b → 0）
// ----------------------------------------------------------------------------
// 无光度标定时 (a, b) 只有图像观测约束；曝光静止时观测无信息（残差梯度为 0），
// a/b 会漂到平凡解。弱先验把它们拉回常识范围，σ_a = 0.2，σ_b = 20（灰度）。
// ============================================================================
#pragma once

#include <ceres/ceres.h>

namespace superlivo_c {

class AffinePriorFactor : public ceres::SizedCostFunction<2, 1, 1> {
 public:
  AffinePriorFactor(double sigma_a = 0.2, double sigma_b = 20.0)
      : ia_(1.0 / sigma_a), ib_(1.0 / sigma_b) {}

  bool Evaluate(double const* const* params, double* residuals,
                double** jacobians) const override {
    const double a = params[0][0];
    const double b = params[1][0];
    residuals[0] = (a - 1.0) * ia_;
    residuals[1] = b * ib_;
    if (jacobians != nullptr) {
      if (jacobians[0]) {
        jacobians[0][0] = ia_;
        jacobians[0][1] = 0.0;
      }
      if (jacobians[1]) {
        jacobians[1][0] = 0.0;
        jacobians[1][1] = ib_;
      }
    }
    return true;
  }

 private:
  double ia_, ib_;
};

}  // namespace superlivo_c
