// ============================================================================
// 方案 C · 边缘化（Schur 消元 → 先验因子）
// ----------------------------------------------------------------------------
// KF 出窗时：把所有触及待删变量的残差在当前线性化点 linearize（经临时
// ceres::Problem::Evaluate，雅可比自动落在局部参数化切空间），组装 H/b 后
// Schur 消去 marg 变量，得到 keep 变量上的先验信息 (H', b', x0)。
// 先验因子：r = L·(x ⊖ x0) + L⁻ᵀ·b'，雅可比 = L（一阶近似，SVO 同款做法）。
// ⊖ 采用与局部参数化一致的切空间误差：
//   pose: e_θ = R0ᵀ·logR(R·R0ᵀ)（沿 x0⊕δ 流形恒等于 δθ，de/dδ = I）
//         e_p = R0ᵀ (p − p0)
//   其余: x − x0
// ============================================================================
#pragma once

#include <ceres/ceres.h>

#include <memory>
#include <mutex>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>

#include "super_livo_visual_c/geometry/se3.hpp"

namespace superlivo_c {

struct MargBlock {
  const double* ptr{nullptr};
  int global_size{0};
  int tangent_size{0};
  bool is_pose{false};
};

struct PriorData {
  bool valid{false};
  std::vector<MargBlock> blocks;  // keep 变量（顺序即 H 的行列顺序）
  Eigen::VectorXd x0;             // keep 变量当前值（全局维拼接）
  Eigen::MatrixXd H;              // 先验信息（切空间，已做特征值抬升）
  Eigen::VectorXd b;              // 先验线性项
  int tangentOfBlock(size_t i, int* start) const {
    int s = 0;
    for (size_t k = 0; k < i; ++k) s += blocks[k].tangent_size;
    *start = s;
    return blocks[i].tangent_size;
  }
  /// 变量提前退役（如地标 retire）时去掉其行列并重新白化。
  void dropBlock(const double* ptr);
};

class MarginalizationPriorFactor : public ceres::DynamicCostFunction {
 public:
  explicit MarginalizationPriorFactor(std::shared_ptr<const PriorData> data);

  bool Evaluate(double const* const* params, double* residuals,
                double** jacobians) const override;

 private:
  std::shared_ptr<const PriorData> data_;
  mutable std::mutex mtx_;
  mutable Eigen::LLT<Eigen::MatrixXd> llt_cache_;
  mutable bool llt_ready_{false};
};

/// 边缘化构建器：在准备好的临时 Problem 上执行 Schur 消元。
class Marginalizer {
 public:
  struct Input {
    ceres::Problem* problem{nullptr};         // 只含触及 marg 变量的残差
    std::vector<ceres::ResidualBlockId> residual_ids;
    std::vector<MargBlock> marg_blocks;       // 待消去变量（指针）
    std::vector<MargBlock> keep_blocks;       // 保留变量（指针）
  };

  /// 返回先验数据；失败（病态/空）返回 valid=false。
  static std::shared_ptr<PriorData> marginalize(const Input& in);
};

}  // namespace superlivo_c
