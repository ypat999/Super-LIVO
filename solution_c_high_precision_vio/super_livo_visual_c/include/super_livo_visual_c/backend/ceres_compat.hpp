// ============================================================================
// 方案 C · Ceres 版本兼容层
// ----------------------------------------------------------------------------
// Ubuntu 22.04 (jammy) 的 libceres-dev 是 2.0.x：只有 LocalParameterization，
// 没有 Manifold（2.1+ 才引入）。本头文件统一两套 API：
//   * compat::Param —— 参数化基类别名
//   * compat::setParam(problem, ptr, param) —— 挂载函数
// 具体参数化类（如 SE3Param）同时实现 Plus / ComputeJacobian / PlusJacobian，
// 两个版本下都能编译（2.0 用 ComputeJacobian，2.1+ 用 PlusJacobian）。
// ============================================================================
#pragma once

#include <ceres/ceres.h>
#include <ceres/version.h>

namespace superlivo_c {
namespace compat {

#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
using Param = ceres::Manifold;
inline void setParam(ceres::Problem& problem, double* x, Param* param) {
  problem.SetManifold(x, param);
}
inline constexpr bool kHasManifold = true;
#else
using Param = ceres::LocalParameterization;
inline void setParam(ceres::Problem& problem, double* x, Param* param) {
  problem.SetParameterization(x, param);
}
inline constexpr bool kHasManifold = false;
#endif

}  // namespace compat
}  // namespace superlivo_c
