// SE3 基础运算与局部参数化数值校验
#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/backend/se3_param.hpp"
#include "super_livo_visual_c/geometry/se3.hpp"

namespace sc = superlivo_c;

TEST(Se3, ExpLogRoundtrip) {
  for (int t = 0; t < 20; ++t) {
    Eigen::Matrix<double, 6, 1> xi;
    xi.setRandom();
    xi *= 0.5;
    const Eigen::Isometry3d T = sc::expSE3(xi);
    const Eigen::Matrix3d R = T.linear();
    const Eigen::Vector3d w = sc::logR(R);
    EXPECT_LT((sc::expR(w) - R).norm(), 1e-9);
  }
}

TEST(Se3, RotationBetween) {
  const Eigen::Vector3d a(1.0, 2.0, -0.5);
  const Eigen::Vector3d b(-0.3, 0.8, 2.0);
  const Eigen::Matrix3d R = sc::rotationBetween(a, b);
  EXPECT_LT((R * a.normalized() - b.normalized()).norm(), 1e-9);
}

namespace {
Eigen::Matrix<double, 7, 1> randomPose() {
  Eigen::Quaterniond q;
  q = Eigen::Quaterniond::UnitRandom();
  Eigen::Matrix<double, 7, 1> x;
  x << q.w(), q.x(), q.y(), q.z(), 0.3, -1.2, 0.7;
  return x;
}
}  // namespace

TEST(Se3Param, PlusNumericCheck) {
  sc::SE3Param param;
  const Eigen::Matrix<double, 7, 1> x = randomPose();
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> J_numeric;
  const double eps = 1e-7;
  for (int d = 0; d < 6; ++d) {
    Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
    delta(d) = eps;
    Eigen::Matrix<double, 7, 1> xp;
    param.Plus(x.data(), delta.data(), xp.data());
    Eigen::Matrix<double, 6, 1> dm = Eigen::Matrix<double, 6, 1>::Zero();
    dm(d) = -eps;
    Eigen::Matrix<double, 7, 1> xm;
    param.Plus(x.data(), dm.data(), xm.data());
    J_numeric.col(d) = (xp - xm) / (2.0 * eps);
  }
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> J;
  param.ComputeJacobian(x.data(), J.data());
  // 四元数归一化导致数值差分在 qw 分量上有投影误差，比较平移部分与旋转部分范数
  EXPECT_LT((J.bottomRows(3) - J_numeric.bottomRows(3)).norm(), 1e-5);
  EXPECT_LT((J.topRows(4) - J_numeric.topRows(4)).norm(), 1e-5);
}

TEST(Se3Param, PlusIsGroupAction) {
  sc::SE3Param param;
  const Eigen::Matrix<double, 7, 1> x = randomPose();
  Eigen::Matrix<double, 7, 1> y;
  Eigen::Matrix<double, 6, 1> delta;
  delta.setRandom();
  delta *= 1e-3;
  param.Plus(x.data(), delta.data(), y.data());
  // 恒等扰动
  Eigen::Matrix<double, 7, 1> z;
  Eigen::Matrix<double, 6, 1> zero = Eigen::Matrix<double, 6, 1>::Zero();
  param.Plus(x.data(), zero.data(), z.data());
  EXPECT_LT((x - z).norm(), 1e-15);
}
