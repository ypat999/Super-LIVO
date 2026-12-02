// 边缘化：① 验证 Problem::Evaluate 雅可比在切空间；② 线性小问题
// “全批求解 vs 边缘化后求解”的 keep 变量解一致。
#include <gtest/gtest.h>

#include <ceres/ceres.h>

#include <random>

#include "super_livo_visual_c/backend/marginalization.hpp"
#include "super_livo_visual_c/backend/se3_param.hpp"

namespace sc = superlivo_c;

// 简单线性残差：r = A * x - c（x 为 2 维块）
struct LinearFactor2 : public ceres::SizedCostFunction<2, 2> {
  LinearFactor2(const Eigen::Matrix2d& A, const Eigen::Vector2d& c)
      : A_(A), c_(c) {}
  bool Evaluate(double const* const* params, double* residuals,
                double** jacobians) const override {
    Eigen::Map<const Eigen::Vector2d> x(params[0]);
    Eigen::Map<Eigen::Vector2d> r(residuals);
    r = A_ * x - c_;
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> J(jacobians[0]);
      J = A_;
    }
    return true;
  }
  Eigen::Matrix2d A_;
  Eigen::Vector2d c_;
};

TEST(ProblemEvaluate, JacobianUsesTangentSpace) {
  ceres::Problem problem;
  Eigen::Quaterniond q(0.9, 0.1, 0.2, 0.3);
  q.normalize();
  double pose[7] = {q.w(), q.x(), q.y(), q.z(), 0.1, 0.2, 0.3};
  double other[2] = {0.5, -0.3};
  problem.AddParameterBlock(pose, 7, new sc::SE3Param());
  problem.AddParameterBlock(other, 2);
  // 残差：r = [t; other]（t 为 pose 平移），对 pose 切空间的平移部分雅可比 = R
  struct PullT : public ceres::SizedCostFunction<5, 7, 2> {
    bool Evaluate(double const* const* params, double* residuals,
                 double** jacobians) const override {
      for (int k = 0; k < 3; ++k) residuals[k] = params[0][4 + k];
      for (int k = 0; k < 2; ++k) residuals[3 + k] = params[1][k];
      if (jacobians) {
        if (jacobians[0]) {
          Eigen::Map<Eigen::Matrix<double, 5, 7, Eigen::RowMajor>> J(jacobians[0]);
          J.setZero();
          J.block<3, 3>(0, 4).setIdentity();
        }
        if (jacobians[1]) {
          Eigen::Map<Eigen::Matrix<double, 5, 2, Eigen::RowMajor>> J(jacobians[1]);
          J.setZero();
          J.block<2, 2>(3, 0).setIdentity();
        }
      }
      return true;
    }
  };
  problem.AddResidualBlock(new PullT(), nullptr, pose, other);

  ceres::Problem::EvaluateOptions opts;
  std::vector<double*> blocks = {pose, other};
  opts.parameter_blocks = blocks;
  double cost;
  std::vector<double> residuals;
  ceres::CRSMatrix jacobian_crs;
  ASSERT_TRUE(problem.Evaluate(opts, &cost, &residuals, nullptr, &jacobian_crs));
  // 5 行残差 × (6 切空间 + 2) = 40
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(5, 8);
  for (int r = 0; r < 5; ++r) {
    for (int k = jacobian_crs.rows[r]; k < jacobian_crs.rows[r + 1]; ++k) {
      J(r, jacobian_crs.cols[k]) = jacobian_crs.values[k];
    }
  }
  const Eigen::Matrix3d R = q.toRotationMatrix();
  // pose 切空间列 3-5 = δp（体坐标），J = R
  EXPECT_LT((J.block<3, 3>(0, 3) - R).norm(), 1e-9);
  // 其余 pose 切空间列（δθ）为 0
  EXPECT_LT((J.block<3, 3>(0, 0)).norm(), 1e-9);
}

TEST(Marginalization, MatchesFullBatch) {
  // 线性系统：x_m ∈ R²（被边缘化），x_k ∈ R²（保留）
  // 残差：r1 = A1 x_m - b1（仅 marg），r2 = A2 x_m + A3 x_k - b2（耦合）
  std::mt19937 rng(5);
  std::normal_distribution<double> nd(0.0, 1.0);
  auto randM = [&](int r, int c) {
    Eigen::MatrixXd m(r, c);
    for (int i = 0; i < r; ++i) {
      for (int j = 0; j < c; ++j) m(i, j) = nd(rng);
    }
    return m;
  };
  Eigen::Matrix2d A1 = randM(2, 2) * 2.0;
  Eigen::Vector2d b1(0.3, -0.7);
  Eigen::Matrix2d A2 = randM(2, 2);
  Eigen::Matrix2d A3 = randM(2, 2) * 3.0;
  Eigen::Vector2d b2(1.0, 2.0);

  // ---- 全批求解 ----
  double xm[2] = {0.0, 0.0}, xk[2] = {0.0, 0.0};
  {
    ceres::Problem p;
    auto r1 = p.AddResidualBlock(new LinearFactor2(A1, b1), nullptr, xm);
    (void)r1;
    struct Coupled : public ceres::SizedCostFunction<2, 2, 2> {
      Coupled(const Eigen::Matrix2d& A2, const Eigen::Matrix2d& A3,
              const Eigen::Vector2d& b)
          : A2_(A2), A3_(A3), b_(b) {}
      bool Evaluate(double const* const* params, double* residuals,
                    double** jacobians) const override {
        Eigen::Map<const Eigen::Vector2d> m(params[0]), k(params[1]);
        Eigen::Map<Eigen::Vector2d> r(residuals);
        r = A2_ * m + A3_ * k - b_;
        if (jacobians) {
          if (jacobians[0]) {
            Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> J(jacobians[0]);
            J = A2_;
          }
          if (jacobians[1]) {
            Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> J(jacobians[1]);
            J = A3_;
          }
        }
        return true;
      }
      Eigen::Matrix2d A2_, A3_;
      Eigen::Vector2d b_;
    };
    p.AddResidualBlock(new Coupled(A2, A3, b2), nullptr, xm, xk);
    ceres::Solver::Options so;
    so.linear_solver_type = ceres::DENSE_QR;
    so.max_num_iterations = 50;
    ceres::Solver::Summary s;
    ceres::Solve(so, &p, &s);
    ASSERT_TRUE(s.IsSolutionUsable());
  }

  // ---- 边缘化求解 ----
  double xm2[2] = {0.0, 0.0}, xk2[2] = {0.0, 0.0};
  std::shared_ptr<sc::PriorData> prior;
  {
    ceres::Problem p;
    p.AddParameterBlock(xm2, 2);
    p.AddParameterBlock(xk2, 2);
    auto rid1 = p.AddResidualBlock(new LinearFactor2(A1, b1), nullptr, xm2);
    struct Coupled : public ceres::SizedCostFunction<2, 2, 2> {
      Coupled(const Eigen::Matrix2d& A2, const Eigen::Matrix2d& A3,
              const Eigen::Vector2d& b)
          : A2_(A2), A3_(A3), b_(b) {}
      bool Evaluate(double const* const* params, double* residuals,
                    double** jacobians) const override {
        Eigen::Map<const Eigen::Vector2d> m(params[0]), k(params[1]);
        Eigen::Map<Eigen::Vector2d> r(residuals);
        r = A2_ * m + A3_ * k - b_;
        if (jacobians) {
          if (jacobians[0]) {
            Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> J(jacobians[0]);
            J = A2_;
          }
          if (jacobians[1]) {
            Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> J(jacobians[1]);
            J = A3_;
          }
        }
        return true;
      }
      Eigen::Matrix2d A2_, A3_;
      Eigen::Vector2d b_;
    };
    auto rid = p.AddResidualBlock(new Coupled(A2, A3, b2), nullptr, xm2, xk2);

    sc::Marginalizer::Input in;
    // 边缘化必须同时包含 r1 与 r2 两个残差块（r1 携带 xm 的独立信息）
    in.problem = &p;
    in.residual_ids = {rid1, rid};
    in.marg_blocks = {{xm2, 2, 2, false}};
    in.keep_blocks = {{xk2, 2, 2, false}};
    prior = sc::Marginalizer::marginalize(in);
    ASSERT_TRUE(prior->valid);
    ASSERT_EQ(prior->H.rows(), 2);
    ASSERT_EQ(prior->blocks.size(), static_cast<size_t>(1));

    // 用先验求解 xk
    ceres::Problem p2;
    p2.AddParameterBlock(xk2, 2);
    std::vector<double*> prior_ptrs = {xk2};
    p2.AddResidualBlock(new sc::MarginalizationPriorFactor(prior), nullptr,
                        prior_ptrs);
    ceres::Solver::Options so;
    so.max_num_iterations = 50;
    ceres::Solver::Summary s;
    ceres::Solve(so, &p2, &s);
    ASSERT_TRUE(s.IsSolutionUsable());
  }

  EXPECT_NEAR(xk2[0], xk[0], 1e-3);
  EXPECT_NEAR(xk2[1], xk[1], 1e-3);
}

TEST(PriorData, DropBlockRemovesRowCol) {
  sc::PriorData d;
  double a[1] = {1.0}, b[1] = {2.0}, c[1] = {3.0};
  d.blocks = {{a, 1, 1, false}, {b, 1, 1, false}, {c, 1, 1, false}};
  d.x0.resize(3);
  d.x0 << 0.0, 0.0, 0.0;
  d.b.resize(3);
  d.b << 1.0, 2.0, 3.0;
  d.H.resize(3, 3);
  d.H << 4.0, 1.0, 0.5, 1.0, 3.0, 0.2, 0.5, 0.2, 2.0;
  d.dropBlock(b);
  ASSERT_EQ(d.blocks.size(), static_cast<size_t>(2));
  ASSERT_EQ(d.H.rows(), 2);
  Eigen::Matrix2d expected;
  expected << 4.0, 0.5, 0.5, 2.0;
  EXPECT_LT((d.H - expected).norm(), 1e-12);
  EXPECT_EQ(d.b(0), 1.0);
  EXPECT_EQ(d.b(1), 3.0);
}

// 回归：pose 块 global=7 / tangent=6，x0 存全局维、H/b 存切空间维。
// 退役地标（1 维块）时必须只裁掉它在 x0/H/b 中对应的那 1 维，其余原样保留；
// 历史实现在此处按 tangent 步长推进 x0，导致越界写（malloc invalid size）。
TEST(PriorData, DropBlockKeepsPoseGlobalLayout) {
  sc::PriorData d;
  double pose[7] = {1.0, 0.0, 0.0, 0.0, 0.1, 0.2, 0.3};
  double rho[1] = {2.0};
  d.blocks = {{pose, 7, 6, true}, {rho, 1, 1, false}};
  // x0：pose 7 维（全局） + rho 1 维 = 8
  d.x0.resize(8);
  for (int i = 0; i < 7; ++i) d.x0(i) = 10.0 + i;
  d.x0(7) = 20.0;
  // H/b：pose 6 维（切空间） + rho 1 维 = 7
  d.H = Eigen::MatrixXd::Zero(7, 7);
  for (int i = 0; i < 7; ++i) d.H(i, i) = 1.0 + i;
  d.b.resize(7);
  for (int i = 0; i < 7; ++i) d.b(i) = 100.0 + i;

  d.dropBlock(rho);
  ASSERT_EQ(d.blocks.size(), static_cast<size_t>(1));
  ASSERT_EQ(d.x0.size(), 7);  // 8 − rho 的 1 维（pose 的 7 维全保留）
  ASSERT_EQ(d.H.rows(), 6);
  ASSERT_EQ(d.b.size(), 6);
  for (int i = 0; i < 7; ++i) EXPECT_EQ(d.x0(i), 10.0 + i);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(d.b(i), 100.0 + i);
    EXPECT_EQ(d.H(i, i), 1.0 + i);
  }
}
