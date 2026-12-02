// IMU 预积分：恒定 bias 对比暴力积分、bias 雅可比数值校验、协方差 Monte-Carlo
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "super_livo_visual_c/imu/preintegration.hpp"

namespace sc = superlivo_c;
using namespace sc;

namespace {

std::vector<ImuSample> makeSamples(double dt, double gyro_mag, double acc_mag,
                                   double duration = 1.0) {
  std::vector<ImuSample> out;
  for (double t = 0.0; t <= duration + 1e-9; t += dt) {
    ImuSample s;
    s.stamp = t;
    s.gyro = Eigen::Vector3d(0.1 * gyro_mag, gyro_mag, -0.05 * gyro_mag);
    s.acc = Eigen::Vector3d(acc_mag, 0.2 * acc_mag, 9.8);
    out.push_back(s);
  }
  return out;
}

Eigen::Vector3d preCol(const Eigen::Matrix3d& m, int d) { return m.col(d); }

}  // namespace

TEST(Preintegration, MatchesBruteForceAt1kHz) {
  const auto samples = makeSamples(0.001, 0.5, 1.5);
  sc::Preintegration pre(sc::PreintParams(), Eigen::Vector3d(0.01, 0.0, -0.02),
                         Eigen::Vector3d(0.1, 0.0, 0.05));
  pre.integrate(samples);
  // 暴力积分（相同离散格式）
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  for (size_t k = 0; k + 1 < samples.size(); ++k) {
    const double dt = samples[k + 1].stamp - samples[k].stamp;
    p += v * dt + 0.5 * R * (samples[k].acc - Eigen::Vector3d(0.1, 0.0, 0.05)) * dt * dt;
    v += R * (samples[k].acc - Eigen::Vector3d(0.1, 0.0, 0.05)) * dt;
    R = R * sc::expR((samples[k].gyro - Eigen::Vector3d(0.01, 0.0, -0.02)) * dt);
  }
  EXPECT_LT((pre.dR - R).norm(), 1e-6);
  EXPECT_LT((pre.dv - v).norm(), 1e-4);
  EXPECT_LT((pre.dp - p).norm(), 1e-4);
}

TEST(Preintegration, BiasJacobiansNumeric) {
  const auto samples = makeSamples(0.005, 0.8, 2.0);
  const Eigen::Vector3d bg(0.01, -0.02, 0.03);
  const Eigen::Vector3d ba(0.1, -0.05, 0.2);
  sc::PreintParams params;
  sc::Preintegration base(params, bg, ba);
  base.integrate(samples);
  const double eps = 1e-5;
  for (int d = 0; d < 3; ++d) {
    // ΔR wrt bg（右扰动雅可比 Jr_bg：ΔR(b) ≈ ΔR exp(J δbg)）
    Eigen::Vector3d bgp = bg, bgm = bg;
    bgp(d) += eps;
    bgm(d) -= eps;
    sc::Preintegration pp(params, bgp, ba), pm(params, bgm, ba);
    pp.integrate(samples);
    pm.integrate(samples);
    const Eigen::Vector3d rplus = sc::logR(base.dR.transpose() * pp.dR);
    const Eigen::Vector3d rminus = sc::logR(base.dR.transpose() * pm.dR);
    const Eigen::Vector3d numeric = (rplus - rminus) / (2.0 * eps);
    EXPECT_LT((preCol(base.Jr_bg, d) - numeric).norm(), 5e-3)
        << "Jr_bg col " << d;
    // Δv wrt ba
    Eigen::Vector3d bap = ba, bam = ba;
    bap(d) += eps;
    bam(d) -= eps;
    sc::Preintegration vp(params, bg, bap), vm(params, bg, bam);
    vp.integrate(samples);
    vm.integrate(samples);
    const Eigen::Vector3d nv = (vp.dv - vm.dv) / (2.0 * eps);
    EXPECT_LT((preCol(base.Jv_ba, d) - nv).norm(), 5e-3) << "Jv_ba col " << d;
    // Δp wrt bg
    sc::Preintegration ppg(params, bgp, ba), pgm(params, bgm, ba);
    ppg.integrate(samples);
    pgm.integrate(samples);
    const Eigen::Vector3d np = (ppg.dp - pgm.dp) / (2.0 * eps);
    EXPECT_LT((preCol(base.Jp_bg, d) - np).norm(), 5e-3) << "Jp_bg col " << d;
  }
}

TEST(Preintegration, CovarianceMonteCarlo) {
  sc::PreintParams params;
  params.gyro_noise = 0.01;
  params.acc_noise = 0.05;
  const auto samples = makeSamples(0.005, 0.3, 0.5);
  sc::Preintegration pre(params, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  pre.integrate(samples);
  pre.cov = 0.5 * (pre.cov + pre.cov.transpose());

  std::mt19937 rng(42);
  const int n = 3000;
  Eigen::Matrix<double, 9, 9> acc_cov = Eigen::Matrix<double, 9, 9>::Zero();
  Eigen::Matrix<double, 9, 1> mean = Eigen::Matrix<double, 9, 1>::Zero();
  std::normal_distribution<double> nd(0.0, 1.0);
  std::vector<std::vector<ImuSample>> noisy(n, samples);
  for (int k = 0; k < n; ++k) {
    for (auto& s : noisy[k]) {
      // 连续时间噪声密度 σ：单样本测量噪声 std = σ/√dt，
      // 这样每步角度/速度误差方差 = σ²·dt，与协方差传播口径一致
      s.gyro += Eigen::Vector3d(nd(rng), nd(rng), nd(rng)) * params.gyro_noise / std::sqrt(0.005);
      s.acc += Eigen::Vector3d(nd(rng), nd(rng), nd(rng)) * params.acc_noise / std::sqrt(0.005);
    }
  }
  std::vector<Eigen::Matrix<double, 9, 1>> outs(n);
  for (int k = 0; k < n; ++k) {
    sc::Preintegration p(params, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    p.integrate(noisy[k]);
    Eigen::Matrix<double, 9, 1> o;
    o << sc::logR(p.dR), p.dv, p.dp;
    outs[k] = o;
    mean += o;
  }
  mean /= n;
  for (int k = 0; k < n; ++k) {
    const Eigen::Matrix<double, 9, 1> d = outs[k] - mean;
    acc_cov += d * d.transpose();
  }
  acc_cov /= (n - 1);
  // 对角相对误差 < 25%（3000 样本 3σ ≈ 5.5%，留裕量）
  for (int k = 0; k < 9; ++k) {
    const double expected = pre.cov(k, k);
    const double got = acc_cov(k, k);
    if (expected < 1e-14) continue;
    EXPECT_NEAR(got / expected, 1.0, 0.25) << "cov diag " << k;
  }
}

TEST(Preintegration, RelinearizeMatchesDirect) {
  const auto samples = makeSamples(0.005, 0.4, 1.0);
  const Eigen::Vector3d bg1(0.0, 0.0, 0.0);
  const Eigen::Vector3d bg2(0.05, -0.03, 0.02);
  const Eigen::Vector3d ba(0.1, 0.0, 0.1);
  sc::PreintParams params;
  sc::Preintegration a(params, bg1, ba);
  a.integrate(samples);
  // 一阶更新到 bg2
  a.applyBiasUpdate(bg2, ba);
  // 直接以 bg2 积分
  sc::Preintegration b(params, bg2, ba);
  b.integrate(samples);
  // Δv/Δp 一阶误差应很小（Δbg = 0.06 rad/s）
  EXPECT_LT((a.dv - b.dv).norm(), 0.02);
  EXPECT_LT((a.dp - b.dp).norm(), 0.02);
}
