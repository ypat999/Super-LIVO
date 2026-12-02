// 光度因子与 IMU 因子解析雅可比 vs 数值差分
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "super_livo_visual_c/backend/photometric_factor.hpp"
#include "super_livo_visual_c/backend/imu_factor.hpp"
#include "super_livo_visual_c/backend/se3_param.hpp"
#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/backend/sliding_window.hpp"

namespace sc = superlivo_c;

namespace {
Eigen::Matrix<double, 7, 1> randomPose(std::mt19937& rng) {
  std::normal_distribution<double> nd(0.0, 1.0);
  Eigen::Quaterniond q(1.0 + 0.05 * nd(rng), 0.05 * nd(rng), 0.05 * nd(rng),
                       0.05 * nd(rng));
  q.normalize();
  Eigen::Matrix<double, 7, 1> x;
  x << q.w(), q.x(), q.y(), q.z(), 0.2 * nd(rng), -0.3 * nd(rng), 1.5 + 0.2 * nd(rng);
  return x;
}
}  // namespace

TEST(PhotometricFactor, JacobianNumeric) {
  std::mt19937 rng(7);
  std::normal_distribution<double> nd(0.0, 1.0);
  // 构造有纹理的目标图（256×256，保证随机小扰动位姿下投影始终在界内）
  cv::Mat img(256, 256, CV_8UC1);
  for (int y = 0; y < 256; ++y) {
    for (int x = 0; x < 256; ++x) {
      img.at<uint8_t>(y, x) =
          static_cast<uint8_t>(120 + 40 * std::sin(0.15 * x) * std::cos(0.1 * y));
    }
  }
  const auto pyr = sc::Pyramid::build(img, 1);
  const sc::Pinhole cam(100.0, 100.0, 128.0, 128.0, 256, 256,
                        std::vector<double>{0.0});
  const Eigen::Isometry3d T_i_c = Eigen::Isometry3d::Identity();

  // host 点：world 系 (0.2, -0.2, 4.0)，host/target 位姿均为小扰动位姿
  const Eigen::Vector3d p_world(0.2, -0.2, 4.0);
  Eigen::Matrix<double, 7, 1> pose_h = randomPose(rng);
  const Eigen::Isometry3d T_w_h = sc::paramToIso(pose_h.data());
  const Eigen::Vector3d p_h = T_w_h.inverse() * p_world;
  const Eigen::Vector3d bearing = p_h.normalized();
  const double rho = 1.0 / p_h.norm();
  // 在 host 相机的实际投影处采样 pattern 颜色
  float color[sc::kPatternSize];
  {
    const Eigen::Isometry3d T_c_h = T_w_h.inverse();
    const Eigen::Vector3d pc = T_c_h * p_world;
    const double uh = 100.0 * pc.x() / pc.z() + 128.0;
    const double vh = 100.0 * pc.y() / pc.z() + 128.0;
    for (int k = 0; k < sc::kPatternSize; ++k) {
      pyr->sample(0, static_cast<float>(uh + sc::kPatternOffset[k][0]),
                  static_cast<float>(vh + sc::kPatternOffset[k][1]), color[k],
                  nullptr, nullptr, 0);
    }
  }

  sc::PhotometricFactor factor(pyr, color, bearing, 1.0, T_i_c, 8.0, cam.fx(),
                               cam.fy(), cam.cx(), cam.cy());
  Eigen::Matrix<double, 7, 1> pose_t = randomPose(rng);
  double rho_p = rho, a_p = 1.05, b_p = -3.0;
  double const* params[5] = {pose_t.data(), pose_h.data(), &rho_p, &a_p, &b_p};

  // 解析
  double residuals[sc::kPatternSize];
  double* jac[5];
  Eigen::Matrix<double, sc::kPatternSize, 7, Eigen::RowMajor> J0, J1;
  Eigen::Matrix<double, sc::kPatternSize, 1> J2, J3, J4;
  jac[0] = J0.data();
  jac[1] = J1.data();
  jac[2] = J2.data();
  jac[3] = J3.data();
  jac[4] = J4.data();
  ASSERT_TRUE(factor.Evaluate(params, residuals, jac));

  // 数值差分（位姿扰动经 Plus，保证切空间一致）。
  // 因子输出的是全局雅可比 J_global（对 [qw,qx,qy,qz,p]），ceres 内部用
  // J_global·P 转切空间，因此解析侧比较 J_global·P（P = se3PlusJacobian）。
  sc::SE3Param se3;
  const double eps = 1e-6;
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> P_t, P_h;
  sc::se3PlusJacobian(pose_t.data(), P_t.data());
  sc::se3PlusJacobian(pose_h.data(), P_h.data());
  auto numericPerturb = [&](int idx, double* block, int block_size, bool is_pose,
                            int dim) -> Eigen::VectorXd {
    // 存一份原值
    std::vector<double> orig(block, block + block_size);
    if (is_pose) {
      Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
      delta(dim) = eps;
      Eigen::Matrix<double, 7, 1> xp;
      se3.Plus(block, delta.data(), xp.data());
      std::copy(xp.data(), xp.data() + block_size, block);
    } else {
      block[dim] += eps;
    }
    double r2[sc::kPatternSize];
    factor.Evaluate(params, r2, nullptr);
    // 恢复
    std::copy(orig.begin(), orig.end(), block);
    Eigen::VectorXd d(sc::kPatternSize);
    for (int k = 0; k < sc::kPatternSize; ++k) d(k) = (r2[k] - residuals[k]) / eps;
    return d;
  };

  for (int dim = 0; dim < 6; ++dim) {
    const Eigen::VectorXd num = numericPerturb(0, pose_t.data(), 7, true, dim);
    const Eigen::VectorXd ana = (J0 * P_t).col(dim);
    EXPECT_LT((num - ana).norm(), 5e-4) << "pose_t dim " << dim;
  }
  for (int dim = 0; dim < 6; ++dim) {
    const Eigen::VectorXd num = numericPerturb(1, pose_h.data(), 7, true, dim);
    const Eigen::VectorXd ana = (J1 * P_h).col(dim);
    EXPECT_LT((num - ana).norm(), 5e-4) << "pose_h dim " << dim;
  }
  const Eigen::VectorXd num_rho = numericPerturb(2, &rho_p, 1, false, 0);
  EXPECT_LT((num_rho - J2).norm(), 5e-4) << "rho";
  const Eigen::VectorXd num_a = numericPerturb(3, &a_p, 1, false, 0);
  EXPECT_LT((num_a - J3).norm(), 5e-4) << "a";
  const Eigen::VectorXd num_b = numericPerturb(4, &b_p, 1, false, 0);
  EXPECT_LT((num_b - J4).norm(), 5e-4) << "b";
}

// 无噪声、状态与 IMU 完全自洽时，ImuFactor 前 9 行（白化后）应≈0。
// JacobianNumeric 只验证解析/数值一致，无法暴露符号/坐标系错误；本测试补上
// “残差在真值处为零”这一必要条件（Iteration4 IMU 残差爆炸的定位手段）。
TEST(ImuFactor, ResidualZeroOnConsistentStates) {
  const Eigen::Vector3d g_w(0.0, 0.0, -9.7946);
  const Eigen::Vector3d omega(0.20, -0.10, 0.05);   // 机体系角速度（恒定）
  const Eigen::Matrix3d R0 = sc::expR(Eigen::Vector3d(0.3, -0.2, 0.1));
  const Eigen::Vector3d a_w(0.5, -0.3, 0.2);        // 世界系加速度
  const Eigen::Vector3d v0(0.4, 0.1, -0.2);
  const Eigen::Vector3d p0(0.2, -0.5, 1.0);
  const double T = 1.0;
  auto R_of = [&](double t) { return R0 * sc::expR(omega * t); };
  auto v_of = [&](double t) { return v0 + a_w * t; };
  auto p_of = [&](double t) { return p0 + v0 * t + 0.5 * a_w * t * t; };

  std::vector<sc::ImuSample> samples;
  const double dt = 0.005;
  for (double t = 0.0; t <= T + 1e-9; t += dt) {
    sc::ImuSample s;
    s.stamp = t;
    s.gyro = omega;  // R(t) = R0 Exp(omega t) ⇒ 机体系角速度恒为 omega
    s.acc = R_of(t).transpose() * (a_w - g_w);  // 比力 f_b
    samples.push_back(s);
  }
  sc::PreintParams noise;
  noise.gyro_noise = 1e-3;
  noise.acc_noise = 1e-2;
  auto pre = std::make_shared<sc::Preintegration>(
      noise, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  pre->integrate(samples);

  Eigen::Isometry3d Ti = Eigen::Isometry3d::Identity();
  Ti.linear() = R_of(0.0);
  Ti.translation() = p_of(0.0);
  Eigen::Isometry3d Tj = Eigen::Isometry3d::Identity();
  Tj.linear() = R_of(T);
  Tj.translation() = p_of(T);
  Eigen::Matrix<double, 7, 1> xi, xj;
  sc::isoToParam(Ti, xi.data());
  sc::isoToParam(Tj, xj.data());
  Eigen::Vector3d vi = v_of(0.0), vj = v_of(T);
  Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  double const* params[8] = {xi.data(), vi.data(), zero.data(), zero.data(),
                             xj.data(), vj.data(), zero.data(), zero.data()};

  sc::ImuFactor factor(pre, g_w, noise);
  double r[15];
  ASSERT_TRUE(factor.Evaluate(params, r, nullptr));

  const Eigen::Vector3d rR = Eigen::Map<const Eigen::Vector3d>(r);
  const Eigen::Vector3d rv = Eigen::Map<const Eigen::Vector3d>(r + 3);
  const Eigen::Vector3d rp = Eigen::Map<const Eigen::Vector3d>(r + 6);
  // 白化后的量级：σ_θ≈1e-3、σ_v≈1e-2、σ_p≈6e-3（1 s）
  EXPECT_LT(rR.norm(), 5e-2) << "rR（旋转）不自洽";
  EXPECT_LT(rv.norm(), 5e-2) << "rv（速度，检查重力符号/速度系）不自洽";
  EXPECT_LT(rp.norm(), 5e-2) << "rp（位置）不自洽";
  EXPECT_LT(Eigen::Map<const Eigen::VectorXd>(r + 9, 6).norm(), 1e-9);
}

TEST(ImuFactor, JacobianNumeric) {
  std::mt19937 rng(11);
  std::normal_distribution<double> nd(0.0, 1.0);
  // 合成 IMU 序列：1 秒 @ 200Hz
  std::vector<sc::ImuSample> samples;
  for (double t = 0.0; t <= 1.0 + 1e-9; t += 0.005) {
    sc::ImuSample s;
    s.stamp = t;
    s.gyro = Eigen::Vector3d(0.1 + 0.02 * nd(rng), -0.05, 0.02);
    s.acc = Eigen::Vector3d(0.3, -0.1, 9.79);
    samples.push_back(s);
  }
  sc::PreintParams noise;
  noise.gyro_noise = 0.001;
  noise.acc_noise = 0.01;
  const Eigen::Vector3d bg0(0.01, -0.005, 0.02);
  const Eigen::Vector3d ba0(0.05, 0.0, -0.03);
  auto pre = std::make_shared<sc::Preintegration>(noise, bg0, ba0);
  pre->integrate(samples);
  const Eigen::Vector3d gravity(0.0, 0.0, -9.7946);

  sc::ImuFactor factor(pre, gravity, noise);
  Eigen::Matrix<double, 7, 1> Ti = randomPose(rng), Tj = randomPose(rng);
  Eigen::Vector3d vi(0.2, -0.1, 0.05), vj(-0.1, 0.3, 0.02);
  Eigen::Vector3d bgi = bg0 + Eigen::Vector3d(0.01, 0.02, -0.01);
  Eigen::Vector3d bai = ba0 + Eigen::Vector3d(-0.02, 0.01, 0.02);
  Eigen::Vector3d bgj = bg0 - Eigen::Vector3d(0.005, 0.01, 0.005);
  Eigen::Vector3d baj = ba0;
  double const* params[8] = {Ti.data(), vi.data(), bgi.data(), bai.data(),
                             Tj.data(), vj.data(), bgj.data(), baj.data()};

  double* jac[8];
  Eigen::Matrix<double, 15, 7, Eigen::RowMajor> J0, J4;
  Eigen::Matrix<double, 15, 3, Eigen::RowMajor> J1, J2, J3, J5, J6, J7;
  jac[0] = J0.data(); jac[1] = J1.data(); jac[2] = J2.data(); jac[3] = J3.data();
  jac[4] = J4.data(); jac[5] = J5.data(); jac[6] = J6.data(); jac[7] = J7.data();
  double residuals[15];
  ASSERT_TRUE(factor.Evaluate(params, residuals, jac));

  sc::SE3Param se3;
  // 位姿全局雅可比 J_global 经 P = se3PlusJacobian 转切空间后与数值差分比较
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> P_i, P_j;
  sc::se3PlusJacobian(Ti.data(), P_i.data());
  sc::se3PlusJacobian(Tj.data(), P_j.data());
  auto numeric = [&](int idx, double* block, int block_size, bool is_pose,
                     int dim) {
    std::vector<double> orig(block, block + block_size);
    if (is_pose) {
      Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
      delta(dim) = 1e-7;
      Eigen::Matrix<double, 7, 1> xp;
      se3.Plus(block, delta.data(), xp.data());
      std::copy(xp.data(), xp.data() + block_size, block);
    } else {
      block[dim] += 1e-7;
    }
    double r2[15];
    factor.Evaluate(params, r2, nullptr);
    std::copy(orig.begin(), orig.end(), block);
    Eigen::Matrix<double, 15, 1> d;
    for (int k = 0; k < 15; ++k) d(k) = (r2[k] - residuals[k]) / 1e-7;
    return d;
  };

  const double tol = 2e-3;
  for (int dim = 0; dim < 6; ++dim) {
    EXPECT_LT((numeric(0, Ti.data(), 7, true, dim) - (J0 * P_i).col(dim)).norm(), tol)
        << "Ti dim " << dim;
    EXPECT_LT((numeric(4, Tj.data(), 7, true, dim) - (J4 * P_j).col(dim)).norm(), tol)
        << "Tj dim " << dim;
  }
  for (int dim = 0; dim < 3; ++dim) {
    EXPECT_LT((numeric(1, vi.data(), 3, false, dim) - J1.col(dim)).norm(), tol)
        << "vi dim " << dim;
    EXPECT_LT((numeric(5, vj.data(), 3, false, dim) - J5.col(dim)).norm(), tol)
        << "vj dim " << dim;
    EXPECT_LT((numeric(2, bgi.data(), 3, false, dim) - J2.col(dim)).norm(), tol)
        << "bg_i dim " << dim;
    EXPECT_LT((numeric(3, bai.data(), 3, false, dim) - J3.col(dim)).norm(), tol)
        << "ba_i dim " << dim;
    EXPECT_LT((numeric(6, bgj.data(), 3, false, dim) - J6.col(dim)).norm(), tol)
        << "bg_j dim " << dim;
    EXPECT_LT((numeric(7, baj.data(), 3, false, dim) - J7.col(dim)).norm(), tol)
        << "ba_j dim " << dim;
  }
}
