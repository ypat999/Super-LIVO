// ============================================================================
// 方案 C · DirectTracker 合成收敛测试
// ----------------------------------------------------------------------------
// 多频正弦纹理图 + 已知位姿真值逆向重投影生成当前帧，验证：
//   1. 从带扰动的初值出发 GN 能收敛到真值位姿（多层金字塔）
//   2. 内点数充足、光度残差小
//   3. 仿射曝光参数在 a=0.8 场景下能被吸收
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <opencv2/imgproc.hpp>
#include <random>
#include <vector>

#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/direct_tracker.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/geometry/se3.hpp"

using namespace superlivo_c;

namespace {

// 多频正弦叠加的平滑纹理（幅值受控不饱和，灰度约 32..224）
cv::Mat makeTexture(int w, int h, uint64_t seed) {
  cv::Mat img(h, w, CV_32FC1);
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> amp(3.0, 6.0);
  std::uniform_real_distribution<double> ax(2.0 / w, 20.0 / w);
  std::uniform_real_distribution<double> ay(2.0 / h, 20.0 / h);
  std::uniform_real_distribution<double> ph(0.0, 2.0 * M_PI);
  struct Wave {
    double ax, ay, p1, p2, a;
  };
  std::vector<Wave> waves;
  for (int i = 0; i < 20; ++i) {
    waves.push_back({ax(rng), ay(rng), ph(rng), ph(rng), amp(rng)});
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      double v = 128.0;
      for (const auto& wv : waves) {
        v += wv.a * std::sin(2.0 * M_PI * (wv.ax * x + wv.p1)) *
             std::cos(2.0 * M_PI * (wv.ay * y + wv.p2));
      }
      img.at<float>(y, x) = static_cast<float>(v);
    }
  }
  cv::Mat out;
  img.convertTo(out, CV_8U);
  return out;
}

// 用真值位姿把参考图重投影成当前图（z 平面深度，全图有效，光度严格一致）
cv::Mat warpToCurrent(const cv::Mat& ref, const Pinhole& cam,
                      const Eigen::Isometry3d& T_w_c_cur, double plane_z) {
  const Eigen::Isometry3d T_c_w = T_w_c_cur.inverse();
  cv::Mat map1(ref.size(), CV_32FC1), map2(ref.size(), CV_32FC1);
  for (int y = 0; y < ref.rows; ++y) {
    for (int x = 0; x < ref.cols; ++x) {
      const Eigen::Vector3d d_cur =
          cam.unprojectNormalized(static_cast<double>(x), static_cast<double>(y));
      const Eigen::Vector3d p_cur = d_cur * (plane_z / d_cur.z());
      const Eigen::Vector3d p_w = T_w_c_cur * p_cur;
      const Eigen::Vector2d uv = cam.project(p_w);
      map1.at<float>(y, x) = static_cast<float>(uv.x());
      map2.at<float>(y, x) = static_cast<float>(uv.y());
    }
  }
  cv::Mat cur;
  cv::remap(ref, cur, map1, map2, cv::INTER_LINEAR, cv::BORDER_REFLECT101);
  return cur;
}

Pinhole makeCam() {
  // 零畸变，内参与 visual_c_params.yaml 一致
  return Pinhole(646.78472, 646.65775, 313.456795, 261.399612, 640, 512,
                 std::vector<double>{});
}

std::vector<DirectTracker::TrackPoint> makePoints(const cv::Mat& ref,
                                                  const PyramidPtr& ref_pyr,
                                                  const Pinhole& cam,
                                                  double plane_z, int n,
                                                  uint64_t seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(40.0, ref.cols - 40.0);
  std::uniform_real_distribution<double> uy(30.0, ref.rows - 30.0);
  std::vector<DirectTracker::TrackPoint> pts;
  for (int i = 0; i < n; ++i) {
    const double u = ux(rng), v = uy(rng);
    const Eigen::Vector3d d =
        cam.unprojectNormalized(u, v);
    const Eigen::Vector3d p_cam = d * (plane_z / d.z());
    DirectTracker::TrackPoint tp;
    tp.T_w_c = Eigen::Isometry3d::Identity();  // host = 参考帧
    tp.bearing = d;
    tp.rho = 1.0 / p_cam.norm();
    tp.uv_ref = Eigen::Vector2d(u, v);
    for (int k = 0; k < kPatternSize; ++k) {
      float val;
      if (!ref_pyr->sample(0, static_cast<float>(u + kPatternOffset[k][0]),
                           static_cast<float>(v + kPatternOffset[k][1]), val,
                           nullptr, nullptr, 0)) {
        val = 0.f;
      }
      tp.color[k] = val;
    }
    pts.push_back(tp);
  }
  return pts;
}

double rotErr(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  const Eigen::Matrix3d R = a.linear().transpose() * b.linear();
  const double c = (R.trace() - 1.0) / 2.0;
  return std::acos(std::max(-1.0, std::min(1.0, c)));
}

}  // namespace

TEST(DirectTracker, ConvergesFromPerturbedInit) {
  const Pinhole cam = makeCam();
  const cv::Mat ref = makeTexture(640, 512, 42);
  const auto ref_pyr = Pyramid::build(ref, 4);
  const double plane_z = 4.0;
  auto pts = makePoints(ref, ref_pyr, cam, plane_z, 200, 7);

  // 真值：小旋转 + 小平移
  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.linear() =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitX()).toRotationMatrix();
  T_true.translation() = Eigen::Vector3d(0.08, -0.04, 0.0);

  const cv::Mat cur = warpToCurrent(ref, cam, T_true, plane_z);
  const auto cur_pyr = Pyramid::build(cur, 4);

  // 初值：真值上加扰动（约 1° / 2cm）
  Eigen::Isometry3d T_init = T_true * expSE3(
      (Eigen::Matrix<double, 6, 1>() << 0.01, -0.008, 0.005, 0.02, -0.015,
       0.01).finished());

  TrackerOptions opt;
  opt.outlier_photo_ssd = 400.0;  // 与实测校准后的配置一致
  DirectTracker tracker(cam, opt);

  const TrackResult tr = tracker.track(pts, cur_pyr, T_init, 1.0, 0.0);
  EXPECT_LT(rotErr(tr.T_w_c, T_true), 0.01)
      << "旋转误差 " << rotErr(tr.T_w_c, T_true)
      << " 平移误差 "
      << (tr.T_w_c.translation() - T_true.translation()).norm()
      << " dbg: behind=" << tr.dbg_behind << " oob=" << tr.dbg_oob
      << " photo=" << tr.dbg_photo << " used0=" << tr.dbg_used0
      << " dx0=" << tr.dbg_dx0 << " r0=" << tr.dbg_r0;
  ASSERT_TRUE(tr.ok) << "track 失败：inliers=" << tr.inliers;
  EXPECT_GT(tr.inliers, 150) << "inliers=" << tr.inliers;
  EXPECT_LT(rotErr(tr.T_w_c, T_true), 0.005)
      << "旋转误差 " << rotErr(tr.T_w_c, T_true) << " rad";
  EXPECT_LT((tr.T_w_c.translation() - T_true.translation()).norm(), 0.02)
      << "平移误差 "
      << (tr.T_w_c.translation() - T_true.translation()).norm() << " m";
}

TEST(DirectTracker, AbsorbsExposureAffine) {
  const Pinhole cam = makeCam();
  const cv::Mat ref = makeTexture(640, 512, 43);
  const auto ref_pyr = Pyramid::build(ref, 4);
  const double plane_z = 4.0;
  auto pts = makePoints(ref, ref_pyr, cam, plane_z, 200, 11);

  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.linear() =
      Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitX()).toRotationMatrix();
  T_true.translation() = Eigen::Vector3d(0.05, 0.03, 0.0);

  cv::Mat cur = warpToCurrent(ref, cam, T_true, plane_z);
  // 仿真曝光变化：I' = 0.8*I + 15（对应 a=0.8, b=15）
  cur.convertTo(cur, CV_8U, 0.8, 15.0);
  const auto cur_pyr = Pyramid::build(cur, 4);

  Eigen::Isometry3d T_init = T_true * expSE3(
      (Eigen::Matrix<double, 6, 1>() << 0.008, 0.006, -0.004, -0.015, 0.01,
       -0.008).finished());

  TrackerOptions opt;
  opt.outlier_photo_ssd = 400.0;
  DirectTracker tracker(cam, opt);

  const TrackResult tr = tracker.track(pts, cur_pyr, T_init, 1.0, 0.0);
  ASSERT_TRUE(tr.ok) << "track 失败：inliers=" << tr.inliers;
  EXPECT_GT(tr.inliers, 120);
  EXPECT_LT(rotErr(tr.T_w_c, T_true), 0.005);
  EXPECT_LT((tr.T_w_c.translation() - T_true.translation()).norm(), 0.02);
  // 仿射参数应接近真值（I_cur = 0.8*I_ref + 15）
  EXPECT_NEAR(tr.a, 0.8, 0.2);
  EXPECT_NEAR(tr.b, 15.0, 12.0);
}
