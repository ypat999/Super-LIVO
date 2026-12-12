#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "super_livo_visual_c/map/stereo_depth.hpp"

namespace superlivo_c {
namespace {

constexpr int kWidth = 320;
constexpr int kHeight = 240;
constexpr double kBaseline = 0.15;

Pinhole makeCam() {
  return Pinhole(300.0, 300.0, 160.0, 120.0, kWidth, kHeight,
                 std::vector<double>{});
}

cv::Mat makeTexture() {
  cv::Mat texture(kHeight, kWidth, CV_8UC1);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      const double v =
          128.0 + 32.0 * std::sin(x * 0.21) * std::cos(y * 0.17) +
          12.0 * std::sin((x + y) * 0.11) + 8.0 * std::cos((x - 2 * y) * 0.09);
      texture.at<uchar>(y, x) = static_cast<uchar>(std::clamp(v, 0.0, 255.0));
    }
  }
  return texture;
}

// Render the reference from the new image using the same unit-bearing/rho
// convention as searchDepth. T_w_c_new=I and T_w_c_ref=Translate(baseline,0,0).
PyramidPtr makeReference(const Pinhole& cam, const cv::Mat& new_image,
                         double rho) {
  cv::Mat map1(new_image.size(), CV_32FC1);
  cv::Mat map2(new_image.size(), CV_32FC1);
  const double fx = cam.fx();
  for (int v = 0; v < kHeight; ++v) {
    for (int u0 = 0; u0 < kWidth; ++u0) {
      double u = static_cast<double>(u0);
      for (int it = 0; it < 8; ++it) {
        const Eigen::Vector3d ray = cam.unprojectNormalized(u, v);
        const double z_new = ray.z() / rho;
        u = u0 + fx * kBaseline / z_new;
      }
      map1.at<float>(v, u0) = static_cast<float>(u);
      map2.at<float>(v, u0) = static_cast<float>(v);
    }
  }
  cv::Mat reference;
  cv::remap(new_image, reference, map1, map2, cv::INTER_LINEAR,
            cv::BORDER_CONSTANT, cv::Scalar(0));
  return Pyramid::build(reference, 1);
}

SelectedPoint centerPoint(const PyramidPtr& new_pyr) {
  SelectedPoint p;
  p.uv = Eigen::Vector2d(160.0, 120.0);
  for (int j = 0; j < kPatternSize; ++j) {
    float value = 0.0f;
    EXPECT_TRUE(new_pyr->sample(
        0, static_cast<float>(p.uv.x() + kPatternOffset[j][0]),
        static_cast<float>(p.uv.y() + kPatternOffset[j][1]), value, nullptr,
        nullptr, 0));
    p.color[j] = value;
  }
  return p;
}

struct Fixture {
  Pinhole cam = makeCam();
  StereoDepthOptions opt = [] {
    StereoDepthOptions o;
    o.min_depth = 0.4;
    o.max_depth = 20.0;
    o.accept_err = 14.0;
    o.n_hypotheses = 256;
    return o;
  }();
  Eigen::Isometry3d T_ref = [] {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.translation().x() = kBaseline;
    return t;
  }();
  Eigen::Isometry3d T_new = Eigen::Isometry3d::Identity();
  cv::Mat image = makeTexture();
  PyramidPtr new_pyr = Pyramid::build(image, 1);
  SelectedPoint point = centerPoint(new_pyr);
  double rho_min = 1.0 / opt.max_depth;
  double rho_max = 1.0 / opt.min_depth;
  double step = (rho_max - rho_min) / (opt.n_hypotheses - 1);
  // Exactly on the exhaustive grid and away from the 5% boundary guard.
  double rho_true = rho_min + 40.0 * step;
  PyramidPtr ref_pyr = makeReference(cam, image, rho_true);
};

TEST(ExternalMetricGate, AcceptsOnlyFiniteZWithinStereoRange) {
  StereoDepthOptions opt;
  opt.min_depth = 0.4;
  opt.max_depth = 30.0;

  const auto good = checkExternalMetricDepth(5.0, 0.25, 1.0, opt);
  EXPECT_TRUE(good.valid);
  EXPECT_TRUE(good.in_range);
  EXPECT_DOUBLE_EQ(good.rho, 0.2);
  const double oblique_ray_z = std::sqrt(300.0 * 300.0 /
      (300.0 * 300.0 + 80.0 * 80.0 + 60.0 * 60.0));
  const auto oblique = checkExternalMetricDepth(
      5.0, 0.25, oblique_ray_z, opt);
  EXPECT_TRUE(oblique.valid);
  EXPECT_NEAR(oblique.rho, oblique_ray_z / 5.0, 1e-15);
  const Eigen::Vector3d oblique_point =
      Eigen::Vector3d(80.0 / 300.0, 60.0 / 300.0, 1.0) *
      (oblique_ray_z / oblique.rho);
  EXPECT_NEAR(oblique_point.z(), 5.0, 1e-12);
  EXPECT_FALSE(checkExternalMetricDepth(5.0, 0.0, 0.0, opt).valid);

  for (const double z : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity(), 0.0, -1.0,
                         0.399, 30.01}) {
    const auto bad = checkExternalMetricDepth(z, 0.25, 1.0, opt);
    EXPECT_FALSE(bad.valid) << "z=" << z;
    EXPECT_EQ(bad.rho, 0.0) << "z=" << z;
  }
  EXPECT_TRUE(checkExternalMetricDepth(opt.min_depth, 0.0, 1.0, opt).valid);
  EXPECT_TRUE(checkExternalMetricDepth(opt.max_depth, 0.0, 1.0, opt).valid);
}

TEST(ExternalRef0Policy, DisabledOrUnalignedNeverQueriesAndLegacyIsIdentical) {
  Fixture f;
  double expected_rho = 0.0, expected_q = 0.0, expected_err = 0.0;
  ASSERT_TRUE(searchDepth(f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point,
                          expected_rho, expected_q, &expected_err));

  int calls = 0;
  ExternalDepthCallback cb = [&](double, const Eigen::Vector2d&, double& z,
                                 double&) {
    ++calls;
    z = 1.0 / f.rho_true;
    return true;
  };

  const struct Case {
    bool vio;
    bool enabled;
    bool with_callback;
  } cases[] = {{false, true, true}, {true, false, true},
               {true, true, false}, {false, false, false}};
  for (const auto& c : cases) {
    double rho = -1.0, q = -1.0, err = -1.0;
    const Ref0DepthResult r = initializeRef0Depth(
        f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point, 123.5, c.vio,
        c.enabled, c.with_callback ? cb : ExternalDepthCallback{}, rho, q, err);
    EXPECT_EQ(calls, 0);
    EXPECT_FALSE(r.query_called);
    EXPECT_TRUE(r.legacy_search_called);
    EXPECT_TRUE(r.initialized);
    EXPECT_FALSE(r.fallback_success);
    EXPECT_DOUBLE_EQ(rho, expected_rho);
    EXPECT_DOUBLE_EQ(q, expected_q);
    EXPECT_DOUBLE_EQ(err, expected_err);
  }
}

TEST(ExternalRef0Policy, ValidZUsesRhoAndSamePhotometricScore) {
  Fixture f;
  f.point.uv = Eigen::Vector2d(200.0, 150.0);  // non-principal ray
  for (int j = 0; j < kPatternSize; ++j) {
    float value = 0.0f;
    ASSERT_TRUE(f.new_pyr->sample(
        0, static_cast<float>(f.point.uv.x() + kPatternOffset[j][0]),
        static_cast<float>(f.point.uv.y() + kPatternOffset[j][1]), value,
        nullptr, nullptr, 0));
    f.point.color[j] = value;
  }
  // searchDepth converts optical-axis z bounds using this oblique ray's z.
  // Recompute the same exhaustive grid and render its matching reference so
  // search_best is directly comparable with the fixed external-rho score.
  const double oblique_ray_z =
      f.cam.unprojectNormalized(f.point.uv.x(), f.point.uv.y()).z();
  f.rho_min = oblique_ray_z / f.opt.max_depth;
  f.rho_max = oblique_ray_z / f.opt.min_depth;
  f.step = (f.rho_max - f.rho_min) / (f.opt.n_hypotheses - 1);
  f.rho_true = f.rho_min + 40.0 * f.step;
  f.ref_pyr = makeReference(f.cam, f.image, f.rho_true);
  const double oblique_z = oblique_ray_z / f.rho_true;
  int calls = 0;
  double seen_stamp = 0.0;
  Eigen::Vector2d seen_uv = Eigen::Vector2d::Zero();
  ExternalDepthCallback cb = [&](double stamp, const Eigen::Vector2d& uv,
                                 double& z, double& variance) {
    ++calls;
    seen_stamp = stamp;
    seen_uv = uv;
    z = oblique_z;
    variance = 0.25;
    return true;
  };

  double rho = 0.0, q = 0.0, err = 0.0;
  const Ref0DepthResult r = initializeRef0Depth(
      f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point, 42.25, true, true, cb,
      rho, q, err);
  ASSERT_EQ(calls, 1);
  EXPECT_EQ(seen_stamp, 42.25);
  EXPECT_EQ(seen_uv, f.point.uv);
  EXPECT_TRUE(r.query_called);
  EXPECT_TRUE(r.external_valid);
  EXPECT_TRUE(r.external_used);
  EXPECT_TRUE(r.initialized);
  EXPECT_FALSE(r.legacy_search_called);
  EXPECT_DOUBLE_EQ(rho, f.rho_true);
  EXPECT_LE(err, f.opt.accept_err);

  double fixed_err = 0.0, fixed_q = 0.0;
  ASSERT_TRUE(scoreDepthHypothesis(f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt,
                                   f.point, f.rho_true, fixed_err, fixed_q));
  EXPECT_NEAR(err, fixed_err, 1e-12);

  double search_rho = 0.0, search_q = 0.0, search_best = 0.0;
  ASSERT_TRUE(searchDepth(f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point,
                          search_rho, search_q, &search_best));
  EXPECT_NEAR(search_best, fixed_err, 1e-6);
}

TEST(ExternalRef0Policy, PhotometricRejectionFallsBackToSuccessfulSearch) {
  Fixture f;
  ExternalDepthCallback wrong_depth = [](double, const Eigen::Vector2d&,
                                         double& z, double&) {
    z = 12.0;  // within range, but wrong disparity for this textured fixture
    return true;
  };
  double rho = 0.0, q = 0.0, err = 0.0;
  const Ref0DepthResult r = initializeRef0Depth(
      f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point, 1.0, true, true,
      wrong_depth, rho, q, err);
  EXPECT_TRUE(r.external_valid);
  EXPECT_TRUE(r.photo_rejected);
  EXPECT_FALSE(r.external_used);
  EXPECT_GT(r.external_photo_err, f.opt.accept_err);
  EXPECT_TRUE(r.legacy_search_called);
  EXPECT_TRUE(r.fallback_success);
  EXPECT_TRUE(r.initialized);

  double expected_rho = 0.0, expected_q = 0.0, expected_err = 0.0;
  ASSERT_TRUE(searchDepth(f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point,
                          expected_rho, expected_q, &expected_err));
  EXPECT_DOUBLE_EQ(rho, expected_rho);
  EXPECT_DOUBLE_EQ(q, expected_q);
  EXPECT_DOUBLE_EQ(err, expected_err);
}

TEST(ExternalRef0Policy, InvalidZAndMissAlsoFallBack) {
  Fixture f;
  const std::vector<ExternalDepthCallback> callbacks = {
      [](double, const Eigen::Vector2d&, double& z, double&) {
        z = std::numeric_limits<double>::quiet_NaN();
        return true;
      },
      [](double, const Eigen::Vector2d&, double& z, double&) {
        z = 100.0;
        return true;
      },
      [](double, const Eigen::Vector2d&, double&, double&) { return false; }};

  for (const auto& cb : callbacks) {
    double rho = 0.0, q = 0.0, err = 0.0;
    const Ref0DepthResult r = initializeRef0Depth(
        f.cam, f.ref_pyr, f.T_ref, f.T_new, f.opt, f.point, 1.0, true, true, cb,
        rho, q, err);
    EXPECT_TRUE(r.query_called);
    EXPECT_FALSE(r.external_used);
    EXPECT_TRUE(r.legacy_search_called);
    EXPECT_TRUE(r.fallback_success);
    EXPECT_TRUE(r.initialized);
  }
}

}  // namespace
}  // namespace superlivo_c
