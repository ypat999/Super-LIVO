#include "super_livo_b_lite/photometric.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace {

void check(bool condition, const char* text, int line) {
  if (condition) return;
  std::cerr << "CHECK failed line " << line << ": " << text << '\n';
  std::exit(1);
}
#define CHECK(x) check((x), #x, __LINE__)

Eigen::Matrix3d expR(const Eigen::Vector3d& w) {
  const double angle = w.norm();
  if (angle < 1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

cv::Mat makeGray(int width = 160, int height = 120) {
  cv::Mat gray(height, width, CV_8UC1);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const double value = 110.0 + 55.0 * std::sin(x * 0.11) +
                           28.0 * std::cos(y * 0.17) +
                           18.0 * std::sin((x + y) * 0.07);
      gray.at<std::uint8_t>(y, x) = static_cast<std::uint8_t>(
          std::max(0.0, std::min(255.0, value)));
    }
  }
  return gray;
}

superlivo_b_lite::PhotometricObservation makeObservation(
    const superlivo_b_lite::BodyPose& host,
    const superlivo_b_lite::BodyCameraExtrinsic& bc,
    const superlivo_b_lite::CameraIntrinsics& cam, const cv::Mat& gray,
    int radius = 1) {
  using namespace superlivo_b_lite;
  PhotometricObservation obs;
  obs.anchor_id = 1;
  obs.source_frame = 4;
  obs.map_epoch = 2;
  obs.p_w = host.R_wb * Eigen::Vector3d(0.15, -0.10, 5.0) + host.p_wb;
  const Projection center = projectWorldPoint(host, bc, obs.p_w, cam, 1e-3, 5);
  CHECK(center.valid);
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      const Eigen::Vector2d offset(dx, dy);
      double intensity = 0, du = 0, dv = 0;
      CHECK(sampleGrayWithDerivative(gray, center.uv + offset, intensity, du, dv));
      obs.patch.offsets.push_back(offset);
      obs.patch.intensities.push_back(intensity);
    }
  }
  return obs;
}

void testJacobianWithRelativeMotion() {
  using namespace superlivo_b_lite;
  CameraIntrinsics cam;
  cam.fx = 520; cam.fy = 515; cam.cx = 80; cam.cy = 60;
  cam.width = 160; cam.height = 120;
  BodyCameraExtrinsic bc;
  bc.R_bc = expR({0.02, -0.01, 0.04});
  bc.t_bc = {0.04, -0.02, 0.03};
  BodyPose host;
  host.R_wb = expR({0.08, -0.04, 0.12});
  host.p_wb = {0.3, -0.2, 0.1};
  BodyPose source;
  source.R_wb = expR({0.04, -0.02, 0.09});
  source.p_wb = {0.4, -0.1, 0.15};
  const RelativeMotion rel = RelativeMotion::fromPoses(host, source);
  const cv::Mat gray = makeGray();
  PhotometricObservation obs = makeObservation(source, bc, cam, gray);
  ExposureParameters exposure;
  exposure.gain = 1.15;
  exposure.bias = 4.0;

  const PhotometricPatchResult base = linearizePhotometricPatch(
      obs, gray, host, bc, cam, &rel, exposure, 1e-3, 3, 100.0);
  CHECK(base.valid);
  double max_scaled_error = 0.0;
  constexpr double h = 1e-6;
  for (int j = 0; j < 6; ++j) {
    BodyPose plus = host;
    BodyPose minus = host;
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta[j < 3 ? j : j - 3] = h;
    if (j < 3) {
      plus.R_wb = host.R_wb * expR(delta);
      minus.R_wb = host.R_wb * expR(-delta);
    } else {
      plus.p_wb += delta;
      minus.p_wb -= delta;
    }
    const auto fp = linearizePhotometricPatch(
        obs, gray, plus, bc, cam, &rel, exposure, 1e-3, 3, 1e9);
    const auto fm = linearizePhotometricPatch(
        obs, gray, minus, bc, cam, &rel, exposure, 1e-3, 3, 1e9);
    CHECK(fp.valid && fm.valid);
    for (std::size_t k = 0; k < base.samples.size(); ++k) {
      // H is dh/dx = -dr/dx under r=z-h.
      const double numeric = -(fp.samples[k].r - fm.samples[k].r) / (2 * h);
      const double analytic = base.samples[k].H(0, j);
      const double error = std::abs(numeric - analytic);
      const double scale = std::max(1.0, std::abs(analytic));
      max_scaled_error = std::max(max_scaled_error, error / scale);
      if (error > 1e-5 * scale) {
        std::cerr << "j=" << j << " k=" << k << " numeric=" << numeric
                  << " analytic=" << analytic << " err=" << error << '\n';
      }
      CHECK(error <= 1e-5 * scale);
    }
  }
  std::cout << "photometric jacobian max scaled error=" << max_scaled_error << '\n';
}

void testInformationCompressionEquivalence() {
  using namespace superlivo_b_lite;
  PhotometricPatchResult patch;
  for (int i = 0; i < 9; ++i) {
    LinearizedPhotometricSample sample;
    sample.variance = 4.0;
    sample.r = std::cos(0.2 * i);
    for (int j = 0; j < 6; ++j) {
      // A = H/sqrt(variance), with variance=4.
      sample.H(0, j) = 2.0 * std::sin(0.3 * i + 0.7 * j);
    }
    patch.samples.push_back(sample);
  }
  Eigen::Matrix<double, 6, 6> expected_HtH = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Vector<double, 6> expected_Htr = Eigen::Vector<double, 6>::Zero();
  for (const auto& sample : patch.samples) {
    const auto H = sample.H.head<6>();
    expected_HtH.noalias() += H.transpose() * H / sample.variance;
    expected_Htr.noalias() += H.transpose() * sample.r / sample.variance;
  }
  PhotometricInformationBlock block;
  CHECK(compressPhotometricPatch(patch, block));
  Eigen::Matrix<double, 6, 6> actual_HtH = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Vector<double, 6> actual_Htr = Eigen::Vector<double, 6>::Zero();
  for (int k = 0; k < block.dimensions; ++k) {
    const auto H = block.H.row(k).head<6>();
    actual_HtH.noalias() += H.transpose() * H / block.R(k, k);
    actual_Htr.noalias() += H.transpose() * block.r(k) / block.R(k, k);
  }
  CHECK((actual_HtH - expected_HtH).norm() <= 1e-9 * expected_HtH.norm());
  CHECK((actual_Htr - expected_Htr).norm() <= 1e-9 * expected_Htr.norm());
  double expected_raw_cost = 0.0;
  for (const auto& sample : patch.samples) {
    expected_raw_cost += sample.r * sample.r / sample.variance;
  }
  CHECK(std::abs(block.raw_cost - expected_raw_cost) <=
        1e-10 * std::max(1.0, expected_raw_cost));

  // A residual orthogonal to every Jacobian row cannot be represented by the
  // compressed measurement vector, but it remains a real photometric cost.
  PhotometricPatchResult orthogonal;
  for (int i = 0; i < 2; ++i) {
    LinearizedPhotometricSample sample;
    sample.variance = 4.0;
    sample.r = 7.0;  // [7,7] is orthogonal to A=[1,-1].
    sample.H(0, 0) = i == 0 ? 2.0 : -2.0;
    orthogonal.samples.push_back(sample);
  }
  CHECK(compressPhotometricPatch(orthogonal, block));
  CHECK(block.dimensions == 1);
  CHECK(std::abs(block.r(0)) < 1e-10);
  CHECK(std::abs(block.raw_cost - 24.5) < 1e-10);
}

void testZeroResidualExposureAndRejection() {
  using namespace superlivo_b_lite;
  CameraIntrinsics cam;
  cam.fx = 500; cam.fy = 500; cam.cx = 80; cam.cy = 60;
  cam.width = 160; cam.height = 120;
  BodyCameraExtrinsic bc;
  BodyPose host;
  const cv::Mat gray = makeGray();
  PhotometricObservation obs = makeObservation(host, bc, cam, gray, 2);
  ExposureParameters exposure;
  const auto exact = linearizePhotometricPatch(
      obs, gray, host, bc, cam, nullptr, exposure, 1e-3, 3, 1.0);
  CHECK(exact.valid);
  CHECK(exact.rms < 1e-9);

  std::vector<PhotometricObservation> map{obs};
  const ExposureParameters fitted = fitFrozenExposure(
      gray, host, bc, cam, nullptr, map, 1e-3, 2);
  CHECK(std::abs(fitted.gain - 1.0) < 1e-8);
  CHECK(std::abs(fitted.bias) < 1e-7);

  auto moved = obs;
  moved.p_w.x() += 0.5;
  const auto rejected = linearizePhotometricPatch(
      moved, gray, host, bc, cam, nullptr, exposure, 1e-3, 3, 1.0);
  CHECK(!rejected.valid);
  CHECK(!rejected.rejection_reason.empty());
}

void testSampleStageAuditExactGeometryAndReasons() {
  using namespace superlivo_b_lite;
  CameraIntrinsics cam;
  cam.fx = 520; cam.fy = 515; cam.cx = 80; cam.cy = 60;
  cam.width = 160; cam.height = 120;
  BodyCameraExtrinsic bc;
  bc.R_bc = expR({0.02, -0.01, 0.04});
  bc.t_bc = {0.04, -0.02, 0.03};
  BodyPose host;
  host.R_wb = expR({0.08, -0.04, 0.12});
  host.p_wb = {0.3, -0.2, 0.1};
  BodyPose source;
  source.R_wb = expR({0.04, -0.02, 0.09});
  source.p_wb = {0.4, -0.1, 0.15};
  const RelativeMotion rel = RelativeMotion::fromPoses(host, source);
  const cv::Mat gray = makeGray();
  PhotometricObservation obs = makeObservation(source, bc, cam, gray, 1);
  ExposureParameters exposure;
  exposure.gain = 1.15;
  exposure.bias = 4.0;

  const auto stages = auditPhotometricSampleStages(
      obs, gray, host, bc, cam, &rel, exposure, 1e-3, 3);
  const BodyPose reconstructed_source = rel.sourcePose(host);
  const Projection center = projectWorldPoint(
      reconstructed_source, bc, obs.p_w, cam, 1e-3, 4);
  CHECK(stages.size() == obs.patch.offsets.size());
  for (std::size_t k = 0; k < stages.size(); ++k) {
    const auto& stage = stages[k];
    CHECK(stage.valid);
    CHECK(stage.rejection_reason.empty());
    CHECK(std::abs(stage.depth - center.p_c.z()) < 1e-12);
    CHECK((stage.uv - center.uv - obs.patch.offsets[k]).norm() < 1e-10);
    const double expected_residual =
        obs.patch.intensities[k] -
        (exposure.gain * stage.current + exposure.bias);
    CHECK(std::abs(stage.residual - expected_residual) < 1e-10);
  }

  auto outside = obs;
  outside.p_w = host.R_wb * Eigen::Vector3d(30.0, 0.0, 5.0) + host.p_wb;
  const auto outside_stages = auditPhotometricSampleStages(
      outside, gray, host, bc, cam, nullptr, exposure, 1e-3, 3);
  CHECK(!outside_stages.empty());
  CHECK(!outside_stages.front().valid);
  CHECK(outside_stages.front().uv.allFinite());
  CHECK(std::isfinite(outside_stages.front().depth));
  CHECK(outside_stages.front().rejection_reason == "OUTSIDE_IMAGE");

  auto behind = obs;
  behind.p_w = host.R_wb * Eigen::Vector3d(0.0, 0.0, -2.0) + host.p_wb;
  const auto behind_stages = auditPhotometricSampleStages(
      behind, gray, host, bc, cam, nullptr, exposure, 1e-3, 3);
  CHECK(!behind_stages.empty());
  CHECK(!behind_stages.front().valid);
  CHECK(!behind_stages.front().uv.allFinite());
  CHECK(!std::isfinite(behind_stages.front().depth));
  CHECK(!behind_stages.front().rejection_reason.empty());
}

}  // namespace

int main() {
  testJacobianWithRelativeMotion();
  testInformationCompressionEquivalence();
  testZeroResidualExposureAndRejection();
  testSampleStageAuditExactGeometryAndReasons();
  std::cout << "test_photometric PASS\n";
  return 0;
}
