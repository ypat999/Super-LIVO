#include "super_livo_mapping_e/data/synthetic_dataset.hpp"

#include <random>

#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {

SyntheticScene makeSyntheticScene(const SyntheticOptions& options) {
  SyntheticScene scene;
  scene.camera.width = 640;
  scene.camera.height = 480;
  scene.camera.fx = scene.camera.fy = 500.0;
  scene.camera.cx = 320.0;
  scene.camera.cy = 240.0;
  scene.camera.intrinsics_known = true;

  const int n = std::max(3, options.frames);
  scene.truth.resize(n);
  scene.dataset.imu.reserve(static_cast<std::size_t>(n * 10));
  for (int k = 0; k < n; ++k) {
    const double t = k * options.dt_s;
    KeyFrameState& state = scene.truth[k];
    state.id = k;
    state.stamp = t;
    state.T_wi = makePose(expSO3(Vector3d(0.0, 0.015 * std::sin(t), 0.01 * t)),
                           Vector3d(0.03 * std::sin(0.7 * t), 0.02 * std::sin(t), 0.01 * t));
    state.v = Vector3d::Zero();
    state.bg = Vector3d::Zero();
    state.ba = Vector3d::Zero();
    // Zero specific force is intentionally not a general IMU model. Synthetic
    // IMU tests generate their own consistent excitation separately.

    CameraFrame image;
    image.frame_id = k;
    image.stamp = t;
    image.raw_header_stamp = t;
    image.width = scene.camera.width;
    image.height = scene.camera.height;
    scene.dataset.cameras.push_back(image);
  }

  scene.planes.resize(1);
  scene.planes[0].id = 0;
  scene.planes[0].normal = Vector3d(0, 0, -1);
  scene.planes[0].d = 6.0;  // -z + 6 = 0, wall z=6
  scene.planes[0].fixed = true;

  std::mt19937 rng(options.seed);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  const int pp = std::max(12, options.points_per_plane);
  for (int k = 0; k < n; ++k) {
    RawScan scan;
    scan.scan_id = k;
    scan.header_stamp = k * options.dt_s;
    scan.raw_header_stamp = scan.header_stamp;
    scan.timebase = 0;
    scan.points.reserve(pp);
    const Pose3d& T_wi = scene.truth[k].T_wi;
    // T_il identity for the base scene; tests may apply a nonidentity extrinsic.
    for (int j = 0; j < pp; ++j) {
      const Vector3d p_w(2.5 * u(rng), 2.0 * u(rng), 6.0 + 0.002 * u(rng));
      const Vector3d p_l = T_wi.inverse() * p_w;
      LidarPoint point;
      point.p_l = p_l;
      point.offset_time = 0.0;
      point.stamp = scan.header_stamp;
      point.point_index = j;
      point.intensity = 50.0F;
      point.ring = static_cast<std::uint16_t>(j % 6);
      scan.points.push_back(point);
    }
    scene.dataset.scans.push_back(std::move(scan));
  }

  scene.landmarks.resize(options.visual_points);
  for (int j = 0; j < options.visual_points; ++j) {
    VisualLandmark& lm = scene.landmarks[j];
    lm.id = j;
    lm.p_w = Vector3d(2.0 * u(rng), 1.6 * u(rng), 5.5 + 0.4 * u(rng));
    for (int k = 0; k < n; ++k) {
      const Vector3d p_c = scene.truth[k].T_wi.inverse() * lm.p_w;
      bool valid = false;
      const Vector2d uv = scene.camera.project(p_c, &valid);
      if (valid && uv.x() >= 5 && uv.x() < 635 && uv.y() >= 5 && uv.y() < 475) {
        VisualObservation obs;
        obs.kf = k;
        obs.uv = uv;
        obs.train = (k != n - 1);
        lm.observations.push_back(obs);
      }
    }
  }
  return scene;
}

}  // namespace super_livo_mapping_e
