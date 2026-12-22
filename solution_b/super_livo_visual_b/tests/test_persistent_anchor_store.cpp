#include "super_livo_visual_b/persistent_anchor_store.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void expect(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

superlivo_b::CameraIntrinsics makeIntrinsics() {
  superlivo_b::CameraIntrinsics intrinsics;
  intrinsics.fx = 100.0;
  intrinsics.fy = 100.0;
  intrinsics.cx = 50.0;
  intrinsics.cy = 50.0;
  intrinsics.width = 100;
  intrinsics.height = 100;
  return intrinsics;
}

superlivo_b::BodyCameraExtrinsic makeExtrinsic() {
  superlivo_b::BodyCameraExtrinsic extrinsic;
  extrinsic.R_bc = Eigen::Matrix3d::Identity();
  extrinsic.t_bc = Eigen::Vector3d::Zero();
  return extrinsic;
}

superlivo_b::BodyPose pose(double x, double y, double z) {
  superlivo_b::BodyPose p;
  p.R_wb = Eigen::Matrix3d::Identity();
  p.p_wb = Eigen::Vector3d(x, y, z);
  return p;
}

}  // namespace

int main() {
  const auto intrinsics = makeIntrinsics();
  const auto extrinsic = makeExtrinsic();

  superlivo_b::PersistentAnchorOptions options;
  options.enabled = true;
  superlivo_b::PersistentAnchorStore store(options);

  expect(store.add(7, Eigen::Vector3d(0.0, 0.0, 10.0), 0.0, 3),
         "anchor should be created");
  expect(store.hasAnchor(7), "anchor should be visible");

  // 同一世界点在新位姿下投影，残差为 0 时应被接受并带 age。
  store.beginFrame();
  auto lookup = store.observe(7, Eigen::Vector2d(50.0, 50.0), 1.5, 0.9,
                              pose(0, 0, 0), extrinsic, intrinsics, 1.0);
  expect(lookup.status == superlivo_b::AnchorLookup::Status::kAccepted,
         "expected accepted");
  expect(std::abs(lookup.anchor_age_s - 1.0) < 1e-9, "age should be 1s");
  expect(lookup.observation.anchor_source == 3, "source should be lidar");
  expect(!store.globalMismatchActive(), "no global mismatch");
  store.endFrame(1.0);

  // 10 像素残差（<12 阈值）仍属于正常约束。
  store.beginFrame();
  lookup = store.observe(7, Eigen::Vector2d(50.0, 60.0), 1.5, 0.8,
                         pose(0, 0, 0), extrinsic, intrinsics, 2.0);
  expect(lookup.status == superlivo_b::AnchorLookup::Status::kAccepted,
         "small residual should be accepted");
  store.endFrame(2.0);

  // 15 像素残差（>12）为弱约束并按方差放大。
  store.beginFrame();
  lookup = store.observe(7, Eigen::Vector2d(50.0, 65.0), 1.5, 0.8,
                         pose(0, 0, 0), extrinsic, intrinsics, 3.0);
  expect(lookup.status == superlivo_b::AnchorLookup::Status::kWeakAccepted,
         "mismatch below hard error should be weak");
  expect(lookup.observation.sigma_world(0, 0) >
             options.sigma_anchor_m * options.sigma_anchor_m * 3.0,
         "weak constraint should inflate variance");
  store.endFrame(3.0);

  // 连续 3 次失配后隔离；隔离后即使误差恢复也不接受（未开启恢复）。
  for (int i = 0; i < 2; ++i) {
    store.beginFrame();
    lookup = store.observe(7, Eigen::Vector2d(50.0, 65.0), 1.5, 0.8,
                           pose(0, 0, 0), extrinsic, intrinsics, 4.0 + i);
    store.endFrame(4.0 + i);
  }
  expect(store.isolatedCount() == 1, "third mismatch should isolate");
  store.beginFrame();
  lookup = store.observe(7, Eigen::Vector2d(50.0, 50.0), 1.5, 0.9,
                         pose(0, 0, 0), extrinsic, intrinsics, 6.0);
  expect(lookup.status == superlivo_b::AnchorLookup::Status::kRejectedIsolated,
         "isolated anchor must not be used");
  store.endFrame(6.0);

  // 全局失配比例保护：10 个新锚点全部弱失配。
  superlivo_b::PersistentAnchorStore global_store(options);
  for (std::uint64_t id = 1; id <= 10; ++id) {
    global_store.add(id, Eigen::Vector3d(0.0, 0.0, 10.0), 0.0, 3);
  }
  global_store.beginFrame();
  for (std::uint64_t id = 1; id <= 10; ++id) {
    const auto obs = global_store.observe(
        id, Eigen::Vector2d(50.0, 65.0), 1.5, 0.8, pose(0, 0, 0), extrinsic,
        intrinsics, 1.0);
    expect(obs.status == superlivo_b::AnchorLookup::Status::kWeakAccepted,
           "first weak mismatch before isolation");
  }
  expect(global_store.globalMismatchActive(),
         "global mismatch should trigger");
  global_store.endFrame(1.0);

  // 超时未观测锚点淘汰。
  global_store.endFrame(100.0);
  expect(global_store.size() == 0, "stale anchors should expire");

  if (failures == 0) {
    std::cout << "persistent_anchor_store: OK\n";
  }
  return failures == 0 ? 0 : 1;
}
