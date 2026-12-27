#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

#include "super_livo_visual_a/combo/fl2_pose_bridge.hpp"

#ifdef FL2_BRIDGE_HAS_ROS_MSG
#include "super_livo_visual_a/combo/fl2_pose_bridge_msg.hpp"
#endif

namespace {

using superlivo_a::combo::Fl2BridgeOptions;
using superlivo_a::combo::Fl2FrameStampSource;
using superlivo_a::combo::Fl2BridgeResult;
using superlivo_a::combo::Fl2PoseBridge;
using superlivo_a::combo::PoseFactor;
using superlivo_a::combo::PoseFrame;
using superlivo_a::combo::correctFl2Pose;

int failures = 0;

#define CHECK(condition)                                                     \
  do {                                                                        \
    if (!(condition)) {                                                       \
      std::cerr << "FAIL " << __FILE__ << ':' << __LINE__ << " check: "      \
                << #condition << '\n';                                       \
      ++failures;                                                             \
    }                                                                         \
  } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                               \
  do {                                                                        \
    const double a_ = static_cast<double>(actual);                            \
    const double e_ = static_cast<double>(expected);                          \
    if (!std::isfinite(a_) || std::abs(a_ - e_) > (tolerance)) {               \
      std::cerr << "FAIL " << __FILE__ << ':' << __LINE__ << " actual=" << a_ \
                << " expected=" << e_ << '\n';                                \
      ++failures;                                                             \
    }                                                                         \
  } while (0)

Eigen::Isometry3d pose(double x, double y, double z, double yaw = 0.0,
                       double roll = 0.0) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

PoseFrame makeFrame() {
  PoseFrame frame;
  frame.schema_version = 1;
  frame.sequence = 42;
  frame.source = "fl2";
  frame.header_stamp = 100.125;
  frame.scan_beg_time = 99.925;
  frame.scan_end_time = 100.025;
  frame.image_time = 100.010;
  frame.img_time_offset = 0.003;
  frame.lidar_time_offset = -0.001;
  frame.has_extrinsic_il = true;
  frame.has_propagated_state = true;
  frame.has_full_state = true;
  frame.covariance_dim = 19;
  frame.state_kind = "fl2-19";
  frame.inv_expo_time = 123.5;
  frame.covariance = {1.0, 2.0, 3.0};
  frame.T_il = pose(0.11, -0.07, 0.23, 0.35, -0.12);
  frame.T_wi = pose(10.0, -4.0, 1.5, 0.8, 0.05);
  frame.T_wl = frame.T_wi * frame.T_il;
  frame.T_wl_propagated = pose(10.4, -3.7, 1.8, 0.84, 0.06) * frame.T_il;
  frame.velocity_w = {1.2, -0.3, 0.05};
  frame.velocity_body = {0.01, 0.02, 0.03};
  frame.bias_gyro = {0.001, -0.002, 0.003};
  frame.bias_accel = {0.04, 0.05, -0.06};
  frame.gravity_world = {0.0, 0.0, -9.81};
  return frame;
}

PoseFactor makeFactor() {
  PoseFactor factor;
  factor.schema_version = 2;
  factor.sequence = 7;
  factor.source = "a-image-delta";
  factor.stamp = 100.020;
  factor.max_age_s = 0.20;
  factor.kind = 0;
  factor.body_frame = "lidar";
  factor.factor_convention = "T_target=T_delta*T_current";
  factor.T_delta = pose(0.03, -0.02, 0.01, 0.015, -0.006);
  return factor;
}

bool sameScalar(double a, double b) {
  return a == b || (std::isnan(a) && std::isnan(b));
}

bool sameMatrix(const Eigen::Matrix4d& a, const Eigen::Matrix4d& b) {
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      if (!sameScalar(a(r, c), b(r, c))) return false;
    }
  }
  return true;
}

void expectUnchanged(const PoseFrame& before, const PoseFrame& after) {
  CHECK(after.schema_version == before.schema_version);
  CHECK(after.sequence == before.sequence);
  CHECK(after.source == before.source);
  CHECK_NEAR(after.header_stamp, before.header_stamp, 0.0);
  CHECK_NEAR(after.scan_beg_time, before.scan_beg_time, 0.0);
  CHECK(sameScalar(after.scan_end_time, before.scan_end_time));
  CHECK(sameScalar(after.image_time, before.image_time));
  CHECK_NEAR(after.img_time_offset, before.img_time_offset, 0.0);
  CHECK_NEAR(after.lidar_time_offset, before.lidar_time_offset, 0.0);
  CHECK(after.has_extrinsic_il == before.has_extrinsic_il);
  CHECK(after.has_propagated_state == before.has_propagated_state);
  CHECK(after.has_full_state == before.has_full_state);
  CHECK(after.covariance_dim == before.covariance_dim);
  CHECK(after.state_kind == before.state_kind);
  CHECK_NEAR(after.inv_expo_time, before.inv_expo_time, 0.0);
  CHECK(after.covariance == before.covariance);
  CHECK(after.velocity_w.isApprox(before.velocity_w, 0.0));
  CHECK(after.velocity_body.isApprox(before.velocity_body, 0.0));
  CHECK(after.bias_gyro.isApprox(before.bias_gyro, 0.0));
  CHECK(after.bias_accel.isApprox(before.bias_accel, 0.0));
  CHECK(after.gravity_world.isApprox(before.gravity_world, 0.0));
  CHECK(sameMatrix(after.T_il.matrix(), before.T_il.matrix()));
}

void testIdentityExtrinsicAndFields() {
  PoseFrame in = makeFrame();
  in.T_il = Eigen::Isometry3d::Identity();
  in.T_wl = in.T_wi;
  in.T_wl_propagated = pose(10.4, -3.7, 1.8, 0.84, 0.06);
  const PoseFrame original = in;
  const PoseFactor factor = makeFactor();
  PoseFrame out;
  auto outcome = correctFl2Pose(in, factor, in.scan_end_time, {}, out);
  CHECK(outcome.result == Fl2BridgeResult::kApplied);
  CHECK(outcome.applied());
  CHECK(out.T_wl.matrix().isApprox(
      (factor.T_delta * original.T_wl).matrix(), 1e-12));
  CHECK(out.T_wi.matrix().isApprox(out.T_wl.matrix(), 1e-12));
  CHECK(out.T_wl_propagated.matrix().isApprox(
      (factor.T_delta * original.T_wl_propagated).matrix(), 1e-12));
  expectUnchanged(original, out);
  CHECK_NEAR(outcome.translation_m, std::sqrt(0.0014), 1e-12);
  CHECK(outcome.rotation_rad > 0.0);
}

void testNonIdentityExtrinsic() {
  const PoseFrame in = makeFrame();
  const PoseFactor factor = makeFactor();
  PoseFrame out;
  auto outcome = correctFl2Pose(in, factor, in.scan_end_time, {}, out);
  CHECK(outcome.result == Fl2BridgeResult::kApplied);
  const Eigen::Isometry3d expected_wl = factor.T_delta * in.T_wl;
  const Eigen::Isometry3d expected_wi = expected_wl * in.T_il.inverse();
  CHECK(out.T_wl.matrix().isApprox(expected_wl.matrix(), 1e-12));
  CHECK(out.T_wi.matrix().isApprox(expected_wi.matrix(), 1e-12));
  CHECK((out.T_wi * in.T_il).matrix().isApprox(out.T_wl.matrix(), 1e-12));
  CHECK(out.T_wi.matrix().isApprox(
      (factor.T_delta * in.T_wi).matrix(), 1e-12));
  CHECK(out.T_wl_propagated.matrix().isApprox(
      (factor.T_delta * in.T_wl_propagated).matrix(), 1e-12));
  expectUnchanged(in, out);
}

void rejectCase(const std::string& name, PoseFrame frame, PoseFactor factor,
                Fl2BridgeResult expected, double host = 100.025,
                Fl2BridgeOptions options = {}) {
  const PoseFrame original = frame;
  PoseFrame out;
  auto outcome = correctFl2Pose(frame, factor, host, options, out);
  CHECK(outcome.result == expected);
  if (outcome.result != expected) {
    std::cerr << "  case=" << name << " actual="
              << superlivo_a::combo::fl2BridgeResultName(outcome.result)
              << " detail=" << outcome.detail << '\n';
  }
  CHECK(sameMatrix(out.T_wl.matrix(), original.T_wl.matrix()));
  CHECK(sameMatrix(out.T_wi.matrix(), original.T_wi.matrix()));
  CHECK(sameMatrix(out.T_wl_propagated.matrix(),
                   original.T_wl_propagated.matrix()));
  expectUnchanged(original, out);
}

void testRejections() {
  {
    PoseFrame f = makeFrame();
    f.schema_version = 999;
    rejectCase("frame_schema", f, makeFactor(),
               Fl2BridgeResult::kBadFrameSchema);
  }
  {
    PoseFrame f = makeFrame();
    f.image_time = std::numeric_limits<double>::quiet_NaN();
    rejectCase("frame_nan_image_stamp", f, makeFactor(),
               Fl2BridgeResult::kNonFiniteFrameStamp);
    Fl2BridgeOptions scan_options;
    scan_options.frame_stamp_source = Fl2FrameStampSource::kScanEndOrHeader;
    f = makeFrame();
    f.scan_end_time = std::numeric_limits<double>::quiet_NaN();
    rejectCase("frame_nan_scan_stamp", f, makeFactor(),
               Fl2BridgeResult::kNonFiniteFrameStamp, 100.025, scan_options);
  }
  {
    PoseFrame f = makeFrame();
    f.T_wl.translation().x() = std::numeric_limits<double>::infinity();
    rejectCase("frame_nan_pose", f, makeFactor(),
               Fl2BridgeResult::kNonFiniteFramePose);
  }
  {
    PoseFrame f = makeFrame();
    f.has_extrinsic_il = false;
    rejectCase("missing_extrinsic", f, makeFactor(),
               Fl2BridgeResult::kInvalidExtrinsic);
    Fl2BridgeOptions options;
    options.extrinsic_override = f.T_il;
    PoseFrame out;
    CHECK(correctFl2Pose(f, makeFactor(), f.scan_end_time, options, out)
              .result == Fl2BridgeResult::kApplied);
  }
  {
    PoseFactor f = makeFactor();
    f.schema_version = 1;
    rejectCase("factor_schema", makeFrame(), f,
               Fl2BridgeResult::kBadFactorSchema);
  }
  {
    PoseFactor f = makeFactor();
    f.kind = 1;
    rejectCase("kind", makeFrame(), f,
               Fl2BridgeResult::kUnsupportedKind);
  }
  {
    PoseFactor f = makeFactor();
    f.body_frame = "imu";
    rejectCase("body_frame", makeFrame(), f,
               Fl2BridgeResult::kBodyFrameMismatch);
  }
  {
    PoseFactor f = makeFactor();
    f.factor_convention = "T_target=T_current*T_delta";
    rejectCase("convention", makeFrame(), f,
               Fl2BridgeResult::kBadConvention);
  }
  {
    PoseFactor f = makeFactor();
    f.stamp = std::numeric_limits<double>::quiet_NaN();
    rejectCase("factor_nan_stamp", makeFrame(), f,
               Fl2BridgeResult::kNonFiniteFactorStamp);
  }
  {
    PoseFactor f = makeFactor();
    f.stamp = 100.030;
    rejectCase("future", makeFrame(), f, Fl2BridgeResult::kFutureFactor);
    Fl2BridgeOptions options;
    options.max_future_s = 0.01;
    PoseFrame out;
    CHECK(correctFl2Pose(makeFrame(), f, 100.025, options, out)
              .result == Fl2BridgeResult::kApplied);
  }
  {
    PoseFactor f = makeFactor();
    f.stamp = 99.0;
    rejectCase("stale", makeFrame(), f, Fl2BridgeResult::kStaleFactor);
  }
  {
    PoseFactor f = makeFactor();
    f.stamp = 99.90;
    rejectCase("match_tolerance", makeFrame(), f,
               Fl2BridgeResult::kNoMatchingFactor);
  }
  {
    PoseFactor f = makeFactor();
    f.T_delta.translation().x() = 0.2;
    rejectCase("translation_limit", makeFrame(), f,
               Fl2BridgeResult::kTranslationLimit);
  }
  {
    PoseFactor f = makeFactor();
    f.T_delta = pose(0, 0, 0, 0.2);
    rejectCase("rotation_limit", makeFrame(), f,
               Fl2BridgeResult::kRotationLimit);
  }
  {
    PoseFactor f = makeFactor();
    f.T_delta.translation().x() = std::numeric_limits<double>::quiet_NaN();
    rejectCase("factor_nan_pose", makeFrame(), f,
               Fl2BridgeResult::kInvalidFactorPose);
  }
  {
    Fl2BridgeOptions options;
    options.max_translation_m = -1.0;
    rejectCase("bad_options", makeFrame(), makeFactor(),
               Fl2BridgeResult::kInvalidOptions, 100.025, options);
  }
}

void testSequenceAndDisabled() {
  PoseFrame in = makeFrame();
  PoseFactor factor = makeFactor();
  Fl2BridgeOptions options;
  options.enabled = true;
  Fl2PoseBridge bridge(options);
  PoseFrame out;
  auto first = bridge.correct(in, factor, in.scan_end_time, out);
  CHECK(first.result == Fl2BridgeResult::kApplied);
  const PoseFrame first_out = out;
  auto duplicate = bridge.correct(in, factor, in.scan_end_time, out);
  CHECK(duplicate.result == Fl2BridgeResult::kDuplicateSequence);
  CHECK(out.T_wl.matrix().isApprox(in.T_wl.matrix(), 1e-12));
  CHECK(bridge.stats().applied() == 1);
  CHECK(bridge.stats().count(Fl2BridgeResult::kDuplicateSequence) == 1);
  (void)first_out;

  PoseFactor future = factor;
  future.sequence = 8;
  future.stamp = 100.04;
  CHECK(bridge.correct(in, future, 100.025, out).result ==
        Fl2BridgeResult::kFutureFactor);
  future.stamp = 100.02;
  CHECK(bridge.correct(in, future, 100.025, out).result ==
        Fl2BridgeResult::kApplied);

  Fl2BridgeOptions disabled_options;
  disabled_options.enabled = false;
  Fl2PoseBridge disabled(disabled_options);
  auto off = disabled.correct(in, factor, in.scan_end_time, out);
  CHECK(off.result == Fl2BridgeResult::kDisabled);
  CHECK(out.T_wl.matrix().isApprox(in.T_wl.matrix(), 1e-12));
  CHECK(out.T_wi.matrix().isApprox(in.T_wi.matrix(), 1e-12));
  CHECK(out.T_wl_propagated.matrix().isApprox(
      in.T_wl_propagated.matrix(), 1e-12));
  expectUnchanged(in, out);

  PoseFrame passthrough_out;
  auto pass = disabled.passthrough(in, passthrough_out,
                                   Fl2BridgeResult::kNoMatchingFactor);
  CHECK(pass.result == Fl2BridgeResult::kNoMatchingFactor);
  CHECK(passthrough_out.T_wl.matrix().isApprox(in.T_wl.matrix(), 1e-12));
  expectUnchanged(in, passthrough_out);

  PoseFactor zero_seq = factor;
  zero_seq.sequence = 0;
  CHECK(bridge.correct(in, zero_seq, in.scan_end_time, out).result ==
        Fl2BridgeResult::kApplied);
  CHECK(bridge.correct(in, zero_seq, in.scan_end_time, out).result ==
        Fl2BridgeResult::kApplied);
}

void testStampSelection() {
  PoseFrame f = makeFrame();
  double stamp = 0.0;
  CHECK(superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2BridgeOptions{}.frame_stamp_source, stamp));
  CHECK_NEAR(stamp, f.image_time, 0.0);
  CHECK(superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2FrameStampSource::kScanEndOrHeader, stamp));
  CHECK_NEAR(stamp, f.scan_end_time, 0.0);
  CHECK(superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2FrameStampSource::kImageTime, stamp));
  CHECK_NEAR(stamp, f.image_time, 0.0);
  f.image_time = 0.0;
  CHECK(!superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2FrameStampSource::kImageTime, stamp));
  f.source = "super-lio";
  CHECK(superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2FrameStampSource::kImageTime, stamp));
  CHECK_NEAR(stamp, f.header_stamp, 0.0);
  f.source = "fl2";
  f.image_time = 100.010;
  f.scan_end_time = 0.0;
  CHECK(superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2FrameStampSource::kScanEndOrHeader, stamp));
  CHECK_NEAR(stamp, f.header_stamp, 0.0);
  f.scan_end_time = std::numeric_limits<double>::quiet_NaN();
  CHECK(!superlivo_a::combo::selectFl2FrameStamp(
      f, Fl2FrameStampSource::kScanEndOrHeader, stamp));
}

#ifdef FL2_BRIDGE_HAS_ROS_MSG
void testRosWholeMessagePreservation() {
  using superlivo_a::combo::Fl2LioFrameMsg;
  Fl2LioFrameMsg original;
  original.header.stamp.sec = 100;
  original.header.stamp.nanosec = 25000000;
  original.header.frame_id = "camera_init";
  original.schema_version = 1;
  original.sequence = 42;
  original.source = "fl2";
  original.scan_beg_time = 99.9;
  original.scan_end_time = 100.025;
  original.image_time = 100.01;
  original.img_time_offset = 0.003;
  original.lidar_time_offset = -0.001;
  original.map_mode = original.MAP_CLOUD_PROXY;
  original.has_world_cloud = true;
  original.has_degeneracy = true;
  original.degeneracy_cond = 12.5;
  original.degeneracy_cond_t = 11.5;
  original.degeneracy_axes = 2;
  original.degeneracy_active = true;
  original.degeneracy_dir_w.x = 0.1;
  original.body_cloud.header.frame_id = "body";
  original.body_cloud.height = 1;
  original.body_cloud.width = 2;
  original.body_cloud.data = {1, 2, 3, 4};
  original.world_cloud = original.body_cloud;
  original.points.resize(1);
  original.points[0].point_w.x = 3.5;
  original.points[0].point_b.y = -1.25;
  original.points[0].normal.z = 0.75;
  original.points[0].has_normal = true;
  original.points[0].covariance = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  original.points[0].has_covariance = true;

  auto& state = original.state;
  state.schema_version = 1;
  state.odom.header.frame_id = "camera_init";
  state.odom.child_frame_id = "imu";
  state.odom.pose.pose.position.x = 10.0;
  state.odom.pose.pose.position.y = -4.0;
  state.odom.pose.pose.position.z = 1.5;
  state.odom.pose.pose.orientation.w = 1.0;
  state.odom.pose.covariance[0] = 0.25;
  state.odom.twist.twist.linear.x = 1.2;
  state.odom.twist.twist.angular.z = 0.03;
  state.odom.twist.covariance[7] = 0.5;
  state.lidar_pose.position.x = 10.11;
  state.lidar_pose.position.y = -4.07;
  state.lidar_pose.position.z = 1.73;
  state.lidar_pose.orientation.w = 1.0;
  state.propagated_pose = state.lidar_pose;
  state.propagated_pose.position.x += 0.2;
  state.extrinsic_il = {1, 0, 0, 0.11, 0, 1, 0, -0.07,
                        0, 0, 1, 0.23, 0, 0, 0, 1};
  state.has_extrinsic_il = true;
  state.bias_gyro = {0.001, 0.002, 0.003};
  state.bias_accel = {0.01, 0.02, 0.03};
  state.gravity_world = {0, 0, -9.81};
  state.inv_expo_time = 77.0;
  state.covariance = {1, 2, 3, 4};
  state.covariance_dim = 19;
  state.has_full_state = true;
  state.has_propagated_state = true;
  state.state_kind = "fl2-19";

  const auto frame = superlivo_a::combo::toFl2PoseFrame(original);
  auto factor = makeFactor();
  factor.stamp = original.scan_end_time;
  PoseFrame corrected;
  const auto outcome =
      correctFl2Pose(frame, factor, frame.scan_end_time, {}, corrected);
  CHECK(outcome.result == Fl2BridgeResult::kApplied);

  Fl2LioFrameMsg changed = original;
  superlivo_a::combo::writeFl2CorrectedPoses(corrected, changed);
  CHECK(changed.header == original.header);
  CHECK(changed.schema_version == original.schema_version);
  CHECK(changed.sequence == original.sequence);
  CHECK(changed.source == original.source);
  CHECK(changed.scan_beg_time == original.scan_beg_time);
  CHECK(changed.scan_end_time == original.scan_end_time);
  CHECK(changed.image_time == original.image_time);
  CHECK(changed.img_time_offset == original.img_time_offset);
  CHECK(changed.lidar_time_offset == original.lidar_time_offset);
  CHECK(changed.body_cloud == original.body_cloud);
  CHECK(changed.world_cloud == original.world_cloud);
  CHECK(changed.points == original.points);
  CHECK(changed.map_mode == original.map_mode);
  CHECK(changed.has_world_cloud == original.has_world_cloud);
  CHECK(changed.has_degeneracy == original.has_degeneracy);
  CHECK(changed.degeneracy_cond == original.degeneracy_cond);
  CHECK(changed.degeneracy_cond_t == original.degeneracy_cond_t);
  CHECK(changed.degeneracy_axes == original.degeneracy_axes);
  CHECK(changed.degeneracy_active == original.degeneracy_active);
  CHECK(changed.degeneracy_dir_w == original.degeneracy_dir_w);

  auto state_without_poses = changed.state;
  auto original_state_without_poses = original.state;
  state_without_poses.odom.pose.pose = geometry_msgs::msg::Pose{};
  original_state_without_poses.odom.pose.pose = geometry_msgs::msg::Pose{};
  state_without_poses.lidar_pose = geometry_msgs::msg::Pose{};
  original_state_without_poses.lidar_pose = geometry_msgs::msg::Pose{};
  state_without_poses.propagated_pose = geometry_msgs::msg::Pose{};
  original_state_without_poses.propagated_pose = geometry_msgs::msg::Pose{};
  CHECK(state_without_poses == original_state_without_poses);
  CHECK(changed.state.odom.pose.covariance ==
        original.state.odom.pose.covariance);
  CHECK(changed.state.odom.twist == original.state.odom.twist);

  Fl2LioFrameMsg passthrough = original;
  superlivo_a::combo::PoseFrame unused;
  Fl2PoseBridge disabled;
  (void)disabled.passthrough(frame, unused);
  // 节点直通时发布 ConstSharedPtr 原消息，不经过任何重编码；因此整条相等。
  CHECK(passthrough == original);
}
#endif

}  // namespace

int main() {
  testIdentityExtrinsicAndFields();
  testNonIdentityExtrinsic();
  testRejections();
  testSequenceAndDisabled();
  testStampSelection();
#ifdef FL2_BRIDGE_HAS_ROS_MSG
  testRosWholeMessagePreservation();
#endif
  if (failures != 0) {
    std::cerr << failures << " assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "fl2_pose_bridge_test: all checks passed\n";
  return EXIT_SUCCESS;
}
