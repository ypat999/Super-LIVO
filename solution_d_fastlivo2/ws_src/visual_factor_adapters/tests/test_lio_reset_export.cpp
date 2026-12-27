#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <unistd.h>

#include "../src/c_factor_exporter.cpp"

namespace {

using fast_livo_split_msgs::msg::LioFrame;
using TestExporter = CExporter;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

using TestClaim = TestExporter::TestRetryQueue::Claimed;
using TestKey = TestExporter::TestRetryQueue::Key;

TestClaim claimFromBatch(TestExporter& exporter, const TestKey& key) {
  auto claims = exporter.claimBatchForTest(8);
  auto it = std::find_if(claims.begin(), claims.end(),
                         [&](const TestClaim& claim) { return claim.key == key; });
  require(it != claims.end(), "real snapshot entry found in retry claim batch");
  return *it;
}

LioFrame::SharedPtr lioFrame(double stamp, std::uint64_t sequence) {
  auto frame = std::make_shared<LioFrame>();
  frame->schema_version = LioFrame::SCHEMA_VERSION;
  frame->pose_time = stamp;
  frame->image_cut_time = stamp - 0.05;
  frame->image_time = stamp - 0.05;
  frame->sequence = sequence;
  frame->map_mode = LioFrame::MAP_POINT_VARS;
  frame->has_world_cloud = false;
  frame->state.has_full_state = false;
  frame->state.has_extrinsic_il = true;
  frame->state.extrinsic_il.fill(0.0);
  frame->state.extrinsic_il[0] = 1.0;
  frame->state.extrinsic_il[5] = 1.0;
  frame->state.extrinsic_il[10] = 1.0;
  frame->state.extrinsic_il[15] = 1.0;
  frame->state.odom.pose.pose = fast_livo_split::toMsg(Eigen::Isometry3d::Identity());
  return frame;
}

superlivo_c::FactorSnapshot futureSnapshot(double stamp, std::uint64_t sequence,
                                           std::uint64_t lio_generation) {
  superlivo_c::FactorSnapshot snapshot;
  snapshot.stamp = stamp;
  snapshot.sequence = sequence;
  snapshot.metric_anchored = true;
  snapshot.tracking_valid = true;
  snapshot.generation = 8;
  snapshot.lio_generation = lio_generation;
  snapshot.T_w_i = Eigen::Isometry3d::Identity();
  snapshot.T_i_c = Eigen::Isometry3d::Identity();
  return snapshot;
}

cv::Mat chainMotionImage() {
  cv::Mat image(240, 320, CV_32FC1);
  for (int y = 0; y < image.rows; ++y) {
    for (int x = 0; x < image.cols; ++x) {
      image.at<float>(y, x) = static_cast<float>(
          128.0 +
          18.0 * std::sin(2.0 * M_PI * x / 41.0) *
              std::cos(2.0 * M_PI * y / 37.0) +
          13.0 * std::sin(2.0 * M_PI * x / 23.0 + 0.7) *
              std::cos(2.0 * M_PI * y / 19.0 + 0.3) +
          8.0 * std::sin(2.0 * M_PI * x / 11.0 + 1.1));
    }
  }
  image.convertTo(image, CV_8U);
  return image;
}

superlivo_c::PyramidPtr chainPyramid(const cv::Mat& host_image,
                                     const superlivo_c::Pinhole& cam,
                                     double camera_x) {
  cv::Mat map1(host_image.size(), CV_32FC1);
  cv::Mat map2(host_image.size(), CV_32FC1);
  Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
  T_wc.translation().x() = camera_x;
  for (int y = 0; y < host_image.rows; ++y) {
    for (int x = 0; x < host_image.cols; ++x) {
      const Eigen::Vector3d ray = cam.unprojectNormalized(x, y);
      const Eigen::Vector3d p_cur = ray * (5.0 / ray.z());
      const Eigen::Vector2d uv_host = cam.project(T_wc * p_cur);
      map1.at<float>(y, x) = static_cast<float>(uv_host.x());
      map2.at<float>(y, x) = static_cast<float>(uv_host.y());
    }
  }
  cv::Mat current;
  cv::remap(host_image, current, map1, map2, cv::INTER_LINEAR,
            cv::BORDER_REFLECT101);
  return superlivo_c::Pyramid::build(current, 3);
}

struct ChainGeneration {
  std::uint64_t map_generation;
  std::uint64_t lio_generation;
  double minimum_host_stamp;
  superlivo_c::FactorSnapshot snapshot;
};

std::vector<ChainGeneration> produceContinuousResetChain() {
  using namespace superlivo_c;
  Pinhole cam(200.0, 200.0, 160.0, 120.0, 320, 240, {});
  SelectorOptions selector;
  selector.min_gradient = 10.0f;
  selector.max_points = 300;
  MetricTrackingOptions metric;
  metric.use_external_depth = true;
  metric.min_host_interval_s = 0.0;
  metric.retire_after_consecutive_failures = 100;
  metric.reset_after_consecutive_tracking_failures = 3;
  metric.rotation_prior_weight = 0.0;
  MetricFrontend frontend(cam, Eigen::Isometry3d::Identity(), TrackerOptions(),
                          selector, KeyframeOptions(), StereoDepthOptions(),
                          metric);
  std::uint64_t lio_generation = 1;
  double camera_x = 0.0;
  frontend.setPoseCallback([&](double stamp, MetricPose& pose) {
    pose.stamp = stamp;
    pose.generation = lio_generation;
    pose.T_w_i = Eigen::Isometry3d::Identity();
    pose.T_w_i.translation().x() = camera_x;
    pose.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });
  frontend.setDepthCallback([](double, const Eigen::Vector2d&, double& z,
                               double& variance) {
    z = 5.0;
    variance = 0.01;
    return true;
  });
  const cv::Mat image = chainMotionImage();
  const auto blank = Pyramid::build(cv::Mat(240, 320, CV_8UC1,
                                            cv::Scalar(40)), 3);
  frontend.processFrame(10.0, chainPyramid(image, cam, 0.0));
  std::vector<ChainGeneration> chain;
  for (int round = 0; round < 2; ++round) {
    const double base = 11.0 + round;
    bool reset = false;
    for (int i = 1; i <= 4; ++i) {
      const auto report = frontend.processFrame(base + 0.1 * i, blank);
      reset = reset || report.map_reset;
    }
    require(reset, "C chain round resets");
    camera_x += 0.05;
    require(frontend.processFrame(base + 0.6,
                                 chainPyramid(image, cam, camera_x))
                    .new_points > 0,
            "C chain recovery seeds new points");
    camera_x += 0.05;
    const auto tracked = frontend.processFrame(
        base + 0.7, chainPyramid(image, cam, camera_x));
    require(!tracked.snapshot.observations.empty(),
            "C chain has real observations after recovery");
    chain.push_back({tracked.map_generation, 1, base + 0.6,
                     tracked.snapshot});
  }
  lio_generation = 2;
  camera_x += 0.05;
  const auto lio_reset = frontend.processFrame(
      12.8, chainPyramid(image, cam, camera_x));
  require(lio_reset.map_reset && lio_reset.lio_generation == 2,
          "C chain receives LIO generation reset after two C resets");
  camera_x += 0.05;
  frontend.processFrame(12.9, chainPyramid(image, cam, camera_x));
  camera_x += 0.05;
  const auto after = frontend.processFrame(
      13.0, chainPyramid(image, cam, camera_x));
  require(!after.snapshot.observations.empty(),
          "C chain has observations after LIO reset");
  chain.push_back({after.map_generation, 2, 12.8, after.snapshot});

  std::uint64_t previous_map = 0;
  for (const auto& generation : chain) {
    require(generation.map_generation > previous_map,
            "C chain map generations are strictly increasing");
    for (const auto& obs : generation.snapshot.observations) {
      require(obs.generation == generation.map_generation,
              "C chain observation map generation");
      require(obs.host_stamp >= generation.minimum_host_stamp,
              "C chain observation uses only current-generation host");
      require(obs.rho > 0.0 && std::isfinite(obs.rho),
              "C chain observation has finite positive metric rho");
    }
    previous_map = generation.map_generation;
  }
  return chain;
}

cv::Mat metricScaleMotionImage() {
  cv::Mat image(240, 320, CV_32FC1);
  for (int y = 0; y < image.rows; ++y) {
    for (int x = 0; x < image.cols; ++x) {
      const double value = 128.0 +
          18.0 * std::sin(2.0 * M_PI * x / 41.0) *
              std::cos(2.0 * M_PI * y / 37.0) +
          13.0 * std::sin(2.0 * M_PI * x / 23.0 + 0.7) *
              std::cos(2.0 * M_PI * y / 19.0 + 0.3) +
          8.0 * std::sin(2.0 * M_PI * x / 11.0 + 1.1);
      image.at<float>(y, x) = static_cast<float>(value);
    }
  }
  image.convertTo(image, CV_8U);
  return image;
}

superlivo_c::PyramidPtr metricScaleTranslatedPyramid(
    const cv::Mat& host, const superlivo_c::Pinhole& cam, double depth_z,
    double translation) {
  cv::Mat map1(host.size(), CV_32FC1);
  cv::Mat map2(host.size(), CV_32FC1);
  for (int y = 0; y < host.rows; ++y) {
    for (int x = 0; x < host.cols; ++x) {
      const Eigen::Vector3d ray = cam.unprojectNormalized(x, y);
      const Eigen::Vector3d current_point = ray * (depth_z / ray.z());
      const Eigen::Vector3d host_point =
          current_point + Eigen::Vector3d(translation, 0.0, 0.0);
      map1.at<float>(y, x) = static_cast<float>(cam.project(host_point).x());
      map2.at<float>(y, x) = static_cast<float>(cam.project(host_point).y());
    }
  }
  cv::Mat current;
  cv::remap(host, current, map1, map2, cv::INTER_LINEAR,
            cv::BORDER_REFLECT101);
  return superlivo_c::Pyramid::build(current, 3);
}

superlivo_c::FactorSnapshot produceMetricScaleSnapshot(
    double scale, std::uint64_t sequence) {
  namespace sc = superlivo_c;
  sc::Pinhole cam(200.0, 200.0, 160.0, 120.0, 320, 240, {});
  sc::SelectorOptions selector;
  selector.min_gradient = 10.0f;
  selector.max_points = 300;
  sc::StereoDepthOptions stereo;
  stereo.min_depth = 0.4;
  stereo.max_depth = 80.0;  // Fixed across scales; covers 5*7.5=37.5 m.
  sc::MetricTrackingOptions metric;
  metric.use_external_depth = true;
  metric.min_host_interval_s = 0.0;
  metric.retire_after_consecutive_failures = 100;
  metric.reset_after_consecutive_tracking_failures = 3;
  metric.rotation_prior_weight = 0.0;
  sc::MetricFrontend frontend(cam, Eigen::Isometry3d::Identity(),
                              sc::TrackerOptions(), selector,
                              sc::KeyframeOptions(), stereo, metric);
  const Eigen::Isometry3d T_wc_host = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_wc_current = Eigen::Isometry3d::Identity();
  T_wc_current.translation().x() = 0.1 * scale;
  frontend.setPoseCallback([&](double stamp, sc::MetricPose& pose) {
    pose.stamp = stamp;
    pose.generation = 0;
    pose.T_w_i = stamp < 10.05 ? T_wc_host : T_wc_current;
    pose.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });
  frontend.setDepthCallback([&](double, const Eigen::Vector2d&, double& z,
                                double& variance) {
    z = 5.0 * scale;
    variance = 0.01;
    return true;
  });
  const cv::Mat host_image = metricScaleMotionImage();
  const auto first = frontend.processFrame(
      10.0, sc::Pyramid::build(host_image, 3));
  require(first.new_points > 10,
          "scale chain seeds real metric landmarks: selected=" +
              std::to_string(first.selected) +
              " dq=" + std::to_string(first.depth_queries) +
              " dh=" + std::to_string(first.depth_hits) +
              " created=" + std::to_string(first.new_points) +
              " reason=" + first.reason);
  const auto second = frontend.processFrame(
      10.1, metricScaleTranslatedPyramid(
                host_image, cam, 5.0 * scale, 0.1 * scale));
  require(second.tracking_valid && second.snapshot.observations.size() >= 12,
          "scale chain tracks and exports real metric observations: candidates=" +
              std::to_string(second.candidates) +
              " inliers=" + std::to_string(second.inliers) +
              " obs=" + std::to_string(second.snapshot.observations.size()) +
              " geometry_gated=" + std::to_string(second.geometry_gated) +
              " reason=" + second.reason);
  auto snapshot = second.snapshot;
  snapshot.sequence = sequence;
  return snapshot;
}

fast_livo_split_msgs::msg::VisualFactor publishMetricScaleFactor(
    const rclcpp::Node::SharedPtr& node,
    const superlivo_c::FactorSnapshot& snapshot) {
  auto scale_node = std::make_shared<rclcpp::Node>(
      "metric_scale_exporter_" + std::to_string(snapshot.sequence) + "_" +
          std::to_string(::getpid()));
  scale_node->declare_parameter("split.snapshot_retry_enabled", false);
  scale_node->declare_parameter("split.min_observations", 12);
  scale_node->declare_parameter("split.max_factor_age_s", 0.25);
  scale_node->declare_parameter("c.depth_source", "lio_scan");
  scale_node->declare_parameter("c.external_depth_mode", "off");
  scale_node->declare_parameter("c.metric_pose_wait_s", 0.0);
  scale_node->declare_parameter(
      "super_livo_visual.odom.tum_save_dir",
      "/tmp/super_livo_scale_test_" + std::to_string(::getpid()));
  const std::string topic = "/metric_scale_test_" +
      std::to_string(snapshot.sequence);
  scale_node->declare_parameter("split.factor_topic", topic);
  CExporter exporter(scale_node);
  auto host_frame = lioFrame(10.0, 1);
  host_frame->state.odom.pose.pose =
      fast_livo_split::toMsg(Eigen::Isometry3d::Identity());
  Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();
  T_current.translation().x() = snapshot.T_w_i.translation().x();
  auto current_frame = lioFrame(10.1, 2);
  current_frame->state.odom.pose.pose = fast_livo_split::toMsg(T_current);
  exporter.onLioFrameForTest(host_frame);
  exporter.onLioFrameForTest(current_frame);
  fast_livo_split_msgs::msg::VisualFactor published;
  int received = 0;
  auto subscription = node->create_subscription<
      fast_livo_split_msgs::msg::VisualFactor>(
          topic, rclcpp::QoS(20).best_effort(),
          [&](const fast_livo_split_msgs::msg::VisualFactor& msg) {
            published = msg;
            ++received;
          });
  for (int i = 0; i < 40; ++i) {
    rclcpp::spin_some(node);
    rclcpp::spin_some(scale_node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto result = exporter.processForTest(snapshot);
  require(result == TestExporter::TestRetryQueue::ProcessResult::kPublished,
          "scaled real snapshot publishes through exporter");
  for (int i = 0; i < 50 && received == 0; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  require(received == 1 && published.observations.size() >= 12,
          "actual exporter ROS message contains scaled observations");
  return published;
}

void testMetricScaleInitializationAndExport(
    const rclcpp::Node::SharedPtr& node) {
  const std::vector<double> scales{0.5, 2.0, 7.5};
  std::unordered_map<std::uint64_t, superlivo_c::ReprojectionObservation> base;
  std::unordered_map<std::uint64_t, geometry_msgs::msg::Point> base_world;
  for (size_t index = 0; index < scales.size(); ++index) {
    const double scale = scales[index];
    auto snapshot = produceMetricScaleSnapshot(scale, 900 + index);
    const auto factor = publishMetricScaleFactor(node, snapshot);
    std::unordered_map<std::uint64_t,
                       fast_livo_split_msgs::msg::VisualObservation> messages;
    for (const auto& obs : factor.observations) messages.emplace(obs.point_id, obs);
    std::size_t common_ids = 0;
    for (const auto& original : snapshot.observations) {
      const auto it = messages.find(original.landmark_id);
      require(it != messages.end(), "every tracked landmark reaches ROS factor");
      const auto& msg = it->second;
      require(msg.host_stamp == original.host_stamp &&
                  msg.depth_source == "metric_stereo" &&
                  !msg.depth_valid,
              "missing scan preserves verified metric-rho source");
      require(std::abs(msg.ray_camera.x - original.bearing.x()) < 1e-12 &&
                  std::abs(msg.ray_camera.y - original.bearing.y()) < 1e-12 &&
                  std::abs(msg.ray_camera.z - original.bearing.z()) < 1e-12,
              "exported ray matches frontend landmark bearing");
      if (index == 0) {
        base.emplace(original.landmark_id, original);
        base_world.emplace(original.landmark_id, msg.point_w);
      } else {
        const auto base_it = base.find(original.landmark_id);
        const auto bw_it = base_world.find(original.landmark_id);
        if (base_it == base.end() || bw_it == base_world.end()) continue;
        ++common_ids;
        const auto& b = base_it->second;
        const auto& bw = bw_it->second;
        const double relative_scale = scale / scales[0];
        const double expected_rho = b.rho / relative_scale;
        require(std::abs(original.rho - expected_rho) <=
                    2e-4 * std::max(expected_rho, 1e-6),
                "frontend rho scales inversely with metric z");
        require(std::abs(original.uv.x() - b.uv.x()) < 0.08 &&
                    std::abs(original.uv.y() - b.uv.y()) < 0.08 &&
                    std::abs(msg.u - b.uv.x()) < 0.08 &&
                    std::abs(msg.v - b.uv.y()) < 0.08,
                "frontend and exported current pixels are scale invariant");
        const double world_error = std::hypot(
            msg.point_w.x - relative_scale * bw.x,
            msg.point_w.y - relative_scale * bw.y,
            msg.point_w.z - relative_scale * bw.z);
        require(world_error <= 0.03 * relative_scale + 1e-9,
                "actual exporter world point scales with metric scale");
      }
    }
    require(index == 0 || common_ids >= 12,
            "scale comparison checks at least 12 common real landmark IDs");
  }
}

void testConsecutiveCResetsThenLioResetChain(
    CExporter& exporter, const rclcpp::Node::SharedPtr& node) {
  const auto chain = produceContinuousResetChain();
  require(chain.size() == 3, "two C generations plus one LIO generation");
  auto old_snapshot = chain[1].snapshot;
  old_snapshot.sequence = 700;
  old_snapshot.lio_generation = exporter.testState().lio_generation;
  old_snapshot.stamp = 40.0;
  exporter.onSnapshotForTest(old_snapshot);
  const TestKey same_key{40.0, 700};
  const auto old_claim = claimFromBatch(exporter, same_key);
  require(exporter.payloadMatchesClaimForTest(old_claim),
          "continuous-chain old payload belongs to exact old claim");

  exporter.onLioFrameForTest(lioFrame(9.0, 90));
  require(exporter.testState().resets >= 1,
          "continuous-chain LIO reset executed");
  require(!exporter.isClaimActiveForTest(old_claim),
          "continuous-chain old claim invalidated by LIO reset");

  auto new_snapshot = chain[2].snapshot;
  new_snapshot.sequence = same_key.sequence;
  new_snapshot.lio_generation = exporter.testState().lio_generation;
  new_snapshot.stamp = same_key.stamp;
  exporter.onSnapshotForTest(new_snapshot);
  const auto new_claim = claimFromBatch(exporter, same_key);
  require(new_claim.key == old_claim.key &&
              new_claim.generation != old_claim.generation,
          "same stamp/sequence starts a distinct post-reset claim epoch");
  require(exporter.payloadMatchesClaimForTest(new_claim),
          "new-generation same-key payload retained");
  exporter.completeStaleClaimForTest(old_claim);
  require(exporter.payloadMatchesClaimForTest(new_claim) &&
              exporter.isClaimActiveForTest(new_claim),
          "late old chain completion cannot remove same-key new payload");
  exporter.completeStaleClaimForTest(new_claim);
  (void)node;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int failures = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("test_lio_reset_export");
    node->declare_parameter("split.snapshot_retry_enabled", true);
    node->declare_parameter("split.snapshot_retry_capacity", 8);
    node->declare_parameter("split.snapshot_retry_max_attempts", 4);
    node->declare_parameter("split.snapshot_retry_max_wait_s", 100.0);
    node->declare_parameter("c.metric_pose_wait_s", 0.0);
    node->declare_parameter("c.external_depth_mode", "off");
    node->declare_parameter(
        "super_livo_visual.odom.tum_save_dir",
        "/tmp/super_livo_lio_reset_test_" + std::to_string(::getpid()));

    CExporter exporter(node);
    exporter.onLioFrameForTest(lioFrame(10.0, 1));
    exporter.onLioFrameForTest(lioFrame(10.1, 2));
    auto before = exporter.testState();
    require(before.history_size == 2 && before.scans_size == 2,
            "two valid LIO frames seed history and scans");

    exporter.enqueueMetricImageForTest(10.05);
    exporter.enqueueMetricImageForTest(10.08);
    exporter.setCurrentCMapGenerationForTest(7);

    const auto waiting = futureSnapshot(30.0, 100, 0);
    exporter.onSnapshotForTest(waiting);
    auto waiting_state = exporter.testState();
    require(waiting_state.retry_waiting == 1 && waiting_state.payload_size == 1,
            "future snapshot creates a real retry payload");

    const auto old_key =
        visual_factor_adapters::SnapshotRetryQueue::Key{31.0, 101};
    const auto old_claim = exporter.claimForTest(old_key);
    require(old_claim.has_value(), "old-generation in-flight claim created");
    require(exporter.isClaimActiveForTest(*old_claim),
            "old claim active before LIO reset");
    exporter.setPublishInFlightForTest(1);

    auto reset_done = std::async(std::launch::async, [&]() {
      exporter.onLioFrameForTest(lioFrame(9.0, 3));
    });
    bool saw_wait = false;
    for (int i = 0; i < 200; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if (exporter.testState().reset_in_progress) {
        saw_wait = true;
        break;
      }
    }
    require(saw_wait, "backward LIO time enters reset");
    auto blocked = exporter.testState();
    if (blocked.resets != 0 || blocked.history_size != 2) {
      std::cerr << "FAIL: reset did not wait for the publish reservation\n";
      ++failures;
    }

    exporter.releasePublishForTest();
    require(reset_done.wait_for(std::chrono::seconds(5)) ==
                std::future_status::ready,
            "LIO reset finishes after publish reservation release");
    reset_done.get();

    const auto after = exporter.testState();
    if (after.history_size != 1 || after.scans_size != 1 ||
        after.lio_generation != 1 || after.resets != 1 ||
        after.c_map_generation != 0) {
      std::cerr << "FAIL: reset history/scans/generation state\n";
      ++failures;
    }
    if (after.image_queue_size != 0 || after.reset_dropped_images != 2) {
      std::cerr << "FAIL: reset clears the metric image FIFO\n";
      ++failures;
    }
    if (after.retry_waiting != 0 || after.retry_in_flight != 0 ||
        after.payload_size != 0) {
      std::cerr << "FAIL: reset clears retry queue and payload store\n";
      ++failures;
    }
    if (after.published != 0 || after.publish_in_flight != 0) {
      std::cerr << "FAIL: reset/publish reservation counters\n";
      ++failures;
    }
    if (exporter.isClaimActiveForTest(*old_claim)) {
      std::cerr << "FAIL: old in-flight claim survived LIO reset\n";
      ++failures;
    }
    if (exporter.completeStaleClaimForTest(*old_claim)) {
      std::cerr << "FAIL: late old claim completion emitted a new terminal\n";
      ++failures;
    }

    superlivo_c::MetricPose pose;
    if (exporter.queryMetricPoseForTest(10.05, pose)) {
      std::cerr << "FAIL: post-reset query clamped to cleared old history\n";
      ++failures;
    }
    exporter.onLioFrameForTest(lioFrame(9.1, 4));
    if (!exporter.queryMetricPoseForTest(9.05, pose) || pose.generation != 1) {
      std::cerr << "FAIL: new history query uses LIO generation 1\n";
      ++failures;
    }

    // The same stamp/sequence can appear in the new generation. A late old
    // claim completion must not erase the replacement payload.
    auto replacement_snapshot = waiting;
    replacement_snapshot.stamp = 31.0;
    replacement_snapshot.sequence = 101;
    replacement_snapshot.lio_generation = 1;
    exporter.onSnapshotForTest(replacement_snapshot);
    auto replacement = exporter.testState();
    if (replacement.retry_waiting != 1 || replacement.payload_size != 1) {
      std::cerr << "FAIL: same-key new-generation payload was not retained\n";
      ++failures;
    }
    exporter.completeStaleClaimForTest(*old_claim);
    replacement = exporter.testState();
    if (replacement.payload_size != 1 || replacement.retry_waiting != 1) {
      std::cerr << "FAIL: old completion deleted new-generation payload\n";
      ++failures;
    }

    const auto old_snapshot = futureSnapshot(9.05, 102, 0);
    const auto result = exporter.processForTest(old_snapshot);
    if (result != visual_factor_adapters::SnapshotRetryQueue::ProcessResult::
                     kStaleGeneration ||
        exporter.testState().published != 0) {
      std::cerr << "FAIL: old LIO-generation snapshot reached publication\n";
      ++failures;
    }

    // A C estimator/process restart also restarts sequence and map generation.
    // Unlike LIO reset, continuous LIO history remains valid.
    exporter.onLioFrameForTest(lioFrame(9.2, 5));
    exporter.setCurrentCMapGenerationForTest(20);
    auto old_c_session = futureSnapshot(40.0, 500, 1);
    old_c_session.generation = 20;
    exporter.onSnapshotForTest(old_c_session);
    const TestKey c_same_key{40.0, 500};
    const auto old_c_claim = claimFromBatch(exporter, c_same_key);
    require(exporter.payloadMatchesClaimForTest(old_c_claim),
            "old C-session payload belongs to exact old claim");
    auto restarted = futureSnapshot(10.0, 1, 1);
    restarted.generation = 1;
    exporter.onSnapshotForTest(restarted);
    const auto restart_state = exporter.testState();
    if (restart_state.c_sequence_restarts != 1 ||
        restart_state.c_map_generation != 1 ||
        restart_state.retry_waiting != 1 || restart_state.payload_size != 1 ||
        restart_state.history_size < 2 ||
        exporter.isClaimActiveForTest(old_c_claim)) {
      std::cerr << "FAIL: C sequence/map restart did not isolate old claims "
                   "while preserving LIO history\n";
      ++failures;
    }
    auto restarted_next = futureSnapshot(10.1, 2, 1);
    restarted_next.generation = 2;
    exporter.onSnapshotForTest(restarted_next);
    auto replacement_c_session = futureSnapshot(
        c_same_key.stamp, c_same_key.sequence, 1);
    replacement_c_session.generation = 3;
    exporter.onSnapshotForTest(replacement_c_session);
    const auto new_c_claim = claimFromBatch(exporter, c_same_key);
    require(new_c_claim.key == old_c_claim.key &&
                new_c_claim.generation != old_c_claim.generation &&
                exporter.payloadMatchesClaimForTest(new_c_claim),
            "C restart permits same-key replacement in a new claim epoch");
    exporter.completeStaleClaimForTest(old_c_claim);
    require(exporter.payloadMatchesClaimForTest(new_c_claim) &&
                exporter.isClaimActiveForTest(new_c_claim),
            "old C-session completion cannot remove same-key new payload");
    exporter.completeStaleClaimForTest(new_c_claim);
    if (exporter.testState().c_sequence_restarts != 1) {
      std::cerr << "FAIL: new C sequence was not accepted monotonically\n";
      ++failures;
    }

    testConsecutiveCResetsThenLioResetChain(exporter, node);
    testMetricScaleInitializationAndExport(node);

    std::cout << "test_lio_reset_export: failures=" << failures << "\n";
  } catch (const std::exception& error) {
    std::cerr << "EXCEPTION: " << error.what() << "\n";
    ++failures;
  }
  rclcpp::shutdown();
  return failures == 0 ? 0 : 1;
}
