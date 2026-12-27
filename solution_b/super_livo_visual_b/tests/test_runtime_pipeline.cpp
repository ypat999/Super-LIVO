#include "super_livo_visual_b/runtime/bounded_queue.hpp"
#include "super_livo_visual_b/runtime/color_worker.hpp"
#include "super_livo_visual_b/runtime/exposure_pose_buffer.hpp"
#include "super_livo_visual_b/runtime/visual_commit_policy.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

int g_failures = 0;

void expect(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << std::endl;
    ++g_failures;
  }
}

bool near(double a, double b, double tolerance = 1e-9) {
  return std::abs(a - b) <= tolerance;
}

void testBoundedQueue() {
  superlivo_b::runtime::BoundedQueue<int> queue(2);
  expect(queue.push(1), "push 1 accepted");
  expect(queue.push(2), "push 2 accepted");
  // 满时丢弃最旧元素 1。
  expect(queue.push(3), "push 3 accepted with drop");
  const auto stats_drop = queue.stats();
  expect(stats_drop.dropped_oldest == 1, "dropped_oldest == 1");
  expect(queue.size() == 2, "queue size stays capacity");

  int value = 0;
  expect(queue.pop(value) && value == 2, "pop returns 2");
  expect(queue.pop(value) && value == 3, "pop returns 3");

  // pushBlocking 在满时等待消费者，不丢元素。
  expect(queue.pushBlocking(10), "pushBlocking 10");
  expect(queue.pushBlocking(11), "pushBlocking 11");
  std::thread consumer([&queue]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    int out = 0;
    queue.pop(out);
  });
  std::thread producer([&queue]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    queue.pushBlocking(12);
  });
  consumer.join();
  producer.join();
  queue.close();
  int popped = 0;
  while (queue.pop(value)) {
    ++popped;
  }
  expect(popped == 2, "blocking push/pop preserved accepted elements");
  const auto stats_closed = queue.stats();
  expect(stats_closed.pushed == 6, "pushed count");
  expect(stats_closed.popped == 5, "popped count");
}

void testExposurePoseBuffer() {
  using Superpose = superlivo_b::runtime::ExposurePoseBuffer;
  using Sample = superlivo_b::runtime::TimedPoseSample;
  Superpose buffer;
  Superpose::Options options;
  options.max_endpoint_error_s = 0.02;
  options.max_interval_gap_s = 0.2;
  buffer.setOptions(options);

  std::vector<Sample> samples(2);
  samples[0].time = 10.0;
  samples[0].p_wb = Eigen::Vector3d(0.0, 0.0, 0.0);
  samples[1].time = 10.1;
  samples[1].p_wb = Eigen::Vector3d(1.0, 0.0, 0.0);
  std::string reason;
  expect(buffer.load(samples, reason), "load two samples");
  expect(buffer.size() == 2, "buffer size");

  const auto mid = buffer.query(10.05);
  expect(mid.ok, "mid query ok");
  expect(near(mid.pose.p_wb.x(), 0.5), "mid position x=0.5");
  expect(mid.error == 0.0, "mid error zero");

  const auto snap = buffer.query(10.11);
  expect(snap.ok, "endpoint tolerance snap ok");
  expect(near(snap.queried_stamp, 10.1), "snap clamps to endpoint");
  expect(near(snap.error, 0.0), "snap success clears query error");

  const auto outside = buffer.query(10.5);
  expect(!outside.ok, "outside rejected");
  expect(outside.reason == "IMAGE_OUTSIDE_PROPAGATION_INTERVAL",
         "outside reason");

  Superpose short_gap;
  Superpose::Options short_options = options;
  short_options.max_interval_gap_s = 0.05;
  short_gap.setOptions(short_options);
  samples[1].time = 10.2;
  expect(short_gap.load(samples, reason), "load gap samples");
  const auto gap = short_gap.query(10.05);
  expect(!gap.ok, "wide gap rejected");
  expect(gap.reason == "PROPAGATION_INTERVAL_TOO_LARGE", "gap reason");

  Superpose empty;
  expect(!empty.load({}, reason), "empty load rejected");
  expect(reason == "NO_PROPAGATION_STATES", "empty reason");
  expect(!empty.query(1.0).ok, "empty query rejected");
}

void testVisualCommitPolicy() {
  using Policy = superlivo_b::runtime::VisualCommitPolicy;
  Policy::Options options;
  Policy disabled(options);
  const Eigen::Matrix<double, 6, 6> identity =
      Eigen::Matrix<double, 6, 6>::Identity();
  auto decision = disabled.decide(true, identity);
  expect(!decision.enabled, "disabled policy not enabled");
  expect(decision.max_translation_delta_m < 0.0, "disabled unlimited translation");
  expect(decision.reason == "COMMIT_POLICY_DISABLED", "disabled reason");

  options.enabled = true;
  Policy policy(options);
  decision = policy.decide(true, identity);
  expect(decision.enabled && !decision.degraded, "identity is healthy");
  expect(near(decision.max_translation_delta_m, 0.10), "healthy translation gate");
  expect(near(decision.max_rotation_delta_deg, 2.0), "healthy rotation gate");

  Eigen::Matrix<double, 6, 6> degenerate =
      Eigen::Matrix<double, 6, 6>::Identity();
  degenerate(3, 3) = 1e-9;  // 弱平移方向
  decision = policy.decide(true, degenerate);
  expect(decision.degraded, "weak direction detected as degenerate");
  expect(near(decision.max_translation_delta_m, 0.50), "degraded translation gate");
  expect(near(decision.max_rotation_delta_deg, 10.0), "degraded rotation gate");

  decision = policy.decide(false, identity);
  expect(decision.degraded && !decision.lidar_information_used,
         "missing lidar info uses degraded gate");
  expect(decision.reason == "LIDAR_INFORMATION_UNAVAILABLE_DEGRADED",
         "unavailable reason");
  const auto stats = policy.stats();
  expect(stats.decisions == 3, "decision counter");
  expect(stats.healthy == 1 && stats.degraded == 1 && stats.unavailable == 1,
         "decision categories");
}

void testColorWorker() {
  superlivo_b::runtime::ColorWorker worker(2);
  // 回归：pushBlocking 入队必须唤醒等待中的消费者，不能等到 close 才执行。
  worker.submit([]() {});
  const auto wake_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while (worker.stats().executed == 0 &&
         std::chrono::steady_clock::now() < wake_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  expect(worker.stats().executed == 1,
         "blocking push wakes consumer before close");
  std::mutex mutex;
  std::vector<int> order;
  for (int i = 0; i < 6; ++i) {
    // 容量只有 2，提交端必须阻塞等待；所有任务都应完整执行且保持 FIFO。
    expect(worker.submit([&mutex, &order, i]() {
             std::this_thread::sleep_for(std::chrono::milliseconds(2));
             std::lock_guard<std::mutex> lock(mutex);
             order.push_back(i);
           }),
           "submit task");
  }
  worker.drainAndStop();
  expect(order.size() == 6, "all color tasks executed");
  bool ordered = true;
  for (std::size_t i = 0; i < order.size(); ++i) {
    if (order[i] != static_cast<int>(i)) ordered = false;
  }
  expect(ordered, "color tasks FIFO order");
  const auto stats = worker.stats();
  expect(stats.submitted == 7 && stats.executed == 7 && stats.rejected == 0,
         "color worker stats");
  expect(stats.dropped_oldest == 0, "color worker never drops tasks");
}

}  // namespace

int main() {
  testBoundedQueue();
  testExposurePoseBuffer();
  testVisualCommitPolicy();
  testColorWorker();
  if (g_failures != 0) {
    std::cerr << g_failures << " failure(s)" << std::endl;
    return 1;
  }
  std::cout << "runtime pipeline tests passed" << std::endl;
  return 0;
}
