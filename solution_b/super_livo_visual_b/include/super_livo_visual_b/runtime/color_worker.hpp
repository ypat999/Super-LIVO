#pragma once

#include "super_livo_visual_b/runtime/bounded_queue.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace superlivo_b {
namespace runtime {

// 单消费者 FIFO 工作线程。用于把 dense 点云着色从 LIO 密集线程解耦；
// 提交端阻塞而非丢弃任务，确保不丢 dense 点云帧。析构/停止前排空队列。
class ColorWorker {
 public:
  using Task = std::function<void()>;

  struct Stats {
    std::uint64_t submitted{0};
    std::uint64_t executed{0};
    std::uint64_t rejected{0};
    std::uint64_t dropped_oldest{0};
    double busy_s{0.0};
  };

  explicit ColorWorker(std::size_t capacity = 64)
      : queue_(capacity), worker_([this]() { run(); }) {}

  ~ColorWorker() { drainAndStop(); }

  ColorWorker(const ColorWorker&) = delete;
  ColorWorker& operator=(const ColorWorker&) = delete;

  // 阻塞提交，队列满时等待消费者；不会丢弃任务。关闭后拒绝。
  bool submit(Task task) {
    if (!queue_.pushBlocking(std::move(task))) {
      ++rejected_;
      return false;
    }
    ++submitted_;
    return true;
  }

  // 关闭入口并等待队列中所有任务执行完毕。
  void drainAndStop() {
    queue_.close();
    if (worker_.joinable()) worker_.join();
  }

  Stats stats() const {
    Stats out;
    out.submitted = submitted_.load();
    out.executed = executed_.load();
    out.rejected = rejected_.load();
    out.busy_s = busy_s_.load();
    out.dropped_oldest = queue_.stats().dropped_oldest;
    return out;
  }

 private:
  void run() {
    Task task;
    while (queue_.pop(task)) {
      const auto start = std::chrono::steady_clock::now();
      if (task) task();
      const auto end = std::chrono::steady_clock::now();
      const double elapsed =
          std::chrono::duration<double>(end - start).count();
      busy_s_.store(busy_s_.load() + elapsed);
      task = nullptr;
      ++executed_;
    }
  }

  BoundedQueue<Task> queue_;
  std::thread worker_;
  std::atomic<std::uint64_t> submitted_{0};
  std::atomic<std::uint64_t> executed_{0};
  std::atomic<std::uint64_t> rejected_{0};
  std::atomic<double> busy_s_{0.0};
};

}  // namespace runtime
}  // namespace superlivo_b
