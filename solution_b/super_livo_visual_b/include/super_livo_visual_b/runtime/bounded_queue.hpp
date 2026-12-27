#pragma once

#include <algorithm>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>

namespace superlivo_b {
namespace runtime {

// 线程安全有界队列，供 B 独立运行层的图像/着色任务解耦使用。
// push 在满时丢弃最旧元素（用于非关键图像候选），pushBlocking 则等待空位，
// 保证不允许丢帧的 dense 着色任务完整执行。
template <typename T>
class BoundedQueue {
 public:
  struct Stats {
    std::uint64_t pushed{0};
    std::uint64_t popped{0};
    std::uint64_t dropped_oldest{0};
    std::uint64_t rejected_closed{0};
    std::size_t max_depth{0};
  };

  explicit BoundedQueue(std::size_t capacity = 8)
      : capacity_(std::max<std::size_t>(1, capacity)) {}

  // 非阻塞入队；满时丢弃最旧元素并继续。返回是否成功入队。
  bool push(T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      ++stats_.rejected_closed;
      return false;
    }
    if (items_.size() >= capacity_) {
      items_.pop_front();
      ++stats_.dropped_oldest;
    }
    items_.push_back(std::move(value));
    ++stats_.pushed;
    stats_.max_depth = std::max(stats_.max_depth, items_.size());
    cv_.notify_one();
    return true;
  }

  // 阻塞入队；队列满时等待空位，直到成功或被关闭。不会丢弃已有元素。
  bool pushBlocking(T value) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [&] { return closed_ || items_.size() < capacity_; });
    if (closed_) {
      ++stats_.rejected_closed;
      return false;
    }
    items_.push_back(std::move(value));
    ++stats_.pushed;
    stats_.max_depth = std::max(stats_.max_depth, items_.size());
    cv_.notify_one();
    return true;
  }

  // 阻塞出队；队列为空且未关闭时等待。关闭且已排空时返回 false。
  bool pop(T& out) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [&] { return closed_ || !items_.empty(); });
    if (items_.empty()) return false;
    out = std::move(items_.front());
    items_.pop_front();
    ++stats_.popped;
    cv_.notify_one();
    return true;
  }

  void close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
    }
    cv_.notify_all();
  }

  bool closed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_;
  }

  std::size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return items_.size();
  }

  std::size_t capacity() const { return capacity_; }

  Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }

 private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<T> items_;
  bool closed_{false};
  Stats stats_;
};

}  // namespace runtime
}  // namespace superlivo_b
