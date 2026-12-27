#pragma once

#include <cstdint>
#include <mutex>

#include "fast_livo_split_msgs/msg/lio_frame.hpp"

namespace fast_livo_split {

struct IntraFrame {
  uint64_t sequence{0};
  fast_livo_split_msgs::msg::LioFrame message;
};

// Latest-only, thread-safe handoff. The ROS message owns all point vectors and
// cloud data, so no mapper pointer escapes the LIO callback.
class IntraFrameMailbox {
 public:
  void push(fast_livo_split_msgs::msg::LioFrame frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++pushed_;
    if (has_value_ && !consumed_) ++overwritten_;
    latest_ = std::move(frame);
    has_value_ = true;
    consumed_ = false;
  }

  bool consume(uint64_t& last_sequence, IntraFrame& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_value_ || consumed_ || latest_.sequence == last_sequence) return false;
    out.sequence = latest_.sequence;
    out.message = latest_;
    last_sequence = latest_.sequence;
    consumed_ = true;
    ++consumed_;
    return true;
  }

  struct Stats { uint64_t pushed, consumed, overwritten; };
  Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {pushed_, consumed_count_, overwritten_};
  }

 private:
  mutable std::mutex mutex_;
  fast_livo_split_msgs::msg::LioFrame latest_;
  bool has_value_{false}, consumed_{false};
  uint64_t pushed_{0}, consumed_count_{0}, overwritten_{0};
};

}  // namespace fast_livo_split
