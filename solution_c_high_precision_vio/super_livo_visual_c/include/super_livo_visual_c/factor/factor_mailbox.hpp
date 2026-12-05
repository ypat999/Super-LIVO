// ============================================================================
// 方案 C · 有界因子快照邮箱（VIO worker -> LIO process thread）
// ============================================================================
#pragma once

#include <cstdint>
#include <mutex>

#include "super_livo_visual_c/factor/reprojection_factor.hpp"

namespace superlivo_c {

class FactorMailbox {
 public:
  void push(FactorSnapshot snapshot) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_.sequence != 0 && latest_.sequence != last_consumed_) {
      ++overwritten_;
    }
    snapshot.sequence = ++pushed_;
    latest_ = std::move(snapshot);
  }

  bool consumeLatest(std::uint64_t& last_sequence, FactorSnapshot& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_.sequence == 0 || latest_.sequence == last_sequence) return false;
    out = latest_;
    last_sequence = latest_.sequence;
    last_consumed_ = latest_.sequence;
    ++consumed_;
    return true;
  }

  struct Stats {
    std::uint64_t pushed{0};
    std::uint64_t consumed{0};
    std::uint64_t overwritten{0};
  };

  Stats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {pushed_, consumed_, overwritten_};
  }

 private:
  mutable std::mutex mutex_;
  FactorSnapshot latest_;
  std::uint64_t pushed_{0};
  std::uint64_t consumed_{0};
  std::uint64_t overwritten_{0};
  std::uint64_t last_consumed_{0};
};

}  // namespace superlivo_c
