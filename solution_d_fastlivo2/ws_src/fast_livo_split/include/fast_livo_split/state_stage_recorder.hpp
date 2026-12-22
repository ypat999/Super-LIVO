#pragma once

#include <array>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace fast_livo_split {

struct StateStageSample {
  double wall_time{0.0};
  double event_time{0.0};
  uint64_t sequence{0};
  std::string stage;
  std::string scan_mode;
  // Fixed-layout storage is intentional: this sample crosses the adapter and
  // recorder library boundary, whose Eigen alignment flags may differ.
  std::array<double, 3> p{};
  std::array<double, 4> q{};
  std::array<double, 3> v{};
  std::array<double, 3> bg{};
  std::array<double, 3> ba{};
  std::array<double, 3> g{};
  std::array<double, 6> P_diag{};
  uint64_t scan_sequence{0};
  uint64_t state_version{0};
  int extra_a{0};
  int extra_b{0};
  double extra{0.0};
  int valid{0};
};

// Fixed-capacity process-local stage ring. The caller decides when to flush;
// no per-IMU synchronous disk I/O occurs while recording.
class StateStageRecorder {
 public:
  explicit StateStageRecorder(size_t capacity = 65536);

  void record(StateStageSample sample);
  bool flushCsv(const std::string& path, std::string* error = nullptr);
  size_t size() const;
  uint64_t dropped() const;

 private:
  mutable std::mutex mutex_;
  std::vector<StateStageSample> ring_;
  size_t next_{0};
  size_t size_{0};
  uint64_t dropped_{0};
};

}  // namespace fast_livo_split
