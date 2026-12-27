#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fast_livo_split_msgs/msg/lio_frame.hpp"

namespace fast_livo_split {

// Explicit opt-in diagnostic recorder. It avoids Python rclcpp conversion of
// the complete LioFrame and writes NPZ-compatible arrays asynchronously. Queue
// overflow is counted as data loss and makes the completion manifest invalid.
class DiagnosticPointRecorder {
 public:
  struct Options {
    std::string output_dir;
    int stride{2};
    size_t max_pending_frames{8};
  };

  explicit DiagnosticPointRecorder(Options options);
  ~DiagnosticPointRecorder();

  DiagnosticPointRecorder(const DiagnosticPointRecorder&) = delete;
  DiagnosticPointRecorder& operator=(const DiagnosticPointRecorder&) = delete;

  void onFrame(const fast_livo_split_msgs::msg::LioFrame& msg);
  void close();

 private:
  struct PendingFrame {
    uint64_t sequence{0};
    double pose_time{0.0};
    double image_cut_time{0.0};
    double header_stamp{0.0};
    double scan_beg_time{0.0};
    double scan_end_time{0.0};
    double image_time{0.0};
    double img_time_offset{0.0};
    std::string pose_time_source;
    std::string state_kind;
    std::string body_cloud_frame;
    bool has_extrinsic_il{false};
    std::vector<double> extrinsic_il;
    std::vector<float> world;
    std::vector<float> body;
    std::vector<float> body_cloud;
    uint64_t body_cloud_count{0};
  };

  void writerLoop();
  bool writeFrame(const PendingFrame& frame);
  void writeCompletion(bool closed_cleanly);

  Options options_;
  std::string points_dir_;
  std::ofstream index_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<PendingFrame> queue_;
  std::thread writer_;
  bool stopping_{false};
  bool closed_{false};
  uint64_t received_{0};
  uint64_t accepted_{0};
  uint64_t saved_{0};
  uint64_t dropped_queue_{0};
  uint64_t write_errors_{0};
  uint64_t invalid_clouds_{0};
  uint64_t pending_peak_{0};
};

}  // namespace fast_livo_split
