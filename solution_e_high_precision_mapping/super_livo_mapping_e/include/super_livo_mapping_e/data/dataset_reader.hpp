#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

struct DatasetReadOptions {
  bool load_images{false};
  bool metadata_only{false};
  std::size_t max_scans{0};       // 0 = all; deterministic first N after time filtering
  double start_s{0.0};            // relative to first valid LiDAR header (fallback: any sensor); 0 = beginning
  double duration_s{0.0};         // 0 = all
  bool enable_time_filter{false};
  // Extra IMU context before the retained scan/camera window so the first
  // keyframe interval has a left integration endpoint. Does not extend the
  // scan/camera window or the evaluation set.
  double imu_pre_context_s{0.2};
  // Optional image-only context for offline color projection. Lidar selection,
  // geometry, optimization and evaluation windows remain unchanged.
  double camera_pre_context_s{0.0};
  double camera_post_context_s{0.0};
};

struct TopicAudit {
  std::string topic;
  std::string type;
  std::uint64_t messages{0};
  double first_header_stamp{0.0};
  double last_header_stamp{0.0};
  double min_interval_s{0.0};
  double max_interval_s{0.0};
  std::uint64_t duplicate_stamps{0};
  std::uint64_t nonfinite_stamps{0};
  std::uint64_t out_of_order_messages{0};
};

struct TimestampIssue {
  std::string topic;
  std::uint64_t sequence{0};
  std::string kind;
  std::string detail;
};

struct BagReadResult {
  Dataset dataset;
  std::vector<TopicAudit> topics;
  std::vector<TimestampIssue> issues;
  std::uint64_t bag_messages{0};
  double bag_duration_s{0.0};
  double relative_window_origin_s{kNaN};
  double requested_window_start_s{kNaN};
  bool all_topics_found{false};
};

// ROS 2 implementation lives in rosbag_reader.cpp. It never substitutes bag
// receipt time for a missing/invalid sensor header; such messages are reported.
BagReadResult readRosbag(const std::string& bag_path,
                         const MappingConfig& config,
                         const DatasetReadOptions& options);

// Deterministic JSON/CSV audit writers.
void writeAudit(const BagReadResult& result, const std::string& output_dir);

}  // namespace super_livo_mapping_e
