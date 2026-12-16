#include "super_livo_mapping_e/data/dataset_reader.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <livox_ros_driver2/msg/custom_msg.hpp>

namespace super_livo_mapping_e {
namespace {

using Json = nlohmann::json;
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using SerializedBagMessage = rosbag2_storage::SerializedBagMessage;

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTwo32 = 4294967296.0;

enum class MessageKind { kUnknown, kLivoxCustom, kPointCloud2, kImu, kImage };

struct Channel {
  std::string role;
  std::string topic;
  double offset_s{0.0};
  MessageKind kind{MessageKind::kUnknown};
  std::string type;
  bool type_supported{false};
  TopicAudit audit;
  bool has_previous{false};
  double previous_raw{0.0};
};

struct ScanRef {
  std::uint64_t bag_index{0};
  std::uint64_t sequence{0};
  double raw_header{0.0};
  double header{0.0};
};

struct FieldInfo {
  std::string name;
  std::uint32_t offset{0};
  std::uint8_t datatype{0};
  std::uint32_t count{0};
  bool present{false};
};

struct CloudLayout {
  bool valid{false};
  std::string error;
  FieldInfo x;
  FieldInfo y;
  FieldInfo z;
  FieldInfo intensity;
  FieldInfo ring;
  FieldInfo time;
  std::uint32_t point_step{0};
  std::uint32_t row_step{0};
  std::uint32_t width{0};
  std::uint32_t height{0};
  std::uint64_t point_count{0};
};

class Fnv1a64 {
 public:
  Fnv1a64() = default;

  void byte(std::uint8_t value) {
    state_ ^= value;
    state_ *= 1099511628211ULL;
  }

  void u16(std::uint16_t value) {
    for (int i = 0; i < 2; ++i) byte(static_cast<std::uint8_t>(value >> (8 * i)));
  }

  void u32(std::uint32_t value) {
    for (int i = 0; i < 4; ++i) byte(static_cast<std::uint8_t>(value >> (8 * i)));
  }

  void u64(std::uint64_t value) {
    for (int i = 0; i < 8; ++i) byte(static_cast<std::uint8_t>(value >> (8 * i)));
  }

  void i64(std::int64_t value) { u64(static_cast<std::uint64_t>(value)); }

  void f32(float value) {
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value), "unexpected float size");
    std::memcpy(&bits, &value, sizeof(bits));
    u32(bits);
  }

  void f64(double value) {
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value), "unexpected double size");
    std::memcpy(&bits, &value, sizeof(bits));
    u64(bits);
  }

  void string(const std::string& value) {
    u64(static_cast<std::uint64_t>(value.size()));
    for (const char c : value) byte(static_cast<std::uint8_t>(c));
  }

  std::string hex() const {
    std::ostringstream out;
    out << std::hex << std::setfill('0') << std::setw(16) << state_;
    return out.str();
  }

 private:
  std::uint64_t state_{14695981039346656037ULL};
};

void hashString(Fnv1a64* hash, const std::string& value) { hash->string(value); }

bool finite(double value) { return std::isfinite(value); }

double headerSeconds(const builtin_interfaces::msg::Time& stamp, bool* valid) {
  if (valid != nullptr) *valid = stamp.nanosec < 1000000000U;
  const double value = static_cast<double>(stamp.sec) +
                       static_cast<double>(stamp.nanosec) * 1e-9;
  return (valid != nullptr && !*valid) ? std::numeric_limits<double>::quiet_NaN() : value;
}

Json jsonNumber(double value) {
  if (std::isnan(value)) return "nan";
  if (std::isinf(value)) return value > 0.0 ? "+inf" : "-inf";
  return value;
}

std::string numberText(double value, int precision = 17) {
  if (std::isnan(value)) return "nan";
  if (std::isinf(value)) return value > 0.0 ? "+inf" : "-inf";
  std::ostringstream out;
  out << std::setprecision(precision) << value;
  return out.str();
}

std::string csvEscape(const std::string& value) {
  const bool quote = value.find_first_of(",\"\n\r") != std::string::npos;
  if (!quote) return value;
  std::string out = "\"";
  for (const char c : value) {
    if (c == '"') out += "\"\"";
    else out += c;
  }
  out += '"';
  return out;
}

void addIssue(BagReadResult* result, const std::string& topic, std::uint64_t sequence,
              const std::string& kind, const std::string& detail) {
  TimestampIssue issue;
  issue.topic = topic;
  issue.sequence = sequence;
  issue.kind = kind;
  issue.detail = detail;
  result->issues.push_back(std::move(issue));
}

template <typename MessageT>
bool deserialize(const SerializedBagMessage& bag_message, MessageT* message) {
  rclcpp::SerializedMessage serialized(*bag_message.serialized_data);
  rclcpp::Serialization<MessageT> serialization;
  serialization.deserialize_message(&serialized, message);
  return true;
}

void openReader(rosbag2_cpp::readers::SequentialReader* reader, const std::string& path) {
  rosbag2_storage::StorageOptions storage;
  storage.uri = path;
  rosbag2_cpp::ConverterOptions converter;
  converter.input_serialization_format = "cdr";
  converter.output_serialization_format = "cdr";
  reader->open(storage, converter);
}

MessageKind lidarKindFromType(const std::string& type) {
  if (type == "livox_ros_driver2/msg/CustomMsg") return MessageKind::kLivoxCustom;
  if (type == "sensor_msgs/msg/PointCloud2") return MessageKind::kPointCloud2;
  return MessageKind::kUnknown;
}

MessageKind kindForRole(const std::string& role, const std::string& type,
                        const std::string& configured_lidar_type) {
  if (role == "imu") return type.empty() ? MessageKind::kImu : MessageKind::kImu;
  if (role == "camera") return MessageKind::kImage;
  if (!type.empty()) return lidarKindFromType(type);
  if (configured_lidar_type == "pointcloud2") return MessageKind::kPointCloud2;
  if (configured_lidar_type == "livox_custom") return MessageKind::kLivoxCustom;
  return MessageKind::kUnknown;
}

bool decodeRawHeader(const SerializedBagMessage& message, MessageKind kind, double* raw,
                     bool* valid) {
  switch (kind) {
    case MessageKind::kLivoxCustom: {
      livox_ros_driver2::msg::CustomMsg msg;
      if (!deserialize(message, &msg)) return false;
      *raw = headerSeconds(msg.header.stamp, valid);
      return true;
    }
    case MessageKind::kPointCloud2: {
      PointCloud2 msg;
      if (!deserialize(message, &msg)) return false;
      *raw = headerSeconds(msg.header.stamp, valid);
      return true;
    }
    case MessageKind::kImu: {
      sensor_msgs::msg::Imu msg;
      if (!deserialize(message, &msg)) return false;
      *raw = headerSeconds(msg.header.stamp, valid);
      return true;
    }
    case MessageKind::kImage: {
      sensor_msgs::msg::Image msg;
      if (!deserialize(message, &msg)) return false;
      *raw = headerSeconds(msg.header.stamp, valid);
      return true;
    }
    case MessageKind::kUnknown:
      break;
  }
  return false;
}

void auditHeader(Channel* channel, double raw, bool valid, std::uint64_t sequence,
                 BagReadResult* result) {
  if (!valid || !finite(raw)) {
    ++channel->audit.nonfinite_stamps;
    addIssue(result, channel->topic, sequence, "invalid_header_stamp",
             "header.nanosec must be < 1e9; bag receipt time was not substituted");
    return;
  }

  if (channel->audit.messages == 0) {
    channel->audit.first_header_stamp = raw + channel->offset_s;
  }
  channel->audit.last_header_stamp = raw + channel->offset_s;

  if (channel->has_previous) {
    const double dt = raw - channel->previous_raw;
    if (dt == 0.0) {
      ++channel->audit.duplicate_stamps;
      addIssue(result, channel->topic, sequence, "duplicate_header_stamp",
               "raw_header_stamp=" + numberText(raw));
    }
    if (dt < 0.0) {
      ++channel->audit.out_of_order_messages;
      addIssue(result, channel->topic, sequence, "out_of_order_header_stamp",
               "previous_raw_header_stamp=" + numberText(channel->previous_raw) +
                   "; raw_header_stamp=" + numberText(raw) + "; dt_s=" + numberText(dt));
    }
    if (finite(dt)) {
      if (channel->audit.messages == 1) {
        channel->audit.min_interval_s = channel->audit.max_interval_s = dt;
      } else {
        channel->audit.min_interval_s = std::min(channel->audit.min_interval_s, dt);
        channel->audit.max_interval_s = std::max(channel->audit.max_interval_s, dt);
      }
      if (channel->role == "imu" && dt > 0.0) {
        // The configured threshold is checked in readRosbag, where config is available.
      }
    }
  }
  channel->previous_raw = raw;
  channel->has_previous = true;
}

void checkImuGap(const Channel& channel, double raw, double threshold_s,
                 std::uint64_t sequence, BagReadResult* result) {
  if (!finite(raw) || !channel.has_previous) return;
  // auditHeader has already updated previous_raw, so the previous value is recovered from
  // the last interval only when needed. Gap detection is therefore done by the caller via
  // this explicit helper below during the first pass.
  (void)channel;
  (void)raw;
  (void)threshold_s;
  (void)sequence;
  (void)result;
}

FieldInfo findField(const PointCloud2& msg, const std::string& name) {
  FieldInfo info;
  for (const auto& field : msg.fields) {
    if (field.name != name) continue;
    info.name = field.name;
    info.offset = field.offset;
    info.datatype = field.datatype;
    info.count = field.count;
    info.present = true;
    break;
  }
  return info;
}

std::size_t fieldSize(std::uint8_t datatype) {
  switch (datatype) {
    case sensor_msgs::msg::PointField::INT8:
    case sensor_msgs::msg::PointField::UINT8:
      return 1;
    case sensor_msgs::msg::PointField::INT16:
    case sensor_msgs::msg::PointField::UINT16:
      return 2;
    case sensor_msgs::msg::PointField::INT32:
    case sensor_msgs::msg::PointField::UINT32:
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8;
    default:
      return 0;
  }
}

CloudLayout inspectCloud(const PointCloud2& msg) {
  CloudLayout layout;
  layout.point_step = msg.point_step;
  layout.row_step = msg.row_step;
  layout.width = msg.width;
  layout.height = msg.height;
  layout.x = findField(msg, "x");
  layout.y = findField(msg, "y");
  layout.z = findField(msg, "z");
  layout.intensity = findField(msg, "intensity");
  if (!layout.intensity.present) layout.intensity = findField(msg, "reflectivity");
  layout.ring = findField(msg, "ring");
  if (!layout.ring.present) layout.ring = findField(msg, "line");
  layout.time = findField(msg, "timestamp");
  if (!layout.time.present) layout.time = findField(msg, "time");
  if (!layout.time.present) layout.time = findField(msg, "t");
  if (!layout.time.present) layout.time = findField(msg, "offset_time");

  if (!layout.x.present || !layout.y.present || !layout.z.present) {
    layout.error = "missing x/y/z point field";
    return layout;
  }
  if (layout.width == 0 || layout.height == 0) {
    layout.error = "zero width/height";
    return layout;
  }
  if (msg.point_step == 0 || msg.row_step < msg.width * msg.point_step) {
    layout.error = "invalid point_step/row_step";
    return layout;
  }

  const std::array<const FieldInfo*, 6> fields = {
      &layout.x, &layout.y, &layout.z, &layout.intensity, &layout.ring, &layout.time};
  for (const FieldInfo* field : fields) {
    if (!field->present) continue;
    const std::size_t size = fieldSize(field->datatype);
    if (size == 0 || field->count == 0 || field->offset + size > msg.point_step) {
      layout.error = "unsupported or out-of-bounds field: " + field->name;
      return layout;
    }
  }

  layout.point_count = static_cast<std::uint64_t>(msg.width) * msg.height;
  const std::uint64_t expected_data =
      static_cast<std::uint64_t>(msg.row_step) * msg.height;
  if (expected_data > msg.data.size()) {
    layout.error = "truncated PointCloud2 data buffer";
    return layout;
  }
  layout.valid = true;
  return layout;
}

double readNumber(const PointCloud2& msg, const CloudLayout& layout, const FieldInfo& field,
                  std::uint64_t point_index) {
  const std::uint64_t row = point_index / layout.width;
  const std::uint64_t column = point_index % layout.width;
  const std::uint64_t offset =
      row * layout.row_step + column * layout.point_step + field.offset;
  const std::size_t size = fieldSize(field.datatype);
  if (offset + size > msg.data.size()) return std::numeric_limits<double>::quiet_NaN();

  std::array<std::uint8_t, 8> bytes{};
  const std::uint8_t* source = msg.data.data() + offset;
  const std::uint16_t host_value = 1;
  const bool host_big_endian = *reinterpret_cast<const std::uint8_t*>(&host_value) == 0;
  const bool reverse = static_cast<bool>(msg.is_bigendian) != host_big_endian;
  for (std::size_t i = 0; i < size; ++i) {
    bytes[i] = source[reverse ? size - 1 - i : i];
  }

  switch (field.datatype) {
    case sensor_msgs::msg::PointField::INT8: {
      std::int8_t value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::UINT8:
      return bytes[0];
    case sensor_msgs::msg::PointField::INT16: {
      std::int16_t value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::UINT16: {
      std::uint16_t value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::INT32: {
      std::int32_t value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::UINT32: {
      std::uint32_t value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::FLOAT32: {
      float value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::FLOAT64: {
      double value;
      std::memcpy(&value, bytes.data(), sizeof(value));
      return value;
    }
    default:
      return std::numeric_limits<double>::quiet_NaN();
  }
}

double median(std::vector<double> values) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  const std::size_t middle = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + middle, values.end());
  const double upper = values[middle];
  if (values.size() % 2 != 0) return upper;
  const double lower = *std::max_element(values.begin(), values.begin() + middle);
  return 0.5 * (lower + upper);
}

double absoluteTimeScale(const PointCloud2& msg, const CloudLayout& layout,
                         double raw_header) {
  const std::array<double, 4> scales = {1.0, 1e-3, 1e-6, 1e-9};
  if (finite(raw_header)) {
    std::vector<double> raw_values;
    const std::uint64_t sample_count = std::min<std::uint64_t>(layout.point_count, 256);
    for (std::uint64_t i = 0; i < sample_count; ++i) {
      const double value = readNumber(msg, layout, layout.time, i);
      if (finite(value)) raw_values.push_back(value);
    }
    if (!raw_values.empty()) {
      double best_scale = 1.0;
      double best_score = kInf;
      for (const double scale : scales) {
        std::vector<double> deviations;
        deviations.reserve(raw_values.size());
        for (const double value : raw_values) {
          deviations.push_back(std::fabs(value * scale - raw_header));
        }
        const double score = median(std::move(deviations));
        if (score < best_score) {
          best_score = score;
          best_scale = scale;
        }
      }
      return best_scale;
    }
  }

  double max_abs = 0.0;
  const std::uint64_t sample_count = std::min<std::uint64_t>(layout.point_count, 4096);
  for (std::uint64_t i = 0; i < sample_count; ++i) {
    const double value = readNumber(msg, layout, layout.time, i);
    if (finite(value)) max_abs = std::max(max_abs, std::fabs(value));
  }
  if (max_abs >= 1e17) return 1e-9;
  if (max_abs >= 1e14) return 1e-6;
  if (max_abs >= 1e11) return 1e-3;
  return 1.0;
}

double relativeTimeScale(const PointCloud2& msg, const CloudLayout& layout) {
  if (layout.time.datatype != sensor_msgs::msg::PointField::FLOAT32 &&
      layout.time.datatype != sensor_msgs::msg::PointField::FLOAT64) {
    // Ouster/Velodyne-style integer fields in common ROS drivers use nanoseconds.
    return 1e-9;
  }
  if (layout.time.name == "time") {
    bool small = true;
    const std::uint64_t sample_count = std::min<std::uint64_t>(layout.point_count, 4096);
    for (std::uint64_t i = 0; i < sample_count; ++i) {
      const double value = readNumber(msg, layout, layout.time, i);
      if (finite(value) && std::fabs(value) > 10.0) small = false;
    }
    if (small) return 1.0;  // Velodyne-style float seconds.
  }

  double max_abs = 0.0;
  const std::uint64_t sample_count = std::min<std::uint64_t>(layout.point_count, 4096);
  for (std::uint64_t i = 0; i < sample_count; ++i) {
    const double value = readNumber(msg, layout, layout.time, i);
    if (finite(value)) max_abs = std::max(max_abs, std::fabs(value));
  }
  if (max_abs <= 10.0) return 1.0;
  if (max_abs <= 1e4) return 1e-3;
  if (max_abs <= 1e7) return 1e-6;
  return 1e-9;
}

void auditPointTimes(const RawScan& scan, const std::string& topic, std::uint64_t sequence,
                     BagReadResult* result) {
  bool has_previous = false;
  double previous = 0.0;
  std::uint64_t duplicate = 0;
  std::uint64_t out_of_order = 0;
  for (const LidarPoint& point : scan.points) {
    if (!finite(point.stamp)) continue;
    if (has_previous) {
      if (point.stamp == previous) ++duplicate;
      else if (point.stamp < previous) ++out_of_order;
    }
    previous = point.stamp;
    has_previous = true;
  }
  if (duplicate > 0) {
    addIssue(result, topic, sequence, "duplicate_point_times",
             "scan_bag_index=" + std::to_string(scan.bag_index) +
                 "; duplicate_consecutive_points=" + std::to_string(duplicate));
  }
  if (out_of_order > 0) {
    addIssue(result, topic, sequence, "out_of_order_point_times",
             "scan_bag_index=" + std::to_string(scan.bag_index) +
                 "; decreasing_consecutive_points=" + std::to_string(out_of_order));
  }
}

void finishScan(RawScan* scan, const Channel& channel, std::uint64_t sequence,
                BagReadResult* result) {
  auditPointTimes(*scan, channel.topic, sequence, result);
  result->dataset.scans.push_back(std::move(*scan));
}

void parseLivox(const livox_ros_driver2::msg::CustomMsg& msg, const Channel& channel,
                const MappingConfig& config, std::uint64_t bag_index,
                std::uint64_t sequence, BagReadResult* result) {
  RawScan scan;
  scan.bag_index = bag_index;
  scan.raw_header_stamp = headerSeconds(msg.header.stamp, nullptr);
  scan.header_stamp = scan.raw_header_stamp + channel.offset_s;
  scan.timebase = msg.timebase;
  scan.clock_domain = 0;  // No defensible hardware clock-domain ID is available here.
  scan.calibration_id = config.calibration_yaml.empty() ? "unknown" : config.calibration_yaml;
  scan.points.reserve(msg.points.size());

  if (msg.point_num != msg.points.size()) {
    addIssue(result, channel.topic, sequence, "livox_point_count_mismatch",
             "point_num=" + std::to_string(msg.point_num) +
                 "; vector_size=" + std::to_string(msg.points.size()));
  }

  std::uint64_t nonfinite_xyz = 0;
  for (std::size_t i = 0; i < msg.points.size(); ++i) {
    const auto& source = msg.points[i];
    LidarPoint point;
    point.p_l = Vector3d(source.x, source.y, source.z);
    point.offset_time = static_cast<double>(source.offset_time) * 1e-9;
    point.stamp = scan.header_stamp + point.offset_time;
    point.intensity = static_cast<float>(source.reflectivity);
    point.ring = source.line;
    point.point_index = static_cast<std::uint32_t>(i);
    if (!point.p_l.allFinite()) ++nonfinite_xyz;
    scan.points.push_back(point);
  }
  if (nonfinite_xyz > 0) {
    addIssue(result, channel.topic, sequence, "nonfinite_point_xyz",
             "scan_bag_index=" + std::to_string(bag_index) +
                 "; count=" + std::to_string(nonfinite_xyz));
  }
  finishScan(&scan, channel, sequence, result);
}

void parsePointCloud2(const PointCloud2& msg, const Channel& channel,
                      const MappingConfig& config, std::uint64_t bag_index,
                      std::uint64_t sequence,
                      std::unordered_set<std::string>* reported_once,
                      BagReadResult* result) {
  RawScan scan;
  scan.bag_index = bag_index;
  scan.raw_header_stamp = headerSeconds(msg.header.stamp, nullptr);
  scan.header_stamp = scan.raw_header_stamp + channel.offset_s;
  scan.timebase = 0;
  scan.clock_domain = 0;
  scan.calibration_id = config.calibration_yaml.empty() ? "unknown" : config.calibration_yaml;

  const CloudLayout layout = inspectCloud(msg);
  if (!layout.valid) {
    addIssue(result, channel.topic, sequence, "invalid_pointcloud2",
             layout.error + "; scan retained with zero points");
    finishScan(&scan, channel, sequence, result);
    return;
  }

  double time_scale = 0.0;
  bool absolute = config.time.point_time_is_absolute;
  if (layout.time.present) {
    time_scale = absolute ? absoluteTimeScale(msg, layout, scan.raw_header_stamp)
                          : relativeTimeScale(msg, layout);
    const std::string note =
        "pointcloud2_time: field=" + layout.time.name +
        "; datatype=" + std::to_string(layout.time.datatype) +
        "; mode=" + (absolute ? "absolute" : "relative_to_header") +
        "; scale_s_per_raw_unit=" + numberText(time_scale) +
        "; inference=deterministic_magnitude_header_match";
    if (reported_once->insert(channel.topic + ":time_semantics:" + layout.time.name).second) {
      result->dataset.clock_summary += "; " + note;
    }
  } else if (reported_once->insert(channel.topic + ":missing_point_time").second) {
    addIssue(result, channel.topic, sequence, "point_time_field_missing",
             "no time/timestamp/t/offset_time field; point.stamp falls back to the valid "
             "LiDAR header for every point and offset_time=0; bag receipt time is not used");
  }

  scan.points.reserve(static_cast<std::size_t>(layout.point_count));
  std::uint64_t nonfinite_xyz = 0;
  std::uint64_t nonfinite_time = 0;
  double max_abs_offset = 0.0;
  for (std::uint64_t i = 0; i < layout.point_count; ++i) {
    LidarPoint point;
    const double x = readNumber(msg, layout, layout.x, i);
    const double y = readNumber(msg, layout, layout.y, i);
    const double z = readNumber(msg, layout, layout.z, i);
    point.p_l = Vector3d(x, y, z);
    point.point_index = static_cast<std::uint32_t>(i);

    if (layout.intensity.present) {
      point.intensity = static_cast<float>(readNumber(msg, layout, layout.intensity, i));
    }
    if (layout.ring.present) {
      const double ring = readNumber(msg, layout, layout.ring, i);
      if (finite(ring) && ring >= 0.0 && ring <= 65535.0) {
        point.ring = static_cast<std::uint16_t>(ring);
      }
    }

    if (layout.time.present) {
      const double raw_time = readNumber(msg, layout, layout.time, i);
      if (!finite(raw_time)) {
        point.stamp = std::numeric_limits<double>::quiet_NaN();
        point.offset_time = std::numeric_limits<double>::quiet_NaN();
        ++nonfinite_time;
      } else if (absolute) {
        point.stamp = raw_time * time_scale + channel.offset_s;
        point.offset_time = finite(point.stamp) && finite(scan.header_stamp)
                                ? point.stamp - scan.header_stamp
                                : std::numeric_limits<double>::quiet_NaN();
      } else {
        point.offset_time = raw_time * time_scale;
        point.stamp = scan.header_stamp + point.offset_time;
      }
      if (finite(point.offset_time)) {
        max_abs_offset = std::max(max_abs_offset, std::fabs(point.offset_time));
      }
    } else {
      point.offset_time = 0.0;
      point.stamp = scan.header_stamp;
    }

    if (!point.p_l.allFinite()) ++nonfinite_xyz;
    scan.points.push_back(point);
  }

  if (nonfinite_xyz > 0) {
    addIssue(result, channel.topic, sequence, "nonfinite_point_xyz",
             "scan_bag_index=" + std::to_string(bag_index) +
                 "; count=" + std::to_string(nonfinite_xyz));
  }
  if (nonfinite_time > 0) {
    addIssue(result, channel.topic, sequence, "nonfinite_point_time",
             "scan_bag_index=" + std::to_string(bag_index) +
                 "; count=" + std::to_string(nonfinite_time));
  }
  if (layout.time.present && max_abs_offset > 1.0 &&
      reported_once->insert(channel.topic + ":suspicious_time_scale").second) {
    addIssue(result, channel.topic, sequence, "suspicious_point_time_scale",
             "max_abs_header_relative_point_time_s=" + numberText(max_abs_offset) +
                 "; verify point units and point_time_is_absolute");
  }
  finishScan(&scan, channel, sequence, result);
}

bool keepInTimeWindow(double stamp, bool filter_enabled, double lower, double upper) {
  if (!finite(stamp)) return false;
  if (filter_enabled && stamp < lower) return false;
  if (finite(upper) && stamp > upper) return false;
  return true;
}

void loadImagePixels(const sensor_msgs::msg::Image& msg, CameraFrame* frame,
                     const std::string& topic, std::uint64_t sequence,
                     BagReadResult* result) {
  if (msg.width == 0 || msg.height == 0 || msg.step < msg.width) {
    addIssue(result, topic, sequence, "invalid_image_buffer",
             "width/height/step invalid; metadata retained without pixels");
    return;
  }
  const std::string& encoding = msg.encoding;
  int type = -1;
  int channels = 0;
  if (encoding == "mono8") {
    type = CV_8UC1;
    channels = 1;
  } else if (encoding == "bgr8" || encoding == "rgb8") {
    type = CV_8UC3;
    channels = 3;
  } else {
    addIssue(result, topic, sequence, "unsupported_image_encoding",
             "encoding=" + encoding + "; metadata retained without pixels");
    return;
  }
  if (msg.step < msg.width * static_cast<std::uint32_t>(channels) ||
      msg.data.size() < static_cast<std::uint64_t>(msg.step) * msg.height) {
    addIssue(result, topic, sequence, "truncated_image_buffer",
             "encoding=" + encoding + "; metadata retained without pixels");
    return;
  }

  cv::Mat converted(static_cast<int>(msg.height), static_cast<int>(msg.width), type);
  const std::size_t row_bytes = static_cast<std::size_t>(msg.width) * channels;
  for (std::uint32_t row = 0; row < msg.height; ++row) {
    std::memcpy(converted.ptr(static_cast<int>(row)),
                msg.data.data() + static_cast<std::size_t>(row) * msg.step, row_bytes);
  }
  if (encoding == "rgb8") cv::cvtColor(converted, frame->image, cv::COLOR_RGB2BGR);
  else frame->image = converted;
}

std::string pointDigest(const LidarPoint& point) {
  Fnv1a64 hash;
  hash.string("point/v1");
  hash.u32(point.point_index);
  hash.f64(point.p_l.x());
  hash.f64(point.p_l.y());
  hash.f64(point.p_l.z());
  hash.f64(point.stamp);
  hash.f64(point.offset_time);
  hash.f32(point.intensity);
  hash.u16(point.ring);
  return hash.hex();
}

std::string scanDigest(const RawScan& scan, const std::vector<std::string>& point_digests) {
  Fnv1a64 hash;
  hash.string("scan/v1");
  hash.u64(scan.scan_id);
  hash.u64(scan.bag_index);
  hash.f64(scan.header_stamp);
  hash.f64(scan.raw_header_stamp);
  hash.u64(scan.timebase);
  hash.i64(scan.clock_domain);
  hash.string(scan.calibration_id);
  hash.u64(static_cast<std::uint64_t>(scan.points.size()));
  for (const std::string& digest : point_digests) hash.string(digest);
  return hash.hex();
}

std::string imuDigest(const ImuSample& imu) {
  Fnv1a64 hash;
  hash.string("imu/v1");
  hash.u64(imu.bag_index);
  hash.f64(imu.stamp);
  hash.f64(imu.raw_stamp);
  for (int i = 0; i < 3; ++i) hash.f64(imu.gyro[i]);
  for (int i = 0; i < 3; ++i) hash.f64(imu.acc[i]);
  return hash.hex();
}

void hashCvMat(Fnv1a64* hash, const cv::Mat& image) {
  hash->u32(static_cast<std::uint32_t>(image.rows));
  hash->u32(static_cast<std::uint32_t>(image.cols));
  hash->u32(static_cast<std::uint32_t>(image.type()));
  if (image.empty()) return;
  const std::size_t row_bytes = image.cols * image.elemSize();
  for (int row = 0; row < image.rows; ++row) {
    for (std::size_t i = 0; i < row_bytes; ++i) hash->byte(image.ptr(row)[i]);
  }
}

std::string cameraDigest(const CameraFrame& camera) {
  Fnv1a64 hash;
  hash.string("camera/v1");
  hash.u64(camera.frame_id);
  hash.u64(camera.bag_index);
  hash.f64(camera.stamp);
  hash.f64(camera.raw_header_stamp);
  hash.f64(camera.exposure_s);
  hash.byte(camera.exposure_known ? 1 : 0);
  hash.string(camera.encoding);
  hash.i64(camera.width);
  hash.i64(camera.height);
  hash.byte(camera.image.empty() ? 0 : 1);
  hashCvMat(&hash, camera.image);
  return hash.hex();
}

void writeTextFile(const std::filesystem::path& path, const std::string& content) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) throw std::runtime_error("Cannot open audit output: " + path.string());
  output.write(content.data(), static_cast<std::streamsize>(content.size()));
  if (!output) throw std::runtime_error("Cannot write audit output: " + path.string());
}

Json topicJson(const TopicAudit& topic) {
  return {
      {"topic", topic.topic},
      {"type", topic.type},
      {"messages", topic.messages},
      {"first_header_stamp", jsonNumber(topic.first_header_stamp)},
      {"last_header_stamp", jsonNumber(topic.last_header_stamp)},
      {"min_interval_s", jsonNumber(topic.min_interval_s)},
      {"max_interval_s", jsonNumber(topic.max_interval_s)},
      {"duplicate_stamps", topic.duplicate_stamps},
      {"out_of_order_messages", topic.out_of_order_messages},
      {"nonfinite_stamps", topic.nonfinite_stamps},
      {"time_basis", "unified_header_raw_plus_configured_offset"},
  };
}

struct CameraOrder {
  const CameraFrame* frame;
};

}  // namespace

BagReadResult readRosbag(const std::string& bag_path, const MappingConfig& config,
                        const DatasetReadOptions& options) {
  if (!finite(options.start_s) || options.start_s < 0.0 ||
      !finite(options.duration_s) || options.duration_s < 0.0) {
    throw std::invalid_argument("Dataset time-window options must be finite and nonnegative");
  }

  BagReadResult result;
  result.dataset.bag_path = bag_path;
  result.dataset.clock_summary =
      "sensor time only: unified_header=raw_header+configured_topic_offset; "
      "livox_point=unified_header+offset_time_ns*1e-9; "
      "pointcloud2_time_semantics_recorded_below; bag_receipt_time_unused; "
      "clock_domain_unidentified";

  std::vector<Channel> channels;
  channels.reserve(3);
  auto add_channel = [&](const std::string& role, const std::string& topic, double offset) {
    Channel channel;
    channel.role = role;
    channel.topic = topic;
    channel.offset_s = offset;
    channel.audit.topic = topic;
    channels.push_back(std::move(channel));
  };
  add_channel("lidar", config.topics.lidar, config.time.lidar_offset_s);
  add_channel("imu", config.topics.imu, config.time.imu_offset_s);
  add_channel("camera", config.topics.camera, config.time.image_offset_s);

  std::unordered_map<std::string, std::size_t> by_topic;
  for (std::size_t i = 0; i < channels.size(); ++i) {
    if (channels[i].topic.empty()) {
      addIssue(&result, channels[i].role, 0, "empty_topic_config",
               "configured topic is empty for role " + channels[i].role);
      continue;
    }
    if (!by_topic.emplace(channels[i].topic, i).second) {
      addIssue(&result, channels[i].topic, 0, "duplicate_topic_config",
               "same topic configured for more than one role; first role wins");
    }
  }

  rosbag2_cpp::readers::SequentialReader reader;
  openReader(&reader, bag_path);
  const auto& metadata = reader.get_metadata();
  const auto topic_types = reader.get_all_topics_and_types();
  std::unordered_map<std::string, std::string> actual_types;
  for (const auto& topic : topic_types) actual_types[topic.name] = topic.type;

  for (Channel& channel : channels) {
    if (channel.topic.empty()) continue;
    const auto found = actual_types.find(channel.topic);
    const std::string actual = found == actual_types.end() ? "" : found->second;
    channel.kind = kindForRole(channel.role, actual, config.topics.lidar_type);
    channel.type = actual;
    channel.audit.type = actual.empty() ? "unknown" : actual;

    if (channel.role == "lidar") {
      const bool explicit_custom = config.topics.lidar_type == "livox_custom" &&
                                   channel.kind != MessageKind::kLivoxCustom;
      const bool explicit_cloud = config.topics.lidar_type == "pointcloud2" &&
                                  channel.kind != MessageKind::kPointCloud2;
      if (config.topics.lidar_type != "auto" && (explicit_custom || explicit_cloud) &&
          channel.kind != MessageKind::kUnknown) {
        addIssue(&result, channel.topic, 0, "lidar_type_mismatch",
                 "configured=" + config.topics.lidar_type + "; bag_type=" + actual +
                     "; parsing the supported bag type");
      }
    } else if (channel.role == "imu" && !actual.empty() &&
               actual != "sensor_msgs/msg/Imu") {
      channel.kind = MessageKind::kUnknown;
    } else if (channel.role == "camera" && !actual.empty() &&
               actual != "sensor_msgs/msg/Image") {
      channel.kind = MessageKind::kUnknown;
    }

    channel.type_supported = channel.kind != MessageKind::kUnknown;
    if (!channel.type_supported) {
      addIssue(&result, channel.topic, 0, "unsupported_topic_type",
               "role=" + channel.role + "; bag_type=" +
                   (actual.empty() ? std::string("unknown") : actual));
    }
  }

  std::vector<ScanRef> lidar_headers;
  std::unordered_set<std::uint64_t> bad_messages;
  double earliest_unified = kInf;
  std::int64_t first_receipt = 0;
  std::int64_t last_receipt = 0;
  bool have_receipt = false;
  std::uint64_t bag_index = 0;

  while (reader.has_next()) {
    std::shared_ptr<SerializedBagMessage> message = reader.read_next();
    if (!have_receipt) {
      first_receipt = last_receipt = message->time_stamp;
      have_receipt = true;
    } else {
      first_receipt = std::min(first_receipt, message->time_stamp);
      last_receipt = std::max(last_receipt, message->time_stamp);
    }
    ++result.bag_messages;

    const auto found = by_topic.find(message->topic_name);
    if (found != by_topic.end()) {
      Channel& channel = channels[found->second];
      const std::uint64_t sequence = channel.audit.messages++;
      if (channel.type_supported) {
        double raw = std::numeric_limits<double>::quiet_NaN();
        bool valid = false;
        try {
          if (decodeRawHeader(*message, channel.kind, &raw, &valid)) {
            if (valid && finite(raw)) {
              const double unified = raw + channel.offset_s;
              if (finite(unified)) earliest_unified = std::min(earliest_unified, unified);
              if (channel.has_previous && channel.role == "imu" && finite(raw)) {
                const double dt = raw - channel.previous_raw;
                if (dt > config.time.max_imu_gap_s) {
                  addIssue(&result, channel.topic, sequence, "imu_gap",
                           "previous_raw_header_stamp=" +
                               numberText(channel.previous_raw) +
                               "; raw_header_stamp=" + numberText(raw) +
                               "; gap_s=" + numberText(dt) +
                               "; threshold_s=" + numberText(config.time.max_imu_gap_s));
                }
              }
              auditHeader(&channel, raw, valid, sequence, &result);
              if (channel.role == "lidar" && valid && finite(raw)) {
                lidar_headers.push_back({bag_index, sequence, raw, raw + channel.offset_s});
              }
            } else {
              auditHeader(&channel, raw, valid, sequence, &result);
              bad_messages.insert(bag_index);
            }
          }
        } catch (const std::exception& error) {
          bad_messages.insert(bag_index);
          addIssue(&result, channel.topic, sequence, "deserialization_error",
                   std::string(error.what()) + "; bag_index=" + std::to_string(bag_index));
        }
      }
    }
    ++bag_index;
  }

  result.bag_duration_s = static_cast<double>(metadata.duration.count()) * 1e-9;
  if (!(result.bag_duration_s > 0.0) && have_receipt) {
    result.bag_duration_s = static_cast<double>(last_receipt - first_receipt) * 1e-9;
  }
  if (metadata.message_count != 0 && metadata.message_count != result.bag_messages) {
    addIssue(&result, "", 0, "bag_message_count_mismatch",
             "metadata_messages=" + std::to_string(metadata.message_count) +
                 "; actual_messages=" + std::to_string(result.bag_messages));
  }

  result.all_topics_found = true;
  for (const Channel& channel : channels) {
    if (channel.topic.empty() || channel.audit.messages == 0) {
      result.all_topics_found = false;
      if (!channel.topic.empty()) {
        addIssue(&result, channel.topic, 0, "missing_topic",
                 "no messages on configured role " + channel.role);
      }
    }
  }

  bool time_filter_usable = true;
  double window_start = -kInf;
  double requested_end = kInf;
  if (options.enable_time_filter) {
    // Relative --start is defined on the LiDAR sequence being reconstructed.
    // Using the earliest IMU/camera header silently shifts the requested scan
    // window when another modality starts earlier (NTU eee_03 IMU starts ~60 s
    // before the first LiDAR scan). Keep earliest_unified for diagnostics only.
    const auto first_lidar = std::min_element(
        lidar_headers.begin(), lidar_headers.end(),
        [](const ScanRef& a, const ScanRef& b) { return a.header < b.header; });
    const double window_origin = first_lidar == lidar_headers.end()
                                     ? earliest_unified : first_lidar->header;
    if (!finite(window_origin)) {
      time_filter_usable = false;
      addIssue(&result, "", 0, "time_origin_unavailable",
               "relative time filtering requested but no valid LiDAR/sensor header was found");
    } else {
      window_start = window_origin + options.start_s;
      result.relative_window_origin_s = window_origin;
      result.requested_window_start_s = window_start;
      if (options.duration_s > 0.0) requested_end = window_start + options.duration_s;
      result.dataset.clock_summary +=
          "; relative_window_origin=first_valid_lidar_header_when_available";
    }
  }

  auto inRequestedWindow = [&](double stamp) {
    if (!options.enable_time_filter) return true;
    return time_filter_usable && finite(stamp) && stamp >= window_start &&
           (!finite(requested_end) || stamp < requested_end);
  };

  std::vector<ScanRef> selected_scans;
  selected_scans.reserve(lidar_headers.size());
  for (const ScanRef& ref : lidar_headers) {
    if (inRequestedWindow(ref.header)) selected_scans.push_back(ref);
  }

  const std::size_t scans_after_filter = selected_scans.size();
  const bool max_scans_truncated =
      options.max_scans > 0 && selected_scans.size() > options.max_scans;
  if (options.max_scans > 0 && selected_scans.size() > options.max_scans) {
    selected_scans.resize(options.max_scans);
  }

  std::unordered_set<std::uint64_t> selected_bag_indices;
  selected_bag_indices.reserve(selected_scans.size() * 2 + 1);
  double association_upper = requested_end;
  if (max_scans_truncated && !selected_scans.empty()) {
    double last_selected_header = selected_scans.back().header;
    for (const ScanRef& ref : selected_scans) {
      last_selected_header = std::max(last_selected_header, ref.header);
    }
    const ScanRef& next = lidar_headers[0];  // Replaced below using filtered order.
    (void)next;
    // The first unselected scan after the retained prefix provides a deterministic
    // association boundary for IMU/camera data. Guard against out-of-order headers.
    const ScanRef& following =
        *(std::lower_bound(lidar_headers.begin(), lidar_headers.end(),
                           selected_scans.back().bag_index,
                           [](const ScanRef& ref, std::uint64_t index) {
                             return ref.bag_index < index;
                           }) +
          1);
    association_upper = std::max(last_selected_header, following.header);
    if (finite(requested_end)) association_upper = std::min(association_upper, requested_end);
  }
  for (const ScanRef& ref : selected_scans) selected_bag_indices.insert(ref.bag_index);

  const double lower_for_other_topics = options.enable_time_filter ? window_start : -kInf;
  const double lower_for_imu =
      options.enable_time_filter && finite(lower_for_other_topics)
          ? lower_for_other_topics - std::max(0.0, options.imu_pre_context_s)
          : lower_for_other_topics;
  const double lower_for_camera =
      options.enable_time_filter && finite(lower_for_other_topics)
          ? lower_for_other_topics - std::max(0.0, options.camera_pre_context_s)
          : lower_for_other_topics;
  const double upper_for_camera =
      options.enable_time_filter && finite(association_upper)
          ? association_upper + std::max(0.0, options.camera_post_context_s)
          : association_upper;
  std::unordered_map<std::string, std::uint64_t> replay_sequence;
  std::unordered_set<std::string> reported_once;
  bool exposure_issue_added = false;
  bag_index = 0;
  reader.close();
  openReader(&reader, bag_path);

  while (reader.has_next()) {
    std::shared_ptr<SerializedBagMessage> message = reader.read_next();
    const auto found = by_topic.find(message->topic_name);
    if (found == by_topic.end()) {
      ++bag_index;
      continue;
    }

    Channel& channel = channels[found->second];
    const std::uint64_t sequence = replay_sequence[channel.topic]++;
    if (!channel.type_supported || bad_messages.count(bag_index) != 0) {
      ++bag_index;
      continue;
    }

    try {
      if (channel.role == "lidar") {
        if (selected_bag_indices.count(bag_index) == 0) {
          ++bag_index;
          continue;
        }
        if (channel.kind == MessageKind::kLivoxCustom) {
          livox_ros_driver2::msg::CustomMsg msg;
          deserialize(*message, &msg);
          parseLivox(msg, channel, config, bag_index, sequence, &result);
          result.dataset.scans.back().scan_id = result.dataset.scans.size() - 1;
        } else if (channel.kind == MessageKind::kPointCloud2) {
          PointCloud2 msg;
          deserialize(*message, &msg);
          const std::size_t before = result.dataset.scans.size();
          parsePointCloud2(msg, channel, config, bag_index, sequence, &reported_once,
                           &result);
          if (result.dataset.scans.size() == before + 1) {
            result.dataset.scans.back().scan_id = result.dataset.scans.size() - 1;
          }
        }
      } else if (channel.role == "imu") {
        sensor_msgs::msg::Imu msg;
        deserialize(*message, &msg);
        const double raw = headerSeconds(msg.header.stamp, nullptr);
        const double unified = raw + channel.offset_s;
        if (keepInTimeWindow(unified, options.enable_time_filter && time_filter_usable,
                             lower_for_imu, association_upper)) {
          ImuSample sample;
          sample.raw_stamp = raw;
          sample.stamp = unified;
          sample.bag_index = bag_index;
          sample.gyro = Vector3d(msg.angular_velocity.x, msg.angular_velocity.y,
                                 msg.angular_velocity.z);
          sample.acc = config.time.imu_acc_scale *
                       Vector3d(msg.linear_acceleration.x, msg.linear_acceleration.y,
                                msg.linear_acceleration.z);
          result.dataset.imu.push_back(sample);
        }
      } else if (channel.role == "camera") {
        sensor_msgs::msg::Image msg;
        deserialize(*message, &msg);
        const double raw = headerSeconds(msg.header.stamp, nullptr);
        double unified = raw + channel.offset_s;
        double exposure = 0.0;
        bool exposure_known = false;
        if (config.time.exposure_known && finite(config.time.default_exposure_s) &&
            config.time.default_exposure_s >= 0.0) {
          exposure = config.time.default_exposure_s;
          exposure_known = true;
          if (config.time.use_exposure_midpoint) unified += 0.5 * exposure;
        } else if (config.time.exposure_known) {
          addIssue(&result, channel.topic, sequence, "invalid_configured_exposure",
                   "default_exposure_s must be finite and nonnegative; exposure marked unknown");
        }
        if (!exposure_known && !exposure_issue_added && channel.audit.messages > 0) {
          addIssue(&result, channel.topic, 0, "exposure_unknown",
                   "sensor_msgs/Image carries no exposure duration; exposure_s=0 and "
                   "exposure_known=false; stamp uses raw_header+image_offset_s" +
                       std::string(config.time.use_exposure_midpoint
                                       ? "; midpoint requested but not applied"
                                       : ""));
          exposure_issue_added = true;
        }

        if (keepInTimeWindow(unified, options.enable_time_filter && time_filter_usable,
                             lower_for_camera, upper_for_camera)) {
          CameraFrame frame;
          frame.bag_index = bag_index;
          frame.frame_id = result.dataset.cameras.size();
          frame.in_requested_time_window =
              !options.enable_time_filter || !time_filter_usable ||
              (finite(window_start) && unified >= window_start &&
               (!finite(requested_end) || unified < requested_end));
          frame.stamp = unified;
          frame.raw_header_stamp = raw;
          frame.exposure_s = exposure;
          frame.exposure_known = exposure_known;
          frame.encoding = msg.encoding;
          frame.width = static_cast<int>(msg.width);
          frame.height = static_cast<int>(msg.height);
          if (options.load_images && !options.metadata_only) {
            loadImagePixels(msg, &frame, channel.topic, sequence, &result);
            // loadImagePixels converts rgb8/rgba8 to BGR for OpenCV. Keep the
            // metadata consistent so later grayscale conversions do not swap
            // channels a second time.
            if (!frame.image.empty() &&
                (msg.encoding == "rgb8" || msg.encoding == "rgba8")) {
              frame.encoding = frame.image.channels() == 4 ? "bgra8" : "bgr8";
            }
          }
          result.dataset.cameras.push_back(std::move(frame));
        }
      }
    } catch (const std::exception& error) {
      addIssue(&result, channel.topic, sequence, "processing_error",
               std::string(error.what()) + "; bag_index=" + std::to_string(bag_index));
    }
    ++bag_index;
  }

  result.topics.clear();
  for (const Channel& channel : channels) result.topics.push_back(channel.audit);

  std::stable_sort(result.issues.begin(), result.issues.end(),
                   [](const TimestampIssue& a, const TimestampIssue& b) {
                     if (a.topic != b.topic) return a.topic < b.topic;
                     if (a.sequence != b.sequence) return a.sequence < b.sequence;
                     if (a.kind != b.kind) return a.kind < b.kind;
                     return a.detail < b.detail;
                   });
  return result;
}

void writeAudit(const BagReadResult& result, const std::string& output_dir) {
  const std::filesystem::path directory(output_dir);
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  if (error) {
    throw std::runtime_error("Cannot create audit directory " + directory.string() + ": " +
                             error.message());
  }

  Json manifest;
  manifest["schema_version"] = 1;
  manifest["deterministic_digest"] = {
      {"algorithm", "fnv1a64"},
      {"encoding", "16_lowercase_hex_characters"},
      {"byte_order", "little_endian_integer_and_ieee754_bit_patterns"},
      {"point_digests", "one entry per original point, in point_index order"},
  };
  manifest["bag"] = {
      {"path", result.dataset.bag_path},
      {"messages", result.bag_messages},
      {"duration_s", jsonNumber(result.bag_duration_s)},
      {"duration_basis", "bag metadata duration, falling back to bag receipt span"},
      {"bag_receipt_time_used_for_sensor_measurement_time", false},
  };
  manifest["clock_summary"] = result.dataset.clock_summary;
  manifest["relative_window"] = {
      {"origin_s", jsonNumber(result.relative_window_origin_s)},
      {"requested_start_s", jsonNumber(result.requested_window_start_s)},
      {"start_definition", "first valid unified LiDAR header when available; fallback earliest selected sensor"},
  };
  manifest["all_topics_found"] = result.all_topics_found;
  manifest["counts"] = {
      {"scans", result.dataset.scans.size()},
      {"points", std::accumulate(result.dataset.scans.begin(), result.dataset.scans.end(),
                                std::uint64_t{0},
                                [](std::uint64_t total, const RawScan& scan) {
                                  return total + scan.points.size();
                                })},
      {"imu", result.dataset.imu.size()},
      {"cameras", result.dataset.cameras.size()},
  };

  manifest["topics"] = Json::array();
  for (const TopicAudit& topic : result.topics) manifest["topics"].push_back(topicJson(topic));

  Fnv1a64 observations_hash;
  observations_hash.string("observations/v1");
  manifest["scans"] = Json::array();
  for (const RawScan& scan : result.dataset.scans) {
    std::vector<std::string> point_digests;
    point_digests.reserve(scan.points.size());
    Json points = Json::array();
    for (const LidarPoint& point : scan.points) {
      const std::string digest = pointDigest(point);
      point_digests.push_back(digest);
      points.push_back(digest);
    }
    const std::string scan_hash = scanDigest(scan, point_digests);
    observations_hash.string("scan");
    observations_hash.string(scan_hash);

    double correction = std::numeric_limits<double>::quiet_NaN();
    if (finite(scan.header_stamp) && finite(scan.raw_header_stamp)) {
      correction = scan.header_stamp - scan.raw_header_stamp;
    }
    manifest["scans"].push_back({
        {"scan_id", scan.scan_id},
        {"bag_index", scan.bag_index},
        {"header_stamp", jsonNumber(scan.header_stamp)},
        {"raw_header_stamp", jsonNumber(scan.raw_header_stamp)},
        {"header_correction_s", jsonNumber(correction)},
        {"timebase", scan.timebase},
        {"clock_domain", scan.clock_domain},
        {"calibration_id", scan.calibration_id},
        {"point_count", scan.points.size()},
        {"digest", scan_hash},
        {"point_digests", std::move(points)},
    });
  }

  manifest["imu"] = Json::array();
  for (const ImuSample& imu : result.dataset.imu) {
    const std::string digest = imuDigest(imu);
    observations_hash.string("imu");
    observations_hash.string(digest);
    manifest["imu"].push_back({
        {"bag_index", imu.bag_index},
        {"stamp", jsonNumber(imu.stamp)},
        {"raw_header_stamp", jsonNumber(imu.raw_stamp)},
        {"correction_s", jsonNumber(finite(imu.stamp) && finite(imu.raw_stamp)
                                        ? imu.stamp - imu.raw_stamp
                                        : kNaN)},
        {"digest", digest},
    });
  }

  manifest["cameras"] = Json::array();
  for (const CameraFrame& camera : result.dataset.cameras) {
    const std::string digest = cameraDigest(camera);
    observations_hash.string("camera");
    observations_hash.string(digest);
    manifest["cameras"].push_back({
        {"frame_id", camera.frame_id},
        {"bag_index", camera.bag_index},
        {"stamp", jsonNumber(camera.stamp)},
        {"raw_header_stamp", jsonNumber(camera.raw_header_stamp)},
        {"correction_s", jsonNumber(finite(camera.stamp) && finite(camera.raw_header_stamp)
                                        ? camera.stamp - camera.raw_header_stamp
                                        : kNaN)},
        {"exposure_s", jsonNumber(camera.exposure_s)},
        {"exposure_known", camera.exposure_known},
        {"encoding", camera.encoding},
        {"width", camera.width},
        {"height", camera.height},
        {"pixels_loaded", !camera.image.empty()},
        {"digest", digest},
    });
  }
  manifest["observations_digest"] = observations_hash.hex();

  manifest["issues"] = Json::array();
  for (const TimestampIssue& issue : result.issues) {
    manifest["issues"].push_back({{"topic", issue.topic},
                                  {"sequence", issue.sequence},
                                  {"kind", issue.kind},
                                  {"detail", issue.detail}});
  }
  writeTextFile(directory / "data_manifest.json", manifest.dump(2) + "\n");

  Json statistics;
  statistics["schema_version"] = 1;
  statistics["bag"] = manifest["bag"];
  statistics["all_topics_found"] = result.all_topics_found;
  statistics["dataset_counts"] = manifest["counts"];
  statistics["time_basis"] = "unified headers and actual point measurement times; see manifest";
  statistics["topics"] = Json::array();
  std::map<std::string, std::uint64_t> issues_by_kind;
  for (const TimestampIssue& issue : result.issues) ++issues_by_kind[issue.kind];
  for (const TopicAudit& topic : result.topics) statistics["topics"].push_back(topicJson(topic));
  statistics["issue_count"] = result.issues.size();
  statistics["issues_by_kind"] = issues_by_kind;
  writeTextFile(directory / "sensor_statistics.json", statistics.dump(2) + "\n");

  std::ostringstream timestamp_csv;
  timestamp_csv << "topic,sequence,kind,detail\n";
  for (const TimestampIssue& issue : result.issues) {
    timestamp_csv << csvEscape(issue.topic) << ',' << issue.sequence << ','
                  << csvEscape(issue.kind) << ',' << csvEscape(issue.detail) << '\n';
  }
  writeTextFile(directory / "timestamp_audit.csv", timestamp_csv.str());

  std::vector<const CameraFrame*> cameras;
  std::vector<const ImuSample*> imu;
  cameras.reserve(result.dataset.cameras.size());
  imu.reserve(result.dataset.imu.size());
  for (const CameraFrame& camera : result.dataset.cameras) cameras.push_back(&camera);
  for (const ImuSample& sample : result.dataset.imu) imu.push_back(&sample);
  auto time_less = [](double a, double b) {
    if (finite(a) && finite(b)) return a < b;
    if (finite(a)) return true;
    if (finite(b)) return false;
    return false;
  };
  std::stable_sort(cameras.begin(), cameras.end(), [&](const CameraFrame* a,
                                                        const CameraFrame* b) {
    if (a->stamp != b->stamp) return time_less(a->stamp, b->stamp);
    return a->bag_index < b->bag_index;
  });
  std::stable_sort(imu.begin(), imu.end(), [&](const ImuSample* a, const ImuSample* b) {
    if (a->stamp != b->stamp) return time_less(a->stamp, b->stamp);
    return a->bag_index < b->bag_index;
  });

  std::ostringstream association;
  association << "scan_id,scan_bag_index,header_stamp,raw_header_stamp,point_count,"
                 "first_point_stamp,last_point_stamp,scan_digest,camera_frame_id,"
                 "camera_bag_index,camera_stamp,camera_delta_s,imu_before_bag_index,"
                 "imu_before_stamp,imu_after_bag_index,imu_after_stamp\n";
  for (const RawScan& scan : result.dataset.scans) {
    std::vector<std::string> point_digests;
    point_digests.reserve(scan.points.size());
    for (const LidarPoint& point : scan.points) point_digests.push_back(pointDigest(point));
    const std::string scan_hash = scanDigest(scan, point_digests);

    const CameraFrame* nearest_camera = nullptr;
    if (!cameras.empty()) {
      auto lower = std::lower_bound(
          cameras.begin(), cameras.end(), scan.header_stamp,
          [&](const CameraFrame* camera, double stamp) {
            return time_less(camera->stamp, stamp);
          });
      if (lower == cameras.end()) nearest_camera = cameras.back();
      else if (lower == cameras.begin()) nearest_camera = *lower;
      else {
        const CameraFrame* after = *lower;
        const CameraFrame* before = *(lower - 1);
        const double after_delta = std::fabs(after->stamp - scan.header_stamp);
        const double before_delta = std::fabs(scan.header_stamp - before->stamp);
        if (finite(after_delta) && (!finite(before_delta) || after_delta < before_delta)) {
          nearest_camera = after;
        } else {
          nearest_camera = before;
        }
      }
    }

    const ImuSample* before_imu = nullptr;
    const ImuSample* after_imu = nullptr;
    if (!imu.empty()) {
      auto lower = std::lower_bound(imu.begin(), imu.end(), scan.header_stamp,
                                    [&](const ImuSample* sample, double stamp) {
                                      return time_less(sample->stamp, stamp);
                                    });
      if (lower == imu.end()) {
        before_imu = imu.back();
      } else {
        after_imu = *lower;
        if (lower != imu.begin()) before_imu = *(lower - 1);
      }
    }

    const double first_point = scan.points.empty() ? kNaN : scan.points.front().stamp;
    const double last_point = scan.points.empty() ? kNaN : scan.points.back().stamp;
    association << scan.scan_id << ',' << scan.bag_index << ','
                << numberText(scan.header_stamp) << ','
                << numberText(scan.raw_header_stamp) << ',' << scan.points.size() << ','
                << numberText(first_point) << ',' << numberText(last_point) << ','
                << scan_hash << ',';
    if (nearest_camera != nullptr) {
      association << nearest_camera->frame_id << ',' << nearest_camera->bag_index << ','
                  << numberText(nearest_camera->stamp) << ','
                  << numberText(nearest_camera->stamp - scan.header_stamp);
    } else {
      association << ",,,";
    }
    association << ',';
    if (before_imu != nullptr) {
      association << before_imu->bag_index << ',' << numberText(before_imu->stamp);
    } else {
      association << ',';
    }
    association << ',';
    if (after_imu != nullptr) {
      association << after_imu->bag_index << ',' << numberText(after_imu->stamp);
    } else {
      association << ',';
    }
    association << '\n';
  }
  writeTextFile(directory / "frame_association.csv", association.str());
}

}  // namespace super_livo_mapping_e
