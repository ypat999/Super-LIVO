#include "fast_livo_split/diagnostic_point_recorder.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <sstream>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace fast_livo_split {
namespace {

namespace fs = std::filesystem;

double stampSeconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

void appendLE32(std::string& out, uint32_t value) {
  for (int i = 0; i < 4; ++i) {
    out.push_back(static_cast<char>((value >> (8 * i)) & 0xff));
  }
}

void appendLE16(std::string& out, uint16_t value) {
  for (int i = 0; i < 2; ++i) {
    out.push_back(static_cast<char>((value >> (8 * i)) & 0xff));
  }
}

uint16_t crc16(const uint8_t* data, size_t size) {
  uint32_t crc = 0xffff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      const bool odd = (crc & 1U) != 0;
      crc >>= 1;
      if (odd) crc ^= 0xa001;
    }
  }
  return static_cast<uint16_t>(crc);
}

uint32_t crc32(const uint8_t* data, size_t size) {
  uint32_t crc = 0xffffffffU;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1U)));
    }
  }
  return ~crc;
}

struct ZipEntry {
  std::string name;
  std::string payload;
};

void addEntry(std::vector<ZipEntry>& entries, const std::string& name,
              const void* data, size_t bytes) {
  ZipEntry entry;
  entry.name = name;
  entry.payload.assign(static_cast<const char*>(data), bytes);
  entries.push_back(std::move(entry));
}

std::string npyHeader(const std::vector<uint64_t>& shape, bool fortran,
                      const std::string& descr) {
  std::ostringstream shape_text;
  shape_text << '(';
  for (size_t i = 0; i < shape.size(); ++i) {
    if (i) shape_text << ", ";
    shape_text << shape[i];
  }
  if (shape.size() == 1) shape_text << ',';
  shape_text << ')';
  std::string dict = "{'descr': '" + descr + "', 'fortran_order': " +
                     (fortran ? "True" : "False") +
                     ", 'shape': " + shape_text.str() + ", }";
  const size_t preamble = 10;  // magic(6)+version(2)+header_len(2)
  size_t header_len = dict.size() + 1;  // trailing newline
  while ((preamble + header_len) % 64 != 0) ++header_len;
  dict.append(header_len - dict.size() - 1, ' ');
  dict.push_back('\n');
  std::string out = "\x93NUMPY";
  out.push_back('\x01');
  out.push_back('\x00');
  appendLE16(out, static_cast<uint16_t>(dict.size()));
  out += dict;
  return out;
}

std::string makeNpy(const std::vector<float>& values, uint64_t rows,
                     uint64_t cols) {
  const std::string header = npyHeader({rows, cols}, false, "<f4");
  return header + std::string(reinterpret_cast<const char*>(values.data()),
                              values.size() * sizeof(float));
}

#pragma pack(push, 1)
struct ZipLocal {
  uint32_t signature{0x04034b50};
  uint16_t version{20}, flags{0}, compression{0}, time{0}, date{0x21};
  uint32_t crc{0}, compressed_size{0}, uncompressed_size{0};
  uint16_t name_size{0}, extra_size{0};
};
struct ZipCentral {
  uint32_t signature{0x02014b50};
  uint16_t made_by{20}, needed{20}, flags{0}, compression{0}, time{0}, date{0x21};
  uint32_t crc{0}, compressed_size{0}, uncompressed_size{0};
  uint16_t name_size{0}, extra_size{0}, comment_size{0}, disk{0}, internal_attr{0};
  uint32_t external_attr{0}, local_offset{0};
};
struct ZipEnd {
  uint32_t signature{0x06054b50};
  uint16_t disk{0}, central_disk{0}, entries_disk{0}, entries_total{0};
  uint32_t central_size{0}, central_offset{0};
  uint16_t comment_size{0};
};
#pragma pack(pop)

std::string makeNpz(const std::vector<ZipEntry>& entries) {
  std::string out;
  struct CentralRecord {
    ZipCentral central;
    std::string name;
  };
  std::vector<CentralRecord> central;
  for (const auto& entry : entries) {
    ZipLocal local;
    local.name_size = static_cast<uint16_t>(entry.name.size());
    local.crc = crc32(reinterpret_cast<const uint8_t*>(entry.payload.data()),
                      entry.payload.size());
    local.compressed_size = local.uncompressed_size =
        static_cast<uint32_t>(entry.payload.size());
    const uint32_t offset = static_cast<uint32_t>(out.size());
    out.append(reinterpret_cast<const char*>(&local), sizeof(local));
    out += entry.name;
    out += entry.payload;
    ZipCentral c;
    c.name_size = local.name_size;
    c.crc = local.crc;
    c.compressed_size = c.uncompressed_size = local.uncompressed_size;
    c.local_offset = offset;
    central.push_back({c, entry.name});
  }
  const uint32_t central_offset = static_cast<uint32_t>(out.size());
  for (const auto& item : central) {
    out.append(reinterpret_cast<const char*>(&item.central), sizeof(item.central));
    out += item.name;
  }
  const uint32_t central_size = static_cast<uint32_t>(out.size()) - central_offset;
  ZipEnd end;
  end.entries_disk = end.entries_total = static_cast<uint16_t>(entries.size());
  end.central_offset = central_offset;
  end.central_size = central_size;
  out.append(reinterpret_cast<const char*>(&end), sizeof(end));
  return out;
}

}  // namespace

DiagnosticPointRecorder::DiagnosticPointRecorder(Options options)
    : options_(std::move(options)) {
  if (options_.output_dir.empty() || options_.stride < 1)
    throw std::runtime_error("DiagnosticPointRecorder: invalid output/stride");
  if (options_.max_pending_frames == 0) options_.max_pending_frames = 1;
  points_dir_ = options_.output_dir + "/points";
  fs::create_directories(points_dir_);
  index_.open(options_.output_dir + "/frames.jsonl",
              std::ios::out | std::ios::trunc);
  if (!index_) throw std::runtime_error("DiagnosticPointRecorder: cannot open index");
  index_ << std::setprecision(17);
  writer_ = std::thread([this]() { writerLoop(); });
}

DiagnosticPointRecorder::~DiagnosticPointRecorder() { close(); }

void DiagnosticPointRecorder::onFrame(
    const fast_livo_split_msgs::msg::LioFrame& msg) {
  ++received_;
  if (received_ % static_cast<uint64_t>(options_.stride) != 0) return;
  PendingFrame frame;
  frame.sequence = msg.sequence;
  frame.pose_time = msg.pose_time;
  frame.image_cut_time = msg.image_cut_time;
  frame.header_stamp = stampSeconds(msg.header.stamp);
  frame.scan_beg_time = msg.scan_beg_time;
  frame.scan_end_time = msg.scan_end_time;
  frame.image_time = msg.image_time;
  frame.img_time_offset = msg.img_time_offset;
  frame.pose_time_source = msg.pose_time_source;
  frame.state_kind = msg.state.state_kind;
  frame.body_cloud_frame = msg.body_cloud.header.frame_id;
  frame.has_extrinsic_il = msg.state.has_extrinsic_il;
  frame.extrinsic_il.assign(msg.state.extrinsic_il.begin(),
                            msg.state.extrinsic_il.end());
  frame.world.reserve(msg.points.size() * 3);
  frame.body.reserve(msg.points.size() * 3);
  for (const auto& p : msg.points) {
    frame.world.insert(frame.world.end(),
                       {static_cast<float>(p.point_w.x),
                        static_cast<float>(p.point_w.y),
                        static_cast<float>(p.point_w.z)});
    frame.body.insert(frame.body.end(),
                      {static_cast<float>(p.point_b.x),
                       static_cast<float>(p.point_b.y),
                       static_cast<float>(p.point_b.z)});
  }
  frame.body_cloud_count = static_cast<uint64_t>(
      msg.body_cloud.width * msg.body_cloud.height);
  if (frame.body_cloud_count) {
    sensor_msgs::PointCloud2ConstIterator<float> x(msg.body_cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(msg.body_cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(msg.body_cloud, "z");
    frame.body_cloud.reserve(frame.body_cloud_count * 3);
    for (; x != x.end(); ++x, ++y, ++z) {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
        ++invalid_clouds_;
        continue;
      }
      frame.body_cloud.insert(frame.body_cloud.end(), {*x, *y, *z});
    }
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) return;
    if (queue_.size() >= options_.max_pending_frames) {
      queue_.pop_front();
      ++dropped_queue_;
    }
    queue_.push_back(std::move(frame));
    ++accepted_;
    pending_peak_ = std::max<uint64_t>(pending_peak_, queue_.size());
  }
  cv_.notify_one();
}

void DiagnosticPointRecorder::writerLoop() {
  for (;;) {
    PendingFrame frame;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this]() { return stopping_ || !queue_.empty(); });
      if (queue_.empty()) {
        if (stopping_) break;
        continue;
      }
      frame = std::move(queue_.front());
      queue_.pop_front();
    }
    if (writeFrame(frame)) ++saved_;
    else ++write_errors_;
  }
}

bool DiagnosticPointRecorder::writeFrame(const PendingFrame& frame) {
  try {
    const uint64_t point_rows = frame.world.size() / 3;
    const uint64_t body_rows = frame.body_cloud.size() / 3;
    std::vector<ZipEntry> entries;
    // Build once: temporary strings must outlive addEntry's immediate copy.
    const std::string world = makeNpy(frame.world, point_rows, 3);
    const std::string body = makeNpy(frame.body, point_rows, 3);
    const std::string body_cloud = makeNpy(frame.body_cloud, body_rows, 3);
    addEntry(entries, "world.npy", world.data(), world.size());
    addEntry(entries, "body.npy", body.data(), body.size());
    addEntry(entries, "body_cloud.npy", body_cloud.data(), body_cloud.size());
    const std::string npz = makeNpz(entries);
    std::ostringstream name;
    name << std::setw(8) << std::setfill('0') << frame.sequence << ".npz";
    const fs::path path = fs::path(points_dir_) / name.str();
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(npz.data(), static_cast<std::streamsize>(npz.size()));
    out.close();
    if (!out) return false;

    const auto vec = [](const std::vector<double>& values) {
      std::ostringstream s;
      s << '[';
      for (size_t i = 0; i < values.size(); ++i) {
        if (i) s << ',';
        s << values[i];
      }
      s << ']';
      return s.str();
    };
    index_ << "{\"sequence\":" << frame.sequence
           << ",\"source\":\"fl2\""
           << ",\"pose_time\":" << frame.pose_time
           << ",\"image_cut_time\":" << frame.image_cut_time
           << ",\"header_stamp\":" << frame.header_stamp
           << ",\"scan_beg_time\":" << frame.scan_beg_time
           << ",\"scan_end_time\":" << frame.scan_end_time
           << ",\"image_time\":" << frame.image_time
           << ",\"img_time_offset\":" << frame.img_time_offset
           << ",\"pose_time_source\":\"" << frame.pose_time_source << '"'
           << ",\"point_count\":" << point_rows
           << ",\"body_cloud_count\":" << body_rows
           << ",\"body_cloud_frame\":\"" << frame.body_cloud_frame << '"'
           << ",\"map_mode\":2"
           << ",\"state_kind\":\"" << frame.state_kind << '"'
           << ",\"has_extrinsic_il\":" << (frame.has_extrinsic_il ? "true" : "false")
           << ",\"extrinsic_il\":" << vec(frame.extrinsic_il)
           << ",\"file\":\"points/" << name.str() << "\"}\n";
    index_.flush();
    return static_cast<bool>(index_);
  } catch (const std::exception&) {
    return false;
  }
}

void DiagnosticPointRecorder::close() {
  std::thread writer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) return;
    stopping_ = true;
  }
  cv_.notify_all();
  if (writer_.joinable()) writer_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  closed_ = true;
  if (index_.is_open()) index_.close();
  const bool clean = dropped_queue_ == 0 && write_errors_ == 0 &&
                     accepted_ == saved_ && invalid_clouds_ == 0;
  writeCompletion(clean);
}

void DiagnosticPointRecorder::writeCompletion(bool clean) {
  std::ofstream out(options_.output_dir + "/recording_complete.json",
                    std::ios::out | std::ios::trunc);
  if (!out) return;
  out << "{\n"
      << "  \"schema\": \"cpp-lio-diagnostic-recorder-v1\",\n"
      << "  \"received_frames\": " << received_ << ",\n"
      << "  \"accepted_frames\": " << accepted_ << ",\n"
      << "  \"saved_frames\": " << saved_ << ",\n"
      << "  \"dropped_queue_frames\": " << dropped_queue_ << ",\n"
      << "  \"write_errors\": " << write_errors_ << ",\n"
      << "  \"invalid_cloud_points_skipped\": " << invalid_clouds_ << ",\n"
      << "  \"pending_peak\": " << pending_peak_ << ",\n"
      << "  \"stride\": " << options_.stride << ",\n"
      << "  \"complete\": " << (clean ? "true" : "false") << "\n"
      << "}\n";
}

}  // namespace fast_livo_split
