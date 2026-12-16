#include "super_livo_mapping_e/reconstruction/optimized_deskew.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

namespace super_livo_mapping_e {

std::vector<WorldPoint> reconstructWorldPoints(
    const std::vector<RawScan>& scans, const TrajectoryEvaluator& trajectory,
    const Calibration& calibration, const ReconstructionConfig& config,
    ReconstructReport* report) {
  ReconstructReport local;
  local.trajectory_version = trajectory.version();
  std::vector<WorldPoint> world;
  for (const RawScan& scan : scans) {
    world.reserve(world.size() + scan.points.size());
    for (const LidarPoint& point : scan.points) {
      ++local.input_points;
      if (!point.p_l.allFinite()) { ++local.skipped_nonfinite; continue; }
      const double range = point.p_l.norm();
      if (range < config.min_range_m || range > config.max_range_m) {
        ++local.skipped_range;
        continue;
      }
      Pose3d T_wi;
      const auto status = trajectory.query(point.stamp, &T_wi);
      if (status != TrajectoryQueryStatus::kOk) {
        ++local.skipped_missing_pose;
        if (status == TrajectoryQueryStatus::kBeforeStart) ++local.skipped_before_start;
        else if (status == TrajectoryQueryStatus::kAfterEnd) ++local.skipped_after_end;
        else if (status == TrajectoryQueryStatus::kGap) ++local.skipped_gap;
        continue;
      }
      WorldPoint out;
      out.p_l = point.p_l;
      out.p_w = T_wi * (calibration.T_il * point.p_l);
      if (!out.p_w.allFinite()) { ++local.skipped_nonfinite; continue; }
      out.timestamp = point.stamp;
      out.intensity = point.intensity;
      out.scan_id = static_cast<std::uint32_t>(scan.scan_id);
      out.point_id = point.point_index;
      world.push_back(out);
      ++local.output_points;
    }
  }
  if (report != nullptr) *report = local;
  return world;
}

SourcePointDeltaReport compareSourcePointPositions(
    const std::vector<WorldPoint>& initial,
    const std::vector<WorldPoint>& optimized) {
  struct Key {
    std::uint32_t scan;
    std::uint32_t point;
    bool operator<(const Key& other) const {
      return scan != other.scan ? scan < other.scan : point < other.point;
    }
    bool operator==(const Key& other) const {
      return scan == other.scan && point == other.point;
    }
  };
  std::vector<std::pair<Key, const WorldPoint*>> a, b;
  a.reserve(initial.size());
  b.reserve(optimized.size());
  for (const auto& p : initial) a.push_back({{p.scan_id, p.point_id}, &p});
  for (const auto& p : optimized) b.push_back({{p.scan_id, p.point_id}, &p});
  const auto by_key = [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; };
  std::sort(a.begin(), a.end(), by_key);
  std::sort(b.begin(), b.end(), by_key);

  SourcePointDeltaReport report;
  report.initial_points = initial.size();
  report.optimized_points = optimized.size();
  std::vector<double> distances;
  distances.reserve(std::min(a.size(), b.size()));
  std::size_t i = 0, j = 0;
  double squared_sum = 0.0;
  while (i < a.size() || j < b.size()) {
    if (j == b.size() || (i < a.size() && a[i].first < b[j].first)) {
      ++report.initial_only;
      ++i;
      continue;
    }
    if (i == a.size() || b[j].first < a[i].first) {
      ++report.optimized_only;
      ++j;
      continue;
    }
    const WorldPoint& p0 = *a[i].second;
    const WorldPoint& p1 = *b[j].second;
    if (p0.timestamp != p1.timestamp) ++report.timestamp_mismatches;
    const double d = (p0.p_w - p1.p_w).norm();
    if (std::isfinite(d)) {
      distances.push_back(d);
      squared_sum += d * d;
      report.displacement_mean_m += d;
      report.displacement_max_m = std::max(report.displacement_max_m, d);
    }
    ++report.common_points;
    ++i;
    ++j;
  }
  if (!distances.empty()) {
    std::sort(distances.begin(), distances.end());
    const auto percentile = [&](double q) {
      const double pos = q * static_cast<double>(distances.size() - 1);
      const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
      const std::size_t hi = static_cast<std::size_t>(std::ceil(pos));
      return distances[lo] + (distances[hi] - distances[lo]) * (pos - lo);
    };
    report.displacement_mean_m /= static_cast<double>(distances.size());
    report.displacement_rmse_m = std::sqrt(squared_sum / distances.size());
    report.displacement_median_m = percentile(0.50);
    report.displacement_p95_m = percentile(0.95);
    report.displacement_p99_m = percentile(0.99);
  }
  report.same_source_set = report.initial_only == 0 && report.optimized_only == 0 &&
                           report.timestamp_mismatches == 0;
  return report;
}

ExternalPcdApplyReport applyExternalSourcePcd(
    const std::string& path, std::vector<WorldPoint>* points,
    const std::unordered_map<std::uint32_t, std::uint32_t>& scan_id_map,
    double timestamp_tolerance_s) {
  if (points == nullptr) throw std::runtime_error("external PCD destination is null");
  if (!std::isfinite(timestamp_tolerance_s) || timestamp_tolerance_s < 0.0)
    throw std::runtime_error("external PCD timestamp tolerance must be finite and nonnegative");
  ExternalPcdApplyReport report;
  report.path = path;
  report.source_points = points->size();
  report.timestamp_tolerance_s = timestamp_tolerance_s;
  report.scan_id_remap_enabled = !scan_id_map.empty();
  report.scan_id_map = scan_id_map;
  if (!points->empty()) {
    const auto minmax = std::minmax_element(
        points->begin(), points->end(), [](const WorldPoint& a, const WorldPoint& b) {
          return a.scan_id < b.scan_id;
        });
    report.min_source_scan_id = minmax.first->scan_id;
    report.max_source_scan_id = minmax.second->scan_id;
  }

  struct SourceKey {
    std::uint32_t scan;
    std::uint32_t point;
    bool operator==(const SourceKey& other) const {
      return scan == other.scan && point == other.point;
    }
  };
  struct SourceKeyHash {
    std::size_t operator()(const SourceKey& key) const {
      std::uint64_t value = (static_cast<std::uint64_t>(key.scan) << 32) | key.point;
      value ^= value >> 33;
      value *= 0xff51afd7ed558ccdULL;
      value ^= value >> 33;
      return static_cast<std::size_t>(value);
    }
  };
  std::unordered_map<SourceKey, std::size_t, SourceKeyHash> source_by_key;
  source_by_key.reserve(points->size() * 1.3);
  for (std::size_t i = 0; i < points->size(); ++i) {
    const SourceKey key{(*points)[i].scan_id, (*points)[i].point_id};
    if (!source_by_key.emplace(key, i).second) {
      throw std::runtime_error("reconstructed source contains duplicate scan_id/point_id: " +
                               std::to_string(key.scan) + "/" + std::to_string(key.point));
    }
  }

  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot open --optimized-pcd: " + path);
  std::string line;
  std::vector<std::string> fields;
  std::vector<std::string> types;
  std::vector<std::size_t> sizes;
  std::uint64_t declared_points = 0;
  std::size_t data_offset = 0;
  bool has_width = false;
  std::uint64_t width = 0;
  std::uint64_t height = 1;
  while (std::getline(input, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::istringstream iss(line);
    std::string key;
    iss >> key;
    if (key == "FIELDS") {
      std::string field;
      while (iss >> field) fields.push_back(field);
    } else if (key == "SIZE") {
      std::size_t size;
      while (iss >> size) sizes.push_back(size);
    } else if (key == "TYPE") {
      std::string type;
      while (iss >> type) types.push_back(type);
    } else if (key == "POINTS") {
      iss >> declared_points;
    } else if (key == "WIDTH") {
      iss >> width;
      has_width = true;
    } else if (key == "HEIGHT") {
      iss >> height;
    } else if (key == "DATA") {
      std::string encoding;
      iss >> encoding;
      if (encoding != "binary")
        throw std::runtime_error("external PCD must use DATA binary: " + path);
      data_offset = static_cast<std::size_t>(input.tellg());
      break;
    }
  }
  if (fields.empty() || fields.size() != sizes.size())
    throw std::runtime_error("external PCD has invalid FIELDS/SIZE metadata");
  if (!types.empty() && types.size() != fields.size())
    throw std::runtime_error("external PCD TYPE count does not match FIELDS");
  if (!has_width || width != declared_points || height == 0 ||
      (declared_points != 0 && width * height != declared_points))
    throw std::runtime_error("external PCD WIDTH/HEIGHT/POINTS are inconsistent");
  std::unordered_map<std::string, std::size_t> offsets;
  std::size_t step = 0;
  for (std::size_t i = 0; i < fields.size(); ++i) {
    if (sizes[i] == 0 || sizes[i] > sizeof(double))
      throw std::runtime_error("unsupported external PCD field size for " + fields[i]);
    if (!offsets.emplace(fields[i], step).second)
      throw std::runtime_error("duplicate external PCD field " + fields[i]);
    step += sizes[i];
  }
  if (step == 0) throw std::runtime_error("external PCD has zero point step");
  for (const char* required : {"x", "y", "z", "scan_id", "point_id", "timestamp"}) {
    const auto it = offsets.find(required);
    if (it == offsets.end())
      throw std::runtime_error(std::string("external PCD missing ") + required);
    const std::size_t index = static_cast<std::size_t>(
        std::distance(fields.begin(), std::find(fields.begin(), fields.end(), required)));
    const bool type_ok = types.empty() ||
        (std::string(required) == "timestamp" ? types[index] == "F" && sizes[index] == 8
         : std::string(required) == "scan_id" || std::string(required) == "point_id"
             ? types[index] == "U" && sizes[index] == 4
             : types[index] == "F" && sizes[index] == 4);
    if (!type_ok)
      throw std::runtime_error("external PCD field has unsupported type/size: " +
                               std::string(required));
  }
  if (declared_points != points->size()) {
    throw std::runtime_error("external PCD count " + std::to_string(declared_points) +
                             " != reconstructed source count " +
                             std::to_string(points->size()));
  }
  report.external_points = declared_points;
  input.seekg(static_cast<std::streamoff>(data_offset));
  if (!input) throw std::runtime_error("cannot seek external PCD payload");

  struct Update {
    std::size_t destination;
    Vector3d xyz;
  };
  std::vector<Update> updates;
  updates.reserve(points->size());
  std::vector<bool> assigned(points->size(), false);
  std::vector<unsigned char> buffer(step);
  const auto read_scalar = [&](const std::string& name) -> std::uint64_t {
    const std::size_t off = offsets.at(name);
    const std::size_t index = static_cast<std::size_t>(
        std::distance(fields.begin(), std::find(fields.begin(), fields.end(), name)));
    std::uint64_t raw = 0;
    std::memcpy(&raw, buffer.data() + off, sizes[index]);
    return raw;
  };
  const auto read_f32 = [&](const std::string& name) -> float {
    const std::uint32_t raw = static_cast<std::uint32_t>(read_scalar(name));
    float value;
    std::memcpy(&value, &raw, sizeof(value));
    return value;
  };
  const auto read_f64 = [&](const std::string& name) -> double {
    const std::uint64_t raw = read_scalar(name);
    double value;
    std::memcpy(&value, &raw, sizeof(value));
    return value;
  };

  for (std::uint64_t row = 0; row < declared_points; ++row) {
    input.read(reinterpret_cast<char*>(buffer.data()), static_cast<std::streamsize>(step));
    if (!input)
      throw std::runtime_error("short external PCD payload at row " + std::to_string(row));
    const std::uint32_t external_scan = static_cast<std::uint32_t>(read_scalar("scan_id"));
    const std::uint32_t point_id = static_cast<std::uint32_t>(read_scalar("point_id"));
    std::uint32_t scan_id = external_scan;
    if (!scan_id_map.empty()) {
      const auto mapped = scan_id_map.find(external_scan);
      if (mapped == scan_id_map.end())
        throw std::runtime_error("external scan_id has no explicit global-to-local mapping: " +
                                 std::to_string(external_scan));
      scan_id = mapped->second;
      if (scan_id != external_scan) ++report.remapped_scan_ids;
    }
    const SourceKey key{scan_id, point_id};
    const auto found = source_by_key.find(key);
    if (found == source_by_key.end()) {
      throw std::runtime_error("external source ID not found: scan=" +
                               std::to_string(external_scan) + ", mapped_scan=" +
                               std::to_string(scan_id) + ", point=" +
                               std::to_string(point_id));
    }
    const std::size_t destination = found->second;
    if (assigned[destination])
      throw std::runtime_error("duplicate external source identity: " +
                               std::to_string(external_scan) + "/" +
                               std::to_string(point_id));
    const double timestamp = read_f64("timestamp");
    if (!std::isfinite(timestamp) ||
        std::abs(timestamp - (*points)[destination].timestamp) > timestamp_tolerance_s) {
      throw std::runtime_error("external timestamp mismatch at scan/point " +
                               std::to_string(external_scan) + "/" +
                               std::to_string(point_id) + ": external=" +
                               std::to_string(timestamp) + ", reconstructed=" +
                               std::to_string((*points)[destination].timestamp));
    }
    const Vector3d xyz(read_f32("x"), read_f32("y"), read_f32("z"));
    if (!xyz.allFinite())
      throw std::runtime_error("nonfinite external XYZ at scan/point " +
                                std::to_string(external_scan) + "/" +
                                std::to_string(point_id));
    updates.push_back({destination, xyz});
    assigned[destination] = true;
  }
  for (std::size_t i = 0; i < assigned.size(); ++i) {
    if (!assigned[i])
      throw std::runtime_error("external PCD does not cover reconstructed source scan=" +
                               std::to_string((*points)[i].scan_id) + ", point=" +
                               std::to_string((*points)[i].point_id));
  }
  char extra = 0;
  input.read(&extra, 1);
  if (input.gcount() != 0)
    throw std::runtime_error("external PCD has trailing bytes after declared point payload");

  // Commit only after every row and the complete source set have passed.
  for (const Update& update : updates)
    (*points)[update.destination].p_w = update.xyz;
  report.matched_points = updates.size();
  return report;
}

namespace {

float packRgb(std::uint8_t r, std::uint8_t g, std::uint8_t b) {
  const std::uint32_t rgb = (static_cast<std::uint32_t>(r) << 16) |
                            (static_cast<std::uint32_t>(g) << 8) |
                            static_cast<std::uint32_t>(b);
  float value;
  static_assert(sizeof(value) == sizeof(rgb), "Unexpected float size");
  std::memcpy(&value, &rgb, sizeof(value));
  return value;
}

std::string parentDir(const std::string& path) {
  const auto pos = path.find_last_of("/\\");
  return pos == std::string::npos ? "." : path.substr(0, pos);
}

}  // namespace

bool writeSourcePcd(const std::string& path, const std::vector<WorldPoint>& points,
                    bool with_color, std::string* error) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    if (error) *error = "Cannot open PCD for writing: " + path;
    return false;
  }
  out << "# .PCD v0.7 - Solution E source-preserving reconstruction\n"
      << "VERSION 0.7\n"
      << "FIELDS x y z intensity";
  if (with_color) out << " rgb";
  out << " scan_id point_id timestamp\n"
      << "SIZE 4 4 4 4";
  if (with_color) out << " 4";
  out << " 4 4 8\n"
      << "TYPE F F F F";
  if (with_color) out << " F";
  out << " U U F\n"
      << "COUNT 1 1 1 1";
  if (with_color) out << " 1";
  out << " 1 1 1\n"
      << "WIDTH " << points.size() << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\n"
      << "DATA binary\n";
  for (const auto& p : points) {
    const float xyz[3] = {static_cast<float>(p.p_w.x()), static_cast<float>(p.p_w.y()),
                          static_cast<float>(p.p_w.z())};
    out.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
    out.write(reinterpret_cast<const char*>(&p.intensity), sizeof(float));
    if (with_color) {
      const float rgb = p.has_color ? packRgb(p.r, p.g, p.b) : 0.0F;
      out.write(reinterpret_cast<const char*>(&rgb), sizeof(float));
    }
    out.write(reinterpret_cast<const char*>(&p.scan_id), sizeof(std::uint32_t));
    out.write(reinterpret_cast<const char*>(&p.point_id), sizeof(std::uint32_t));
    out.write(reinterpret_cast<const char*>(&p.timestamp), sizeof(double));
  }
  out.close();
  if (!out) {
    if (error) *error = "Failed while writing PCD payload: " + path;
    return false;
  }
  return true;
}

PcdValidation validateSourcePcd(const std::string& path,
                                std::uint64_t expected_source_points) {
  PcdValidation v;
  v.path = path;
  std::ifstream in(path, std::ios::binary);
  if (!in) { v.error = "open_failed"; return v; }
  std::string line;
  bool binary = false;
  std::uint64_t width = 0, height = 0;
  std::size_t header_bytes = 0;
  while (std::getline(in, line)) {
    header_bytes += line.size() + 1;
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key == "FIELDS") {
      std::string field;
      while (ss >> field) {
        if (field == "scan_id") v.has_scan_id = true;
        if (field == "point_id") v.has_point_id = true;
        if (field == "timestamp") v.has_timestamp = true;
        if (field == "rgb") v.colored_points = 0;  // field presence, count later
      }
    } else if (key == "POINTS") {
      ss >> v.declared_points;
    } else if (key == "WIDTH") {
      ss >> width;
    } else if (key == "HEIGHT") {
      ss >> height;
    } else if (key == "DATA") {
      std::string mode;
      ss >> mode;
      binary = mode == "binary";
      break;
    }
  }
  if (!binary || v.declared_points == 0) {
    // Empty clouds are valid outputs but have no payload to inspect.
    if (binary && v.declared_points == 0) v.ok = true;
    else v.error = binary ? "empty_or_invalid_points" : "only_binary_supported";
    return v;
  }
  if (width * height != v.declared_points) v.error = "width_height_mismatch";
  // Determine rgb from the header because colored_points is a payload count.
  in.clear();
  in.seekg(0);
  bool has_rgb = false;
  while (std::getline(in, line)) {
    if (line.rfind("FIELDS", 0) == 0 && line.find(" rgb") != std::string::npos) has_rgb = true;
    if (line.rfind("DATA", 0) == 0) break;
  }
  const std::size_t stride = 16 + (has_rgb ? 4 : 0) + 4 + 4 + 8;
  in.seekg(static_cast<std::streamoff>(header_bytes));
  std::vector<char> record(stride);
  for (std::uint64_t i = 0; i < v.declared_points; ++i) {
    in.read(record.data(), static_cast<std::streamsize>(record.size()));
    if (!in) { v.error = "truncated_payload"; return v; }
    float xyz[3];
    std::memcpy(xyz, record.data(), sizeof(xyz));
    if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])) ++v.finite_xyz;
    if (has_rgb) {
      float rgb;
      std::memcpy(&rgb, record.data() + 16, sizeof(float));
      std::uint32_t packed;
      std::memcpy(&packed, &rgb, sizeof(packed));
      if ((packed & 0x00FFFFFFu) != 0) ++v.colored_points;
    }
  }
  pcl::PCLPointCloud2 cloud;
  if (pcl::io::loadPCDFile(path, cloud) != 0 ||
      static_cast<std::uint64_t>(cloud.width) * cloud.height != v.declared_points) {
    v.error = "pcl_parse_or_count_failed";
    return v;
  }
  v.read_points = v.declared_points;
  v.source_points = v.declared_points;
  if (expected_source_points != 0 && expected_source_points != v.declared_points) {
    v.error = "source_count_mismatch";
    return v;
  }
  if (v.finite_xyz != v.declared_points) { v.error = "nonfinite_xyz"; return v; }
  if (!v.has_scan_id || !v.has_point_id || !v.has_timestamp) {
    v.error = "missing_source_fields";
    return v;
  }
  v.ok = v.error.empty();
  return v;
}

}  // namespace super_livo_mapping_e
