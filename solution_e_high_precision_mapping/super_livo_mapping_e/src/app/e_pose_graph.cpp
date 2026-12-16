#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/optimizer/pose_graph_optimizer.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace fs = std::filesystem;
using super_livo_mapping_e::KeyFrameState;
using super_livo_mapping_e::KfId;
using super_livo_mapping_e::LoopConstraint;
using super_livo_mapping_e::Matrix3d;
using super_livo_mapping_e::Pose3d;
using super_livo_mapping_e::Vector3d;
using json = nlohmann::json;

namespace {

struct CliOptions {
  fs::path trajectory;
  fs::path loops;
  fs::path out_dir;
  int max_iterations{30};
};

void printUsage(std::ostream* out) {
  *out << "Usage: e_pose_graph --trajectory TRAJECTORY.tum --out-dir DIR "
          "[--loops LOOPS.json] [--max-iterations 30]\n"
          "\n"
          "TUM rows are timestamp tx ty tz qx qy qz qw and are IMU poses. "
          "Loop IDs are zero-based input row indices because TUM has no ID field.\n"
          "rotation_information/translation_information are square-root "
          "information matrices (3x3 rows or diagonal [x,y,z]); residuals are "
          "whitened as R*r.\n";
}

CliOptions parseArgs(int argc, char** argv) {
  CliOptions options;
  bool have_trajectory = false;
  bool have_out_dir = false;
  auto requireValue = [&](int* i, const char* flag) -> std::string {
    if (*i + 1 >= argc) throw std::runtime_error(std::string(flag) + " requires a value");
    ++(*i);
    return argv[*i];
  };
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      printUsage(&std::cout);
      std::exit(0);
    }
    if (arg == "--trajectory") {
      options.trajectory = requireValue(&i, "--trajectory");
      have_trajectory = true;
    } else if (arg == "--loops") {
      options.loops = requireValue(&i, "--loops");
    } else if (arg == "--out-dir") {
      options.out_dir = requireValue(&i, "--out-dir");
      have_out_dir = true;
    } else if (arg == "--max-iterations") {
      const std::string value = requireValue(&i, "--max-iterations");
      std::size_t consumed = 0;
      try {
        options.max_iterations = std::stoi(value, &consumed);
      } catch (const std::exception&) {
        throw std::runtime_error("invalid --max-iterations: " + value);
      }
      if (consumed != value.size() || options.max_iterations <= 0) {
        throw std::runtime_error("--max-iterations must be a positive integer");
      }
    } else {
      throw std::runtime_error("unknown argument: " + arg);
    }
  }
  if (!have_trajectory) throw std::runtime_error("--trajectory is required");
  if (!have_out_dir) throw std::runtime_error("--out-dir is required");
  if (options.out_dir.empty()) throw std::runtime_error("--out-dir must not be empty");
  return options;
}

// Small dependency-free SHA-256 implementation for deterministic input and
// output audit digests.
class Sha256 {
 public:
  Sha256() { reset(); }

  void update(const std::uint8_t* data, std::size_t size) {
    for (std::size_t i = 0; i < size; ++i) {
      buffer_[buffer_size_++] = data[i];
      if (buffer_size_ == 64) {
        transform(buffer_.data());
        bit_length_ += 512;
        buffer_size_ = 0;
      }
    }
  }

  std::string finish() {
    const std::uint64_t remaining_bits = bit_length_ + buffer_size_ * 8;
    buffer_[buffer_size_++] = 0x80;
    if (buffer_size_ > 56) {
      std::fill(buffer_.begin() + static_cast<std::ptrdiff_t>(buffer_size_),
                buffer_.end(), 0);
      transform(buffer_.data());
      buffer_size_ = 0;
    }
    std::fill(buffer_.begin() + static_cast<std::ptrdiff_t>(buffer_size_),
              buffer_.begin() + 56, 0);
    for (int i = 0; i < 8; ++i) {
      buffer_[63 - i] = static_cast<std::uint8_t>((remaining_bits >> (i * 8)) & 0xff);
    }
    transform(buffer_.data());

    std::ostringstream hex;
    hex << std::hex << std::setfill('0');
    for (std::uint32_t word : state_) {
      for (int i = 3; i >= 0; --i) {
        hex << std::setw(2) << ((word >> (i * 8)) & 0xffU);
      }
    }
    return hex.str();
  }

 private:
  static std::uint32_t rotateRight(std::uint32_t x, int n) {
    return (x >> n) | (x << (32 - n));
  }

  void reset() {
    state_ = {0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
              0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U};
    buffer_.fill(0);
    buffer_size_ = 0;
    bit_length_ = 0;
  }

  void transform(const std::uint8_t* block) {
    static constexpr std::array<std::uint32_t, 64> k = {
        0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU,
        0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U, 0xd807aa98U, 0x12835b01U,
        0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U,
        0xc19bf174U, 0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
        0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU, 0x983e5152U,
        0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U,
        0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU,
        0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
        0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U,
        0xd6990624U, 0xf40e3585U, 0x106aa070U, 0x19a4c116U, 0x1e376c08U,
        0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU,
        0x682e6ff3U, 0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
        0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U};
    std::array<std::uint32_t, 64> w{};
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(block[i * 4]) << 24) |
             (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16) |
             (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8) |
             static_cast<std::uint32_t>(block[i * 4 + 3]);
    }
    for (int i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotateRight(w[i - 15], 7) ^
                               rotateRight(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = rotateRight(w[i - 2], 17) ^
                               rotateRight(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
    std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
    for (int i = 0; i < 64; ++i) {
      const std::uint32_t s1 = rotateRight(e, 6) ^ rotateRight(e, 11) ^ rotateRight(e, 25);
      const std::uint32_t ch = (e & f) ^ (~e & g);
      const std::uint32_t temp1 = h + s1 + ch + k[i] + w[i];
      const std::uint32_t s0 = rotateRight(a, 2) ^ rotateRight(a, 13) ^ rotateRight(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t temp2 = s0 + maj;
      h = g;
      g = f;
      f = e;
      e = d + temp1;
      d = c;
      c = b;
      b = a;
      a = temp1 + temp2;
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
    state_[5] += f;
    state_[6] += g;
    state_[7] += h;
  }

  std::array<std::uint32_t, 8> state_{};
  std::array<std::uint8_t, 64> buffer_{};
  std::size_t buffer_size_{0};
  std::uint64_t bit_length_{0};
};

std::string sha256File(const fs::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot open file for SHA-256: " + path.string());
  Sha256 digest;
  std::array<char, 64 * 1024> buffer{};
  while (input) {
    input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize count = input.gcount();
    if (count > 0) {
      digest.update(reinterpret_cast<const std::uint8_t*>(buffer.data()),
                    static_cast<std::size_t>(count));
    }
  }
  if (!input.eof()) throw std::runtime_error("failed reading file for SHA-256: " + path.string());
  return digest.finish();
}

bool isBlankOrComment(const std::string& line) {
  const std::size_t first = line.find_first_not_of(" \t\r\n");
  return first == std::string::npos || line[first] == '#';
}

std::vector<KeyFrameState> readStrictTum(const fs::path& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open trajectory: " + path.string());
  std::vector<KeyFrameState> states;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    if (isBlankOrComment(line)) continue;
    std::istringstream stream(line);
    double stamp = 0.0, tx = 0.0, ty = 0.0, tz = 0.0;
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 0.0;
    if (!(stream >> stamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) {
      throw std::runtime_error("malformed TUM row at line " + std::to_string(line_number) +
                               "; expected 8 numeric columns");
    }
    std::string extra;
    if (stream >> extra) {
      throw std::runtime_error("unexpected extra TUM column at line " +
                               std::to_string(line_number));
    }
    const std::array<double, 8> values = {stamp, tx, ty, tz, qx, qy, qz, qw};
    if (!std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); })) {
      throw std::runtime_error("non-finite TUM value at line " + std::to_string(line_number));
    }
    const double qnorm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(qnorm) || qnorm <= 1e-12) {
      throw std::runtime_error("zero/invalid quaternion at TUM line " +
                               std::to_string(line_number));
    }
    if (!states.empty() && !(stamp > states.back().stamp)) {
      throw std::runtime_error(
          "TUM timestamps must be strictly increasing in input order; line " +
          std::to_string(line_number) + " does not follow the previous timestamp");
    }
    Eigen::Quaterniond q(qw / qnorm, qx / qnorm, qy / qnorm, qz / qnorm);
    KeyFrameState state;
    state.id = static_cast<KfId>(states.size());
    state.stamp = stamp;
    state.T_wi = super_livo_mapping_e::makePose(
        q.toRotationMatrix(), Vector3d(tx, ty, tz));
    states.push_back(state);
  }
  if (!input.eof()) throw std::runtime_error("failed reading trajectory: " + path.string());
  if (states.empty()) throw std::runtime_error("trajectory contains no TUM poses: " + path.string());
  return states;
}

bool readDouble(const json& value, double* result) {
  if (!value.is_number()) return false;
  try {
    *result = value.get<double>();
  } catch (const std::exception&) {
    return false;
  }
  return std::isfinite(*result);
}

bool parseVector(const json& value, std::size_t size, const std::string& name,
                 Eigen::VectorXd* result, std::string* error) {
  if (!value.is_array() || value.size() != size) {
    *error = name + " must be an array of " + std::to_string(size) + " numbers";
    return false;
  }
  Eigen::VectorXd v(static_cast<Eigen::Index>(size));
  for (std::size_t i = 0; i < size; ++i) {
    if (!readDouble(value[i], &v[static_cast<Eigen::Index>(i)])) {
      *error = name + "[" + std::to_string(i) + "] must be a finite number";
      return false;
    }
  }
  *result = std::move(v);
  return true;
}

bool parsePose(const json& value, Pose3d* pose, std::string* error) {
  if (value.is_array()) {
    if (value.size() != 4) {
      *error = "T_from_to matrix must have 4 rows";
      return false;
    }
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    for (std::size_t r = 0; r < 4; ++r) {
      if (!value[r].is_array() || value[r].size() != 4) {
        *error = "T_from_to matrix row " + std::to_string(r) + " must contain 4 values";
        return false;
      }
      for (std::size_t c = 0; c < 4; ++c) {
        if (!readDouble(value[r][c], &matrix(static_cast<Eigen::Index>(r),
                                             static_cast<Eigen::Index>(c)))) {
          *error = "T_from_to matrix contains a non-finite/non-numeric entry";
          return false;
        }
      }
    }
    const Eigen::RowVector4d expected_bottom(0.0, 0.0, 0.0, 1.0);
    if ((matrix.row(3) - expected_bottom).norm() > 1e-9) {
      *error = "T_from_to matrix bottom row must be [0, 0, 0, 1]";
      return false;
    }
    *pose = Pose3d(matrix);
    return true;
  }
  if (!value.is_object()) {
    *error = "T_from_to must be an object or 4x4 matrix";
    return false;
  }
  if (!value.contains("translation") || !value.contains("quaternion_xyzw")) {
    *error = "T_from_to object requires translation and quaternion_xyzw";
    return false;
  }
  Eigen::VectorXd translation;
  Eigen::VectorXd qxyzw;
  if (!parseVector(value.at("translation"), 3, "T_from_to.translation", &translation, error) ||
      !parseVector(value.at("quaternion_xyzw"), 4, "T_from_to.quaternion_xyzw", &qxyzw, error)) {
    return false;
  }
  const double norm = qxyzw.norm();
  if (!std::isfinite(norm) || norm <= 1e-12) {
    *error = "T_from_to quaternion has zero/invalid norm";
    return false;
  }
  Eigen::Quaterniond q(qxyzw[3] / norm, qxyzw[0] / norm,
                       qxyzw[1] / norm, qxyzw[2] / norm);
  *pose = super_livo_mapping_e::makePose(q.toRotationMatrix(),
                                         Vector3d(translation[0], translation[1], translation[2]));
  return true;
}

bool parseInformation(const json& value, const std::string& name, Matrix3d* matrix,
                      std::string* error) {
  if (!value.is_array()) {
    *error = name + " must be a 3x3 array or diagonal [x,y,z]";
    return false;
  }
  if (value.size() == 3 && value[0].is_number()) {
    Eigen::VectorXd diagonal;
    if (!parseVector(value, 3, name + " diagonal", &diagonal, error)) return false;
    *matrix = diagonal.asDiagonal();
    return true;
  }
  if (value.size() != 3) {
    *error = name + " must have 3 rows";
    return false;
  }
  Matrix3d result;
  for (std::size_t r = 0; r < 3; ++r) {
    if (!value[r].is_array() || value[r].size() != 3) {
      *error = name + " row " + std::to_string(r) + " must contain 3 values";
      return false;
    }
    for (std::size_t c = 0; c < 3; ++c) {
      if (!readDouble(value[r][c], &result(static_cast<Eigen::Index>(r),
                                           static_cast<Eigen::Index>(c)))) {
        *error = name + " contains a non-finite/non-numeric entry";
        return false;
      }
    }
  }
  *matrix = result;
  return true;
}

bool parseId(const json& item, const char* key, KfId* id, std::string* error) {
  if (!item.contains(key)) {
    *error = std::string("missing ") + key;
    return false;
  }
  const json& value = item.at(key);
  if (!value.is_number_integer()) {
    *error = std::string(key) + " must be a signed 64-bit integer";
    return false;
  }
  try {
    *id = value.get<KfId>();
  } catch (const std::exception&) {
    *error = std::string(key) + " is outside the signed 64-bit ID range";
    return false;
  }
  return true;
}

struct ParsedLoop {
  bool structurally_valid{false};
  LoopConstraint loop;
  std::vector<std::string> parse_errors;
};

ParsedLoop parseLoop(const json& item) {
  ParsedLoop parsed;
  if (!item.is_object()) {
    parsed.parse_errors.push_back("loop entry must be a JSON object");
    return parsed;
  }
  std::string error;
  if (!parseId(item, "from", &parsed.loop.from, &error)) {
    parsed.parse_errors.push_back(error);
    error.clear();
  }
  if (!parseId(item, "to", &parsed.loop.to, &error)) {
    parsed.parse_errors.push_back(error);
    error.clear();
  }
  if (!item.contains("T_from_to")) {
    parsed.parse_errors.push_back("missing T_from_to");
  } else if (!parsePose(item.at("T_from_to"), &parsed.loop.T_from_to, &error)) {
    parsed.parse_errors.push_back(error);
    error.clear();
  }
  if (!item.contains("geometrically_verified")) {
    parsed.parse_errors.push_back("missing geometrically_verified");
  } else if (!item.at("geometrically_verified").is_boolean()) {
    parsed.parse_errors.push_back("geometrically_verified must be a boolean");
  } else {
    parsed.loop.geometrically_verified = item.at("geometrically_verified").get<bool>();
  }
  if (!item.contains("fitness")) {
    parsed.parse_errors.push_back("missing fitness");
  } else if (!readDouble(item.at("fitness"), &parsed.loop.fitness)) {
    parsed.parse_errors.push_back("fitness must be a finite number");
  }
  if (!item.contains("rotation_information")) {
    parsed.parse_errors.push_back("missing rotation_information");
  } else if (!parseInformation(item.at("rotation_information"), "rotation_information",
                                &parsed.loop.rotation_information, &error)) {
    parsed.parse_errors.push_back(error);
    error.clear();
  }
  if (!item.contains("translation_information")) {
    parsed.parse_errors.push_back("missing translation_information");
  } else if (!parseInformation(item.at("translation_information"), "translation_information",
                                &parsed.loop.translation_information, &error)) {
    parsed.parse_errors.push_back(error);
    error.clear();
  }
  parsed.structurally_valid = parsed.parse_errors.empty();
  return parsed;
}

json matrixJson(const Matrix3d& matrix) {
  json rows = json::array();
  for (int r = 0; r < 3; ++r) {
    json row = json::array();
    for (int c = 0; c < 3; ++c) row.push_back(matrix(r, c));
    rows.push_back(std::move(row));
  }
  return rows;
}

json poseJson(const Pose3d& pose) {
  const Vector3d p = pose.translation();
  const Eigen::Quaterniond q(pose.linear());
  return {{"translation", {p.x(), p.y(), p.z()}},
          {"quaternion_xyzw", {q.x(), q.y(), q.z(), q.w()}}};
}

json baseAudit(std::size_t index, const json& raw) {
  return {{"input_index", index}, {"raw", raw}};
}

void writeTextFile(const fs::path& path, const std::string& contents) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) throw std::runtime_error("cannot open output for writing: " + path.string());
  output.write(contents.data(), static_cast<std::streamsize>(contents.size()));
  output.close();
  if (!output) throw std::runtime_error("failed writing output: " + path.string());
}

void writeJsonFile(const fs::path& path, const json& value) {
  writeTextFile(path, value.dump(2) + "\n");
}

json finiteOrNull(double value) {
  if (std::isfinite(value)) return value;
  return nullptr;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const CliOptions options = parseArgs(argc, argv);
    const std::string input_trajectory_sha256 = sha256File(options.trajectory);
    std::string input_loops_sha256;
    if (!options.loops.empty()) input_loops_sha256 = sha256File(options.loops);

    std::vector<KeyFrameState> states = readStrictTum(options.trajectory);
    const std::vector<KeyFrameState> initial_states = states;

    std::vector<json> raw_loops;
    if (!options.loops.empty()) {
      std::ifstream input(options.loops);
      if (!input) throw std::runtime_error("cannot open loops JSON: " + options.loops.string());
      json document;
      try {
        input >> document;
      } catch (const std::exception& error) {
        throw std::runtime_error("invalid loops JSON: " + std::string(error.what()));
      }
      json loop_array;
      if (document.is_array()) {
        loop_array = document;
      } else if (document.is_object() && document.contains("loops") &&
                 document.at("loops").is_array()) {
        loop_array = document.at("loops");
      } else {
        throw std::runtime_error("loops JSON must be an array or an object with a loops array");
      }
      raw_loops = loop_array.get<std::vector<json>>();
    }

    std::vector<LoopConstraint> optimization_loops;
    std::vector<std::size_t> optimization_indices;
    std::map<std::size_t, json> audits;
    std::size_t parse_rejected = 0;
    for (std::size_t i = 0; i < raw_loops.size(); ++i) {
      ParsedLoop parsed = parseLoop(raw_loops[i]);
      if (!parsed.structurally_valid) {
        json audit = baseAudit(i, raw_loops[i]);
        audit["from"] = parsed.loop.from;
        audit["to"] = parsed.loop.to;
        audit["accepted"] = false;
        audit["reason"] = "";
        for (std::size_t e = 0; e < parsed.parse_errors.size(); ++e) {
          if (e != 0) audit["reason"] = audit["reason"].get<std::string>() + "; ";
          audit["reason"] = audit["reason"].get<std::string>() + parsed.parse_errors[e];
        }
        audits[i] = std::move(audit);
        ++parse_rejected;
      } else {
        optimization_indices.push_back(i);
        optimization_loops.push_back(parsed.loop);
      }
    }

    super_livo_mapping_e::PoseGraphReport report =
        super_livo_mapping_e::optimizePoseGraph(&states, optimization_loops,
                                                 options.max_iterations);

    for (const auto& loop_audit : report.loop_audits) {
      const std::size_t original_index = optimization_indices.at(loop_audit.input_index);
      const LoopConstraint& loop = optimization_loops.at(loop_audit.input_index);
      json audit = baseAudit(original_index, raw_loops.at(original_index));
      audit["from"] = loop.from;
      audit["to"] = loop.to;
      audit["accepted"] = loop_audit.accepted;
      audit["reason"] = loop_audit.reason;
      audit["T_from_to"] = poseJson(loop.T_from_to);
      audit["fitness"] = loop.fitness;
      audit["geometrically_verified"] = loop.geometrically_verified;
      audit["rotation_information"] = matrixJson(loop.rotation_information);
      audit["translation_information"] = matrixJson(loop.translation_information);
      audit["information_semantics"] = "square-root information; residual=R*r";
      audits[original_index] = std::move(audit);
    }

    json audit_array = json::array();
    for (const auto& [index, audit] : audits) audit_array.push_back(audit);
    // Every structurally valid input has exactly one optimizer audit and every
    // malformed item has exactly one parser audit.
    if (audits.size() != raw_loops.size()) {
      throw std::runtime_error("internal error: missing loop audit entries");
    }

    std::error_code ec;
    fs::create_directories(options.out_dir, ec);
    if (ec) {
      throw std::runtime_error("cannot create output directory: " + options.out_dir.string() +
                               ": " + ec.message());
    }
    const fs::path initial_path = options.out_dir / "trajectory_initial.tum";
    const fs::path optimized_path = options.out_dir / "trajectory_optimized.tum";
    const fs::path audit_path = options.out_dir / "loops_audit.json";
    const fs::path report_path = options.out_dir / "pose_graph_report.json";

    const auto validate_output_states = [](const std::vector<KeyFrameState>& output) {
      for (std::size_t i = 0; i < output.size(); ++i) {
        if (!output[i].T_wi.matrix().allFinite() || !std::isfinite(output[i].stamp)) {
          throw std::runtime_error("refusing to silently drop non-finite output state at index " +
                                   std::to_string(i));
        }
      }
    };
    validate_output_states(initial_states);
    validate_output_states(states);
    if (!super_livo_mapping_e::writeTum(initial_path.string(), initial_states)) {
      throw std::runtime_error("failed writing " + initial_path.string());
    }
    if (!super_livo_mapping_e::writeTum(optimized_path.string(), states)) {
      throw std::runtime_error("failed writing " + optimized_path.string());
    }

    const std::size_t total_rejected = report.rejected_loops + parse_rejected;
    json audit_document = {
        {"trajectory_id_semantics",
         "zero-based input TUM row order; IDs are not timestamps"},
        {"information_semantics",
         "rotation_information/translation_information are square-root factors R; "
         "r_whitened=R*r and Omega=R^T R"},
        {"total", raw_loops.size()},
        {"accepted", report.accepted_loops},
        {"rejected", total_rejected},
        {"loops", std::move(audit_array)},
    };
    writeJsonFile(audit_path, audit_document);

    const std::string initial_sha256 = sha256File(initial_path);
    const std::string optimized_sha256 = sha256File(optimized_path);
    const std::string audit_sha256 = sha256File(audit_path);

    json input_hashes = {
        {"trajectory", input_trajectory_sha256},
        {"loops", options.loops.empty() ? json(nullptr) : json(input_loops_sha256)},
        {"trajectory.tum", input_trajectory_sha256},
        {"loops.json", options.loops.empty() ? json(nullptr) : json(input_loops_sha256)}};
    json output_hashes = {
        {"trajectory_initial", initial_sha256},
        {"trajectory_optimized", optimized_sha256},
        {"loops_audit", audit_sha256},
        {"trajectory_initial.tum", initial_sha256},
        {"trajectory_optimized.tum", optimized_sha256},
        {"loops_audit.json", audit_sha256}};
    json report_json = {
        {"ok", report.ok},
        {"optimization_ok", report.ok},
        {"all_loops_accepted", total_rejected == 0},
        {"cost", finiteOrNull(report.final_cost)},
        {"initial_cost", finiteOrNull(report.initial_cost)},
        {"iterations", report.iterations},
        {"accepted", report.accepted_loops},
        {"rejected", total_rejected},
        {"accepted_loops", report.accepted_loops},
        {"rejected_loops", total_rejected},
        {"parsed_loop_rejections", parse_rejected},
        {"solver_message", report.message},
        {"max_iterations", options.max_iterations},
        {"state_count", states.size()},
        {"first_state_fixed", true},
        {"trajectory_id_semantics", "zero-based input TUM row order"},
        {"information_semantics", "square-root information; residual=R*r, Omega=R^T R"},
        {"inputs",
         {{"trajectory", options.trajectory.string()},
          {"loops", options.loops.empty() ? json(nullptr) : json(options.loops.string())},
          {"sha256", input_hashes}}},
        {"outputs",
         {{"trajectory_initial", initial_path.string()},
          {"trajectory_optimized", optimized_path.string()},
          {"loops_audit", audit_path.string()},
          {"sha256", output_hashes}}},
        {"input_sha256", input_hashes},
        {"output_sha256", output_hashes},
    };
    writeJsonFile(report_path, report_json);

    std::cout << "pose_graph ok=" << report.ok << " states=" << states.size()
              << " iterations=" << report.iterations
              << " cost=" << report.final_cost
              << " accepted=" << report.accepted_loops
              << " rejected=" << total_rejected << "\n"
              << "outputs=" << options.out_dir.string() << "\n";
    return report.ok ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "e_pose_graph: " << error.what() << "\n";
    printUsage(&std::cerr);
    return 2;
  }
}
