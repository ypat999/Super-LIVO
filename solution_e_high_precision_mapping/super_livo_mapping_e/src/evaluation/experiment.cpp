#include "super_livo_mapping_e/evaluation/experiment.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <array>
#include <cstdio>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

#include <ceres/version.h>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>

#include "super_livo_mapping_e/factors/ceres_pose.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace super_livo_mapping_e {
namespace {

void ensureDir(const std::string& path) { ::mkdir(path.c_str(), 0755); }

namespace fs = std::filesystem;

std::string sha256File(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return {};
  EVP_MD_CTX* ctx = EVP_MD_CTX_new();
  if (ctx == nullptr) return {};
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
  char buffer[1 << 16];
  while (in) {
    in.read(buffer, sizeof(buffer));
    const std::streamsize count = in.gcount();
    if (count > 0) EVP_DigestUpdate(ctx, buffer, static_cast<std::size_t>(count));
  }
  EVP_DigestFinal_ex(ctx, digest, &length);
  EVP_MD_CTX_free(ctx);
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (unsigned int i = 0; i < length; ++i) out << std::setw(2) << static_cast<int>(digest[i]);
  return out.str();
}

std::string currentExecutablePath() {
  char buffer[4096] = {0};
  const ssize_t count = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
  return count > 0 ? std::string(buffer, static_cast<std::size_t>(count)) : std::string();
}

void copyProvenanceFile(const std::string& source, const std::string& destination,
                        nlohmann::json* record) {
  if (source.empty() || !fs::is_regular_file(source)) {
    *record = {{"source", source}, {"copied", false}, {"sha256", nullptr}};
    return;
  }
  std::error_code ec;
  fs::copy_file(source, destination, fs::copy_options::overwrite_existing, ec);
  *record = {{"source", source}, {"copied", !ec},
             {"snapshot", fs::path(destination).filename().string()},
             {"sha256", sha256File(source)},
             {"bytes", static_cast<std::uintmax_t>(fs::file_size(source, ec))}};
  if (ec) (*record)["error"] = ec.message();
}

std::string runCommandCapture(const std::string& command) {
  std::array<char, 256> buffer{};
  std::string result;
  FILE* pipe = ::popen(command.c_str(), "r");
  if (pipe == nullptr) return {};
  while (fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr)
    result += buffer.data();
  ::pclose(pipe);
  while (!result.empty() && (result.back() == '\n' || result.back() == '\r')) result.pop_back();
  return result;
}

nlohmann::json gitProvenance() {
  nlohmann::json git;
#ifndef E_PACKAGE_SOURCE_DIR
  git["available"] = false;
  git["reason"] = "source directory unavailable in installed build";
#else
  const std::string source = E_PACKAGE_SOURCE_DIR;
  const std::string prefix = "git -C " + source + " ";
  const std::string head = runCommandCapture(prefix + "rev-parse HEAD 2>/dev/null");
  const std::string branch = runCommandCapture(prefix + "rev-parse --abbrev-ref HEAD 2>/dev/null");
  const std::string status = runCommandCapture(
      prefix + "status --porcelain -- solution_e_high_precision_mapping "
               ".trae/specs/e-full-mapping-20261214 2>/dev/null");
  git["available"] = !head.empty();
  git["head"] = head.empty() ? nlohmann::json(nullptr) : nlohmann::json(head);
  git["branch"] = branch.empty() ? nlohmann::json(nullptr) : nlohmann::json(branch);
  git["scoped_dirty"] = !status.empty();
  git["scoped_porcelain"] = status;
  git["scope"] = "solution_e_high_precision_mapping and this E specification only; no reset/commit";
  git["note"] = "Porcelain is intentionally not a source-content hash. Executable SHA-256 and config snapshots provide run identity.";
#endif
  return git;
}

double percentile(std::vector<double> values, double q) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const double pos = q * static_cast<double>(values.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
  const std::size_t hi = static_cast<std::size_t>(std::ceil(pos));
  return values[lo] + (values[hi] - values[lo]) * (pos - lo);
}

}  // namespace

TrajectoryMetrics evaluateTrajectory(const std::vector<KeyFrameState>& estimated,
                                     const std::vector<KeyFrameState>& ground_truth,
                                     bool align_se3) {
  TrajectoryMetrics m;
  m.has_ground_truth = !ground_truth.empty();
  if (ground_truth.empty()) {
    m.note = "No independent ground truth; ATE/RPE are null/unavailable. External trajectories are references only.";
    return m;
  }
  m.alignment = align_se3 ? "SE3" : "none";
  TrajectoryEvaluator gt(ground_truth);
  std::vector<double> errors;
  std::vector<std::pair<double, Pose3d>> matched;
  for (const auto& s : estimated) {
    Pose3d T_gt;
    if (gt.query(s.stamp, &T_gt) != TrajectoryQueryStatus::kOk) continue;
    matched.emplace_back(s.stamp, T_gt);
    errors.push_back((s.T_wi.translation() - T_gt.translation()).norm());
  }
  m.matched_poses = errors.size();
  if (errors.empty()) { m.note = "No timestamp-matched poses"; return m; }
  if (align_se3) {
    // Umeyama with scale fixed to 1. Deliberately no Sim(3) option.
    Vector3d me = Vector3d::Zero(), mg = Vector3d::Zero();
    std::size_t n = 0;
    for (const auto& s : estimated) {
      Pose3d g;
      if (gt.query(s.stamp, &g) != TrajectoryQueryStatus::kOk) continue;
      me += s.T_wi.translation();
      mg += g.translation();
      ++n;
    }
    me /= static_cast<double>(n);
    mg /= static_cast<double>(n);
    Matrix3d cov = Matrix3d::Zero();
    for (const auto& s : estimated) {
      Pose3d g;
      if (gt.query(s.stamp, &g) != TrajectoryQueryStatus::kOk) continue;
      cov += (s.T_wi.translation() - me) * (g.translation() - mg).transpose();
    }
    Eigen::JacobiSVD<Matrix3d> svd(cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Matrix3d U = svd.matrixU(), V = svd.matrixV();
    Matrix3d S = Matrix3d::Identity();
    if ((U * V.transpose()).determinant() < 0) S(2, 2) = -1;
    const Matrix3d R = U * S * V.transpose();
    const Vector3d t = mg - R * me;
    errors.clear();
    for (const auto& s : estimated) {
      Pose3d g;
      if (gt.query(s.stamp, &g) != TrajectoryQueryStatus::kOk) continue;
      errors.push_back((R * s.T_wi.translation() + t - g.translation()).norm());
    }
  }
  double sum_sq = 0.0;
  for (double e : errors) sum_sq += e * e;
  m.ate_rmse = std::sqrt(sum_sq / errors.size());
  m.ate_median = percentile(errors, 0.5);
  m.ate_p95 = percentile(errors, 0.95);
  m.note = "Position ATE only; timestamps and frame origin must be independently verified.";
  return m;
}

double pointToPlaneRmse(const std::vector<LidarObservation>& observations,
                        const std::vector<KeyFrameState>& states,
                        const Pose3d& T_il, double* median, double* p95) {
  std::map<KfId, Pose3d> poses;
  for (const auto& s : states) poses[s.id] = s.T_wi;
  std::vector<double> values;
  for (const auto& obs : observations) {
    if (!obs.train) continue;
    const auto it = poses.find(obs.kf);
    if (it == poses.end()) continue;
    const Vector3d p_i = obs.has_reference_motion ? obs.p_i_reference : T_il * obs.p_l;
    const Vector3d p_w = it->second * p_i;
    values.push_back(obs.plane_normal.dot(p_w - obs.plane_point));
  }
  if (median) *median = std::abs(percentile(values, 0.5));
  if (p95) *p95 = std::abs(percentile(values, 0.95));
  if (values.empty()) return 0.0;
  double ss = 0.0;
  for (double v : values) ss += v * v;
  return std::sqrt(ss / values.size());
}

std::string createRunDirectory(const std::string& root, const std::string& dataset,
                               const std::string& stage, const std::string& run_id) {
  ensureDir(root);
  const std::string dataset_dir = root + "/" + dataset;
  ensureDir(dataset_dir);
  const std::string stage_dir = dataset_dir + "/" + stage;
  ensureDir(stage_dir);
  std::string dir = stage_dir + "/" + run_id;
  if (::mkdir(dir.c_str(), 0755) != 0 && errno == EEXIST) {
    // Never reuse an existing nonempty result silently.
    std::string unique = dir + "_" + std::to_string(
        std::chrono::system_clock::now().time_since_epoch().count());
    dir = unique;
    if (::mkdir(dir.c_str(), 0755) != 0) return "";
  }
  for (const char* sub : {"trajectory", "optimization", "maps", "evaluation", "input_audit"}) {
    ensureDir(dir + "/" + sub);
  }
  return dir;
}

bool writeJson(const std::string& path, const std::string& json_text) {
  std::ofstream out(path);
  if (!out) return false;
  out << json_text;
  return static_cast<bool>(out);
}

std::string makeRunManifest(const std::string& run_dir, const std::string& status,
                            const std::string& stage, const MappingConfig& config,
                            const std::vector<std::string>& input_paths) {
  nlohmann::json j;
  j["schema"] = "super_livo_mapping_e/run_manifest/v1";
  j["status"] = status;
  j["stage"] = stage;
  j["created_unix_s"] = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  j["ceres_version"] = std::to_string(CERES_VERSION_MAJOR) + "." +
                       std::to_string(CERES_VERSION_MINOR) + "." +
                       std::to_string(CERES_VERSION_REVISION);
  j["calibration_yaml"] = config.calibration_yaml;
  j["time"] = {{"lidar_offset_s", config.time.lidar_offset_s},
               {"imu_offset_s", config.time.imu_offset_s},
               {"image_offset_s", config.time.image_offset_s},
               {"use_exposure_midpoint", config.time.use_exposure_midpoint}};
  j["output_contract"] = {{"rgb_voxel_size", 0.0},
                          {"voxel_downsample", 0.0},
                          {"spatial_dedup", false},
                          {"keep_duplicate_source_points", true}};
  j["run_dir"] = run_dir;
  j["command_line"] = config.command_line;

  // AC-13 provenance: preserve the actual calibration and supplied input
  // files. Snapshots are copied into the run directory; hashes never substitute
  // for the original data and no input is modified.
  const std::string provenance = run_dir + "/provenance";
  ::mkdir(provenance.c_str(), 0755);
  nlohmann::json inputs = nlohmann::json::object();
  int input_index = 0;
  for (const auto& input : input_paths) {
    if (input.empty()) continue;
    const std::string name = "input_" + std::to_string(input_index++) + "_" +
                             fs::path(input).filename().string();
    nlohmann::json record;
    copyProvenanceFile(input, provenance + "/" + name, &record);
    inputs[input] = std::move(record);
  }
  j["inputs"] = std::move(inputs);
  nlohmann::json calibration;
  copyProvenanceFile(config.calibration_yaml,
                     provenance + "/calibration.yaml", &calibration);
  j["calibration_snapshot"] = std::move(calibration);
  if (!config.source_path.empty()) {
    nlohmann::json mapping_config;
    copyProvenanceFile(config.source_path,
                       provenance + "/mapping_config.yaml", &mapping_config);
    j["mapping_config_snapshot"] = std::move(mapping_config);
  }
  if (!config.extrinsic_yaml.empty() && config.extrinsic_yaml != config.calibration_yaml) {
    nlohmann::json extrinsic;
    copyProvenanceFile(config.extrinsic_yaml,
                       provenance + "/extrinsic.yaml", &extrinsic);
    j["extrinsic_snapshot"] = std::move(extrinsic);
  }
  if (!config.intrinsics_yaml.empty() && config.intrinsics_yaml != config.calibration_yaml) {
    nlohmann::json intrinsics;
    copyProvenanceFile(config.intrinsics_yaml,
                       provenance + "/intrinsics.yaml", &intrinsics);
    j["intrinsics_snapshot"] = std::move(intrinsics);
  }
  const std::string executable = currentExecutablePath();
  j["executable"] = {{"path", executable}, {"sha256", sha256File(executable)}};
  j["git"] = gitProvenance();
  j["provenance_note"] =
      "Input/calibration snapshots and executable hash are recorded when readable; "
      "missing optional files are marked false/null rather than fabricated. "
      "created_unix_s changes between RUNNING/FINAL manifest updates.";
  const std::string text = j.dump(2) + "\n";
  writeJson(run_dir + "/manifest.json", text);
  return text;
}

}  // namespace super_livo_mapping_e
