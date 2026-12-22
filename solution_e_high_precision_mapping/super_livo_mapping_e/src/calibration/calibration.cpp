#include "super_livo_mapping_e/calibration/calibration.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {
namespace {

template <typename T>
T get(const YAML::Node& node, const std::string& key, const T& fallback) {
  const YAML::Node value = node[key];
  return value && value.IsScalar() ? value.as<T>() : fallback;
}

std::vector<double> vectorValues(const YAML::Node& node) {
  std::vector<double> values;
  if (!node || !node.IsSequence()) return values;
  for (const auto& v : node) values.push_back(v.as<double>());
  return values;
}

Pose3d poseFromFl2(const std::vector<double>& R, const std::vector<double>& t) {
  if (R.size() != 9 || t.size() != 3) {
    throw std::runtime_error("Expected 3x3 row-major rotation and 3 translation values");
  }
  Matrix3d rotation;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) rotation(r, c) = R[r * 3 + c];
  // Do not silently project malformed matrices; orthonormality is checked by caller.
  return makePose(rotation, Vector3d(t[0], t[1], t[2]));
}

void requireValidRotation(const Pose3d& T, const std::string& name) {
  const Matrix3d R = T.linear();
  if (!R.allFinite() || !(R * R.transpose()).isApprox(Matrix3d::Identity(), 1e-5) ||
      std::abs(R.determinant() - 1.0) > 1e-5) {
    throw std::runtime_error("Invalid rotation in calibration: " + name);
  }
}

YAML::Node selectCalibrationGroup(const YAML::Node& root, const std::string& group) {
  if (!root || !root.IsMap()) return root;
  for (const char* key : {"bright", "Bright_Screen_Wall", "retail", "Retail_Street"}) {
    if (root[key]) return root[key];
  }
  if (group != "first" && root[group]) return root[group];
  if (root["Rcl"] || root["cam_fx"]) return root;
  return root;
}

YAML::Node loadFirstCalibrationGroup(const std::string& path) {
  // Bright_Screen_Wall/calibration.yaml is a comment-separated concatenation
  // of several YAML mappings. yaml-cpp would retain only the final duplicate
  // keys, so split at the next top-level Rcl group when "first" is requested.
  std::ifstream in(path);
  if (!in) throw std::runtime_error("Cannot open calibration YAML: " + path);
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::size_t begin = text.find("\nRcl:");
  if (begin == std::string::npos) return YAML::Load(text);
  begin += 1;
  const std::size_t next = text.find("\nRcl:", begin + 5);
  if (next == std::string::npos) return YAML::Load(text);
  return YAML::Load(text.substr(0, next + 1));
}

}  // namespace

bool CameraModel::valid() const {
  return width > 0 && height > 0 && fx > 0.0 && fy > 0.0 &&
         std::isfinite(cx) && std::isfinite(cy);
}

Vector2d CameraModel::project(const Vector3d& p_c, bool* valid) const {
  bool ok = p_c.allFinite() && p_c.z() > 1e-6 && this->valid();
  if (valid != nullptr) *valid = ok;
  if (!ok) return Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());
  return Vector2d(fx * p_c.x() / p_c.z() + cx,
                  fy * p_c.y() / p_c.z() + cy);
}

Vector3d CameraModel::unproject(const Vector2d& uv) const {
  if (!valid() || !uv.allFinite()) return Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  return Vector3d((uv.x() - cx) / fx, (uv.y() - cy) / fy, 1.0).normalized();
}

cv::Mat CameraModel::undistortMap1() const {
  cv::Mat map1, map2;
  cv::Mat K = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
  std::vector<double> D = distortion;
  while (D.size() < 4) D.push_back(0.0);
  cv::initUndistortRectifyMap(K, D, cv::Mat(), K, cv::Size(width, height),
                              CV_32FC1, map1, map2);
  return map1;
}

cv::Mat CameraModel::undistortMap2() const {
  cv::Mat map1, map2;
  cv::Mat K = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
  std::vector<double> D = distortion;
  while (D.size() < 4) D.push_back(0.0);
  cv::initUndistortRectifyMap(K, D, cv::Mat(), K, cv::Size(width, height),
                              CV_32FC1, map1, map2);
  return map2;
}

void Calibration::updateDerived() {
  // T_cl maps LiDAR->camera and T_il maps LiDAR->IMU, hence
  // T_ic = T_il * T_cl^{-1} maps camera->IMU.
  T_ic = T_il * T_cl.inverse();
}

MappingConfig loadConfig(const std::string& path) {
  MappingConfig c;
  c.source_path = path;
  if (path.empty()) return c;
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node e = root["mapping_e"] ? root["mapping_e"] : root;

  c.profile = get<std::string>(e, "profile", c.profile);
  c.calibration_yaml = get<std::string>(e, "calibration_yaml", c.calibration_yaml);
  c.intrinsics_yaml = get<std::string>(e, "intrinsics_yaml", c.intrinsics_yaml);
  c.extrinsic_yaml = get<std::string>(e, "extrinsic_yaml", c.extrinsic_yaml);
  c.calibration_group = get<std::string>(e, "calibration_group", c.calibration_group);
  c.extrinsic_format = get<std::string>(e, "extrinsic_format", c.extrinsic_format);
  c.undistort_images = get<bool>(e, "undistort_images", c.undistort_images);
  if (const YAML::Node n = e["camera"]) {
    c.undistort_images = get<bool>(n, "undistort_images", c.undistort_images);
  }

  if (const YAML::Node n = e["topics"]) {
    c.topics.lidar = get<std::string>(n, "lidar", c.topics.lidar);
    c.topics.imu = get<std::string>(n, "imu", c.topics.imu);
    c.topics.camera = get<std::string>(n, "camera", c.topics.camera);
    c.topics.lidar_type = get<std::string>(n, "lidar_type", c.topics.lidar_type);
  }
  if (const YAML::Node n = e["time"]) {
    c.time.lidar_offset_s = get<double>(n, "lidar_offset_s", c.time.lidar_offset_s);
    c.time.imu_offset_s = get<double>(n, "imu_offset_s", c.time.imu_offset_s);
    c.time.imu_acc_scale = get<double>(n, "imu_acc_scale", c.time.imu_acc_scale);
    if (!(c.time.imu_acc_scale > 0.0) || !std::isfinite(c.time.imu_acc_scale))
      throw std::runtime_error("time.imu_acc_scale must be finite and positive");
    c.time.image_offset_s = get<double>(n, "image_offset_s", c.time.image_offset_s);
    c.time.use_exposure_midpoint = get<bool>(n, "use_exposure_midpoint", c.time.use_exposure_midpoint);
    c.time.default_exposure_s = get<double>(n, "default_exposure_s", c.time.default_exposure_s);
    c.time.exposure_known = get<bool>(n, "exposure_known", c.time.exposure_known);
    c.time.lidar_header_is_first_point = get<bool>(n, "lidar_header_is_first_point", c.time.lidar_header_is_first_point);
    c.time.point_time_is_absolute = get<bool>(n, "point_time_is_absolute", c.time.point_time_is_absolute);
    c.time.max_imu_gap_s = get<double>(n, "max_imu_gap_s", c.time.max_imu_gap_s);
  }
  if (const YAML::Node n = e["optimization"]) {
    c.optimization.max_iterations = get<int>(n, "max_iterations", c.optimization.max_iterations);
    c.optimization.num_threads = get<int>(n, "num_threads", c.optimization.num_threads);
    c.optimization.huber_lidar_sigma = get<double>(n, "huber_lidar_sigma", c.optimization.huber_lidar_sigma);
    c.optimization.huber_reprojection_px = get<double>(n, "huber_reprojection_px", c.optimization.huber_reprojection_px);
    c.optimization.huber_photometric = get<double>(n, "huber_photometric", c.optimization.huber_photometric);
    c.optimization.lidar_sigma_m = get<double>(n, "lidar_sigma_m", c.optimization.lidar_sigma_m);
    c.optimization.lidar_sigma_scale = get<double>(n, "lidar_sigma_scale", c.optimization.lidar_sigma_scale);
    c.optimization.reprojection_sigma_px = get<double>(n, "reprojection_sigma_px", c.optimization.reprojection_sigma_px);
    c.optimization.max_landmark_depth_sigma_m = get<double>(
        n, "max_landmark_depth_sigma_m", c.optimization.max_landmark_depth_sigma_m);
    c.optimization.imu_gyro_noise = get<double>(n, "imu_gyro_noise", c.optimization.imu_gyro_noise);
    c.optimization.imu_acc_noise = get<double>(n, "imu_acc_noise", c.optimization.imu_acc_noise);
    c.optimization.max_keyframe_interval_s = get<double>(n, "max_keyframe_interval_s", c.optimization.max_keyframe_interval_s);
    c.optimization.keyframe_distance_m = get<double>(n, "keyframe_distance_m", c.optimization.keyframe_distance_m);
    c.optimization.keyframe_rotation_deg = get<double>(n, "keyframe_rotation_deg", c.optimization.keyframe_rotation_deg);
    c.optimization.window_keyframes = get<int>(n, "window_keyframes", c.optimization.window_keyframes);
    c.optimization.plane_min_points = get<int>(n, "plane_min_points", c.optimization.plane_min_points);
    c.optimization.plane_neighbors = get<int>(n, "plane_neighbors", c.optimization.plane_neighbors);
    c.optimization.plane_neighborhood_voxels = std::max(
        0, get<int>(n, "plane_neighborhood_voxels", c.optimization.plane_neighborhood_voxels));
    c.optimization.plane_min_range_m = std::max(
        0.0, get<double>(n, "plane_min_range_m", c.optimization.plane_min_range_m));
    c.optimization.lidar_train_scan_parity = get<int>(
        n, "lidar_train_scan_parity", c.optimization.lidar_train_scan_parity);
    c.optimization.lidar_reference_scan_parity = get<int>(
        n, "lidar_reference_scan_parity", c.optimization.lidar_reference_scan_parity);
    c.optimization.lidar_train_only_keyframe_span = get<bool>(
        n, "lidar_train_only_keyframe_span",
        c.optimization.lidar_train_only_keyframe_span);
    c.optimization.plane_exclude_same_kf_references = get<bool>(
        n, "plane_exclude_same_kf_references",
        c.optimization.plane_exclude_same_kf_references);
    c.optimization.lidar_translation_only = get<bool>(
        n, "lidar_translation_only", c.optimization.lidar_translation_only);
    c.optimization.initial_pose_prior_sigma_m = std::max(
        0.0, get<double>(n, "initial_pose_prior_sigma_m",
                          c.optimization.initial_pose_prior_sigma_m));
    c.optimization.lidar_point_stride = std::max(
        1, get<int>(n, "lidar_point_stride", c.optimization.lidar_point_stride));
    c.optimization.plane_max_distance_m = get<double>(n, "plane_max_distance_m", c.optimization.plane_max_distance_m);
    c.optimization.use_imu = get<bool>(n, "use_imu", c.optimization.use_imu);
    c.optimization.use_lidar = get<bool>(n, "use_lidar", c.optimization.use_lidar);
    c.optimization.use_visual = get<bool>(n, "use_visual", c.optimization.use_visual);
    c.optimization.use_photometric = get<bool>(n, "use_photometric", c.optimization.use_photometric);
    c.optimization.fix_first_pose = get<bool>(n, "fix_first_pose", c.optimization.fix_first_pose);
    c.optimization.continuous_lidar_correction = get<bool>(
        n, "continuous_lidar_correction", c.optimization.continuous_lidar_correction);
    c.optimization.min_visual_kf_observations = std::max(
        0, get<int>(n, "min_visual_kf_observations",
                    c.optimization.min_visual_kf_observations));
    c.optimization.min_lidar_kf_observations = std::max(
        0, get<int>(n, "min_lidar_kf_observations",
                    c.optimization.min_lidar_kf_observations));
    c.optimization.fix_keyframe_poses = get<bool>(n, "fix_keyframe_poses", c.optimization.fix_keyframe_poses);
    c.optimization.optimize_visual_landmarks = get<bool>(n, "optimize_visual_landmarks", c.optimization.optimize_visual_landmarks);
    c.optimization.optimize_plane_landmarks = get<bool>(n, "optimize_plane_landmarks", c.optimization.optimize_plane_landmarks);
    c.optimization.refine_camera_imu_extrinsic = get<bool>(n, "refine_camera_imu_extrinsic", false);
    c.optimization.refine_lidar_imu_extrinsic = get<bool>(n, "refine_lidar_imu_extrinsic", false);
    c.optimization.refine_image_time = get<bool>(n, "refine_image_time", false);
    c.optimization.refine_lidar_time = get<bool>(n, "refine_lidar_time", false);
  }
  if (const YAML::Node n = e["reconstruction"]) {
    c.reconstruction.max_range_m = get<double>(n, "max_range_m", c.reconstruction.max_range_m);
    c.reconstruction.min_range_m = get<double>(n, "min_range_m", c.reconstruction.min_range_m);
    c.reconstruction.color_candidate_time_window_s = get<double>(
        n, "color_candidate_time_window_s", c.reconstruction.color_candidate_time_window_s);
    c.reconstruction.color_max_depth_m = get<double>(n, "color_max_depth_m", c.reconstruction.color_max_depth_m);
    c.reconstruction.color_incidence_min_cos = get<double>(
        n, "color_incidence_min_cos", c.reconstruction.color_incidence_min_cos);
    c.reconstruction.color_selection = get<std::string>(
        n, "color_selection", c.reconstruction.color_selection);
    c.reconstruction.color_fill_candidate_time_window_s = get<double>(
        n, "color_fill_candidate_time_window_s", c.reconstruction.color_fill_candidate_time_window_s);
    c.reconstruction.color_image_pre_context_s = get<double>(
        n, "color_image_pre_context_s", c.reconstruction.color_image_pre_context_s);
    c.reconstruction.color_image_post_context_s = get<double>(
        n, "color_image_post_context_s", c.reconstruction.color_image_post_context_s);
    c.reconstruction.color_max_views = get<int>(n, "color_max_views", c.reconstruction.color_max_views);
    c.reconstruction.color_consensus_min_views = get<int>(
        n, "color_consensus_min_views", c.reconstruction.color_consensus_min_views);
    c.reconstruction.color_conflict_distance_rgb = get<double>(
        n, "color_conflict_distance_rgb", c.reconstruction.color_conflict_distance_rgb);
    c.reconstruction.color_occlusion_margin_m = get<double>(
        n, "color_occlusion_margin_m", c.reconstruction.color_occlusion_margin_m);
    c.reconstruction.color_occlusion_local_window_s = get<double>(
        n, "color_occlusion_local_window_s", c.reconstruction.color_occlusion_local_window_s);
    c.reconstruction.color_occlusion_check = get<bool>(
        n, "color_occlusion_check", c.reconstruction.color_occlusion_check);
  }
  if (const YAML::Node n = e["output"]) {
    c.reconstruction.rgb_voxel_size = get<double>(n, "rgb_voxel_size", 0.0);
    c.reconstruction.voxel_downsample = get<double>(n, "voxel_downsample", 0.0);
    c.reconstruction.spatial_dedup = get<bool>(n, "spatial_dedup", false);
    c.reconstruction.color = get<bool>(n, "color", c.reconstruction.color);
    c.reconstruction.keep_duplicate_source_points = get<bool>(n, "keep_duplicate_source_points", true);
    c.reconstruction.color_max_views = get<int>(n, "color_max_views", c.reconstruction.color_max_views);
    c.reconstruction.color_candidate_time_window_s = get<double>(
        n, "color_candidate_time_window_s", c.reconstruction.color_candidate_time_window_s);
    c.reconstruction.color_max_depth_m = get<double>(n, "color_max_depth_m", c.reconstruction.color_max_depth_m);
    c.reconstruction.color_occlusion_check = get<bool>(n, "color_occlusion_check", c.reconstruction.color_occlusion_check);
    c.reconstruction.enable_surfel = get<bool>(n, "enable_surfel", false);
    c.reconstruction.enable_mesh = get<bool>(n, "enable_mesh", false);
  }
  // These are hard output invariants, not tunable quality knobs.
  c.reconstruction.rgb_voxel_size = 0.0;
  c.reconstruction.voxel_downsample = 0.0;
  c.reconstruction.spatial_dedup = false;
  c.reconstruction.keep_duplicate_source_points = true;
  if (c.optimization.window_keyframes < 2) c.optimization.window_keyframes = 2;
  return c;
}

Calibration loadFl2Calibration(const std::string& path, const std::string& group = "first") {
  YAML::Node root = group == "first" ? loadFirstCalibrationGroup(path) : YAML::LoadFile(path);
  root = selectCalibrationGroup(root, group);
  Calibration cal;
  cal.id = path;

  // FL2's LiDAR-IMU extrinsic lives under extrin_calib in run configs.
  YAML::Node ex = root["extrin_calib"] ? root["extrin_calib"] : root;
  std::vector<double> R_il = vectorValues(ex["extrinsic_R"]);
  std::vector<double> t_il = vectorValues(ex["extrinsic_T"]);
  if (R_il.empty()) R_il = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  cal.T_il = poseFromFl2(R_il, t_il.empty() ? std::vector<double>{0, 0, 0} : t_il);

  std::vector<double> R_cl = vectorValues(ex["Rcl"]);
  std::vector<double> P_cl = vectorValues(ex["Pcl"]);
  if (R_cl.empty()) R_cl = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  if (P_cl.empty()) P_cl = {0, 0, 0};
  cal.T_cl = poseFromFl2(R_cl, P_cl);
  requireValidRotation(cal.T_il, "T_il");
  requireValidRotation(cal.T_cl, "T_cl");
  cal.updateDerived();

  cal.camera.width = get<int>(root, "cam_width", 0);
  cal.camera.height = get<int>(root, "cam_height", 0);
  cal.camera.fx = get<double>(root, "cam_fx", 0.0);
  cal.camera.fy = get<double>(root, "cam_fy", 0.0);
  cal.camera.cx = get<double>(root, "cam_cx", 0.0);
  cal.camera.cy = get<double>(root, "cam_cy", 0.0);
  cal.camera.distortion = {
      get<double>(root, "cam_d0", 0.0), get<double>(root, "cam_d1", 0.0),
      get<double>(root, "cam_d2", 0.0), get<double>(root, "cam_d3", 0.0)};
  // The Bright/Retail calibration groups omit cam_model but still supply
  // pinhole fx/fy/cx/cy in pixels. Validity is based on the values, not on an
  // optional model label.
  cal.camera.intrinsics_known = cal.camera.valid();
  return cal;
}

Calibration loadCalibration(const MappingConfig& config) {
  if (config.calibration_yaml.empty()) {
    throw std::runtime_error("calibration_yaml is required; refusing to invent extrinsics/intrinsics");
  }
  Calibration cal = loadFl2Calibration(config.calibration_yaml, config.calibration_group);
  if (!config.extrinsic_yaml.empty()) {
    const YAML::Node root = YAML::LoadFile(config.extrinsic_yaml);
    YAML::Node ex = root["extrin_calib"] ? root["extrin_calib"] : root;
    if (root["laserMapping"]) {
      const YAML::Node lm = root["laserMapping"];
      const YAML::Node p = lm["ros__parameters"] ? lm["ros__parameters"] : lm;
      if (p["extrin_calib"]) ex = p["extrin_calib"];
    }
    const auto R = vectorValues(ex["extrinsic_R"]);
    const auto t = vectorValues(ex["extrinsic_T"]);
    if (R.size() == 9 && t.size() == 3) {
      cal.T_il = poseFromFl2(R, t);
      requireValidRotation(cal.T_il, "T_il override");
      cal.updateDerived();
    } else {
      throw std::runtime_error("extrinsic_yaml set but extrinsic_R/T missing or invalid: " +
                               config.extrinsic_yaml);
    }
  }
  if (!config.intrinsics_yaml.empty()) {
    const YAML::Node root = YAML::LoadFile(config.intrinsics_yaml);
    YAML::Node cam = root["camera"] ? root["camera"] : root;
    if (cam["ros__parameters"]) cam = cam["ros__parameters"];
    if (cam["mapping_e"]) cam = cam["mapping_e"];
    cal.camera.width = get<int>(cam, "width", get<int>(cam, "cam_width", cal.camera.width));
    cal.camera.height = get<int>(cam, "height", get<int>(cam, "cam_height", cal.camera.height));
    cal.camera.fx = get<double>(cam, "fx", get<double>(cam, "cam_fx", cal.camera.fx));
    cal.camera.fy = get<double>(cam, "fy", get<double>(cam, "cam_fy", cal.camera.fy));
    cal.camera.cx = get<double>(cam, "cx", get<double>(cam, "cam_cx", cal.camera.cx));
    cal.camera.cy = get<double>(cam, "cy", get<double>(cam, "cam_cy", cal.camera.cy));
    auto D = vectorValues(cam["distortion"]);
    if (D.empty()) D = {get<double>(cam, "cam_d0", 0.0), get<double>(cam, "cam_d1", 0.0),
                        get<double>(cam, "cam_d2", 0.0), get<double>(cam, "cam_d3", 0.0)};
    if (!D.empty()) cal.camera.distortion = D;
    cal.camera.intrinsics_known = cal.camera.valid();
  }
  return cal;
}

std::size_t undistortDatasetImages(std::vector<CameraFrame>* cameras,
                                   Calibration* calibration, bool enabled) {
  if (cameras == nullptr || calibration == nullptr) return 0;
  if (!enabled || calibration->camera.distortion.size() < 4) return 0;
  if (!calibration->camera.valid()) {
    throw std::runtime_error("Image undistortion requested with invalid camera intrinsics");
  }
  cv::Mat map1 = calibration->camera.undistortMap1();
  cv::Mat map2 = calibration->camera.undistortMap2();
  if (map1.empty() || map2.empty()) {
    throw std::runtime_error("Failed to initialize camera undistortion maps");
  }
  std::size_t changed = 0;
  for (auto& frame : *cameras) {
    if (frame.image.empty()) continue;
    cv::Mat rectified;
    cv::remap(frame.image, rectified, map1, map2, cv::INTER_LINEAR);
    frame.image = std::move(rectified);
    ++changed;
  }
  calibration->camera.images_undistorted = changed > 0;
  return changed;
}

void saveConfigSnapshot(const MappingConfig& config, const std::string& path) {
  YAML::Emitter out;
  out << YAML::BeginMap << YAML::Key << "mapping_e" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "profile" << YAML::Value << config.profile;
  out << YAML::Key << "calibration_yaml" << YAML::Value << config.calibration_yaml;
  out << YAML::Key << "intrinsics_yaml" << YAML::Value << config.intrinsics_yaml;
  out << YAML::Key << "extrinsic_format" << YAML::Value << config.extrinsic_format;
  out << YAML::Key << "undistort_images" << YAML::Value << config.undistort_images;
  out << YAML::Key << "time" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "lidar_offset_s" << YAML::Value << config.time.lidar_offset_s;
  out << YAML::Key << "imu_offset_s" << YAML::Value << config.time.imu_offset_s;
  out << YAML::Key << "image_offset_s" << YAML::Value << config.time.image_offset_s;
  out << YAML::Key << "use_exposure_midpoint" << YAML::Value << config.time.use_exposure_midpoint;
  out << YAML::EndMap;
  out << YAML::Key << "optimization" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "use_imu" << YAML::Value << config.optimization.use_imu;
  out << YAML::Key << "use_lidar" << YAML::Value << config.optimization.use_lidar;
  out << YAML::Key << "use_visual" << YAML::Value << config.optimization.use_visual;
  out << YAML::Key << "use_photometric" << YAML::Value << config.optimization.use_photometric;
  out << YAML::Key << "refine_camera_imu_extrinsic" << YAML::Value << false;
  out << YAML::Key << "refine_lidar_imu_extrinsic" << YAML::Value << false;
  out << YAML::Key << "refine_image_time" << YAML::Value << false;
  out << YAML::Key << "refine_lidar_time" << YAML::Value << false;
  out << YAML::EndMap;
  out << YAML::Key << "output" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "rgb_voxel_size" << YAML::Value << 0.0;
  out << YAML::Key << "voxel_downsample" << YAML::Value << 0.0;
  out << YAML::Key << "spatial_dedup" << YAML::Value << false;
  out << YAML::EndMap << YAML::EndMap << YAML::EndMap;
  std::ofstream f(path);
  if (!f) throw std::runtime_error("Cannot write config snapshot: " + path);
  f << out.c_str() << "\n";
}

}  // namespace super_livo_mapping_e
