#include "super_livo_mapping_e/optimizer/frozen_ba_input.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <unordered_map>
#include <unordered_set>

#include <opencv2/imgcodecs.hpp>

#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {
namespace {

using json = nlohmann::json;
constexpr int kSchemaVersion = 1;

json v3(const Vector3d& v) { return json::array({v.x(), v.y(), v.z()}); }
json v2(const Vector2d& v) { return json::array({v.x(), v.y()}); }

Vector3d readV3(const json& j, const char* name) {
  const auto a = j.at(name).get<std::vector<double>>();
  if (a.size() != 3) throw std::runtime_error(std::string(name) + " must have 3 elements");
  return Vector3d(a[0], a[1], a[2]);
}

Vector2d readV2(const json& j, const char* name) {
  const auto a = j.at(name).get<std::vector<double>>();
  if (a.size() != 2) throw std::runtime_error(std::string(name) + " must have 2 elements");
  return Vector2d(a[0], a[1]);
}

json nonfiniteDouble(double x) {
  if (std::isnan(x)) return "nan";
  if (std::isinf(x)) return x > 0.0 ? "+inf" : "-inf";
  return x;
}

double readDouble(const json& j, const char* name) {
  const json& value = j.at(name);
  if (value.is_string()) {
    const auto s = value.get<std::string>();
    if (s == "nan") return std::numeric_limits<double>::quiet_NaN();
    if (s == "+inf") return std::numeric_limits<double>::infinity();
    if (s == "-inf") return -std::numeric_limits<double>::infinity();
    throw std::runtime_error(std::string(name) + " has unknown non-finite encoding");
  }
  if (!value.is_number()) throw std::runtime_error(std::string(name) + " must be numeric");
  return value.get<double>();
}

json poseJson(const Pose3d& T) {
  Eigen::Quaterniond q(T.linear());
  json rotation = json::array();
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) rotation.push_back(T.linear()(r, c));
  return json{{"translation", v3(T.translation())},
              {"rotation_row_major", std::move(rotation)},
              {"quaternion_xyzw", json::array({q.x(), q.y(), q.z(), q.w()})}};
}

Pose3d poseFromJson(const json& j) {
  const Vector3d p = readV3(j, "translation");
  if (!p.allFinite()) throw std::runtime_error("invalid finite pose translation");
  // Restore the exact matrix, including small calibration non-orthogonality.
  // Normalizing a quaternion here would silently alter the supplied extrinsic
  // and break bit-level replay of reprojection evaluation.
  Matrix3d R;
  if (j.contains("rotation_row_major")) {
    const auto rv = j.at("rotation_row_major").get<std::vector<double>>();
    if (rv.size() != 9 || !std::all_of(rv.begin(), rv.end(),
                                      [](double x) { return std::isfinite(x); }))
      throw std::runtime_error("invalid finite pose rotation_row_major");
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) R(r, c) = rv[r * 3 + c];
  } else {
    // Schema-v1 snapshots written before exact matrix persistence. Their
    // quaternions were normalized within roundoff; do not use this fallback
    // for new writes, which retain calibration matrix entries exactly.
    const auto qv = j.at("quaternion_xyzw").get<std::vector<double>>();
    if (qv.size() != 4) throw std::runtime_error("invalid quaternion size");
    Eigen::Quaterniond q(qv[3], qv[0], qv[1], qv[2]);
    if (!(q.norm() > 1e-12)) throw std::runtime_error("zero quaternion");
    q.normalize();
    R = q.toRotationMatrix();
  }
  if (!(R * R.transpose()).isApprox(Matrix3d::Identity(), 2e-5) ||
      std::abs(R.determinant() - 1.0) > 2e-5)
    throw std::runtime_error("pose rotation is not approximately SO(3)");
  return makePose(R, p);
}

json stateJson(const KeyFrameState& s) {
  return json{{"id", s.id}, {"stamp", s.stamp}, {"T_wi", poseJson(s.T_wi)},
              {"v", v3(s.v)}, {"bg", v3(s.bg)}, {"ba", v3(s.ba)},
              {"fixed", s.fixed}, {"valid", s.valid}};
}

KeyFrameState stateFromJson(const json& j) {
  KeyFrameState s;
  s.id = j.at("id").get<KfId>();
  s.stamp = j.at("stamp").get<double>();
  s.T_wi = poseFromJson(j.at("T_wi"));
  s.v = readV3(j, "v");
  s.bg = readV3(j, "bg");
  s.ba = readV3(j, "ba");
  s.fixed = j.at("fixed").get<bool>();
  s.valid = j.at("valid").get<bool>();
  if (!std::isfinite(s.stamp) || !s.v.allFinite() || !s.bg.allFinite() || !s.ba.allFinite())
    throw std::runtime_error("state has non-finite timestamp/velocity/bias");
  return s;
}

json visualObservationJson(const VisualObservation& o) {
  return json{{"kf", o.kf}, {"uv", v2(o.uv)}, {"train", o.train},
              {"weight", o.weight}, {"stamp", o.stamp}, {"has_stamp", o.has_stamp},
              {"held_out_frame", o.held_out_frame}, {"track_age", o.track_age}};
}

VisualObservation visualObservationFromJson(const json& j) {
  VisualObservation o;
  o.kf = j.at("kf").get<KfId>();
  o.uv = readV2(j, "uv");
  o.train = j.at("train").get<bool>();
  o.weight = j.at("weight").get<double>();
  o.stamp = j.at("stamp").get<double>();
  o.has_stamp = j.at("has_stamp").get<bool>();
  o.held_out_frame = j.at("held_out_frame").get<bool>();
  o.track_age = j.at("track_age").get<int>();
  if (!o.uv.allFinite() || !std::isfinite(o.weight) || !std::isfinite(o.stamp))
    throw std::runtime_error("visual observation has non-finite fields");
  return o;
}

json landmarkJson(const VisualLandmark& lm) {
  json observations = json::array();
  for (const auto& o : lm.observations) observations.push_back(visualObservationJson(o));
  return json{{"id", lm.id}, {"p_w", v3(lm.p_w)},
              {"optimize_position", lm.optimize_position},
              {"participate_in_ba", lm.participate_in_ba},
              {"depth_sigma_1px_m", nonfiniteDouble(lm.depth_sigma_1px_m)},
              {"triangulation_baseline_m", nonfiniteDouble(lm.triangulation_baseline_m)},
              {"triangulation_angle_deg", nonfiniteDouble(lm.triangulation_angle_deg)},
              {"valid", lm.valid},
              {"has_metric_depth_prior", lm.has_metric_depth_prior},
              {"metric_depth_kf", lm.metric_depth_kf},
              {"metric_depth_m", lm.metric_depth_m},
              {"metric_depth_sigma_m", lm.metric_depth_sigma_m},
              {"observations", std::move(observations)}};
}

VisualLandmark landmarkFromJson(const json& j) {
  VisualLandmark lm;
  lm.id = j.at("id").get<LandmarkId>();
  lm.p_w = readV3(j, "p_w");
  lm.optimize_position = j.at("optimize_position").get<bool>();
  lm.participate_in_ba = j.at("participate_in_ba").get<bool>();
  lm.depth_sigma_1px_m = readDouble(j, "depth_sigma_1px_m");
  lm.triangulation_baseline_m = readDouble(j, "triangulation_baseline_m");
  lm.triangulation_angle_deg = readDouble(j, "triangulation_angle_deg");
  lm.valid = j.at("valid").get<bool>();
  lm.has_metric_depth_prior = j.value("has_metric_depth_prior", false);
  lm.metric_depth_kf = j.value("metric_depth_kf", kInvalidId);
  lm.metric_depth_m = j.value("metric_depth_m", 0.0);
  lm.metric_depth_sigma_m = j.value("metric_depth_sigma_m", 1.0);
  for (const auto& o : j.at("observations")) lm.observations.push_back(visualObservationFromJson(o));
  if (!lm.p_w.allFinite()) throw std::runtime_error("landmark p_w is non-finite");
  if (lm.has_metric_depth_prior &&
      (!(lm.metric_depth_m > 0.0) || !(lm.metric_depth_sigma_m > 0.0) ||
       !std::isfinite(lm.metric_depth_m) || !std::isfinite(lm.metric_depth_sigma_m)))
    throw std::runtime_error("invalid landmark metric-depth prior");
  return lm;
}

json lidarJson(const LidarObservation& o) {
  return json{{"kf", o.kf}, {"scan_id", o.scan_id}, {"point_index", o.point_index},
              {"point_stamp", o.point_stamp}, {"p_l", v3(o.p_l)},
              {"p_i_reference", v3(o.p_i_reference)},
              {"has_reference_motion", o.has_reference_motion},
              {"plane_id", o.plane_id}, {"plane_normal", v3(o.plane_normal)},
              {"plane_point", v3(o.plane_point)}, {"sigma", o.sigma},
              {"weight", o.weight}, {"train", o.train}};
}

LidarObservation lidarFromJson(const json& j) {
  LidarObservation o;
  o.kf = j.at("kf").get<KfId>();
  o.scan_id = j.at("scan_id").get<std::uint64_t>();
  o.point_index = j.at("point_index").get<std::uint32_t>();
  o.point_stamp = j.at("point_stamp").get<double>();
  o.p_l = readV3(j, "p_l");
  o.p_i_reference = readV3(j, "p_i_reference");
  o.has_reference_motion = j.at("has_reference_motion").get<bool>();
  o.plane_id = j.at("plane_id").get<LandmarkId>();
  o.plane_normal = readV3(j, "plane_normal");
  o.plane_point = readV3(j, "plane_point");
  o.sigma = j.at("sigma").get<double>();
  o.weight = j.at("weight").get<double>();
  o.train = j.at("train").get<bool>();
  if (!o.p_l.allFinite() || !o.p_i_reference.allFinite() ||
      !o.plane_normal.allFinite() || !o.plane_point.allFinite() ||
      !std::isfinite(o.point_stamp) || !std::isfinite(o.sigma) ||
      !std::isfinite(o.weight) || !(o.sigma > 0.0))
    throw std::runtime_error("invalid lidar observation");
  return o;
}

json imuJson(const ImuSample& s) {
  return json{{"stamp", s.stamp}, {"raw_stamp", s.raw_stamp},
              {"gyro", v3(s.gyro)}, {"acc", v3(s.acc)}, {"bag_index", s.bag_index}};
}

ImuSample imuFromJson(const json& j) {
  ImuSample s;
  s.stamp = j.at("stamp").get<double>();
  s.raw_stamp = j.at("raw_stamp").get<double>();
  s.gyro = readV3(j, "gyro");
  s.acc = readV3(j, "acc");
  s.bag_index = j.at("bag_index").get<std::uint64_t>();
  if (!std::isfinite(s.stamp) || !std::isfinite(s.raw_stamp) ||
      !s.gyro.allFinite() || !s.acc.allFinite())
    throw std::runtime_error("invalid IMU sample");
  return s;
}

std::string base64Encode(const std::vector<std::uint8_t>& data) {
  static constexpr char kTable[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((data.size() + 2) / 3 * 4);
  for (std::size_t i = 0; i < data.size(); i += 3) {
    const std::uint32_t a = data[i];
    const std::uint32_t b = i + 1 < data.size() ? data[i + 1] : 0;
    const std::uint32_t c = i + 2 < data.size() ? data[i + 2] : 0;
    const std::uint32_t x = (a << 16) | (b << 8) | c;
    out.push_back(kTable[(x >> 18) & 63]);
    out.push_back(kTable[(x >> 12) & 63]);
    out.push_back(i + 1 < data.size() ? kTable[(x >> 6) & 63] : '=');
    out.push_back(i + 2 < data.size() ? kTable[x & 63] : '=');
  }
  return out;
}

int base64Value(unsigned char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

std::vector<std::uint8_t> base64Decode(const std::string& text) {
  if (text.size() % 4 != 0) throw std::runtime_error("invalid base64 length");
  std::vector<std::uint8_t> out;
  out.reserve(text.size() / 4 * 3);
  for (std::size_t i = 0; i < text.size(); i += 4) {
    const bool pad2 = text[i + 2] == '=';
    const bool pad1 = text[i + 3] == '=';
    const int a = base64Value(text[i]);
    const int b = base64Value(text[i + 1]);
    const int c = pad2 ? 0 : base64Value(text[i + 2]);
    const int d = pad1 ? 0 : base64Value(text[i + 3]);
    if (a < 0 || b < 0 || c < 0 || d < 0 || (pad1 && !pad2 && text[i + 2] == '=') ||
        (pad2 && !pad1))
      throw std::runtime_error("invalid base64 character/padding");
    const std::uint32_t x = (a << 18) | (b << 12) | (c << 6) | d;
    out.push_back(static_cast<std::uint8_t>((x >> 16) & 255));
    if (!pad2) out.push_back(static_cast<std::uint8_t>((x >> 8) & 255));
    if (!pad1) out.push_back(static_cast<std::uint8_t>(x & 255));
  }
  return out;
}

json calibrationJson(const Calibration& c) {
  return json{{"id", c.id}, {"T_il", poseJson(c.T_il)}, {"T_cl", poseJson(c.T_cl)},
              {"T_ic", poseJson(c.T_ic)},
              {"camera", {{"width", c.camera.width}, {"height", c.camera.height},
                          {"fx", c.camera.fx}, {"fy", c.camera.fy},
                          {"cx", c.camera.cx}, {"cy", c.camera.cy},
                          {"distortion", c.camera.distortion},
                          {"images_undistorted", c.camera.images_undistorted},
                          {"intrinsics_known", c.camera.intrinsics_known}}}};
}

Calibration calibrationFromJson(const json& j) {
  Calibration c;
  c.id = j.at("id").get<std::string>();
  c.T_il = poseFromJson(j.at("T_il"));
  c.T_cl = poseFromJson(j.at("T_cl"));
  c.T_ic = poseFromJson(j.at("T_ic"));
  const auto& cam = j.at("camera");
  c.camera.width = cam.at("width").get<int>();
  c.camera.height = cam.at("height").get<int>();
  c.camera.fx = cam.at("fx").get<double>();
  c.camera.fy = cam.at("fy").get<double>();
  c.camera.cx = cam.at("cx").get<double>();
  c.camera.cy = cam.at("cy").get<double>();
  c.camera.distortion = cam.at("distortion").get<std::vector<double>>();
  c.camera.images_undistorted = cam.at("images_undistorted").get<bool>();
  c.camera.intrinsics_known = cam.at("intrinsics_known").get<bool>();
  const Pose3d derived = c.T_il * c.T_cl.inverse();
  const double rotation_difference =
      Eigen::AngleAxisd(derived.linear().transpose() * c.T_ic.linear()).angle();
  const double translation_difference =
      (derived.translation() - c.T_ic.translation()).norm();
  if (!std::isfinite(rotation_difference) || rotation_difference > 1e-5 ||
      translation_difference > 1e-5)
    throw std::runtime_error("snapshot T_ic is inconsistent with T_il/T_cl");
  return c;
}

json configJson(const MappingConfig& c) {
  const auto& t = c.time;
  const auto& o = c.optimization;
  const auto& r = c.reconstruction;
  return json{
      {"profile", c.profile}, {"calibration_yaml", c.calibration_yaml},
      {"intrinsics_yaml", c.intrinsics_yaml}, {"extrinsic_yaml", c.extrinsic_yaml},
      {"calibration_group", c.calibration_group}, {"extrinsic_format", c.extrinsic_format},
      {"undistort_images", c.undistort_images},
      {"topics", {{"lidar", c.topics.lidar}, {"imu", c.topics.imu},
                  {"camera", c.topics.camera}, {"lidar_type", c.topics.lidar_type}}},
      {"time", {{"lidar_offset_s", t.lidar_offset_s}, {"imu_offset_s", t.imu_offset_s},
                {"image_offset_s", t.image_offset_s}, {"imu_acc_scale", t.imu_acc_scale},
                {"use_exposure_midpoint", t.use_exposure_midpoint},
                {"default_exposure_s", t.default_exposure_s},
                {"exposure_known", t.exposure_known},
                {"lidar_header_is_first_point", t.lidar_header_is_first_point},
                {"point_time_is_absolute", t.point_time_is_absolute},
                {"max_imu_gap_s", t.max_imu_gap_s}}},
      {"optimization", {
          {"max_iterations", o.max_iterations}, {"num_threads", o.num_threads},
          {"huber_lidar_sigma", o.huber_lidar_sigma},
          {"huber_reprojection_px", o.huber_reprojection_px},
          {"huber_photometric", o.huber_photometric}, {"lidar_sigma_m", o.lidar_sigma_m},
          {"lidar_sigma_scale", o.lidar_sigma_scale},
          {"reprojection_sigma_px", o.reprojection_sigma_px},
          {"use_metric_depth_prior", o.use_metric_depth_prior},
          {"max_landmark_depth_sigma_m", o.max_landmark_depth_sigma_m},
          {"imu_gyro_noise", o.imu_gyro_noise}, {"imu_acc_noise", o.imu_acc_noise},
          {"imu_gyro_bias_noise", o.imu_gyro_bias_noise},
          {"imu_acc_bias_noise", o.imu_acc_bias_noise},
          {"max_keyframe_interval_s", o.max_keyframe_interval_s},
          {"keyframe_distance_m", o.keyframe_distance_m},
          {"keyframe_rotation_deg", o.keyframe_rotation_deg},
          {"window_keyframes", o.window_keyframes}, {"plane_min_points", o.plane_min_points},
          {"plane_neighbors", o.plane_neighbors},
          {"plane_neighborhood_voxels", o.plane_neighborhood_voxels},
          {"plane_neighbors_effective", o.plane_neighborhood_voxels},
          {"plane_neighbors_implemented", o.plane_neighborhood_voxels > 0},
          {"plane_min_range_m", o.plane_min_range_m},
          {"plane_exclude_same_kf_references", o.plane_exclude_same_kf_references},
          {"lidar_translation_only", o.lidar_translation_only},
          {"lidar_point_stride", o.lidar_point_stride},
          {"plane_max_normal_sigma", o.plane_max_normal_sigma},
          {"plane_max_distance_m", o.plane_max_distance_m},
          {"use_imu", o.use_imu}, {"use_lidar", o.use_lidar},
          {"use_visual", o.use_visual}, {"use_photometric", o.use_photometric},
          {"fix_first_pose", o.fix_first_pose},
          {"continuous_lidar_correction", o.continuous_lidar_correction},
          {"min_visual_kf_observations", o.min_visual_kf_observations},
          {"min_lidar_kf_observations", o.min_lidar_kf_observations},
          {"lidar_train_scan_parity", o.lidar_train_scan_parity},
          {"lidar_reference_scan_parity", o.lidar_reference_scan_parity},
          {"lidar_train_only_keyframe_span", o.lidar_train_only_keyframe_span},
          {"initial_pose_prior_sigma_m", o.initial_pose_prior_sigma_m},
          {"fix_keyframe_poses", o.fix_keyframe_poses},
          {"optimize_visual_landmarks", o.optimize_visual_landmarks},
          {"optimize_plane_landmarks", o.optimize_plane_landmarks},
          {"refine_camera_imu_extrinsic", o.refine_camera_imu_extrinsic},
          {"refine_lidar_imu_extrinsic", o.refine_lidar_imu_extrinsic},
          {"refine_image_time", o.refine_image_time},
          {"refine_lidar_time", o.refine_lidar_time}}},
      {"reconstruction", {
          {"max_range_m", r.max_range_m}, {"min_range_m", r.min_range_m},
          {"color", r.color}, {"keep_duplicate_source_points", r.keep_duplicate_source_points},
          {"rgb_voxel_size", 0.0}, {"voxel_downsample", 0.0}, {"spatial_dedup", false},
          {"color_selection", r.color_selection}, {"color_max_views", r.color_max_views},
          {"color_consensus_min_views", r.color_consensus_min_views},
          {"color_conflict_distance_rgb", r.color_conflict_distance_rgb},
          {"color_candidate_time_window_s", r.color_candidate_time_window_s},
          {"color_fill_candidate_time_window_s", r.color_fill_candidate_time_window_s},
          {"color_image_pre_context_s", r.color_image_pre_context_s},
          {"color_image_post_context_s", r.color_image_post_context_s},
          {"color_max_depth_m", r.color_max_depth_m},
          {"color_incidence_min_cos", r.color_incidence_min_cos},
          {"color_depth_edge_px", r.color_depth_edge_px},
          {"color_occlusion_margin_m", r.color_occlusion_margin_m},
          {"color_occlusion_local_window_s", r.color_occlusion_local_window_s},
          {"color_occlusion_check", r.color_occlusion_check},
          {"enable_surfel", r.enable_surfel}, {"enable_mesh", r.enable_mesh}}}};
}

template <typename T>
void getInto(const json& j, const char* key, T* value) {
  *value = j.at(key).get<T>();
}

MappingConfig configFromJson(const json& j) {
  MappingConfig c;
  getInto(j, "profile", &c.profile);
  getInto(j, "calibration_yaml", &c.calibration_yaml);
  getInto(j, "intrinsics_yaml", &c.intrinsics_yaml);
  getInto(j, "extrinsic_yaml", &c.extrinsic_yaml);
  getInto(j, "calibration_group", &c.calibration_group);
  getInto(j, "extrinsic_format", &c.extrinsic_format);
  getInto(j, "undistort_images", &c.undistort_images);
  const auto& topic = j.at("topics");
  c.topics.lidar = topic.at("lidar").get<std::string>();
  c.topics.imu = topic.at("imu").get<std::string>();
  c.topics.camera = topic.at("camera").get<std::string>();
  c.topics.lidar_type = topic.at("lidar_type").get<std::string>();
  const auto& t = j.at("time");
  c.time.lidar_offset_s = t.at("lidar_offset_s").get<double>();
  c.time.imu_offset_s = t.at("imu_offset_s").get<double>();
  c.time.image_offset_s = t.at("image_offset_s").get<double>();
  c.time.imu_acc_scale = t.at("imu_acc_scale").get<double>();
  c.time.use_exposure_midpoint = t.at("use_exposure_midpoint").get<bool>();
  c.time.default_exposure_s = t.at("default_exposure_s").get<double>();
  c.time.exposure_known = t.at("exposure_known").get<bool>();
  c.time.lidar_header_is_first_point = t.at("lidar_header_is_first_point").get<bool>();
  c.time.point_time_is_absolute = t.at("point_time_is_absolute").get<bool>();
  c.time.max_imu_gap_s = t.at("max_imu_gap_s").get<double>();
  const auto& o = j.at("optimization");
  c.optimization.max_iterations = o.at("max_iterations").get<int>();
  c.optimization.num_threads = o.at("num_threads").get<int>();
  c.optimization.huber_lidar_sigma = o.at("huber_lidar_sigma").get<double>();
  c.optimization.huber_reprojection_px = o.at("huber_reprojection_px").get<double>();
  c.optimization.huber_photometric = o.at("huber_photometric").get<double>();
  c.optimization.lidar_sigma_m = o.at("lidar_sigma_m").get<double>();
  c.optimization.lidar_sigma_scale = o.at("lidar_sigma_scale").get<double>();
  c.optimization.reprojection_sigma_px = o.at("reprojection_sigma_px").get<double>();
  c.optimization.use_metric_depth_prior = o.value("use_metric_depth_prior", false);
  c.optimization.max_landmark_depth_sigma_m = o.at("max_landmark_depth_sigma_m").get<double>();
  c.optimization.imu_gyro_noise = o.at("imu_gyro_noise").get<double>();
  c.optimization.imu_acc_noise = o.at("imu_acc_noise").get<double>();
  c.optimization.imu_gyro_bias_noise = o.at("imu_gyro_bias_noise").get<double>();
  c.optimization.imu_acc_bias_noise = o.at("imu_acc_bias_noise").get<double>();
  c.optimization.max_keyframe_interval_s = o.at("max_keyframe_interval_s").get<double>();
  c.optimization.keyframe_distance_m = o.at("keyframe_distance_m").get<double>();
  c.optimization.keyframe_rotation_deg = o.at("keyframe_rotation_deg").get<double>();
  c.optimization.window_keyframes = o.at("window_keyframes").get<int>();
  c.optimization.plane_min_points = o.at("plane_min_points").get<int>();
  c.optimization.plane_neighbors = o.at("plane_neighbors").get<int>();
  c.optimization.plane_neighborhood_voxels =
      std::max(0, o.value("plane_neighborhood_voxels", 0));
  c.optimization.plane_min_range_m =
      std::max(0.0, o.value("plane_min_range_m", 0.5));
  c.optimization.plane_exclude_same_kf_references =
      o.value("plane_exclude_same_kf_references", false);
  c.optimization.lidar_translation_only = o.value("lidar_translation_only", false);
  c.optimization.lidar_point_stride = o.value("lidar_point_stride", 2);
  c.optimization.plane_max_normal_sigma = o.at("plane_max_normal_sigma").get<double>();
  c.optimization.plane_max_distance_m = o.at("plane_max_distance_m").get<double>();
  c.optimization.use_imu = o.at("use_imu").get<bool>();
  c.optimization.use_lidar = o.at("use_lidar").get<bool>();
  c.optimization.use_visual = o.at("use_visual").get<bool>();
  c.optimization.use_photometric = o.at("use_photometric").get<bool>();
  c.optimization.fix_first_pose = o.at("fix_first_pose").get<bool>();
  c.optimization.continuous_lidar_correction =
      o.value("continuous_lidar_correction", false);
  c.optimization.min_visual_kf_observations =
      std::max(0, o.value("min_visual_kf_observations", 0));
  c.optimization.min_lidar_kf_observations =
      std::max(0, o.value("min_lidar_kf_observations", 0));
  c.optimization.lidar_train_scan_parity =
      o.value("lidar_train_scan_parity", -1);
  c.optimization.lidar_reference_scan_parity =
      o.value("lidar_reference_scan_parity", -1);
  c.optimization.lidar_train_only_keyframe_span =
      o.value("lidar_train_only_keyframe_span", false);
  c.optimization.initial_pose_prior_sigma_m =
      std::max(0.0, o.value("initial_pose_prior_sigma_m", 0.0));
  c.optimization.fix_keyframe_poses = o.at("fix_keyframe_poses").get<bool>();
  c.optimization.optimize_visual_landmarks = o.at("optimize_visual_landmarks").get<bool>();
  c.optimization.optimize_plane_landmarks = o.at("optimize_plane_landmarks").get<bool>();
  c.optimization.refine_camera_imu_extrinsic = o.at("refine_camera_imu_extrinsic").get<bool>();
  c.optimization.refine_lidar_imu_extrinsic = o.at("refine_lidar_imu_extrinsic").get<bool>();
  c.optimization.refine_image_time = o.at("refine_image_time").get<bool>();
  c.optimization.refine_lidar_time = o.at("refine_lidar_time").get<bool>();
  const auto& r = j.at("reconstruction");
  c.reconstruction.max_range_m = r.at("max_range_m").get<double>();
  c.reconstruction.min_range_m = r.at("min_range_m").get<double>();
  c.reconstruction.color = r.at("color").get<bool>();
  c.reconstruction.keep_duplicate_source_points = r.at("keep_duplicate_source_points").get<bool>();
  c.reconstruction.rgb_voxel_size = 0.0;
  c.reconstruction.voxel_downsample = 0.0;
  c.reconstruction.spatial_dedup = false;
  c.reconstruction.color_selection = r.at("color_selection").get<std::string>();
  c.reconstruction.color_max_views = r.at("color_max_views").get<int>();
  c.reconstruction.color_consensus_min_views = r.at("color_consensus_min_views").get<int>();
  c.reconstruction.color_conflict_distance_rgb = r.at("color_conflict_distance_rgb").get<double>();
  c.reconstruction.color_candidate_time_window_s = r.at("color_candidate_time_window_s").get<double>();
  c.reconstruction.color_fill_candidate_time_window_s = r.at("color_fill_candidate_time_window_s").get<double>();
  c.reconstruction.color_image_pre_context_s = r.at("color_image_pre_context_s").get<double>();
  c.reconstruction.color_image_post_context_s = r.at("color_image_post_context_s").get<double>();
  c.reconstruction.color_max_depth_m = r.at("color_max_depth_m").get<double>();
  c.reconstruction.color_incidence_min_cos = r.at("color_incidence_min_cos").get<double>();
  c.reconstruction.color_depth_edge_px = r.at("color_depth_edge_px").get<double>();
  c.reconstruction.color_occlusion_margin_m = r.at("color_occlusion_margin_m").get<double>();
  c.reconstruction.color_occlusion_local_window_s = r.at("color_occlusion_local_window_s").get<double>();
  c.reconstruction.color_occlusion_check = r.at("color_occlusion_check").get<bool>();
  c.reconstruction.enable_surfel = r.at("enable_surfel").get<bool>();
  c.reconstruction.enable_mesh = r.at("enable_mesh").get<bool>();
  return c;
}

void validateSnapshot(const FrozenBaSnapshot& s) {
  if (s.input.states.empty()) throw std::runtime_error("snapshot has no states");
  std::unordered_set<KfId> states;
  for (const auto& state : s.input.states) {
    if (!states.insert(state.id).second) throw std::runtime_error("duplicate state ID");
  }
  std::unordered_set<LandmarkId> landmarks;
  for (const auto& lm : s.input.landmarks) {
    if (!landmarks.insert(lm.id).second) throw std::runtime_error("duplicate landmark ID");
    for (const auto& obs : lm.observations) {
      if (obs.train && !obs.held_out_frame && !states.count(obs.kf))
        throw std::runtime_error("training observation references missing state");
      if (obs.held_out_frame && obs.kf >= 0)
        throw std::runtime_error("holdout observation must use a synthetic negative kf");
    }
  }
  for (const auto& obs : s.input.lidar_observations) {
    if (obs.train && !states.count(obs.kf))
      throw std::runtime_error("lidar observation references missing state");
  }
  for (const auto& obs : s.input.photometric_observations) {
    if (!states.count(obs.reference_kf) || !states.count(obs.target_kf) ||
        !landmarks.count(obs.landmark_id))
      throw std::runtime_error("photometric observation references missing state/landmark");
    if (obs.reference_gray.size() != 64) throw std::runtime_error("photometric patch must have 64 pixels");
  }
  if (s.dense_initial.empty()) throw std::runtime_error("dense initial trajectory is empty");
  for (std::size_t i = 1; i < s.dense_initial.size(); ++i) {
    if (!(s.dense_initial[i].stamp > s.dense_initial[i - 1].stamp))
      throw std::runtime_error("dense initial trajectory timestamps must be strictly increasing");
  }
}

}  // namespace

bool saveFrozenBaSnapshot(const std::string& path, const FrozenBaSnapshot& snapshot,
                          std::string* error) {
  try {
    validateSnapshot(snapshot);
    const BaInput& in = snapshot.input;
    json j;
    j["schema"] = "super_livo_mapping_e/frozen_ba_input";
    j["schema_version"] = kSchemaVersion;
    j["metadata"] = snapshot.metadata;
    j["calibration"] = calibrationJson(snapshot.calibration);
    j["config"] = configJson(snapshot.config);
    j["weak_pose_prior"] = {{"enabled", in.add_weak_pose_prior},
                            {"translation_sigma", in.pose_prior_translation_sigma},
                            {"rotation_sigma", in.pose_prior_rotation_sigma}};
    j["states"] = json::array();
    for (const auto& s : in.states) j["states"].push_back(stateJson(s));
    j["landmarks"] = json::array();
    for (const auto& lm : in.landmarks) j["landmarks"].push_back(landmarkJson(lm));
    j["lidar_observations"] = json::array();
    for (const auto& o : in.lidar_observations) j["lidar_observations"].push_back(lidarJson(o));
    j["imu_samples"] = json::array();
    for (const auto& s : in.imu_samples) j["imu_samples"].push_back(imuJson(s));
    j["dense_initial"] = json::array();
    for (const auto& s : snapshot.dense_initial) j["dense_initial"].push_back(stateJson(s));

    // Each target image is stored once per keyframe, not once per patch.
    std::map<KfId, cv::Mat> images;
    for (const auto& o : in.photometric_observations) {
      if (!o.target_image.empty()) images.emplace(o.target_kf, o.target_image);
    }
    j["photometric_images_png_base64"] = json::object();
    for (const auto& [kf, image] : images) {
      std::vector<std::uint8_t> encoded;
      if (!cv::imencode(".png", image, encoded))
        throw std::runtime_error("failed to PNG-encode photometric target image");
      j["photometric_images_png_base64"][std::to_string(kf)] = base64Encode(encoded);
    }
    j["photometric_observations"] = json::array();
    for (const auto& o : in.photometric_observations) {
      j["photometric_observations"].push_back({
          {"reference_kf", o.reference_kf}, {"target_kf", o.target_kf},
          {"landmark_id", o.landmark_id}, {"reference_center", v2(o.reference_center)},
          {"reference_gray", o.reference_gray}, {"train", o.train}});
    }
    j["counts"] = {{"states", in.states.size()}, {"landmarks", in.landmarks.size()},
                   {"lidar_observations", in.lidar_observations.size()},
                   {"imu_samples", in.imu_samples.size()},
                   {"photometric_observations", in.photometric_observations.size()},
                   {"dense_initial", snapshot.dense_initial.size()}};
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) throw std::runtime_error("cannot open snapshot for writing: " + path);
    out << j.dump(2) << '\n';
    out.close();
    if (!out) throw std::runtime_error("failed while writing snapshot: " + path);
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

bool loadFrozenBaSnapshot(const std::string& path, FrozenBaSnapshot* snapshot,
                          std::string* error) {
  if (snapshot == nullptr) {
    if (error) *error = "snapshot output is null";
    return false;
  }
  try {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open snapshot: " + path);
    json j = json::parse(input);
    if (j.at("schema").get<std::string>() != "super_livo_mapping_e/frozen_ba_input")
      throw std::runtime_error("unexpected snapshot schema");
    if (j.at("schema_version").get<int>() != kSchemaVersion)
      throw std::runtime_error("unsupported snapshot schema_version");
    FrozenBaSnapshot loaded;
    loaded.metadata = j.at("metadata");
    loaded.calibration = calibrationFromJson(j.at("calibration"));
    loaded.config = configFromJson(j.at("config"));
    const auto& prior = j.at("weak_pose_prior");
    loaded.input.add_weak_pose_prior = prior.at("enabled").get<bool>();
    loaded.input.pose_prior_translation_sigma = prior.at("translation_sigma").get<double>();
    loaded.input.pose_prior_rotation_sigma = prior.at("rotation_sigma").get<double>();
    for (const auto& s : j.at("states")) loaded.input.states.push_back(stateFromJson(s));
    for (const auto& lm : j.at("landmarks")) loaded.input.landmarks.push_back(landmarkFromJson(lm));
    for (const auto& o : j.at("lidar_observations")) loaded.input.lidar_observations.push_back(lidarFromJson(o));
    for (const auto& s : j.at("imu_samples")) loaded.input.imu_samples.push_back(imuFromJson(s));
    for (const auto& s : j.at("dense_initial")) loaded.dense_initial.push_back(stateFromJson(s));

    std::unordered_map<KfId, cv::Mat> images;
    for (auto it = j.at("photometric_images_png_base64").begin();
         it != j.at("photometric_images_png_base64").end(); ++it) {
      const KfId kf = std::stoll(it.key());
      const auto bytes = base64Decode(it.value().get<std::string>());
      cv::Mat raw(1, static_cast<int>(bytes.size()), CV_8UC1,
                  const_cast<std::uint8_t*>(bytes.data()));
      cv::Mat image = cv::imdecode(raw, cv::IMREAD_UNCHANGED);
      if (image.empty()) throw std::runtime_error("failed to decode photometric image for kf " + it.key());
      images[kf] = image;
    }
    for (const auto& po : j.at("photometric_observations")) {
      PhotometricObservation o;
      o.reference_kf = po.at("reference_kf").get<KfId>();
      o.target_kf = po.at("target_kf").get<KfId>();
      o.landmark_id = po.at("landmark_id").get<LandmarkId>();
      o.reference_center = readV2(po, "reference_center");
      const auto gray = po.at("reference_gray").get<std::array<double, 64>>();
      o.reference_gray = gray;
      o.train = po.at("train").get<bool>();
      const auto image = images.find(o.target_kf);
      if (image != images.end()) o.target_image = image->second;
      loaded.input.photometric_observations.push_back(std::move(o));
    }
    validateSnapshot(loaded);
    *snapshot = std::move(loaded);
    return true;
  } catch (const std::exception& e) {
    if (error) *error = std::string("invalid frozen snapshot: ") + e.what();
    return false;
  }
}

}  // namespace super_livo_mapping_e
