#include "super_livo_b_lite/color_sampling.hpp"
#include "super_livo_b_lite/colored_map_store.hpp"
#include "super_livo_b_lite/image_frontend.hpp"
#include "super_livo_b_lite/patch_map_builder.hpp"
#include "super_livo_b_lite/visual_diagnostics.hpp"

#include "lio/super_lio.h"
#include "ros/ROSWrapper.h"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <optional>
#include <map>
#include <sstream>
#include <string>
#include <thread>

namespace {

using superlivo_b_lite::BodyCameraExtrinsic;
using superlivo_b_lite::BodyPose;
using superlivo_b_lite::CameraIntrinsics;
using superlivo_b_lite::ColoredMapStore;
using superlivo_b_lite::ImageFrame;
using superlivo_b_lite::PhotometricObservation;
using superlivo_b_lite::PatchMapBuildOptions;
using superlivo_b_lite::ObservationSet;
using superlivo_b_lite::RelativeMotion;
using superlivo_b_lite::ReprojectionObservation;

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

struct LidarOffsetRepair {
  bool repaired{false};
  std::uint64_t jump_ns{0};
  std::size_t shifted_points{0};
};

LidarOffsetRepair repairLidarOffsetJump(
    livox_ros_driver2::msg::CustomMsg& msg) {
  LidarOffsetRepair report;
  for (std::size_t i = 1; i < msg.points.size(); ++i) {
    const auto previous = static_cast<std::uint64_t>(msg.points[i - 1].offset_time);
    const auto current = static_cast<std::uint64_t>(msg.points[i].offset_time);
    if (current <= previous || current - previous < 500000000ULL) continue;
    const std::uint64_t jump = current - previous;
    const auto last = static_cast<std::uint64_t>(msg.points.back().offset_time);
    if (last < jump || last - jump > 250000000ULL) continue;
    for (std::size_t j = i; j < msg.points.size(); ++j) {
      auto& offset = msg.points[j].offset_time;
      offset = static_cast<std::uint32_t>(
          static_cast<std::uint64_t>(offset) - jump);
    }
    report.repaired = true;
    report.jump_ns = jump;
    report.shifted_points = msg.points.size() - i;
    return report;
  }
  return report;
}

Eigen::Matrix3d rotationFromRcl(const std::vector<double>& values) {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  if (values.size() == 9) {
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) R(r, c) = values[3 * r + c];
  }
  return R;
}

struct RunOutput {
  std::filesystem::path dir;
  std::ofstream tum;
  std::ofstream frames;
  std::ofstream information;
  std::ofstream information_modalities;
  std::ofstream holdout_frames;
  std::ofstream photometric_sample_stream;
  std::ofstream body_index;
  std::filesystem::path body_dir;
  bool record_body_xyz{false};
  std::uint64_t body_scans{0};
  std::uint64_t body_points{0};
  bool body_record_ok{true};
  bool information_enabled{false};
  std::mutex mutex;
  std::uint64_t pose_rows{0};
  std::uint64_t dense_scans{0};
  std::uint64_t dense_points{0};
  std::uint64_t colored_points{0};
  std::uint64_t scans_with_color{0};
  std::uint64_t color_projection_valid{0};
  std::uint64_t color_occlusion_rejected{0};
  std::uint64_t color_depth_edge_rejected{0};
  std::uint64_t photometric_candidates{0};
  std::uint64_t photometric_accepted{0};
  std::uint64_t photometric_rejected{0};
  std::uint64_t photometric_budget_skipped{0};
  std::uint64_t photometric_samples{0};
  std::uint64_t map_build_candidates{0};
  std::uint64_t map_build_added{0};
  std::uint64_t visual_map_size{0};
  bool holdout_enabled{false};
  std::uint64_t holdout_modulus{0};
  std::uint64_t holdout_remainder{0};
  bool color_bilinear_{true};
  bool color_occlusion_{true};
  double color_depth_tolerance_{0.10};
  double color_depth_edge_threshold_m_{0.50};
  pcl::PointCloud<pcl::PointXYZRGBA> world_cloud;

  struct ColorContext {
    std::uint64_t image_id{0};
    cv::Mat rgb;
    BodyPose source;
    BodyCameraExtrinsic extrinsic;
    CameraIntrinsics intrinsics;
  };
  std::map<double, ColorContext> color_contexts;

  bool open(const std::string& output_dir, bool enable_information,
            bool enable_body_xyz, std::string& error) {
    dir = output_dir;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
      error = ec.message();
      return false;
    }
    tum.open(dir / "lio.tum", std::ios::out | std::ios::trunc);
    frames.open(dir / "runtime_frames.csv", std::ios::out | std::ios::trunc);
    if (!tum.is_open() || !frames.is_open()) {
      error = "cannot open TUM/runtime CSV";
      return false;
    }
    holdout_frames.open(dir / "photometric_holdout_frames.csv",
                        std::ios::out | std::ios::trunc);
    if (!holdout_frames.is_open()) {
      error = "cannot open photometric holdout frame CSV";
      return false;
    }
    record_body_xyz = enable_body_xyz;
    if (record_body_xyz) {
      body_dir = dir / "body_xyz";
      std::filesystem::create_directories(body_dir, ec);
      if (ec) {
        error = "create body_xyz: " + ec.message();
        return false;
      }
      body_index.open(dir / "body_scans.csv", std::ios::out | std::ios::trunc);
      if (!body_index.is_open()) {
        error = "cannot open body_scans.csv";
        return false;
      }
      body_index << std::setprecision(17)
                 << "scan,stamp,n_points,file,old_host_R_colmajor,"
                    "old_host_p,coordinate_semantics\n";
    }
    photometric_sample_stream.open(dir / "photometric_sample_audit.csv",
                                   std::ios::out | std::ios::trunc);
    if (!photometric_sample_stream.is_open()) {
      error = "cannot open photometric sample audit CSV";
      return false;
    }
    photometric_sample_stream << std::setprecision(17)
        << "frame,image_id,scope,patch_index,sample_index,observation_index,"
           "anchor_id,source_frame,map_epoch,p_w_x,p_w_y,p_w_z,offset_u,"
           "offset_v,reference,stage,center_valid,valid,rejection_reason,"
           "u,v,depth,current,residual,after_state,run_applied,run_accepted,"
           "run_rolled_back\n";
    holdout_frames << std::setprecision(17)
                   << "frame,image_id,applied,accepted,rolled_back,reason,"
                      "map_items,train_candidates,train_accepted,"
                      "train_rejected,train_budget_skipped,"
                      "holdout_candidates,before_valid,after_valid,paired,"
                      "improved,worsened,unchanged,before_invalid,after_invalid,"
                      "source_frames,paired_source_frames,before_sse,after_sse,"
                      "before_weighted_cost,after_weighted_cost,"
                      "before_valid_sse,after_valid_sse,exposure_gain,"
                      "exposure_bias,initial_total_cost,final_total_cost,"
                      "candidate_total_cost,final_cost_at_restored_state\n";
    information_enabled = enable_information;
    if (information_enabled) {
      information.open(dir / "information_frames.csv",
                       std::ios::out | std::ios::trunc);
      if (!information.is_open()) {
        error = "cannot open information_frames.csv";
        return false;
      }
      information << std::setprecision(17)
                  << "frame,stamp,image_id,valid,lidar_points,lidar_flags,"
                     "host_R_colmajor,host_p,P18_colmajor,"
                     "Lambda_L6_colmajor,Lambda_V6_colmajor,"
                     "Lambda_L_last_iteration6_colmajor\n";
      information_modalities.open(dir / "information_modalities.csv",
                                  std::ios::out | std::ios::trunc);
      if (!information_modalities.is_open()) {
        error = "cannot open information_modalities.csv";
        return false;
      }
      information_modalities << std::setprecision(17)
                             << "frame,lio_frame,image_id,stamp,computed,"
                                "pose_layout,length_scale_m,"
                                "Lambda_V_geom6_colmajor,"
                                "Lambda_V_photo6_colmajor,"
                                "Lambda_V6_colmajor\n";
    }
    tum << "# timestamp tx ty tz qx qy qz qw\n" << std::setprecision(17);
    frames << std::setprecision(17)
           << "frame,stamp,map_epoch,mode,image_id,image_age_s,source_stamp,"
              "source_query_error_s,tracked,observations,valid_projections,"
              "nis_rejected,pose_rank,applied,accepted,"
              "images_received,latest_received_header,"
              "reason,position_delta_m,rotation_delta_deg,cost_before,cost_after\n";
    return true;
  }

  std::uint64_t poseCount() {
    std::lock_guard<std::mutex> lock(mutex);
    return pose_rows;
  }

  void writePose(const LI2Sup::NavState& state) {
    std::lock_guard<std::mutex> lock(mutex);
    const Eigen::Quaterniond q(state.R.R_.cast<double>());
    tum << state.timestamp << ' ' << state.p.x() << ' ' << state.p.y() << ' '
        << state.p.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' '
        << q.w() << '\n';
    tum.flush();
    ++pose_rows;
  }

  void writeFrame(int frame, double stamp, std::uint64_t epoch,
                  const std::string& mode, std::uint64_t image_id,
                  double image_age, double source_stamp, double source_error,
                  int tracked, const superlivo_b_lite::VisualUpdateResult& result,
                  const std::string& reason, std::uint64_t images_received = 0,
                  double latest_received_header = 0.0) {
    std::lock_guard<std::mutex> lock(mutex);
    frames << frame << ',' << stamp << ',' << epoch << ",\"" << mode << "\","
           << image_id << ',' << image_age << ',' << source_stamp << ','
           << source_error << ',' << tracked << ','
           << result.total_observations << ','
           << result.valid_projection_observations << ','
           << result.nis_rejected_observations << ',' << result.pose_rank << ','
           << result.applied << ',' << result.accepted << ',' << images_received << ','
           << latest_received_header << ",\"" << reason << "\","
           << result.position_delta_m << ',' << result.rotation_delta_deg << ','
           << result.initial_cost << ',' << result.final_cost << '\n';
    frames.flush();
  }

  void writePhotometricSampleRecords(
      int frame, const superlivo_b_lite::VisualUpdateResult& result) {
    if (!photometric_sample_stream.is_open()) return;
    std::lock_guard<std::mutex> lock(mutex);
    auto number = [](double value) -> std::string {
      if (!std::isfinite(value)) return {};
      std::ostringstream out;
      out << std::setprecision(17) << value;
      return out.str();
    };
    auto text = [](const std::string& value) {
      std::string escaped;
      escaped.reserve(value.size() + 2);
      escaped.push_back('"');
      for (char c : value) {
        if (c == '"') escaped.push_back('"');
        escaped.push_back(c);
      }
      escaped.push_back('"');
      return escaped;
    };
    auto write_stage = [&](const superlivo_b_lite::PhotometricSampleRecord& s,
                           const std::string& scope,
                           const std::string& stage) {
      const auto& a = stage == "before" ? s.before : s.after;
      const std::string& rejection = stage == "before"
          ? s.before_patch_rejection_reason : s.after_patch_rejection_reason;
      photometric_sample_stream
          << frame << ',' << result.image_id << ',' << scope << ','
          << s.patch_index << ',' << s.sample_index << ','
          << s.observation_index << ',' << s.anchor_id << ','
          << s.source_frame << ',' << s.map_epoch << ','
          << number(s.p_w.x()) << ',' << number(s.p_w.y()) << ','
          << number(s.p_w.z()) << ',' << number(s.offset.x()) << ','
          << number(s.offset.y()) << ',' << number(s.reference) << ','
          << stage << ',' << a.center_valid << ',' << a.valid << ','
          << text(a.rejection_reason.empty() ? rejection : a.rejection_reason)
          << ',' << number(a.uv.x()) << ',' << number(a.uv.y()) << ','
          << number(a.depth) << ',' << number(a.current) << ','
          << number(a.residual) << ',' << text(s.after_state) << ','
          << result.applied << ',' << result.accepted << ','
          << result.rolled_back << '\n';
    };
    for (const auto& s : result.photometric_sample_audit) {
      write_stage(s, "training", "before");
      if (s.after_state != "not_evaluated") {
        write_stage(s, "training", "after");
      }
    }
    for (const auto& patch : result.holdout.patches) {
      const std::size_t count = std::max(patch.before_samples.size(),
                                         patch.after_samples.size());
      for (std::size_t i = 0; i < count; ++i) {
        if (i < patch.before_samples.size()) {
          write_stage(patch.before_samples[i], "holdout", "before");
        }
        if (i < patch.after_samples.size()) {
          write_stage(patch.after_samples[i], "holdout", "after");
        }
      }
    }
    photometric_sample_stream.flush();
  }

  void writePhotometricHoldoutFrame(
      int frame, const superlivo_b_lite::VisualUpdateResult& result) {
    if (!holdout_enabled) return;
    const auto& h = result.holdout;
    std::lock_guard<std::mutex> lock(mutex);
    holdout_frames
        << frame << ',' << result.image_id << ',' << result.applied << ','
        << result.accepted << ',' << result.rolled_back << ",\""
        << result.reason << "\"," << result.photometric_map_items << ','
        << result.photometric_candidate_patches << ','
        << result.photometric_accepted_patches << ','
        << result.photometric_rejected_patches << ','
        << result.photometric_budget_skipped << ',' << h.candidates << ','
        << h.before_valid << ',' << h.after_valid << ',' << h.paired << ','
        << h.improved << ',' << h.worsened << ',' << h.unchanged << ','
        << h.before_invalid << ',' << h.after_invalid << ','
        << h.source_frames << ',' << h.paired_source_frames << ','
        << h.before_sse << ',' << h.after_sse << ','
        << h.before_weighted_cost << ',' << h.after_weighted_cost << ','
        << h.before_valid_sse << ',' << h.after_valid_sse << ','
        << result.exposure.gain << ',' << result.exposure.bias << ','
        << result.initial_total_cost << ',' << result.final_total_cost << ','
        << result.candidate_total_cost << ','
        << result.final_cost_at_restored_state << '\n';
    holdout_frames.flush();
  }

  static std::string matrixCell(const Eigen::MatrixXd& values) {
    std::ostringstream out;
    out << '"' << std::setprecision(17);
    for (int c = 0; c < values.cols(); ++c) {
      for (int r = 0; r < values.rows(); ++r) {
        if (r || c) out << ';';
        out << values(r, c);
      }
    }
    out << '"';
    return out.str();
  }

  static std::string vectorCell(const Eigen::VectorXd& values) {
    return matrixCell(values);
  }

  void writeInformation(
      int frame, double stamp, std::uint64_t image_id, bool valid,
      const LI2Sup::SuperLIO::LidarInformationSnapshot& lidar,
      const Eigen::Matrix3d& host_R, const Eigen::Vector3d& host_p,
      const Eigen::Matrix<double, 18, 18>& P,
      const Eigen::Matrix<double, 6, 6>& vision_H) {
    if (!information_enabled) return;
    const int flags = (lidar.fine_channel_enabled ? 1 : 0) |
                      (lidar.photometry_enabled ? 2 : 0) |
                      (lidar.degeneracy_truncation_enabled ? 4 : 0) |
                      (lidar.motion_direction_truncation_enabled ? 8 : 0) |
                      (lidar.information_gate_enabled ? 16 : 0) |
                      (lidar.ground_constraint_enabled ? 32 : 0) |
                      (lidar.quality_weights_available ? 64 : 0);
    std::lock_guard<std::mutex> lock(mutex);
    information << frame << ',' << stamp << ',' << image_id << ','
                << (valid && lidar.valid ? 1 : 0) << ',' << lidar.points << ','
                << flags << ',' << matrixCell(host_R) << ','
                << vectorCell(host_p) << ',' << matrixCell(P) << ','
                << matrixCell(lidar.H) << ',' << matrixCell(vision_H) << ','
                << matrixCell(lidar.last_iteration_H) << '\n';
    information.flush();
  }

  void writeInformationModalities(
      int frame, double stamp,
      const superlivo_b_lite::VisualUpdateResult& result) {
    if (!information_enabled) return;
    const Eigen::Matrix<double, 6, 6> zero =
        Eigen::Matrix<double, 6, 6>::Zero();
    const auto& geom = result.information6_computed
                           ? result.information6.geometric
                           : zero;
    const auto& photo = result.information6_computed
                            ? result.information6.photometric
                            : zero;
    const Eigen::Matrix<double, 6, 6> total =
        result.information6_computed ? geom + photo : zero;
    std::lock_guard<std::mutex> lock(mutex);
    information_modalities
        << frame << ',' << result.lio_frame << ',' << result.image_id << ','
        << stamp << ',' << (result.information6_computed ? 1 : 0)
        << ",\"right_body_rotation0-2_world_translation3-5\",1.0,"
        << matrixCell(geom) << ',' << matrixCell(photo) << ','
        << matrixCell(total) << '\n';
    information_modalities.flush();
  }

  void setColorContext(double stamp, ColorContext context) {
    std::lock_guard<std::mutex> lock(mutex);
    color_contexts[stamp] = std::move(context);
    while (color_contexts.size() > 8) color_contexts.erase(color_contexts.begin());
  }

  void addDense(double stamp, const BASIC::CloudPtr& cloud,
                const BASIC::SE3& T_wb, bool color_bilinear,
                bool color_occlusion, double depth_tolerance,
                double depth_edge_threshold_m) {
    if (!cloud || cloud->empty()) return;
    const Eigen::Matrix3f R = T_wb.R_;
    const Eigen::Vector3f t = T_wb.t_;
    ColorContext context;
    bool has_context = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto it = color_contexts.find(stamp);
      if (it != color_contexts.end()) {
        context = std::move(it->second);
        color_contexts.erase(it);
        has_context = !context.rgb.empty();
      }
    }
    struct ScanPoint {
      Eigen::Vector3f world;
      Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
      double depth{0.0};
      bool projection_valid{false};
    };
    std::vector<ScanPoint> scan_points;
    scan_points.reserve(cloud->size());
    superlivo_b_lite::ScanDepthBuffer depth_buffer;
    if (has_context && color_occlusion) {
      depth_buffer.begin(context.rgb.cols, context.rgb.rows);
    }
    std::uint64_t scan_projection_valid = 0;
    for (const auto& p : cloud->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const Eigen::Vector3f pw = R * Eigen::Vector3f(p.x, p.y, p.z) + t;
      if (!pw.allFinite()) continue;
      ScanPoint point;
      point.world = pw;
      if (has_context) {
        const auto projection = superlivo_b_lite::projectWorldPoint(
            context.source, context.extrinsic, pw.cast<double>(),
            context.intrinsics, 1e-3, 0);
        point.projection_valid = projection.valid;
        if (projection.valid) {
          point.uv = projection.uv;
          point.depth = projection.p_c.z();
          ++scan_projection_valid;
          if (color_occlusion) depth_buffer.insert(point.uv, point.depth);
        }
      }
      scan_points.push_back(point);
    }

    std::uint64_t scan_colored = 0;
    std::uint64_t scan_occlusion_rejected = 0;
    std::uint64_t scan_depth_edge_rejected = 0;
    pcl::PointCloud<pcl::PointXYZRGBA> scan;
    scan.reserve(scan_points.size());
    for (const auto& point : scan_points) {
      pcl::PointXYZRGBA out;
      out.x = point.world.x(); out.y = point.world.y(); out.z = point.world.z();
      out.r = out.g = out.b = 0;
      out.a = 0;  // No valid color. Alpha=255 distinguishes real black.
      if (point.projection_valid) {
        bool visible = true;
        if (color_occlusion) {
          if (depth_buffer.isDepthEdge(point.uv, depth_edge_threshold_m)) {
            ++scan_depth_edge_rejected;
            visible = false;
          } else if (!depth_buffer.isVisible(point.uv, point.depth,
                                              depth_tolerance)) {
            ++scan_occlusion_rejected;
            visible = false;
          }
        }
        superlivo_b_lite::Rgb8 rgb;
        if (visible && superlivo_b_lite::sampleRgb8(
                context.rgb, point.uv, color_bilinear, rgb)) {
          out.r = rgb.r; out.g = rgb.g; out.b = rgb.b;
          out.a = 255;
          ++scan_colored;
        }
      }
      scan.push_back(out);
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (record_body_xyz) {
      const std::uint64_t scan_index = dense_scans;
      std::ostringstream name;
      name << std::setw(6) << std::setfill('0') << scan_index << ".xyz";
      const std::filesystem::path body_path = body_dir / name.str();
      std::ofstream body(body_path, std::ios::out | std::ios::binary |
                                        std::ios::trunc);
      for (const auto& point : scan) {
        const float xyz[3] = {point.x, point.y, point.z};
        body.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
      }
      body.close();
      if (!body.good()) {
        body_record_ok = false;
      } else {
        std::ostringstream rcell;
        rcell << '"' << std::setprecision(17);
        for (int c = 0; c < 3; ++c) {
          for (int r = 0; r < 3; ++r) {
            if (r || c) rcell << ';';
            rcell << T_wb.R_(r, c);
          }
        }
        rcell << '"';
        body_index << scan_index << ',' << stamp << ',' << scan.size() << ','
                   << "body_xyz/" << name.str() << ',' << rcell.str() << ",\""
                   << T_wb.t_.x() << ';' << T_wb.t_.y() << ';' << T_wb.t_.z()
                   << "\",undistorted_scan_end_body_with_old_lio_delta\n";
        body_index.flush();
        if (!body_index.good()) body_record_ok = false;
        ++body_scans;
        body_points += scan.size();
      }
    }
    world_cloud += scan;
    ++dense_scans;
    if (scan_colored > 0) ++scans_with_color;
    colored_points += scan_colored;
    color_projection_valid += scan_projection_valid;
    color_occlusion_rejected += scan_occlusion_rejected;
    color_depth_edge_rejected += scan_depth_edge_rejected;
    dense_points = world_cloud.size();
  }

  bool close(std::string& error) {
    std::lock_guard<std::mutex> lock(mutex);
    if (tum.is_open()) tum.close();
    if (frames.is_open()) frames.close();
    if (information.is_open()) information.close();
    if (information_modalities.is_open()) information_modalities.close();
    if (holdout_frames.is_open()) holdout_frames.close();
    if (photometric_sample_stream.is_open()) photometric_sample_stream.close();
    if (body_index.is_open()) body_index.close();
    if (!body_record_ok || !photometric_sample_stream.good() ||
        !holdout_frames.good()) {
      error = "failed while writing photometric/body diagnostics";
      return false;
    }
    if (!world_cloud.empty()) {
      const auto path = dir / "lio_dense_world.pcd";
      if (pcl::io::savePCDFileBinary(path.string(), world_cloud) != 0) {
        error = "failed to save dense world PCD";
        return false;
      }
    }
    std::ofstream metadata(dir / "recording_complete.json",
                           std::ios::out | std::ios::trunc);
    metadata << "{\n"
             << "  \"complete\": true,\n"
             << "  \"pose_rows\": " << pose_rows << ",\n"
             << "  \"dense_scans\": " << dense_scans << ",\n"
             << "  \"dense_points\": " << dense_points << ",\n"
             << "  \"colored_points\": " << colored_points << ",\n"
             << "  \"uncolored_points\": " << dense_points - colored_points << ",\n"
             << "  \"scans_with_color\": " << scans_with_color << ",\n"
             << "  \"color_projection_valid\": " << color_projection_valid << ",\n"
             << "  \"color_occlusion_rejected\": " << color_occlusion_rejected << ",\n"
             << "  \"color_depth_edge_rejected\": " << color_depth_edge_rejected << ",\n"
             << "  \"color_bilinear\": " << (color_bilinear_ ? "true" : "false") << ",\n"
             << "  \"color_occlusion_enabled\": " << (color_occlusion_ ? "true" : "false") << ",\n"
             << "  \"color_depth_tolerance\": " << color_depth_tolerance_ << ",\n"
             << "  \"color_depth_edge_threshold_m\": " << color_depth_edge_threshold_m_ << ",\n"
             << "  \"photometric_candidate_patches\": " << photometric_candidates << ",\n"
             << "  \"photometric_accepted_patches\": " << photometric_accepted << ",\n"
             << "  \"photometric_rejected_patches\": " << photometric_rejected << ",\n"
             << "  \"photometric_budget_skipped\": " << photometric_budget_skipped << ",\n"
             << "  \"photometric_samples\": " << photometric_samples << ",\n"
             << "  \"map_build_candidates\": " << map_build_candidates << ",\n"
             << "  \"map_build_added\": " << map_build_added << ",\n"
             << "  \"visual_map_size_at_end\": " << visual_map_size << ",\n"
             << "  \"photometric_holdout_enabled\": "
             << (holdout_enabled ? "true" : "false") << ",\n"
             << "  \"photometric_holdout_source_frame_modulus\": "
             << holdout_modulus << ",\n"
             << "  \"photometric_holdout_source_frame_remainder\": "
             << holdout_remainder << ",\n"
             << "  \"photometric_holdout_scope\": \"source-frame-disjoint historical patches; not independent scenes or full trajectories\",\n"
             << "  \"color_alpha_semantics\": \"255=valid RGB, 0=no valid color/projection or rejected occlusion/edge\",\n"
             << "  \"pcd\": \"lio_dense_world.pcd\",\n"
             << "  \"pcd_point_type\": \"pcl::PointXYZRGBA\",\n"
             << "  \"pcd_voxel_downsample\": false,\n"
             << "  \"spatial_dedup\": false,\n"
             << "  \"body_xyz_recorded\": " << (record_body_xyz ? "true" : "false") << ",\n"
             << "  \"body_scans\": " << body_scans << ",\n"
             << "  \"body_points\": " << body_points << ",\n"
             << "  \"body_coordinate_semantics\": \"undistorted scan-end body after this run's LIO delta; not raw per-point-time coordinates\"\n"
             << "}\n";
    metadata.close();
    return metadata.good();
  }
};

class BLiteLIO : public LI2Sup::SuperLIO {
 public:
  void configure(rclcpp::Node& node, RunOutput* output) {
    output_ = output;
    mode_ = param<std::string>(node, "visual_lite.mode", "disabled");
    if (mode_ == "off") mode_ = "disabled";
    if (mode_ == "on") mode_ = "enabled";
    if (mode_ != "disabled" && mode_ != "shadow" && mode_ != "enabled") {
      throw std::runtime_error(
          "visual_lite.mode must be disabled/shadow/enabled");
    }
    options_.shadow = mode_ == "shadow";
    options_.min_observations = param<int>(node, "visual_lite.min_observations", 12);
    options_.min_pose_rank = param<int>(node, "visual_lite.min_pose_rank", 6);
    options_.max_observation_nis =
        param<double>(node, "visual_lite.max_observation_nis", 25.0);
    options_.max_host_age_s = param<double>(node, "visual_lite.max_host_age_s", 0.25);
    options_.max_source_query_error_s =
        param<double>(node, "visual_lite.max_source_query_error_s", 0.02);
    options_.max_host_time_error_s = 0.05;
    options_.pixel_margin = 2;
    options_.min_photometric_patches =
        param<int>(node, "visual_lite.min_photometric_patches", 8);
    options_.photometric_max_patch_nis =
        param<double>(node, "visual_lite.photometric_max_patch_nis", 2500.0);
    options_.max_photometric_patches_per_frame = static_cast<std::size_t>(
        std::max(1, param<int>(node, "visual_lite.photometric_max_patches_per_frame", 48)));
    photometric_enabled_ =
        param<bool>(node, "visual_lite.photometric_enabled", true);
    photometric_split_.enabled =
        param<bool>(node, "visual_lite.photometric_holdout_enabled", false);
    photometric_split_.source_frame_modulus = static_cast<std::uint64_t>(
        std::max(1, param<int>(node,
                               "visual_lite.photometric_holdout_modulus", 5)));
    photometric_split_.holdout_remainder = static_cast<std::uint64_t>(
        std::max(0, param<int>(node,
                               "visual_lite.photometric_holdout_remainder", 0)));
    if (!photometric_split_.isValid()) {
      throw std::runtime_error(
          "photometric holdout requires 0 <= remainder < modulus");
    }
    output_->holdout_enabled = photometric_split_.enabled;
    output_->holdout_modulus = photometric_split_.source_frame_modulus;
    output_->holdout_remainder = photometric_split_.holdout_remainder;
    photometric_max_rms_ =
        param<double>(node, "visual_lite.photometric_max_rms", 30.0);
    photometric_candidates_per_frame_ = static_cast<std::size_t>(std::max(
        1, param<int>(node, "visual_lite.photometric_candidates_per_frame", 300)));
    map_build_stride_ = std::max(
        1, param<int>(node, "visual_lite.map_build_point_stride", 8));
    map_build_max_added_ = static_cast<std::size_t>(std::max(
        1, param<int>(node, "visual_lite.map_build_max_added", 80)));
    PatchMapBuildOptions build;
    build.patch_radius =
        param<int>(node, "visual_lite.photometric_patch_radius", 2);
    build.min_mean_gradient =
        param<double>(node, "visual_lite.map_min_mean_gradient", 8.0);
    build.max_reference_rms =
        param<double>(node, "visual_lite.map_max_reference_rms", 60.0);
    build.sigma_gray =
        param<double>(node, "visual_lite.photometric_sigma_gray", 3.0);
    patch_build_options_ = build;
    colored_map_ = std::make_unique<ColoredMapStore>(static_cast<std::size_t>(
        std::max(32, param<int>(node, "visual_lite.photometric_map_capacity", 4000))));
    map_sigma_m_ = param<double>(node, "visual_lite.map_sigma_m", 0.05);
    observation_stride_ =
        param<int>(node, "visual_lite.observation_point_stride", 8);
    if (observation_stride_ < 1) observation_stride_ = 1;
    audit_every_n_ = param<int>(node, "visual_lite.full_audit_every_n", 30);
    export_information_ =
        param<bool>(node, "visual_lite.export_information", false);
    color_pcd_ = param<bool>(node, "visual_lite.color_pcd", true);
    output_->color_bilinear_ =
        param<bool>(node, "visual_lite.color_bilinear", true);
    output_->color_occlusion_ =
        param<bool>(node, "visual_lite.color_occlusion", true);
    output_->color_depth_tolerance_ =
        param<double>(node, "visual_lite.color_depth_tolerance", 0.10);
    output_->color_depth_edge_threshold_m_ =
        param<double>(node, "visual_lite.color_depth_edge_threshold_m", 0.50);
    track_sigma_px_ = param<double>(node, "visual_lite.track_sigma_px", 1.5);
    image_offset_ = param<double>(node, "visual_lite.img_time_offset", 0.1);
    undistort_images_ =
        param<bool>(node, "visual_lite.undistort_images", true);
    max_propagation_gap_s_ =
        param<double>(node, "visual_lite.max_propagation_query_gap_s", 0.02);

    const double camera_scale = param<double>(node, "cam_scale", 1.0);
    intrinsics_.fx = param<double>(
        node, "visual_lite.fx", param<double>(node, "cam_fx", 1293.56944) * camera_scale);
    intrinsics_.fy = param<double>(
        node, "visual_lite.fy", param<double>(node, "cam_fy", 1293.3155) * camera_scale);
    intrinsics_.cx = param<double>(
        node, "visual_lite.cx", param<double>(node, "cam_cx", 626.91359) * camera_scale);
    intrinsics_.cy = param<double>(
        node, "visual_lite.cy", param<double>(node, "cam_cy", 522.799224) * camera_scale);
    intrinsics_.width = param<int>(
        node, "visual_lite.width",
        static_cast<int>(param<int>(node, "cam_width", 1280) * camera_scale));
    intrinsics_.height = param<int>(
        node, "visual_lite.height",
        static_cast<int>(param<int>(node, "cam_height", 1024) * camera_scale));
    const auto Rcl = param<std::vector<double>>(
        node, "visual_lite.Rcl",
        {0.00610193, -0.999863, -0.0154172, -0.00615449, 0.0153796,
         -0.999863, 0.999962, 0.00619598, -0.0060598});
    const auto Pcl = param<std::vector<double>>(
        node, "visual_lite.Pcl", {0.0194384, 0.104689, -0.0251952});
    // Rcl/Pcl map LiDAR points into camera: p_c = Rcl p_b + Pcl.
    extrinsic_.R_bc = rotationFromRcl(Rcl).transpose();
    if (Pcl.size() == 3) {
      extrinsic_.t_bc = -extrinsic_.R_bc *
                        Eigen::Vector3d(Pcl[0], Pcl[1], Pcl[2]);
    }

    if (undistort_images_) {
      const std::vector<double> distortion = {
          param<double>(node, "cam_d0", 0.0),
          param<double>(node, "cam_d1", 0.0),
          param<double>(node, "cam_d2", 0.0),
          param<double>(node, "cam_d3", 0.0)};
      cv::Mat camera_matrix = (cv::Mat_<double>(3, 3)
          << intrinsics_.fx, 0.0, intrinsics_.cx,
             0.0, intrinsics_.fy, intrinsics_.cy,
             0.0, 0.0, 1.0);
      cv::initUndistortRectifyMap(
          camera_matrix, distortion, cv::Mat(), camera_matrix,
          cv::Size(intrinsics_.width, intrinsics_.height), CV_32FC1,
          undistort_map1_, undistort_map2_);
      if (undistort_map1_.empty() || undistort_map2_.empty()) {
        throw std::runtime_error(
            "failed to initialize B-Lite undistortion maps");
      }
    }

    superlivo_b_lite::ImageFrontendOptions frontend_options;
    frontend_options.max_features =
        param<int>(node, "visual_lite.klt_max_features", 120);
    frontend_options.min_distance_px =
        param<int>(node, "visual_lite.klt_min_distance_px", 18);
    frontend_ = std::make_unique<superlivo_b_lite::ImageFrontend>(
        frontend_options);
  }

  const std::string& mode() const { return mode_; }

  void submitImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (mode_ == "disabled") return;
    ++images_received_;
    last_received_header_stamp_ = rclcpp::Time(msg->header.stamp).seconds();
    try {
      auto gray_cv = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
      auto rgb_cv = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8);
      ImageFrame frame;
      frame.id = ++image_id_;
      frame.header_stamp = rclcpp::Time(msg->header.stamp).seconds();
      frame.exposure_stamp = frame.header_stamp + image_offset_;
      if (undistort_images_) {
        cv::remap(gray_cv->image, frame.gray, undistort_map1_, undistort_map2_,
                  cv::INTER_LINEAR);
        cv::remap(rgb_cv->image, frame.rgb, undistort_map1_, undistort_map2_,
                  cv::INTER_LINEAR);
      } else {
        frame.gray = gray_cv->image.clone();
        frame.rgb = rgb_cv->image.clone();
      }
      frontend_->push(std::move(frame));
    } catch (const cv_bridge::Exception&) {
      ++image_conversion_failures_;
    }
  }

  void PostDeltaExternalObserve() override {
    if (mode_ == "disabled") return;
    auto state = eskf()->GetSysState();
    const double host_stamp = state.timestamp;
    const std::uint64_t epoch = mapEpoch();

    ImageFrame image;
    bool have_image = false;
    {
      // latestBefore is synchronized internally. Age is checked by the core;
      // a failed lookup is recorded as a rejection below.
      have_image = frontend_->latestBefore(host_stamp, options_.max_host_age_s,
                                           image);
    }
    if (!have_image) {
      superlivo_b_lite::VisualUpdateResult empty;
      empty.lio_frame = currentFrameNumber();
      if (output_) {
        output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_, 0,
                          0, 0, 0, 0, empty, "NO_IMAGE_WITHIN_AGE",
                          images_received_, last_received_header_stamp_);
      }
      return;
    }
    if (image.id == last_processed_image_id_) {
      superlivo_b_lite::VisualUpdateResult empty;
      empty.lio_frame = currentFrameNumber();
      BodyPose duplicate_source;
      double duplicate_query_error = 0.0;
      double duplicate_source_stamp = image.exposure_stamp;
      std::string duplicate_reason;
      if (color_pcd_ && !image.rgb.empty() &&
          interpolateSourcePose(image.exposure_stamp, duplicate_source,
                                duplicate_source_stamp, duplicate_query_error,
                                duplicate_reason)) {
        RunOutput::ColorContext color;
        color.image_id = image.id;
        color.rgb = image.rgb;
        color.source = duplicate_source;
        color.extrinsic = extrinsic_;
        color.intrinsics = intrinsics_;
        if (output_) output_->setColorContext(host_stamp, std::move(color));
      }
      if (output_) {
        output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_,
                            image.id, host_stamp - image.exposure_stamp, 0, 0,
                            0, empty, "IMAGE_ALREADY_CONSUMED");
      }
      return;
    }
    last_processed_image_id_ = image.id;

    std::string frontend_status;
    const auto tracks = frontend_->track(image, frontend_status);

    BodyPose host{state.R.R_.cast<double>(), state.p.cast<double>()};
    BodyPose source;
    double source_error = 0.0;
    std::string time_reason;
    double source_stamp = image.exposure_stamp;
    if (!interpolateSourcePose(image.exposure_stamp, source, source_stamp,
                               source_error, time_reason)) {
      superlivo_b_lite::VisualUpdateResult empty;
      empty.lio_frame = currentFrameNumber();
      if (output_) {
        output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_,
                            image.id, host_stamp - image.exposure_stamp,
                            source_stamp, source_error,
                            static_cast<int>(tracks.size()),
                            empty, time_reason, images_received_,
                            last_received_header_stamp_);
      }
      return;
    }

    ObservationSet set;
    set.image_id = image.id;
    set.lio_frame = currentFrameNumber();
    set.map_epoch = epoch;
    set.time = {image.header_stamp, image_offset_, image.exposure_stamp,
                source_stamp, host_stamp};
    set.extrinsic = extrinsic_;
    set.intrinsics = intrinsics_;
    set.has_relative_motion = true;
    set.relative_motion = RelativeMotion::fromPoses(host, source);
    set.photometric_enabled = photometric_enabled_ && !image.gray.empty();
    set.gray = image.gray;
    set.photometric_max_rms = photometric_max_rms_;
    set.photometric_split = photometric_split_;
    colored_map_->resetEpoch(epoch);
    // Split after bounded recent-candidate retrieval. Both train and holdout
    // counts refer to this same deterministic candidate set.
    set.photometric_observations = colored_map_->candidates(
        currentFrameNumber(), photometric_candidates_per_frame_);

    const auto& cloud = currentUndistortedBodyCloud();
    if (cloud && !cloud->empty()) {
      // Match KLT pixels to projections of current scan points. This first
      // implementation uses nearest projected LiDAR point within a small
      // radius and does not create persistent map landmarks.
      std::vector<std::optional<ReprojectionObservation>> best_per_track(
          tracks.size());
      std::vector<double> best_distance(tracks.size(), 6.0);
      for (std::size_t point_index = 0; point_index < cloud->size();
           point_index += static_cast<std::size_t>(observation_stride_)) {
        const auto& p = cloud->points[point_index];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(p.z)) {
          continue;
        }
        const Eigen::Vector3d p_b(p.x, p.y, p.z);
        // scan_undistort_full_ is already deskewed to the scan-end/host body
        // frame. Its fixed world point uses the host posterior; only the
        // projection source pose moves to image time.
        const Eigen::Vector3d p_w =
            superlivo_b_lite::deskewedBodyPointToWorld(host, p_b);
        const auto projection = superlivo_b_lite::projectWorldPoint(
            source, extrinsic_, p_w, intrinsics_, options_.min_depth, 0);
        if (!projection.valid) continue;

        std::size_t best_track = tracks.size();
        double nearest_distance = 6.0;
        for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
          const double distance =
              (projection.uv -
               Eigen::Vector2d(tracks[ti].uv.x, tracks[ti].uv.y))
                  .norm();
          if (distance < nearest_distance) {
            nearest_distance = distance;
            best_track = ti;
          }
        }
        if (best_track == tracks.size()) continue;
        const auto& track = tracks[best_track];
        ReprojectionObservation obs;
        obs.p_w = p_w;
        obs.uv_observed = {track.uv.x, track.uv.y};
        obs.anchor_id = track.anchor_id;
        obs.observation_id = track.track_id;
        obs.map_epoch = epoch;
        obs.map_covariance_declared = true;
        obs.sigma_world =
            map_sigma_m_ * map_sigma_m_ * Eigen::Matrix3d::Identity();
        obs.sigma_track_px = track_sigma_px_;
        obs.sigma_association_px = 0.5;
        obs.quality = track.quality;
        obs.anchor_source = 1;
        if (!best_per_track[best_track].has_value() ||
            nearest_distance < best_distance[best_track]) {
          best_distance[best_track] = nearest_distance;
          best_per_track[best_track] = obs;
        }
      }
      for (std::size_t ti = 0; ti < best_per_track.size(); ++ti) {
        if (!best_per_track[ti]) continue;
        auto obs = *best_per_track[ti];
        obs.quality = tracks[ti].quality;
        set.observations.push_back(obs);
      }
    }

    if (color_pcd_ && !image.rgb.empty()) {
      RunOutput::ColorContext color;
      color.image_id = image.id;
      color.rgb = image.rgb;
      color.source = source;
      color.extrinsic = extrinsic_;
      color.intrinsics = intrinsics_;
      if (output_) output_->setColorContext(host_stamp, std::move(color));
    }

    // PostDeltaExternalObserve is called exactly once per trusted frame.
    auto result = superlivo_b_lite::EskfVisualUpdater::apply(
        *eskf(), set, epoch, options_);

    std::size_t map_added = 0;
    std::size_t map_build_candidates = 0;
    if (photometric_enabled_ && !image.gray.empty() && cloud && !cloud->empty()) {
      // p_w was defined with the pre-visual-update host. Do not transform the
      // same deskewed cloud again with a post-update host or another delta.
      for (std::size_t pi = 0; pi < cloud->size();
           pi += static_cast<std::size_t>(map_build_stride_)) {
        if (map_added >= map_build_max_added_) break;
        const auto& p = cloud->points[pi];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          continue;
        }
        ++map_build_candidates;
        const Eigen::Vector3d p_b(p.x, p.y, p.z);
        const Eigen::Vector3d p_w =
            superlivo_b_lite::deskewedBodyPointToWorld(host, p_b);
        PhotometricObservation item;
        if (makePhotometricMapItem(
                image.gray, image.rgb, source, extrinsic_, intrinsics_, p_w,
                currentFrameNumber(), source_stamp, epoch, ++next_anchor_id_,
                patch_build_options_, item)) {
          if (colored_map_->add(item)) ++map_added;
        }
      }
    }

    if (output_) {
      output_->photometric_candidates += result.photometric_candidate_patches;
      output_->photometric_accepted += result.photometric_accepted_patches;
      output_->photometric_rejected += result.photometric_rejected_patches;
      output_->photometric_budget_skipped += result.photometric_budget_skipped;
      output_->photometric_samples += result.photometric_samples;
      output_->map_build_candidates += map_build_candidates;
      output_->map_build_added += map_added;
      output_->visual_map_size = colored_map_->size();
      const std::string reason = result.reason + ";" + frontend_status;
      output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_,
                          image.id, host_stamp - image.exposure_stamp,
                          image.exposure_stamp, source_error,
                          static_cast<int>(tracks.size()), result, reason,
                          images_received_, last_received_header_stamp_);
      output_->writePhotometricSampleRecords(currentFrameNumber(), result);
      output_->writePhotometricHoldoutFrame(currentFrameNumber(), result);
      if (export_information_) {
        const auto lidar_information = currentLidarInformation();
        Eigen::Matrix<double, 6, 6> vision_H =
            Eigen::Matrix<double, 6, 6>::Zero();
        if (result.H_pose.allFinite()) vision_H = result.H_pose;
        output_->writeInformation(
            currentFrameNumber(), host_stamp, image.id,
            result.accepted_observations >= options_.min_observations,
            lidar_information, host.R_wb, host.p_wb, result.P_before,
            vision_H);
        output_->writeInformationModalities(currentFrameNumber(), host_stamp,
                                            result);
      }
      if (result.applied || result.rolled_back ||
          currentFrameNumber() % std::max(1, audit_every_n_) == 0) {  // NOLINT
        std::string error;
        superlivo_b_lite::writeVisualUpdateAudit(
            output_->dir / "visual_audit",
            "f" + std::to_string(currentFrameNumber()), result, error);
      }
    }
  }

  void onLioOutput(const OutputData& data) override {
    if (output_) output_->writePose(data.state);
  }

  void onDenseCloudPose(const BASIC::CloudPtr& cloud, double stamp, double,
                        const BASIC::SE3& T_wb) override {
    if (output_) {
      output_->addDense(stamp, cloud, T_wb, output_->color_bilinear_,
                        output_->color_occlusion_,
                        output_->color_depth_tolerance_,
                        output_->color_depth_edge_threshold_m_);
    }
  }

 private:
  bool interpolateSourcePose(double stamp, BodyPose& pose,
                             double& queried_stamp, double& error,
                             std::string& reason) {
    const auto& states = currentPropagationStates();
    if (states.size() < 2) {
      reason = "NO_PROPAGATION_STATES";
      return false;
    }
    if (stamp < states.front().time || stamp > states.back().time) {
      const double endpoint = stamp < states.front().time
                                  ? states.front().time
                                  : states.back().time;
      error = std::abs(stamp - endpoint);
      if (error > options_.max_source_query_error_s) {
        reason = "IMAGE_OUTSIDE_PROPAGATION_INTERVAL";
        return false;
      }
      stamp = endpoint;  // bounded endpoint snap; never extrapolate
    }
    queried_stamp = stamp;
    for (std::size_t i = 1; i < states.size(); ++i) {
      if (stamp > states[i].time) continue;
      const auto& a = states[i - 1];
      const auto& b = states[i];
      const double dt = b.time - a.time;
      const double alpha = dt > 1e-9 ? (stamp - a.time) / dt : 0.0;
      if (alpha < 0.0 || alpha > 1.0 || !std::isfinite(alpha)) {
        reason = "INVALID_PROPAGATION_INTERPOLATION";
        return false;
      }
      const Eigen::Quaterniond qa(a.R.cast<double>());
      const Eigen::Quaterniond qb(b.R.cast<double>());
      const Eigen::Quaterniond q = qa.slerp(alpha, qb).normalized();
      pose.R_wb = q.toRotationMatrix();
      pose.p_wb = a.p.cast<double>() * (1.0 - alpha) +
                  b.p.cast<double>() * alpha;
      error = 0.0;
      if (dt > max_propagation_gap_s_) {
        reason = "PROPAGATION_INTERVAL_TOO_LARGE";
        error = dt;
        return false;
      }
      return true;
    }
    reason = "SOURCE_POSE_QUERY_FAILED";
    return false;
  }

  RunOutput* output_{nullptr};
  std::string mode_{"off"};
  double image_offset_{0.1};
  double map_sigma_m_{0.05};
  int observation_stride_{8};
  int audit_every_n_{30};
  bool export_information_{false};
  double track_sigma_px_{1.5};
  bool undistort_images_{true};
  cv::Mat undistort_map1_;
  cv::Mat undistort_map2_;
  double max_propagation_gap_s_{0.02};
  CameraIntrinsics intrinsics_;
  BodyCameraExtrinsic extrinsic_;
  superlivo_b_lite::UpdateOptions options_;
  std::unique_ptr<superlivo_b_lite::ImageFrontend> frontend_;
  std::unique_ptr<superlivo_b_lite::ColoredMapStore> colored_map_;
  superlivo_b_lite::PatchMapBuildOptions patch_build_options_;
  bool photometric_enabled_{true};
  superlivo_b_lite::PhotometricSplit photometric_split_;
  double photometric_max_rms_{30.0};
  std::size_t photometric_candidates_per_frame_{300};
  int map_build_stride_{8};
  std::size_t map_build_max_added_{80};
  std::uint64_t next_anchor_id_{0};
  std::atomic<std::uint64_t> image_id_{0};
  std::atomic<std::uint64_t> images_received_{0};
  std::atomic<double> last_received_header_stamp_{0.0};
  std::uint64_t last_processed_image_id_{0};
  std::uint64_t image_conversion_failures_{0};
  bool color_pcd_{true};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>();
  auto lio = std::make_shared<BLiteLIO>();
  lio->setROSWrapper(wrapper);
  wrapper->setSuperLIO(lio);

  const std::string output_dir =
      param<std::string>(*wrapper, "visual_lite.output_dir", "");
  RunOutput output;
  std::string output_error;
  const bool export_information =
      param<bool>(*wrapper, "visual_lite.export_information", false);
  const bool record_body_xyz =
      param<bool>(*wrapper, "visual_lite.record_body_xyz", false);
  if (output_dir.empty() ||
      !output.open(output_dir, export_information, record_body_xyz,
                   output_error)) {
    RCLCPP_ERROR(wrapper->get_logger(), "invalid b_lite.output_dir: %s",
                 output_error.c_str());
    return 2;
  }
  lio->configure(*wrapper, &output);
  lio->init();

  const std::string image_topic =
      param<std::string>(*wrapper, "visual_lite.image_topic", "/left_camera/image");
  const std::string imu_topic =
      param<std::string>(*wrapper, "lio.ros.imu_topic", "/livox/imu");
  const std::string lidar_topic =
      param<std::string>(*wrapper, "lio.ros.lidar_topic", "/livox/lidar");
  const std::string offline_bag =
      param<std::string>(*wrapper, "visual_lite.offline_bag", "");

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::TimerBase::SharedPtr process_timer;
  rclcpp::TimerBase::SharedPtr report_timer;
  if (offline_bag.empty()) {
    auto image_callback_group = wrapper->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions image_options;
    image_options.callback_group = image_callback_group;
    image_sub = wrapper->create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        [lio](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          lio->submitImage(msg);
        }, image_options);
    process_timer = wrapper->create_wall_timer(
        std::chrono::milliseconds(2), [lio]() { lio->process(); },
        wrapper->getProcessCallbackGroup());
    report_timer = wrapper->create_wall_timer(
        std::chrono::seconds(1), [lio]() { lio->periodicTimeReport(); },
        wrapper->getReportCallbackGroup());
  }

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                    5);
  executor.add_node(wrapper);
  std::thread executor_thread;
  if (offline_bag.empty()) {
    executor_thread = std::thread([&executor]() { executor.spin(); });
  }

  int exit_code = 0;
  if (!offline_bag.empty()) {
    const double offline_duration_s =
        param<double>(*wrapper, "visual_lite.offline_duration_s", 0.0);
    const bool offline_drain_each_lidar =
        param<bool>(*wrapper, "visual_lite.offline_drain_each_lidar", true);
    const bool repair_lidar_offset_jumps =
        param<bool>(*wrapper, "visual_lite.repair_lidar_offset_jumps", false);
    std::ofstream repair_log(output.dir / "offline_input_repair.jsonl",
                             std::ios::out | std::ios::trunc);
    bool bag_started = false;
    std::int64_t bag_start_ns = 0;
    RCLCPP_INFO(wrapper->get_logger(), "deterministic offline bag: %s",
                offline_bag.c_str());
    rosbag2_cpp::Reader reader;
    reader.open({offline_bag, "sqlite3"}, {"cdr", "cdr"});
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_serialization;
    rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> lidar_serialization;
    rclcpp::Serialization<sensor_msgs::msg::PointCloud2> cloud_serialization;
    rclcpp::Serialization<sensor_msgs::msg::Image> image_serialization;
    const std::string lidar_type =
        param<std::string>(*wrapper, "visual_lite.offline_lidar_type", "livox_custom");
    std::uint64_t imu_count = 0, lidar_count = 0, image_count = 0;
    while (reader.has_next() && rclcpp::ok()) {
      auto message = reader.read_next();
      if (!bag_started) {
        bag_started = true;
        bag_start_ns = message->time_stamp;
      }
      if (offline_duration_s > 0.0 &&
          static_cast<double>(message->time_stamp - bag_start_ns) * 1e-9 >
              offline_duration_s) {
        RCLCPP_INFO(wrapper->get_logger(),
                    "offline duration limit reached: %.3f s",
                    offline_duration_s);
        break;
      }
      if (message->topic_name == imu_topic) {
        auto msg = std::make_shared<sensor_msgs::msg::Imu>();
        rclcpp::SerializedMessage serialized(*message->serialized_data);
        imu_serialization.deserialize_message(&serialized, msg.get());
        wrapper->offlineFeedImu(msg);
        lio->process();
        ++imu_count;
      } else if (message->topic_name == lidar_topic) {
        if (lidar_type == "pointcloud2") {
          auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
          rclcpp::SerializedMessage serialized(*message->serialized_data);
          cloud_serialization.deserialize_message(&serialized, msg.get());
          wrapper->offlineFeedPointCloud2(msg);
        } else if (lidar_type == "livox_custom") {
          auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
          rclcpp::SerializedMessage serialized(*message->serialized_data);
          lidar_serialization.deserialize_message(&serialized, msg.get());
          if (repair_lidar_offset_jumps) {
            const auto repair = repairLidarOffsetJump(*msg);
            if (repair.repaired) {
              repair_log << "{\"lidar_message\":" << lidar_count + 1
                         << ",\"jump_ns\":" << repair.jump_ns
                         << ",\"shifted_points\":" << repair.shifted_points
                         << ",\"coordinates_modified\":false}\n";
              repair_log.flush();
              RCLCPP_WARN(wrapper->get_logger(),
                          "offline lidar offset repair at message %lu: jump=%.6f s points=%lu",
                          static_cast<unsigned long>(lidar_count + 1),
                          repair.jump_ns * 1e-9,
                          static_cast<unsigned long>(repair.shifted_points));
            }
          }
          wrapper->offlineFeedLivoxCustom(msg);
        } else {
          RCLCPP_ERROR(wrapper->get_logger(),
                       "unsupported visual_lite.offline_lidar_type=%s",
                       lidar_type.c_str());
          exit_code = 2;
          break;
        }
        lio->process();
        ++lidar_count;
        if (offline_drain_each_lidar && !lio->drainOfflineOutputs(30.0)) {
          RCLCPP_ERROR(wrapper->get_logger(),
                       "offline output drain failed at lidar %lu",
                       static_cast<unsigned long>(lidar_count));
          exit_code = 2;
          break;
        }
      } else if (message->topic_name == image_topic &&
                 lio->mode() != "disabled") {
        auto msg = std::make_shared<sensor_msgs::msg::Image>();
        rclcpp::SerializedMessage serialized(*message->serialized_data);
        image_serialization.deserialize_message(&serialized, msg.get());
        lio->submitImage(msg);
        ++image_count;
      }
    }
    RCLCPP_INFO(wrapper->get_logger(),
                "offline feed complete imu=%lu lidar=%lu image=%lu",
                static_cast<unsigned long>(imu_count),
                static_cast<unsigned long>(lidar_count),
                static_cast<unsigned long>(image_count));
    if (!lio->drainOfflineOutputs(30.0)) {
      RCLCPP_ERROR(wrapper->get_logger(), "final offline output drain failed");
      exit_code = 2;
    }
    lio->pauseProcessing();
  } else {
    // Online mode runs until SIGINT; executor.spin() is on another thread.
    while (rclcpp::ok()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  executor.cancel();
  if (executor_thread.joinable()) executor_thread.join();

  std::string close_error;
  if (!output.close(close_error)) {
    RCLCPP_ERROR(wrapper->get_logger(), "%s", close_error.c_str());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
