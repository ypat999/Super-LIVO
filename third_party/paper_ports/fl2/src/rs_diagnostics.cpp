#include "rs_diagnostics.h"

#include <chrono>
#include <iomanip>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace paper_ports {
namespace fl2 {
namespace {

void ensureDirectory(const std::string &path) {
  if (path.empty()) return;
  std::string current;
  if (path.rfind('/', 0) == 0) current = "/";
  size_t start = current.empty() ? 0 : 1;
  while (start <= path.size()) {
    const size_t slash = path.find('/', start);
    const size_t end = slash == std::string::npos ? path.size() : slash;
    if (end > start) {
      if (!current.empty() && current.back() != '/') current.push_back('/');
      current.append(path, start, end - start);
      ::mkdir(current.c_str(), 0755);
    }
    if (slash == std::string::npos) break;
    start = slash + 1;
  }
}

const char *bool01(bool value) { return value ? "1" : "0"; }

std::string csvField(const std::string &value) {
  std::string escaped = value;
  for (size_t pos = 0; (pos = escaped.find('"', pos)) != std::string::npos;
       pos += 2) {
    escaped.insert(pos, 1, '"');
  }
  return "\"" + escaped + "\"";
}

}  // namespace

RsFrameLogger::~RsFrameLogger() { flush(); }

bool RsFrameLogger::open(const std::string &directory, std::string *error) {
  if (directory.empty()) {
    if (error) *error = "diagnostic directory is empty";
    return false;
  }
  ensureDirectory(directory);
  path_ = directory;
  if (!path_.empty() && path_.back() != '/') path_.push_back('/');
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const auto us = std::chrono::duration_cast<std::chrono::microseconds>(now).count();
  path_ += "fl2_rs_frame_" + std::to_string(static_cast<long long>(us)) +
           "_" + std::to_string(static_cast<long long>(::getpid())) + ".csv";
  stream_.open(path_, std::ios::out | std::ios::trunc);
  if (!stream_) {
    if (error) *error = "cannot open " + path_;
    enabled_ = false;
    return false;
  }
  enabled_ = true;
  if (stream_.tellp() == 0) writeHeader();
  return true;
}

void RsFrameLogger::writeHeader() {
  if (header_written_ || !stream_) return;
  stream_ << "frame_id,image_time,t_start,t_end,knots,intervals,kmax,requested_intervals,"
             "budget_capped,dt_limit_s,outer_iterations,accepted_iterations,"
             "projection_calls,projection_iterations,projection_max_iter,"
             "projection_converged,rejected_outside,rejected_behind,"
             "rejected_nonfinite,rejected_nonconverged,rejected_invalid,"
             "residual_calls,residual_iterations,residual_converged,"
             "residual_rejected_outside,residual_rejected_behind,"
             "residual_rejected_nonconverged,segment_counts,"
             "mean_photo_residual,pose_correction_norm,map_created,"
             "map_candidates,features_created,color_projected,color_rejected,"
             "query_ms,update_ms,map_ms,color_ms,augmented_requested,"
             "augmented_active,trajectory_model,status,clones,lio_active,"
             "lidar_clone_coupling,vio_joint_updates,vio_joint_rejections,"
             "nonzero_knot_rows,photometric_residuals,reference_warp_rows,"
             "lio_joint_updates,lio_base_only_rows,lio_row_coupled_rows,"
             "lio_nonzero_knot_rows,lio_out_of_window_rows,lio_clone_dx_norm,"
             "lio_cross_cov_delta,lio_inverse_condition,vio_td_gradient,"
             "vio_td_jac_sq,vio_td_step,augmented_reason\n";
  header_written_ = true;
}

void RsFrameLogger::writeFrame(
    long frame_id, double image_time, double exposure_start, double exposure_end,
    const Trajectory &trajectory, const FrameRsStats &projection,
    const FrameRsStats &residual, int outer_iterations, int accepted_iterations,
    double mean_photo_residual, double pose_correction_norm, int map_created,
    int map_candidates, int features_created, int color_projected,
    int color_rejected, int configured_kmax, double query_ms, double update_ms,
    double map_ms, double color_ms, bool augmented_requested,
    bool augmented_active, const RsAugStats &aug) {
  if (!enabled_) return;
  if (!header_written_) writeHeader();
  std::ostringstream segments;
  for (int i = 0; i < trajectory.intervals() && i < kHardMaxIntervals; ++i) {
    if (i) segments << ';';
    segments << projection.segment_usage[i] + residual.segment_usage[i];
  }
  stream_ << std::fixed << std::setprecision(9)
          << frame_id << ',' << image_time << ',' << exposure_start << ','
          << exposure_end << ',' << trajectory.knots.size() << ','
          << trajectory.intervals() << ',' << configured_kmax << ','
          << trajectory.build_stats.requested_intervals << ','
          << bool01(trajectory.build_stats.budget_capped) << ','
          << trajectory.build_stats.dt_limit_sec << ',' << outer_iterations << ','
          << accepted_iterations << ',' << projection.projection_calls << ','
          << projection.projection_iterations << ',' << projection.max_iterations_observed << ','
          << projection.converged << ',' << projection.rejected_outside << ','
          << projection.rejected_behind << ',' << projection.rejected_nonfinite << ','
          << projection.rejected_nonconverged << ',' << projection.rejected_invalid << ','
          << residual.projection_calls << ',' << residual.projection_iterations << ','
          << residual.converged << ',' << residual.rejected_outside << ','
          << residual.rejected_behind << ',' << residual.rejected_nonconverged << ','
          << '"' << segments.str() << '"' << ',' << mean_photo_residual << ','
          << pose_correction_norm << ',' << map_created << ',' << map_candidates << ','
          << features_created << ',' << color_projected << ',' << color_rejected << ','
          << query_ms << ',' << update_ms << ',' << map_ms << ',' << color_ms << ','
          << bool01(augmented_requested) << ',' << bool01(augmented_active) << ','
          << (augmented_active ? "imu_integrated_clones"
                               : "local_constant_motion_nominal")
          << ',' << (augmented_active ? "joint_base_clone"
                                      : "no_cross_covariance")
          << ',' << aug.clones << ',' << aug.lio_active << ','
          << csvField(aug.lidar_coupling) << ',' << aug.vio_joint_updates << ','
          << aug.vio_joint_rejections << ',' << aug.nonzero_knot_rows << ','
          << aug.photometric_residuals << ',' << aug.reference_warp_rows << ','
          << aug.lio_joint_updates << ',' << aug.lio_base_only_rows << ','
          << aug.lio_row_coupled_rows << ',' << aug.lio_nonzero_knot_rows << ','
          << aug.lio_out_of_window_rows << ',' << aug.lio_clone_dx_norm << ','
          << aug.lio_cross_cov_delta << ',' << std::scientific
          << std::setprecision(6) << aug.lio_inverse_condition << std::fixed
          << std::setprecision(9) << ','
          << aug.vio_td_gradient << ',' << aug.vio_td_jac_sq << ','
          << aug.vio_td_step << ','
          << csvField(aug.reason) << '\n';
  flush();
}

void RsFrameLogger::flush() {
  if (stream_) stream_.flush();
}

}  // namespace fl2
}  // namespace paper_ports
