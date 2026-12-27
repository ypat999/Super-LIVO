#ifndef PAPER_PORTS_FL2_RS_DIAGNOSTICS_H_
#define PAPER_PORTS_FL2_RS_DIAGNOSTICS_H_

#include "rs_trajectory.h"

#include <fstream>
#include <string>

namespace paper_ports {
namespace fl2 {

// One CSV row per processed VIO frame when diagnostics are enabled.  The
// writer opens lazily, keeps no frame buffer and flushes once per frame.
struct RsAugStats {
  int clones = 0;
  int lio_active = 0;
  const char *lidar_coupling = "none";
  unsigned long long vio_joint_updates = 0;
  unsigned long long vio_joint_rejections = 0;
  unsigned long long nonzero_knot_rows = 0;
  unsigned long long photometric_residuals = 0;
  unsigned long long reference_warp_rows = 0;
  unsigned long long lio_joint_updates = 0;
  unsigned long long lio_base_only_rows = 0;
  unsigned long long lio_row_coupled_rows = 0;
  unsigned long long lio_nonzero_knot_rows = 0;
  unsigned long long lio_out_of_window_rows = 0;
  double lio_clone_dx_norm = 0.0;
  double lio_cross_cov_delta = 0.0;
  double lio_inverse_condition = 1.0;
  double vio_td_gradient = 0.0;
  double vio_td_jac_sq = 0.0;
  double vio_td_step = 0.0;
  std::string reason;
};

class RsFrameLogger {
 public:
  RsFrameLogger() = default;
  ~RsFrameLogger();

  bool open(const std::string &directory, std::string *error);
  void writeHeader();
  void writeFrame(long frame_id, double image_time, double exposure_start,
                  double exposure_end, const Trajectory &trajectory,
                  const FrameRsStats &projection, const FrameRsStats &residual,
                  int outer_iterations, int accepted_iterations,
                  double mean_photo_residual, double pose_correction_norm,
                  int map_created, int map_candidates, int features_created,
                  int color_projected, int color_rejected, int configured_kmax,
                  double query_ms, double update_ms, double map_ms,
                  double color_ms, bool augmented_requested,
                  bool augmented_active, const RsAugStats &aug = RsAugStats());
  void flush();
  bool enabled() const { return enabled_; }
  const std::string &path() const { return path_; }

 private:
  std::ofstream stream_;
  std::string path_;
  bool enabled_ = false;
  bool header_written_ = false;
};

}  // namespace fl2
}  // namespace paper_ports

#endif
