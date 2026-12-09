#ifndef PAPER_PORTS_FL2_RS_DIAGNOSTICS_H_
#define PAPER_PORTS_FL2_RS_DIAGNOSTICS_H_

#include "rs_trajectory.h"

#include <fstream>
#include <string>

namespace paper_ports {
namespace fl2 {

// One CSV row per processed VIO frame when diagnostics are enabled.  The
// writer opens lazily, keeps no frame buffer and flushes once per frame.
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
                  bool augmented_active);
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
