#include "fast_livo_split/state_stage_recorder.hpp"

#include <chrono>
#include <iomanip>
#include <sstream>

namespace fast_livo_split {

StateStageRecorder::StateStageRecorder(size_t capacity)
    : ring_(capacity == 0 ? 1 : capacity) {}

void StateStageRecorder::record(StateStageSample sample) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (size_ == ring_.size()) ++dropped_;
  ring_[next_] = std::move(sample);
  next_ = (next_ + 1) % ring_.size();
  size_ = std::min(size_ + 1, ring_.size());
}

size_t StateStageRecorder::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return size_;
}

uint64_t StateStageRecorder::dropped() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_;
}

bool StateStageRecorder::flushCsv(const std::string& path, std::string* error) {
  std::vector<StateStageSample> samples;
  uint64_t dropped = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    samples.reserve(size_);
    if (size_ < ring_.size()) {
      for (size_t i = 0; i < size_; ++i) samples.push_back(ring_[i]);
    } else {
      for (size_t k = 0; k < ring_.size(); ++k) {
        samples.push_back(ring_[(next_ + k) % ring_.size()]);
      }
    }
    dropped = dropped_;
  }
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  if (!out) {
    if (error) *error = "cannot open " + path;
    return false;
  }
  out << std::setprecision(17)
      << "wall_time,event_time,sequence,stage,scan_mode,"
         "px,py,pz,qx,qy,qz,qw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,gx,gy,gz,"
         "P00,P11,P22,P33,P44,P55,scan_sequence,state_version,extra_a,extra_b,extra,valid\n";
  for (const auto& s : samples) {
    out << s.wall_time << ',' << s.event_time << ',' << s.sequence << ",\""
        << s.stage << "\",\"" << s.scan_mode << "\","
        << s.p[0] << ',' << s.p[1] << ',' << s.p[2] << ','
        << s.q[0] << ',' << s.q[1] << ',' << s.q[2] << ',' << s.q[3] << ','
        << s.v[0] << ',' << s.v[1] << ',' << s.v[2] << ','
        << s.bg[0] << ',' << s.bg[1] << ',' << s.bg[2] << ','
        << s.ba[0] << ',' << s.ba[1] << ',' << s.ba[2] << ','
        << s.g[0] << ',' << s.g[1] << ',' << s.g[2];
    for (double p : s.P_diag) out << ',' << p;
    out << ',' << s.scan_sequence << ',' << s.state_version << ','
        << s.extra_a << ',' << s.extra_b << ',' << s.extra << ',' << s.valid
        << '\n';
  }
  out << "# ring_dropped=" << dropped << "\n";
  out.close();
  if (!out) {
    if (error) *error = "write failed " + path;
    return false;
  }
  return true;
}

}  // namespace fast_livo_split
