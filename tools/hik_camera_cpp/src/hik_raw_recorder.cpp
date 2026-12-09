// Standalone full-frame raw recorder for Hikrobot MV-CB013-A0UC-S.
// No ROS, OpenCV, DDS, debayering, encoding or algorithm workload.
//
// File format: repeated [64-byte FrameHeader][payload_bytes raw BayerGB8].
// All integer fields are little-endian on the supported x86_64/aarch64 hosts.
// The output file is opened with O_EXCL unless --overwrite is supplied.
//
// Example:
//   hik_raw_recorder --output /data/cam_000.slvraw --duration 600
//   hik_raw_recorder --output /data/cam_000.slvraw --duration 0  # until SIGINT
//
// The capture thread only copies SDK frames into preallocated buffers and
// returns them immediately. A normal-priority writer thread performs disk I/O.
// If the free pool is empty, new frames are counted and rejected instead of
// blocking inside MV_CC_GetImageBuffer()/FreeImageBuffer().

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <condition_variable>
#include <mutex>
#include <sched.h>
#include <string>
#include <sys/resource.h>
#include <thread>
#include <vector>
#include <unistd.h>

#include "MvCameraControl.h"

namespace {

using Clock = std::chrono::steady_clock;

std::atomic<bool> g_stop{false};

void onSignal(int) { g_stop.store(true, std::memory_order_relaxed); }

double nowSec() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

uint64_t monotonicNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return uint64_t(ts.tv_sec) * 1000000000ULL + uint64_t(ts.tv_nsec);
}

std::string rcHex(int rc) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "0x%08x", static_cast<unsigned>(rc));
  return buf;
}

#pragma pack(push, 1)
struct FrameHeader {
  char magic[8];           // "SLVRAW01"
  uint32_t header_bytes;   // 64
  uint32_t width;
  uint32_t height;
  uint32_t step;
  uint32_t encoding;       // 0 = BayerGB8/CFA
  uint32_t payload_bytes;
  uint32_t frame_num;      // SDK frame number; may restart after USB recovery
  uint32_t lost_packet;    // SDK nLostPacket for this frame
  uint64_t dev_ticks;      // 100 MHz device timestamp
  uint64_t host_ns;        // CLOCK_MONOTONIC at frame arrival
  uint64_t sequence;       // acquired-frame counter; gaps indicate submit rejection
};
#pragma pack(pop)
static_assert(sizeof(FrameHeader) == 64, "FrameHeader must be exactly 64 bytes");

struct Frame {
  FrameHeader header{};
  std::vector<uint8_t> pixels;
};

struct Options {
  double duration = 120.0;  // recording duration; 0 = until SIGINT/SIGTERM
  double warmup = 5.0;
  double exposure_us = 9900.0;
  double gain = 0.0;
  double expected_period_ms = 100.0;
  bool free_run = false;
  double fps = 60.0;
  unsigned record_stride = 1;
  unsigned nodes = 100;
  unsigned buffers = 512;  // about 672 MiB at 1280x1024
  unsigned rt_priority = 50;
  unsigned binning = 1;
  unsigned width = 0;   // 0 = full sensor width divided by binning
  unsigned height = 0;  // 0 = full sensor height divided by binning
  unsigned dec_h = 1;
  unsigned dec_v = 1;
  unsigned sensor_bandwidth = 5;  // 5=3 Gbps; 3=2 Gbps; 1=1 Gbps on this camera
  unsigned transfer_ways = 0;
  unsigned transfer_size = 0;
  bool overwrite = false;
  std::string output;
  std::string meta_csv;
};

struct MetaRow {
  double t_rel;
  uint64_t dev_ticks;
  uint32_t frame_num;
  uint32_t lost_packet;
  uint32_t payload_bytes;
  uint64_t sequence;
};

class RawWriter {
 public:
  RawWriter(std::vector<Frame>& pool, std::string path, bool overwrite)
      : pool_(pool), path_(std::move(path)), overwrite_(overwrite) {
    free_.reserve(pool.size());
    for (auto& frame : pool) free_.push_back(&frame);
  }

  ~RawWriter() { finish(); }

  bool start() {
    int flags = O_WRONLY | O_CLOEXEC;
    flags |= overwrite_ ? O_TRUNC : O_EXCL;
    fd_ = open(path_.c_str(), flags | O_CREAT, 0644);
    if (fd_ < 0) {
      std::perror(("open " + path_).c_str());
      return false;
    }
    writer_ = std::thread([this] { writeLoop(); });
    return true;
  }

  // Called by the capture thread. Never waits for disk I/O.
  bool submit(const MV_FRAME_OUT& src, uint64_t sequence) {
    const MV_FRAME_OUT_INFO_EX& info = src.stFrameInfo;
    if (info.enPixelType != PixelType_Gvsp_BayerGB8 ||
        info.nFrameLen == 0 || info.nFrameLen != max_payload_) {
      ++rejected_;
      return false;
    }

    Frame* frame = nullptr;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (free_.empty()) {
        ++pool_dropped_;
        return false;
      }
      frame = free_.back();
      free_.pop_back();
    }

    std::memcpy(frame->pixels.data(), src.pBufAddr, info.nFrameLen);

    FrameHeader header{};
    std::memcpy(header.magic, "SLVRAW01", 8);
    header.header_bytes = sizeof(header);
    header.width = info.nWidth;
    header.height = info.nHeight;
    header.step = info.nWidth;
    header.encoding = 0;
    header.payload_bytes = info.nFrameLen;
    header.frame_num = info.nFrameNum;
    header.lost_packet = info.nLostPacket;
    header.dev_ticks =
        (uint64_t(info.nDevTimeStampHigh) << 32) | info.nDevTimeStampLow;
    header.host_ns = monotonicNs();
    header.sequence = sequence;
    frame->header = header;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      ready_.push_back(frame);
    }
    cv_ready_.notify_one();
    return true;
  }

  void finish() {
    bool expected = false;
    if (!finished_.compare_exchange_strong(expected, true)) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    cv_ready_.notify_all();
    if (writer_.joinable()) writer_.join();
    if (fd_ >= 0) {
      if (!failed_) fsync(fd_);
      close(fd_);
      fd_ = -1;
    }
  }

  void setMaxPayload(size_t bytes) { max_payload_ = bytes; }
  uint64_t written() const { return written_.load(); }
  uint64_t bytes() const { return bytes_.load(); }
  uint64_t poolDropped() const { return pool_dropped_.load(); }
  uint64_t rejected() const { return rejected_.load(); }
  uint64_t writeErrors() const { return write_errors_.load(); }
  bool failed() const { return failed_.load(); }

  size_t queueDepth() {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_.size();
  }

 private:
  bool writeAll(const void* data, size_t size) {
    const auto* p = static_cast<const uint8_t*>(data);
    while (size > 0) {
      ssize_t n = ::write(fd_, p, size);
      if (n > 0) {
        p += n;
        size -= static_cast<size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR) continue;
      const int err = errno;
      std::fprintf(stderr, "raw write failed: %s (errno=%d)\n",
                   std::strerror(err), err);
      ++write_errors_;
      failed_ = true;
      g_stop.store(true, std::memory_order_relaxed);
      return false;
    }
    return true;
  }

  void writeLoop() {
    // A pthread created by the FIFO capture thread inherits RT scheduling.
    // Disk writes must not compete with URB/capture work at the same priority.
    sched_param normal{};
    if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal) != 0)
      perror("writer pthread_setschedparam");
    if (setpriority(PRIO_PROCESS, 0, 5) != 0) perror("writer setpriority");

    for (;;) {
      Frame* frame = nullptr;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_ready_.wait(lock, [&] { return stop_ || !ready_.empty(); });
        if (ready_.empty()) {
          if (stop_) return;
          continue;
        }
        frame = ready_.front();
        ready_.pop_front();
      }

      if (!failed_ && writeAll(&frame->header, sizeof(frame->header)) &&
          writeAll(frame->pixels.data(), frame->header.payload_bytes)) {
        ++written_;
        bytes_ += sizeof(frame->header) + frame->header.payload_bytes;
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
        free_.push_back(frame);
      }
    }
  }

  std::vector<Frame>& pool_;
  std::string path_;
  bool overwrite_ = false;
  size_t max_payload_ = 0;
  int fd_ = -1;
  std::thread writer_;
  std::mutex mutex_;
  std::condition_variable cv_ready_;
  std::vector<Frame*> free_;
  std::deque<Frame*> ready_;
  bool stop_ = false;
  std::atomic<bool> finished_{false};
  std::atomic<bool> failed_{false};
  std::atomic<uint64_t> written_{0};
  std::atomic<uint64_t> bytes_{0};
  std::atomic<uint64_t> pool_dropped_{0};
  std::atomic<uint64_t> rejected_{0};
  std::atomic<uint64_t> write_errors_{0};
};

bool parseOptions(int argc, char** argv, Options& o) {
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", key.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (key == "--duration") o.duration = std::stod(next());
    else if (key == "--warmup") o.warmup = std::stod(next());
    else if (key == "--exposure-us") o.exposure_us = std::stod(next());
    else if (key == "--gain") o.gain = std::stod(next());
    else if (key == "--expected-period-ms") o.expected_period_ms = std::stod(next());
    else if (key == "--free-run") o.free_run = true;
    else if (key == "--fps") o.fps = std::stod(next());
    else if (key == "--record-stride") o.record_stride = std::stoul(next());
    else if (key == "--nodes") o.nodes = std::stoul(next());
    else if (key == "--buffers") o.buffers = std::stoul(next());
    else if (key == "--rt-priority") o.rt_priority = std::stoul(next());
    else if (key == "--bin") o.binning = std::stoul(next());
    else if (key == "--width") o.width = std::stoul(next());
    else if (key == "--height") o.height = std::stoul(next());
    else if (key == "--dec-h") o.dec_h = std::stoul(next());
    else if (key == "--dec-v") o.dec_v = std::stoul(next());
    else if (key == "--sensor-bandwidth") o.sensor_bandwidth = std::stoul(next());
    else if (key == "--transfer-ways") o.transfer_ways = std::stoul(next());
    else if (key == "--transfer-size") o.transfer_size = std::stoul(next());
    else if (key == "--output") o.output = next();
    else if (key == "--meta-csv") o.meta_csv = next();
    else if (key == "--overwrite") o.overwrite = true;
    else if (key == "--help" || key == "-h") {
      std::printf("Usage: %s --output FILE.slvraw [options]\n", argv[0]);
      std::printf("  --duration SEC       recording seconds, 0=until signal (default 120)\n"
                  "  --warmup SEC         acquisition warm-up before recording (default 5)\n"
                  "  --bin N              1/2/4 same-color binning (default 1)\n"
                  "  --width/--height     explicit ROI (default full size divided by --bin)\n"
                  "  --dec-h/--dec-v      camera decimation (default 1)\n"
                  "  --sensor-bandwidth N 5=3Gbps, 3=2Gbps, 1=1Gbps (default 5)\n"
                  "  --free-run           internal acquisition instead of Line2 trigger\n"
                  "  --fps N              free-run target fps (default 60)\n"
                  "  --record-stride N    write one of every N acquired frames (default 1)\n"
                  "  --nodes N            SDK image node count (default 100)\n"
                  "  --buffers N          preallocated writer pool (default 512)\n"
                  "  --rt-priority N      capture SCHED_FIFO priority, 0=off (default 50)\n"
                  "  --overwrite          replace an existing output file\n");
      return false;
    } else {
      std::fprintf(stderr, "unknown option: %s\n", key.c_str());
      return false;
    }
  }
  if (o.output.empty()) {
    std::fprintf(stderr, "--output is required\n");
    return false;
  }
  if (o.binning != 1 && o.binning != 2 && o.binning != 4) {
    std::fprintf(stderr, "--bin must be 1, 2 or 4\n");
    return false;
  }
  if (o.width == 0) o.width = 1280 / o.binning;
  if (o.height == 0) o.height = 1024 / o.binning;
  if (o.duration < 0 || o.warmup < 0 || o.expected_period_ms <= 0 ||
      o.fps <= 0 || o.record_stride == 0 || o.nodes == 0 || o.buffers < 2) {
    std::fprintf(stderr, "invalid numeric option\n");
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  if (!parseOptions(argc, argv, o)) return 2;
  if (o.free_run && o.expected_period_ms == 100.0)
    o.expected_period_ms = 1000.0 / o.fps;

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  if (o.rt_priority > 0) {
    sched_param param{};
    param.sched_priority = static_cast<int>(o.rt_priority);
    if (sched_setscheduler(0, SCHED_FIFO, &param) != 0) perror("sched_setscheduler");
  }

  MV_CC_DEVICE_INFO_LIST devices{};
  int rc = MV_CC_EnumDevices(MV_USB_DEVICE, &devices);
  if (rc != MV_OK || devices.nDeviceNum == 0) {
    std::fprintf(stderr, "no USB camera found: %s, count=%u\n",
                 rcHex(rc).c_str(), devices.nDeviceNum);
    return 1;
  }

  void* camera = nullptr;
  rc = MV_CC_CreateHandle(&camera, devices.pDeviceInfo[0]);
  if (rc != MV_OK) {
    std::fprintf(stderr, "MV_CC_CreateHandle: %s\n", rcHex(rc).c_str());
    return 1;
  }
  rc = MV_CC_OpenDevice(camera);
  if (rc != MV_OK) {
    std::fprintf(stderr, "MV_CC_OpenDevice: %s\n", rcHex(rc).c_str());
    MV_CC_DestroyHandle(camera);
    return 1;
  }

  auto setEnum = [&](const char* name, unsigned value, bool required = true) {
    rc = MV_CC_SetEnumValue(camera, name, value);
    std::printf("set %s=%u -> %s\n", name, value, rcHex(rc).c_str());
    if (required && rc != MV_OK) return false;
    return true;
  };
  auto setBool = [&](const char* name, bool value) {
    rc = MV_CC_SetBoolValue(camera, name, value);
    std::printf("set %s=%s -> %s\n", name, value ? "true" : "false", rcHex(rc).c_str());
  };

  bool config_ok = true;
  config_ok &= setEnum("AcquisitionMode", MV_ACQ_MODE_CONTINUOUS);
  config_ok &= setEnum("TriggerMode", o.free_run ? MV_TRIGGER_MODE_OFF : MV_TRIGGER_MODE_ON);
  if (!o.free_run) {
    config_ok &= setEnum("TriggerSource", MV_TRIGGER_SOURCE_LINE2);
    config_ok &= setEnum("TriggerActivation", 0);  // rising edge
  }
  config_ok &= setEnum("PixelFormat", PixelType_Gvsp_BayerGB8);
  config_ok &= setEnum("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  config_ok &= setEnum("GainAuto", MV_GAIN_MODE_OFF);
  config_ok &= setEnum("DeviceSensorThroughputLimit", o.sensor_bandwidth);
  MV_CC_SetFloatValue(camera, "Gain", static_cast<float>(o.gain));
  rc = MV_CC_SetFloatValue(camera, "ExposureTime", static_cast<float>(o.exposure_us));
  std::printf("set ExposureTime=%.1f -> %s\n", o.exposure_us, rcHex(rc).c_str());
  config_ok &= rc == MV_OK;
  setBool("AcquisitionFrameRateEnable", o.free_run);
  if (o.free_run) {
    rc = MV_CC_SetFloatValue(camera, "AcquisitionFrameRate", static_cast<float>(o.fps));
    std::printf("set AcquisitionFrameRate=%.3f -> %s\n", o.fps, rcHex(rc).c_str());
    config_ok &= rc == MV_OK;
  }
  setBool("ChunkModeActive", false);
  setBool("TriggerCacheEnable", false);
  rc = MV_CC_SetFloatValue(camera, "TriggerDelay", 0.0F);
  std::printf("set TriggerDelay=0 -> %s\n", rcHex(rc).c_str());
  // Do not let a previous decimation/ROI run silently persist.
  MV_CC_SetIntValue(camera, "OffsetX", 0);
  MV_CC_SetIntValue(camera, "OffsetY", 0);
  MV_CC_SetEnumValue(camera, "BinningHorizontal", 1);
  MV_CC_SetEnumValue(camera, "BinningVertical", 1);
  MV_CC_SetIntValue(camera, "Width", 1280);
  MV_CC_SetIntValue(camera, "Height", 1024);
  config_ok &= setEnum("BinningHorizontal", o.binning);
  config_ok &= setEnum("BinningVertical", o.binning);
  // In 2x2 binning the camera may make decimation nodes unavailable.  Writing
  // their default value 1 is only a stale-ROI reset; an explicit non-1 request
  // must still fail if the camera cannot honor it.
  config_ok &= setEnum("DecimationHorizontal", o.dec_h, o.dec_h != 1);
  config_ok &= setEnum("DecimationVertical", o.dec_v, o.dec_v != 1);
  MV_CC_SetIntValue(camera, "OffsetX", 0);
  MV_CC_SetIntValue(camera, "OffsetY", 0);
  rc = MV_CC_SetIntValue(camera, "Width", o.width);
  std::printf("set Width=%u -> %s\n", o.width, rcHex(rc).c_str());
  config_ok &= rc == MV_OK;
  rc = MV_CC_SetIntValue(camera, "Height", o.height);
  std::printf("set Height=%u -> %s\n", o.height, rcHex(rc).c_str());
  config_ok &= rc == MV_OK;
  if (!config_ok) {
    std::fprintf(stderr, "camera configuration failed; refusing to record\n");
    MV_CC_CloseDevice(camera);
    MV_CC_DestroyHandle(camera);
    return 1;
  }

  if (o.transfer_ways) {
    rc = MV_USB_SetTransferWays(camera, o.transfer_ways);
    std::printf("set TransferWays=%u -> %s\n", o.transfer_ways, rcHex(rc).c_str());
  }
  if (o.transfer_size) {
    rc = MV_USB_SetTransferSize(camera, o.transfer_size);
    std::printf("set TransferSize=%u -> %s\n", o.transfer_size, rcHex(rc).c_str());
  }
  rc = MV_CC_SetImageNodeNum(camera, o.nodes);
  std::printf("set ImageNodeNum=%u -> %s\n", o.nodes, rcHex(rc).c_str());
  if (rc != MV_OK) {
    std::fprintf(stderr,
                 "ImageNodeNum allocation failed; check usbfs_memory_mb; refusing to record\n");
    MV_CC_CloseDevice(camera);
    MV_CC_DestroyHandle(camera);
    return 1;
  }
  rc = MV_CC_SetGrabStrategy(camera, MV_GrabStrategy_OneByOne);
  std::printf("set GrabStrategy=OneByOne -> %s\n", rcHex(rc).c_str());

  MVCC_INTVALUE width{}, height{}, payload{};
  MV_CC_GetIntValue(camera, "Width", &width);
  MV_CC_GetIntValue(camera, "Height", &height);
  MV_CC_GetIntValue(camera, "PayloadSize", &payload);
  std::printf("actual width=%u height=%u payload=%u\n",
              width.nCurValue, height.nCurValue, payload.nCurValue);
  if (width.nCurValue != o.width || height.nCurValue != o.height ||
      payload.nCurValue != o.width * o.height) {
    std::fprintf(stderr,
                 "unexpected image geometry/payload; compact BayerGB8 requires %u bytes; "
                 "refusing to record\n", o.width * o.height);
    MV_CC_CloseDevice(camera);
    MV_CC_DestroyHandle(camera);
    return 1;
  }

  std::vector<Frame> pool(o.buffers);
  for (auto& frame : pool) {
    frame.pixels.resize(payload.nCurValue);
    std::memset(frame.pixels.data(), 0, frame.pixels.size());
  }
  RawWriter writer(pool, o.output, o.overwrite);
  writer.setMaxPayload(payload.nCurValue);
  if (!writer.start()) {
    MV_CC_CloseDevice(camera);
    MV_CC_DestroyHandle(camera);
    return 1;
  }

  rc = MV_CC_StartGrabbing(camera);
  if (rc != MV_OK) {
    std::fprintf(stderr, "MV_CC_StartGrabbing: %s\n", rcHex(rc).c_str());
    writer.finish();
    MV_CC_CloseDevice(camera);
    MV_CC_DestroyHandle(camera);
    return 1;
  }

  const double grab_start = nowSec();
  const double record_at = grab_start + o.warmup;
  const double stop_at = o.duration > 0 ? record_at + o.duration : 0.0;
  double record_start = 0.0;
  double last_progress = grab_start;
  bool recording = false;
  uint64_t total_acquired = 0;
  uint64_t acquired = 0;
  uint64_t selected = 0;
  uint64_t submitted = 0;
  uint64_t timeouts = 0;
  uint64_t other_errors = 0;
  uint64_t gaps = 0;
  uint64_t missing_estimated = 0;
  uint64_t dev_resets = 0;
  uint64_t last_dev = 0;
  std::vector<MetaRow> meta;
  const double expected_rate = o.free_run ? o.fps : 10.0;
  const size_t meta_capacity = static_cast<size_t>(
      o.duration > 0 ? o.duration * expected_rate * 1.2 + 256 : 65536);
  meta.reserve(meta_capacity);
  uint64_t meta_dropped = 0;

  std::printf("START warmup=%.1fs duration=%.1fs output=%s\n",
              o.warmup, o.duration, o.output.c_str());
  std::fflush(stdout);

  while (!g_stop.load(std::memory_order_relaxed)) {
    const double t = nowSec();
    if (stop_at > 0 && t >= stop_at) break;

    MV_FRAME_OUT frame{};
    rc = MV_CC_GetImageBuffer(camera, &frame, 1000);
    if (rc != MV_OK) {
      if (rc == static_cast<int>(MV_E_NODATA)) ++timeouts;
      else ++other_errors;
      std::printf("GET_ERROR t=%.3f rc=%s timeouts=%" PRIu64 "\n",
                  t - grab_start, rcHex(rc).c_str(), timeouts);
      std::fflush(stdout);
      continue;
    }

    ++total_acquired;
    const double arrival = nowSec();
    if (!recording && arrival >= record_at) {
      recording = true;
      record_start = arrival;
      last_dev = 0;
      std::printf("RECORD_START wall=%.3f total_acquired=%" PRIu64 "\n",
                  record_start - grab_start, total_acquired);
    }

    if (recording) {
      ++acquired;
      const MV_FRAME_OUT_INFO_EX& info = frame.stFrameInfo;
      const uint64_t dev =
          (uint64_t(info.nDevTimeStampHigh) << 32) | info.nDevTimeStampLow;
      if (last_dev != 0) {
        if (dev < last_dev) {
          ++dev_resets;
        } else {
          const double dt_ms = double(dev - last_dev) * 1e-5;  // 100 MHz ticks
          if (dt_ms > o.expected_period_ms * 1.5) {
            const uint64_t intervals =
                std::max<int64_t>(1, std::llround(dt_ms / o.expected_period_ms));
            const uint64_t missing = intervals - 1;
            ++gaps;
            missing_estimated += missing;
            std::printf("DEV_GAP t=%.3f dt_ms=%.1f missing~%" PRIu64
                        " frame_num=%u\n",
                        arrival - record_start, dt_ms, missing, info.nFrameNum);
          }
        }
      }
      last_dev = dev;

      if ((acquired - 1) % o.record_stride == 0) {
        ++selected;
        if (writer.submit(frame, acquired)) ++submitted;
      }
      if (!o.meta_csv.empty()) {
        if (meta.size() < meta_capacity) {
          meta.push_back({arrival - record_start, dev, info.nFrameNum,
                          info.nLostPacket, info.nFrameLen, acquired});
        } else {
          ++meta_dropped;
        }
      }
    }
    MV_CC_FreeImageBuffer(camera, &frame);

    if (arrival - last_progress >= 10.0) {
      std::printf("PROGRESS record_acquired=%" PRIu64
                  " selected=%" PRIu64 " written=%" PRIu64
                  " pool_drop=%" PRIu64 " rejected=%" PRIu64 " queue=%zu"
                  " gaps=%" PRIu64 " missing~%" PRIu64 " MiB=%.1f\n",
                  acquired, selected, writer.written(), writer.poolDropped(),
                  writer.rejected(), writer.queueDepth(), gaps,
                  missing_estimated, writer.bytes() / 1048576.0);
      std::fflush(stdout);
      last_progress = arrival;
    }
  }

  MV_CC_StopGrabbing(camera);
  writer.finish();

  MV_MATCH_INFO_USB_DETECT usb{};
  MV_ALL_MATCH_INFO match{};
  match.nType = MV_MATCH_TYPE_USB_DETECT;
  match.pInfo = &usb;
  match.nInfoSize = sizeof(usb);
  if (MV_CC_GetAllMatchInfo(camera, &match) == MV_OK) {
    std::printf("USB received=%u error_frames=%u bytes=%" PRId64 "\n",
                usb.nReceivedFrameCount, usb.nErrorFrameCount,
                usb.nReceiveDataSize);
  }
  std::printf("STOP total_acquired=%" PRIu64 " record_acquired=%" PRIu64
              " selected=%" PRIu64 " submitted=%" PRIu64 " written=%" PRIu64
              " pool_drop=%" PRIu64 " rejected=%" PRIu64
              " write_errors=%" PRIu64 " timeouts=%" PRIu64
              " other_errors=%" PRIu64 " gaps=%" PRIu64
              " missing~%" PRIu64 " dev_resets=%" PRIu64
              " meta_dropped=%" PRIu64 " bytes=%" PRIu64 "\n",
              total_acquired, acquired, selected, submitted, writer.written(),
              writer.poolDropped(), writer.rejected(), writer.writeErrors(),
              timeouts, other_errors, gaps, missing_estimated, dev_resets,
              meta_dropped, writer.bytes());

  if (!o.meta_csv.empty()) {
    FILE* csv = std::fopen(o.meta_csv.c_str(), "w");
    if (csv) {
      std::fprintf(csv, "t_rel,dev_ticks,frame_num,lost_packet,payload_bytes,sequence\n");
      for (const auto& row : meta) {
        std::fprintf(csv, "%.9f,%" PRIu64 ",%u,%u,%u,%" PRIu64 "\n",
                      row.t_rel, row.dev_ticks, row.frame_num, row.lost_packet,
                      row.payload_bytes, row.sequence);
      }
      std::fclose(csv);
    } else {
      std::perror("open meta csv");
    }
  }

  MV_CC_CloseDevice(camera);
  MV_CC_DestroyHandle(camera);

  if (writer.writeErrors() != 0 || writer.failed()) return 2;
  if (writer.poolDropped() != 0 || writer.rejected() != 0) return 3;
  // The file may be internally complete while the camera/USB stream had gaps.
  if (gaps != 0 || dev_resets != 0) return 4;
  return 0;
}
