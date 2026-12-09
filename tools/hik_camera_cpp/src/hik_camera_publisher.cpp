// Hikrobot MV-CB013-A0UC-S 的 C++ 采集发布节点（替代 python 版）。
// 行为对齐 hik_camera_publisher.py：BayerGB8 采集 → 软件 AE 闭环 → 合成 LUT
// （WB 微调 + Gamma）→ 饱和度提升 → 发布 sensor_msgs/Image (bgr8, reliable)。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cinttypes>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "MvCameraControl.h"
#include "hik_shm_image.hpp"

namespace {

constexpr int kPixelTypeBayerGB8 = PixelType_Gvsp_BayerGB8;

bool checkRet(int ret, const char* what, rclcpp::Logger logger) {
  if (ret != MV_OK) {
    RCLCPP_WARN(logger, "%s 失败: 0x%x", what, ret);
    return false;
  }
  return true;
}

class HikCameraPublisher : public rclcpp::Node {
 public:
  HikCameraPublisher() : rclcpp::Node("hik_camera_publisher") {
    topic_ = declare_parameter<std::string>("topic", "/left_camera/image");
    frame_id_ = declare_parameter<std::string>("frame_id", "left_camera");
    camera_index_ = declare_parameter<int>("camera_index", 0);
    use_trigger_ = declare_parameter<bool>("trigger", false);
    // 触发输入线：相机实测仅 Line2 / Line5 可作外部触发源（见 SDK 枚举探针）。
    // 默认 Line2 = 当前接线（触发板 10 Hz 接 Line2），保持原有行为不变。
    trigger_source_ = declare_parameter<std::string>("trigger_source", "Line2");
    binning_ = declare_parameter<int>("binning", 1);  // 1=full, 2=2x2 same-color sum
    if (binning_ != 1 && binning_ != 2 && binning_ != 4) {
      RCLCPP_WARN(get_logger(), "不支持的 binning=%d，回退 1", binning_);
      binning_ = 1;
    }
    exposure_us_ = declare_parameter<double>("exposure_us", 12000.0);
    exposure_min_us_ = declare_parameter<double>("exposure_min_us", 100.0);
    exposure_max_us_ = declare_parameter<double>("exposure_max_us", 3000.0);
    ae_mode_ = declare_parameter<std::string>("ae_mode", "software");
    ae_target_ = declare_parameter<double>("ae_target_mean", 110.0);
    ae_shutter_min_ = declare_parameter<double>("ae_shutter_min_us", 30.0);
    ae_shutter_max_ = declare_parameter<double>("ae_shutter_max_us", 9900.0);
    ae_gain_max_ = declare_parameter<double>("ae_gain_max_db", 16.0);
    ae_baseline_sec_ = declare_parameter<double>("ae_baseline_sec", 5.0);
    ae_damp_k_ = declare_parameter<double>("ae_damp_k", 0.6);
    ae_batch_frames_ = declare_parameter<int>("ae_batch_frames", 3);
    gamma_ = declare_parameter<double>("gamma", 1.5);
    wb_trim_ = declare_parameter<std::string>("wb_trim", "1.038,1.0,0.971");
    saturation_gain_ = declare_parameter<double>("saturation_gain", 1.6);
    auto_white_balance_ = declare_parameter<bool>("auto_white_balance", true);
    timeout_ms_ = declare_parameter<int>("timeout_ms", 1000);
    log_every_ = declare_parameter<int>("log_every", 50);
    max_fps_ = declare_parameter<double>("max_fps", 0.0);  // 0 = 不限速
    // 时间戳来源：true = 设备硬件曝光时间戳（去转换/传输抖动）；false = 旧行为 now()
    use_dev_stamp_ = declare_parameter<bool>("stamp_from_device", true);
    stamp_calib_frames_ = declare_parameter<int>("stamp_calib_frames", 40);

    // ---- 共享内存大图通道 ----
    // 大图走 /dev/shm，DDS 上只保留（可选的）标准 Image 供 rosbag / 兼容工具。
    shm_enable_ = declare_parameter<bool>("shm_enable", true);
    shm_name_ = declare_parameter<std::string>("shm_name", "/superlivo_cam_image");
    const int shm_slots = declare_parameter<int>("shm_slots", 8);
    const int shm_max_w = declare_parameter<int>("shm_max_width", 1280);
    const int shm_max_h = declare_parameter<int>("shm_max_height", 1024);
    shm_slots_ = static_cast<uint32_t>(shm_slots < 2 ? 2 : shm_slots);
    // 标准 Image 话题是否仍发布（默认关：省掉 3.9 MB 的 DDS 拷贝与反压）。
    publish_image_ = declare_parameter<bool>("publish_image", false);

    const uint64_t mw = static_cast<uint64_t>(shm_max_w < 1 ? 1 : shm_max_w);
    const uint64_t mh = static_cast<uint64_t>(shm_max_h < 1 ? 1 : shm_max_h);
    shm_max_image_bytes_ = mw * mh * 3ull;

    rclcpp::QoS qos(rclcpp::KeepLast(100));
    qos.reliability(rclcpp::ReliabilityPolicy::Reliable);
    pub_ = create_publisher<sensor_msgs::msg::Image>(topic_, qos);

    buildLut();
    shutter_us_ = exposure_us_;
  }

  ~HikCameraPublisher() override { close(); }

  bool open() {
    MV_CC_DEVICE_INFO_LIST list;
    std::memset(&list, 0, sizeof(list));
    if (!checkRet(MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &list), "EnumDevices",
                  get_logger())) {
      return false;
    }
    if (list.nDeviceNum == 0) {
      RCLCPP_ERROR(get_logger(), "未发现相机");
      return false;
    }
    if (camera_index_ < 0 || camera_index_ >= static_cast<int>(list.nDeviceNum)) {
      RCLCPP_ERROR(get_logger(), "camera_index=%d 越界（设备数 %u）", camera_index_,
                   list.nDeviceNum);
      return false;
    }
    if (!checkRet(MV_CC_CreateHandle(&cam_, list.pDeviceInfo[camera_index_]), "CreateHandle",
                  get_logger())) {
      return false;
    }
    if (!checkRet(MV_CC_OpenDevice(cam_), "OpenDevice", get_logger())) {
      return false;
    }

    // ---- 采集配置（与 python 版一致）----
    MV_CC_SetEnumValue(cam_, "AcquisitionMode", MV_ACQ_MODE_CONTINUOUS);
    MV_CC_SetEnumValue(cam_, "TriggerMode", use_trigger_ ? MV_TRIGGER_MODE_ON : MV_TRIGGER_MODE_OFF);
    if (use_trigger_) {
      unsigned src = MV_TRIGGER_SOURCE_LINE2;
      if (trigger_source_ == "Line5") src = MV_TRIGGER_SOURCE_LINE5;
      else if (trigger_source_ == "Software") src = MV_TRIGGER_SOURCE_SOFTWARE;
      else if (trigger_source_ != "Line2") {
        RCLCPP_WARN(get_logger(), "未知 trigger_source=%s，回退 Line2（相机仅支持 Line2/Line5）",
                    trigger_source_.c_str());
      }
      MV_CC_SetEnumValue(cam_, "TriggerSource", src);
      MV_CC_SetEnumValue(cam_, "TriggerActivation", 0);  // 0 = RisingEdge
    }
    checkRet(MV_CC_SetEnumValue(cam_, "PixelFormat", kPixelTypeBayerGB8), "SetPixelFormat",
             get_logger());
    // 先清除上一次 ROI/binning 的几何约束，再设置目标模式；否则从 720 行 ROI
    // 直接切到 binning=2 时，旧 Height 可能超过新模式的上限。
    MV_CC_SetIntValue(cam_, "OffsetX", 0);
    MV_CC_SetIntValue(cam_, "OffsetY", 0);
    MV_CC_SetEnumValue(cam_, "BinningHorizontal", 1);
    MV_CC_SetEnumValue(cam_, "BinningVertical", 1);
    MV_CC_SetIntValue(cam_, "Width", 1280);
    MV_CC_SetIntValue(cam_, "Height", 1024);
    if (!checkRet(MV_CC_SetEnumValue(cam_, "BinningHorizontal",
                                     static_cast<unsigned>(binning_)),
                  "SetBinningHorizontal", get_logger()) ||
        !checkRet(MV_CC_SetEnumValue(cam_, "BinningVertical",
                                     static_cast<unsigned>(binning_)),
                  "SetBinningVertical", get_logger())) {
      return false;
    }
    const unsigned expected_w = 1280U / static_cast<unsigned>(binning_);
    const unsigned expected_h = 1024U / static_cast<unsigned>(binning_);
    checkRet(MV_CC_SetIntValue(cam_, "Width", expected_w), "SetWidth", get_logger());
    checkRet(MV_CC_SetIntValue(cam_, "Height", expected_h), "SetHeight", get_logger());
    MVCC_INTVALUE actual_w{}, actual_h{};
    MV_CC_GetIntValue(cam_, "Width", &actual_w);
    MV_CC_GetIntValue(cam_, "Height", &actual_h);
    RCLCPP_INFO(get_logger(), "Binning=%d，实际图像 %ux%u", binning_,
                actual_w.nCurValue, actual_h.nCurValue);
    if (actual_w.nCurValue != expected_w || actual_h.nCurValue != expected_h) {
      RCLCPP_ERROR(get_logger(), "图像几何不符合预期 %ux%u，拒绝继续", expected_w, expected_h);
      return false;
    }
    if (auto_white_balance_) {
      MV_CC_SetEnumValue(cam_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
    } else {
      MV_CC_SetEnumValue(cam_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_OFF);
    }
    // 软件闭环自己管快门/增益，相机内置 AE 必须关
    MV_CC_SetEnumValue(cam_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
    MV_CC_SetEnumValue(cam_, "GainAuto", MV_GAIN_MODE_OFF);

    // 快门初值：software 模式沿用相机当前值作为闭环起点；其它模式把 exposure_us
    // 真正写入设备（此前只读不写，参数形同虚设，户外会沿用上次的长曝光而过曝）。
    MVCC_FLOATVALUE fv;
    std::memset(&fv, 0, sizeof(fv));
    if (ae_mode_ != "software") {
      if (checkRet(MV_CC_SetFloatValue(cam_, "ExposureTime",
                                       static_cast<float>(exposure_us_)),
                   "SetExposureTime", get_logger())) {
        RCLCPP_INFO(get_logger(), "固定曝光写入 %.0fus", exposure_us_);
      }
    }
    if (MV_CC_GetFloatValue(cam_, "ExposureTime", &fv) == MV_OK && fv.fCurValue > 0.0F) {
      shutter_us_ = static_cast<double>(fv.fCurValue);
    }
    gain_db_ = 0.0;
    MV_CC_SetFloatValue(cam_, "Gain", 0.0F);

    if (!createShm()) {
      return false;
    }

    // SDK 内部图像节点数默认 10：实测海康 U3V 在 10Hz 硬触发下，节点池不足会让相机
    // 按整触发周期丢弃（40s 丢 22%，缺口恒为 700/1300ms 的整数倍；USB 错误帧数≈缺口数）。
    // 提到 100 后同样的紧取帧循环 40s 收到 401/400 帧，0 缺口、0 USB 错误帧。
    // 注意 100 节点需约 131 MB（每帧 payload 1,310,720 B）USB 相干内存，内核默认
    // usbfs_memory_mb=16 会让本调用直接失败、静默退回 10 节点 —— 需先把它提到 ≥140
    // （本机由 mvs-tune.service 置 2000）。
    if (MV_CC_SetImageNodeNum(cam_, 100) != MV_OK) {
      RCLCPP_WARN(get_logger(),
                  "SetImageNodeNum(100) 失败，沿用 SDK 默认节点数"
                  "（先查 /sys/module/usbcore/parameters/usbfs_memory_mb 是否 >=140）");
    }

    if (!checkRet(MV_CC_StartGrabbing(cam_), "StartGrabbing", get_logger())) {
      return false;
    }
    RCLCPP_INFO(get_logger(),
                "相机已启动: %s（采集 BayerGB8, 发布 bgr8, 曝光 %.0fus, Gamma=%.2f, "
                "饱和=%.2f, WB微调=%s, AE=%s 目标%.0f）",
                topic_.c_str(), shutter_us_, gamma_, saturation_gain_, wb_trim_.c_str(),
                ae_mode_.c_str(), ae_target_);
    return true;
  }

  void spin() {
    using clock = std::chrono::steady_clock;
    auto t_last_log = clock::now();
    long frames = 0;
    long log_frames = 0;
    double dev_sum = 0.0;
    int dev_n = 0;
    uint64_t last_dev_ts = 0;
    double ae_sum = 0.0;
    int ae_n = 0;
    spin_start_ = clock::now();
    auto t_last_frame = clock::now();
    auto t_last_pub = clock::time_point{};

    while (rclcpp::ok()) {
      MV_FRAME_OUT frame;
      std::memset(&frame, 0, sizeof(frame));
      int ret = MV_CC_GetImageBuffer(cam_, &frame, timeout_ms_);
      if (ret != MV_OK) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "取帧失败: 0x%x", ret);
        continue;
      }

      const int width = static_cast<int>(frame.stFrameInfo.nWidth);
      const int height = static_cast<int>(frame.stFrameInfo.nHeight);
      const uint64_t dev_ts =
          (static_cast<uint64_t>(frame.stFrameInfo.nDevTimeStampHigh) << 32) |
          static_cast<uint64_t>(frame.stFrameInfo.nDevTimeStampLow);
      if (last_dev_ts != 0 && dev_ts > last_dev_ts) {
        // 设备戳是 100 MHz 计数（1 tick = 10 ns），换算成秒
        dev_sum += static_cast<double>(dev_ts - last_dev_ts) * 1e-8;
        ++dev_n;
      }
      last_dev_ts = dev_ts;

      // 限速（可选）：只为喂给下游的帧率设上限，多余的帧直接丢弃，省掉转换与发布开销。
      if (max_fps_ > 0.0) {
        const auto t_now = clock::now();
        if (std::chrono::duration<double>(t_now - t_last_pub).count() < 1.0 / max_fps_) {
          MV_CC_FreeImageBuffer(cam_, &frame);
          continue;
        }
        t_last_pub = t_now;
      }

      // BayerGB8 -> BGR
      // 海康 BayerGB8 在 OpenCV 中对应 GR 相位（与 hik_camera_common.py 一致，
      // 实测像素差最小）。误用 COLOR_BayerGB2BGR 会把 R/B 的采样位置对调，
      // 输出整幅图红蓝互换（红色标牌变蓝），因此必须用 BayerGR2BGR。
      cv::Mat raw(height, width, CV_8UC1, frame.pBufAddr);
      cv::Mat bgr;
      cv::cvtColor(raw, bgr, cv::COLOR_BayerGR2BGR);
      MV_CC_FreeImageBuffer(cam_, &frame);

      // 软件 AE：用 LUT 前的灰度均值反馈，每 ae_batch_frames_ 帧调一次
      if (ae_mode_ == "software") {
        cv::Mat gray;
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
        ae_sum += cv::mean(gray)[0];
        if (++ae_n >= ae_batch_frames_) {
          tuneExposure(ae_sum / ae_n);
          ae_sum = 0.0;
          ae_n = 0;
        }
      }

      // 合成 LUT（WB 微调 + Gamma）
      if (!lut_.empty()) {
        cv::LUT(bgr, lut_, bgr);
      }
      // 饱和度：new = s*img + (1-s)*gray
      const double s = saturation_gain_;
      if (s > 1.01) {
        cv::Mat gray, gray3;
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
        cv::cvtColor(gray, gray3, cv::COLOR_GRAY2BGR);
        cv::addWeighted(bgr, s, gray3, 1.0 - s, 0.0, bgr);
      }

      // ---- 共享内存发布（主通道，无 DDS）----
      const auto stamp_now = makeStamp(dev_ts);
      writeShmFrame(bgr, stamp_now);

      // ---- 标准 Image 发布（可选，供 rosbag / 兼容工具）----
      if (publish_image_) {
        auto msg = std::make_unique<sensor_msgs::msg::Image>();
        msg->header.stamp = stamp_now;
        msg->header.frame_id = frame_id_;
        msg->height = static_cast<uint32_t>(bgr.rows);
        msg->width = static_cast<uint32_t>(bgr.cols);
        msg->encoding = "bgr8";
        msg->is_bigendian = 0;
        msg->step = static_cast<uint32_t>(bgr.cols * 3);
        const size_t bytes = static_cast<size_t>(msg->step) * msg->height;
        msg->data.resize(bytes);
        if (bgr.isContinuous()) {
          std::memcpy(msg->data.data(), bgr.data, bytes);
        } else {
          for (int r = 0; r < bgr.rows; ++r) {
            std::memcpy(msg->data.data() + static_cast<size_t>(r) * msg->step, bgr.ptr(r),
                        msg->step);
          }
        }
        pub_->publish(std::move(msg));
      }

      ++frames;
      ++log_frames;
      const auto t_now = clock::now();
      if (log_every_ > 0 && frames % log_every_ == 0) {
        const double dt = std::chrono::duration<double>(t_now - t_last_log).count();
        const double fps = log_frames / std::max(dt, 1e-6);
        RCLCPP_INFO(get_logger(), "已发布 %ld 帧 (%dx%d, %.1f fps, dev 间隔 mean=%.1f ms%s)",
                    frames, width, height, fps, dev_n > 0 ? dev_sum / dev_n * 1000.0 : 0.0,
                    ae_mode_ == "software"
                        ? (", 快门=" + std::to_string(static_cast<int>(shutter_us_)) +
                           "us 增益=" + std::to_string(gain_db_) + "dB")
                              .c_str()
                        : "");
        t_last_log = t_now;
        log_frames = 0;
        dev_sum = 0.0;
        dev_n = 0;
      }
      t_last_frame = t_now;
    }
    (void)t_last_frame;
  }

  void close() {
    if (cam_ != nullptr) {
      MV_CC_StopGrabbing(cam_);
      MV_CC_CloseDevice(cam_);
      MV_CC_DestroyHandle(cam_);
      cam_ = nullptr;
    }
    if (shm_base_ != nullptr) {
      ::munmap(shm_base_, shm_total_);
      shm_base_ = nullptr;
      shm_total_ = 0;
    }
  }

 private:
  // ---- 共享内存环形缓冲 ----
  bool createShm() {
    if (!shm_enable_) {
      return true;
    }
    shm_stride_ = hik_shm::slotStride(shm_max_image_bytes_);
    const uint64_t total =
        hik_shm::totalSize(shm_slots_, shm_max_image_bytes_);

    const int fd = ::shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0666);
    if (fd < 0) {
      RCLCPP_ERROR(get_logger(), "shm_open(%s) 失败: %s", shm_name_.c_str(),
                   std::strerror(errno));
      return false;
    }
    if (::ftruncate(fd, static_cast<off_t>(total)) != 0) {
      RCLCPP_ERROR(get_logger(), "ftruncate(%s, %llu) 失败: %s", shm_name_.c_str(),
                   static_cast<unsigned long long>(total), std::strerror(errno));
      ::close(fd);
      return false;
    }
    void* p = ::mmap(nullptr, total, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) {
      RCLCPP_ERROR(get_logger(), "mmap(%s) 失败: %s", shm_name_.c_str(),
                   std::strerror(errno));
      return false;
    }
    shm_base_ = static_cast<uint8_t*>(p);
    shm_total_ = total;

    auto* hdr = reinterpret_cast<hik_shm::Header*>(shm_base_);
    hdr->magic = hik_shm::kMagic;
    hdr->version = hik_shm::kVersion;
    hdr->slot_count = shm_slots_;
    hdr->encoding = hik_shm::kBgr8;
    hdr->slot_region_offset = hik_shm::slotRegionOffset();
    hdr->slot_stride = shm_stride_;
    hdr->image_offset = hik_shm::imageOffset();
    hdr->max_image_bytes = shm_max_image_bytes_;
    hdr->write_seq.store(0, std::memory_order_relaxed);
    hdr->latest_slot.store(0, std::memory_order_relaxed);
    hdr->latest_frame_seq.store(0, std::memory_order_relaxed);
    for (uint32_t i = 0; i < shm_slots_; ++i) {
      reinterpret_cast<hik_shm::SlotHeader*>(slotBase(i))->seq.store(
          0, std::memory_order_relaxed);
    }
    RCLCPP_INFO(get_logger(), "共享内存已就绪: %s（%u 槽 × %.1f MB，总 %.1f MB）",
                shm_name_.c_str(), shm_slots_,
                shm_max_image_bytes_ / 1048576.0, total / 1048576.0);
    return true;
  }

  uint8_t* slotBase(uint32_t slot) const {
    return shm_base_ + hik_shm::slotRegionOffset() + static_cast<uint64_t>(slot) * shm_stride_;
  }

  /// 曝光时刻 → 宿主墙钟。
  /// 旧实现用"转换完成后的 now()"：Bayer→BGR、AE 灰度统计、LUT、饱和度、USB
  /// 传输全部发生在取帧之后，实测给 10 Hz 严格触发的图像戳带来数十 ms 且随
  /// CPU 负载抖动的延迟，着色按它取位姿就会拖影。这里改用相机自己打的硬件
  /// 时间戳 dev_ts（100 MHz 计数，触发沿附近），只把"相机时钟 → 宿主钟"的固定差值补上：
  /// 启动阶段采样 (宿主到达 - dev)，取 10% 分位（≈最小传输延迟，延迟恒为正，
  /// 最小值最接近真实偏移）作为固定偏移，之后保持到设备时间戳复位，保证正常帧间隔恒定
  /// （10 Hz 触发下严格 100 ms）。SDK 流恢复导致时间戳回退时重新标定。
  /// 量级仍是宿主墙钟（>1e8），下游 max_age/文件命名口径不变。
  rclcpp::Time makeStamp(uint64_t dev_ts) {
    if (!use_dev_stamp_) {
      return now();
    }
    // SDK 流恢复后设备时间戳会与帧号一起从 0 重新计数。若继续使用恢复前的
    // 固定偏移，新图像会被映射到很久以前，随后被下游 max_age 当成过期帧丢弃。
    // 该检测必须先于 dev_ts==0 的早退，因为恢复后的首帧可能正好为 0。
    if (last_stamp_dev_ts_ != 0 && dev_ts < last_stamp_dev_ts_) {
      ++stamp_reset_count_;
      RCLCPP_WARN(get_logger(),
                  "检测到设备时间戳回退（%" PRIu64 " -> %" PRIu64
                  "），视为流恢复复位；重新标定时钟偏移，期间使用宿主时间",
                  last_stamp_dev_ts_, dev_ts);
      stamp_ready_ = false;
      stamp_calib_buf_.clear();
    }
    last_stamp_dev_ts_ = dev_ts;
    if (dev_ts == 0) {
      return now();
    }

    // nDevTimeStampHigh/Low 拼出来的设备戳是 100 MHz 计数（1 tick = 10 ns）：
    // 实测 10 Hz 触发下相邻帧差 ≈1e7 tick（=100 ms），不是 µs/ns
    const double dev_sec = static_cast<double>(dev_ts) * 1e-8;
    const rclcpp::Time host_now = now();
    const double host_off = host_now.seconds() - dev_sec;  // 含曝光+读出+USB 延迟
    if (!stamp_ready_) {
      stamp_calib_buf_.push_back(host_off);
      if (static_cast<int>(stamp_calib_buf_.size()) >= stamp_calib_frames_) {
        const size_t k = stamp_calib_buf_.size() / 10;  // 10% 分位
        std::nth_element(stamp_calib_buf_.begin(), stamp_calib_buf_.begin() + k,
                         stamp_calib_buf_.end());
        stamp_host_offset_ = stamp_calib_buf_[k];
        stamp_ready_ = true;
        RCLCPP_INFO(get_logger(),
                    "图像时间戳改用设备硬件曝光戳：宿主偏移=%.6f s（%zu 帧 10%% 分位，"
                    "累计复位 %" PRIu64 " 次），此后固定到下次设备钟复位",
                    stamp_host_offset_, stamp_calib_buf_.size(), stamp_reset_count_);
      }
      return host_now;
    }
    const double t = dev_sec + stamp_host_offset_;
    const int64_t sec = static_cast<int64_t>(std::floor(t));
    const uint32_t nsec = static_cast<uint32_t>((t - static_cast<double>(sec)) * 1e9);
    return rclcpp::Time(sec, nsec, RCL_SYSTEM_TIME);
  }

  void writeShmFrame(const cv::Mat& bgr, const rclcpp::Time& stamp) {
    if (shm_base_ == nullptr) {
      return;
    }
    auto* hdr = reinterpret_cast<hik_shm::Header*>(shm_base_);
    const uint64_t step = static_cast<uint64_t>(bgr.cols) * 3ull;
    const uint64_t bytes = step * static_cast<uint64_t>(bgr.rows);
    if (bytes > shm_max_image_bytes_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "图像 %llu 字节超出共享内存预留 %llu，跳过",
                           static_cast<unsigned long long>(bytes),
                           static_cast<unsigned long long>(shm_max_image_bytes_));
      return;
    }

    const uint64_t seq = hdr->write_seq.load(std::memory_order_relaxed);
    const uint32_t slot = static_cast<uint32_t>(seq % shm_slots_);
    auto* sh = reinterpret_cast<hik_shm::SlotHeader*>(slotBase(slot));
    uint8_t* dst = slotBase(slot) + hik_shm::imageOffset();

    // seqlock：先标记"写中"（奇数），写完置"稳定"（偶数）。
    const uint64_t frame = seq;
    sh->seq.store(frame * 2 + 1, std::memory_order_release);
    sh->width = static_cast<uint32_t>(bgr.cols);
    sh->height = static_cast<uint32_t>(bgr.rows);
    sh->step = static_cast<uint32_t>(step);
    sh->encoding = hik_shm::kBgr8;
    const int64_t total_ns = stamp.nanoseconds();
    sh->stamp_sec = total_ns / 1000000000LL;
    sh->stamp_nsec = static_cast<uint32_t>(total_ns % 1000000000LL);
    if (bgr.isContinuous()) {
      std::memcpy(dst, bgr.data, bytes);
    } else {
      for (int r = 0; r < bgr.rows; ++r) {
        std::memcpy(dst + static_cast<uint64_t>(r) * step, bgr.ptr(r), step);
      }
    }
    sh->seq.store(frame * 2 + 2, std::memory_order_release);

    hdr->latest_slot.store(slot, std::memory_order_release);
    hdr->latest_frame_seq.store(frame, std::memory_order_release);
    hdr->write_seq.store(seq + 1, std::memory_order_release);
  }

  void buildLut() {
    const double inv = gamma_ > 0.0 ? 1.0 / gamma_ : 1.0;
    double trim[3] = {1.0, 1.0, 1.0};
    {
      std::string s = wb_trim_;
      for (int c = 0; c < 3; ++c) {
        const size_t pos = s.find(',');
        trim[c] = std::atof(s.substr(0, pos).c_str());
        if (pos == std::string::npos) break;
        s = s.substr(pos + 1);
      }
    }
    bool identity = std::abs(inv - 1.0) < 1e-6;
    for (int c = 0; c < 3; ++c) {
      if (std::abs(trim[c] - 1.0) > 1e-3) identity = false;
    }
    if (identity) {
      lut_.release();
      return;
    }
    lut_.create(1, 256, CV_8UC3);
    for (int v = 0; v < 256; ++v) {
      for (int c = 0; c < 3; ++c) {
        const double val = 255.0 * trim[c] * std::pow(v / 255.0, inv);
        lut_.at<cv::Vec3b>(0, v)[c] =
            static_cast<uchar>(std::clamp(val, 0.0, 255.0));
      }
    }
  }

  /// 软件闭环：raw mean 反馈，先调快门、快门到限再调增益。
  /// 前 ae_baseline_sec 秒自由收敛，之后把当时的快门/增益锁为基准；
  /// 后续偏离基准越远，调节量按 1/(1+k*|log2(ratio)|) 阻尼，避免暗处提亮过头。
  void tuneExposure(double mean) {
    if (mean <= 1.0) return;
    if (!baseline_set_) {
      const double t = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - spin_start_).count();
      if (t >= ae_baseline_sec_) {
        baseline_set_ = true;
        base_shutter_ = shutter_us_;
        base_gain_ = gain_db_;
        RCLCPP_INFO(get_logger(), "AE 基准锁定(%.1fs): 快门=%.1fus 增益=%.1fdB",
                    t, base_shutter_, base_gain_);
      }
    }
    const double err = std::clamp(ae_target_ / mean, 0.4, 2.5);
    double s = shutter_us_ * std::pow(err, 0.7);
    s = std::clamp(s, ae_shutter_min_, ae_shutter_max_);
    s = dampShutter(s);
    if (std::abs(s - shutter_us_) > shutter_us_ * 0.05) {
      const int ret = MV_CC_SetFloatValue(cam_, "ExposureTime", static_cast<float>(s));
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                           "AE mean=%.1f target=%.1f 快门 %.0f->%.0fus ret=0x%x",
                           mean, ae_target_, shutter_us_, s, ret);
      shutter_us_ = s;
      return;
    }
    double g = gain_db_;
    if (shutter_us_ >= ae_shutter_max_ * 0.95 && err > 1.15) {
      g = std::min(ae_gain_max_, gain_db_ + 2.0);
    } else if (shutter_us_ <= ae_shutter_min_ * 1.05 && err < 0.87) {
      g = std::max(0.0, gain_db_ - 2.0);
    }
    g = dampGain(g);
    if (std::abs(g - gain_db_) > 0.1) {
      MV_CC_SetFloatValue(cam_, "Gain", static_cast<float>(g));
      gain_db_ = g;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                         "AE 稳定 mean=%.1f target=%.1f 快门=%.0fus 增益=%.1fdB",
                         mean, ae_target_, shutter_us_, gain_db_);
  }

  /// 偏离基准越大阻尼越强：ratio -> ratio^(1/(1+k*|log2 ratio|))
  double dampShutter(double s) const {
    if (!baseline_set_ || base_shutter_ <= 0.0 || s <= 0.0) return s;
    const double r = s / base_shutter_;
    const double d = 1.0 / (1.0 + ae_damp_k_ * std::fabs(std::log2(r)));
    return base_shutter_ * std::pow(r, d);
  }

  /// 增益同理：以 6 dB = 1 档换算偏离量后阻尼
  double dampGain(double g) const {
    if (!baseline_set_) return g;
    const double stops = (g - base_gain_) / 6.0;
    const double d = 1.0 / (1.0 + ae_damp_k_ * std::fabs(stops));
    return base_gain_ + (g - base_gain_) * d;
  }

  std::string topic_;
  std::string frame_id_;
  std::string ae_mode_;
  std::string wb_trim_;
  int camera_index_{0};
  int timeout_ms_{1000};
  int log_every_{50};
  bool use_trigger_{false};
  std::string trigger_source_{"Line2"};
  int binning_{1};
  bool auto_white_balance_{true};
  double exposure_us_{12000.0};
  double exposure_min_us_{100.0};
  double exposure_max_us_{3000.0};
  double ae_target_{110.0};
  double ae_shutter_min_{30.0};
  double ae_shutter_max_{9900.0};
  double ae_gain_max_{16.0};
  double ae_baseline_sec_{5.0};
  double ae_damp_k_{0.6};
  int ae_batch_frames_{3};
  // 基准曝光：spin 开始后 ae_baseline_sec 秒锁定一次
  bool baseline_set_{false};
  double base_shutter_{0.0};
  double base_gain_{0.0};
  std::chrono::steady_clock::time_point spin_start_{};
  double gamma_{1.5};
  double saturation_gain_{1.6};
  double max_fps_{0.0};
  double shutter_us_{5000.0};
  double gain_db_{0.0};

  // ---- 时间戳（设备硬件曝光戳 + 固定宿主偏移）----
  bool use_dev_stamp_{true};
  int stamp_calib_frames_{40};
  bool stamp_ready_{false};
  double stamp_host_offset_{0.0};
  uint64_t last_stamp_dev_ts_{0};
  uint64_t stamp_reset_count_{0};
  std::vector<double> stamp_calib_buf_;

  void* cam_{nullptr};
  cv::Mat lut_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;

  // ---- 共享内存 ----
  bool shm_enable_{true};
  bool publish_image_{false};
  std::string shm_name_;
  uint32_t shm_slots_{hik_shm::kDefaultSlots};
  uint32_t shm_max_image_bytes_{0};
  uint64_t shm_stride_{0};
  uint64_t shm_total_{0};
  uint8_t* shm_base_{nullptr};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HikCameraPublisher>();
  if (!node->open()) {
    rclcpp::shutdown();
    return 1;
  }
  node->spin();
  node->close();
  rclcpp::shutdown();
  return 0;
}
