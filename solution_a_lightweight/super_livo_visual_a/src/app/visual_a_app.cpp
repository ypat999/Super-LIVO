// ============================================================================
// 方案 A 独立可执行入口
// ----------------------------------------------------------------------------
// 架构约定：super_lio 是公共代码库（liblio），本项目只"引用"它的资源：
//   * 通过 find_package(super_lio) + target_link_libraries(... super_lio::lio)
//     在编译期链接；
//   * 通过继承 LI2Sup::SuperLIO 保留代码级扩展点 ExternalObserve()。
//
// 单体化（唯一模式，旧多 node 对照路径已删除）：
//   * 整个进程只有一个 rclcpp::Node（ROSWrapper）；
//   * Super-LIO 的位姿/点云/退化签名通过 SuperLIO::onLioOutput / onDenseCloud
//     钩子直接推给 VisualPipeline，**不经过任何 DDS 话题**；
//   * 图像仍然从 ROS 话题订阅（相机是外部输入，必须走 ROS）；
//   * 视觉输出（colored_cloud / odom / path）由同一节点对外发布。
// ============================================================================

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#ifdef _OPENMP
#include <omp.h>
#endif

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstring>
#include <fstream>
#include <iomanip>
#include <string>

#ifndef SUPER_LIVO_SURF_EXPERIMENT
#include <cv_bridge/cv_bridge.h>
#endif
#include <opencv2/imgproc.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "lio/super_lio.h"
#include "ros/ROSWrapper.h"

#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_a/image/hik_shm_image.hpp"
#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"
#include "super_livo_visual_a/update/eskf_pose_observation.hpp"
#include "super_livo_visual_a/update/eskf_injection_policy.hpp"
#include "super_livo_visual_a/app/visual_pipeline_options.hpp"
#include "super_livo_visual_a/utils/thread_tuning.hpp"

// 相机图像共享内存读取端（单消费者）。布局定义见 hik_shm_image.hpp。
// 轮询式：每次 tryRead 检查 write_seq，有新帧则按 seqlock 校验后 memcpy 到自有
// cv::Mat（约 2 ms），慢消费时自动跳过旧帧。
namespace hik_shm {

class ShmImageReader {
 public:
  explicit ShmImageReader(std::string name) : name_(std::move(name)) {}
  ~ShmImageReader() { detach(); }

  bool attach() {
    if (base_ != nullptr) {
      return true;
    }
    const int fd = ::shm_open(name_.c_str(), O_RDONLY, 0);
    if (fd < 0) {
      return false;
    }
    struct stat st;
    if (::fstat(fd, &st) != 0 || st.st_size <= static_cast<off_t>(sizeof(Header))) {
      ::close(fd);
      return false;
    }
    void* p = ::mmap(nullptr, static_cast<size_t>(st.st_size), PROT_READ, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) {
      return false;
    }
    auto* hdr = static_cast<Header*>(p);
    if (hdr->magic != kMagic || hdr->version != kVersion || hdr->slot_count == 0) {
      ::munmap(p, static_cast<size_t>(st.st_size));
      return false;
    }
    base_ = static_cast<uint8_t*>(p);
    size_ = static_cast<size_t>(st.st_size);
    hdr_ = hdr;
    // 初始对齐到当前写序号：跳过接入前积压的旧帧。
    last_seq_ = hdr_->write_seq.load(std::memory_order_acquire);
    return true;
  }

  void detach() {
    if (base_ != nullptr) {
      ::munmap(base_, size_);
      base_ = nullptr;
      hdr_ = nullptr;
      size_ = 0;
    }
  }

  /// 有新帧则拷贝到 mat（自有缓冲）并返回 true；否则返回 false。
  bool tryRead(cv::Mat& mat, double& stamp) {
    if (base_ == nullptr && !attach()) {
      return false;
    }
    const uint64_t wseq = hdr_->write_seq.load(std::memory_order_acquire);
    if (wseq == last_seq_) {
      return false;
    }
    const uint32_t slot = hdr_->latest_slot.load(std::memory_order_acquire);
    if (slot >= hdr_->slot_count) {
      return false;
    }
    uint8_t* sb =
        base_ + hdr_->slot_region_offset + static_cast<uint64_t>(slot) * hdr_->slot_stride;
    auto* sh = reinterpret_cast<SlotHeader*>(sb);
    const uint64_t s1 = sh->seq.load(std::memory_order_acquire);
    if ((s1 & 1u) != 0u) {
      return false;  // 正在写入，下个 tick 再取
    }
    const uint32_t w = sh->width;
    const uint32_t h = sh->height;
    const uint32_t step = sh->step;
    if (w == 0 || h == 0 || step < w * 3u || sh->encoding != kBgr8) {
      return false;
    }
    if (static_cast<uint64_t>(step) * h > hdr_->max_image_bytes) {
      return false;
    }
    const uint8_t* src = sb + hdr_->image_offset;
    if (mat.rows != static_cast<int>(h) || mat.cols != static_cast<int>(w) ||
        mat.type() != CV_8UC3) {
      mat.create(static_cast<int>(h), static_cast<int>(w), CV_8UC3);
    }
    if (step == w * 3u) {
      std::memcpy(mat.data, src, static_cast<size_t>(step) * h);
    } else {
      for (uint32_t r = 0; r < h; ++r) {
        std::memcpy(mat.ptr(static_cast<int>(r)), src + static_cast<size_t>(r) * step,
                    static_cast<size_t>(w) * 3u);
      }
    }
    const uint64_t s2 = sh->seq.load(std::memory_order_acquire);
    if (s1 != s2) {
      return false;  // 拷贝期间被覆盖（torn），丢弃本帧
    }
    last_seq_ = s1 / 2;  // 该帧发布后 write_seq == s1/2，精确对齐避免重复消费
    stamp = static_cast<double>(sh->stamp_sec) + static_cast<double>(sh->stamp_nsec) * 1e-9;
    return true;
  }

 private:
  std::string name_;
  uint8_t* base_{nullptr};
  size_t size_{0};
  Header* hdr_{nullptr};
  uint64_t last_seq_{0};
};

}  // namespace hik_shm

namespace {

// YAML 的视觉参数统一收进 `super_livo_visual:` 分支（见 config/*.yaml），
// rcl 会摊平成 super_livo_visual.<name>，故读取时统一加这个前缀。
// 与方案 B（visual_b_app 的 kVisualParamPrefix）保持同一套键名。
inline std::string vp(const std::string& name) { return "super_livo_visual." + name; }

/// 秒 -> ROS 时间戳（bag 的时间戳为传感器时钟，秒值 ~9.4e8，仍在 int32 内）。
builtin_interfaces::msg::Time toRosStamp(double sec) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(sec));
  stamp.nanosec = static_cast<uint32_t>((sec - static_cast<double>(stamp.sec)) * 1e9);
  return stamp;
}

/// 读取参数：已声明（--params-file 的 /** 通配块 / -p 覆盖）则取值，否则按默认值声明。
/// 之所以不直接 declare：本节点复用 ROSWrapper（Super-LIO 参数已在 init 里声明），
/// 个别参数名可能与 LIO 侧重合，直接 declare 会抛 ParameterAlreadyDeclared。
/// name 必须是 super_livo_visual.<参数名>（调用点用 vp 生成），与节点路径完全一致。
template <typename T>
T getOrDeclare(rclcpp::Node& node, const std::string& name, const T& def) {
  if (node.has_parameter(name)) {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, def);
}

/// 从 nav_msgs::Odometry 取 T_wl；四元数非法时返回 false。
bool odomToMatrix(const nav_msgs::msg::Odometry& msg, Eigen::Matrix4d& T_wl) {
  const auto& pose = msg.pose.pose;
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                       pose.orientation.z);
  if (q.norm() < 1e-9) {
    return false;
  }
  q.normalize();
  T_wl.setIdentity();
  T_wl.block<3, 3>(0, 0) = q.toRotationMatrix();
  T_wl(0, 3) = pose.position.x;
  T_wl(1, 3) = pose.position.y;
  T_wl(2, 3) = pose.position.z;
  return true;
}

// 共享参数加载已移至 app/visual_pipeline_options.hpp；独立 LioFrame 宿主复用同一实现。
using superlivo_a::ros::loadPipelineOptions;

/// 图像-雷达时钟偏移的一次性标定（收齐样本后冻结，不再跟踪）。
///
/// 硬件同步后雷达钟与宿主钟只差一个固定量（雷达帧由同一同步板的 GPS/PPS 授时，
/// 不再相对漂移）。这里估的是"雷达钟 - 宿主钟"：样本 = 传感器戳 - 宿主到达时刻
/// = C - 传输/处理延迟。延迟恒为正且随 CPU 负载大幅抖动（实测 0.05~0.65 s），
/// 取高分位（≈最小延迟样本）逼近真值 C，而不是取中位数把平均延迟算进时钟差。
struct ClockOffsetCalib {
  ClockOffsetCalib(int target, double quantile)
      : target_(target < 3 ? 3 : target), quantile_(quantile) {}

  /// 喂一个样本；返回 true 表示本次刚好完成标定。
  bool add(double est) {
    if (ready_.load(std::memory_order_acquire)) {
      return false;
    }
    std::lock_guard<std::mutex> lk(mu_);
    if (ready_.load(std::memory_order_relaxed)) {
      return false;
    }
    samples_.push_back(est);
    if (static_cast<int>(samples_.size()) < target_) {
      return false;
    }
    const size_t k =
        static_cast<size_t>(quantile_ * static_cast<double>(samples_.size() - 1));
    std::nth_element(samples_.begin(), samples_.begin() + k, samples_.end());
    offset_.store(samples_[k], std::memory_order_release);
    ready_.store(true, std::memory_order_release);
    return true;
  }

  bool ready() const { return ready_.load(std::memory_order_acquire); }
  double offset() const { return offset_.load(std::memory_order_acquire); }
  size_t count() const {
    std::lock_guard<std::mutex> lk(mu_);
    return samples_.size();
  }

 private:
  mutable std::mutex mu_;
  std::vector<double> samples_;
  std::atomic<bool> ready_{false};
  std::atomic<double> offset_{0.0};
  int target_;
  double quantile_;
};

/// 视觉流水线的 ROS I/O 适配层：只负责"话题 <-> 普通类型"的转换。
/// 所有视觉处理都在 VisualPipeline 的内部工作线程完成，这里不做任何算法。
struct MonolithVisualIo {
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr colored_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
  // 图像订阅挂在专属节点上，由独立 executor 线程接收（见 setupMonolithIo）。
  std::shared_ptr<rclcpp::Node> image_node;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr cam_odom_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr clock_imu_sub;
  rclcpp::TimerBase::SharedPtr save_timer;
  // 共享内存图像通道（shm 模式下启用；image_sub 为空）。
  std::shared_ptr<hik_shm::ShmImageReader> shm_reader;
  rclcpp::TimerBase::SharedPtr shm_timer;
  nav_msgs::msg::Path path_msg;
};

/// 方案 A 的 LIO 主体：只覆写公共库预留的通用扩展点。
/// 单体模式下用它把 LIO 输出"推"给视觉流水线（进程内，无 DDS）。
class VisualASuperLIO : public LI2Sup::SuperLIO {
 public:
  void setPipeline(superlivo_a::VisualPipeline* pipeline) {
    pipeline_.store(pipeline);
  }

  /// 图像-雷达时钟偏移（t_lidar = t_cam + offset），仅用于把 dense 云时间戳
  /// 换算到图像所在的墙钟基准，进而量化"事件到达时已经晚了多久"。
  void setImageTimeOffset(double offset) { image_time_offset_ = offset; }

  /// 注入共享的一次性时钟偏移标定器（IMU 与 dense 云两条估计路径共用）。
  void setClockCalib(std::shared_ptr<ClockOffsetCalib> calib) { calib_ = std::move(calib); }

  /// 打开后把视觉修正实时写回 Super-LIO 的 ESKF（默认关闭，保持纯 A 行为）。
  /// 修正以"世界系左扰动"注入：T_wb' = T_delta · T_wb。
  void setInjectEnabled(bool en, double max_dt, double sigma_rot_deg,
                        double sigma_pos) {
    inject_enable_ = en;
    inject_max_dt_ = max_dt;
    inject_sigma_rot_ = sigma_rot_deg * 3.14159265358979323846 / 180.0;
    inject_sigma_pos_ = sigma_pos;
  }

  void setInjectionPolicy(const superlivo_a::EskfInjectionPolicyOptions& options,
                          const std::string& trace_csv,
                          double sync_timeout_ms = 40.0) {
    injection_policy_ = options;
    injection_trace_path_ = trace_csv;
    sync_timeout_ms_ = sync_timeout_ms;
    inject_enable_ = options.mode != "off";
    inject_max_dt_ = options.max_dt_sec;
    if (!trace_csv.empty()) {
      injection_trace_.open(trace_csv, std::ios::out | std::ios::trunc);
      if (injection_trace_) {
        injection_trace_ << std::setprecision(17)
            << "host_stamp,candidate_stamp,frame,callback_index,trust_after,"
               "trust_ok,need_converge,pose_ok,accepted,tracked,constraints,"
               "rmse_px,condition,degeneracy,degen_valid,nav_apply,holdout_n,"
               "holdout_before,holdout_after,holdout_pass,rot_step,pos_step,"
               "cov_rot_max,cov_pos_max,age,interval,info_ratio,sigma_rot,"
               "sigma_pos,allowed,applied,reason,holdout_detail,update_detail,"
               "solved_dx_norm,obs_iters,res0_rot,res0_pos,res1_rot,res1_pos,"
               "p_before_x,p_before_y,p_before_z,p_after_x,p_after_y,p_after_z,"
               "p_target_x,p_target_y,p_target_z,v_before,v_after,"
               "bg_before,bg_after,ba_before,ba_after,geometric_holdout_n,"
               "geometric_holdout_before,geometric_holdout_after,"
               "geometric_holdout_improved_frac,geometric_holdout_median_gain,"
               "klt_rejected_fb,depth_valid,reproj_candidates,reproj_pixel_rejected,"
               "spread,bias_px,H_eig_min,H_eig_max,holdout_grid_cells,"
               "solve_grid_cells,holdout_grid_max_frac,holdout_grid_entropy,"
               "pixel_outlier_ratio\n";
      }
    }
    if (options.mode == "staged" && !trace_csv.empty()) {
      const std::string sync_path = trace_csv + ".sync.csv";
      sync_trace_.open(sync_path, std::ios::out | std::ios::trunc);
      if (sync_trace_) {
        sync_trace_ << std::setprecision(17)
            << "frame,scan_stamp,image_stamp,wait_ms,reason,completed,"
               "candidate_ready,update_accepted,policy_allowed,applied,"
               "first_odom,second_odom,offset_ns,trust_after,trust_ok,"
               "map_pause,lost,rot_step,pos_step\n";
      }
    }
  }

  /// Called by VisualPipeline's worker after final correction limiting.
  void onInjectionCandidate(const superlivo_a::FactorSnapshot& snapshot) {
    if (injection_policy_.mode == "off") return;
    std::lock_guard<std::mutex> lk(candidate_mutex_);
    latest_candidate_ = snapshot;
    have_candidate_ = true;
  }

 public:
  /// Called by the app timer around process(); diagnostics only.
  void recordProcessFrameTiming(double total_ms) { recordProcessFrame(total_ms); }

 protected:
  /// 每帧雷达观测之后调用：若有未被消费的视觉修正且时间差在窗口内，
  /// 以绝对扰动观测的形式写回 ESKF。
  void ExternalObserve() override {
    if (!inject_enable_) return;
    if (injection_policy_.mode == "staged") {
      externalObserveStaged();
      return;
    }
    if (injection_policy_.mode != "legacy") {
      externalObservePolicy();
      return;
    }
    externalObserveLegacy();
  }

  void externalObserveLegacy() {
    const auto external_start = std::chrono::steady_clock::now();
    // SuperLIO currently calls this hook both after Observe() and after the
    // trust/map-write decision. A consumes at most once per process frame.
    const std::uint64_t frame = static_cast<std::uint64_t>(std::max(0, frame_num_));
    if (frame == last_inject_frame_) return;
    last_inject_frame_ = frame;
    auto* pipeline = pipeline_.load();
    if (pipeline == nullptr) return;
    double stamp = 0.0;
    Eigen::Matrix4d T_delta = Eigen::Matrix4d::Identity();
    if (!pipeline->takeCorrection(stamp, T_delta)) return;
    if (!superlivo_a::EskfPoseObservation::timeAllowed(
            stamp, eskf()->GetTime(), inject_max_dt_)) {
      return;
    }
    last_injected_frame_ = frame;
    applyPoseDelta(T_delta, inject_sigma_rot_, inject_sigma_pos_);
    last_external_ms_ = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - external_start).count();
  }

  void externalObserveStaged() {
    const auto external_start = std::chrono::steady_clock::now();
    const std::uint64_t frame = static_cast<std::uint64_t>(std::max(0, frame_num_));
    if (frame != policy_frame_) {
      policy_frame_ = frame;
      policy_frame_calls_ = 0;
      staged_trace_ = StagedCommitTrace{};
      staged_trace_.frame = frame;
    }
    ++policy_frame_calls_;
    const bool trust_after = policy_frame_calls_ >= 2;
    if (trust_after) {
      staged_trace_.trust_after = true;
      staged_trace_.trust_ok = !lost_ && !map_pause_frame_;
      staged_trace_.map_pause = map_pause_frame_;
      staged_trace_.lost = lost_;
      writeSyncTrace();
      last_external_ms_ = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - external_start).count();
      return;
    }

    staged_trace_.scan_stamp = eskf() ? eskf()->GetTime() : 0.0;
    auto* pipeline = pipeline_.load();
    if (pipeline == nullptr || !eskf()) {
      // No early revision was published: let Output() emit the normal one.
      output_publish_odom_ = true;
      output_odom_offset_ns_ = 0;
      staged_trace_.reason = "pipeline-unavailable";
      staged_trace_.first_odom = false;
      last_external_ms_ = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - external_start).count();
      return;
    }

    // Publish the immediate LIO revision before bounded visual waiting. The
    // queued Output() revision is suppressed unless a visual update is applied.
    data_wrapper_->pub_odom(eskf()->GetNavState(), eskf()->GetDynamicState().w, 0);
    staged_trace_.first_odom = true;
    output_publish_odom_ = false;
    output_odom_offset_ns_ = 0;

    if (lost_ || map_pause_frame_) {
      staged_trace_.reason = "pretrust-lost-or-paused";
      last_external_ms_ = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - external_start).count();
      return;
    }

    Eigen::Matrix4d T_lio = Eigen::Matrix4d::Identity();
    const auto state = eskf()->GetSysState();
    T_lio.block<3, 3>(0, 0) = state.R.R_.cast<double>();
    T_lio.block<3, 1>(0, 3) = state.p.cast<double>();
    superlivo_a::VisualPipeline::SyncCommitRequest request;
    request.frame = frame;
    request.scan_stamp = staged_trace_.scan_stamp;
    request.T_wl_lio = T_lio;
    const auto wait_start = std::chrono::steady_clock::now();
    auto result = pipeline->requestSyncVisualCommit(request, sync_timeout_ms_);
    staged_trace_.wait_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - wait_start).count();
    staged_trace_.reason = result.reason;
    staged_trace_.completed = result.completed;
    staged_trace_.candidate_ready = result.candidate;
    staged_trace_.image_stamp = result.image_stamp;

    if (!result.completed || !result.candidate) {
      last_external_ms_ = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - external_start).count();
      return;
    }
    const auto& candidate_snapshot = result.snapshot;
    staged_trace_.update_accepted =
        candidate_snapshot.diagnostics.update_accepted == 1;

    superlivo_a::EskfInjectionCandidate input;
    input.stamp = candidate_snapshot.diagnostics.pose_stamp;
    if (!std::isfinite(input.stamp))
      input.stamp = candidate_snapshot.diagnostics.image_exposure_stamp;
    if (!std::isfinite(input.stamp)) input.stamp = candidate_snapshot.exposure_stamp;
    input.host_stamp = staged_trace_.scan_stamp;
    input.last_inject_stamp = last_injected_stamp_;
    input.frame = frame;
    input.last_inject_frame = last_injected_frame_;
    input.trust_after = false;
    input.trust_ok = true;  // pre-Trust state was checked above
    input.need_converge = eskf()->NeedConverge();
    input.esKF_ready = true;
    input.pose_ok = candidate_snapshot.diagnostics.pose_ok == 1;
    input.update_accepted = staged_trace_.update_accepted;
    input.finite_dx = candidate_snapshot.diagnostics.dx_rot_rad >= 0.0 &&
                      candidate_snapshot.diagnostics.dx_pos_m >= 0.0 &&
                      std::isfinite(candidate_snapshot.diagnostics.dx_rot_rad) &&
                      std::isfinite(candidate_snapshot.diagnostics.dx_pos_m);
    input.finite_pose_target = candidate_snapshot.T_wl.allFinite() &&
                               candidate_snapshot.T_wl_corrected.allFinite();
    input.tracked = candidate_snapshot.diagnostics.tracked;
    input.constraints = candidate_snapshot.diagnostics.constraint_count;
    input.klt_rejected_fb = candidate_snapshot.diagnostics.klt_rejected_fb;
    input.depth_valid = candidate_snapshot.diagnostics.depth_valid;
    input.reprojection_candidates = candidate_snapshot.diagnostics.reprojection_candidates;
    input.reprojection_rejected_pixel = candidate_snapshot.diagnostics.reprojection_rejected_pixel;
    input.pixel_outlier_ratio = superlivo_a::reprojectionPixelOutlierRatio(
        input.reprojection_candidates, input.reprojection_rejected_pixel);
    input.spread = candidate_snapshot.diagnostics.spread;
    input.bias_px = candidate_snapshot.diagnostics.bias_px;
    input.H_eig_min = candidate_snapshot.diagnostics.H_eig_min;
    input.H_eig_max = candidate_snapshot.diagnostics.H_eig_max;
    input.holdout_grid_cells = candidate_snapshot.diagnostics.holdout_grid_cells;
    input.solve_grid_cells = candidate_snapshot.diagnostics.solve_grid_cells;
    input.holdout_grid_max_frac = candidate_snapshot.diagnostics.holdout_grid_max_frac;
    input.holdout_grid_entropy = candidate_snapshot.diagnostics.holdout_grid_entropy;
    input.rmse_px = candidate_snapshot.diagnostics.rmse;
    input.condition = candidate_snapshot.diagnostics.condition;
    input.degeneracy = candidate_snapshot.diagnostics.degeneracy;
    input.degeneracy_valid = candidate_snapshot.diagnostics.degeneracy_valid == 1;
    input.navigation_apply_allowed =
        candidate_snapshot.diagnostics.navigation_apply_allowed;
    input.holdout_count = std::max(0, candidate_snapshot.diagnostics.holdout_count);
    input.holdout_before_rmse = candidate_snapshot.diagnostics.holdout_before_rmse;
    input.holdout_after_rmse = candidate_snapshot.diagnostics.holdout_after_rmse;
    input.holdout_passed = candidate_snapshot.diagnostics.holdout_passed == 1;
    input.geometric_holdout_count =
        std::max(0, candidate_snapshot.diagnostics.geometric_holdout_count);
    input.geometric_holdout_before_rmse =
        candidate_snapshot.diagnostics.geometric_holdout_before_rmse_px;
    input.geometric_holdout_after_rmse =
        candidate_snapshot.diagnostics.geometric_holdout_after_rmse_px;
    input.geometric_holdout_improved_frac =
        candidate_snapshot.diagnostics.geometric_holdout_improved_frac;
    input.geometric_holdout_median_gain_px =
        candidate_snapshot.diagnostics.geometric_holdout_median_gain_px;
    input.rot_step_rad = std::max(0.0, candidate_snapshot.diagnostics.dx_rot_rad);
    input.pos_step_m = std::max(0.0, candidate_snapshot.diagnostics.dx_pos_m);
    const auto p_rot = eskf()->GetCovDiagRot();
    const auto p_pos = eskf()->GetCovDiagPV();
    input.covariance_rot = p_rot.cast<double>();
    input.covariance_pos = p_pos.head<3>().cast<double>();

    auto policy = injection_policy_;
    // Staged commits necessarily precede checkPoseTrust. All other admission
    // conditions remain exactly as configured; final Trust is traced separately.
    policy.mode = "gated";
    policy.require_trust_after = false;
    policy.require_trust_ok = false;
    const auto decision = evaluateEskfInjectionPolicy(policy, input);
    staged_trace_.policy_allowed = decision.allowed;
    staged_trace_.rot_step = input.rot_step_rad;
    staged_trace_.pos_step = input.pos_step_m;

    bool applied = false;
    if (decision.allowed && !injection_policy_.diagnostic_only) {
      const Eigen::Matrix4d T_delta =
          candidate_snapshot.T_wl_corrected * candidate_snapshot.T_wl.inverse();
      if (T_delta.allFinite()) {
        PoseUpdateDebug update_debug;
        applyPoseDelta(T_delta, decision.rot_sigma_rad, decision.pos_sigma_m,
                       &update_debug);
        last_pose_debug_ = update_debug;
        last_injected_frame_ = frame;
        last_injected_stamp_ = staged_trace_.scan_stamp;
        applied = true;
        // Publish both revisions synchronously from the same process thread.
        // Leaving the second one to OutputThread can reorder DDS arrivals and
        // adds avoidable queue delay before downstream navigation sees it.
        data_wrapper_->pub_odom(eskf()->GetNavState(),
                                eskf()->GetDynamicState().w, 1);
        output_publish_odom_ = false;
        output_odom_offset_ns_ = 0;
        staged_trace_.second_odom = true;
        staged_trace_.offset_ns = 1;
      }
    }
    staged_trace_.applied = applied;
    writeInjectionTrace(candidate_snapshot, input, decision, false, applied,
                        applied ? &last_pose_debug_ : nullptr);
    last_external_ms_ = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - external_start).count();
  }

  void externalObservePolicy() {
    const auto external_start = std::chrono::steady_clock::now();
    const std::uint64_t frame = static_cast<std::uint64_t>(std::max(0, frame_num_));
    const double host_stamp = eskf() ? eskf()->GetTime() : 0.0;
    bool trust_after = false;
    if (frame != policy_frame_) {
      policy_frame_ = frame;
      policy_frame_calls_ = 0;
    }
    ++policy_frame_calls_;
    // Super-LIO calls ExternalObserve twice around checkPoseTrust.  The first
    // call is before Trust; the second is after its map-freeze decision.  If
    // a future core revision changes that sequence, traces will expose a
    // missing post-Trust callback instead of silently changing phase.
    trust_after = policy_frame_calls_ >= 2;

    superlivo_a::FactorSnapshot candidate;
    bool have = false;
    {
      std::lock_guard<std::mutex> lk(candidate_mutex_);
      if (have_candidate_) {
        candidate = latest_candidate_;
        have = true;
        // Keep every policy candidate through the pre-Trust callback so the
        // second (post-Trust) call can evaluate and consume it.  Legacy does
        // not use this queue.  A missing second call leaves evidence in the
        // pre-Trust trace and eventually rejects the aging candidate.
        if (trust_after) have_candidate_ = false;
      }
    }
    if (!have) return;
    if (candidate.sequence == policy_evaluated_sequence_ && trust_after) return;
    if (trust_after) policy_evaluated_sequence_ = candidate.sequence;

    superlivo_a::EskfInjectionCandidate input;
    input.stamp = candidate.diagnostics.pose_stamp;
    if (!std::isfinite(input.stamp))
      input.stamp = candidate.diagnostics.image_exposure_stamp;
    if (!std::isfinite(input.stamp)) input.stamp = candidate.exposure_stamp;
    input.host_stamp = host_stamp;
    input.last_inject_stamp = last_injected_stamp_;
    input.frame = frame;
    input.last_inject_frame = last_injected_frame_;
    input.trust_after = trust_after;
    input.trust_ok = !lost_ && !map_pause_frame_;
    input.need_converge = eskf()->NeedConverge();
    input.esKF_ready = eskf() != nullptr;
    input.pose_ok = candidate.diagnostics.pose_ok == 1;
    input.update_accepted = candidate.diagnostics.update_accepted == 1;
    input.finite_dx = candidate.diagnostics.dx_rot_rad >= 0.0 &&
                      candidate.diagnostics.dx_pos_m >= 0.0 &&
                      std::isfinite(candidate.diagnostics.dx_rot_rad) &&
                      std::isfinite(candidate.diagnostics.dx_pos_m);
    input.finite_pose_target = candidate.T_wl.allFinite() &&
                               candidate.T_wl_corrected.allFinite();
    input.tracked = candidate.diagnostics.tracked;
    input.constraints = candidate.diagnostics.constraint_count;
    input.klt_rejected_fb = candidate.diagnostics.klt_rejected_fb;
    input.depth_valid = candidate.diagnostics.depth_valid;
    input.reprojection_candidates = candidate.diagnostics.reprojection_candidates;
    input.reprojection_rejected_pixel = candidate.diagnostics.reprojection_rejected_pixel;
    input.pixel_outlier_ratio = superlivo_a::reprojectionPixelOutlierRatio(
        input.reprojection_candidates, input.reprojection_rejected_pixel);
    input.spread = candidate.diagnostics.spread;
    input.bias_px = candidate.diagnostics.bias_px;
    input.H_eig_min = candidate.diagnostics.H_eig_min;
    input.H_eig_max = candidate.diagnostics.H_eig_max;
    input.holdout_grid_cells = candidate.diagnostics.holdout_grid_cells;
    input.solve_grid_cells = candidate.diagnostics.solve_grid_cells;
    input.holdout_grid_max_frac = candidate.diagnostics.holdout_grid_max_frac;
    input.holdout_grid_entropy = candidate.diagnostics.holdout_grid_entropy;
    input.rmse_px = candidate.diagnostics.rmse;
    input.condition = candidate.diagnostics.condition;
    input.degeneracy = candidate.diagnostics.degeneracy;
    input.degeneracy_valid = candidate.diagnostics.degeneracy_valid == 1;
    input.navigation_apply_allowed =
        candidate.diagnostics.navigation_apply_allowed;
    input.holdout_count = std::max(0, candidate.diagnostics.holdout_count);
    input.holdout_before_rmse = candidate.diagnostics.holdout_before_rmse;
    input.holdout_after_rmse = candidate.diagnostics.holdout_after_rmse;
    input.holdout_passed = candidate.diagnostics.holdout_passed == 1;
    input.geometric_holdout_count =
        std::max(0, candidate.diagnostics.geometric_holdout_count);
    input.geometric_holdout_before_rmse =
        candidate.diagnostics.geometric_holdout_before_rmse_px;
    input.geometric_holdout_after_rmse =
        candidate.diagnostics.geometric_holdout_after_rmse_px;
    input.geometric_holdout_improved_frac =
        candidate.diagnostics.geometric_holdout_improved_frac;
    input.geometric_holdout_median_gain_px =
        candidate.diagnostics.geometric_holdout_median_gain_px;
    input.rot_step_rad = std::max(0.0, candidate.diagnostics.dx_rot_rad);
    input.pos_step_m = std::max(0.0, candidate.diagnostics.dx_pos_m);
    const auto p_rot = eskf()->GetCovDiagRot();
    const auto p_pos = eskf()->GetCovDiagPV();
    input.covariance_rot = p_rot.cast<double>();
    input.covariance_pos = p_pos.head<3>().cast<double>();

    const auto decision = evaluateEskfInjectionPolicy(injection_policy_, input);
    bool applied = false;
    if (decision.allowed && injection_policy_.mode == "gated" &&
        !injection_policy_.diagnostic_only) {
      const Eigen::Matrix4d& T_solve = candidate.T_wl;
      const Eigen::Matrix4d& T_target = candidate.T_wl_corrected;
      const Eigen::Matrix4d T_delta = T_target * T_solve.inverse();
      if (T_delta.allFinite()) {
        PoseUpdateDebug update_debug;
        applyPoseDelta(T_delta, decision.rot_sigma_rad, decision.pos_sigma_m,
                       &update_debug);
        last_pose_debug_ = update_debug;
        last_injected_frame_ = frame;
        last_injected_stamp_ = host_stamp;
        applied = true;
      }
    }
    writeInjectionTrace(candidate, input, decision, trust_after, applied,
                        applied ? &last_pose_debug_ : nullptr);
    last_external_ms_ = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - external_start).count();
  }

  struct StagedCommitTrace {
    std::uint64_t frame{0};
    double scan_stamp{0.0};
    double image_stamp{0.0};
    double wait_ms{0.0};
    std::string reason{"not-requested"};
    bool completed{false};
    bool candidate_ready{false};
    bool update_accepted{false};
    bool policy_allowed{false};
    bool applied{false};
    bool first_odom{false};
    bool second_odom{false};
    std::int64_t offset_ns{0};
    bool trust_after{false};
    bool trust_ok{false};
    bool map_pause{false};
    bool lost{false};
    double rot_step{0.0};
    double pos_step{0.0};
  };

  void writeSyncTrace() {
    if (!sync_trace_) return;
    const auto& t = staged_trace_;
    sync_trace_ << std::setprecision(17)
        << t.frame << ',' << t.scan_stamp << ',' << t.image_stamp << ','
        << t.wait_ms << ",\"" << t.reason << "\"," << t.completed << ','
        << t.candidate_ready << ',' << t.update_accepted << ','
        << t.policy_allowed << ',' << t.applied << ',' << t.first_odom << ','
        << t.second_odom << ',' << t.offset_ns << ',' << t.trust_after << ','
        << t.trust_ok << ',' << t.map_pause << ',' << t.lost << ','
        << t.rot_step << ',' << t.pos_step << '\n';
    sync_trace_.flush();
  }

  struct PoseUpdateDebug {
    double initial_rot_norm{0.0};
    double initial_pos_norm{0.0};
    double final_rot_norm{0.0};
    double final_pos_norm{0.0};
    int iterations{0};
    Eigen::Vector3d p_before{Eigen::Vector3d::Zero()};
    Eigen::Vector3d p_after{Eigen::Vector3d::Zero()};
    Eigen::Vector3d v_before{Eigen::Vector3d::Zero()};
    Eigen::Vector3d v_after{Eigen::Vector3d::Zero()};
    Eigen::Vector3d bg_before{Eigen::Vector3d::Zero()};
    Eigen::Vector3d bg_after{Eigen::Vector3d::Zero()};
    Eigen::Vector3d ba_before{Eigen::Vector3d::Zero()};
    Eigen::Vector3d ba_after{Eigen::Vector3d::Zero()};
    Eigen::Vector3d p_target{Eigen::Vector3d::Zero()};
  };

  void applyPoseDelta(const Eigen::Matrix4d& T_delta, double srot, double spos,
                      PoseUpdateDebug* debug = nullptr) {
    const Eigen::Matrix3d Rd = T_delta.block<3, 3>(0, 0);
    const Eigen::Vector3d td = T_delta.block<3, 1>(0, 3);
    const float sr2 = static_cast<float>(srot * srot);
    const float sp2 = static_cast<float>(spos * spos);
    BASIC::M6 V = BASIC::M6::Zero();
    V.block<3, 3>(0, 0) = Eigen::Matrix3f::Identity() * sr2;
    V.block<3, 3>(3, 3) = Eigen::Matrix3f::Identity() * sp2;
    const BASIC::M6 Vinv = V.inverse();
    // Fix the observation target across ESKF iterations. Recomputing it from
    // the evolving state repeatedly applied the same correction and diverged.
    superlivo_a::EskfPoseObservation observation;
    observation.reset(Rd, td);
    if (debug) {
      const auto s = eskf()->GetSysState();
      debug->p_before = s.p.cast<double>();
      debug->v_before = s.v.cast<double>();
      debug->bg_before = s.bg.cast<double>();
      debug->ba_before = s.ba.cast<double>();
    }
    eskf()->UpdateObserve([&](const LI2Sup::ESKF::KFState& kf_state,
                              BASIC::M6& HTVH, BASIC::V6& HTVr) {
      Eigen::Matrix<double, 6, 1> residual;
      Eigen::Matrix<double, 6, 6> A;
      observation.observe(kf_state.pose.R().cast<double>(),
                          kf_state.pose.t().cast<double>(), residual, A);
      if (debug) {
        if (debug->iterations == 0) {
          debug->initial_rot_norm = residual.head<3>().norm();
          debug->initial_pos_norm = residual.tail<3>().norm();
        }
        debug->final_rot_norm = residual.head<3>().norm();
        debug->final_pos_norm = residual.tail<3>().norm();
        ++debug->iterations;
        debug->p_target = observation.p_target();
      }
      const Eigen::Matrix<double, 6, 6> Vinv_d = Vinv.cast<double>();
      HTVH = (A.transpose() * Vinv_d * A).cast<float>();
      HTVr = (A.transpose() * Vinv_d * residual).cast<float>();
    });
    if (debug) {
      const auto s = eskf()->GetSysState();
      debug->p_after = s.p.cast<double>();
      debug->v_after = s.v.cast<double>();
      debug->bg_after = s.bg.cast<double>();
      debug->ba_after = s.ba.cast<double>();
    }
  }

  void writeInjectionTrace(
      const superlivo_a::FactorSnapshot& snapshot,
      const superlivo_a::EskfInjectionCandidate& c,
      const superlivo_a::EskfInjectionDecision& d,
      bool trust_after, bool applied, const PoseUpdateDebug* debug = nullptr) {
    if (!injection_trace_) return;
    const auto nan = [](double v) {
      return std::isfinite(v) ? v : std::numeric_limits<double>::quiet_NaN();
    };
    injection_trace_ << std::setprecision(17)
        << c.host_stamp << ',' << c.stamp << ',' << c.frame << ','
        << policy_frame_calls_ << ',' << trust_after << ',' << c.trust_ok << ','
        << c.need_converge << ',' << c.pose_ok << ',' << c.update_accepted << ','
        << c.tracked << ',' << c.constraints << ',' << nan(c.rmse_px) << ','
        << nan(c.condition) << ',' << nan(c.degeneracy) << ','
        << c.degeneracy_valid << ',' << c.navigation_apply_allowed << ','
        << c.holdout_count << ','
        << nan(c.holdout_before_rmse) << ',' << nan(c.holdout_after_rmse) << ','
        << c.holdout_passed << ',' << c.rot_step_rad << ',' << c.pos_step_m << ','
        << c.covariance_rot.maxCoeff() << ',' << c.covariance_pos.maxCoeff() << ','
        << d.age_sec << ',' << d.interval_sec << ',' << d.info_ratio_effective << ','
        << d.rot_sigma_rad << ',' << d.pos_sigma_m << ',' << d.allowed << ','
        << applied << ",\"" << d.reason << "\",\""
        << snapshot.diagnostics.holdout_reason << "\",\""
        << snapshot.diagnostics.update_rejection_reason << "\","
        << nan(snapshot.diagnostics.solved_dx_norm) << ','
        << (debug ? debug->iterations : 0) << ','
        << (debug ? debug->initial_rot_norm : 0.0) << ','
        << (debug ? debug->initial_pos_norm : 0.0) << ','
        << (debug ? debug->final_rot_norm : 0.0) << ','
        << (debug ? debug->final_pos_norm : 0.0) << ','
        << (debug ? debug->p_before.x() : 0.0) << ','
        << (debug ? debug->p_before.y() : 0.0) << ','
        << (debug ? debug->p_before.z() : 0.0) << ','
        << (debug ? debug->p_after.x() : 0.0) << ','
        << (debug ? debug->p_after.y() : 0.0) << ','
        << (debug ? debug->p_after.z() : 0.0) << ','
        << (debug ? debug->p_target.x() : 0.0) << ','
        << (debug ? debug->p_target.y() : 0.0) << ','
        << (debug ? debug->p_target.z() : 0.0) << ','
        << (debug ? debug->v_before.norm() : 0.0) << ','
        << (debug ? debug->v_after.norm() : 0.0) << ','
        << (debug ? debug->bg_before.norm() : 0.0) << ','
        << (debug ? debug->bg_after.norm() : 0.0) << ','
        << (debug ? debug->ba_before.norm() : 0.0) << ','
        << (debug ? debug->ba_after.norm() : 0.0) << ','
        << c.geometric_holdout_count << ','
        << nan(c.geometric_holdout_before_rmse) << ','
        << nan(c.geometric_holdout_after_rmse) << ','
        << nan(c.geometric_holdout_improved_frac) << ','
        << nan(c.geometric_holdout_median_gain_px) << ','
        << c.klt_rejected_fb << ',' << c.depth_valid << ','
        << c.reprojection_candidates << ',' << c.reprojection_rejected_pixel << ','
        << nan(c.spread) << ',' << nan(c.bias_px) << ','
        << nan(c.H_eig_min) << ',' << nan(c.H_eig_max) << ','
        << c.holdout_grid_cells << ',' << c.solve_grid_cells << ','
        << nan(c.holdout_grid_max_frac) << ','
        << nan(c.holdout_grid_entropy) << ','
        << nan(c.pixel_outlier_ratio) << '\n';
    injection_trace_.flush();
    (void)snapshot;
  }

  double consumeLastExternalMs() {
    const double value = last_external_ms_;
    last_external_ms_ = 0.0;
    return value;
  }

  void recordProcessFrame(double total_ms) {
    const std::uint64_t frame = static_cast<std::uint64_t>(frame_num_);
    if (frame == last_timed_frame_) return;  // empty process() poll, not a new LIO frame
    last_timed_frame_ = frame;
    auto* pipeline = pipeline_.load();
    if (pipeline == nullptr) return;
    const double stamp = eskf() ? eskf()->GetTime() : 0.0;
    pipeline->recordHostFrameTiming(stamp, total_ms, consumeLastExternalMs(),
                                    last_injected_frame_ ==
                                        static_cast<std::uint64_t>(frame_num_));
  }
  void onLioOutput(const OutputData& data) override {
    auto* pipeline = pipeline_.load();
    if (pipeline == nullptr) {
      return;
    }
    // 位姿：等价于原 lio/odom（pub_odom 仅在非 undistort-only 帧发布）。
    if (!data.is_undistort_only) {
      Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
      T_wl.block<3, 3>(0, 0) = data.state.R.R().cast<double>();
      T_wl.block<3, 1>(0, 3) = data.state.p.cast<double>();
      pipeline->submitOdom(T_wl, data.state.timestamp);
    }

    // 世界系点云：仅视觉定位或彩色特征-位姿绑定需要；默认 production 两者
    // 都关闭时不复制这份大点云。undistort-only 帧是雷达系，不能用。
    if ((pipeline->visualLocalizationEnabled() ||
         pipeline->colorFeaturePoseRefineEnabled()) &&
        !data.is_undistort_only && data.has_world_pc && data.world_pc) {
      std::vector<Eigen::Vector3d> points;
      points.reserve(data.world_pc->size());
      for (const auto& p : data.world_pc->points) {
        points.emplace_back(p.x, p.y, p.z);
      }
      pipeline->submitWorldCloud(points);
    }

    // 退化签名：等价于原 /lio/degeneracy 话题载荷（该话题在原树中并未发布）。
    if (pipeline->visualLocalizationEnabled()) {
      const DegeneracySnapshot snap = degeneracySnapshot();
      if (snap.ok) {
      superlivo_common::DegeneracySignature sig;
      // 快照里的 cond 就是 trans_only 模式的平移块条件数（cond_t）；
      // 6 维条件数在单体内没有单独保留，这里同步填入，仅用于 valid() 判定。
      sig.cond6 = snap.cond;
      sig.cond_t = snap.cond;
      sig.axes = snap.axes;
      sig.active = snap.active;
      const Eigen::Vector3d dir(snap.dir_w.cast<double>());
      sig.dir = dir.norm() > 1e-6 ? dir.normalized() : Eigen::Vector3d::Zero();
        pipeline->submitDegeneracy(sig);
      }
    }
  }

  void onDenseCloud(const BASIC::CloudPtr& cloud, double stamp,
                    double receive_time) override {
    onDenseCloudWithPose(cloud, stamp, receive_time, nullptr);
  }

  void onDenseCloudPose(const BASIC::CloudPtr& cloud, double stamp,
                        double receive_time, const BASIC::SE3& T_wb) override {
    onDenseCloudWithPose(cloud, stamp, receive_time, &T_wb);
  }

 private:
  void onDenseCloudWithPose(const BASIC::CloudPtr& cloud, double stamp,
                            double receive_time, const BASIC::SE3* scan_T_wb) {
    auto* pipeline = pipeline_.load();
    if (pipeline == nullptr || !cloud) {
      return;
    }
    // ---- 图像-雷达时钟偏移：一次性标定后冻结 ----
    // 硬件同步后雷达钟（GPS/PPS 授时）与宿主钟只差一个固定量，不存在缓慢漂移，
    // 因此不再需要持续 EMA 跟踪。此处只是"兜底"估计路径：正常情况下 IMU 回调
    // （setupMonolithIo 里订阅 /livox/imu，小包、无 LIO 处理延迟）会先完成标定，
    // 这个共享标定器随后 ready，云路径自动跳过。dense 云已被 LIO 处理过，到达
    // 延迟 0.1~0.6 s 且抖动大，只用它兜底。
    // 回放 bag 时必须关闭（receive_time 是宿主墙钟、stamp 是录制时的传感器钟，
    // 差值无意义），改用参数 img_time_offset 手填实测值。
    if (clock_calib_en_ && calib_ && !calib_->ready() && receive_time > 0.0) {
      if (calib_->add(stamp - receive_time)) {
        image_time_offset_ = calib_->offset();
        pipeline->setImageTimeOffset(image_time_offset_);
        RCLCPP_INFO(rclcpp::get_logger("dense_lag"),
                    "[ClockCalib] 图像-雷达时钟偏移=%.3f s（dense 云高分位兜底），已冻结",
                    image_time_offset_);
      }
    }
    if (!clock_calib_en_) {
      image_time_offset_ = pipeline->imageTimeOffset();
    } else if (calib_ && calib_->ready()) {
      image_time_offset_ = calib_->offset();
    }
    // 诊断：dense 云到达时的端到端延迟（含 LIO 处理），每 20 帧打一次。
    static std::atomic<std::uint64_t> lag_count{0};
    const auto lag_n = lag_count.fetch_add(1, std::memory_order_relaxed) + 1;
    if (pipeline->debugEnabled() && lag_n % 20 == 1) {
      const double wall_now = std::chrono::duration<double>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count();
      RCLCPP_INFO(rclcpp::get_logger("dense_lag"),
                  "[DenseLag] n=%lu stamp=%.3f 标定后残差=%.3fs LIO延迟=%.3fs size=%zu",
                  static_cast<unsigned long>(lag_n), stamp,
                  wall_now - (stamp - image_time_offset_),
                  receive_time > 0.0 ? wall_now - receive_time : -1.0, cloud->size());
    }
    if (pipeline->colorOutputEnabled()) {
      std::vector<Eigen::Vector3f> points;
      points.reserve(cloud->size());
      for (const auto& p : cloud->points) {
        points.emplace_back(p.x, p.y, p.z);
      }
      Eigen::Matrix4d scan_T_wl = Eigen::Matrix4d::Identity();
      if (scan_T_wb != nullptr) scan_T_wl = scan_T_wb->T().cast<double>();
      pipeline->submitBodyCloud(std::move(points), stamp,
                                scan_T_wb != nullptr ? &scan_T_wl : nullptr);
    }
  }

 private:
  std::atomic<superlivo_a::VisualPipeline*> pipeline_{nullptr};
  double image_time_offset_{0.0};
  std::shared_ptr<ClockOffsetCalib> calib_;
  bool clock_calib_en_{true};
  bool inject_enable_{false};
  std::uint64_t last_inject_frame_{std::numeric_limits<std::uint64_t>::max()};
  double inject_max_dt_{0.15};
  double inject_sigma_rot_{0.0017};  ///< 0.1°
  double inject_sigma_pos_{0.005};   ///< 5 mm
  double last_external_ms_{0.0};
  std::uint64_t last_injected_frame_{std::numeric_limits<std::uint64_t>::max()};
  double last_injected_stamp_{-1.0};
  superlivo_a::EskfInjectionPolicyOptions injection_policy_;
  std::string injection_trace_path_;
  std::ofstream injection_trace_;
  std::ofstream sync_trace_;
  double sync_timeout_ms_{40.0};
  StagedCommitTrace staged_trace_;
  std::mutex candidate_mutex_;
  superlivo_a::FactorSnapshot latest_candidate_;
  bool have_candidate_{false};
  std::uint64_t policy_frame_{std::numeric_limits<std::uint64_t>::max()};
  int policy_frame_calls_{0};
  std::uint64_t policy_evaluated_sequence_{0};
  PoseUpdateDebug last_pose_debug_;
  std::uint64_t last_timed_frame_{std::numeric_limits<std::uint64_t>::max()};

 public:
  void setClockCalibEnabled(bool en) { clock_calib_en_ = en; }
};

/// 建立订阅/发布器并接上流水线回调。
std::shared_ptr<MonolithVisualIo> setupMonolithIo(
    LI2Sup::ROSWrapper& node, std::shared_ptr<superlivo_a::VisualPipeline> pipeline,
    std::shared_ptr<ClockOffsetCalib> clock_calib) {
  auto io = std::make_shared<MonolithVisualIo>();

  io->colored_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>(
      "super_livo_visual_a/colored_cloud", rclcpp::SensorDataQoS());
  io->odom_pub = node.create_publisher<nav_msgs::msg::Odometry>(
      "super_livo_visual_a/odom", rclcpp::SensorDataQoS());
  io->path_pub = node.create_publisher<nav_msgs::msg::Path>(
      "super_livo_visual_a/path", rclcpp::SensorDataQoS());
  io->path_msg.header.frame_id = "world";

  // ---- 输出回调（在流水线工作线程里执行，rclcpp 发布是线程安全的） ----
  auto colored_pub = io->colored_pub;
  // 发布节流：A_PUB_MIN_INTERVAL=1.0 表示最多每秒发一帧（RViz 监看用）。
  double pub_min_interval = 0.0;
  if (const char* env = std::getenv("A_PUB_MIN_INTERVAL")) {
    pub_min_interval = std::atof(env);
  }
  auto last_pub_wall = std::make_shared<std::atomic<double>>(0.0);
  pipeline->setColoredCloudCallback(
      [colored_pub, pub_min_interval, last_pub_wall](const std::vector<colorizer::ColoredPoint>& points, double stamp) {
        if (pub_min_interval > 0.0) {
          const double now = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count();
          const double prev = last_pub_wall->load(std::memory_order_relaxed);
          if (now - prev < pub_min_interval) {
            return;
          }
          last_pub_wall->store(now, std::memory_order_relaxed);
        }
        pcl::PointCloud<pcl::PointXYZRGB> cloud;
        cloud.reserve(points.size());
        const auto clamp_u8 = [](float v) {
          return static_cast<std::uint8_t>(std::clamp(v, 0.0F, 255.0F));
        };
        for (const auto& cp : points) {
          pcl::PointXYZRGB p;
          p.x = cp.xyz.x();
          p.y = cp.xyz.y();
          p.z = cp.xyz.z();
          p.r = clamp_u8(cp.rgb.x());
          p.g = clamp_u8(cp.rgb.y());
          p.b = clamp_u8(cp.rgb.z());
          cloud.push_back(p);
        }
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(cloud, msg);
        msg.header.stamp = toRosStamp(stamp);
        // 点仍在 LiDAR 系；Super-LIO 把该坐标系命名为 "imu"（world->imu 有 TF）。
        msg.header.frame_id = "imu";
        colored_pub->publish(msg);
      });

  auto odom_pub = io->odom_pub;
  auto path_pub = io->path_pub;
  pipeline->setOdomCallback([io, odom_pub, path_pub](const Eigen::Matrix4d& T_wl,
                                                     double stamp) {
    const auto ros_stamp = toRosStamp(stamp);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = ros_stamp;
    odom.header.frame_id = "world";
    odom.child_frame_id = "lidar";
    odom.pose.pose.position.x = T_wl(0, 3);
    odom.pose.pose.position.y = T_wl(1, 3);
    odom.pose.pose.position.z = T_wl(2, 3);
    const Eigen::Quaterniond q(T_wl.block<3, 3>(0, 0));
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    io->path_msg.header.stamp = ros_stamp;
    io->path_msg.poses.push_back(pose);
    path_pub->publish(io->path_msg);
  });

  const auto logger = node.get_logger();
  pipeline->setLogCallback(
      [logger](superlivo_a::VisualPipeline::LogLevel level, const std::string& msg) {
        switch (level) {
          case superlivo_a::VisualPipeline::LogLevel::kInfo:
            RCLCPP_INFO(logger, "%s", msg.c_str());
            break;
          case superlivo_a::VisualPipeline::LogLevel::kWarn:
            RCLCPP_WARN(logger, "%s", msg.c_str());
            break;
          case superlivo_a::VisualPipeline::LogLevel::kError:
            RCLCPP_ERROR(logger, "%s", msg.c_str());
            break;
        }
      });

  // 启动期确认关键着色开关（构造函数里的 log 早于回调注册，会被丢弃）
  RCLCPP_INFO(node.get_logger(), "[visual_a] voxel_outlier_filter=%s min_nb=%d",
              getOrDeclare<bool>(node, vp("color.voxel_outlier_filter"), false) ? "true"
                                                                               : "false",
              getOrDeclare<int>(node, vp("color.voxel_outlier_min_nb"), 6));

  // ---- 图像订阅（专属节点 + 独立 executor 线程） ----
  // 图像回调本身只做一次浅拷贝入队（微秒级），但实测在 6 线程 MultiThreadedExecutor
  // 上图像仍只取到约 4~6 Hz，而同机独立进程探针能收到 9.6 Hz：LIO 的 lidar/imu
  // 回调与 2 ms 处理定时器长期占住共享 executor 线程，图像样本来不及被取走，
  // 在 DDS 侧按 RELIABLE depth 被覆盖/迟到，进而导致大量点云"无图像可配"。
  // 这里把图像订阅放到专属节点上，用单独线程常驻 spin，样本一到就入队。
  const std::string image_topic =
      getOrDeclare<std::string>(node, vp("image_topic"), "/left_camera/image");
  // 默认 RELIABLE：实测本机 3.9 MB 大图在 CPU 饱和时，BEST_EFFORT 订阅端
  // 只能收到约 2 Hz（分片丢失）。深度是吞吐的直接杠杆：同机最小探针在
  // depth=2/4/10 下分别只能收到 6.9/7.5/8.6 Hz，depth 深一点才能避免写端
  // 流控与覆盖。加深后迟到的帧由下面的「采集时刻过期丢弃」拦在入队前，
  // 不会进入流水线浪费 CPU。
  const bool image_qos_reliable = getOrDeclare<bool>(node, vp("image.qos_reliable"), true);
  const int image_qos_depth = std::max(1, getOrDeclare<int>(node, vp("image.qos_depth"), 10));
  // 输入图像的字节通道顺序。相机/录包端若把 R/B 搞反（例如海康 BayerGB8 误按
  // GB 相位解码却标成 bgr8），图像与彩色点云会整幅红蓝互换。这里给回放/兼容
  // 留一个出口：channel_order=rgb 时按 RGB→BGR 纠正一次，之后全链路仍是 BGR。
  const std::string image_channel_order =
      getOrDeclare<std::string>(node, vp("image.channel_order"), "bgr");
  const bool image_is_rgb = (image_channel_order == "rgb");
  // 相机 header.stamp 是采集时刻的宿主墙钟（SDK host timestamp），因此可以
  // 直接算端到端"采集龄"。超过阈值说明是 DDS/队列积压出来的旧帧，直接丢弃：
  // 它既配不上当前点云，也会把后面的点云挤到超时。
  const double image_max_age = getOrDeclare<double>(node, vp("image.max_age_sec"), 0.30);
  const auto image_clock = node.get_clock();
  io->image_node = std::make_shared<rclcpp::Node>("super_livo_image_ingest");

  // ---- 共享内存大图通道（优先）/ DDS 话题（回退）----
  // shm 模式彻底绕开 3.9 MB 图像的 DDS 传输：相机写 /dev/shm 环形槽，这里用
  // 轻量轮询（默认 2 ms）读最新帧。慢消费时自动跳帧，不会反压相机。
  const bool shm_enable = getOrDeclare<bool>(node, vp("image.shm_enable"), false);
  if (shm_enable) {
    const std::string shm_name =
        getOrDeclare<std::string>(node, vp("image.shm_name"), "/superlivo_cam_image");
    const int poll_ms = std::max(1, getOrDeclare<int>(node, vp("image.shm_poll_ms"), 2));
    io->shm_reader = std::make_shared<hik_shm::ShmImageReader>(shm_name);
    const auto shm_logger = node.get_logger();
    io->shm_timer = io->image_node->create_wall_timer(
        std::chrono::milliseconds(poll_ms),
        [reader = io->shm_reader, pipeline, shm_logger, image_clock, image_max_age,
         image_is_rgb]() {
          cv::Mat bgr;
          double stamp = 0.0;
          if (!reader->tryRead(bgr, stamp)) {
            return;
          }
          // 采集龄保护：与 DDS 路径同口径，丢弃积压的旧帧。
          if (image_max_age > 0.0 && stamp > 1e8) {
            const double age = image_clock->now().seconds() - stamp;
            if (age > image_max_age) {
              static std::atomic<std::uint64_t> dropped{0};
              const auto n = dropped.fetch_add(1) + 1;
              RCLCPP_WARN_THROTTLE(shm_logger, *image_clock, 5000,
                                   "丢弃过期图像(shm)：age=%.2fs 阈值=%.2fs 累计=%lu",
                                   age, image_max_age, static_cast<unsigned long>(n));
              return;
            }
          }
          // 采集端若实际按 RGB 顺序写槽，这里纠正一次（全链路其余部分仍是 BGR）。
          if (image_is_rgb) {
            cv::Mat fixed;
            cv::cvtColor(bgr, fixed, cv::COLOR_RGB2BGR);
            bgr = fixed;
          }
          // bgr 为自有缓冲的 cv::Mat，submitImage 浅拷贝入队时其引用计数保活。
          pipeline->submitImage(bgr, stamp);
        });
    RCLCPP_INFO(shm_logger, "图像来源：共享内存 %s（轮询 %d ms，DDS 大图已关闭）",
                shm_name.c_str(), poll_ms);
  } else {
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group =
      io->image_node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto image_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(image_qos_depth)));
  if (image_qos_reliable) {
    image_qos.reliable();
  } else {
    image_qos.best_effort();
  }
  const auto image_logger = node.get_logger();
  io->image_sub = io->image_node->create_subscription<sensor_msgs::msg::Image>(
      image_topic, image_qos,
      [pipeline, image_logger, image_clock, image_max_age, image_is_rgb](
          const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
#ifndef SUPER_LIVO_SURF_EXPERIMENT
        try {
#endif
          const double stamp = rclcpp::Time(msg->header.stamp).seconds();
          // 采集龄保护：stamp 量级异常（仿真/bag 用 0 时刻）时不做判断。
          if (image_max_age > 0.0 && stamp > 1e8) {
            const double age = image_clock->now().seconds() - stamp;
            if (age > image_max_age) {
              static std::atomic<std::uint64_t> dropped{0};
              const auto n = dropped.fetch_add(1) + 1;
              RCLCPP_WARN_THROTTLE(image_logger, *image_clock, 5000,
                                   "丢弃过期图像：age=%.2fs 阈值=%.2fs 累计=%lu",
                                   age, image_max_age,
                                   static_cast<unsigned long>(n));
              return;
            }
          }
          // 轻量传递：bgr8 消息零拷贝，直接构造引用消息内存的浅拷贝 Mat，
          // 把消息 ConstSharedPtr 作为 keepalive 交给 pipeline（随事件消费完释放）；
          // 其他编码退化为一次 toCvCopy（Mat 自有缓冲，无需 keepalive）。
          if (msg->encoding == sensor_msgs::image_encodings::BGR8 && !image_is_rgb) {
            cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         CV_8UC3, const_cast<uint8_t*>(msg->data.data()), msg->step);
            pipeline->submitImage(view, stamp, msg);
          } else if (msg->encoding == sensor_msgs::image_encodings::BGR8) {
            // 数据实际是 RGB 顺序（采集端标错）：纠正一次后入队。
            cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         CV_8UC3, const_cast<uint8_t*>(msg->data.data()), msg->step);
            cv::Mat bgr;
            cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
            pipeline->submitImage(bgr, stamp);
          } else if (msg->encoding == sensor_msgs::image_encodings::RGB8) {
            cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         CV_8UC3, const_cast<uint8_t*>(msg->data.data()), msg->step);
            cv::Mat bgr;
            cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
            pipeline->submitImage(bgr, stamp);
          } else if (msg->encoding == sensor_msgs::image_encodings::MONO8) {
            cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         CV_8UC1, const_cast<uint8_t*>(msg->data.data()), msg->step);
            cv::Mat bgr;
            cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
            pipeline->submitImage(bgr, stamp);
          } else {
#ifdef SUPER_LIVO_SURF_EXPERIMENT
            RCLCPP_WARN_THROTTLE(image_logger, *image_clock, 5000,
                                 "SURF 实验构建暂不支持图像编码 %s", msg->encoding.c_str());
            return;
#else
            const cv_bridge::CvImagePtr cv_ptr =
                cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            if (!cv_ptr || cv_ptr->image.empty()) {
              return;
            }
            pipeline->submitImage(cv_ptr->image, stamp);
#endif
          }
#ifndef SUPER_LIVO_SURF_EXPERIMENT
        } catch (const cv_bridge::Exception& e) {
          static rclcpp::Clock throttle_clock;
          RCLCPP_WARN_THROTTLE(image_logger, throttle_clock, 5000,
                               "cv_bridge 转换失败: %s", e.what());
        }
#endif
      },
      sub_options);
  RCLCPP_INFO(node.get_logger(), "图像通道顺序：%s%s", image_channel_order.c_str(),
              image_is_rgb ? "（按 RGB→BGR 纠正）" : "");
  }

  // ---- 雷达 IMU 时钟标定 ----
  // dense 云到达时已被 LIO 处理（延迟 0.1~0.6 s 且随 CPU 负载抖动），用它估
  // "雷达钟 - 宿主钟"会把这段延迟算进时钟差，导致着色位姿取错时刻。IMU 与雷达
  // 帧同一设备钟域、消息小、几乎无处理延迟，是更干净的标定源：
  //   est = imu_stamp - 宿主到达 = C - 传输延迟，延迟恒正 ⇒ 取高分位逼近 C。
  // 收齐样本后冻结（硬件 GPS/PPS 授时下偏移不漂移），不再逐帧更新。
  if (clock_calib) {
    const std::string imu_topic =
        getOrDeclare<std::string>(node, "lio.ros.imu_topic", "/livox/imu");
    io->clock_imu_sub = node.create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS(),
        [clock_calib, pipeline, clock = node.get_clock()](
            const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
          if (clock_calib->ready()) {
            return;
          }
          const double s = rclcpp::Time(msg->header.stamp).seconds();
          if (!(s > 0.0)) {
            return;
          }
          const double est = s - clock->now().seconds();
          if (!std::isfinite(est) || std::abs(est) > 1e10) {
            return;
          }
          if (clock_calib->add(est)) {
            pipeline->setImageTimeOffset(clock_calib->offset());
            RCLCPP_INFO(rclcpp::get_logger("dense_lag"),
                        "[ClockCalib] 图像-雷达时钟偏移=%.3f s（雷达 IMU %zu 帧高分位），"
                        "已冻结",
                        clock_calib->offset(), clock_calib->count());
          }
        });
  }

  // ---- 可选：独立相机位姿源（color.cam_odom_topic） ----
  const std::string cam_odom_topic =
      getOrDeclare<std::string>(node, vp("color.cam_odom_topic"), "");
  if (!cam_odom_topic.empty()) {
    if (auto* pipeline_ptr = pipeline.get()) {
      pipeline_ptr->setColorExternalCamPoseEnabled(true);
    }
    io->cam_odom_sub = node.create_subscription<nav_msgs::msg::Odometry>(
        cam_odom_topic, rclcpp::SensorDataQoS(),
        [pipeline](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
          Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
          if (odomToMatrix(*msg, T_wl)) {
            pipeline->submitCamOdom(T_wl, rclcpp::Time(msg->header.stamp).seconds());
          }
        });
  }

  // ---- 周期性彩色地图落盘 ----
  const double save_interval =
      getOrDeclare<double>(node, vp("pcd.save_interval_sec"), 30.0);
  if (save_interval > 0.0) {
    io->save_timer = node.create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(save_interval)),
        [pipeline]() { pipeline->requestSaveColoredMap(); },
        node.getReportCallbackGroup());
  }

  return io;
}

}  // namespace

int runApp(int argc, char** argv) {
#ifdef _OPENMP
  // LIO（pclomp GICP）在主线程派生的 executor 线程上跑：把默认 OpenMP 线程数
  // 限制为 1，让 LIO 只占 1 个核；视觉 worker 线程内部再自行设成 3。
  omp_set_num_threads(1);
#endif
  rclcpp::init(argc, argv);

  // 先声明 pipeline 容器：保证它晚于 lio 析构（lio 内持 raw 指针）。
  std::shared_ptr<superlivo_a::VisualPipeline> pipeline;

  // ---- Super-LIO 主干（公共库）------------------------------------------
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>();
  // CPU 亲和性在 lio->init() 后、executor/图像线程创建前应用。
  // 注意：super_livo_visual 参数必须等 lio->init() 完成后再读取。
  // 在 ROSWrapper 加载 YAML/命令行之前 declare_parameter 会把默认值固化，
  // 导致后续 -p 覆盖失效（曾表现为 inject/reinject 读到相反值）。
  auto lio = std::make_shared<VisualASuperLIO>();
  lio->setROSWrapper(wrapper);
  wrapper->setSuperLIO(lio);
  lio->init();
  {
    const std::string cpu_set =
        getOrDeclare<std::string>(*wrapper, vp("runtime.cpu_set"), "");
    if (!cpu_set.empty()) {
      const auto cores = superlivo_a::parseCpuSet(cpu_set);
      if (cores.empty() || !superlivo_a::setCurrentThreadAffinity(cores)) {
        RCLCPP_ERROR(wrapper->get_logger(), "无法应用 runtime.cpu_set=%s", cpu_set.c_str());
        return 2;
      }
      RCLCPP_INFO(wrapper->get_logger(), "本轮 CPU 亲和性: %s", cpu_set.c_str());
    }
  }
  // 诊断用：dense 云时间戳换算到图像墙钟基准所需的偏移。
  lio->setImageTimeOffset(getOrDeclare<double>(*wrapper, vp("img_time_offset"), 0.1));
  // 在线时钟标定开关：实时跑默认开；回放 bag 必须关（手填 img_time_offset）。
  const bool clock_calib_en =
      getOrDeclare<bool>(*wrapper, vp("clock_calib_en"), true);
  lio->setClockCalibEnabled(clock_calib_en);
  // 共享的一次性时钟标定器：IMU（首选）与 dense 云（兜底）共用，先完成者生效。
  std::shared_ptr<ClockOffsetCalib> clock_calib;
  if (clock_calib_en) {
    clock_calib = std::make_shared<ClockOffsetCalib>(50, 0.9);
    lio->setClockCalib(clock_calib);
  }
  // Staged visual pose observations are the default LIVO output path. Pure
  // LIO, reinject-only and diagnostic runs must explicitly set inject=false.
  const bool inject_enabled = getOrDeclare<bool>(*wrapper, vp("inject"), true);
  superlivo_a::EskfInjectionPolicyOptions injection_policy;
  const std::string injection_mode = getOrDeclare<std::string>(
      *wrapper, vp("inject.mode"), inject_enabled ? "staged" : "off");
  if (!superlivo_a::injectionPolicyModeValid(injection_mode)) {
    throw std::invalid_argument("unknown inject.mode=" + injection_mode);
  }
  injection_policy.mode = inject_enabled ? injection_mode : "off";
  injection_policy.max_dt_sec =
      getOrDeclare<double>(*wrapper, vp("inject_max_dt"), 0.15);
  injection_policy.future_tolerance_sec =
      getOrDeclare<double>(*wrapper, vp("inject.future_tolerance_sec"), 0.005);
  injection_policy.min_interval_sec =
      getOrDeclare<double>(*wrapper, vp("inject.min_interval_sec"), 0.20);
  injection_policy.min_tracked =
      getOrDeclare<int>(*wrapper, vp("inject.min_tracked"), 40);
  injection_policy.min_constraints =
      getOrDeclare<int>(*wrapper, vp("inject.min_constraints"), 40);
  injection_policy.max_rmse_px =
      getOrDeclare<double>(*wrapper, vp("inject.max_rmse_px"), 8.0);
  injection_policy.max_condition =
      getOrDeclare<double>(*wrapper, vp("inject.max_condition"), 1.0e8);
  injection_policy.max_pixel_outlier_ratio =
      getOrDeclare<double>(*wrapper, vp("inject.max_pixel_outlier_ratio"), 1.0);
  injection_policy.require_holdout =
      getOrDeclare<bool>(*wrapper, vp("inject.require_holdout"), true);
  injection_policy.min_holdout_blocks =
      getOrDeclare<int>(*wrapper, vp("inject.min_holdout_blocks"), 6);
  // The same value is copied into pipeline navigation options below, so the
  // holdout evaluator does not silently retain a different early-return gate.
  injection_policy.max_holdout_rmse_px =
      getOrDeclare<double>(*wrapper, vp("inject.max_holdout_rmse_px"), 8.0);
  injection_policy.max_holdout_worsen_ratio =
      getOrDeclare<double>(*wrapper, vp("inject.max_holdout_worsen_ratio"), 0.10);
  injection_policy.require_navigation_apply =
      getOrDeclare<bool>(*wrapper, vp("inject.require_navigation_apply"), true);
  injection_policy.require_eskf_converged =
      getOrDeclare<bool>(*wrapper, vp("inject.require_eskf_converged"), true);
  injection_policy.diagnostic_only =
      getOrDeclare<bool>(*wrapper, vp("inject.diagnostic_only"), false);
  injection_policy.require_lidar_degraded =
      getOrDeclare<bool>(*wrapper, vp("inject.require_lidar_degraded"), true);
  injection_policy.min_degeneracy =
      getOrDeclare<double>(*wrapper, vp("inject.min_degeneracy"), 0.30);
  injection_policy.max_rot_step_rad =
      getOrDeclare<double>(*wrapper, vp("inject.max_rot_step_deg"), 1.0) *
      3.14159265358979323846 / 180.0;
  injection_policy.max_pos_step_m =
      getOrDeclare<double>(*wrapper, vp("inject.max_pos_step_m"), 0.05);
  injection_policy.info_ratio =
      getOrDeclare<double>(*wrapper, vp("inject.info_ratio"), 0.5);
  injection_policy.degenerate_info_boost =
      getOrDeclare<double>(*wrapper, vp("inject.degenerate_info_boost"), 2.0);
  injection_policy.rot_sigma_floor_rad =
      getOrDeclare<double>(*wrapper, vp("inject.rot_sigma_floor_deg"), 0.286) *
      3.14159265358979323846 / 180.0;
  injection_policy.pos_sigma_floor_m =
      getOrDeclare<double>(*wrapper, vp("inject.pos_sigma_floor_m"), 0.01);
  const std::string injection_trace = getOrDeclare<std::string>(
      *wrapper, vp("inject.trace_csv"), "");
  const bool injection_active = inject_enabled && injection_mode != "off";
  lio->setInjectEnabled(
      injection_active,
      injection_policy.max_dt_sec,
      getOrDeclare<double>(*wrapper, vp("inject_sigma_rot_deg"), 0.1),
      getOrDeclare<double>(*wrapper, vp("inject_sigma_pos"), 0.005));
  const double sync_timeout_ms =
      getOrDeclare<double>(*wrapper, vp("inject.sync_wait_timeout_ms"), 40.0);
  if (inject_enabled && injection_mode != "legacy") {
    lio->setInjectionPolicy(injection_policy, injection_trace, sync_timeout_ms);
  }

  // ---- 视觉支路开关 ------------------------------------------------------
  // 进程内钩子直推（唯一模式，无 DDS 回环；旧 topic 对照路径已删除）
  const bool embed_visual = getOrDeclare<bool>(*wrapper, vp("embed"), true);

  std::shared_ptr<MonolithVisualIo> io;
  if (!embed_visual) {
    RCLCPP_INFO(wrapper->get_logger(), "super_livo_visual.embed=false：只运行纯 LIO");
  } else {
    auto options = loadPipelineOptions(*wrapper);
    const bool staged_active = inject_enabled && injection_mode == "staged" &&
                               options.visual_localization_enabled;
    options.eskf_inject_enabled = inject_enabled && options.visual_localization_enabled;
    options.eskf_passive_pose =
        options.visual_localization_enabled &&
        (injection_mode == "shadow" || injection_mode == "gated" ||
         staged_active ||
         getOrDeclare<bool>(*wrapper, vp("inject.passive_pose"), false));
    options.eskf_independent_holdout = getOrDeclare<bool>(
        *wrapper, vp("inject.independent_holdout"),
        injection_mode == "shadow" || injection_mode == "gated" ||
        staged_active);
    options.factor_snapshot_after_update =
        injection_mode == "shadow" || injection_mode == "gated" ||
        staged_active;
    options.sync_eskf_commit = staged_active;
    options.sync_wait_timeout_ms = sync_timeout_ms;
    options.sync_image_max_dt_sec = getOrDeclare<double>(
        *wrapper, vp("inject.sync_image_max_dt_sec"), 0.06);
    options.navigation_safety.holdout_min_blocks =
        injection_policy.min_holdout_blocks;
    options.navigation_safety.holdout_max_worsen_ratio =
        injection_policy.max_holdout_worsen_ratio;
    options.navigation_safety.max_holdout_rmse_px =
        injection_policy.max_holdout_rmse_px;

    if (!options.visual_localization_enabled) {
      lio->setInjectEnabled(false, 0.15, 0.1, 0.005);
    }
    RCLCPP_INFO(wrapper->get_logger(),
                "A runtime.mode=%s color_output=%d debug=%d visual_localization=%d "
                "update_enable=%d reinject=%d color_undistort=%d raw_distorted=%d",
                options.runtime_mode.c_str(), options.color_output_enabled ? 1 : 0,
                options.debug_enable ? 1 : 0, options.visual_localization_enabled ? 1 : 0,
                options.update.enable ? 1 : 0, options.reinject ? 1 : 0,
                options.color_undistort_enabled ? 1 : 0,
                options.color_raw_distorted_sampling ? 1 : 0);
    pipeline = std::make_shared<superlivo_a::VisualPipeline>(options);
    if (injection_mode == "shadow" || injection_mode == "gated") {
      // Staged waits for the snapshot directly and must not overwrite the
      // asynchronous latest_candidate_ slot used by policy mode.
      pipeline->setFactorCallback(
          [lio](const superlivo_a::FactorSnapshot& snapshot) {
            lio->onInjectionCandidate(snapshot);
          });
    }
    io = setupMonolithIo(*wrapper, pipeline, clock_calib);
    lio->setPipeline(pipeline.get());
    RCLCPP_INFO(wrapper->get_logger(),
                "Super-LIO → VisualPipeline 进程内直连（无 DDS）");
  }

  auto process_timer = wrapper->create_wall_timer(
      std::chrono::milliseconds(2),
      [lio]() {
        const auto start = std::chrono::steady_clock::now();
        lio->process();
        const double total_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        lio->recordProcessFrameTiming(total_ms);
      },
      wrapper->getProcessCallbackGroup());

  // 图像专属 executor：单线程常驻 spin，保证 10 Hz 大图样本一到达就被取走入队。
  rclcpp::executors::SingleThreadedExecutor image_executor;
  std::thread image_thread;
  if (io && io->image_node) {
    image_executor.add_node(io->image_node);
    image_thread = std::thread([&image_executor]() { image_executor.spin(); });
  }

  auto report_timer = wrapper->create_wall_timer(
      std::chrono::seconds(1),
      [lio]() { lio->periodicTimeReport(); },
      wrapper->getReportCallbackGroup());

  // 信号回调只请求退出；flush/join/PCD 保存统一在 spin 返回后的主线程执行，
  // 避免信号线程与 executor 同时关闭 rclcpp/流水线造成锁等待或悬空回调。
  rclcpp::on_shutdown([lio]() { lio->printTimeRecord(); });

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 6);
  executor.add_node(wrapper);
  executor.spin();

  // 断开钩子，避免 lio 线程在 pipeline 析构后仍访问它。
  lio->setPipeline(nullptr);

  // 先停图像线程再落盘：否则 shutdownAndSave() 期间仍可能有图像事件入队。
  if (image_thread.joinable()) {
    image_executor.cancel();
    image_thread.join();
  }

  // 兜底：shutdown 钩子挂在全局 context 上，与主线程的退出时序不保证有序
  // （实测两者可能并发）。这里再同步保存一次；shutdownAndSave() 幂等且
  // 会让后到者阻塞到落盘完成，确保进程退出前文件已经写好。
  if (pipeline) {
    pipeline->flush();
    pipeline->shutdownAndSave();
    RCLCPP_INFO(rclcpp::get_logger("visual_a_app"), "[彩色统计] %s",
                pipeline->statsString().c_str());
  }

  rclcpp::shutdown();
  return 0;
}

int main(int argc, char** argv) {
  try {
    return runApp(argc, argv);
  } catch (const std::invalid_argument& e) {
    RCLCPP_ERROR(rclcpp::get_logger("visual_a_app"), "配置错误: %s", e.what());
    return 2;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("visual_a_app"), "未处理异常: %s", e.what());
    return 1;
  }
}
