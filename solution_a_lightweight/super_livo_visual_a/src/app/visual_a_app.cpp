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

 protected:
  /// 每帧雷达观测之后调用：若有未被消费的视觉修正且时间差在窗口内，
  /// 以绝对扰动观测的形式写回 ESKF。
  void ExternalObserve() override {
    if (!inject_enable_) {
      return;
    }
    static std::atomic<std::uint64_t> n_call{0}, n_empty{0}, n_stale{0}, n_apply{0};
    const auto call = n_call.fetch_add(1, std::memory_order_relaxed) + 1;
    auto* pipeline = pipeline_.load();
    if (pipeline == nullptr) {
      return;
    }
    double stamp = 0.0;
    Eigen::Matrix4d T_delta = Eigen::Matrix4d::Identity();
    if (!pipeline->takeCorrection(stamp, T_delta)) {
      n_empty.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    const double age = eskf()->GetTime() - stamp;
    if (std::abs(age) > inject_max_dt_) {
      n_stale.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    n_apply.fetch_add(1, std::memory_order_relaxed);
    if (call % 50 == 0) {
      RCLCPP_INFO(rclcpp::get_logger("inject"),
                  "[Inject] 雷达帧=%lu 注入=%lu 无修正=%lu 超时窗=%lu (dt=%.3f)",
                  static_cast<unsigned long>(call),
                  static_cast<unsigned long>(n_apply.load()),
                  static_cast<unsigned long>(n_empty.load()),
                  static_cast<unsigned long>(n_stale.load()), age);
    }
    const Eigen::Matrix3d Rd = T_delta.block<3, 3>(0, 0);
    const Eigen::Vector3d td = T_delta.block<3, 1>(0, 3);
    const double srot = inject_sigma_rot_;
    const double spos = inject_sigma_pos_;
    // ESKF 的误差状态约定：R ← R·Exp(δθ)、p ← p + δp（右扰动 + 世界系平移）。
    // 首轮状态为 T_ref，固定目标为 T_target = T_delta·T_ref。每次迭代必须
    // 重新计算当前状态到该固定目标的剩余误差；若复用首轮 r，迭代器会把同一
    // 个 Rd/td 反复施加到新状态（真实 ESKF 4/8 次迭代测试已复现该发散）。
    const float sr2 = static_cast<float>(srot * srot);
    const float sp2 = static_cast<float>(spos * spos);
    BASIC::M6 V = BASIC::M6::Zero();
    V.block<3, 3>(0, 0) = Eigen::Matrix3f::Identity() * sr2;
    V.block<3, 3>(3, 3) = Eigen::Matrix3f::Identity() * sp2;
    const BASIC::M6 Vinv = V.inverse();
    bool target_ready = false;
    Eigen::Matrix3d R_target = Eigen::Matrix3d::Identity();
    Eigen::Vector3d p_target = Eigen::Vector3d::Zero();
    eskf()->UpdateObserve([&](const LI2Sup::ESKF::KFState& kf_state,
                              BASIC::M6& HTVH, BASIC::V6& HTVr) {
      const Eigen::Matrix3d R = kf_state.pose.R().cast<double>();
      const Eigen::Vector3d p = kf_state.pose.t().cast<double>();
      if (!target_ready) {
        R_target = Rd * R;
        p_target = Rd * p + td;
        target_ready = true;
      }
      Eigen::AngleAxisd aa(R.transpose() * R_target);
      Eigen::Matrix<double, 6, 1> residual = Eigen::Matrix<double, 6, 1>::Zero();
      residual.head<3>() = aa.angle() * aa.axis();
      residual.tail<3>() = p_target - p;
      HTVH = Vinv;
      HTVr = Vinv * residual.cast<float>();
    });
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
      pipeline->submitBodyCloud(std::move(points), stamp);
    }
  }

 private:
  std::atomic<superlivo_a::VisualPipeline*> pipeline_{nullptr};
  double image_time_offset_{0.0};
  std::shared_ptr<ClockOffsetCalib> calib_;
  bool clock_calib_en_{true};
  bool inject_enable_{false};
  double inject_max_dt_{0.15};
  double inject_sigma_rot_{0.0017};  ///< 0.1°
  double inject_sigma_pos_{0.005};   ///< 5 mm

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
  // 视觉修正写回 ESKF（默认关；打开后修正会改变 LIO 主干与建图位姿）。
  const bool inject_enabled = getOrDeclare<bool>(*wrapper, vp("inject"), false);
  lio->setInjectEnabled(
      inject_enabled,
      getOrDeclare<double>(*wrapper, vp("inject_max_dt"), 0.15),
      getOrDeclare<double>(*wrapper, vp("inject_sigma_rot_deg"), 0.1),
      getOrDeclare<double>(*wrapper, vp("inject_sigma_pos"), 0.005));

  // ---- 视觉支路开关 ------------------------------------------------------
  // 进程内钩子直推（唯一模式，无 DDS 回环；旧 topic 对照路径已删除）
  const bool embed_visual = getOrDeclare<bool>(*wrapper, vp("embed"), true);

  std::shared_ptr<MonolithVisualIo> io;
  if (!embed_visual) {
    RCLCPP_INFO(wrapper->get_logger(), "super_livo_visual.embed=false：只运行纯 LIO");
  } else {
    auto options = loadPipelineOptions(*wrapper);
    options.eskf_inject_enabled = inject_enabled && options.visual_localization_enabled;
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
    io = setupMonolithIo(*wrapper, pipeline, clock_calib);
    lio->setPipeline(pipeline.get());
    RCLCPP_INFO(wrapper->get_logger(),
                "Super-LIO → VisualPipeline 进程内直连（无 DDS）");
  }

  auto process_timer = wrapper->create_wall_timer(
      std::chrono::milliseconds(2),
      [lio]() { lio->process(); },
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
