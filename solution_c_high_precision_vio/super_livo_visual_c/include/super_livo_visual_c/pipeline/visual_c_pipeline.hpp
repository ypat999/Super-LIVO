// ============================================================================
// 方案 C · ROS 无关视觉流水线（独立单目 VIO）
// ----------------------------------------------------------------------------
// 与方案 B 的 VisualPipeline 同构：
//   ① submitImage / submitImu：事件入队立即返回（线程安全）；
//   ② 工作线程：FIFO 串行执行 rectify → 金字塔 → 阶段状态机
//      （kWaitAnchor → kBootstrap → kVo → kVio），全部算法状态仅此线程访问；
//   ③ 输出走回调（odom 样本），TUM 在退出时同步落盘。
// 不依赖 Super-LIO / LiDAR：只消费图像 + IMU。
// ============================================================================
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <deque>
#include <future>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "super_livo_visual_c/backend/sliding_window.hpp"
#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/direct_tracker.hpp"
#include "super_livo_visual_c/frontend/point_selector.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/imu/imu_buffer.hpp"
#include "super_livo_visual_c/init/vio_aligner.hpp"
#include "super_livo_visual_c/init/visual_bootstrap.hpp"
#include "super_livo_visual_c/keyframe/keyframe_selector.hpp"
#include "super_livo_visual_c/map/stereo_depth.hpp"
#include "super_livo_visual_c/trajectory/tum_writer.hpp"

namespace superlivo_c {

/// 参数读取抽象（与方案 B 同接口），由 app 用 ROS 参数实现。
class ParamSource {
 public:
  virtual ~ParamSource() = default;
  virtual bool getBool(const std::string& name, bool def) = 0;
  virtual int getInt(const std::string& name, int def) = 0;
  virtual double getDouble(const std::string& name, double def) = 0;
  virtual std::string getString(const std::string& name, const std::string& def) = 0;
  virtual std::vector<double> getDoubleArray(const std::string& name,
                                             const std::vector<double>& def) = 0;
};

class VisualCPipeline {
 public:
  enum class LogLevel { kInfo, kWarn, kError };
  using OdomCallback = std::function<void(const PoseSample&)>;
  using LogCallback = std::function<void(LogLevel, const std::string&)>;

  explicit VisualCPipeline(ParamSource& params);
  ~VisualCPipeline();

  VisualCPipeline(const VisualCPipeline&) = delete;
  VisualCPipeline& operator=(const VisualCPipeline&) = delete;

  void setOdomCallback(OdomCallback cb);
  void setLogCallback(LogCallback cb);

  /// BGR 或灰度图；stamp 为真实采集时刻（header + img_time_offset）。
  void submitImage(const cv::Mat& image, double stamp,
                   std::shared_ptr<const void> keepalive = nullptr);
  void submitImu(const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro,
                 double stamp);

  /// 排空队列（退出前补完尾段）。
  void flush();
  /// 同步落盘 TUM（幂等）。
  void shutdownAndSave();
  std::string statsString() const;

 private:
  enum class Stage { kWaitAnchor, kBootstrap, kVo, kVio };
  struct InputEvent {
    enum class Kind { kImage, kImu, kBarrier, kQuit };
    Kind kind{Kind::kQuit};
    cv::Mat image;
    std::shared_ptr<const void> keepalive;
    double stamp{0.0};
    Eigen::Vector3d acc{Eigen::Vector3d::Zero()};
    Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};
    std::shared_ptr<std::promise<void>> barrier;
  };

  void loadParameters(ParamSource& p);
  void workerLoop();
  void onImage(const cv::Mat& image, double stamp);
  void onImu(const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro, double stamp);
  void processFrame(const cv::Mat& gray8, double stamp);
  bool handleBootstrap(const cv::Mat& gray8, double stamp);
  void handleVoVio(const PyramidPtr& pyr, double stamp);
  /// 连续跟踪失败后重置滑窗/地标/bootstrap，重做初始化（世界系重新定义）。
  void resetToBootstrap();
  /// kVio 安全恢复（P2）：只重建视觉地图（地标池 / 观测图 / latest KF），
  /// 保留位姿、速度、bias、重力与已验证的米制尺度。
  void reanchorVisualMap(const PyramidPtr& pyr, double stamp,
                         const Eigen::Isometry3d& T_w_i);
  /// 帧间初始位姿传播：陀螺预积分定旋转 + 匀速外推定平移。
  /// IMU 覆盖不足时仅做匀速外推；间隔过大（>0.5s）放弃速度外推。
  /// dR_gyro_out/sigma_rot_out：本间隔陀螺旋转增量与 1σ（rad）；sigma<0 表示
  /// IMU 覆盖不足（旋转增量不可用）。window 为空时按 bg=0 积分（bootstrap/
  /// VO 阶段也要推进旋转，失败帧旋转冻结是旋转 HF 的主因）。
  bool propagateTo(double stamp, Eigen::Isometry3d& T_w_i_out,
                   Eigen::Matrix3d* dR_gyro_out = nullptr,
                   double* sigma_rot_out = nullptr);
  /// 更新传播基准（成功帧用跟踪位姿，失败帧用传播位姿也推进，避免初值冻结）。
  void setPropRef(const Eigen::Isometry3d& T_w_i, double stamp, bool observed);
  void onKeyframeCreated(const KfPtr& kf, const std::vector<LmId>& tracked_lms,
                         const TrackResult& tr);
  void tryAlign();
  void applyAlignment(const AlignResult& r);
  void publishPose(const Eigen::Isometry3d& T_w_i, double stamp, bool initialized);
  void logf(LogLevel lv, const char* fmt, ...) const;

  // ---- 参数 ----
  // 相机
  Pinhole cam_;
  double scale_{0.5};
  Eigen::Isometry3d T_i_c_{Eigen::Isometry3d::Identity()};
  // IMU 加速度换算（bag 单位 g → m/s²）
  double acc_scale_{9.80665};
  // 前端
  TrackerOptions tracker_opt_;
  SelectorOptions selector_opt_;
  KeyframeOptions kf_opt_;
  StereoDepthOptions stereo_opt_;
  BootstrapOptions bootstrap_opt_;
  // 后端
  EstimatorOptions est_opt_;
  int delay_marg_kfs_{8};
  double still_gyro_thresh_{0.05};
  // 输出
  std::string tum_save_dir_;
  bool enable_tf_{false};

  // ---- 模块 ----
  std::unique_ptr<DirectTracker> tracker_;
  std::unique_ptr<PointSelector> selector_;
  std::unique_ptr<KeyframeSelector> kf_selector_;
  std::unique_ptr<VisualBootstrap> bootstrap_;
  std::unique_ptr<SlidingWindowEstimator> estimator_;
  ImuBuffer imu_buf_;

  // ---- 状态机 ----
  Stage stage_{Stage::kWaitAnchor};
  KfId next_kf_id_{0};
  long kf_count_total_{0};
  long frame_count_{0};
  long align_attempts_{0};
  double last_pose_stamp_{0.0};
  Eigen::Isometry3d last_T_w_i_{Eigen::Isometry3d::Identity()};
  bool last_pose_valid_{false};
  // ---- 帧间传播基准（成功帧与失败帧都推进）----
  Eigen::Isometry3d prop_ref_T_w_i_{Eigen::Isometry3d::Identity()};
  double prop_ref_stamp_{0.0};
  Eigen::Vector3d prop_ref_vel_w_{Eigen::Vector3d::Zero()};
  double last_a_{1.0}, last_b_{0.0};
  int consec_fail_{0};  // 连续跟踪失败数（超阈重做 bootstrap）
  // TUM 落盘开关：bootstrap 占位帧（Identity）不进轨迹，否则 bootstrap→锚定
  // 切换处会出现 120° 级轨迹撕裂污染 RPE（Iteration7 run1 实测）。
  bool tum_active_{false};
  // 旋转 IMU 一致性门（DM-VIO：帧间旋转由 IMU 主导）。视觉 GN 旋转与陀螺
  // 预积分残差 > max(5σ, rot_gate_deg) 时旋转取 IMU 值，该帧不落 KF/不记观测。
  double rot_gate_deg_{1.0};
  // 旋转 IMU 先验权重（DM-VIO coarse tracking）：λ = imu_rot_weight /
  // max(陀螺 1σ, 0.01rad)²，加进帧间光度 GN 的旋转块。0=关闭。
  double imu_rot_weight_{100.0};
  int pyr_levels_{4};          // 金字塔层数（DSO 原版 6：覆盖大视差）
  long stat_rot_gate_{0};
  long stat_prop_no_imu_{0};   // propagateTo IMU 覆盖不足（旋转不推进）
  long stat_prop_bad_dt_{0};   // propagateTo 间隔异常（首帧/大丢帧）
  long stat_track_imu_dom_{0}; // IMU 主导 ok 帧数（光度内点<10 分级判定）
  // 静止段陀螺 bias 估计（kWaitAnchor 期 1s 窗口均值）。短窗口闭式解
  // （vio_aligner）在 0.8s KF 窗口内 bias 项与视觉旋转误差同量级，实测被
  // 污染到 0.056 rad/s（真实 0.003），propagateTo 用错 bg → 旋转 HF 主因。
  Eigen::Vector3d bg_init_{Eigen::Vector3d::Zero()};
  bool bg_init_valid_{false};
  int vio_dbg_frames_{0};  // 对齐后逐帧诊断打印剩余次数（Iteration4 调试）
  KfPtr latest_kf_;
  bool align_logged_{false};

  // ---- 统计 ----
  long stat_track_fail_{0};
  long stat_frames_published_{0};
  // ---- 跟踪失败分类统计（Task1）----
  long stat_track_ok_{0};
  long stat_reason_point_[static_cast<int>(TrackFailReason::kCount)]{};
  long stat_reason_frame_[static_cast<int>(TrackFailReason::kCount)]{};
  // 逐地标失败计数（识别少数长期失效地标占满失败数）
  std::unordered_map<LmId, long> lm_fail_count_;
  std::unordered_map<LmId, std::uint8_t> lm_fail_reason_;

  /// 落盘 track_fail_stats.csv（shutdownAndSave 时调用，worker 已排空）。
  void dumpTrackDiagnostics();

  // ---- 输出 ----
  OdomCallback odom_cb_;
  LogCallback log_cb_;
  TumWriter tum_;

  // ---- 线程设施 ----
  std::deque<InputEvent> queue_;
  std::mutex queue_mtx_;
  std::condition_variable queue_cv_;
  bool stop_{false};
  std::thread worker_;
  std::once_flag save_once_;
  std::atomic<bool> flush_requested_{false};
};

}  // namespace superlivo_c
