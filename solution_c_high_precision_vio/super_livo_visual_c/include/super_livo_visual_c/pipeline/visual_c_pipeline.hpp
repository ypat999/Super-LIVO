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
#include <unordered_set>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "super_livo_visual_c/backend/sliding_window.hpp"
#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/direct_tracker.hpp"
#include "super_livo_visual_c/frontend/metric_tracking.hpp"
#include "super_livo_visual_c/frontend/point_selector.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/factor/reprojection_factor.hpp"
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
  using FactorCallback = std::function<void(const FactorSnapshot&)>;
  using LogCallback = std::function<void(LogLevel, const std::string&)>;

  explicit VisualCPipeline(ParamSource& params);
  ~VisualCPipeline();

  VisualCPipeline(const VisualCPipeline&) = delete;
  VisualCPipeline& operator=(const VisualCPipeline&) = delete;

  void setOdomCallback(OdomCallback cb);
  /// Optional direct-observation export. Called on the VIO worker thread; the
  /// callee must copy or enqueue without blocking. Empty = no factor overhead.
  void setFactorCallback(FactorCallback cb);
  void setLogCallback(LogCallback cb);
  /// Optional ROS-free query for an already validated LIO metric optical-axis
  /// camera z at the CURRENT new-KF stamp and rectified pixel. Used only in
  /// kVio for ref0 landmarks when depth.use_external_metric=true. The callback
  /// must not mix world frames and should return promptly on the VIO worker.
  void setExternalDepthCallback(ExternalDepthCallback cb);
  /// Optional read-only LIO pose query. Setting it does not implicitly enable
  /// metric mode; depth.lio_metric=true is still required. The callback runs on
  /// the C worker and must return an interpolated pose, never extrapolate or
  /// clamp, with out.stamp exactly equal to the requested stamp.
  void setMetricPoseCallback(MetricPoseCallback cb);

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
  void handleLioMetric(const PyramidPtr& pyr, double stamp);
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
  /// 更新传播基准。速度更新分三种（Iteration8c）：
  ///   kDiff  —— 健康跟踪帧，位姿差分定速；
  ///   kKeep  —— imu_dominant / 重建帧：平移不可信但速度不应衰减（8b 实测
  ///             衰减把死推速度 20 帧打到 ~0 → 位置冻结 → 基线<0.06m →
  ///             重建永久"无参考"→ 后 100s 零 KF 零地标）；
  ///   kDecay —— 完全失败帧：速度缓慢衰减，防匀速外推发散。
  ///   kImu   —— 点池全灭失败帧：速度锚定 IMU 预积分增量（Iteration11）：
  ///             v(t1) = v(t0) + ∫(R·f + g_w)dt，加计直接量测速度变化，
  ///             不依赖视觉差分/BA，杜绝 kKeep 无限冻结。
  enum class VelMode { kDiff, kKeep, kDecay, kImu };
  void setPropRef(const Eigen::Isometry3d& T_w_i, double stamp, VelMode mode,
                  int visual_inliers = -1);
  void onKeyframeCreated(const KfPtr& kf, const std::vector<LmId>& tracked_lms,
                         const TrackResult& tr);
  void tryAlign();
  void applyAlignment(const AlignResult& r);
  // 静止段重力方向经陀螺积分传播到对齐窗口首 KF（VO 世界系）。失败返回 false。
  bool stillGravityRef(Eigen::Vector3d& g_vo_ref) const;
  void publishPose(const Eigen::Isometry3d& T_w_i, double stamp, bool initialized);
  void publishFactorSnapshot(
      double stamp, const std::vector<LmId>& point_lms,
      const std::vector<Eigen::Vector2d>& uvs,
      const std::vector<bool>& inliers, bool tracking_valid);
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
  // Candidate gate for existing landmarks. Normally identical to stereo_opt_;
  // VC_SCALED_DEPTH_GATE can scale it with the alignment for an isolated test.
  double track_min_depth_{0.4};
  double track_max_depth_{30.0};
  bool use_external_metric_depth_{false};
  bool lio_metric_{false};
  MetricTrackingOptions metric_opt_;
  std::unique_ptr<MetricFrontend> metric_frontend_;
  MetricPoseCallback metric_pose_cb_;
  long metric_pose_miss_{0};
  long metric_frame_count_{0};
  long metric_snapshot_count_{0};
  long metric_observation_count_{0};
  bool depth_diag_csv_{false};
  std::string depth_diag_csv_path_;
  BootstrapOptions bootstrap_opt_;
  // 后端
  EstimatorOptions est_opt_;
  int delay_marg_kfs_{8};
  double still_gyro_thresh_{0.05};
  // i16：bootstrap 锚定的 IMU 平移激励门限（去重力线加速度窗口均值，
  // m/s²）。晃动段 ~0.10，行走段 ≥0.38（Retail 全程实测），0.25 取 2× 余量。
  double min_acc_excitation_{0.25};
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
  // 8f 诊断：上一帧发布位姿（跳变检测用）
  Eigen::Isometry3d last_pub_T_w_i_{Eigen::Isometry3d::Identity()};
  double last_pub_stamp_{0.0};
  // ---- 帧间传播基准（成功帧与失败帧都推进）----
  Eigen::Isometry3d prop_ref_T_w_i_{Eigen::Isometry3d::Identity()};
  double prop_ref_stamp_{0.0};
  Eigen::Vector3d prop_ref_vel_w_{Eigen::Vector3d::Zero()};
  // 最近一次 kImu 死推帧是否 stance（Iteration17）：stance 期 ZUPT 允许速度
  // 下探到 0.05（i17 实测 0.25 下限把 tail 5 次 stance ZUPT 全部顶回 0.25，
  // 停步期 est 仍以 0.25 m/s 匀速外推）；8i 防冻结下限只对非 stance 生效。
  bool prop_stance_{false};
  // 死推加速度残差偏置·世界系（Iteration13，单位 m/s²）：stance 帧观测
  // dv_raw/dt（真实 Δv≈0 ⇒ 该值 = g_est−g_true + ba 投影，重力对齐残差
  // 1.36° 实测世界系常量 [-2.33,0.03,-0.03] m/s²），低通跟踪，每帧在预积分
  // 内扣除（dv − b·dt）——补偿作用不依赖 stance 检出率（Iteration11 速度
  // 级偏置在 stance 仅 3% 的 [110,125]s 无法收敛）。世界系观测无需 Rᵀ、
  // 不被姿态变化稀释（Iteration12 体系系模型的残余问题）；applyAlignment
  // 时随世界系旋转同步变换。
  Eigen::Vector3d anchor_ba_w_{Eigen::Vector3d::Zero()};
  double last_a_{1.0}, last_b_{0.0};
  int consec_fail_{0};  // 连续跟踪失败数（超阈重做 bootstrap）
  // 重建"无可用参考 KF"连续推迟计数（Iteration8c）：窗口 KF 基线全部超
  // [0.06,6.0]m 时参考门永远选不到 → 推迟无终止条件（8b 实测基线漂到 17m
  // 后重建推迟至轨迹结束）。连续 3 次即认定旧窗口整体失效，锚重建兜底。
  int reanchor_noref_streak_{0};
  // 重建"新地标不足 30"连续推迟计数（Iteration8d）：位姿失配时光度搜索凑不
  // 齐新点是常态（8d 实测推迟 80+ 次，每 10 帧 retry 一次直到轨迹结束）——
  // "下帧重试"没有终止条件。连续 4 次低产推迟即强制提交重建：锚重置到当前
  // 位姿后光度搜索从最新位姿重新开始，零新点也可提交（空窗期死推衔接）。
  int reanchor_lownew_streak_{0};
  // TUM 落盘开关：bootstrap 占位帧（Identity）不进轨迹，否则 bootstrap→锚定
  // 切换处会出现 120° 级轨迹撕裂污染 RPE（Iteration7 run1 实测）。
  bool tum_active_{false};
  // 旋转 IMU 一致性门（DM-VIO：帧间旋转由 IMU 主导）。视觉 GN 旋转与陀螺
  // 预积分残差 > max(5σ, rot_gate_deg) 时旋转取 IMU 值，该帧不落 KF/不记观测。
  double rot_gate_deg_{1.0};
  // 旋转 IMU 先验权重（DM-VIO coarse tracking）：λ = imu_rot_weight /
  // max(陀螺 1σ, 0.01rad)²，加进帧间光度 GN 的旋转块。0=关闭。
  double imu_rot_weight_{100.0};
  // Iteration25：视觉引导的世界系 IMU 残差偏置学习率（仅高内点 kDiff 帧）。
  // 0=关闭；Retail 实测 0.02 最佳（APE 7.90→5.12）。
  double vbias_alpha_{0.02};
  double vbias_t0_{0.0};
  bool vbias_t0_set_{false};
  // VIO 对齐后学习预热（秒）：起步段视觉/IMU 尺度尚未稳定，过早学习会把
  // 大残差写进偏置（i27 实测污染 10-30s，RPE_t1 0.886）。
  double vbias_warm_{20.0};
  int vbias_inlier_min_{40};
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
  // 静止段加计均值（Iteration14）：f_body = -Rᵀ·g_true（m/s²），实测倾角
  // 仅 1.1°。用途：VO 阶段 kImu 的重力方向先验 g_w = -g·f_body_norm（世界
  // 系=初始体系，T_w_i0=Identity）；bootstrap T_w_i0 旋转已回滚（1.1° 初值
  // 扰动会把运行推入混沌分支，i14v5 实测大回退）。
  Eigen::Vector3d acc_init_{Eigen::Vector3d::Zero()};
  bool acc_init_valid_{false};
  // acc_init_ 测量窗末端时间戳（Iteration15）：陀螺积分传播静止段重力方向到
  // 对齐窗口首 KF 的起点（拿起设备旋转使 acc_init_ 原始方向过时 ~90°，
  // i15v5 实测）。
  double acc_init_stamp_{0.0};
  // Iteration19：VO 世界系（=bootstrap 锚定相机/IMU 系，T_w_i0=T_c_i）中的
  // 重力向量。旧代码直接用 (0,0,-g)，但 T_i_c 是 ~90° 外参（相机光轴≈IMU
  // +x），VO 期 kImu 把重力画错方向 → res 虚高到 14 m/s²、速度/偏置被污染。
  Eigen::Vector3d g_vo_w_{0.0, 0.0, -9.7946};
  bool g_vo_w_valid_{false};
  int vio_dbg_frames_{0};  // 对齐后逐帧诊断打印剩余次数（Iteration4 调试）
  KfPtr latest_kf_;
  bool align_logged_{false};

  // ---- 统计 ----
  long stat_track_fail_{0};
  long stat_frames_published_{0};
  // Explicit external-metric-depth diagnostics. selected counts only ref0
  // candidates in the ordinary new-KF path (not mapping/reanchor/far-ref).
  struct ExternalDepthStats {
    long selected{0};
    long query{0};
    long external_valid{0};
    long external_used{0};
    long external_rejected_photo{0};
    long metric_rejected{0};
    long callback_miss{0};
    long fallback_photo_success{0};
    long ref0_created{0};
  } ext_depth_stats_;
  void writeDepthKfCsv(double stamp, KfId kf_id, int selected,
                       const ExternalDepthStats& before,
                       const ExternalDepthStats& after, int ref0_created,
                       int ref1_created, int n_new, int n_new_vio,
                       bool kf_committed, double base, double qmean);
  // ---- 跟踪失败分类统计（Task1）----
  long stat_track_ok_{0};
  long stat_reason_point_[static_cast<int>(TrackFailReason::kCount)]{};
  long stat_reason_frame_[static_cast<int>(TrackFailReason::kCount)]{};
  // 逐地标失败计数（识别少数长期失效地标占满失败数）
  std::unordered_map<LmId, long> lm_fail_count_;
  std::unordered_map<LmId, std::uint8_t> lm_fail_reason_;
  // ---- Iteration8：点池死点清理 ----
  // 连续 N 帧跟踪失败的地标已失效（host 图像陈旧/深度错），却仍占候选池：
  // 实测 top-20 老点每点连续失败 ~1150 次（rho 0.4-0.8m 永久 projection 失败），
  // 把失败原因直方图污染成 68% projection，且在 imu_dominant 主导期把有效
  // 新点挤出 max_track_points 抽样窗口。清理 = 恢复"池里都是可跟点"。
  static constexpr int kPoolCleanConsecFail = 8;  // 连续失败帧数阈值
  std::unordered_map<LmId, int> lm_consec_fail_;
  long stat_pool_retired_{0};
  long stat_pool_clean_events_{0};

  /// VIO 期把死推速度同步为 BA 估计的窗口末速度（8b）：曝光跳变段的视觉
  /// 差分速度方向错误，沿错误方向积分会让重建 searchDepth 结构性全灭
  /// （err=1e18、n_new=0 → 永久推迟重建）。BA 速度是最后可信的平移源。
  void syncPropVelFromBA();

  /// Iteration8f：清池前把当前成熟地标累积进历史点云（0.05m 体素去重）。
  int accumulateLandmarksToDump();
  /// Iteration28：用给定当前相机位姿在当前帧选点并做独立三角化建图。
  /// 只写 mapping_points_，不进入 VIO 后端。返回新增（体素去重后）点数。
  int buildMappingPoints(const PyramidPtr& pyr,
                         const Eigen::Isometry3d& T_w_c_cur);
  /// 导出按 LmId 保留最后坐标的地标点云为世界系 XYZ PCD。
  int writeLandmarksPcd(const std::string& path) const;

  // ---- 历史地标点云（i28 按 LmId 保留最后坐标）----
  std::unordered_map<LmId, Eigen::Vector3f> pcd_by_lm_;
  // 远参考补充点独立于后端地图：不进入 landmarks/BA/跟踪，仅用于建图导出。
  // key 使用全局唯一 LmId（由 estimator next_lm_id 分配，避免冲突）。
  struct MappingPoint {
    Eigen::Vector3d p_w;
    double depth{0.0};  // 三角化时当前相机系深度（飞点过滤用）
  };
  std::unordered_map<LmId, MappingPoint> mapping_points_;
  LmId next_mapping_id_{1 << 30};  // 与后端 LmId 空间隔离，不影响其编号
  // 每帧建图点按 0.05m 体素去重（沿用原 PCD 导出分辨率），避免同一物理点
  // 在数百帧中重复存储导致内存/文件膨胀。
  std::unordered_set<std::uint64_t> mapping_voxels_;

  /// 落盘 track_fail_stats.csv（shutdownAndSave 时调用，worker 已排空）。
  void dumpTrackDiagnostics();

  // ---- 输出 ----
  OdomCallback odom_cb_;
  FactorCallback factor_cb_;
  LogCallback log_cb_;
  ExternalDepthCallback external_depth_cb_;
  TumWriter tum_;
  std::uint64_t factor_sequence_{0};
  int factor_max_observations_{400};
  std::unordered_map<KfId, double> factor_host_stamps_;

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
