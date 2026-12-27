#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>

#include "super_livo_visual_a/constraint/degeneracy_gate.hpp"
#include "super_livo_visual_a/constraint/persistent_visual_anchor.hpp"
#include "super_livo_visual_a/combo/factor_snapshot_types.hpp"
#include "super_livo_visual_a/pipeline/future_pose_buffer.hpp"
#include "super_livo_visual_a/constraint/depth_association.hpp"
#include "super_livo_visual_a/constraint/reprojection_constraint.hpp"
#include "super_livo_visual_a/frontend/klt_frontend.hpp"
#include "super_livo_visual_a/frontend/voxel_patch_map.hpp"
#include "super_livo_visual_a/frontend/window_multiview_tracker.hpp"
#include "super_livo_visual_a/update/visual_update.hpp"
#include "super_livo_visual_a/navigation/visual_navigation_safety.hpp"
#include "pointcloud_colorizer/colorizer_pipeline.hpp"
#include "pointcloud_colorizer/voxel_color_median.hpp"
#include "super_livo_common/degeneracy_signature.hpp"
#include "super_livo_common/latency_timer.hpp"

namespace superlivo_a {

// ============================================================================
// 方案 A · ROS 无关视觉流水线
// ----------------------------------------------------------------------------
// 本类是 VisualANode 的"去 ROS 化"等价实现：所有输入都是普通类型（cv::Mat /
// Eigen::Matrix4d / std::vector），所有输出走 std::function 回调。
//
// 单体化后的数据流（进程内、无 DDS），内部四条线程：
//   ① submit*（ROS 回调 / SuperLIO 输出线程）：只把带类型的事件放进对应队列
//      （机体系点云进 color_queue_，其余进 input_queue_），零算法、立即返回；
//   ② 工作线程：按 FIFO 串行执行视觉定位算法（去畸变 + KLT/深度/重投影/门控/
//      更新），并把去畸变图像与位姿采样镜像进着色线程的缓存；
//   ③ 着色线程：消费点云队列，配对图像 → 投影上色 → 累积彩色地图，按 ColorSegment
//      增量移交落盘线程（与 VIO 并行，互不阻塞）；
//   ④ 落盘线程：只做彩色地图增量段合并 + PCD 写盘，落盘不再阻塞计算。
//   工作线程 ──► OdomCallback；着色线程 ──► ColoredCloudCallback ──► ROS 发布
//
// 为什么这样拆线程：
//   * 实测 RK3588 上单 worker 串行跑 VIO（~130ms/帧）+ 着色（10Hz）吞吐饱和，
//     排队超时丢弃上万事件、着色帧覆盖率仅 30%。着色链路与 VIO 只共享"图像 +
//     位姿缓存"这类只读输入，天然可并行，拆到独立线程后两者互不拖累。
//   * 算法状态按线程归属严格拆分：VIO 状态（frontend_/pose_cache_/pending_* 等）
//     仍只被工作线程无锁访问；彩色状态（pending_clouds_/colored_map_/median_map_）
//     只被着色线程访问。跨线程交接只经由加锁的镜像缓存（color_*_cache_）与
//     原子计数器，不给 worker 的 pose_cache_ 加锁共用。
//   * 整图 PCD 重写从计算线程挪到独立落盘线程，计算与 IO 互不阻塞。
//
// 算法模块（KLT/深度关联/重投影/门控/更新/上色）一行未改，全部沿用原参数语义。
// ============================================================================

/// 流水线配置（对应原 VisualANode::loadParameters() 的普通结构体版本）。
struct DynamicFilterOptions {
  bool enable{false};
  double max_speed_mps{1.5};
  double min_dt_sec{0.05};
  double max_keep_sec{2.0};
};

/// 在线时间偏差（temporal bias）估计选项。默认关闭；开启后在启动阶段用
/// KLT 当前像素与上一帧关联世界点投影的残差扫描标量时间偏移，有效帧足够后
/// 锁定并把该偏移并入图像曝光时刻（header_stamp + img_time_offset + bias）。
struct TemporalBiasOptions {
  bool enabled{false};
  int min_frames{20};
  int max_frames{40};
  int max_wait_frames{200};
  int min_tracks{25};
  double min_flow_px{0.8};
  double min_curve_range_px{0.10};
  double min_improvement_px{0.05};
  double max_best_residual_px{3.0};
  double search_min_ms{-15.0};
  double search_max_ms{25.0};
  double search_step_ms{1.0};
  double max_stability_ms{2.5};
  int stability_window{5};
  double max_pose_extrapolation_s{0.04};
  bool extrapolate_pose{true};
};

struct VisualPipelineOptions {
  // ---- 相机内参与畸变（scale 0.5 后） ----
  colorizer::CameraIntrinsics intrinsics;
  std::vector<double> distortion{-0.076160, 0.123001, -0.00113, 0.000251};
  /// 相机-LiDAR 外参（avia_lvi.yaml 的 Rcl/Pcl，行主序 3x3 + 3 维平移）。
  /// 语义：p_cam = Rcl · p_lidar + Pcl（即 T_cam_lidar），内部取其逆得 T_lc。
  std::vector<double> Rcl{1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::vector<double> Pcl{0, 0, 0};
  /// 图像真实采集时刻 = header.stamp + 该偏移（秒），仅用于取相机位姿。
  double img_time_offset{0.1};

  /// Staged LIO-first odom + bounded synchronous VIO commit. Disabled by default.
  bool sync_eskf_commit{false};
  double sync_wait_timeout_ms{40.0};
  double sync_image_max_dt_sec{0.06};

  // ---- 算法模块参数 ----
  KltFrontend::Options klt;
  LidarDepthAssociation::Options depth;
  ReprojectionConstraint::Options reproj;
  DegeneracyGate::Options gate;
  VisualUpdate::Options update;
  NavigationSafetyOptions navigation_safety;
  PersistentVisualAnchor::Options anchor;
  bool persistent_anchor_enabled{false};
  DynamicFilterOptions dynamic_filter;
  /// 在线时间偏差估计（默认关闭）。开启后输出 <pcd_save_dir>/temporal_bias.csv。
  TemporalBiasOptions temporal_bias;
  /// 实验项（默认关闭）：把短窗口 BA 的当前帧位姿修正限幅后用于本帧约束。
  bool window_ba_apply_correction{false};
  double window_ba_max_apply_rot_deg{1.0};
  double window_ba_max_apply_trans_m{0.05};
  /// 稀疏体素 patch 特征地图（FL2 patch 思路的 KLT 稀疏版）。
  /// enable=false 时不创建地图、不产生额外耗时；diagnostic=true 时只做
  /// 投影/ZNCC 匹配与统计落盘，不把匹配结果并入重投影更新。
  VoxelPatchMap::Options voxel_patch;
  bool voxel_patch_enabled{false};
  bool voxel_patch_diagnostic{true};
  /// E19 对应项：新插入 patch 的世界坐标按当帧最终修正位姿锚定。
  bool voxel_patch_insert_use_refined_world{false};
  /// B 方案 voxel_pose_refiner 对应项：仅对彩色/几何位姿缓存做 6DoF patch
  /// 精修（不反馈 LIO/VIO 状态）。默认关闭。
  bool voxel_patch_pose_refine_enable{false};
  /// true: 精修位姿只用于 E19 新 patch 锚点，不改变 dense 几何/彩色/发布位姿。
  bool voxel_patch_pose_refine_anchor_only{false};
  /// >0: 对精修 delta 做一阶低通（时间常数秒），抑制逐帧抖动；0 关闭。
  double voxel_patch_pose_refine_smooth_tau_sec{0.0};
  VoxelPoseRefineOptions voxel_patch_pose_refine;
  /// FL2 normal_en 对应：由世界系 LiDAR 点云按体素拟合平面法向，注入
  /// sweep/local_map 点，供 depth_association/reproject/voxel_patch 使用。
  bool lidar_normal_prior{false};
  double lidar_normal_voxel_size{0.30};
  int lidar_normal_min_points{8};
  double lidar_normal_planarity{0.10};
  int lidar_normal_max_points_per_voxel{200};
  std::size_t lidar_normal_max_voxels{500000};
  /// Optional per-visual-frame voxel patch diagnostics CSV; empty disables it.
  std::string voxel_patch_trace_csv;
  colorizer::ColorizerPipeline::Options colorizer;

  // ---- 退化严重度映射（与 super_livo_common::DegeneracyScale 同口径） ----
  double gate_cond_lo{superlivo_common::DegeneracyScale{}.cond_lo};
  double gate_cond_hi{superlivo_common::DegeneracyScale{}.cond_hi};
  double degen_timeout{superlivo_common::DegeneracyScale{}.timeout_sec};

  // ---- 运行模式与调试开关 ----
  /// production / color-only：不运行视觉定位；visual-debug：运行完整视觉链路。
  std::string runtime_mode{"production"};
  bool visual_localization_enabled{false};
  /// 仅当 app 明确启用 ESKF 注入时为 true；否则不生成待注入修正。
  bool eskf_inject_enabled{false};
  /// Passive visual pose mode: generate candidates/diagnostics but never
  /// maintain or publish A's own pose offset, corrected colour cache or
  /// pending legacy delta. M0/shadow/gated use this; legacy keeps old behavior.
  bool eskf_passive_pose{false};
  /// Reserve deterministic reprojection blocks for injection admission.
  /// These blocks are excluded from the 6D solve in shadow/gated modes.
  bool eskf_independent_holdout{false};
  /// false 时不接收/处理彩色点云、图像镜像、地图和 PCD，仅保留 LIO/odom。
  bool color_output_enabled{true};
  /// Test-only deterministic color fault injection. All modes default to off.
  /// 1=throw in colorizer, 2=simulate per-frame color timeout,
  /// 3=block save, 4=deterministic incoming cloud loss, 5=block color thread.
  int color_fault_mode{0};
  double color_fault_save_block_sec{2.0};
  double color_fault_color_block_sec{0.20};
  /// 独立组合宿主需要 takeCorrection() 导出 6D 增量时置 true。
  /// 它只控制待消费修正的生成，不会在 pipeline 内修改任何外部 LIO。
  bool pose_correction_export_enabled{false};
  /// 独立宿主的观测始终相对外部原始 LIO，不累计 pose_offset_，也不移动
  /// T_wl_。与 eskf_inject_enabled 不同，它不表示进程内存在 ESKF。
  bool external_pose_baseline{false};
  /// D factor hosts need the final gate/update result in the same snapshot.
  /// When true, the callback is emitted after VisualUpdate; standalone A keeps
  /// its historical pre-update callback timing.
  bool factor_snapshot_after_update{false};
  /// 彩色取色是否去畸变；false 保留原始像素（视觉定位仍可用去畸变灰度图）。
  bool color_undistort_enabled{true};
  /// true=彩色使用原始图，在逐点采样时做正向畸变映射；与整图 remap 二选一。
  /// 仅在 color_undistort_enabled=true 且视觉定位关闭时生效，默认 false。
  bool color_raw_distorted_sampling{false};
  /// 所有调试输出的总开关；关闭时环境变量探针、转储和逐帧诊断一律无效。
  bool debug_enable{false};
  bool debug_visual{false};
  bool debug_pose{false};
  /// Optional per-visual-frame pose-semantics trace; empty disables it.
  std::string debug_pose_trace_csv;
  /// Optional per-feature persistent-anchor trace; empty disables it.
  std::string anchor_trace_csv;
  /// Optional per-visual-frame navigation safety decisions and bounded dx.
  std::string navigation_trace_csv;
  /// Optional host LIO frame timing CSV written by visual_a_app.
  std::string host_timing_csv;
  /// Optional every-processed-visual-frame stage timing CSV.
  std::string visual_timing_csv;
  /// Optional body-cloud submission timing CSV (host dense-cloud hook).
  std::string color_submit_timing_csv;
  bool debug_texture_dump{false};
  bool debug_timing{false};
  /// 空表示继承调用进程；验证时使用 "8-13"。工作线程使用该集合。
  std::string cpu_set;
  /// 着色用哪条轨迹：false=LIO 原始位姿，true=本流水线视觉修正后的位姿。
  /// 仅影响着色，绝不影响视觉定位的基准位姿。
  bool color_use_own_odom{false};
  /// Use the same online corrected trajectory for body-cloud world transforms
  /// and map accumulation. This is independent of which camera pose colors it.
  bool color_geometry_use_own_odom{false};
  /// 实验消融：把本帧 A 因子求解后的曝光时刻位姿作为独立相机位姿。
  /// 接受/拒绝节点都按图像曝光时刻精确写入；拒绝节点保留 LIO，避免上一帧
  /// 修正泄漏。只替换投影相机位姿，不改变点云世界变换或宿主因子更新。
  bool color_use_factor_pose{false};

  // ---- 着色位姿光度精修（帧间直接法，仅修正姿态 3 DoF） ----
  /// 打开后，每帧用当前图像与上一帧图像做一次稀疏直接对齐（LiDAR 深度提供
  /// 几何），把着色/累积位姿的姿态微调到与图像一致；不写回 LIO。
  bool photo_refine{false};
  /// 精修位姿是否也用于建图累积。false（默认）= 几何仍按 LIO 位姿摆放，
  /// 精修只影响取色投影；true = 着色与几何都用精修位姿。
  bool photo_refine_geometry{false};
  int photo_pyr_levels{3};
  int photo_max_iter{6};
  /// 单次迭代姿态增量上限（弧度）与单帧累计上限，防止在纹理稀疏处跑飞。
  double photo_max_step_rad{0.02};
  double photo_max_total_rad{0.05};
  /// 平移增量上限（米）与单帧累计上限；6 DoF 模式下用于抑制 z 方向跑飞。
  /// 地图锚定是绝对参考，不会扇开，因此放宽到每步 3 cm、单帧 30 cm。
  double photo_max_trans_step{0.03};
  double photo_max_total_trans{0.30};
  /// 修正量 EMA 时间常数（秒）：修正量本身做时间平滑后再应用，避免逐帧抖动。
  double photo_ema_tau{1.0};
  /// 地图锚定：参考不再是上一帧图像，而是已累积彩色地图的灰度（3 cm 体素）。
  /// 绝对参考不含逐帧差分，慢漂移会显式出现在残差里。
  bool photo_map_anchor{false};
  /// 地图锚定结果是否也移动累积几何。默认 true 保留旧行为；设为 false 时
  /// 地图灰度仍用于优化取色相机位姿，但 PCD 始终按 LIO 位姿累积。
  bool photo_map_geometry{true};
  /// 两遍法：以指定 PCD（第一遍建好的彩色地图）作为只读锚点，本遍不再更新它。
  /// 非空时启用锚点冻结模式，使用与在线锚定一致的 3 cm 直接查找格。
  std::string photo_anchor_pcd;
  /// 视觉链路是否用"图像曝光时刻"的插值位姿（关掉即回到旧行为，用于判别实验）。
  /// Experimental image-level pairwise matching + sliding-window BA.
  /// Diagnostics only: results do not replace T_wl_solve or enter ESKF.
  WindowTrackerOptions window_ba;
  bool use_exposure_pose{true};
  /// Require LIO samples on both sides of the exposure stamp. When false, the
  /// legacy clamp-to-newest behavior remains unchanged for existing experiments.
  bool require_exact_exposure_pose{true};
  bool fallback_lio_on_pose_timeout{false};
  /// Maximum image-time lead over the newest LIO sample when clamping.
  /// Defaults preserve the historical 0.15 s guard; 0 disables clamping.
  double max_future_pose_s{0.15};
  /// D-only bridge aid: keep a decimated visual image until a later odom sample
  /// covers its exposure time. 0 preserves the original immediate behaviour.
  double wait_future_pose_s{0.25};
  std::size_t max_pending_visual_images{8};
  /// Optional independent IMU-propagated future segment, used only for visual
  /// pose queries after the newest LIO posterior. Default preserves old path.
  bool use_imu_propagation{false};
  /// 纹理投影台架：非空时每 N 个成功配对帧转储图像、LiDAR 系点云与
  /// LIO/光度精修相机位姿。默认关闭，不影响在线运行。
  std::string texture_dump_dir;
  int texture_dump_stride{0};
  /// 彩色特征位姿逐帧诊断 CSV；空=关闭。仅实验路径写盘，不影响 LIO/着色。
  std::string color_pose_diag_csv;
  /// 非空时在每个彩色帧写出 LIO/实际取色相机 4x4 位姿（实验诊断）。
  std::string color_pose_dump_dir;
  /// 彩色特征-位姿绑定：production 下只跑 KLT/深度/独立相机修正，不进入
  /// 重投影更新、退化门控或 ESKF 注入。texture_refine 是 visual-debug 旧入口。
  bool color_feature_pose_refine{false};
  /// 外部高频 odom 已通过 color.cam_odom_topic 接入；优先使用其连续插值。
  bool color_external_cam_pose{false};
  /// Experimental color-only pose source from a recorded TUM trajectory.
  /// Each image exposure looks up an exact/interpolated pose independent of
  /// the online factor pipeline. Used for upper-bound attribution, never estimation.
  bool color_tum_pose_source{false};
  std::string color_tum_pose_file;
  /// klt=原有光流短轨迹；surf=描述子匹配 + RANSAC PnP 实验（需独立 nonfree OpenCV）。
  std::string color_feature_backend{"klt"};
  double surf_hessian_threshold{100.0};
  int surf_n_octaves{4};
  double surf_match_ratio{0.78};
  double surf_geometry_gate_px{15.0};
  int surf_max_features{600};
  double surf_ransac_px{4.0};
  int surf_min_matches{20};
  int surf_min_inliers{15};
  int surf_min_holdout{8};
  int color_anchor_window{5};
  /// 以 f=1000px 为基准的归一化像素门限；实际门限乘 mean_f/1000。
  double color_anchor_max_reproj_px{9.0};
  double color_anchor_min_ncc{0.65};
  double color_anchor_rebind_distance{0.5};
  double color_pose_min_holdout_improve_ratio{0.10};
  /// 留出 RMSE 上限与最小绝对下降量，均以 f=1000px 归一化。
  double color_pose_max_holdout_rmse_px{9.0};
  double color_pose_min_holdout_gain_px{0.25};
  /// 纹理专用逐帧 2D-3D 精修：只改进着色相机位姿，不回灌 LIO、不改几何。
  bool texture_refine{false};
  double texture_prior_rot_sigma{0.02};
  double texture_prior_pos_sigma{0.05};
  double texture_max_rot_rad{0.005};   // 单帧约 0.29°
  double texture_max_trans_m{0.03};    // 单帧 3cm
  int texture_min_holdout{12};
  double texture_min_improve_ratio{0.02};
  /// 留出 RMSE 绝对下降下限（像素）；彩色路径按焦距缩放后覆盖此值。
  double texture_min_holdout_gain_px{0.0};
  /// 留出集均方根误差上限；超过则认为锚点/运动段不可信，不接受绝对改善很小的解。
  double texture_max_holdout_rmse_px{12.0};
  /// 达到单帧限幅的解视为未被先验/数据约束充分支撑，拒绝而非接受。
  bool texture_reject_at_limit{false};
  /// 旧 visual-debug 纹理入口保持 6DoF；彩色实验路径默认只优化旋转。
  bool texture_optimize_translation{true};
  bool color_pose_optimize_translation{false};
  /// 持久偏移的泄漏衰减（健康方向 τ≈1/rate 秒）。
  bool offset_decay_en{true};
  double offset_decay_rate{1.0};
  /// 状态回灌：视觉 dx 写回 own_pose_cache_ 尾部采样，替代持久偏移模式。
  bool reinject{true};
  /// 回灌修正限幅与泄漏：VIO 只对原始 LIO 做小幅度精细修正，
  /// 不允许绝对偏移无限累积；未接受帧按 τ 向原始 LIO 衰减。
  double reinject_max_pos_m{0.03};
  double reinject_max_rot_rad{0.0087266};  // 0.5°
  double reinject_decay_tau_sec{5.0};

  // ---- 实时性控制 ----
  /// 视觉支路抽帧系数：1=每帧图像都跑前端/深度/更新，2=隔一帧（10 Hz -> 5 Hz）。
  /// 只影响视觉定位支路；图像仍全部进入缓存供彩色点云使用。
  int visual_decimate{1};
  /// 输入事件排队时延上限（秒）：超过就丢弃该事件并计数，避免单线程 worker
  /// 在计算跟不上时把队列越积越长（实测会出现端到端 30 s 级的排队延迟）。
  /// <=0 表示关闭该保护。
  double max_queue_latency{0.5};
  bool preserve_stale_cloud{false};

  // ---- 缓存规模 ----
  std::size_t max_image_cache{30};
  std::size_t max_pose_samples{300};
  /// <=0 使用代码默认 0.5 s；仅独立组合宿主需要按 FL2 低帧率显式覆盖。
  /// 该值同时用于视觉与着色/未染色点云的位姿插值；组合宿主已关闭着色，
  /// 因此实际只影响视觉路径。
  double pose_history_max_gap_sec{0.5};
  std::size_t max_map_points{60000};
  int map_append_stride{3};
  /// 输出点云上限：0=无限（默认）。voxmap 上限是 Super-LIO 自己的参数，与此无关。
  std::size_t max_colored_map_points{0};

  // ---- 彩色地图落盘 ----
  std::string pcd_save_dir{"/home/ywj/slam_data/pcd"};
  /// 时间中位数体素边长（米），<=0 关闭。
  float median_voxel_size{0.01F};
  /// >0 时仅当当前 RGB 与体素中位数距离超过该值且至少有
  /// median_min_count 帧观测，才用中位数替换；<=0 保持全量回填。
  double median_outlier_distance{0.0};
  int median_min_count{3};
  /// 实验：每帧选择当前扫描邻域内的旧地图代表点，重新投影并补充颜色观测。
  /// 不复制图像、不追加旧点几何；<=0 关闭。仅在允许额外计算/内存时开启。
  int online_map_reproject_max_points{0};
  float online_map_reproject_radius{12.0F};
  float online_map_reproject_voxel{0.05F};
  /// 颜色冲突时：高梯度区域使用历史均值，其余区域使用历史中位数；
  /// 当前色与历史一致时保留当前观测，避免整图被体素常色抹平。
  bool adaptive_color_fusion{false};
  float adaptive_high_grad{100.0F};
  float adaptive_disagree{20.0F};
  /// 已建图区域去重体素边长（米），<=0 关闭。开启后同一 dVox 体素只保留
  /// 最早写入的点（先到先得）：静置段高精度点占住的体素不再被走动段
  /// （帧内 ~1.3 cm 去畸变残差散布）的重复观测涂花，新区域照常累积。
  float map_dedup_voxel{0.0F};
  /// 分片落盘：每 N 个彩色帧异步写一个增量 PCD（0 = 关闭，只在退出时写整图）。
  /// 参照 Super-LIO 的 lio.map.save_interval：每片只含自上一片以来的新增点，
  /// 由落盘线程写出、不阻塞工作线程；分片天然按时间有序，便于离线做时序滤波。
  std::size_t pcd_save_interval_frames{0};
  /// 按时间分片落盘（秒）：与 pcd_save_interval_frames 二选一/可叠加，任一满足
  /// 即切一片。参照 Super-LIO 的 lio.map.save_interval（秒级增量落盘）。
  double pcd_shard_interval_sec{0.0};
  /// 未染色点云落盘：把进入着色链路但没拿到颜色的点（视场外、遮挡、等图/等位
  /// 姿超时帧）按同一分片节奏写 uncolored_%05zu.pcd（灰色），退出时写
  /// super_livo_visual_a_uncolored.pcd。与彩色分片并集≈全部进入管线的点云，
  /// 便于离线拼接查看完整几何。
  bool save_uncolored{true};
  /// 高光点云落盘：本帧因采样像素为高光/亮背景而未着色的点单独按同一分片节奏
  /// 写 highlight_%05zu.pcd（保留高光原色，便于后期手动选区分离），退出时写
  /// super_livo_visual_a_highlight.pcd。这些点不再计入 uncolored，避免重复。
  bool save_highlight{true};
  /// 高光点并入主彩色点云：为 true 时，因采样像素为高光/亮背景而未着色的点
  /// 不再单独落盘，而是保留采样原色、与正常上色点一起写入同一彩色地图
  /// （colored_*.pcd / super_livo_visual_a_colored.pcd）。默认 false（保持旧行为）。
  bool merge_highlight_into_colored{false};
  /// 每个彩色分片同时落盘移交时刻的最新去畸变帧：frame_%05zu.jpg（与
  /// colored_%05zu.pcd 同编号），便于核对色温/曝光/视场覆盖。
  bool save_frame_jpg{true};
  /// Append-only source-sweep index for the final colored PCD. No point data
  /// or algorithm behavior changes. Disable only for minimal diagnostic runs.
  bool save_source_sweep_index{true};
  /// 退出时对未染色地图做最近邻染色：每个未染色点在彩色地图中找最近彩色点，
  /// 距离 <= nn_color_transfer_max_dist 则借用其色写入结果，超界的点不写入
  /// （nn 图只含借色成功的点），另存 super_livo_visual_a_nn_colored.pcd。
  bool nn_color_transfer{true};
  /// 最近邻染色搜索半径上限（米），默认 10 cm。
  double nn_color_transfer_max_dist{0.10};
  /// 体素邻域密度剪枝（着色端后处理，默认关，保持旧行为）：落盘前统计每个点
  /// 所在 2cm 体素的 3×3×3 邻域（±6cm）总点数，低于 voxel_outlier_min_nb 的点
  /// 判为稀疏悬浮点删除。悬浮杂点（雷达噪声/跨时刻错位）在体素尺度上孤立，
  /// 而墙面/文字点密集。只动落盘点云，不影响位姿与实时发布。
  bool voxel_outlier_filter{false};
  /// 密度剪枝阈值：3×3×3 邻域（2cm 体素）总点数低于该值的点删除。
  int voxel_outlier_min_nb{6};

  // ---- 轨迹 / 图像落盘（参照 FAST-LIVO2 的 evo / image_save 开关） ----
  /// 轨迹输出开关：TUM 格式（timestamp tx ty tz qx qy qz qw），
  /// 位姿为 camera_init（Super-LIO world）系下的 LiDAR 位姿 T_wl，每个 LiDAR 帧一行。
  bool pose_output_en{false};
  /// 轨迹文件名（不含 .txt），最终文件 = <pose_save_dir>/<pose_seq_name>.txt。
  std::string pose_seq_name{"scene_move"};
  /// 轨迹输出目录；空 = pcd_save_dir。
  std::string pose_save_dir;
  /// 每 N 个 LiDAR 帧写一行（<=0 关闭）。
  int pose_save_interval{1};

  /// 图像输出开关：PNG，文件名 = LIO 时间域时间戳（header + img_time_offset，
  /// 与轨迹时间戳同域），固定 6 位小数。
  bool img_save_en{false};
  /// 图像输出目录；空 = <pcd_save_dir>/image。
  std::string img_save_dir;
  /// 每 N 张图像写一张（<=0 关闭）。
  int img_save_interval{1};
  /// 按时间抽帧（秒）：>0 时优先于 img_save_interval，最多每 N 秒写一张。
  double img_save_interval_sec{0.0};

  // ---- 延时计时（口径仿 Super-LIO lio.eva.timer，见 LatencyTimer）----
  /// 开启后按 60 s 窗口打印视觉支路端到端墙钟延时：
  /// [Img->VisOdom] 图像入队 → 修正 odom 发布；[Img->VisCloud] 图像入队 → 彩色云发布。
  bool timing_en{false};
};

/// 进程内视觉流水线（方案 A）。
class VisualPipeline {
 public:
  enum class LogLevel { kInfo, kWarn, kError };

  /// 彩色点云输出（点仍表达在 LiDAR 系，时间为点云时刻）。
  using ColoredCloudCallback =
      std::function<void(const std::vector<colorizer::ColoredPoint>& points, double stamp)>;
  /// 修正后位姿输出（T_wl，时间为实际取用的位姿时刻）。
  using OdomCallback = std::function<void(const Eigen::Matrix4d& T_wl, double stamp)>;
  /// 独立组合适配用的逐帧视觉观测快照。默认不注册，不改变原 A 行为。
  using FactorObservation = superlivo_a::FactorObservation;
  using FactorDiagnostics = superlivo_a::FactorDiagnostics;
  using FactorSnapshot = superlivo_a::FactorSnapshot;
  using FactorCallback = std::function<void(const FactorSnapshot&)>;
  /// 日志输出（节流在内部完成，回调只负责转发到 ROS 日志宏）。
  using LogCallback = std::function<void(LogLevel level, const std::string& msg)>;

  explicit VisualPipeline(const VisualPipelineOptions& options);
  ~VisualPipeline();

  VisualPipeline(const VisualPipeline&) = delete;
  VisualPipeline& operator=(const VisualPipeline&) = delete;

  // ---- 输出注册（应在第一个输入之前调用） ----
  void setColoredCloudCallback(ColoredCloudCallback cb);
  void setOdomCallback(OdomCallback cb);
  void setFactorCallback(FactorCallback cb);
  void setLogCallback(LogCallback cb);

  /// 运行时更新图像-雷达时钟偏移（t_lidar = t_img + offset），线程安全。
  /// 雷达/相机各自使用独立时钟，偏移会随运行漂移（实测约 1.3 ms/s），
  /// 因此启动后应用实测值覆盖参数初值，避免长跑后配对失败。
  void setImageTimeOffset(double offset);
  double imageTimeOffset() const;
  bool debugEnabled() const { return opt_.debug_enable; }
  bool colorOutputEnabled() const { return opt_.color_output_enabled; }
  bool visualLocalizationEnabled() const { return opt_.visual_localization_enabled; }
  bool colorFeaturePoseRefineEnabled() const { return opt_.color_feature_pose_refine; }

  /// 取出最近一次被接受的视觉修正（世界系左扰动 T_delta = T_corrected · T_lio⁻¹），
  /// 供单体 app 在 ExternalObserve() 里写回 Super-LIO 的 ESKF。
  /// 返回 true 后该修正被消费，下一次雷达帧不会重复注入。线程安全。
  bool takeCorrection(double& stamp, Eigen::Matrix4d& T_delta);
  /// 图像在生成快照前终止时丢弃旧待消费增量，避免下一帧误发过期修正。
  void discardPendingCorrection();
  /// Host-side per-LIO-frame timing/count evidence; default path only stores
  /// it when debug.host_timing_csv is configured.
  void recordHostFrameTiming(double stamp, double total_ms, double observe_ms,
                             bool injected);
  void recordColorSubmitTiming(double stamp, double submit_ms, std::size_t points);

  // ---- 输入（线程安全，入队后立即返回；BGR 图像内部完成去畸变+灰度） ----
  /// keepalive：允许调用方传入浅拷贝 Mat（如直接引用 ROS 消息内存）时保活
  /// 底层缓冲；事件消费完即释放。深拷贝可不传（与方案 B 同口径）。
  void submitImage(const cv::Mat& bgr, double stamp,
                   std::shared_ptr<const void> keepalive = nullptr);
  /// T_wl = LIO 位姿（原 lio/odom；child_frame_id 标 imu 但实为 LiDAR 位姿）。
  void submitOdom(const Eigen::Matrix4d& T_wl, double stamp);
  /// IMU-propagated pose in the same T_wl convention as submitOdom. The worker
  /// accepts only samples strictly after the latest LIO posterior.
  void submitImuPropagation(const Eigen::Matrix4d& T_wl, double stamp);
  /// 独立的相机位姿源（原 color.cam_odom_topic）；不配置时与 submitOdom 同源。
  void submitCamOdom(const Eigen::Matrix4d& T_wl, double stamp);
  void setColorExternalCamPoseEnabled(bool enabled) { opt_.color_external_cam_pose = enabled; }
  /// 世界系点云（原 lio/cloud_world）：当前扫描 + 局部地图（供深度关联）。
  void submitWorldCloud(const std::vector<Eigen::Vector3d>& points_world);
  void submitLidarWorldPoints(const std::vector<LidarWorldPoint>& points_world);
  /// 机体系全量点云（原 lio/cloud_body_dense）：仅用于彩色点云。
  /// 直接进着色线程的 color_queue_（带排队时延保护），不占 worker 输入队列。
  /// scan_T_wl 是 LIO 产出该 dense body cloud 时的精确 body->world 变换，
  /// 仅在正常位姿缓存不可用时用于未染色/超时归档，不参与曝光染色选姿。
  void submitBodyCloud(std::vector<Eigen::Vector3f> points_lidar, double stamp,
                       const Eigen::Matrix4d* scan_T_wl = nullptr);
  /// 退化签名（原 lio/degeneracy；单体内由 SuperLIO 快照直供）。
  void submitDegeneracy(const superlivo_common::DegeneracySignature& sig);

  struct SyncCommitRequest {
    std::uint64_t frame{0};
    double scan_stamp{0.0};       // LiDAR end time / ESKF time
    double image_header_stamp{0.0};
    Eigen::Matrix4d T_wl_lio{Eigen::Matrix4d::Identity()};
  };
  struct SyncCommitResult {
    bool completed{false};        // worker reached a terminal visual decision
    bool candidate{false};
    double image_stamp{0.0};
    FactorSnapshot snapshot;
    std::string reason{"not-requested"};
  };
  /// Called on the LIO process thread after the first LIO update. It publishes
  /// no odom itself; the host publishes the first revision before waiting.
  /// Returns on completion or timeout. A timed-out request is invalidated;
  /// late worker results can never be consumed by a later ESKF frame.
  SyncCommitResult requestSyncVisualCommit(const SyncCommitRequest& request,
                                            double timeout_ms);

  // ---- 控制 ----
  /// 请求一次彩色地图落盘（投 kSaveSnapshot 事件到着色队列：着色线程切增量段
  /// 移交落盘线程写盘，不阻塞调用方）。
  void requestSaveColoredMap();
  /// 等待已入队事件全部处理完（先 worker 后着色线程各投一个 barrier 事件，
  /// 30 s 超时打 WARN；用于退出前补完尾段）。
  void flush();
  /// 停机并**同步**写出最终彩色地图（幂等，可重复调用，std::call_once）。
  /// 退出前必须调用：异步 save 线程会随进程结束被直接杀掉，长序列上
  /// 大图还没写完进程就退出了，产物会整个丢失。
  void shutdownAndSave();
  /// 统计摘要（与原节点的退出日志同口径）。
  std::string statsString() const;

 private:
  /// 一帧待着色数据：点云 + 配对图像 + 两个时刻。
  struct PendingColorFrame {
    std::vector<Eigen::Vector3f> points_lidar;  ///< LiDAR 系点（已去畸变到 t_cloud）
    double t_cloud{0.0};                        ///< 点云时刻（扫描结束）
    double t_pair{0.0};                         ///< 图像 header 时刻（配对用）
    double t_img{0.0};                          ///< 图像真实采集时刻（取位姿用）
    cv::Mat image;                              ///< 去畸变后的 BGR 图像
    /// LIO dense 输出自带的扫描末位姿；仅作归档兜底。
    bool has_scan_T_wl{false};
    Eigen::Matrix4d scan_T_wl{Eigen::Matrix4d::Identity()};
    std::chrono::steady_clock::time_point queued_at;  ///< 入队时刻，用于超时丢弃
  };
  /// 一帧等待配图的点云。
  struct PendingCloud {
    std::vector<Eigen::Vector3f> points_lidar;
    double t_cloud{0.0};
    bool has_scan_T_wl{false};
    Eigen::Matrix4d scan_T_wl{Eigen::Matrix4d::Identity()};
    std::chrono::steady_clock::time_point queued_at;
  };
  /// 着色线程每轮处理前对镜像缓存取的一致性快照：持锁短暂拷贝后整轮无锁使用，
  /// 避免在 colorizeFrame/accumulateColoredMap 的重计算期间阻塞工作线程推送。
  struct ColorSnapshot {
    std::vector<colorizer::TimedImage> images;
    std::vector<colorizer::PoseSample> poses;      ///< 镜像自 worker pose_cache_
    std::vector<colorizer::PoseSample> cam_poses;  ///< 镜像自 worker cam_pose_cache_
    std::vector<colorizer::PoseSample> own_poses;  ///< 镜像自 worker own_pose_cache_
  };

  // ---- 输入处理（仅工作线程执行） ----
  void handleImage(const cv::Mat& bgr, double stamp,
                   std::uint64_t sync_token = 0,
                   double sync_scan_stamp = 0.0,
                   const Eigen::Matrix4d* sync_T_wl_lio = nullptr,
                   bool color_only = false);
  void handleOdom(const Eigen::Matrix4d& T_wl, double stamp);
  void handleImuPropagation(const Eigen::Matrix4d& T_wl, double stamp);
  void handleCamOdom(const Eigen::Matrix4d& T_wl, double stamp);
  void handleWorldCloud(const std::vector<LidarWorldPoint>& points_world);
  void handleDegeneracy(const superlivo_common::DegeneracySignature& sig);

  // ---- 主流程 ----
  void processVisualFrame(const cv::Mat& gray, const cv::Mat& color, double stamp);
  void finishSyncVisualCommit(std::uint64_t token, bool candidate,
                              const FactorSnapshot* snapshot,
                              const std::string& reason);
  /// production/color-only 的轻量彩色位姿路径：只做跟踪、深度绑定和可选的
  /// 独立相机修正；不计算定位约束，也不发布/修改 LIO 轨迹。
  /// 返回 false 仅表示曝光时刻 LIO 尚未覆盖，调用方可短期缓存后重试。
  bool processColorPoseFrame(const cv::Mat& gray, const cv::Mat& color, double stamp,
                             const TrackResult* reused_track = nullptr);
  bool processSurfColorPoseFrame(const cv::Mat& gray, double stamp);
  struct SurfMapPoint {
    Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()};
  };
  std::unordered_map<int, SurfMapPoint> surf_map_points_;
  std::vector<cv::KeyPoint> surf_prev_keypoints_;
  cv::Mat surf_prev_descriptors_;
  double surf_prev_pose_stamp_{0.0};
  struct PendingColorPose {
    TrackResult track;
    cv::Mat gray;
    cv::Mat color;
    double stamp{0.0};
    std::chrono::steady_clock::time_point queued_at;
  };
  void drainPendingColorPoses();
  std::deque<PendingColorPose> pending_color_poses_;

  struct PendingVisualImage {
    cv::Mat gray;
    cv::Mat color;
    double stamp{0.0};
    std::chrono::steady_clock::time_point queued_at;
  };
  void drainPendingVisualImages();
  std::deque<PendingVisualImage> pending_visual_images_;
  /// 短窗口固定世界锚点 + 参考图像块；仅工作线程访问。
  struct ColorAnchorState {
    Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()};
    cv::Mat reference_patch;
    double stamp{0.0};
    int missed{0};
    int consistent_frames{0};
  };
  std::unordered_map<int, ColorAnchorState> color_anchors_;
  Eigen::Matrix3d color_last_rot_correction_R_{Eigen::Matrix3d::Identity()};
  double color_last_accepted_stamp_{0.0};
  bool color_last_pose_valid_{false};
  double color_last_rot_step_deg_{0.0};
  mutable std::mutex color_pose_diag_mutex_;
  std::size_t color_pose_diag_rows_{0};
  mutable std::mutex cam_query_diag_mutex_;
  mutable std::size_t cam_query_diag_rows_{0};
  /// 写入独立相机轨迹；无论修正接受与否都写，保证着色可回退到 LIO 基准。
  void publishColorCameraPose(const Eigen::Matrix4d& T_wc, double stamp);
  struct TexturePoseDiagnostics {
    int n_train{0};
    int n_holdout{0};
    double base_holdout_mse{-1.0};
    double opt_holdout_mse{-1.0};
    double base_train_mse{-1.0};
    double opt_train_mse{-1.0};
    double rot_rad{0.0};
    double trans_m{0.0};
    bool accept{false};
    bool solve_ok{false};
    bool at_limit{false};
    std::string reason;
  };
  /// 纹理专用：用本帧已关联深度的跟踪特征求相机小修正。
  /// 返回修正后的 T_wc；holdout 不达标时原样返回 T_wc_base。
  Eigen::Matrix4d refineTexturePose(const std::vector<FeatureObs>& features,
                                    const std::vector<FeatureDepth>& depths,
                                    const Eigen::Matrix4d& T_wc_base,
                                    double stamp,
                                    TexturePoseDiagnostics* diag = nullptr);

  // ---- 着色链路（仅着色线程执行；shutdown join 后由收尾线程调用 drain*） ----
  /// 一帧点云入待配对队列（含非有限点过滤与重复帧去重）。
  void handleBodyCloudColor(const std::vector<Eigen::Vector3f>& points_lidar, double stamp,
                            const ColorSnapshot& snap, bool has_scan_T_wl = false,
                            const Eigen::Matrix4d& scan_T_wl = Eigen::Matrix4d::Identity(),
                            bool archive_only = false);
  void drainPendingClouds(const ColorSnapshot& snap, bool final_archive = false);
  void drainPendingColorization(const ColorSnapshot& snap, bool final_archive = false);
  bool colorizeFrame(const PendingColorFrame& frame, const ColorSnapshot& snap,
                     bool allow_pose_fallback = false);

  // ---- 帧间光度精修（姿态 3 DoF，仅着色线程使用） ----
  /// 用当前帧图像与上一帧图像做稀疏直接对齐，返回精修后的相机世界位姿 T_wc。
  /// 失败（无上一帧/有效点太少/病态）时返回原始 T_wc 并置 ok=false。
  Eigen::Matrix4d refineColorPose(const cv::Mat& gray_cur, double t_cloud,
                                  const Eigen::Matrix4d& T_wl_cloud,
                                  const std::vector<Eigen::Vector3f>& points_lidar,
                                  const Eigen::Matrix4d& T_wc_init, bool& ok);
  /// 更新上一帧光度参考。
  void updatePhotoReference(const cv::Mat& gray_cur, const Eigen::Matrix4d& T_wc);
  /// 地图锚定的光度对齐：残差 = 当前图像灰度 − 累积地图在该世界点上的灰度。
  Eigen::Matrix4d refineColorPoseMap(const cv::Mat& gray_cur,
                                     const Eigen::Matrix4d& T_wl_cloud,
                                     const std::vector<Eigen::Vector3f>& points_lidar,
                                     const Eigen::Matrix4d& T_wc_init, bool& ok);

  /// 纹理台架：保存同一帧的去畸变图、LiDAR 系点与 LIO/精修相机位姿。
  void dumpTextureFrame(const PendingColorFrame& frame,
                        const Eigen::Matrix4d& T_wl_cloud,
                        const Eigen::Matrix4d& T_wc_lio,
                        const Eigen::Matrix4d& T_wc_refined);

  /// 位姿缓存相邻样本允许的最大插值间隔（秒）。普通 Super-LIO 10 Hz 用
  /// 0.5 s；慢速独立 FL2 LIO 可由组合宿主显式放宽，不改变原 app 默认值。
  double pose_history_max_gap_sec_{0.5};
  FuturePoseBuffer future_pose_buffer_;
  int last_visual_pose_source_{-1};
  double last_visual_queue_wait_ms_{std::numeric_limits<double>::quiet_NaN()};
  std::chrono::steady_clock::time_point current_visual_process_start_{};

  // ---- 位姿查询（工作线程：VIO 用 worker 私有缓存；着色线程：查快照） ----
  /// 通用版：在给定采样缓存上插值/clamp。
  bool poseAtFromCache(const std::vector<colorizer::PoseSample>& cache, double stamp,
                       Eigen::Matrix4d& T_wl, bool clamp_future) const;
  /// clamp_future：视觉定位路径专用。相机与雷达硬件级触发同步，按图像时刻查询时
  /// 最新采样通常只早几毫秒，直接取最新采样而不是等下一帧 odom。
  bool poseAtStamp(double stamp, Eigen::Matrix4d& T_wl, bool clamp_future = false) const;
  bool poseAtStampCorrected(double stamp, Eigen::Matrix4d& T_wl,
                            bool clamp_future = false) const;
  /// 修正轨迹 = 原始 LIO 插值 T_lio + 按时间戳插值的世界系修正量。
  bool correctedPoseAtStamp(double stamp, Eigen::Matrix4d& T_wl,
                            bool clamp_future = false) const;
  /// 仅更新/追加 (stamp, delta) 修正节点，绝不修改 LIO 原始采样。
  void rememberPoseCorrection(double stamp, const Eigen::Matrix4d& T_delta);
  bool camPoseAtStamp(double stamp, Eigen::Matrix4d& T_wl) const;
  /// 着色线程版本：语义与 poseAtStamp/camPoseAtStamp 完全一致，只是查快照。
  bool poseAtStampColor(const ColorSnapshot& snap, double stamp, Eigen::Matrix4d& T_wl,
                        bool clamp_future = false) const;
  bool camPoseAtStampColor(const ColorSnapshot& snap, double stamp,
                           Eigen::Matrix4d& T_wl) const;

  // ---- 在线时间偏差估计（仅工作线程访问；host 点云由 submitBodyCloud 写入） ----
  /// 当前有效图像时间偏移 = img_time_offset +（已锁定时）temporal_bias。
  double effectiveImgTimeOffset() const;
  /// 用 pose_cache_ 插值查询 T_wl；未来时刻在允许范围内用末尾两采样外推。
  bool queryTemporalPose(double stamp, Eigen::Matrix4d& T_wl) const;
  /// 把世界点投影到相机像素（与深度关联/着色同一投影约定）。
  bool projectTemporalPoint(const Eigen::Matrix4d& T_wl,
                            const Eigen::Vector3d& p_w, Eigen::Vector2d& uv) const;
  /// 每帧前端跟踪后调用：扫描标量时间偏移，有效帧足够后锁定。
  void updateTemporalBias(const TrackResult& track, double header_stamp,
                          double host_stamp);
  void finalizeTemporalBias(double bias_s, const char* reason);
  /// 更新上一帧 source 位姿/外推上下文（供下一帧时间偏差估计使用）。
  void updatePrevSourcePose(const Eigen::Matrix4d& T_wl, double stamp);
  std::ofstream temporal_bias_stream_;
  int temporal_bias_frames_seen_{0};
  std::size_t temporal_bias_accepted_{0};
  std::atomic<bool> temporal_bias_locked_{false};
  std::atomic<double> temporal_bias_s_{0.0};
  std::uint64_t temporal_bias_image_id_{0};
  std::vector<double> temporal_bias_grid_;
  std::vector<std::vector<double>> temporal_bias_curves_;
  std::vector<double> temporal_bias_best_history_;
  bool have_prev_source_pose_{false};
  double prev_source_stamp_{0.0};
  Eigen::Matrix4d prev_source_T_wl_{Eigen::Matrix4d::Identity()};
  Eigen::Vector3d prev_shift_v_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d prev_shift_omega_{Eigen::Vector3d::Zero()};
  mutable std::mutex temporal_host_mutex_;
  std::vector<Eigen::Vector3f> temporal_host_points_;
  Eigen::Matrix4d temporal_host_T_wl_{Eigen::Matrix4d::Identity()};
  double temporal_host_stamp_{0.0};
  bool temporal_host_valid_{false};

  // ---- 辅助 ----
  cv::Mat rectifyBgr(const cv::Mat& bgr) const;
  Eigen::Matrix4d makeTlcFromRclPcl(const std::vector<double>& rcl,
                                    const std::vector<double>& pcl) const;
  Eigen::Matrix4d applyLeftPerturbation(const Eigen::Matrix4d& T,
                                        const Eigen::VectorXd& dx) const;
  bool degeneracySignature(double& severity, Eigen::Vector3d& dir_w) const;
  void decayPoseOffset(double dt, double severity, const Eigen::Vector3d& dir_w);
  /// 累积彩色地图（着色线程；位姿取快照的镜像 pose 缓存）。
  /// 返回实际追加到 colored_map_ 的点数；去重/容量限制可能小于有效颜色观测数。
  std::size_t accumulateColoredMap(
      const std::vector<colorizer::ColoredPoint>& points, double stamp,
      const ColorSnapshot& snap, const cv::Mat& color_image,
      const Eigen::Matrix4d& T_wc_img,
      const Eigen::Matrix4d* T_wl_override = nullptr,
      const std::vector<colorizer::ColoredPoint>* extra_observations = nullptr);
  /// 旧地图代表点补充多视角颜色观测；返回实际送入着色器的机体系点数。
  std::vector<Eigen::Vector3f> selectMapReprojectionPoints(
      const Eigen::Matrix4d& T_wl, const std::vector<Eigen::Vector3f>& current_points);
  /// 累积未染色点（着色线程）：机体系点用 stamp 时刻位姿变换到世界系后追加，
  /// 灰色 (128,128,128)。位姿缓存缺失时使用可选的扫描精确位姿；返回实际追加数。
  std::size_t appendUncolored(const std::vector<Eigen::Vector3f>& points_lidar, double stamp,
                              const ColorSnapshot& snap,
                              const Eigen::Matrix4d* scan_T_wl = nullptr);
  /// 累积高光点（着色线程）：采样像素判为高光而未着色的点，写入其原始采样色
  /// （供后期在 CloudCompare 里按真实颜色人工分离墙面/灯具）。
  std::size_t appendHighlight(const std::vector<Eigen::Vector3f>& points_lidar,
                             const std::vector<Eigen::Vector3f>& colors, double stamp,
                             const ColorSnapshot& snap,
                             const Eigen::Matrix4d* scan_T_wl = nullptr);
  void saveColoredMap();
  void saveUncoloredMap();
  void saveHighlightMap();
  /// 体素邻域密度剪枝：voxel_outlier_filter 打开时在落盘前调用（分片/整图各一处）。
  /// 返回删除点数；voxel_outlier_filter 关闭时原样返回 0（O(1) 直通）。
  std::size_t applyVoxelOutlierFilter(pcl::PointCloud<pcl::PointXYZRGB>& cloud) const;
  /// 未染色/高光地图分别最近邻染色后各另存一份：
  /// super_livo_visual_a_nn_colored.pcd / super_livo_visual_a_nn_highlight.pcd
  /// （在 saveColoredMap/saveUncoloredMap/saveHighlightMap 之后调用）。
  void saveNNColoredMap();
  void savePose(const Eigen::Matrix4d& T_wl, double stamp, bool corrected = false);
  void saveImage(const cv::Mat& bgr, double stamp);
  void publishColoredCloud(const std::vector<colorizer::ColoredPoint>& points, double stamp);
  void publishOdomAndPath(const Eigen::Matrix4d& T_wl, double stamp);

  void log(LogLevel level, const std::string& msg) const;
  void logThrottled(const std::string& key, int period_ms, LogLevel level,
                    const std::string& msg) const;
  static double steadyNowSec();

  // ==========================================================================
  // 线程化设施（与方案 B 的 VisualPipeline 同构）
  // ==========================================================================
  struct InputEvent {
    enum class Kind : std::uint8_t {
      kImage,
      kColorOnly,
      kOdom,
      kImuPropagation,
      kCamOdom,
      kCloud,
      kDegeneracy,
      kSyncImage,
      kBarrier,
      kQuit
    };
    Kind kind{Kind::kQuit};
    cv::Mat image;                            ///< BGR（可能是引用消息内存的浅拷贝）
    std::shared_ptr<const void> image_keepalive;  ///< 浅拷贝时保活底层缓冲（如 ROS 消息）
    double stamp{0.0};
    Eigen::Matrix4d T{Eigen::Matrix4d::Identity()};
    std::vector<LidarWorldPoint> points_world;
    superlivo_common::DegeneracySignature degen;
    std::shared_ptr<std::promise<void>> barrier;
    std::uint64_t sync_token{0};
    double sync_scan_stamp{0.0};
    Eigen::Matrix4d sync_T_wl_lio{Eigen::Matrix4d::Identity()};
    std::chrono::steady_clock::time_point enqueued{};
  };

  /// 着色线程事件：点云直接进 color_queue_，落盘快照/barrier 也走这条队列，
  /// 保证「快照切段」发生在其之前的所有点云着色完成之后。
  struct ColorEvent {
    enum class Kind : std::uint8_t { kBodyCloud, kSaveSnapshot, kBarrier, kQuit };
    Kind kind{Kind::kQuit};
    std::vector<Eigen::Vector3f> points_body;
    double stamp{0.0};
    bool has_scan_T_wl{false};
    Eigen::Matrix4d scan_T_wl{Eigen::Matrix4d::Identity()};
    bool stale_archive_only{false};
    std::shared_ptr<std::promise<void>> barrier;
    std::chrono::steady_clock::time_point enqueued{};
  };

  void startWorkerThreads();
  void stopWorkerThreads(bool keep_save_thread = false);
  /// 停止着色线程并等它排空 color_queue_（幂等）。
  void stopColorThread();
  /// 停止落盘线程并等它写完队列里剩下的段（幂等）。
  void stopSaveThread();
  /// 停止图像落盘线程并把队列里剩下的 PNG 编码完（幂等）。
  void stopImgSaveThread();
  bool pushInputEvent(InputEvent event);
  bool pushColorEvent(ColorEvent event);
  void workerLoop();
  void colorLoop();
  void saveLoop();
  void imgSaveLoop();
  /// 对镜像缓存取一致性快照（着色线程每轮开头调用）。
  ColorSnapshot takeColorSnapshot() const;
  // ---- 工作线程 → 着色线程镜像推送（短临界区 + 唤醒） ----
  void pushColorImage(const cv::Mat& rectified, double stamp);
  void pushColorPose(const colorizer::PoseSample& sample);
  /// 镜像自 worker cam_pose_cache_ 的独立相机位姿源（纹理精修结果）。
  void pushColorCamPose(const colorizer::PoseSample& sample);
  void pushColorOwnPose(const colorizer::PoseSample& sample);
  /// 回灌模式下 processVisualFrame 会改写 own_pose_cache_ 尾采样，同步镜像。
  void updateColorOwnPoseBack(const Eigen::Matrix4d& T_wl, double stamp);
  /// Append one per-scan color accounting row. Color thread only.
  void writeColorAccountingRow(double stamp, std::size_t input,
                               std::size_t colored, std::size_t uncolored,
                               std::size_t highlighted, bool completed,
                               std::size_t archived_colored = 0,
                               std::size_t archived_uncolored = 0,
                               std::size_t archived_highlight = 0);
  /// Flush and close the accounting CSV. Called by shutdownAndSave().
  void closeColorAccounting();
  /// 每 60 s 打印一次延时窗口（timing_en 开启且有记录时），工作线程调用
  void maybePrintLatencyWindow();

  struct ColorSegment {
    pcl::PointCloud<pcl::PointXYZRGB> points;
    std::shared_ptr<colorizer::VoxelColorMedian16> median;
    /// 分片模式下颜色已在移交时刻用实时 median_map_ 回填完毕（与"拷贝快照后
    /// 回填"同一时点、同一 colorAt，结果逐点一致），落盘线程不再二次回填。
    bool color_resolved{false};
    /// 未染色段：写 uncolored_%05zu.pcd，不做中位数回填。
    bool is_uncolored{false};
    /// 高光段：写 highlight_%05zu.pcd，不做中位数回填。
    bool is_highlight{false};
    /// 移交时刻的最新去畸变帧（引用计数浅拷贝，仅彩色段携带）。
    cv::Mat frame;
  };

  void requestColoredMapSave();
  void requestUncoloredMapSave();
  void requestHighlightMapSave();
  void writeColoredSnapshot(std::deque<ColorSegment> segments);

  std::deque<InputEvent> input_queue_;
  std::mutex input_mutex_;
  std::condition_variable input_cv_;
  bool input_stop_{false};
  std::atomic<std::size_t> stat_input_dropped_{0};
  std::atomic<std::uint64_t> stat_color_event_attempts_{0};
  std::atomic<std::uint64_t> stat_color_fault_injected_{0};
  std::atomic<std::uint64_t> stat_color_process_exception_{0};
  std::atomic<std::uint64_t> stat_color_save_fail_{0};
  std::atomic<std::uint64_t> stat_color_queue_drop_{0};
  std::atomic<std::uint64_t> stat_color_wait_timeout_{0};
  std::thread worker_;

  // ---- 着色线程：独立事件队列 + 镜像缓存 ----
  std::deque<ColorEvent> color_queue_;
  std::mutex color_mutex_;
  std::condition_variable color_cv_;
  bool color_stop_{false};
  /// worker 推入新图像/位姿后置真并 notify，唤醒着色线程重试待配对帧。
  std::atomic<bool> color_wake_{false};
  std::thread color_thread_;
  /// 保护 color_*_cache_（worker 写、着色线程读快照）。
  mutable std::mutex color_cache_mutex_;
  std::vector<colorizer::TimedImage> color_image_cache_;
  std::vector<colorizer::PoseSample> color_pose_cache_;
  std::vector<colorizer::PoseSample> color_cam_pose_cache_;
  std::vector<colorizer::PoseSample> color_own_pose_cache_;

  // 延时计时：img_enqueue_wall_ 由 worker 写、着色线程读（原子交接）；
  // last_timing_report_ 仅工作线程读写；
  // latency_timer_ 内部加锁（退出总报告可能来自 shutdown 线程）。
  superlivo_common::LatencyTimer latency_timer_;
  std::atomic<std::chrono::steady_clock::time_point> img_enqueue_wall_{};
  std::chrono::steady_clock::time_point last_timing_report_{};

  std::size_t save_handed_points_{0};
  std::deque<ColorSegment> save_segments_;
  bool save_pending_{false};
  std::mutex save_mutex_;
  std::condition_variable save_cv_;
  bool save_stop_{false};
  std::thread save_thread_;
  /// 图像落盘独立线程：worker 只入队（Mat 浅拷贝），PNG 编码在此线程完成。
  std::mutex img_save_mutex_;
  std::condition_variable img_save_cv_;
  std::deque<std::pair<cv::Mat, std::string>> img_save_queue_;
  bool img_save_stop_{false};
  std::thread img_save_thread_;
  pcl::PointCloud<pcl::PointXYZRGB> save_buffer_;
  /// Number of map points in the last successful non-shard async snapshot.
  /// Save thread writes; shutdown reads only after stopSaveThread() joins it.
  std::size_t async_saved_map_points_{0};
  std::shared_ptr<colorizer::VoxelColorMedian16> save_median_;
  /// 分片落盘（pcd_save_interval_frames > 0）：每片一个 colored_%05zu.pcd。
  std::size_t save_interval_frames_{0};
  double shard_interval_sec_{0.0};
  bool shard_mode_{false};  ///< 帧数或秒数任一开启即进入分片模式
  std::chrono::steady_clock::time_point last_shard_time_{};
  std::size_t shard_index_{0};
  std::size_t frames_since_shard_{0};
  // ---- 未染色点云（着色线程独占，与 colored_map_ 同生命周期）----
  bool save_uncolored_{true};
  bool save_frame_{true};
  cv::Mat latest_color_frame_;  ///< 着色线程独占：每轮快照更新，移交时挂到段上
  pcl::PointCloud<pcl::PointXYZRGB> uncolored_map_;
  std::size_t uncolored_handed_points_{0};
  std::size_t uncolored_shard_index_{0};
  std::chrono::steady_clock::time_point last_uncolored_shard_time_{};
  bool uncolored_capacity_warned_{false};
  // ---- 高光点云（着色线程独占；采样像素为高光而未着色的点）----
  bool save_highlight_{true};
  pcl::PointCloud<pcl::PointXYZRGB> highlight_map_;
  std::size_t highlight_handed_points_{0};
  std::size_t highlight_shard_index_{0};
  std::chrono::steady_clock::time_point last_highlight_shard_time_{};
  bool highlight_capacity_warned_{false};
  /// shutdownAndSave() 只执行一次；并发调用者（shutdown 钩子 / 主线程 /
  /// 析构）会阻塞到那次执行完成，保证进程退出前文件已落盘。
  std::once_flag shutdown_once_;

  // ---- 输出回调 ----
  mutable std::mutex cb_mutex_;
  ColoredCloudCallback colored_cb_;
  OdomCallback odom_cb_;
  FactorCallback factor_cb_;
  LogCallback log_cb_;

  // ---- 日志节流（工作线程与落盘线程都会写，需加锁） ----
  mutable std::mutex log_last_mutex_;
  mutable std::map<std::string, std::chrono::steady_clock::time_point> log_last_;

  // ---- 配置与算法模块（构造后不变） ----
  VisualPipelineOptions opt_;
  /// 视觉抽帧系数（>=1）与输入排队时延上限（秒，<=0 关闭）。
  int visual_decimate_{1};
  double max_queue_latency_{0.5};
  std::unique_ptr<KltFrontend> frontend_;
  std::unique_ptr<VoxelPatchMap> voxel_patch_map_;
  std::ofstream voxel_patch_trace_file_;
  bool voxel_patch_trace_header_written_{false};
  std::uint64_t voxel_patch_frame_index_{0};
  std::unique_ptr<WindowMultiviewTracker> window_ba_;
  std::ofstream window_ba_file_;
  std::unique_ptr<LidarDepthAssociation> depth_assoc_;
  std::unique_ptr<ReprojectionConstraint> reproj_;
  std::unique_ptr<DegeneracyGate> gate_;
  std::unique_ptr<VisualUpdate> visual_update_;
  std::unique_ptr<VisualNavigationSafety> navigation_safety_;
  std::ofstream navigation_trace_file_;
  bool navigation_trace_header_written_{false};
  std::unique_ptr<PersistentVisualAnchor> persistent_anchor_;
  std::ofstream visual_timing_file_;
  std::ofstream color_submit_timing_file_;
  std::mutex color_submit_timing_mutex_;
  std::ofstream host_timing_file_;
  std::mutex host_timing_mutex_;
  std::uint64_t host_timing_rows_{0};
  std::ofstream anchor_trace_file_;
  bool anchor_trace_header_written_{false};
  std::uint64_t anchor_frame_index_{0};
  colorizer::ColorizerPipeline::Options colorizer_options_;

  // ---- 相机/外参 ----
  colorizer::CameraIntrinsics intrinsics_;
  std::vector<double> distortion_;
  Eigen::Matrix4d T_lc_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_wl_{Eigen::Matrix4d::Identity()};
  std::atomic<double> img_time_offset_{0.0};
  mutable bool rectify_maps_ready_{false};
  mutable cv::Mat rectify_map1_;
  mutable cv::Mat rectify_map2_;

  // ---- 数据缓存（仅工作线程访问；彩色所需副本经 color_*_cache_ 镜像交接） ----
  std::vector<colorizer::PoseSample> pose_cache_;
  std::vector<colorizer::PoseSample> cam_pose_cache_;
  std::vector<colorizer::PoseSample> tum_color_poses_;
  std::vector<LidarWorldPoint> local_map_;
  std::vector<LidarWorldPoint> sweep_;
  struct FeatureWorldHistory {
    double stamp{0.0};
    Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  };
  std::unordered_map<int, FeatureWorldHistory> feature_world_history_;
  // FL2 normal_en 对应：世界系体素平面累积，用于给 LiDAR 点提供法向先验。
  struct NormalVoxel {
    Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d sum_xx{Eigen::Matrix3d::Zero()};
    int count{0};
    bool has_normal{false};
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  };
  std::unordered_map<std::uint64_t, NormalVoxel> normal_voxels_;
  void updateLidarNormalVoxels(const std::vector<LidarWorldPoint>& points);
  std::uint64_t normalVoxelKey(const Eigen::Vector3d& p) const;

  // ---- 视觉修正状态 ----
  Eigen::Matrix4d pose_offset_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_lio_prev_raw_{Eigen::Matrix4d::Identity()};
  bool lio_prev_raw_valid_{false};
  std::vector<colorizer::PoseSample> own_pose_cache_;
  /// 与 LIO 原始样本解耦的修正量历史；T_corrected = T_delta * T_lio。
  std::vector<colorizer::PoseSample> correction_cache_;
  /// 彩色/几何专用修正量历史（相对原始 LIO）；仅 pose_refine 开启时写入。
  std::vector<colorizer::PoseSample> color_refine_delta_cache_;
  bool refine_smooth_init_{false};
  double refine_smooth_last_stamp_{-1.0};
  Eigen::Matrix3d refine_smooth_R_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d refine_smooth_t_{Eigen::Vector3d::Zero()};
  /// 回灌模式当前绝对修正量 T_corrected = reinject_delta_ * T_lio（限幅、可泄漏）。
  Eigen::Matrix4d reinject_delta_{Eigen::Matrix4d::Identity()};
  double last_reinject_stamp_{-1.0};
  double last_visual_stamp_{-1.0};
  double last_odom_stamp_{-1.0};
  /// 仅工作线程访问；视觉快照与 ESKF 修正各自使用独立序号空间。
  std::uint64_t factor_snapshot_sequence_{0};

  // ---- 有界同步 VIO 提交：LIO 线程等待，worker 线程完成并回填 ----
  struct PendingSyncImage {
    cv::Mat bgr;
    std::shared_ptr<const void> keepalive;
    double stamp{0.0};
    std::chrono::steady_clock::time_point received{};
  };
  std::mutex sync_mutex_;
  std::condition_variable sync_cv_;
  std::deque<PendingSyncImage> sync_images_;
  std::uint64_t sync_token_counter_{0};
  std::uint64_t sync_active_token_{0};
  bool sync_ready_{false};
  SyncCommitResult sync_result_;
  // Worker-only context for the image currently tied to a sync request.
  std::uint64_t sync_worker_token_{0};
  bool sync_worker_active_{false};
  double sync_worker_scan_stamp_{0.0};
  Eigen::Matrix4d sync_worker_T_wl_lio_{Eigen::Matrix4d::Identity()};

  // ---- 待注入 ESKF 的视觉修正（世界系左扰动） ----
  mutable std::mutex inject_mutex_;
  bool inject_pending_{false};
  double inject_stamp_{0.0};
  Eigen::Matrix4d inject_delta_{Eigen::Matrix4d::Identity()};

  // ---- 帧间光度精修状态（仅着色线程访问） ----
  bool photo_prev_valid_{false};
  cv::Mat photo_prev_gray_;
  Eigen::Matrix4d photo_prev_T_cw_{Eigen::Matrix4d::Identity()};
  double photo_prev_stamp_{-1.0};
  /// 平滑后的世界系左扰动修正（T_refined = Δ * T_init）。
  bool photo_corr_valid_{false};
  Eigen::Matrix4d photo_corr_delta_{Eigen::Matrix4d::Identity()};
  double photo_corr_stamp_{0.0};
  /// 累积彩色地图的灰度哈希（3 cm 体素 -> 灰度），用于地图锚定光度对齐。
  std::unordered_map<std::uint64_t, float> map_gray_;
  /// 已建图区域去重占用表（map_dedup_voxel>0 时启用）
  std::unordered_map<std::uint64_t, std::uint8_t> map_dedup_;
  /// 锚点是否冻结（两遍法的第二遍），以及对应体素分辨率倒数。
  bool map_gray_frozen_{false};
  double map_gray_inv_{1.0 / 0.03};

  // ---- 退化签名 ----
  mutable std::mutex degen_mutex_;
  superlivo_common::DegeneracySignature degen_sig_;
  double degen_recv_time_{-1.0};
  bool degen_stale_warned_{false};
  bool degen_seen_{false};

  // ---- 彩色地图（着色线程独占；shutdown join 后由收尾线程补完尾段） ----
  pcl::PointCloud<pcl::PointXYZRGB> colored_map_;
  colorizer::VoxelColorMedian16 median_map_;
  bool pcd_capacity_warned_{false};
  std::size_t pcd_saved_points_{0};
  std::deque<PendingColorFrame> pending_color_;
  std::deque<PendingCloud> pending_clouds_;
  double last_colored_cloud_stamp_{-1.0};
  /// 旧地图重投影的轻量空间索引，仅在 online_map_reproject_max_points>0 时构建。
  struct MapVoxelKey {
    std::int32_t x, y, z;
    bool operator==(const MapVoxelKey& o) const {
      return x == o.x && y == o.y && z == o.z;
    }
  };
  struct MapVoxelKeyHash {
    std::size_t operator()(const MapVoxelKey& k) const {
      std::uint64_t h = static_cast<std::uint32_t>(k.x) * 0x9e3779b97f4a7c15ULL;
      h ^= static_cast<std::uint32_t>(k.y) * 0xc2b2ae3d27d4eb4fULL;
      h ^= static_cast<std::uint32_t>(k.z) * 0x165667b19e3779f9ULL;
      return static_cast<std::size_t>(h ^ (h >> 31));
    }
  };
  std::unordered_map<MapVoxelKey, std::uint32_t, MapVoxelKeyHash> map_reproject_index_;
  std::size_t map_reproject_indexed_points_{0};
  std::uint64_t stat_map_reproject_candidates_{0};
  std::uint64_t stat_map_reproject_colored_{0};

  // ---- 轨迹 / 图像落盘（仅工作线程写） ----
  std::ofstream pose_file_;
  std::ofstream visual_pose_file_;
  std::ofstream pose_trace_file_;
  // Written only by the color thread after each append-only map update.
  std::ofstream source_sweep_index_file_;
  std::ofstream color_accounting_file_;
  std::size_t color_accounting_rows_{0};
  bool source_sweep_index_header_{false};
  std::size_t source_sweep_index_count_{0};
  bool source_sweep_index_invalid_{false};
  bool pose_trace_header_written_{false};
  std::size_t visual_pose_frame_count_{0};
  std::string img_save_dir_resolved_;
  std::size_t pose_frame_count_{0};
  std::size_t img_frame_count_{0};
  /// 上一张已保存图像的墙钟时刻（时间抽帧用；不用消息时间戳，避免在线时钟
  /// 标定把 img_time_offset 从宿主域切到雷达域时造成时间戳倒退 2 亿秒）。
  std::chrono::steady_clock::time_point last_img_save_wall_{};

  // ---- 统计（worker / 着色线程 / statsString 读取线程三方触碰，全部原子化） ----
  std::atomic<std::size_t> stat_colorizer_calls_{0};
  std::atomic<std::size_t> stat_colored_frames_{0};
  std::atomic<std::size_t> stat_drop_no_image_{0};
  std::atomic<std::size_t> stat_drop_pose_{0};
  std::atomic<std::size_t> stat_deferred_{0};
  std::atomic<std::size_t> stat_skip_duplicate_{0};
  std::atomic<std::size_t> stat_drop_accum_{0};
  /// 视觉抽帧跳过的图像数（visual_decimate > 1 时）。
  std::atomic<std::size_t> stat_visual_skipped_{0};
  /// 延时保护丢弃的输入事件数（排队超过 max_queue_latency；worker 与着色线程共用）。
  std::atomic<std::size_t> stat_drop_stale_{0};
  std::atomic<std::size_t> stat_stale_image_{0};
  std::atomic<std::size_t> stat_stale_cloud_{0};
  /// 已入队的图像计数（抽帧用）。
  std::atomic<std::size_t> img_seen_{0};
  std::atomic<std::size_t> stat_visual_frames_{0};
  std::atomic<std::size_t> stat_visual_accepted_{0};
  std::atomic<std::size_t> stat_visual_constraints_{0};
  std::atomic<std::size_t> stat_color_pose_frames_{0};
  std::atomic<std::size_t> stat_color_pose_accepted_{0};
  std::atomic<std::size_t> stat_color_pose_rejected_{0};
  // Aggregated colorizer stage counters (only the color thread writes).
  colorizer::ColorizerPipeline::Stats color_stage_total_;
};

}  // namespace superlivo_a
