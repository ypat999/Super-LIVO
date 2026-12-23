#include "super_livo_visual_a/pipeline/color_pose_lookup.hpp"
#include "super_livo_visual_a/pipeline/pose_correction_history.hpp"
#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include "super_livo_visual_a/color/nn_color_transfer.hpp"
#include "super_livo_visual_a/combo/visual_factor_snapshot.hpp"
#include "super_livo_visual_a/utils/thread_tuning.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#if defined(SUPER_LIVO_HAVE_SURF)
#include <opencv2/xfeatures2d/nonfree.hpp>
#endif
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

namespace superlivo_a {

namespace {

/// 位姿历史缓冲允许的最大相邻采样间隔（秒）。
/// 注意：这与 color.sync_max_offset（图像-点云同步窗口）是两件事，不能混用。
/// /lio/odom 约 10 Hz（间隔 0.1 s），这里留 5 倍余量，仅用于拒绝真正的空洞。
constexpr double kPoseHistoryMaxGapSec = 0.5;

/// 待着色帧最长等待时间（秒）。t_img 一般比 t_cloud 晚 img_time_offset（0.1 s），
/// 等 1 s 还拿不到位姿说明确实没有后续 odom（例如 bag 结束），此时丢弃并计数。
constexpr double kPendingColorTimeoutSec = 1.0;

/// 待着色队列上限，防止 odom 长时间缺失时内存膨胀。
constexpr std::size_t kMaxPendingColorFrames = 8;

/// 等图像队列：上限与超时（秒）。图像回调比 dense 云慢约 1 帧属正常，
/// 队列 6 帧≈0.6 s 足够吸收；超过 1 s 配不到图说明相机真断流。
constexpr std::size_t kMaxPendingClouds = 6;
constexpr double kPendingCloudTimeoutSec = 1.0;

/// so(3) 反对称矩阵。
Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
       -v.y(), v.x(), 0.0;
  return m;
}

/// so(3) 指数映射（罗德里格斯公式）。
Eigen::Matrix3d so3Exp(const Eigen::Vector3d& w) {
  const double theta = w.norm();
  if (theta < 1e-10) {
    return Eigen::Matrix3d::Identity() + skew(w);
  }
  return Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
}

/// so(3) 对数映射：把旋转矩阵还原为旋转向量。
Eigen::Vector3d so3Log(const Eigen::Matrix3d& R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}

/// 把世界系左扰动修正量限制在给定平移/旋转上限内。
Eigen::Matrix4d clampCorrection(const Eigen::Matrix4d& T_delta, double max_pos_m,
                                double max_rot_rad) {
  Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
  if (!T_delta.allFinite()) return out;
  Eigen::Vector3d phi = so3Log(T_delta.block<3, 3>(0, 0));
  if (max_rot_rad >= 0.0 && phi.norm() > max_rot_rad) {
    phi *= max_rot_rad / std::max(1e-12, phi.norm());
  }
  Eigen::Vector3d t = T_delta.block<3, 1>(0, 3);
  if (max_pos_m >= 0.0 && t.norm() > max_pos_m) {
    t *= max_pos_m / std::max(1e-12, t.norm());
  }
  out.block<3, 3>(0, 0) = so3Exp(phi);
  out.block<3, 1>(0, 3) = t;
  return out;
}

/// 中位数（与 B 方案 temporal bias 同口径）。
double medianOf(std::vector<double> values) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  const double hi = values[mid];
  if (values.size() % 2 == 1) return hi;
  const double lo = *std::max_element(values.begin(), values.begin() + mid);
  return 0.5 * (lo + hi);
}

/// 向量残差的中位模：x/y 分别取中位后再求模。
double medianVectorNorm(const std::vector<Eigen::Vector2d>& values) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::vector<double> xs;
  std::vector<double> ys;
  xs.reserve(values.size());
  ys.reserve(values.size());
  for (const auto& v : values) {
    xs.push_back(v.x());
    ys.push_back(v.y());
  }
  const double mx = medianOf(std::move(xs));
  const double my = medianOf(std::move(ys));
  return std::sqrt(mx * mx + my * my);
}

}  // namespace

// ============================================================================
// 构造 / 析构
// ============================================================================

VisualPipeline::VisualPipeline(const VisualPipelineOptions& options) : opt_(options) {
  intrinsics_ = opt_.intrinsics;
  distortion_ = opt_.distortion;
  T_lc_ = makeTlcFromRclPcl(opt_.Rcl, opt_.Pcl);
  img_time_offset_.store(opt_.img_time_offset);
  pose_history_max_gap_sec_ = opt_.pose_history_max_gap_sec > 0.0
                                  ? opt_.pose_history_max_gap_sec
                                  : kPoseHistoryMaxGapSec;
  visual_decimate_ = std::max(1, opt_.visual_decimate);
  max_queue_latency_ = opt_.max_queue_latency;
  if (opt_.reinject && opt_.use_imu_propagation) {
    log(LogLevel::kWarn,
        "reinject + IMU propagation 为未验证组合：IMU 传播位姿会跳过历史修正 "
        "缓存查询，不能解释为连续修正回灌；请分别启用或先实现修正量传播。");
  }

  // ---- 前端 ----
  frontend_ = std::make_unique<KltFrontend>(opt_.klt);
  window_ba_ = std::make_unique<WindowMultiviewTracker>(opt_.window_ba);

  // ---- 深度关联（内参由相机内参统一注入） ----
  LidarDepthAssociation::Options depth = opt_.depth;
  depth.fx = intrinsics_.fx;
  depth.fy = intrinsics_.fy;
  depth.cx = intrinsics_.cx;
  depth.cy = intrinsics_.cy;
  depth.image_width = intrinsics_.width;
  depth.image_height = intrinsics_.height;
  depth_assoc_ = std::make_unique<LidarDepthAssociation>(depth);

  // ---- 重投影 ----
  ReprojectionConstraint::Options reproj = opt_.reproj;
  reproj.fx = intrinsics_.fx;
  reproj.fy = intrinsics_.fy;
  reproj.cx = intrinsics_.cx;
  reproj.cy = intrinsics_.cy;
  reproj_ = std::make_unique<ReprojectionConstraint>(reproj);

  // ---- 门控 / 更新 ----
  gate_ = std::make_unique<DegeneracyGate>(opt_.gate);
  visual_update_ = std::make_unique<VisualUpdate>(opt_.update);
  navigation_safety_ = std::make_unique<VisualNavigationSafety>(opt_.navigation_safety);
  if (!opt_.navigation_trace_csv.empty()) {
    navigation_trace_file_.open(opt_.navigation_trace_csv,
                                std::ios::out | std::ios::trunc);
    if (!navigation_trace_file_.is_open()) {
      log(LogLevel::kWarn, "无法打开 navigation trace: " + opt_.navigation_trace_csv);
    }
  }
  if (opt_.window_ba.enabled && !opt_.visual_timing_csv.empty()) {
    namespace fs = std::filesystem;
    const fs::path timing_path(opt_.visual_timing_csv);
    const fs::path window_path = timing_path.parent_path() / "window_ba_trace.csv";
    window_ba_file_.open(window_path, std::ios::out | std::ios::trunc);
    if (window_ba_file_.is_open()) {
      window_ba_file_ << "stamp,frames,seeds,detected,matches,associations,"
                         "tracks,multiview_tracks,observations,lidar_points,"
                         "triangulated,optimized_points,accepted_observations,"
                         "holdout_observations,observation_holdout_count,"
                         "track_holdout_observations,track_holdout_tracks,"
                         "rejected_reproj,solved,iterations,"
                         "match_ms,triangulate_ms,optimize_ms,initial_rmse,"
                         "initial_current_rmse,initial_history_rmse,"
                         "initial_accepted_rmse,initial_holdout_rmse,"
                         "initial_track_holdout_rmse,"
                         "final_rmse,final_holdout_rmse,final_track_holdout_rmse,"
                         "shift_rot_deg,shift_trans_m,history_shift_rot_deg,"
                         "history_shift_trans_m,current_t_wc_x,current_t_wc_y,"
                         "current_t_wc_z,message\n";
    }
  }
  if (!opt_.visual_timing_csv.empty()) {
    visual_timing_file_.open(opt_.visual_timing_csv, std::ios::out | std::ios::trunc);
    if (visual_timing_file_.is_open()) {
      visual_timing_file_ << "stamp,front_ms,depth_ms,reproj_ms,gate_ms,update_ms,"
                             "publish_ms,total_ms,valid_blocks,tracked,accepted,"
                             "detected,lk_failed,backward_failed,outside_image,outside_roi,"
                             "rejected_fb,patch_attempted,patch_reconnected,patch_rejected,"
                             "track_age_p50,reconnected_active,"
                             "long_eligible,long_ok,long_fused,long_rejected,age_rejected\n";
    } else {
      log(LogLevel::kWarn, "无法打开 visual timing CSV: " + opt_.visual_timing_csv);
    }
  }
  if (!opt_.color_submit_timing_csv.empty()) {
    color_submit_timing_file_.open(opt_.color_submit_timing_csv,
                                   std::ios::out | std::ios::trunc);
    if (color_submit_timing_file_.is_open()) {
      color_submit_timing_file_ << "stamp,submit_ms,points\n";
    }
  }
  if (!opt_.host_timing_csv.empty()) {
    host_timing_file_.open(opt_.host_timing_csv, std::ios::out | std::ios::trunc);
    if (host_timing_file_.is_open()) {
      host_timing_file_ << "stamp,total_ms,observe_ms,injected\n";
      host_timing_file_.flush();
    } else {
      log(LogLevel::kWarn, "无法打开 host timing CSV: " + opt_.host_timing_csv);
    }
  }
  if (opt_.persistent_anchor_enabled) {
    persistent_anchor_ = std::make_unique<PersistentVisualAnchor>(opt_.anchor);
  }
  if (!opt_.anchor_trace_csv.empty()) {
    anchor_trace_file_.open(opt_.anchor_trace_csv, std::ios::out | std::ios::trunc);
    if (!anchor_trace_file_.is_open()) {
      log(LogLevel::kWarn, "无法打开 anchor trace: " + opt_.anchor_trace_csv);
    }
  }
  if (opt_.voxel_patch_enabled) {
    voxel_patch_map_ = std::make_unique<VoxelPatchMap>(opt_.voxel_patch);
    if (!opt_.voxel_patch_trace_csv.empty()) {
      voxel_patch_trace_file_.open(opt_.voxel_patch_trace_csv,
                                   std::ios::out | std::ios::trunc);
      if (!voxel_patch_trace_file_.is_open()) {
        log(LogLevel::kWarn,
            "无法打开 voxel patch trace: " + opt_.voxel_patch_trace_csv);
      }
    }
    log(LogLevel::kInfo,
        std::string("体素 patch 特征地图=开（") +
            (opt_.voxel_patch_diagnostic ? "诊断模式，不参与位姿更新"
                                         : "匹配结果并入重投影更新") +
            "）");
  }

  // ---- 在线时间偏差估计（实验项，默认关闭） ----
  if (opt_.temporal_bias.enabled) {
    temporal_bias_grid_.clear();
    if (opt_.temporal_bias.search_max_ms > opt_.temporal_bias.search_min_ms) {
      for (double ms = opt_.temporal_bias.search_min_ms;
           ms <= opt_.temporal_bias.search_max_ms + 1e-6;
           ms += opt_.temporal_bias.search_step_ms) {
        temporal_bias_grid_.push_back(ms * 1e-3);
      }
    }
    if (temporal_bias_grid_.size() < 3) {
      opt_.temporal_bias.enabled = false;
      log(LogLevel::kWarn, "temporal_bias 搜索网格点数 <3，已禁用");
    } else {
      std::error_code ec;
      std::filesystem::create_directories(opt_.pcd_save_dir, ec);
      const std::string path =
          (std::filesystem::path(opt_.pcd_save_dir) / "temporal_bias.csv").string();
      temporal_bias_stream_.open(path, std::ios::out | std::ios::trunc);
      if (temporal_bias_stream_.is_open()) {
        temporal_bias_stream_
            << "frame,image_id,header_stamp,host_stamp,accepted,reason,"
               "n_pairs,median_flow_px,frame_best_dt_ms,frame_best_res_px,"
               "frame_zero_res_px,curve_range_px,aggregate_best_dt_ms,"
               "aggregate_improvement_px,applied_bias_ms,locked\n"
            << std::setprecision(9);
        log(LogLevel::kInfo, "temporal_bias 输出: " + path);
      } else {
        log(LogLevel::kWarn, "无法打开 temporal_bias CSV: " + path);
      }
    }
  }

  // ---- 彩色流水线（着色线程每帧按当前相机位姿重建，只读配置，线程安全） ----
  colorizer_options_ = opt_.colorizer;
  colorizer_options_.intrinsics = intrinsics_;
  colorizer_options_.T_cl = Eigen::Matrix4d::Identity();

  median_map_.set_voxel_size(opt_.median_voxel_size);
  if (opt_.color_tum_pose_source) {
    std::ifstream in(opt_.color_tum_pose_file);
    if (!in) throw std::runtime_error("cannot open color TUM poses: " +
                                      opt_.color_tum_pose_file);
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::istringstream ss(line);
      double stamp, tx, ty, tz, qx, qy, qz, qw;
      if (!(ss >> stamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
      Eigen::Quaterniond q(qw, qx, qy, qz);
      if (!q.coeffs().allFinite() || q.norm() < 1e-9) continue;
      q.normalize();
      colorizer::PoseSample sample;
      sample.stamp = stamp;
      sample.T_wl = Eigen::Matrix4d::Identity();
      sample.T_wl.block<3, 3>(0, 0) = q.toRotationMatrix();
      sample.T_wl.block<3, 1>(0, 3) = Eigen::Vector3d(tx, ty, tz);
      tum_color_poses_.push_back(sample);
    }
    if (tum_color_poses_.size() < 10)
      throw std::runtime_error("too few color TUM poses");
  }
  save_interval_frames_ = opt_.pcd_save_interval_frames;
  shard_interval_sec_ = opt_.pcd_shard_interval_sec;
  shard_mode_ = save_interval_frames_ > 0 || shard_interval_sec_ > 0.0;
  last_shard_time_ = std::chrono::steady_clock::now();

  // ---- 轨迹 / 图像落盘（目录解析与文件打开，参照 FAST-LIVO2 evo/image_save） ----
  if (opt_.pose_output_en) {
    const std::string dir =
        opt_.pose_save_dir.empty() ? opt_.pcd_save_dir : opt_.pose_save_dir;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    std::string seq = opt_.pose_seq_name.empty() ? "scene_move" : opt_.pose_seq_name;
    if (seq.size() < 4 || seq.substr(seq.size() - 4) != ".txt") {
      seq += ".txt";
    }
    const std::filesystem::path seq_path(seq);
    const std::string lio_name =
        "lio_" + seq_path.stem().string() + ".tum";
    const std::string visual_name =
        "visual_" + seq_path.stem().string() + ".tum";
    const std::string path = (std::filesystem::path(dir) / lio_name).string();
    const std::string visual_path =
        (std::filesystem::path(dir) / visual_name).string();
    if (!ec) {
      pose_file_.open(path, std::ios::out | std::ios::trunc);
      visual_pose_file_.open(visual_path, std::ios::out | std::ios::trunc);
    }
    if (pose_file_.is_open() && visual_pose_file_.is_open()) {
      pose_file_ << "# source: Super-LIO T_wl, TUM timestamp tx ty tz qx qy qz qw\n";
      visual_pose_file_ << "# source: A published visual T_wl, TUM timestamp tx ty tz qx qy qz qw\n";
      log(LogLevel::kInfo, "LIO 轨迹输出: " + path);
      log(LogLevel::kInfo, "Visual 轨迹输出: " + visual_path);
    } else {
      log(LogLevel::kWarn, "无法创建轨迹输出文件 " + path + " / " + visual_path +
                               ": " + ec.message());
    }
  }
  if (opt_.save_source_sweep_index && opt_.color_output_enabled) {
    std::error_code ec;
    std::filesystem::create_directories(opt_.pcd_save_dir, ec);
    const std::string index_path =
        (std::filesystem::path(opt_.pcd_save_dir) / "source_sweep_index.csv").string();
    source_sweep_index_file_.open(index_path, std::ios::out | std::ios::trunc);
    if (source_sweep_index_file_) {
      source_sweep_index_file_ << std::setprecision(17)
          << "sweep_index,t_cloud,range_start,range_end,added,"
             "T_wl_tx,T_wl_ty,T_wl_tz,T_wl_qx,T_wl_qy,T_wl_qz,T_wl_qw,"
             "point_id_available,post_save_voxel_filter\n";
      source_sweep_index_header_ = true;
    } else {
      log(LogLevel::kWarn, "无法写入 source sweep index: " + index_path);
    }
  }
  if (opt_.color_output_enabled) {
    std::error_code ec;
    std::filesystem::create_directories(opt_.pcd_save_dir, ec);
    const std::string accounting_path =
        (std::filesystem::path(opt_.pcd_save_dir) / "color_accounting.csv").string();
    color_accounting_file_.open(accounting_path, std::ios::out | std::ios::trunc);
    if (color_accounting_file_) {
      color_accounting_file_ << std::setprecision(17)
          << "t_cloud,input,colored,uncolored,highlighted,completed,"
             "cum_stage_input,cum_pose_fail,cum_outside,cum_fov,cum_hits,"
             "cum_depth_edge,cum_occlusion,cum_low_quality,cum_rgb_fail,"
             "cum_assigned,cum_queue_dropped,cum_pose_timeouts,"
             "archived_colored,archived_uncolored,archived_highlighted,"
             "not_archived\n";
    } else {
      log(LogLevel::kWarn, "无法写入 color accounting CSV: " + accounting_path);
    }
  }
  if (!opt_.debug_pose_trace_csv.empty()) {
    pose_trace_file_.open(opt_.debug_pose_trace_csv, std::ios::out | std::ios::trunc);
    if (!pose_trace_file_.is_open()) {
      log(LogLevel::kWarn, "无法打开 pose trace CSV: " + opt_.debug_pose_trace_csv);
    }
  }
  if (opt_.img_save_en) {
    img_save_dir_resolved_ = opt_.img_save_dir.empty()
                                 ? (std::filesystem::path(opt_.pcd_save_dir) / "image").string()
                                 : opt_.img_save_dir;
    std::error_code ec;
    std::filesystem::create_directories(img_save_dir_resolved_, ec);
    if (ec) {
      log(LogLevel::kWarn,
          "无法创建图像输出目录 " + img_save_dir_resolved_ + ": " + ec.message());
      img_save_dir_resolved_.clear();
    } else {
      log(LogLevel::kInfo, "图像输出: " + img_save_dir_resolved_);
    }
  }

  colored_map_.reserve(1024);
  // ---- 两遍法：载入第一遍的彩色地图作为只读锚点（3 cm 直接查找格） ----
  if (!opt_.photo_anchor_pcd.empty()) {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr anchor(new pcl::PointCloud<pcl::PointXYZRGB>);
    const int anchor_rc = pcl::io::loadPCDFile(opt_.photo_anchor_pcd, *anchor);
    std::fprintf(stderr, "[photo_anchor] load rc=%d path=%s\n", anchor_rc,
                 opt_.photo_anchor_pcd.c_str());
    if (anchor_rc == 0) {
      // Use the same direct-cell lookup resolution as online anchoring.  A
      // 1 cm frozen grid requires a new scan to hit the exact same occupied
      // cell twice; small viewpoint/scan differences then starve correspon-
      // dences even though the anchor loaded successfully.
      map_gray_inv_ = 1.0 / 0.03;
      map_gray_.reserve(anchor->size() / 4 + 16);
      for (const auto& p : anchor->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const std::int32_t ix = static_cast<std::int32_t>(std::floor(p.x * map_gray_inv_));
        const std::int32_t iy = static_cast<std::int32_t>(std::floor(p.y * map_gray_inv_));
        const std::int32_t iz = static_cast<std::int32_t>(std::floor(p.z * map_gray_inv_));
        const std::uint64_t key =
            (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 42) ^
            (static_cast<std::uint64_t>(static_cast<std::uint32_t>(iy)) << 21) ^
            static_cast<std::uint64_t>(static_cast<std::uint32_t>(iz));
        const float gray = 0.299F * p.r + 0.587F * p.g + 0.114F * p.b;
        auto it = map_gray_.find(key);
        if (it == map_gray_.end()) {
          map_gray_.emplace(key, gray);
        } else {
          it->second = 0.8F * it->second + 0.2F * gray;
        }
      }
      map_gray_frozen_ = true;
      std::fprintf(stderr, "[photo_anchor] loaded points=%zu voxels=%zu\n",
                   anchor->size(), map_gray_.size());
      log(LogLevel::kInfo, "锚点地图已载入（冻结）: " + opt_.photo_anchor_pcd + " 点=" +
                               std::to_string(anchor->size()) + " 体素=" +
                               std::to_string(map_gray_.size()));
    } else {
      log(LogLevel::kWarn, "锚点地图载入失败: " + opt_.photo_anchor_pcd);
    }
  }
  save_uncolored_ = opt_.save_uncolored;
  save_highlight_ = opt_.save_highlight;
  save_frame_ = opt_.save_frame_jpg;
  last_uncolored_shard_time_ = std::chrono::steady_clock::now();
  last_highlight_shard_time_ = std::chrono::steady_clock::now();
  startWorkerThreads();
  log(LogLevel::kInfo,
      std::string("VisualPipeline 初始化完成（进程内流水线，无 DDS）") +
          (opt_.voxel_outlier_filter
               ? ("，体素密度剪枝=开 min_nb=" + std::to_string(opt_.voxel_outlier_min_nb))
               : "，体素密度剪枝=关"));
}

VisualPipeline::~VisualPipeline() { shutdownAndSave(); }

// ============================================================================
// 公共接口
// ============================================================================

void VisualPipeline::setColoredCloudCallback(ColoredCloudCallback cb) {
  std::lock_guard<std::mutex> lk(cb_mutex_);
  colored_cb_ = std::move(cb);
}

void VisualPipeline::setOdomCallback(OdomCallback cb) {
  std::lock_guard<std::mutex> lk(cb_mutex_);
  odom_cb_ = std::move(cb);
}

void VisualPipeline::setFactorCallback(FactorCallback cb) {
  std::lock_guard<std::mutex> lk(cb_mutex_);
  factor_cb_ = std::move(cb);
}

void VisualPipeline::setImageTimeOffset(double offset) { img_time_offset_.store(offset); }

double VisualPipeline::imageTimeOffset() const { return img_time_offset_.load(); }

bool VisualPipeline::takeCorrection(double& stamp, Eigen::Matrix4d& T_delta) {
  std::lock_guard<std::mutex> lk(inject_mutex_);
  if (!inject_pending_) {
    return false;
  }
  inject_pending_ = false;
  stamp = inject_stamp_;
  T_delta = inject_delta_;
  return true;
}

void VisualPipeline::discardPendingCorrection() {
  if (!opt_.eskf_inject_enabled && !opt_.pose_correction_export_enabled) return;
  std::lock_guard<std::mutex> lk(inject_mutex_);
  inject_pending_ = false;
}

void VisualPipeline::recordHostFrameTiming(double stamp, double total_ms,
                                            double observe_ms, bool injected) {
  if (!opt_.host_timing_csv.empty()) {
    std::lock_guard<std::mutex> lock(host_timing_mutex_);
    if (host_timing_file_.is_open()) {
      host_timing_file_ << std::setprecision(17) << stamp << ',' << total_ms << ','
                        << observe_ms << ',' << (injected ? 1 : 0) << '\n';
      if ((++host_timing_rows_ % 20) == 0) host_timing_file_.flush();
    }
  }
}

void VisualPipeline::setLogCallback(LogCallback cb) {
  std::lock_guard<std::mutex> lk(cb_mutex_);
  log_cb_ = std::move(cb);
}

void VisualPipeline::submitImage(const cv::Mat& bgr, double stamp,
                                 std::shared_ptr<const void> keepalive) {
  if (bgr.empty()) {
    return;
  }
  if (!opt_.visual_localization_enabled && !opt_.color_output_enabled &&
      !opt_.img_save_en) {
    return;
  }
  if (opt_.sync_eskf_commit && opt_.visual_localization_enabled) {
    // The request may arrive after this image callback has returned. Preserve
    // both the Mat header and the ROS message owner until a request selects it.
    // A separate color-only event preserves every image for PCD projection;
    // only the selected image also runs VIO.
    InputEvent color_event;
    color_event.kind = InputEvent::Kind::kColorOnly;
    color_event.image = bgr;
    color_event.image_keepalive = keepalive;
    color_event.stamp = stamp;
    pushInputEvent(std::move(color_event));
    std::lock_guard<std::mutex> lk(sync_mutex_);
    sync_images_.push_back(PendingSyncImage{
        bgr, std::move(keepalive), stamp, std::chrono::steady_clock::now()});
    while (sync_images_.size() > 3) sync_images_.pop_front();
    sync_cv_.notify_all();
    return;
  }
  InputEvent ev;
  ev.kind = InputEvent::Kind::kImage;
  ev.image = bgr;  // 浅拷贝（引用计数），代价与指针拷贝相同。
  ev.image_keepalive = std::move(keepalive);
  ev.stamp = stamp;
  pushInputEvent(std::move(ev));
}

VisualPipeline::SyncCommitResult VisualPipeline::requestSyncVisualCommit(
    const SyncCommitRequest& request, double timeout_ms) {
  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(std::max(1, static_cast<int>(std::ceil(timeout_ms))));
  InputEvent event;
  std::uint64_t token = 0;
  {
    std::unique_lock<std::mutex> lk(sync_mutex_);
    const double target = request.image_header_stamp > 0.0
                               ? request.image_header_stamp
                               : request.scan_stamp - opt_.img_time_offset;
    for (;;) {
      // A previous timeout invalidates its worker result. Drop images that did
      // not arrive in time, then wait briefly for this scan's nearby image.
      const auto now = std::chrono::steady_clock::now();
      double best_dt = opt_.sync_image_max_dt_sec;
      std::size_t best_index = 0;
      bool have_image = false;
      for (std::size_t i = 0; i < sync_images_.size(); ++i) {
        const double age =
            std::chrono::duration<double>(now - sync_images_[i].received).count();
        if (age > 0.5) continue;
        const double dt = std::abs(sync_images_[i].stamp - target);
        if (dt <= best_dt) {
          best_dt = dt;
          best_index = i;
          have_image = true;
        }
      }
      if (have_image) {
        event.kind = InputEvent::Kind::kSyncImage;
        event.stamp = sync_images_[best_index].stamp;
        event.image = sync_images_[best_index].bgr;
        event.image_keepalive = sync_images_[best_index].keepalive;
        token = ++sync_token_counter_;
        event.sync_token = token;
        event.sync_scan_stamp = request.scan_stamp;
        event.sync_T_wl_lio = request.T_wl_lio;
        sync_images_.clear();  // one image belongs to one LiDAR frame
        sync_active_token_ = token;
        sync_ready_ = false;
        sync_result_ = SyncCommitResult{};
        sync_result_.image_stamp = event.stamp;
        break;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        SyncCommitResult r;
        r.reason = "no-matching-image";
        return r;
      }
      sync_cv_.wait_until(lk, deadline);
    }
  }
  if (!pushInputEvent(std::move(event))) {
    std::lock_guard<std::mutex> lk(sync_mutex_);
    if (sync_active_token_ == token) sync_active_token_ = 0;
    SyncCommitResult r;
    r.reason = "worker-stopped";
    return r;
  }

  std::unique_lock<std::mutex> lk(sync_mutex_);
  const bool ready = sync_cv_.wait_until(lk, deadline, [&] {
    return (sync_ready_ && sync_result_.completed) || sync_active_token_ != token;
  });
  if (!ready || !sync_ready_ || !sync_result_.completed ||
      sync_active_token_ != token) {
    if (sync_active_token_ == token) sync_active_token_ = 0;
    // The event may still be queued. Remove it so a timeout cannot leave a
    // chain of stale visual jobs ahead of subsequent LiDAR frames.
    {
      std::lock_guard<std::mutex> input_lk(input_mutex_);
      for (auto it = input_queue_.begin(); it != input_queue_.end();) {
        if (it->kind == InputEvent::Kind::kSyncImage && it->sync_token == token) {
          it = input_queue_.erase(it);
        } else {
          ++it;
        }
      }
    }
    SyncCommitResult r;
    r.reason = "visual-timeout";
    return r;
  }
  SyncCommitResult result = sync_result_;
  sync_ready_ = false;
  sync_active_token_ = 0;
  return result;
}

void VisualPipeline::finishSyncVisualCommit(
    std::uint64_t token, bool candidate, const FactorSnapshot* snapshot,
    const std::string& reason) {
  std::lock_guard<std::mutex> lk(sync_mutex_);
  if (token == 0 || token != sync_active_token_) return;
  sync_result_.completed = true;
  sync_result_.candidate = candidate;
  sync_result_.reason = reason;
  if (snapshot != nullptr) sync_result_.snapshot = *snapshot;
  sync_ready_ = true;
  sync_cv_.notify_all();
}

void VisualPipeline::submitOdom(const Eigen::Matrix4d& T_wl, double stamp) {
  InputEvent ev;
  ev.kind = InputEvent::Kind::kOdom;
  ev.T = T_wl;
  ev.stamp = stamp;
  pushInputEvent(std::move(ev));
}

void VisualPipeline::submitImuPropagation(const Eigen::Matrix4d& T_wl, double stamp) {
  if (!opt_.use_imu_propagation) return;
  InputEvent ev;
  ev.kind = InputEvent::Kind::kImuPropagation;
  ev.T = T_wl;
  ev.stamp = stamp;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    // High-rate IMU samples must not accumulate behind slow KLT frames. Keep
    // only the newest pending IMU event. An older out-of-order arrival is
    // dropped here rather than replacing the newer pending state; the worker
    // additionally rejects samples at/before the latest LIO posterior stamp.
    for (auto it = input_queue_.rbegin(); it != input_queue_.rend(); ++it) {
      if (it->kind == InputEvent::Kind::kImuPropagation) {
        if (it->stamp <= stamp) {
          it->T = T_wl;
          it->stamp = stamp;
        }
        input_cv_.notify_one();
        return;
      }
    }
    input_queue_.push_back(std::move(ev));
  }
  input_cv_.notify_one();
}

void VisualPipeline::submitCamOdom(const Eigen::Matrix4d& T_wl, double stamp) {
  InputEvent ev;
  ev.kind = InputEvent::Kind::kCamOdom;
  ev.T = T_wl;
  ev.stamp = stamp;
  pushInputEvent(std::move(ev));
}

void VisualPipeline::submitWorldCloud(const std::vector<Eigen::Vector3d>& points_world) {
  std::vector<LidarWorldPoint> converted;
  converted.reserve(points_world.size());
  for (const auto& p : points_world) {
    LidarWorldPoint lp;
    lp.xyz = p;
    converted.push_back(lp);
  }
  submitLidarWorldPoints(converted);
}

void VisualPipeline::submitLidarWorldPoints(
    const std::vector<LidarWorldPoint>& points_world) {
  if (!opt_.visual_localization_enabled && !opt_.color_feature_pose_refine) {
    return;
  }
  InputEvent ev;
  ev.kind = InputEvent::Kind::kCloud;
  ev.points_world = points_world;
  pushInputEvent(std::move(ev));
}

void VisualPipeline::submitBodyCloud(std::vector<Eigen::Vector3f> points_lidar,
                                     double stamp,
                                     const Eigen::Matrix4d* scan_T_wl) {
  // 在线时间偏差估计需要最近一帧 dense body cloud 及其 host 位姿。
  if (opt_.temporal_bias.enabled && scan_T_wl != nullptr &&
      scan_T_wl->allFinite() && !points_lidar.empty()) {
    const std::size_t step =
        points_lidar.size() > 40000 ? points_lidar.size() / 40000 : 1;
    std::vector<Eigen::Vector3f> sampled;
    sampled.reserve(points_lidar.size() / step + 1);
    for (std::size_t i = 0; i < points_lidar.size(); i += step) {
      const auto& p = points_lidar[i];
      if (std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z())) {
        sampled.push_back(p);
      }
    }
    std::lock_guard<std::mutex> lk(temporal_host_mutex_);
    temporal_host_points_ = std::move(sampled);
    temporal_host_T_wl_ = *scan_T_wl;
    temporal_host_stamp_ = stamp;
    temporal_host_valid_ = true;
  }
  if (!opt_.color_output_enabled) {
    return;
  }
  const auto start = std::chrono::steady_clock::now();
  const std::size_t num_points = points_lidar.size();
  // 着色链路已拆到独立线程：点云直接进 color_queue_，不再挤 worker 输入队列。
  ColorEvent ev;
  ev.kind = ColorEvent::Kind::kBodyCloud;
  ev.points_body = std::move(points_lidar);
  ev.stamp = stamp;
  ev.has_scan_T_wl = scan_T_wl != nullptr && scan_T_wl->allFinite();
  if (ev.has_scan_T_wl) ev.scan_T_wl = *scan_T_wl;
  pushColorEvent(std::move(ev));
  if (color_submit_timing_file_.is_open()) {
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    std::lock_guard<std::mutex> lock(color_submit_timing_mutex_);
    color_submit_timing_file_ << std::setprecision(17) << stamp << ',' << ms << ','
                              << num_points << '\n';
    color_submit_timing_file_.flush();
  }
}

void VisualPipeline::submitDegeneracy(const superlivo_common::DegeneracySignature& sig) {
  InputEvent ev;
  ev.kind = InputEvent::Kind::kDegeneracy;
  ev.degen = sig;
  pushInputEvent(std::move(ev));
}

void VisualPipeline::requestSaveColoredMap() {
  // colored_map_ 归着色线程独占，快照切段必须排在其前的点云之后执行。
  ColorEvent ev;
  ev.kind = ColorEvent::Kind::kSaveSnapshot;
  pushColorEvent(std::move(ev));
}

void VisualPipeline::flush() {
  // 先等 worker 排空（VIO 产出的图像/位姿要喂进着色镜像缓存），再等着色线程排空。
  auto promise = std::make_shared<std::promise<void>>();
  auto future = promise->get_future();
  InputEvent ev;
  ev.kind = InputEvent::Kind::kBarrier;
  ev.barrier = promise;
  // 停机后 pushInputEvent 会拒收：此时不再等待（否则会白等 30 s）。
  if (pushInputEvent(std::move(ev))) {
    if (future.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
      log(LogLevel::kWarn, "flush 超时：工作线程可能已停止");
    }
  }
  if (!opt_.color_output_enabled) {
    return;  // 未创建 color 线程，不能投递并等待一个永远不会执行的 barrier。
  }
  auto cpromise = std::make_shared<std::promise<void>>();
  auto cfuture = cpromise->get_future();
  ColorEvent cev;
  cev.kind = ColorEvent::Kind::kBarrier;
  cev.barrier = cpromise;
  if (pushColorEvent(std::move(cev))) {
    if (cfuture.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
      log(LogLevel::kWarn, "flush 超时：着色线程可能已停止");
    }
  }
}

std::string VisualPipeline::statsString() const {
  char buf[1024];
  std::snprintf(buf, sizeof(buf),
                "调用=%zu 实际着色帧=%zu 丢弃(无图像)=%zu 丢弃(等位姿超时)=%zu "
                "丢弃(累积无位姿)=%zu 跳过(重复帧)=%zu 延后等待次数=%zu 未完成=%zu "
                "地图点数=%zu 输入丢弃=%zu 跳过(视觉抽帧)=%zu 丢弃(排队超时)=%zu "
                "视觉帧=%zu 接受=%zu 有效约束=%zu 彩色位姿帧=%zu 接受=%zu 拒绝=%zu "
                "故障注入=%zu 着色异常=%zu 保存失败=%zu 队列丢弃=%zu 等待超时=%zu "
                "过期图像=%zu 过期点云=%zu",
                stat_colorizer_calls_.load(std::memory_order_relaxed),
                stat_colored_frames_.load(std::memory_order_relaxed),
                stat_drop_no_image_.load(std::memory_order_relaxed),
                stat_drop_pose_.load(std::memory_order_relaxed),
                stat_drop_accum_.load(std::memory_order_relaxed),
                stat_skip_duplicate_.load(std::memory_order_relaxed),
                stat_deferred_.load(std::memory_order_relaxed),
                pending_color_.size(), colored_map_.size(),
                stat_input_dropped_.load(std::memory_order_relaxed),
                stat_visual_skipped_.load(std::memory_order_relaxed),
                stat_drop_stale_.load(std::memory_order_relaxed),
                stat_visual_frames_.load(std::memory_order_relaxed),
                stat_visual_accepted_.load(std::memory_order_relaxed),
                stat_visual_constraints_.load(std::memory_order_relaxed),
                stat_color_pose_frames_.load(std::memory_order_relaxed),
                stat_color_pose_accepted_.load(std::memory_order_relaxed),
                stat_color_pose_rejected_.load(std::memory_order_relaxed),
                stat_color_fault_injected_.load(std::memory_order_relaxed),
                stat_color_process_exception_.load(std::memory_order_relaxed),
                stat_color_save_fail_.load(std::memory_order_relaxed),
                stat_color_queue_drop_.load(std::memory_order_relaxed),
                stat_color_wait_timeout_.load(std::memory_order_relaxed),
                stat_stale_image_.load(std::memory_order_relaxed),
                stat_stale_cloud_.load(std::memory_order_relaxed));
  return std::string(buf);
}

// ============================================================================
// 线程化设施（worker 消费 InputEvent 队列；color 线程消费点云队列做着色；
// save 线程只做彩色地图增量写盘）
// ============================================================================

void VisualPipeline::startWorkerThreads() {
  // 未配置 cpu_set 时保留 RK3588 的 1-3 核旧行为；配置后所有线程只用该集合。
  std::vector<int> cores = parseCpuSet(opt_.cpu_set);
  const bool has_cpu_set = !opt_.cpu_set.empty();
  if (has_cpu_set && cores.empty()) {
    throw std::invalid_argument("runtime.cpu_set 非法（示例：8-13）");
  }
  const int worker_threads = has_cpu_set
                                 ? std::max(1, static_cast<int>(cores.size()) - 1)
                                 : 3;
  save_thread_ = std::thread([this, cores, has_cpu_set]() {
    if (has_cpu_set) {
      setCurrentThreadAffinity(cores);
    } else {
      setCurrentThreadAffinity({2, 3});
    }
    saveLoop();
  });
  if (opt_.color_output_enabled) {
    color_thread_ = std::thread([this, cores, has_cpu_set]() {
      if (has_cpu_set) {
        setCurrentThreadAffinity(cores);
      } else {
        setCurrentThreadAffinity({1, 2, 3});
      }
      colorLoop();
    });
  }
  worker_ = std::thread([this, cores, has_cpu_set, worker_threads]() {
    if (has_cpu_set) {
      setCurrentThreadAffinity(cores);
    } else {
      setCurrentThreadAffinity({1, 2, 3});
    }
    setCurrentThreadOmpThreads(worker_threads);
    cv::setNumThreads(worker_threads);
    workerLoop();
  });
  // PNG 编码独立成线程：全分辨率 imwrite 在 RK3588 上单张 0.3~0.5 s，
  // 留在 worker 里会把图像消费压到 ~2 fps，连带点云配对超时。
  if (opt_.img_save_en && !img_save_dir_resolved_.empty()) {
    img_save_thread_ = std::thread([this, cores, has_cpu_set]() {
      if (has_cpu_set) {
        setCurrentThreadAffinity(cores);
      } else {
        setCurrentThreadAffinity({2, 3});
      }
      imgSaveLoop();
    });
  }
}

void VisualPipeline::stopWorkerThreads(bool keep_save_thread) {
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (input_stop_) {
      return;
    }
    input_stop_ = true;
  }
  input_cv_.notify_one();
  if (worker_.joinable()) {
    worker_.join();  // 先排空输入队列，剩余事件照常处理完（不丢尾段）
  }
  // worker 排空后才停着色线程：worker 收尾期间喂入的图像/位姿要能让着色线程用上。
  if (color_thread_.joinable()) {
    stopColorThread();
  }
  if (!keep_save_thread) {
    stopSaveThread();
  }
}

void VisualPipeline::stopColorThread() {
  {
    std::lock_guard<std::mutex> lock(color_mutex_);
    if (color_stop_) {
      return;
    }
    color_stop_ = true;
  }
  color_cv_.notify_one();
  if (color_thread_.joinable()) {
    color_thread_.join();  // 排空 color_queue_，尾段点云照常着色（不丢尾段）
  }
}

void VisualPipeline::stopSaveThread() {
  {
    std::lock_guard<std::mutex> lock(save_mutex_);
    save_stop_ = true;
  }
  save_cv_.notify_one();
  if (save_thread_.joinable()) {
    save_thread_.join();  // 落盘线程写完手上剩余的段再退出
  }
}

void VisualPipeline::stopImgSaveThread() {
  {
    std::lock_guard<std::mutex> lock(img_save_mutex_);
    if (img_save_stop_) {
      return;
    }
    img_save_stop_ = true;
  }
  img_save_cv_.notify_one();
  if (img_save_thread_.joinable()) {
    img_save_thread_.join();  // 队列里剩余 PNG 编码完再退出
  }
}

void VisualPipeline::imgSaveLoop() {
  for (;;) {
    std::pair<cv::Mat, std::string> job;
    {
      std::unique_lock<std::mutex> lock(img_save_mutex_);
      img_save_cv_.wait(lock, [this]() { return img_save_stop_ || !img_save_queue_.empty(); });
      if (img_save_queue_.empty()) {
        if (img_save_stop_) {
          return;
        }
        continue;
      }
      job = std::move(img_save_queue_.front());
      img_save_queue_.pop_front();
    }
    if (job.first.empty()) {
      continue;
    }
    if (!cv::imwrite(job.second, job.first)) {
      logThrottled("img_save", 5000, LogLevel::kWarn, "保存图像失败: " + job.second);
    }
  }
}

bool VisualPipeline::pushInputEvent(InputEvent event) {
  event.enqueued = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (input_stop_) {
      return false;  // 停机后不再接收，避免向已退出的 worker 投递
    }
    // 上限兜底：真积压说明 CPU 被抢或算法退化，此时丢最旧事件以守住内存上界
    // （一帧原图 4 MB，不设限会直接吃掉几十 GB）。
    constexpr std::size_t kMaxInputEvents = 2048;
    while (input_queue_.size() >= kMaxInputEvents) {
      input_queue_.pop_front();
      stat_input_dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    input_queue_.push_back(std::move(event));
  }
  input_cv_.notify_one();
  return true;
}

bool VisualPipeline::pushColorEvent(ColorEvent event) {
  event.enqueued = std::chrono::steady_clock::now();
  if (event.kind == ColorEvent::Kind::kBodyCloud) {
    const std::uint64_t attempt =
        stat_color_event_attempts_.fetch_add(1, std::memory_order_relaxed);
    if (opt_.color_fault_mode == 4 && (attempt % 2) == 0) {
      // Deterministic 50% incoming body-cloud loss. This exercises bounded
      // color ingestion without touching the LIO/input queue or localization.
      stat_input_dropped_.fetch_add(1, std::memory_order_relaxed);
      stat_color_queue_drop_.fetch_add(1, std::memory_order_relaxed);
      stat_color_fault_injected_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
  }
  {
    std::lock_guard<std::mutex> lock(color_mutex_);
    if (color_stop_) {
      return false;  // 停机后不再接收，避免向已退出的着色线程投递
    }
    // 上限兜底：一帧 dense 云 2 万点 ×12B ≈ 240 KB，队列不设限会吃光内存。
    const std::size_t kMaxColorEvents = opt_.color_fault_mode == 5 ? 2 : 512;
    while (color_queue_.size() >= kMaxColorEvents) {
      color_queue_.pop_front();
      stat_input_dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    color_queue_.push_back(std::move(event));
  }
  color_cv_.notify_one();
  return true;
}

// ---- 工作线程 → 着色线程镜像缓存推送（短临界区，绝不包住重计算） ----

void VisualPipeline::pushColorImage(const cv::Mat& rectified, double stamp) {
  {
    std::lock_guard<std::mutex> lock(color_cache_mutex_);
    colorizer::TimedImage timed;
    timed.image = rectified;  // 引用计数浅拷贝
    timed.exposure_mid_stamp = stamp;
    timed.arrival_stamp = stamp;
    timed.valid = true;
    color_image_cache_.push_back(std::move(timed));
    if (color_image_cache_.size() > opt_.max_image_cache) {
      color_image_cache_.erase(
          color_image_cache_.begin(),
          color_image_cache_.begin() +
              (color_image_cache_.size() - opt_.max_image_cache));
    }
  }
  color_wake_.store(true);
  color_cv_.notify_one();
}

void VisualPipeline::pushColorPose(const colorizer::PoseSample& sample) {
  {
    std::lock_guard<std::mutex> lock(color_cache_mutex_);
    color_pose_cache_.push_back(sample);
    if (color_pose_cache_.size() > opt_.max_pose_samples) {
      color_pose_cache_.erase(
          color_pose_cache_.begin(),
          color_pose_cache_.begin() +
              (color_pose_cache_.size() - opt_.max_pose_samples));
    }
  }
  color_wake_.store(true);
  color_cv_.notify_one();
}

void VisualPipeline::pushColorCamPose(const colorizer::PoseSample& sample) {
  {
    std::lock_guard<std::mutex> lock(color_cache_mutex_);
    color_cam_pose_cache_.push_back(sample);
    if (color_cam_pose_cache_.size() > opt_.max_pose_samples) {
      color_cam_pose_cache_.erase(
          color_cam_pose_cache_.begin(),
          color_cam_pose_cache_.begin() +
              (color_cam_pose_cache_.size() - opt_.max_pose_samples));
    }
  }
  color_wake_.store(true);
  color_cv_.notify_one();
}

void VisualPipeline::pushColorOwnPose(const colorizer::PoseSample& sample) {
  {
    std::lock_guard<std::mutex> lock(color_cache_mutex_);
    color_own_pose_cache_.push_back(sample);
    if (color_own_pose_cache_.size() > opt_.max_pose_samples) {
      color_own_pose_cache_.erase(
          color_own_pose_cache_.begin(),
          color_own_pose_cache_.begin() +
              (color_own_pose_cache_.size() - opt_.max_pose_samples));
    }
  }
  color_wake_.store(true);
  color_cv_.notify_one();
}

void VisualPipeline::updateColorOwnPoseBack(const Eigen::Matrix4d& T_wl, double stamp) {
  std::lock_guard<std::mutex> lock(color_cache_mutex_);
  for (auto& sample : color_own_pose_cache_) {
    if (std::abs(sample.stamp - stamp) <= 1e-6) {
      sample.T_wl = T_wl;
      return;
    }
  }
  color_own_pose_cache_.push_back(colorizer::PoseSample{stamp, T_wl});
  std::sort(color_own_pose_cache_.begin(), color_own_pose_cache_.end(),
            [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
  if (color_own_pose_cache_.size() > opt_.max_pose_samples) {
    color_own_pose_cache_.erase(
        color_own_pose_cache_.begin(),
        color_own_pose_cache_.begin() +
            (color_own_pose_cache_.size() - opt_.max_pose_samples));
  }
}

VisualPipeline::ColorSnapshot VisualPipeline::takeColorSnapshot() const {
  ColorSnapshot snap;
  std::lock_guard<std::mutex> lock(color_cache_mutex_);
  snap.images = color_image_cache_;
  snap.poses = color_pose_cache_;
  snap.cam_poses = color_cam_pose_cache_;
  snap.own_poses = color_own_pose_cache_;
  return snap;
}

void VisualPipeline::workerLoop() {
  for (;;) {
    InputEvent ev;
    {
      std::unique_lock<std::mutex> lock(input_mutex_);
      input_cv_.wait(lock, [this] { return input_stop_ || !input_queue_.empty(); });
      if (input_queue_.empty()) {
        if (input_stop_) {
          break;
        }
        continue;
      }
      ev = std::move(input_queue_.front());
      input_queue_.pop_front();
    }

    // 延时保护：worker 一旦跟不上，队列会越积越长，最终所有配对都因时间差过大
    // 而失败（实测端到端 30 s 级）。超时的图像已经没有实时价值，丢掉可以立刻把
    // 队列拉回实时，而不是让延迟无限增长。（点云事件已拆到着色队列，各自保护。）
    if (max_queue_latency_ > 0.0 && ev.kind == InputEvent::Kind::kImage) {
      const double age =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - ev.enqueued).count();
      if (age > max_queue_latency_) {
        stat_stale_image_.fetch_add(1, std::memory_order_relaxed);
        const std::size_t n = stat_drop_stale_.fetch_add(1, std::memory_order_relaxed) + 1;
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "延时保护: 丢弃排队 %.2fs 的图像事件（阈值 %.2fs，累计 %zu 次）", age,
                      max_queue_latency_, n);
        logThrottled("stale_event", 2000, LogLevel::kWarn, buf);
        continue;
      }
    }

    // VIO 算法状态只在这条线程上访问，因此 handleXxx 内部无需任何锁；
    // 与着色线程的交接只经由 pushColorXxx（短临界区）。
    switch (ev.kind) {
      case InputEvent::Kind::kImage:
        img_enqueue_wall_.store(ev.enqueued);  // 延时计时锚点：图像入队墙钟时刻
        last_visual_queue_wait_ms_ =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - ev.enqueued).count();
        handleImage(ev.image, ev.stamp);
        break;
      case InputEvent::Kind::kColorOnly:
        handleImage(ev.image, ev.stamp, 0, 0.0, nullptr, true);
        break;
      case InputEvent::Kind::kOdom:
        handleOdom(ev.T, ev.stamp);
        break;
      case InputEvent::Kind::kImuPropagation:
        handleImuPropagation(ev.T, ev.stamp);
        break;
      case InputEvent::Kind::kCamOdom:
        handleCamOdom(ev.T, ev.stamp);
        break;
      case InputEvent::Kind::kCloud:
        handleWorldCloud(ev.points_world);
        break;
      case InputEvent::Kind::kDegeneracy:
        handleDegeneracy(ev.degen);
        break;
      case InputEvent::Kind::kSyncImage:
        handleImage(ev.image, ev.stamp, ev.sync_token, ev.sync_scan_stamp,
                    &ev.sync_T_wl_lio);
        break;
      case InputEvent::Kind::kBarrier:
        if (!opt_.visual_localization_enabled && opt_.color_feature_pose_refine) {
          // 必须在 worker 内补算：锚点、前端轨迹和 pending 队列均为 worker 私有。
          drainPendingColorPoses();
        }
        if (ev.barrier) {
          ev.barrier->set_value();
        }
        break;
      case InputEvent::Kind::kQuit:
        return;
    }
    maybePrintLatencyWindow();
  }
}

void VisualPipeline::colorLoop() {
  for (;;) {
    ColorEvent ev;
    bool have_event = false;
    {
      std::unique_lock<std::mutex> lock(color_mutex_);
      // 50 ms 兜底唤醒：待配对/待位姿的帧即使没有新事件也能按时重试与超时清理。
      color_cv_.wait_for(lock, std::chrono::milliseconds(50), [this] {
        return color_stop_ || !color_queue_.empty() || color_wake_.load();
      });
      color_wake_.store(false);
      if (!color_queue_.empty()) {
        ev = std::move(color_queue_.front());
        color_queue_.pop_front();
        have_event = true;
      } else if (color_stop_) {
        break;  // 停机时先排空队列再退出（不丢尾段）
      }
    }

    // 延时保护（与 worker 同口径）：排队超时的点云没有实时价值，丢弃并计数。
    if (have_event && ev.kind == ColorEvent::Kind::kBodyCloud && max_queue_latency_ > 0.0) {
      const double age =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - ev.enqueued).count();
      if (age > max_queue_latency_) {
        stat_stale_cloud_.fetch_add(1, std::memory_order_relaxed);
        const std::size_t n = stat_drop_stale_.fetch_add(1, std::memory_order_relaxed) + 1;
        char buf[224];
        std::snprintf(buf, sizeof(buf),
                      "延时保护: 排队 %.2fs 的点云事件（阈值 %.2fs，累计 %zu 次，%s）",
                      age, max_queue_latency_, n,
                      opt_.preserve_stale_cloud ? "转未染色归档" : "丢弃");
        logThrottled("stale_event", 2000, LogLevel::kWarn, buf);
        if (opt_.preserve_stale_cloud) {
          ev.stale_archive_only = true;
        } else {
          have_event = false;
        }
      }
    }

    const bool has_pending = !pending_clouds_.empty() || !pending_color_.empty();
    if (!have_event && !has_pending) {
      continue;  // 空转（兜底唤醒）：无需取快照
    }

    // 彩色状态只在这条线程上访问：先对镜像缓存取快照，随后整轮无锁使用。
    const ColorSnapshot snap = takeColorSnapshot();
    // 记录最新去畸变帧（cache 按时间序 push_back，back 即最新），分片移交时带上。
    if (save_frame_ && !snap.images.empty() && snap.images.back().valid) {
      latest_color_frame_ = snap.images.back().image;
    }
    if (have_event) {
      switch (ev.kind) {
        case ColorEvent::Kind::kBodyCloud:
          handleBodyCloudColor(ev.points_body, ev.stamp, snap, ev.has_scan_T_wl,
                               ev.scan_T_wl, ev.stale_archive_only);
          break;
        case ColorEvent::Kind::kSaveSnapshot:
          requestColoredMapSave();
          requestUncoloredMapSave();
          break;
        case ColorEvent::Kind::kBarrier:
          if (ev.barrier) {
            ev.barrier->set_value();
          }
          break;
        case ColorEvent::Kind::kQuit:
          return;
      }
    }
    if (opt_.color_fault_mode == 5 && have_event &&
        ev.kind == ColorEvent::Kind::kBodyCloud) {
      stat_color_fault_injected_.fetch_add(1, std::memory_order_relaxed);
      std::this_thread::sleep_for(std::chrono::duration<double>(
          std::clamp(opt_.color_fault_color_block_sec, 0.0, 2.0)));
    }
    drainPendingClouds(snap);
    drainPendingColorization(snap);

    // 未染色点独立按时间切分片：长时间无着色（纯黑/相机断流）时，
    // 彩色侧不触发 due，未染色段也要按 shard_interval_sec 定期落盘。
    if (shard_mode_ && save_uncolored_ && uncolored_map_.size() > uncolored_handed_points_ &&
        shard_interval_sec_ > 0.0) {
      const auto now2 = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(now2 - last_uncolored_shard_time_).count() >=
          shard_interval_sec_) {
        last_uncolored_shard_time_ = now2;
        requestUncoloredMapSave();
      }
    }
    if (shard_mode_ && save_highlight_ && highlight_map_.size() > highlight_handed_points_ &&
        shard_interval_sec_ > 0.0) {
      const auto now2 = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(now2 - last_highlight_shard_time_).count() >=
          shard_interval_sec_) {
        last_highlight_shard_time_ = now2;
        requestHighlightMapSave();
      }
    }
  }
}

void VisualPipeline::maybePrintLatencyWindow() {
  if (!opt_.timing_en) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (last_timing_report_.time_since_epoch().count() == 0) {
    last_timing_report_ = now;  // 首个事件确立窗口起点
    return;
  }
  if (now - last_timing_report_ < std::chrono::seconds(60) || latency_timer_.empty()) {
    return;
  }
  latency_timer_.PrintAndClear();
  last_timing_report_ = now;
}

void VisualPipeline::saveLoop() {
  for (;;) {
    std::deque<ColorSegment> segments;
    {
      std::unique_lock<std::mutex> lock(save_mutex_);
      save_cv_.wait(lock, [this] { return save_stop_ || save_pending_; });
      if (!save_pending_) {
        if (save_stop_) {
          break;
        }
        continue;
      }
      save_pending_ = false;
      segments.swap(save_segments_);  // 整队取走，工作线程随后照常往空队列追加
    }
    writeColoredSnapshot(std::move(segments));
  }
}

void VisualPipeline::requestColoredMapSave() {
  const std::size_t n = colored_map_.size();
  if (n <= save_handed_points_) {
    return;  // 无新增
  }
  // 只切"上次移交以来新增的那一段"：彩色地图是 append-only（accumulateColoredMap
  // 只有 push_back，达到上限后直接 return），所以按下标切段等价于整图快照，
  // 但工作线程的代价从 O(全图) 降到 O(一个保存周期新增)。
  ColorSegment seg;
  seg.points.assign(colored_map_.points.begin() +
                        static_cast<std::ptrdiff_t>(save_handed_points_),
                    colored_map_.points.end());
  seg.points.width = static_cast<std::uint32_t>(seg.points.size());
  seg.points.height = 1;
  seg.points.is_dense = false;
  if (save_frame_) {
    seg.frame = latest_color_frame_;  // 引用计数浅拷贝，落盘线程写 jpg
  }
  if (median_map_.enabled()) {
    if (shard_mode_) {
      // 分片模式：移交时刻直接用实时 median_map_ 回填本段颜色。原实现每移交一次
      // 就整图拷贝一份 VoxelColorMedian 快照（实测 150 s 运行 median 达百万体素、
      // 单次拷贝 ~1.3 s，把着色线程吞吐压到 ~6 Hz），而分片落盘只需要本段点的
      // 中位色——同一时点对同一批点做 colorAt，两种做法逐点等价。
      const auto c8 = [](double v) {
        return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0));
      };
      for (auto& p : seg.points) {
        Eigen::Vector3d rgb;
        if (!opt_.adaptive_color_fusion &&
            median_map_.resolveColor(
                Eigen::Vector3f(p.x, p.y, p.z),
                Eigen::Vector3f(p.r, p.g, p.b),
                opt_.median_outlier_distance, opt_.median_min_count, rgb)) {
          p.r = c8(rgb.x());
          p.g = c8(rgb.y());
          p.b = c8(rgb.z());
        }
      }
      seg.color_resolved = true;
    } else {
      // 合并模式保持原行为：落盘线程按移交快照回填整个常驻缓冲（含更早段的新中位色）。
      seg.median = std::make_shared<colorizer::VoxelColorMedian16>(median_map_);
    }
  }
  save_handed_points_ = n;
  {
    std::lock_guard<std::mutex> lock(save_mutex_);
    save_segments_.push_back(std::move(seg));
    save_pending_ = true;
  }
  save_cv_.notify_one();
}

void VisualPipeline::writeColoredSnapshot(std::deque<ColorSegment> segments) {
  if (opt_.color_fault_mode == 3) {
    stat_color_fault_injected_.fetch_add(1, std::memory_order_relaxed);
    const double sec = std::clamp(opt_.color_fault_save_block_sec, 0.0, 30.0);
    std::this_thread::sleep_for(std::chrono::duration<double>(sec));
  }
  std::error_code ec;
  std::filesystem::create_directories(opt_.pcd_save_dir, ec);
  if (ec) {
    logThrottled("pcd_dir", 5000, LogLevel::kWarn,
                 "无法创建 PCD 输出目录 " + opt_.pcd_save_dir + ": " + ec.message());
    return;
  }
  const std::string path =
      (std::filesystem::path(opt_.pcd_save_dir) / "super_livo_visual_a_colored.pcd")
          .string();

  // ---- 分片模式（参照 Super-LIO scans_*.pcd）：一段写一个文件，纯增量 ----
  // 每片只含本时间窗新增点，落盘线程异步写；分片按时间有序，可直接做时序滤波。
  if (shard_mode_) {
    const auto c8 = [](double v) {
      return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0));
    };
    for (auto& seg : segments) {
      if (seg.points.empty()) {
        continue;
      }
      if (seg.is_uncolored || seg.is_highlight) {
        // 未染色/高光分片：占位色几何点，不做中位数回填，各自独立编号。
        const bool hl = seg.is_highlight;
        pcl::PointCloud<pcl::PointXYZRGB> cloud = std::move(seg.points);
        cloud.width = static_cast<std::uint32_t>(cloud.size());
        cloud.height = 1;
        cloud.is_dense = false;
        char name[64];
        std::snprintf(name, sizeof(name), hl ? "highlight_%05zu.pcd" : "uncolored_%05zu.pcd",
                      hl ? highlight_shard_index_++ : uncolored_shard_index_++);
        const std::string shard_path =
            (std::filesystem::path(opt_.pcd_save_dir) / name).string();
        if (pcl::io::savePCDFileBinary(shard_path, cloud) == 0) {
          log(LogLevel::kInfo, std::string(hl ? "高光分片已保存: " : "未染色分片已保存: ") +
                                   shard_path + "（" + std::to_string(cloud.size()) + " 点）");
        } else {
          logThrottled("pcd_save", 5000, LogLevel::kWarn,
                       "保存 PCD 分片失败: " + shard_path);
        }
        continue;
      }
      if (seg.median) {
        save_median_ = seg.median;
      }
      pcl::PointCloud<pcl::PointXYZRGB> cloud = std::move(seg.points);
      // color_resolved 的分片已在移交时刻回填过中位色，不再二次覆盖。
      if (!seg.color_resolved && !opt_.adaptive_color_fusion && save_median_ &&
          save_median_->enabled()) {
        for (auto& p : cloud.points) {
          Eigen::Vector3d rgb;
          if (save_median_->resolveColor(
                  Eigen::Vector3f(p.x, p.y, p.z),
                  Eigen::Vector3f(p.r, p.g, p.b),
                  opt_.median_outlier_distance, opt_.median_min_count, rgb)) {
            p.r = c8(rgb.x());
            p.g = c8(rgb.y());
            p.b = c8(rgb.z());
          }
        }
      }
      cloud.width = static_cast<std::uint32_t>(cloud.size());
      cloud.height = 1;
      cloud.is_dense = false;
      const std::size_t filtered = applyVoxelOutlierFilter(cloud);
      char name[64];
      std::snprintf(name, sizeof(name), "colored_%05zu.pcd", shard_index_);
      const std::string shard_path =
          (std::filesystem::path(opt_.pcd_save_dir) / name).string();
      if (pcl::io::savePCDFileBinary(shard_path, cloud) == 0) {
        log(LogLevel::kInfo, "彩色分片已保存: " + shard_path + "（" +
                                 std::to_string(cloud.size()) + " 点" +
                                 (filtered > 0 ? ("，体素离群滤除 " + std::to_string(filtered) +
                                                  " 点")
                                               : "") +
                                 "）");
      } else {
        logThrottled("pcd_save", 5000, LogLevel::kWarn,
                     "保存 PCD 分片失败: " + shard_path);
      }
      // 同编号相机帧：核对色温/曝光/视场覆盖用
      if (save_frame_ && !seg.frame.empty()) {
        char jname[64];
        std::snprintf(jname, sizeof(jname), "frame_%05zu.jpg", shard_index_);
        const std::string jpg_path =
            (std::filesystem::path(opt_.pcd_save_dir) / jname).string();
        static const std::vector<int> jpg_params{cv::IMWRITE_JPEG_QUALITY, 90};
        cv::imwrite(jpg_path, seg.frame, jpg_params);
      }
      ++shard_index_;
    }
    return;
  }

  // 合并增量段到常驻缓冲。正常一个保存周期只有一段；落盘慢于移交时会有多段。
  for (auto& seg : segments) {
    if (seg.is_uncolored || seg.is_highlight) {
      continue;  // 未染色/高光整图在 shutdownAndSave 末尾同步写，不进彩色缓冲
    }
    save_buffer_.points.insert(save_buffer_.points.end(), seg.points.points.begin(),
                               seg.points.points.end());
    if (seg.median) {
      save_median_ = seg.median;
    }
  }
  if (save_buffer_.empty()) {
    return;
  }

  // 时间中位数：只回填颜色，几何/点数完全不动（避免体素化把点云变稀）。
  // 自适应模式已在每帧累积时写入因果融合色，退出时不能再用全量中位数覆盖。
  if (!opt_.adaptive_color_fusion && save_median_ && save_median_->enabled()) {
    const auto c8 = [](double v) {
      return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0));
    };
    for (auto& p : save_buffer_.points) {
      Eigen::Vector3d rgb;
      if (save_median_->resolveColor(
              Eigen::Vector3f(p.x, p.y, p.z),
              Eigen::Vector3f(p.r, p.g, p.b),
              opt_.median_outlier_distance, opt_.median_min_count, rgb)) {
        p.r = c8(rgb.x());
        p.g = c8(rgb.y());
        p.b = c8(rgb.z());
      }
    }
  }
  save_buffer_.width = static_cast<std::uint32_t>(save_buffer_.size());
  save_buffer_.height = 1;
  save_buffer_.is_dense = false;
  if (pcl::io::savePCDFileBinary(path, save_buffer_) == 0) {
    async_saved_map_points_ = save_buffer_.size();
    log(LogLevel::kInfo, "彩色地图已保存: " + path + "（" +
                             std::to_string(save_buffer_.size()) + " 点，世界系" +
                             ((opt_.adaptive_color_fusion && median_map_.enabled())
                                  ? "，因果自适应融合色"
                                  : ((save_median_ && save_median_->enabled())
                                         ? "，时间中位数回填色"
                                         : "")) +
                             "）");
  } else {
    stat_color_save_fail_.fetch_add(1, std::memory_order_relaxed);
    logThrottled("pcd_save", 5000, LogLevel::kWarn, "保存 PCD 失败: " + path);
  }
}

void VisualPipeline::shutdownAndSave() {
  // 用 call_once 保证只执行一次：shutdown 钩子跑在信号线程，主线程在
  // executor.spin() 返回后也会调一次，两者可能并发；后到者阻塞到那次执行
  // 结束，从而保证进程退出前文件已经落盘。
  std::call_once(shutdown_once_, [this]() {
    // 先停 worker（保留落盘线程）：worker 排空输入队列后退出，随后着色线程排空
    // color_queue_ 退出（stopWorkerThreads 内部保证先 worker 后 color 的顺序）。
    stopWorkerThreads(/*keep_save_thread=*/true);
    // worker 已停，不会再有新图入队；等剩余 PNG 编码完再继续收尾。
    stopImgSaveThread();
    if (opt_.color_output_enabled) {
      // 收尾：bag 结束时可能还有等图像/等位姿的帧，尽量补完再落盘。
      const ColorSnapshot snap = takeColorSnapshot();
      // 先正常配对/染色一次；仍失败的尾帧立即转未染色，不再等待超时。
      drainPendingClouds(snap);
      drainPendingColorization(snap);
      drainPendingClouds(snap, /*final_archive=*/true);
      drainPendingColorization(snap, /*final_archive=*/true);
      // 非分片模式直接由下方同步 save* 写最终整图；这里若再投递一次异步
      // 全量保存，会与同步保存重复写同一地图。分片模式仍需 flush 增量段。
      if (shard_mode_) {
        requestColoredMapSave();
        requestUncoloredMapSave();
        requestHighlightMapSave();
      }
    }
    stopSaveThread();
    if (opt_.color_output_enabled) {
      saveColoredMap();
      saveUncoloredMap();
      saveHighlightMap();
      saveNNColoredMap();
    }
    closeColorAccounting();
    if (pose_file_.is_open()) {
      pose_file_.flush();
      pose_file_.close();
    }
    if (visual_pose_file_.is_open()) {
      visual_pose_file_.flush();
      visual_pose_file_.close();
    }
    if (source_sweep_index_file_.is_open()) {
      source_sweep_index_file_.flush();
      source_sweep_index_file_.close();
    }
    // 延时总报告（worker 已 join，无并发 Record；60 s 窗口报告之外的尾量在这）
    if (opt_.timing_en) {
      latency_timer_.PrintAll();
    }
  });
}

// ============================================================================
// 输入处理（仅工作线程）
// ============================================================================

void VisualPipeline::handleImage(const cv::Mat& bgr, double stamp,
                                 std::uint64_t sync_token,
                                 double sync_scan_stamp,
                                 const Eigen::Matrix4d* sync_T_wl_lio,
                                 bool color_only) {
  const bool raw_distorted_color =
      opt_.color_output_enabled && opt_.color_raw_distorted_sampling &&
      opt_.color_undistort_enabled && !opt_.visual_localization_enabled;
  const bool need_rectify =
      opt_.visual_localization_enabled || opt_.color_feature_pose_refine ||
      (opt_.color_output_enabled && opt_.color_undistort_enabled &&
       !raw_distorted_color);
  const cv::Mat rectified = need_rectify ? rectifyBgr(bgr) : cv::Mat();
  if (need_rectify && rectified.empty()) {
    return;
  }
  // 仅彩色、关闭彩色去畸变或启用逐点原始图采样时，直接使用原始像素；
  // 后者由 ColorizerPipeline 在采样前做正向畸变映射。
  const cv::Mat& color_image =
      (opt_.color_output_enabled && !opt_.visual_localization_enabled &&
       (!opt_.color_undistort_enabled || raw_distorted_color))
          ? bgr
          : rectified;
  // 文件名用 LIO 时间域（header + img_time_offset），与轨迹 T_wl 的时间戳同域，
  // 便于后续按时间与 scene_move.txt / GT 关联。
  // 保存原图而非去畸变图：remap 双线性重采样会让整幅图明显发糊（FAST-LIVO2
  // 的 image_save 也存原图），检查用图必须与输入像素一致。
  if (sync_token == 0) saveImage(bgr, stamp + img_time_offset_.load());

  // 图像 header 时刻：与 dense 点云 header 处于同一时钟基准（实测差 < 7 ms），
  // 因此**只**用它做"图像-点云配对"。图像真实采集时刻（header + img_time_offset_）
  // 由着色链路单独计算，仅用于取相机位姿，绝不能把两者混成一个时间戳。
  // 去畸变图像（引用计数浅拷贝）镜像进着色线程缓存，由其与点云配对着色。
  if (opt_.color_output_enabled && sync_token == 0) {
    // Sync-mode images were already queued as kColorOnly at arrival; the
    // selected kSyncImage must not add the same frame to the cache twice.
    pushColorImage(color_image, stamp);
  }
  if (color_only) return;
  if (sync_token != 0) {
    // The sync cache stores the original BGR frame, just like kImage. Make its
    // owning Mat local for the duration of rectification and visual processing.
    sync_worker_token_ = sync_token;
    sync_worker_active_ = true;
    sync_worker_scan_stamp_ = sync_scan_stamp;
    if (sync_T_wl_lio != nullptr) sync_worker_T_wl_lio_ = *sync_T_wl_lio;
    cv::Mat gray;
    cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);
    processVisualFrame(gray, rectified, stamp);
    sync_worker_active_ = false;
    sync_worker_token_ = 0;
    return;
  }
  if (!opt_.visual_localization_enabled) {
    if (opt_.color_feature_pose_refine) {
      drainPendingColorPoses();
      cv::Mat gray;
      cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);
      const bool surf = opt_.color_feature_backend == "surf";
      TrackResult track = surf ? TrackResult{} : frontend_->process(gray, stamp, rectified);
      // 只要旧帧仍在等待，就把新帧排在其后，避免 LIO 空洞时新观测越过旧帧
      // 更新同一特征的固定锚点与参考 patch。
      const bool handled = pending_color_poses_.empty() &&
                           (surf ? processSurfColorPoseFrame(gray, stamp)
                                 : processColorPoseFrame(gray, rectified, stamp, &track));
      if (!handled) {
        if (pending_color_poses_.size() >= 12) {
          pending_color_poses_.pop_front();  // 仅丢弃实验修正，不影响彩色帧
        }
        pending_color_poses_.push_back(
            PendingColorPose{std::move(track), gray, rectified, stamp,
                             std::chrono::steady_clock::now()});
      }
    }
    return;
  }

  // 视觉抽帧：图像全部镜像给着色线程（彩色点云每帧都要用），但前端/深度/更新
  // 只按 visual_decimate 抽帧执行。实测开灯后单帧视觉计算 ~120 ms，10 Hz 输入
  // 根本吃不下；降到 5 Hz 既能保住定位修正，又不会把队列拖成秒级积压。
  const std::size_t seen = img_seen_.fetch_add(1, std::memory_order_relaxed) + 1;
  if (visual_decimate_ > 1 &&
      (seen % static_cast<std::size_t>(visual_decimate_)) != 0) {
    stat_visual_skipped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  cv::Mat gray;
  cv::cvtColor(rectified, gray, cv::COLOR_BGR2GRAY);

  drainPendingVisualImages();
  if (opt_.use_exposure_pose && opt_.wait_future_pose_s > 0.0) {
    const double exposure_stamp = stamp + effectiveImgTimeOffset();
    const double future_gap = exposure_stamp - last_odom_stamp_;
    const bool exposure_uncovered = opt_.require_exact_exposure_pose
                                        ? future_gap > 0.0
                                        : future_gap > std::max(0.0, opt_.max_future_pose_s);
    if (!pending_visual_images_.empty() || exposure_uncovered) {
      if (pending_visual_images_.size() >= opt_.max_pending_visual_images) {
        auto old = std::move(pending_visual_images_.front());
        pending_visual_images_.pop_front();
        processVisualFrame(old.gray, old.color, old.stamp);
      }
      pending_visual_images_.push_back(PendingVisualImage{
          std::move(gray), rectified, stamp, std::chrono::steady_clock::now()});
      return;
    }
  }

  processVisualFrame(gray, rectified, stamp);
}

void VisualPipeline::drainPendingVisualImages() {
  if (pending_visual_images_.empty()) return;
  const auto now = std::chrono::steady_clock::now();
  while (!pending_visual_images_.empty()) {
    auto& front = pending_visual_images_.front();
    const double exposure_stamp = front.stamp + effectiveImgTimeOffset();
    const double future_gap = exposure_stamp - last_odom_stamp_;
    const double waited =
        std::chrono::duration<double>(now - front.queued_at).count();
    bool covered = opt_.require_exact_exposure_pose
                       ? future_gap <= 0.0
                       : future_gap <= std::max(0.0, opt_.max_future_pose_s);
    if (!covered && opt_.use_imu_propagation) {
      Eigen::Matrix4d T_imu = Eigen::Matrix4d::Identity();
      covered = future_pose_buffer_.lookup(exposure_stamp, T_imu,
                                           pose_history_max_gap_sec_) ==
                FuturePoseBuffer::Lookup::kOk;
    }
    if (!covered && waited < opt_.wait_future_pose_s) {
      break;
    }
    auto image = std::move(front);
    const auto dequeued_at = std::chrono::steady_clock::now();
    pending_visual_images_.pop_front();
    last_visual_queue_wait_ms_ =
        std::chrono::duration<double, std::milli>(dequeued_at - image.queued_at).count();
    processVisualFrame(image.gray, image.color, image.stamp);
  }
}

void VisualPipeline::drainPendingColorPoses() {
  if (pending_color_poses_.empty()) return;
  const auto now = std::chrono::steady_clock::now();
  for (auto it = pending_color_poses_.begin(); it != pending_color_poses_.end();) {
    const bool done = opt_.color_feature_backend == "surf"
                          ? processSurfColorPoseFrame(it->gray, it->stamp)
                          : processColorPoseFrame(it->gray, it->color, it->stamp, &it->track);
    if (done) {
      it = pending_color_poses_.erase(it);
      continue;
    }
    const double waited = std::chrono::duration<double>(now - it->queued_at).count();
    if (waited > 1.0) {
      it = pending_color_poses_.erase(it);  // 超时只放弃本帧实验修正
      continue;
    }
    break;  // 队首 LIO 尚未覆盖；后续帧不得越过它更新多帧锚点
  }
}

void VisualPipeline::handleOdom(const Eigen::Matrix4d& T_wl, double stamp) {
  if (opt_.navigation_safety.enable) {
    const auto lio_decision = navigation_safety_->noteLioStamp(stamp);
    if (lio_decision.entered_fallback) {
      discardPendingCorrection();
      log(LogLevel::kWarn, std::string("[NavSafety] ") + lio_decision.reason +
          " state=" + navigationSafetyStateName(lio_decision.state));
    }
  }
  T_wl_ = T_wl;
  last_odom_stamp_ = stamp;
  savePose(T_wl, stamp, false);
  if (!opt_.visual_localization_enabled) {
    savePose(T_wl, stamp, true);
    publishOdomAndPath(T_wl, stamp);
  }

  // 累积位姿采样供彩色点云运动补偿（worker 私有 + 镜像给着色线程）。
  colorizer::PoseSample sample;
  sample.stamp = stamp;
  sample.T_wl = T_wl;
  pose_cache_.push_back(sample);
  if (pose_cache_.size() > opt_.max_pose_samples) {
    pose_cache_.erase(pose_cache_.begin(),
                      pose_cache_.begin() + (pose_cache_.size() - opt_.max_pose_samples));
  }
  pushColorPose(sample);
  if (opt_.visual_localization_enabled &&
      stamp > future_pose_buffer_.posteriorStamp() + 1e-7) {
    future_pose_buffer_.setPosterior(stamp, T_wl);
    if (opt_.wait_future_pose_s > 0.0) drainPendingVisualImages();
  }
  if (!opt_.visual_localization_enabled && opt_.color_feature_pose_refine) {
    drainPendingColorPoses();
  }

  // 回灌只维护独立修正量历史；原始 LIO 样本永不被视觉修正覆盖。
  // 修正轨迹在查询时由 T_delta(stamp) * T_lio(stamp) 得到。
  if (opt_.reinject) {
    Eigen::Matrix4d T_own = T_wl;
    if (opt_.voxel_patch_pose_refine_enable) {
      // 彩色/几何位姿使用 patch 精修后的修正量历史（仍在原始 LIO 上左乘）。
      Eigen::Matrix4d T_delta = Eigen::Matrix4d::Identity();
      if (!color_refine_delta_cache_.empty() &&
          interpolatePoseCorrection(color_refine_delta_cache_, stamp, T_delta) &&
          T_delta.allFinite()) {
        T_own = T_delta * T_wl;
      } else {
        correctedPoseAtStamp(stamp, T_own, /*clamp_future=*/true);
      }
    } else {
      correctedPoseAtStamp(stamp, T_own, /*clamp_future=*/true);
    }
    colorizer::PoseSample own{stamp, T_own};
    own_pose_cache_.push_back(own);
    if (own_pose_cache_.size() > opt_.max_pose_samples) {
      own_pose_cache_.erase(own_pose_cache_.begin(),
                            own_pose_cache_.begin() +
                                (own_pose_cache_.size() - opt_.max_pose_samples));
    }
    if (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom) {
      pushColorOwnPose(own);
    }
  }
  // 注意：这里只更新位姿缓存，发布统一放在 processVisualFrame（图像帧），
  // 避免 path 里出现重复位姿、也保证发布的是视觉修正后的结果。
  // 待着色帧的重试由着色线程自行完成（pushColorPose 已唤醒它）。
}

void VisualPipeline::handleImuPropagation(const Eigen::Matrix4d& T_wl, double stamp) {
  if (!opt_.use_imu_propagation) return;
  if (future_pose_buffer_.add(stamp, T_wl) && opt_.wait_future_pose_s > 0.0) {
    drainPendingVisualImages();
  }
}

void VisualPipeline::handleCamOdom(const Eigen::Matrix4d& T_wl, double stamp) {
  colorizer::PoseSample sample;
  sample.stamp = stamp;
  sample.T_wl = T_wl;
  cam_pose_cache_.push_back(sample);
  if (cam_pose_cache_.size() > opt_.max_pose_samples) {
    cam_pose_cache_.erase(cam_pose_cache_.begin(),
                          cam_pose_cache_.begin() +
                              (cam_pose_cache_.size() - opt_.max_pose_samples));
  }
  pushColorCamPose(sample);
}

std::uint64_t VisualPipeline::normalVoxelKey(const Eigen::Vector3d& p) const {
  const double inv = 1.0 / std::max(0.05, opt_.lidar_normal_voxel_size);
  constexpr std::int64_t kOffset = 1 << 20;
  auto quant = [&](double v) -> std::uint64_t {
    const std::int64_t q =
        static_cast<std::int64_t>(std::floor(v * inv)) + kOffset;
    return static_cast<std::uint64_t>(
        std::min<std::int64_t>(std::max<std::int64_t>(q, 0), (1 << 21) - 1));
  };
  return quant(p.x()) | (quant(p.y()) << 21) | (quant(p.z()) << 42);
}

void VisualPipeline::updateLidarNormalVoxels(
    const std::vector<LidarWorldPoint>& points) {
  if (!opt_.lidar_normal_prior || points.empty()) return;
  const std::size_t max_voxels =
      std::max<std::size_t>(1, opt_.lidar_normal_max_voxels);
  if (normal_voxels_.size() > max_voxels) normal_voxels_.clear();
  const int cap = std::max(3, opt_.lidar_normal_max_points_per_voxel);
  const int min_pts = std::max(3, opt_.lidar_normal_min_points);
  std::vector<std::uint64_t> touched;
  touched.reserve(points.size());
  for (const auto& p : points) {
    if (!p.xyz.allFinite()) continue;
    const std::uint64_t key = normalVoxelKey(p.xyz);
    auto& voxel = normal_voxels_[key];
    if (voxel.count < cap) {
      voxel.sum += p.xyz;
      voxel.sum_xx += p.xyz * p.xyz.transpose();
      ++voxel.count;
      touched.push_back(key);
    }
  }
  std::sort(touched.begin(), touched.end());
  touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
  for (const auto key : touched) {
    auto it = normal_voxels_.find(key);
    if (it == normal_voxels_.end()) continue;
    auto& voxel = it->second;
    if (voxel.count < min_pts) {
      voxel.has_normal = false;
      continue;
    }
    const double inv_count = 1.0 / static_cast<double>(voxel.count);
    const Eigen::Vector3d mean = voxel.sum * inv_count;
    Eigen::Matrix3d cov =
        voxel.sum_xx * inv_count - mean * mean.transpose();
    cov = 0.5 * (cov + cov.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    if (solver.info() != Eigen::Success) {
      voxel.has_normal = false;
      continue;
    }
    const Eigen::Vector3d eig = solver.eigenvalues();
    const double l0 = eig(0);
    const double l1 = eig(1);
    if (l0 >= 0.0 && l1 > 1e-9 && l0 <= opt_.lidar_normal_planarity * l1) {
      voxel.normal = solver.eigenvectors().col(0).normalized();
      voxel.has_normal = voxel.normal.allFinite() && voxel.normal.norm() > 1e-9;
    } else {
      voxel.has_normal = false;
    }
  }
}

void VisualPipeline::handleWorldCloud(const std::vector<LidarWorldPoint>& points_world) {
  const bool use_normal_prior =
      opt_.lidar_normal_prior || opt_.depth.ray_plane_enable;
  if (use_normal_prior) updateLidarNormalVoxels(points_world);
  sweep_.clear();
  sweep_.reserve(points_world.size());
  for (auto p : points_world) {
    if (!p.xyz.allFinite()) continue;
    if (use_normal_prior && !p.has_normal) {
      const auto it = normal_voxels_.find(normalVoxelKey(p.xyz));
      if (it != normal_voxels_.end() && it->second.has_normal) {
        p.has_normal = true;
        p.normal = it->second.normal;
      }
    }
    p.has_normal = p.has_normal && p.normal.allFinite() && p.normal.norm() > 1e-9;
    if (p.has_normal) p.normal.normalize();
    p.has_covariance = p.has_covariance && p.covariance.allFinite();
    sweep_.push_back(p);
  }

  // 累积局部地图（抽稀 + 上限裁剪）：深度关联会逐点投影，必须控制规模。
  const std::size_t stride = static_cast<std::size_t>(std::max(1, opt_.map_append_stride));
  for (std::size_t i = 0; i < sweep_.size(); i += stride) {
    local_map_.push_back(sweep_[i]);
  }
  if (local_map_.size() > opt_.max_map_points) {
    local_map_.erase(local_map_.begin(),
                     local_map_.begin() + (local_map_.size() - opt_.max_map_points));
  }
}

// ---- 着色线程：一帧机体系点云入待配对队列 ----

void VisualPipeline::handleBodyCloudColor(const std::vector<Eigen::Vector3f>& points_lidar,
                                          double stamp, const ColorSnapshot& snap,
                                          bool has_scan_T_wl,
                                          const Eigen::Matrix4d& scan_T_wl,
                                          bool archive_only) {
  stat_colorizer_calls_.fetch_add(1, std::memory_order_relaxed);

  std::vector<Eigen::Vector3f> pts;
  pts.reserve(points_lidar.size());
  for (const auto& p : points_lidar) {
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) {
      continue;
    }
    pts.push_back(p);
  }
  if (pts.empty()) {
    return;
  }

  if (archive_only) {
    const std::size_t archived = appendUncolored(
        pts, stamp, snap, has_scan_T_wl ? &scan_T_wl : nullptr);
    writeColorAccountingRow(stamp, pts.size(), 0, pts.size(), 0, false, 0,
                            archived);
    return;
  }

  // 新扫描到达即入队等图像/位姿（图像回调比云慢约 1 帧，不能等图像回调才入队）。
  const double t_cloud = stamp;
  const bool already_queued =
      std::abs(t_cloud - last_colored_cloud_stamp_) < 1e-6 ||
      std::any_of(pending_clouds_.begin(), pending_clouds_.end(),
                  [t_cloud](const PendingCloud& c) {
                    return std::abs(c.t_cloud - t_cloud) < 1e-6;
                  }) ||
      std::any_of(pending_color_.begin(), pending_color_.end(),
                  [t_cloud](const PendingColorFrame& f) {
                    return std::abs(f.t_cloud - t_cloud) < 1e-6;
                  });
  if (!already_queued) {
    PendingCloud pc;
    pc.points_lidar = std::move(pts);
    pc.t_cloud = t_cloud;
    pc.has_scan_T_wl = has_scan_T_wl;
    if (has_scan_T_wl) pc.scan_T_wl = scan_T_wl;
    pc.queued_at = std::chrono::steady_clock::now();
    pending_clouds_.push_back(std::move(pc));
    while (pending_clouds_.size() > kMaxPendingClouds) {
      PendingCloud oldest = std::move(pending_clouds_.front());
      pending_clouds_.pop_front();
      const std::size_t archived = appendUncolored(
          oldest.points_lidar, oldest.t_cloud, snap,
          oldest.has_scan_T_wl ? &oldest.scan_T_wl : nullptr);
      writeColorAccountingRow(oldest.t_cloud, oldest.points_lidar.size(), 0,
                              oldest.points_lidar.size(), 0, false, 0, archived);
      stat_drop_no_image_.fetch_add(1, std::memory_order_relaxed);
      log(LogLevel::kWarn, "彩色[溢出] 等图像队列溢出，最早一帧转未染色归档");
    }
  }
}

void VisualPipeline::handleDegeneracy(const superlivo_common::DegeneracySignature& sig) {
  bool first = false;
  {
    std::lock_guard<std::mutex> lk(degen_mutex_);
    degen_sig_ = sig;
    degen_recv_time_ = steadyNowSec();
  }
  if (!degen_seen_) {
    degen_seen_ = true;
    first = true;
  }
  if (first && opt_.debug_pose) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "收到退化签名(进程内): cond=%.2f axes=%d active=%d",
                  sig.cond_t, sig.axes, sig.active ? 1 : 0);
    log(LogLevel::kInfo, buf);
  }
}

// ============================================================================
// 视觉主流程
// ============================================================================

bool VisualPipeline::processSurfColorPoseFrame(const cv::Mat& gray, double stamp) {
  const auto t_start = std::chrono::steady_clock::now();
  const double pose_stamp = stamp + effectiveImgTimeOffset();
  Eigen::Matrix4d T_wl_base = Eigen::Matrix4d::Identity();
  double newest_lio = -std::numeric_limits<double>::max();
  for (const auto& sample : pose_cache_) newest_lio = std::max(newest_lio, sample.stamp);
  if (pose_stamp > newest_lio ||
      !poseAtFromCache(pose_cache_, pose_stamp, T_wl_base, false) ||
      !T_wl_base.allFinite()) {
    return false;
  }
  const Eigen::Matrix4d T_wc_base = T_wl_base * T_lc_;
  Eigen::Matrix4d T_wc_out = T_wc_base;

  int n_detected = 0;
  int n_ratio_matches = 0;
  int n_geometry_matches = 0;
  int n_train = 0;
  int n_holdout = 0;
  int n_inliers = 0;
  std::string reject_reason = "none";
  double base_hold_rmse = -1.0;
  double opt_hold_rmse = -1.0;
  double rot_deg = 0.0;
  double trans_mm = 0.0;
  bool accepted = false;

#if defined(SUPER_LIVO_HAVE_SURF)
  static cv::Ptr<cv::xfeatures2d::SURF> surf = cv::xfeatures2d::SURF::create(
      opt_.surf_hessian_threshold, opt_.surf_n_octaves, 2, true, false);
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
  surf->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);
  n_detected = static_cast<int>(keypoints.size());
  if (opt_.surf_max_features > 0 &&
      keypoints.size() > static_cast<std::size_t>(opt_.surf_max_features)) {
    std::vector<int> order(keypoints.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    std::nth_element(order.begin(), order.begin() + opt_.surf_max_features, order.end(),
                     [&](int a, int b) {
                       return keypoints[a].response > keypoints[b].response;
                     });
    order.resize(opt_.surf_max_features);
    std::vector<cv::KeyPoint> kept;
    cv::Mat kept_descriptors;
    kept.reserve(order.size());
    kept_descriptors.reserve(order.size());
    for (int i : order) {
      kept.push_back(keypoints[i]);
      kept_descriptors.push_back(descriptors.row(i));
    }
    keypoints = std::move(kept);
    descriptors = std::move(kept_descriptors);
  }

  depth_assoc_->setLocalMap(local_map_);
  depth_assoc_->setSweep(sweep_);
  std::vector<FeatureObs> observations;
  observations.reserve(keypoints.size());
  for (std::size_t i = 0; i < keypoints.size(); ++i) {
    FeatureObs obs;
    obs.id = static_cast<int>(i);
    obs.u = keypoints[i].pt.x;
    obs.v = keypoints[i].pt.y;
    obs.stamp = stamp;
    observations.push_back(obs);
  }
  // SURF 每帧按检测顺序重新编号，不能使用 KLT 的 feature-id 历史锚点缓存。
  const std::vector<FeatureDepth> depths =
      depth_assoc_->associate(observations, T_wc_base, false);

  struct Correspondence {
    int current_index{-1};
    int previous_index{-1};
    Eigen::Vector3d xyz_world{Eigen::Vector3d::Zero()};
    bool holdout{false};
  };
  std::vector<Correspondence> matches;
  const Eigen::Matrix4d T_cw_prior = T_wc_base.inverse();
  const double geometry_gate =
      opt_.surf_geometry_gate_px *
      std::max(0.25, 0.5 * (intrinsics_.fx + intrinsics_.fy) / 1000.0);
  if (!surf_prev_descriptors_.empty() && descriptors.type() == CV_32F &&
      surf_prev_descriptors_.type() == CV_32F) {
    cv::BFMatcher matcher(cv::NORM_L2);
    std::vector<std::vector<cv::DMatch>> knn;
    matcher.knnMatch(descriptors, surf_prev_descriptors_, knn, 2);
    for (const auto& pair : knn) {
      if (pair.size() < 2) continue;
      if (pair[0].distance > opt_.surf_match_ratio * pair[1].distance) continue;
      const int qi = pair[0].queryIdx;
      const int ti = pair[0].trainIdx;
      if (qi < 0 || ti < 0 || qi >= static_cast<int>(depths.size())) continue;
      const auto point_it = surf_map_points_.find(ti);
      if (point_it == surf_map_points_.end()) continue;
      ++n_ratio_matches;
      const Eigen::Vector3d pc =
          T_cw_prior.block<3, 3>(0, 0) * point_it->second.xyz_world +
          T_cw_prior.block<3, 1>(0, 3);
      if (pc.z() <= 0.2) continue;
      const double u = intrinsics_.fx * pc.x() / pc.z() + intrinsics_.cx;
      const double v = intrinsics_.fy * pc.y() / pc.z() + intrinsics_.cy;
      if (std::hypot(u - keypoints[qi].pt.x, v - keypoints[qi].pt.y) > geometry_gate) {
        continue;
      }
      ++n_geometry_matches;
      const int gx = static_cast<int>(std::floor(keypoints[qi].pt.x / 32.0));
      const int gy = static_cast<int>(std::floor(keypoints[qi].pt.y / 32.0));
      const bool hold = ((gx * 73856093) ^ (gy * 19349663)) % 4 == 0;
      matches.push_back(Correspondence{qi, ti, point_it->second.xyz_world, hold});
      if (hold) ++n_holdout; else ++n_train;
    }
  }

  if (n_geometry_matches < opt_.surf_min_matches) {
    reject_reason = "few_geometry_matches";
  } else if (n_train < 6 || n_holdout < opt_.surf_min_holdout) {
    reject_reason = "few_train_holdout";
  } else {
    std::vector<cv::Point3f> object_train;
    std::vector<cv::Point2f> image_train;
    std::vector<int> train_indices;
    object_train.reserve(n_train);
    image_train.reserve(n_train);
    train_indices.reserve(n_train);
    for (std::size_t i = 0; i < matches.size(); ++i) {
      if (matches[i].holdout) continue;
      const auto& p = matches[i].xyz_world;
      object_train.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                               static_cast<float>(p.z()));
      image_train.push_back(keypoints[matches[i].current_index].pt);
      train_indices.push_back(static_cast<int>(i));
    }
    cv::Mat K = (cv::Mat_<double>(3, 3) << intrinsics_.fx, 0.0, intrinsics_.cx,
                 0.0, intrinsics_.fy, intrinsics_.cy, 0.0, 0.0, 1.0);
    const Eigen::Matrix4d T_cw_base = T_wc_base.inverse();
    cv::Mat R_cw_base_cv = cv::Mat::eye(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R_cw_base_cv.at<double>(r, c) = T_cw_base(r, c);
      }
    }
    cv::Mat rvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 0.0);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 0.0);
    cv::Rodrigues(R_cw_base_cv, rvec);
    for (int r = 0; r < 3; ++r) tvec.at<double>(r) = T_cw_base(r, 3);
    cv::Mat inlier_mask;
    const double pixel_scale =
        std::max(0.25, 0.5 * (intrinsics_.fx + intrinsics_.fy) / 1000.0);
    const bool pnp_ok = cv::solvePnPRansac(
        object_train, image_train, K, cv::noArray(), rvec, tvec, true, 200,
        opt_.surf_ransac_px * pixel_scale, 0.999, inlier_mask,
        cv::SOLVEPNP_ITERATIVE);
    if (!pnp_ok || inlier_mask.empty()) {
      reject_reason = "pnp_failed";
    } else {
      n_inliers = cv::countNonZero(inlier_mask);
      if (n_inliers < opt_.surf_min_inliers) {
        reject_reason = "few_inliers";
      } else {
        cv::Mat R_cw_cv;
        cv::Rodrigues(rvec, R_cw_cv);
        Eigen::Matrix3d R_cw;
        Eigen::Vector3d t_cw;
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) R_cw(r, c) = R_cw_cv.at<double>(r, c);
          t_cw(r) = tvec.at<double>(r);
        }
        const Eigen::Matrix3d R_wc = R_cw.transpose();
        const Eigen::Vector3d center = -R_wc * t_cw;
        T_wc_out = Eigen::Matrix4d::Identity();
        T_wc_out.block<3, 3>(0, 0) = R_wc;
        T_wc_out.block<3, 1>(0, 3) = center;

        auto holdout_rmse = [&](const Eigen::Matrix4d& T_wc, bool opt) {
          const Eigen::Matrix3d R_cw_e = T_wc.block<3, 3>(0, 0).transpose();
          const Eigen::Vector3d t_cw_e = -R_cw_e * T_wc.block<3, 1>(0, 3);
          double sum = 0.0;
          int n = 0;
          for (const auto& m : matches) {
            if (!m.holdout) continue;
            const Eigen::Vector3d pc = R_cw_e * m.xyz_world + t_cw_e;
            if (pc.z() <= 0.2) { sum += 400.0; ++n; continue; }
            const double u = intrinsics_.fx * pc.x() / pc.z() + intrinsics_.cx;
            const double v = intrinsics_.fy * pc.y() / pc.z() + intrinsics_.cy;
            const double du = u - keypoints[m.current_index].pt.x;
            const double dv = v - keypoints[m.current_index].pt.y;
            const double e2 = std::min(400.0, du * du + dv * dv);
            sum += e2;
            ++n;
          }
          return n > 0 ? std::sqrt(sum / n) : 1.0e9;
        };
        base_hold_rmse = holdout_rmse(T_wc_base, false);
        opt_hold_rmse = holdout_rmse(T_wc_out, true);
        const Eigen::Matrix3d R_delta =
            T_wc_out.block<3, 3>(0, 0) * T_wc_base.block<3, 3>(0, 0).transpose();
        rot_deg = Eigen::AngleAxisd(Eigen::Quaterniond(R_delta).normalized()).angle() *
                  180.0 / M_PI;
        trans_mm = (T_wc_out.block<3, 1>(0, 3) -
                    T_wc_base.block<3, 1>(0, 3)).norm() * 1000.0;
        const double max_rot_deg = opt_.texture_max_rot_rad * 180.0 / M_PI;
        const double max_trans_mm = opt_.texture_max_trans_m * 1000.0;
        const double max_hold = opt_.color_pose_max_holdout_rmse_px * pixel_scale;
        const double min_gain = opt_.color_pose_min_holdout_gain_px * pixel_scale;
        if (rot_deg > max_rot_deg || trans_mm > max_trans_mm) {
          reject_reason = "correction_limit";
        } else if (opt_hold_rmse > max_hold) {
          reject_reason = "holdout_absolute";
        } else if (opt_hold_rmse >
                   base_hold_rmse * (1.0 - opt_.color_pose_min_holdout_improve_ratio)) {
          reject_reason = "holdout_ratio";
        } else if (base_hold_rmse - opt_hold_rmse < min_gain) {
          reject_reason = "holdout_gain";
        } else {
          accepted = true;
        }
      }
    }
  }

  // 当前描述子和当前深度点留给下一帧；本帧 PnP 只使用上一帧的世界点。
  surf_prev_keypoints_ = keypoints;
  surf_prev_descriptors_ = descriptors;
  surf_map_points_.clear();
  for (std::size_t i = 0; i < depths.size(); ++i) {
    if (depths[i].valid && depths[i].xyz_world.allFinite()) {
      surf_map_points_[static_cast<int>(i)] = SurfMapPoint{depths[i].xyz_world};
    }
  }
#else
  reject_reason = "not_compiled_with_surf";
#endif

  if (!accepted) T_wc_out = T_wc_base;
  publishColorCameraPose(T_wc_out, pose_stamp);
  stat_color_pose_frames_.fetch_add(1, std::memory_order_relaxed);
  if (accepted) stat_color_pose_accepted_.fetch_add(1, std::memory_order_relaxed);
  else stat_color_pose_rejected_.fetch_add(1, std::memory_order_relaxed);

  if (opt_.debug_visual) {
    const auto t_end = std::chrono::steady_clock::now();
    char buf[640];
    std::snprintf(buf, sizeof(buf),
                  "[surf-pose] t=%.3f kp=%d match=%d geom=%d train=%d hold=%d inl=%d "
                  "hold_rmse %.3f->%.3f rot=%.3fdeg dt=%.2fmm accepted=%d "
                  "reason=%s total=%.1fms",
                  pose_stamp, n_detected, n_ratio_matches, n_geometry_matches,
                  n_train, n_holdout, n_inliers, base_hold_rmse, opt_hold_rmse,
                  rot_deg, trans_mm,
                  accepted ? 1 : 0, reject_reason.c_str(),
                  std::chrono::duration<double, std::milli>(t_end - t_start).count());
    logThrottled("surf_pose", 1000, LogLevel::kInfo, buf);
    if (accepted) log(LogLevel::kInfo, buf);
  }
  return true;
}

void VisualPipeline::publishColorCameraPose(const Eigen::Matrix4d& T_wc, double stamp) {
  // 即使本帧修正被拒绝也写 LIO 基准，避免 cam_pose_cache_ 一旦启用后，
  // 早于首节点/晚于末节点的彩色查询因“无修正”而等待或丢帧。
  handleCamOdom(T_wc * T_lc_.inverse(), stamp);
}

bool VisualPipeline::processColorPoseFrame(const cv::Mat& gray, const cv::Mat& color,
                                           double stamp,
                                           const TrackResult* reused_track) {
  const auto t_start = std::chrono::steady_clock::now();
  TrackResult fresh_track;
  const TrackResult& track = reused_track != nullptr ? *reused_track : fresh_track;
  if (reused_track == nullptr) {
    fresh_track = frontend_->process(gray, stamp, color);
  }

  const double pose_stamp = stamp + effectiveImgTimeOffset();
  Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
  // 必须有真正的前后 LIO 样本才能把结果写到曝光时刻。若把“最新一帧旧位姿”
  // clamp 到未来时间戳，后续插值会把它误当成该时刻观测，即使本帧拒绝修正，
  // 也会给着色引入最高一个 LIO 采样周期的系统时间偏差。
  double oldest_lio = std::numeric_limits<double>::max();
  double newest_lio = -std::numeric_limits<double>::max();
  for (const auto& sample : pose_cache_) {
    oldest_lio = std::min(oldest_lio, sample.stamp);
    newest_lio = std::max(newest_lio, sample.stamp);
  }
  if (pose_stamp < oldest_lio || pose_stamp > newest_lio ||
      !poseAtFromCache(pose_cache_, pose_stamp, T_wl, /*clamp_future=*/false) ||
      !T_wl.allFinite()) {
    // LIO 尚未覆盖曝光时刻：保留跟踪结果，待后续 odom 到达后重试。
    return false;
  }
  const Eigen::Matrix4d T_wc_base = T_wl * T_lc_;

  depth_assoc_->setLocalMap(local_map_);
  depth_assoc_->setSweep(sweep_);
  std::vector<FeatureDepth> depths = depth_assoc_->associate(track.tracked, T_wc_base);

  // 多帧固定锚点：首次可靠深度只建立参考；后续帧复用同一世界坐标与参考 patch。
  // 残差超限、NCC 低或新旧几何冲突时不参与本帧求解，也不覆盖原锚点。
  const Eigen::Matrix4d T_cw_base = T_wc_base.inverse();
  const auto patch_ncc = [&](const cv::Mat& reference, const FeatureObs& f) {
    constexpr int kHalf = 5;
    const int u = static_cast<int>(std::lround(f.u));
    const int v = static_cast<int>(std::lround(f.v));
    if (reference.empty() || u - kHalf < 0 || v - kHalf < 0 ||
        u + kHalf >= gray.cols || v + kHalf >= gray.rows) {
      return -2.0;
    }
    const cv::Mat current = gray(cv::Rect(u - kHalf, v - kHalf,
                                          2 * kHalf + 1, 2 * kHalf + 1));
    cv::Mat a, b;
    reference.convertTo(a, CV_32F);
    current.convertTo(b, CV_32F);
    a -= cv::mean(a)[0];
    b -= cv::mean(b)[0];
    const double denom = std::sqrt(a.dot(a) * b.dot(b));
    return denom > 1e-6 ? a.dot(b) / denom : -2.0;
  };
  int multiframe_used = 0;
  int fresh_anchor = 0;
  int rejected_reproj = 0;
  int rejected_ncc = 0;
  int rejected_depth_conflict = 0;
  const double pixel_scale =
      std::max(0.25, 0.5 * (intrinsics_.fx + intrinsics_.fy) / 1000.0);
  const double anchor_reproj_px = opt_.color_anchor_max_reproj_px * pixel_scale;
  const double holdout_rmse_px = opt_.color_pose_max_holdout_rmse_px * pixel_scale;
  for (auto& d : depths) {
    if (!d.valid || !d.xyz_world.allFinite()) continue;
    const auto obs_it = std::find_if(track.tracked.begin(), track.tracked.end(),
                                     [&](const FeatureObs& f) { return f.id == d.id; });
    if (obs_it == track.tracked.end()) {
      d.valid = false;
      continue;
    }
    auto [it, inserted] = color_anchors_.try_emplace(d.id);
    auto& anchor = it->second;
    if (inserted || anchor.reference_patch.empty()) {
      constexpr int kHalf = 5;
      const int iu = static_cast<int>(std::lround(obs_it->u));
      const int iv = static_cast<int>(std::lround(obs_it->v));
      if (iu - kHalf >= 0 && iv - kHalf >= 0 && iu + kHalf < gray.cols &&
          iv + kHalf < gray.rows) {
        anchor.xyz_world = d.xyz_world;
        anchor.reference_patch = gray(cv::Rect(iu - kHalf, iv - kHalf,
                                               2 * kHalf + 1, 2 * kHalf + 1)).clone();
        anchor.stamp = pose_stamp;
        anchor.missed = 0;
        anchor.consistent_frames = 0;
        ++fresh_anchor;
        // 首帧只建立参考，不立即参与“多帧确认”的位姿求解。
        d.valid = false;
      } else {
        d.valid = false;
        continue;
      }
    } else {
      // 新深度与固定世界坐标冲突时只拒绝本次观测，不能让本轮局部地图点
      // 静默覆盖旧锚点；只有特征 ID 重建（inserted）才允许建立新参考。
      if ((anchor.xyz_world - d.xyz_world).norm() >
          opt_.color_anchor_rebind_distance) {
        d.valid = false;
        ++anchor.missed;
        ++rejected_depth_conflict;
        continue;
      }
      // 门限必须检查真正进入求解的固定锚点，而不是本轮新关联的地图点。
      const Eigen::Vector3d pc_fixed =
          T_cw_base.block<3, 3>(0, 0) * anchor.xyz_world + T_cw_base.block<3, 1>(0, 3);
      if (pc_fixed.z() <= 0.2) {
        d.valid = false;
        ++anchor.missed;
        continue;
      }
      const double u = intrinsics_.fx * pc_fixed.x() / pc_fixed.z() + intrinsics_.cx;
      const double v = intrinsics_.fy * pc_fixed.y() / pc_fixed.z() + intrinsics_.cy;
      const double reproj = std::hypot(u - obs_it->u, v - obs_it->v);
      const double ncc = patch_ncc(anchor.reference_patch, *obs_it);
      if (reproj > anchor_reproj_px) {
        ++rejected_reproj;
        d.valid = false;
        ++anchor.missed;
        continue;
      }
      if (ncc < opt_.color_anchor_min_ncc) {
        ++rejected_ncc;
        d.valid = false;
        ++anchor.missed;
        continue;
      }
      d.xyz_world = anchor.xyz_world;
      d.depth = pc_fixed.z();
      d.source = "multiframe";
      ++anchor.consistent_frames;
      ++multiframe_used;
    }
    anchor.stamp = pose_stamp;
    anchor.missed = 0;
  }
  for (auto it = color_anchors_.begin(); it != color_anchors_.end();) {
    if (pose_stamp - it->second.stamp >
        std::max(0.1, 0.1 * opt_.color_anchor_window)) {
      it = color_anchors_.erase(it);
    } else {
      ++it;
    }
  }
  const auto t_depth = std::chrono::steady_clock::now();
  const bool saved_optimize_translation = opt_.texture_optimize_translation;
  const double saved_max_holdout_rmse = opt_.texture_max_holdout_rmse_px;
  const double saved_min_improve_ratio = opt_.texture_min_improve_ratio;
  const double saved_min_holdout_gain = opt_.texture_min_holdout_gain_px;
  const bool saved_reject_at_limit = opt_.texture_reject_at_limit;
  opt_.texture_optimize_translation = opt_.color_pose_optimize_translation;
  opt_.texture_max_holdout_rmse_px = holdout_rmse_px;
  opt_.texture_min_improve_ratio =
      std::max(saved_min_improve_ratio, opt_.color_pose_min_holdout_improve_ratio);
  opt_.texture_min_holdout_gain_px = opt_.color_pose_min_holdout_gain_px * pixel_scale;
  opt_.texture_reject_at_limit = true;
  TexturePoseDiagnostics tex_diag;
  const Eigen::Matrix4d T_wc_refined =
      refineTexturePose(track.tracked, depths, T_wc_base, pose_stamp, &tex_diag);
  opt_.texture_reject_at_limit = saved_reject_at_limit;
  opt_.texture_min_holdout_gain_px = saved_min_holdout_gain;
  opt_.texture_min_improve_ratio = saved_min_improve_ratio;
  opt_.texture_max_holdout_rmse_px = saved_max_holdout_rmse;
  opt_.texture_optimize_translation = saved_optimize_translation;
  const bool accepted = !T_wc_refined.isApprox(T_wc_base, 1e-12);
  const Eigen::Matrix3d R_delta =
      T_wc_refined.block<3, 3>(0, 0) * T_wc_base.block<3, 3>(0, 0).transpose();
  const Eigen::AngleAxisd correction_aa(Eigen::Quaterniond(R_delta).normalized());
  const Eigen::Vector3d correction_rvec = correction_aa.axis() * correction_aa.angle();
  if (accepted) {
    double step_rad = 0.0;
    if (color_last_pose_valid_ && pose_stamp > color_last_accepted_stamp_ &&
        pose_stamp - color_last_accepted_stamp_ < 0.5) {
      const Eigen::Matrix3d R_step = R_delta * color_last_rot_correction_R_.transpose();
      step_rad = Eigen::AngleAxisd(Eigen::Quaterniond(R_step).normalized()).angle();
    }
    color_last_rot_step_deg_ = step_rad * 180.0 / M_PI;
    color_last_rot_correction_R_ = R_delta;
    color_last_accepted_stamp_ = pose_stamp;
    color_last_pose_valid_ = true;
  }
  publishColorCameraPose(T_wc_refined, pose_stamp);

  if (accepted && opt_.debug_visual) {
    char accept_buf[320];
    std::snprintf(accept_buf, sizeof(accept_buf),
                  "[color-pose-accept] t=%.6f drvec=(%+.6f,%+.6f,%+.6f) "
                  "step=%.4fdeg dt=%.4fmm",
                  pose_stamp, correction_rvec.x(), correction_rvec.y(),
                  correction_rvec.z(), color_last_rot_step_deg_,
                  (T_wc_refined.block<3, 1>(0, 3) -
                   T_wc_base.block<3, 1>(0, 3)).norm() * 1000.0);
    log(LogLevel::kInfo, accept_buf);
  }

  const std::size_t valid_depth = static_cast<std::size_t>(
      std::count_if(depths.begin(), depths.end(),
                    [](const FeatureDepth& d) { return d.valid; }));
  if (!opt_.color_pose_diag_csv.empty()) {
    std::error_code ec;
    const std::filesystem::path diag_path(opt_.color_pose_diag_csv);
    if (!diag_path.parent_path().empty()) {
      std::filesystem::create_directories(diag_path.parent_path(), ec);
    }
    std::ofstream csv(diag_path, std::ios::app);
    if (csv.is_open()) {
      std::lock_guard<std::mutex> lock(color_pose_diag_mutex_);
      if (color_pose_diag_rows_++ == 0) {
        csv << "stamp,tracked,valid_depth,mf,fresh,rejpx,rejncc,rejdz,"
               "nt,nh,base_hold_rmse,opt_hold_rmse,base_train_rmse,opt_train_rmse,"
               "rot_deg,trans_mm,accepted,solve_ok,at_limit,reason\n";
      }
      auto sqrt_or_neg = [](double mse) {
        return mse >= 0.0 ? std::sqrt(std::max(0.0, mse)) : -1.0;
      };
      csv << std::fixed << std::setprecision(9) << pose_stamp << ','
          << track.tracked.size() << ',' << valid_depth << ',' << multiframe_used << ','
          << fresh_anchor << ',' << rejected_reproj << ',' << rejected_ncc << ','
          << rejected_depth_conflict << ',' << tex_diag.n_train << ',' << tex_diag.n_holdout << ','
          << sqrt_or_neg(tex_diag.base_holdout_mse) << ','
          << sqrt_or_neg(tex_diag.opt_holdout_mse) << ','
          << sqrt_or_neg(tex_diag.base_train_mse) << ','
          << sqrt_or_neg(tex_diag.opt_train_mse) << ','
          << tex_diag.rot_rad * 180.0 / M_PI << ',' << tex_diag.trans_m * 1000.0 << ','
          << (accepted ? 1 : 0) << ',' << (tex_diag.solve_ok ? 1 : 0) << ','
          << (tex_diag.at_limit ? 1 : 0) << ',' << tex_diag.reason << '\n';
    }
  }

  stat_color_pose_frames_.fetch_add(1, std::memory_order_relaxed);
  if (accepted) {
    stat_color_pose_accepted_.fetch_add(1, std::memory_order_relaxed);
  } else {
    stat_color_pose_rejected_.fetch_add(1, std::memory_order_relaxed);
  }

  if (opt_.debug_visual) {
    const Eigen::Matrix4d dT = T_wc_refined * T_wc_base.inverse();
    const double dr = Eigen::AngleAxisd(
                          Eigen::Quaterniond(dT.block<3, 3>(0, 0)).normalized())
                          .angle() *
                      180.0 / M_PI;
    // 比较相机光心，避免左旋转绕世界原点产生的杠杆位移被误读为平移修正。
    const double dt =
        (T_wc_refined.block<3, 1>(0, 3) - T_wc_base.block<3, 1>(0, 3)).norm();
    const Eigen::Matrix4d T_cw = T_wc_base.inverse();
    struct SourceDiagnostic {
      std::size_t n{0};
      std::vector<double> errors;
    };
    std::unordered_map<std::string, SourceDiagnostic> by_source;
    std::unordered_map<int, const FeatureObs*> obs_by_id;
    obs_by_id.reserve(track.tracked.size() * 2);
    for (const auto& f : track.tracked) obs_by_id[f.id] = &f;
    for (const auto& d : depths) {
      if (!d.valid) continue;
      if (d.source != "multiframe") continue;
      auto& diag = by_source[d.source];
      ++diag.n;
      const Eigen::Vector3d pc = T_cw.block<3, 3>(0, 0) * d.xyz_world +
                                 T_cw.block<3, 1>(0, 3);
      if (pc.z() > 1e-3) {
        const double u = intrinsics_.fx * pc.x() / pc.z() + intrinsics_.cx;
        const double v = intrinsics_.fy * pc.y() / pc.z() + intrinsics_.cy;
        const auto it = obs_by_id.find(d.id);
        if (it != obs_by_id.end()) {
          diag.errors.push_back(std::hypot(u - it->second->u, v - it->second->v));
        }
      }
    }
    auto source_text = [&](const char* name) {
      const auto it = by_source.find(name);
      if (it == by_source.end()) return std::string("0/--");
      auto errors = it->second.errors;
      double med = -1.0;
      if (!errors.empty()) {
        std::nth_element(errors.begin(), errors.begin() + errors.size() / 2, errors.end());
        med = errors[errors.size() / 2];
      }
      char text[48];
      std::snprintf(text, sizeof(text), "%zu/%.1fpx", it->second.n, med);
      return std::string(text);
    };
    const auto t_end = std::chrono::steady_clock::now();
    char buf[768];
    std::snprintf(buf, sizeof(buf),
                  "[color-pose] t=%.3f tracked=%zu depth=%zu mf=%zu fresh=%zu "
                  "rejpx=%zu rejncc=%zu rejdz=%zu mfres=%s "
                  "accepted=%d drot=%.4fdeg dstep=%.4fdeg dtrans=%.4fmm "
                  "front=%.1fms depth=%.1fms total=%.1fms",
                  pose_stamp, track.tracked.size(), valid_depth,
                  static_cast<std::size_t>(multiframe_used),
                  static_cast<std::size_t>(fresh_anchor),
                  static_cast<std::size_t>(rejected_reproj),
                  static_cast<std::size_t>(rejected_ncc),
                  static_cast<std::size_t>(rejected_depth_conflict),
                  source_text("multiframe").c_str(), accepted ? 1 : 0, dr,
                  color_last_rot_step_deg_, dt * 1000.0,
                  std::chrono::duration<double, std::milli>(t_depth - t_start).count(),
                  std::chrono::duration<double, std::milli>(t_end - t_depth).count(),
                  std::chrono::duration<double, std::milli>(t_end - t_start).count());
    logThrottled("color_pose", 1000, LogLevel::kInfo, buf);
  }
  return true;
}

void VisualPipeline::processVisualFrame(const cv::Mat& gray, const cv::Mat& color,
                                        double stamp) {
  struct SyncFinishGuard {
    VisualPipeline* self;
    ~SyncFinishGuard() {
      if (self->sync_worker_active_) {
        self->finishSyncVisualCommit(self->sync_worker_token_, false, nullptr,
                                     "visual-no-final-candidate");
      }
    }
  } sync_finish_guard{this};
  const bool sync_frame = sync_worker_active_;
  stat_visual_frames_.fetch_add(1, std::memory_order_relaxed);
  const auto t_start = std::chrono::steady_clock::now();
  current_visual_process_start_ = t_start;
  last_visual_pose_source_ = -1;

  // 1) 前端跟踪
  const TrackResult track = frontend_->process(gray, stamp, color);
  const auto t_front = std::chrono::steady_clock::now();
  if (opt_.temporal_bias.enabled) {
    ++temporal_bias_image_id_;
    updateTemporalBias(track, stamp, last_odom_stamp_);
  }

  // 2) 计算当前相机位姿 T_wc = T_wl · T_lc
  //    关键：必须取**图像曝光时刻**的位姿。此前直接用 T_wl_（最新一条 lio/odom），
  //    两者相差可达 0.05~0.15 s；按 0.5 m/s 平移 + 中等角速度折算就是几厘米的
  //    系统性锚点偏移，在 z≈5 m 处对应 2~3 px，正好是重投影 RMSE 长期卡在
  //    2.8 px、门控（阈值 3.0）整帧全拒的主要原因。
  const double t_capture = stamp + effectiveImgTimeOffset();
  const double pose_stamp = t_capture;
  Eigen::Matrix4d T_wl_img = Eigen::Matrix4d::Identity();
  bool pose_ok = false;
  bool pose_clamped = false;
  int imu_lookup = -1;
  if (!opt_.use_exposure_pose) {
    T_wl_img = T_wl_;
    pose_ok = last_odom_stamp_ >= 0.0;
    if (pose_ok) last_visual_pose_source_ = 0;
  } else if (sync_worker_active_) {
    // The current scan's odom event is submitted only after Output(), while
    // the synchronous commit runs before map/delta/output. Use the exact LIO
    // posterior captured by the host instead of an interpolated older sample.
    T_wl_img = sync_worker_T_wl_lio_;
    pose_ok = T_wl_img.allFinite();
    pose_clamped = false;
    last_visual_pose_source_ = 2;
  } else {
    // 原始 LIO 只作为绝对修正的参考轨迹；视觉求解基准在下方按模式选择：
    // reinject 查修正缓存，普通持久偏移用 pose_offset_，ESKF inject 用当前
    // LIO（历史已由 ESKF 携带）。不受 color.use_own_odom 影响。
    pose_ok = poseAtFromCache(
        pose_cache_, t_capture, T_wl_img,
        /*clamp_future=*/!opt_.require_exact_exposure_pose);
    if (pose_ok && opt_.require_exact_exposure_pose) {
      double oldest_lio = std::numeric_limits<double>::max();
      for (const auto& sample : pose_cache_) oldest_lio = std::min(oldest_lio, sample.stamp);
      if (t_capture < oldest_lio) pose_ok = false;
    }
    if (pose_ok) last_visual_pose_source_ = 0;
    if (!opt_.require_exact_exposure_pose && opt_.use_imu_propagation &&
        t_capture > future_pose_buffer_.posteriorStamp() + 1e-7) {
      Eigen::Matrix4d T_wl_imu = Eigen::Matrix4d::Identity();
      const auto lookup = future_pose_buffer_.lookup(
          t_capture, T_wl_imu, pose_history_max_gap_sec_);
      imu_lookup = static_cast<int>(lookup);
      if (lookup == FuturePoseBuffer::Lookup::kOk) {
        T_wl_img = T_wl_imu;
        pose_ok = true;
        pose_clamped = false;
        last_visual_pose_source_ = 1;
      }
    }
  }
  const double future_pose_gap = sync_worker_active_
      ? pose_stamp - sync_worker_scan_stamp_
      : pose_stamp - last_odom_stamp_;
  if (last_visual_pose_source_ != 1 && last_visual_pose_source_ != 2) {
    pose_clamped = opt_.use_exposure_pose && future_pose_gap > 0.0;
  }
  std::string pose_reject_reason;
  if (sync_worker_active_) {
    if (!pose_ok) pose_reject_reason = "sync_lio_pose_nonfinite";
  } else if (pose_ok && opt_.use_exposure_pose && last_visual_pose_source_ != 1 &&
             future_pose_gap > (opt_.require_exact_exposure_pose
                                    ? 0.0
                                    : std::max(0.0, opt_.max_future_pose_s))) {
    pose_ok = false;  // 不把过旧位姿 clamp 成“当前”曝光位姿
    pose_reject_reason = "future_pose_gap";
  } else if (!pose_ok) {
    pose_reject_reason = "pose_interpolation_gap";
  }
  if (!pose_ok || !T_wl_img.allFinite()) {
    double oldest = std::numeric_limits<double>::infinity();
    double newest = -std::numeric_limits<double>::infinity();
    for (const auto& sample : pose_cache_) {
      oldest = std::min(oldest, sample.stamp);
      newest = std::max(newest, sample.stamp);
    }
    FactorCallback factor_cb;
    {
      std::lock_guard<std::mutex> lk(cb_mutex_);
      factor_cb = factor_cb_;
    }
    if (factor_cb || sync_worker_active_) {
      FactorSnapshot missing;
      missing.stamp = stamp;
      missing.exposure_stamp = pose_stamp;
      missing.sequence = ++factor_snapshot_sequence_;
      missing.T_lc = T_lc_;
      missing.fx = intrinsics_.fx;
      missing.fy = intrinsics_.fy;
      missing.cx = intrinsics_.cx;
      missing.cy = intrinsics_.cy;
      missing.diagnostics.pose_ok = 0;
      missing.diagnostics.pose_clamped = pose_clamped ? 1 : 0;
      if (!pose_cache_.empty()) {
        missing.diagnostics.pose_oldest = oldest;
        missing.diagnostics.pose_newest = newest;
      }
      missing.diagnostics.pose_history_gap_limit = pose_history_max_gap_sec_;
      missing.diagnostics.pose_source = last_visual_pose_source_;
      missing.diagnostics.imu_lookup = imu_lookup;
      if (opt_.use_imu_propagation && future_pose_buffer_.posteriorStamp() >= 0.0) {
        missing.diagnostics.pose_newest_propagated = future_pose_buffer_.newestStamp();
      }
      if (!std::isnan(last_visual_queue_wait_ms_)) {
        missing.diagnostics.image_queue_wait_ms = last_visual_queue_wait_ms_;
      }
      missing.diagnostics.image_process_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - t_start).count();
      missing.diagnostics.gate_reason = pose_reject_reason.empty()
          ? "pose_nonfinite" : pose_reject_reason;
      if (factor_cb) factor_cb(missing);
      if (sync_worker_active_) {
        finishSyncVisualCommit(sync_worker_token_, false, &missing,
                               pose_reject_reason.empty() ? "pose-not-ok"
                                                          : pose_reject_reason);
        sync_worker_active_ = false;
      }
    }
    char pose_msg[320];
    std::snprintf(pose_msg, sizeof(pose_msg),
                  "视觉帧缺少有效曝光时刻位姿: image=%.6f exposure=%.6f "
                  "pose_range=[%.6f, %.6f] last_odom=%.6f pose_ok=%d finite=%d "
                  "gap_limit=%.3f，跳过深度关联与更新",
                  stamp, t_capture, oldest, newest, last_odom_stamp_,
                  pose_ok ? 1 : 0, T_wl_img.allFinite() ? 1 : 0,
                  pose_history_max_gap_sec_);
    logThrottled("visual_pose_missing", 2000, LogLevel::kWarn, pose_msg);
    if (opt_.navigation_safety.enable) {
      navigation_safety_->noteSolveFailure(pose_stamp, pose_reject_reason);
    }
    discardPendingCorrection();
    return;
  }
  // 相机与雷达硬件同步，输出按图像采集时刻打戳。
  // T_wl_solve 是本帧残差、深度关联和 dx 的共同基准：普通模式保留已有
  // pose_offset_，reinject 使用按时刻查询的绝对修正，inject 则使用当前
  // LIO（ESKF 已携带历史修正）。T_wl_img 始终是原始 LIO，用于保存绝对修正。
  // reinject 模式：视觉残差/深度关联必须与 local_map_（原始 LIO 世界系）同一坐标系，
  // 因此始终以原始 LIO 位姿为求解基准，dx 就是相对原始 LIO 的小幅绝对修正，
  // 不再把上一帧修正叠进线性化点（那会形成无锚定的绝对偏移累积）。
  Eigen::Matrix4d T_wl_solve = T_wl_img;
  if (!sync_worker_active_) {
    if (!opt_.eskf_passive_pose && !opt_.reinject &&
        !opt_.eskf_inject_enabled && !opt_.external_pose_baseline) {
      T_wl_solve = pose_offset_ * T_wl_img;
    }
  }
  const Eigen::Matrix4d T_wl_base = T_wl_img;
  Eigen::Matrix4d T_wc = T_wl_solve * T_lc_;

  // 3) 深度关联
  depth_assoc_->setLocalMap(local_map_);
  depth_assoc_->setSweep(sweep_);
  std::vector<FeatureDepth> depths =
      depth_assoc_->associate(track.tracked, T_wc, true, pose_stamp);
  const auto t_depth = std::chrono::steady_clock::now();

  if (opt_.dynamic_filter.enable && std::isfinite(pose_stamp)) {
    std::unordered_map<int, FeatureWorldHistory> next;
    next.reserve(feature_world_history_.size() + depths.size());
    for (auto& depth : depths) {
      if (!depth.valid || !depth.xyz_world.allFinite()) continue;
      bool keep = true;
      const auto it = feature_world_history_.find(depth.id);
      if (it != feature_world_history_.end()) {
        const double dt = pose_stamp - it->second.stamp;
        if (dt >= opt_.dynamic_filter.min_dt_sec &&
            dt <= opt_.dynamic_filter.max_keep_sec) {
          const double speed =
              (depth.xyz_world - it->second.p_world).norm() / dt;
          if (speed > opt_.dynamic_filter.max_speed_mps) keep = false;
        }
      }
      if (keep) {
        next[depth.id] = FeatureWorldHistory{pose_stamp, depth.xyz_world};
      } else {
        depth.valid = false;
      }
    }
    feature_world_history_.swap(next);
  }

  // 3.02) 稀疏体素 patch 特征地图：先匹配已有条目，再从本帧 KLT+深度写入新条目。
  // 插入延后到本帧求解完成，使 E19 开关可以按当帧最终修正位姿锚定新条目。
  // diagnostic=true 时只写诊断统计，不改变任何估计状态。
  struct PendingPatchInsert {
    int feature_id{0};
    Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
    float u{0.0F};
    float v{0.0F};
    cv::Mat gray;
    bool has_normal{false};
    Eigen::Vector3d normal_world{Eigen::Vector3d::Zero()};
  };
  std::vector<PendingPatchInsert> pending_patch_inserts;
  std::vector<VoxelPatchMatch> voxel_patch_matches;
  VoxelPatchMap::MatchStats vp_stats;
  VoxelPatchMap::InsertStats vp_insert;
  double vp_insert_ms = 0.0;
  VoxelPoseRefineResult vp_pose_refine;
  double vp_pose_refine_ms = 0.0;
  bool voxel_patch_frame_ran = false;
  if (voxel_patch_map_) {
    voxel_patch_frame_ran = true;
    ++voxel_patch_frame_index_;
    voxel_patch_matches = voxel_patch_map_->match(
        track.gray, T_wc, intrinsics_.fx, intrinsics_.fy, intrinsics_.cx,
        intrinsics_.cy, &vp_stats, pose_stamp);
    if (opt_.voxel_patch_pose_refine_enable) {
      const auto t_ref = std::chrono::steady_clock::now();
      vp_pose_refine = refinePoseWithVoxelPatches(
          voxel_patch_matches, T_wl_solve, T_lc_, intrinsics_.fx,
          intrinsics_.fy, intrinsics_.cx, intrinsics_.cy, intrinsics_.width,
          intrinsics_.height, opt_.voxel_patch_pose_refine);
      vp_pose_refine_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_ref)
                              .count();
    }
    voxel_patch_map_->noteMatches(voxel_patch_matches, pose_stamp);
    pending_patch_inserts.reserve(track.tracked.size());
    std::unordered_map<int, const FeatureDepth*> depth_by_id;
    depth_by_id.reserve(depths.size() * 2 + 1);
    for (const auto& depth : depths) depth_by_id[depth.id] = &depth;
    for (const auto& feature : track.tracked) {
      if (feature.track_age < opt_.voxel_patch.min_track_age) continue;
      const auto dit = depth_by_id.find(feature.id);
      if (dit == depth_by_id.end() || dit->second == nullptr ||
          !dit->second->valid ||
          !dit->second->xyz_world.allFinite()) {
        ++vp_insert.rejected_invalid;
        continue;
      }
      pending_patch_inserts.push_back(PendingPatchInsert{
          feature.id, dit->second->xyz_world, feature.u, feature.v, track.gray,
          dit->second->has_normal, dit->second->normal_world});
    }
  }

  if (opt_.window_ba.enabled) {
    std::unordered_map<int, const FeatureDepth*> depth_by_id;
    depth_by_id.reserve(depths.size() * 2 + 1);
    for (const auto& depth : depths) depth_by_id[depth.id] = &depth;
    std::vector<WindowSeed> seeds;
    seeds.reserve(track.tracked.size());
    for (const auto& feature : track.tracked) {
      WindowSeed seed;
      seed.klt_id = feature.id;
      seed.u = feature.u;
      seed.v = feature.v;
      const auto dit = depth_by_id.find(feature.id);
      if (dit != depth_by_id.end() && dit->second != nullptr &&
          dit->second->valid && dit->second->xyz_world.allFinite() &&
          dit->second->source != "recent_anchor") {
        const Eigen::Vector4d p_c = T_wc.inverse() *
            Eigen::Vector4d(dit->second->xyz_world.x(), dit->second->xyz_world.y(),
                            dit->second->xyz_world.z(), 1.0);
        if (p_c.z() > 0.1) {
          const double pu = intrinsics_.fx * p_c.x() / p_c.z() + intrinsics_.cx;
          const double pv = intrinsics_.fy * p_c.y() / p_c.z() + intrinsics_.cy;
          const double reproj = std::hypot(pu - feature.u, pv - feature.v);
          if (reproj <= 8.0) {
            seed.has_lidar_point = true;
            seed.p_world = dit->second->xyz_world;
          }
        }
      }
      seeds.push_back(seed);
    }
    WindowFrame window_frame;
    window_frame.stamp = pose_stamp;
    window_frame.gray = track.gray.clone();
    window_frame.T_wc_lio = T_wc;
    window_frame.T_wc_estimate = T_wc;
    Eigen::Matrix3d K;
    K << intrinsics_.fx, 0.0, intrinsics_.cx,
         0.0, intrinsics_.fy, intrinsics_.cy,
         0.0, 0.0, 1.0;
    Eigen::Matrix4d T_wc_window = T_wc;
    const auto window_stats = window_ba_->process(window_frame, seeds, K, T_wc_window);
    if (opt_.window_ba_apply_correction && window_stats.solved &&
        T_wc_window.allFinite() &&
        window_stats.final_rmse_px <= window_stats.initial_rmse_px + 0.05) {
      const Eigen::Matrix4d T_wl_window = T_wc_window * T_lc_.inverse();
      const Eigen::Matrix4d T_delta = T_wl_window * T_wl_solve.inverse();
      const Eigen::Matrix4d T_delta_clamped = clampCorrection(
          T_delta, opt_.window_ba_max_apply_trans_m,
          opt_.window_ba_max_apply_rot_deg * M_PI / 180.0);
      T_wl_solve = T_delta_clamped * T_wl_solve;
      T_wc = T_wl_solve * T_lc_;
    }
    if (window_ba_file_.is_open()) {
      std::string message = window_stats.message;
      std::replace(message.begin(), message.end(), ',', ' ');
      window_ba_file_ << std::setprecision(17) << pose_stamp << ','
          << window_stats.frames << ',' << window_stats.current_candidates << ','
          << window_stats.current_detected << ',' << window_stats.pairwise_matches << ','
          << window_stats.feature_associations << ',' << window_stats.tracks << ','
          << window_stats.tracks_with_current_and_history << ','
          << window_stats.observations << ',' << window_stats.lidar_initialized << ','
          << window_stats.triangulated << ',' << window_stats.optimized_points << ','
          << window_stats.accepted_observations << ',' << window_stats.holdout_observations << ','
          << window_stats.observation_holdout_count << ','
          << window_stats.track_holdout_observations << ',' << window_stats.track_holdout_tracks << ','
          << window_stats.rejected_reproj << ',' << (window_stats.solved ? 1 : 0) << ','
          << window_stats.iterations << ',' << window_stats.match_ms << ','
          << window_stats.triangulate_ms << ',' << window_stats.optimize_ms << ','
          << window_stats.initial_rmse_px << ',' << window_stats.initial_current_rmse_px << ','
          << window_stats.initial_history_rmse_px << ','
          << window_stats.initial_accepted_rmse_px << ','
          << window_stats.initial_holdout_rmse_px << ','
          << window_stats.initial_track_holdout_rmse_px << ','
          << window_stats.final_rmse_px << ',' << window_stats.final_holdout_rmse_px << ','
          << window_stats.final_track_holdout_rmse_px << ','
          << window_stats.current_prior_shift_rot_deg << ','
          << window_stats.current_prior_shift_trans_m << ','
          << window_stats.max_history_prior_shift_rot_deg << ','
          << window_stats.max_history_prior_shift_trans_m << ','
          << T_wc_window(0, 3) << ',' << T_wc_window(1, 3) << ','
          << T_wc_window(2, 3) << ',' << message << '\n';
      window_ba_file_.flush();
    }
  }
  double degen_severity = 0.0;
  Eigen::Vector3d degen_dir = Eigen::Vector3d::Zero();
  const bool degen_signature_valid =
      degeneracySignature(degen_severity, degen_dir);
  if (!degen_signature_valid && !degen_stale_warned_) {
    degen_stale_warned_ = true;
    log(LogLevel::kWarn,
        "未收到退化签名（超时 " + std::to_string(opt_.degen_timeout) +
            "s）：退化门控将恒不触发。请给 Super-LIO 开启 "
            "lio.observe.degeneracy_detect_en 且 degen_trans_only=1。");
  }

  double anchor_mismatch_fraction = 0.0;
  int anchor_trusted_existing = 0;

  // 3.05) Optional persistent feature-ID anchors. This first integration
  // maintains state/provenance only; current reprojection blocks still use the
  // original depths until anchor replacement is explicitly validated.
  if (persistent_anchor_) {
    ++anchor_frame_index_;
    int mismatch_count = 0;
    std::vector<double> errors;
    std::unordered_map<int, double> anchor_errors;
    std::unordered_map<int, const FeatureDepth*> depth_by_id;
    for (const auto& d : depths) depth_by_id[d.id] = &d;
    errors.reserve(depths.size());
    for (const auto& f : track.tracked) {
      auto dit = depth_by_id.find(f.id);
      if (dit == depth_by_id.end() || !dit->second->valid) continue;
      const auto* it = dit->second;
      const Eigen::Vector4d pc = T_wc.inverse() *
          Eigen::Vector4d(it->xyz_world.x(), it->xyz_world.y(), it->xyz_world.z(), 1.0);
      if (pc.z() <= 0.2) continue;
      Eigen::Vector3d p_use = it->xyz_world;
      const auto* existing = persistent_anchor_->get(f.id);
      if (existing) {
        p_use = existing->p_world;
        if (existing->quality != PersistentVisualAnchor::Quality::kPending) {
          ++anchor_trusted_existing;
        }
      } else {
        // Do not create historical anchors from gross raw-depth outliers.
        const double u0 = intrinsics_.fx*pc.x()/pc.z()+intrinsics_.cx;
        const double v0 = intrinsics_.fy*pc.y()/pc.z()+intrinsics_.cy;
        if (std::hypot(u0-f.u, v0-f.v) > opt_.reproj.max_pixel_error) continue;
      }
      const Eigen::Vector4d pca = T_wc.inverse() *
          Eigen::Vector4d(p_use.x(), p_use.y(), p_use.z(), 1.0);
      if (pca.z() > 0.2) {
        const double ua = intrinsics_.fx*pca.x()/pca.z()+intrinsics_.cx;
        const double va = intrinsics_.fy*pca.y()/pca.z()+intrinsics_.cy;
        const double ea = std::hypot(ua-f.u, va-f.v);
        if (std::isfinite(ea)) {
          anchor_errors[f.id] = ea;
          if (existing->quality != PersistentVisualAnchor::Quality::kPending) {
            errors.push_back(ea);
            if (ea > opt_.anchor.warn_pixel_error) ++mismatch_count;
          }
        }
      }
    }
    anchor_mismatch_fraction = anchor_trusted_existing >= 10 && !errors.empty() ?
        static_cast<double>(mismatch_count)/static_cast<double>(errors.size()) : 0.0;
    persistent_anchor_->setGlobalMismatchFraction(anchor_mismatch_fraction);
    for (const auto& f : track.tracked) {
      auto dit = depth_by_id.find(f.id);
      if (dit == depth_by_id.end() || !dit->second->valid) continue;
      const auto* it = dit->second;
      const Eigen::Vector4d pc = T_wc.inverse() *
          Eigen::Vector4d(it->xyz_world.x(), it->xyz_world.y(), it->xyz_world.z(), 1.0);
      if (pc.z() <= 0.2) continue;
      const auto eit = anchor_errors.find(f.id);
      if (eit == anchor_errors.end()) continue;
      const double e = eit->second;
      PersistentVisualAnchor::Observation ao;
      ao.feature_id = f.id;
      ao.stamp = pose_stamp;
      ao.p_world = it->xyz_world;
      ao.pixel_error = e;
      ao.valid = std::isfinite(e);
      ao.lidar_degraded = degen_severity > 0.3;
      ao.source = it->source == "local_map"
          ? PersistentVisualAnchor::Source::kCurrentLidarMap
          : PersistentVisualAnchor::Source::kHistorical;
      ao.allow_geometry_update = false;
      const double current_depth_error =
          std::hypot(intrinsics_.fx*pc.x()/pc.z()+intrinsics_.cx-f.u,
                     intrinsics_.fy*pc.y()/pc.z()+intrinsics_.cy-f.v);
      ao.current_depth_error = current_depth_error;
      if (const auto* existing = persistent_anchor_->get(f.id)) {
        ao.p_world = existing->p_world;
      }
      const auto ar = persistent_anchor_->observe(ao);
      if (anchor_trace_file_.is_open()) {
        if (!anchor_trace_header_written_) {
          anchor_trace_file_ << "frame,stamp,feature_id,accepted,usable,created,isolated_now,"
              "recovered,quality,source,pixel_error,age_s,variance_scale,x,y,z,"
              "cov_xx,cov_yy,cov_zz,global_mismatch_fraction,current_depth_error\n";
          anchor_trace_header_written_ = true;
        }
        anchor_trace_file_ << anchor_frame_index_ << ',' << pose_stamp << ',' << f.id
            << ',' << ar.accepted << ',' << ar.usable << ',' << ar.created
            << ',' << ar.isolated_now << ',' << ar.recovered
            << ',' << static_cast<int>(ar.quality) << ',' << static_cast<int>(ao.source)
            << ',' << e << ',' << ar.age_s << ',' << ar.variance_scale << ','
            << ar.p_world.x() << ',' << ar.p_world.y() << ',' << ar.p_world.z() << ','
            << ar.covariance(0,0) << ',' << ar.covariance(1,1) << ','
            << ar.covariance(2,2) << ',' << anchor_mismatch_fraction << ','
            << current_depth_error << '\n';
      }
    }
    persistent_anchor_->prune(pose_stamp);
    if (anchor_trace_file_.is_open()) anchor_trace_file_.flush();
  }

  // 3.1) 纹理专用相机位姿：独立缓存，仅供着色；不改变 T_wc/T_wl 定位链路。
  if (opt_.texture_refine && !opt_.color_use_factor_pose) {
    const Eigen::Matrix4d T_wc_tex =
        refineTexturePose(track.tracked, depths, T_wc, pose_stamp);
    handleCamOdom(T_wc_tex * T_lc_.inverse(), pose_stamp);
  }

  // 4) 重投影约束 -> 6x6 法方程
  ReprojectionBuildStats reproj_stats;
  // 诊断模式下 voxel patch 只统计、不进入法方程；关闭诊断时才并入。
  std::vector<FeatureObs> voxel_reproj_features;
  std::vector<FeatureDepth> voxel_reproj_depths;
  const std::vector<FeatureObs>* reproj_features = &track.tracked;
  const std::vector<FeatureDepth>* reproj_depths = &depths;
  if (voxel_patch_map_ && !opt_.voxel_patch_diagnostic &&
      !voxel_patch_matches.empty()) {
    constexpr int kVoxelPatchFeatureIdBase = 1000000;
    voxel_reproj_features = track.tracked;
    voxel_reproj_depths = depths;
    voxel_reproj_features.reserve(track.tracked.size() +
                                  voxel_patch_matches.size());
    voxel_reproj_depths.reserve(depths.size() + voxel_patch_matches.size());
    const Eigen::Matrix4d T_cw = T_wc.inverse();
    for (const auto& m : voxel_patch_matches) {
      FeatureObs feature;
      feature.id = kVoxelPatchFeatureIdBase + m.id;
      feature.u = m.u;
      feature.v = m.v;
      feature.level = 0;
      feature.stamp = pose_stamp;
      feature.track_age = 1;
      voxel_reproj_features.push_back(feature);
      FeatureDepth depth;
      depth.id = feature.id;
      depth.xyz_world = m.p_world;
      depth.depth = (T_cw.block<3, 3>(0, 0) * m.p_world +
                     T_cw.block<3, 1>(0, 3)).z();
      depth.valid = depth.depth > 0.0;
      depth.source = "voxel_patch";
      voxel_reproj_depths.push_back(depth);
    }
    reproj_features = &voxel_reproj_features;
    reproj_depths = &voxel_reproj_depths;
  }
  const auto blocks =
      reproj_->build(*reproj_features, *reproj_depths, T_wc, &reproj_stats);
  const bool nav_active = opt_.navigation_safety.enable;
  const bool reserve_injection_holdout =
      opt_.eskf_independent_holdout && !nav_active;
  std::vector<VisualResidualBlock> solve_blocks;
  std::vector<VisualResidualBlock> holdout_blocks;
  if (nav_active || reserve_injection_holdout) {
    // Deterministic feature-space holdout. Only the safety-enabled experimental
    // path changes the normal H/b composition; legacy A0 uses every block.
    solve_blocks.reserve(blocks.size());
    holdout_blocks.reserve(blocks.size() / opt_.navigation_safety.holdout_stride + 1);
    for (std::size_t i = 0; i < blocks.size(); ++i) {
      if ((i % static_cast<std::size_t>(opt_.navigation_safety.holdout_stride)) == 0) {
        holdout_blocks.push_back(blocks[i]);
      } else {
        solve_blocks.push_back(blocks[i]);
      }
    }
  }
  const auto& blocks_for_update =
      (nav_active || reserve_injection_holdout) ? solve_blocks : blocks;
  Eigen::MatrixXd H;
  Eigen::VectorXd b;
  double cost = 0.0;
  reproj_->accumulate(blocks_for_update, H, b, cost);
  const auto t_reproj = std::chrono::steady_clock::now();

  // 5) 退化门控（签名已在可选锚点维护前读取）
  GateInputs inputs;
  inputs.lidar_degeneracy = degen_severity;
  inputs.tracked_features = static_cast<int>(track.tracked.size());

  // 5.1) 特征空间散布度
  double spread = 0.0;
  if (track.tracked.size() >= 2) {
    double mean_u = 0.0;
    double mean_v = 0.0;
    for (const auto& f : track.tracked) {
      mean_u += f.u;
      mean_v += f.v;
    }
    const double inv_n = 1.0 / static_cast<double>(track.tracked.size());
    mean_u *= inv_n;
    mean_v *= inv_n;
    double var_u = 0.0;
    double var_v = 0.0;
    for (const auto& f : track.tracked) {
      var_u += (f.u - mean_u) * (f.u - mean_u);
      var_v += (f.v - mean_v) * (f.v - mean_v);
    }
    const double w = std::max(1, intrinsics_.width);
    const double h = std::max(1, intrinsics_.height);
    spread = 0.5 * (std::sqrt(var_u * inv_n) / w + std::sqrt(var_v * inv_n) / h);
  }
  inputs.spatial_spread = spread;
  inputs.motion_observability =
      std::min(1.0, spread / std::max(1e-6, opt_.gate.min_spread));

  // 5.2) 重投影残差 RMS（像素），并分解"系统性偏差 ⊥ 随机噪声"。
  double sum_sq = 0.0;
  int valid_blocks = 0;
  double sum_du = 0.0;
  double sum_dv = 0.0;
  for (const auto& block : blocks) {
    if (block.valid) {
      sum_sq += block.residual.squaredNorm();
      sum_du += block.residual.x();
      sum_dv += block.residual.y();
      ++valid_blocks;
    }
  }
  double bias_px = 0.0;
  inputs.reprojection_rmse =
      valid_blocks > 0 ? std::sqrt(sum_sq / static_cast<double>(valid_blocks)) : 0.0;
  if (valid_blocks > 0) {
    const double inv_n = 1.0 / static_cast<double>(valid_blocks);
    bias_px = std::hypot(sum_du * inv_n, sum_dv * inv_n);
  }

  // 5.3) 雅可比条件数（必须在无量纲矩阵上算）
  if (H.rows() == 6 && H.cols() == 6) {
    const double s_rot = std::max(1e-9, opt_.update.prior_rot_sigma);
    const double s_pos = std::max(1e-9, opt_.update.prior_pos_sigma);
    Eigen::Matrix<double, 6, 1> s;
    s << s_rot, s_rot, s_rot, s_pos, s_pos, s_pos;
    const Eigen::MatrixXd h_norm = (s.asDiagonal() * H * s.asDiagonal()).eval();
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(h_norm);
    if (solver.info() == Eigen::Success) {
      const double lmax = std::max(1e-12, solver.eigenvalues()(5));
      const double lmin = std::max(1e-12, solver.eigenvalues()(0));
      inputs.jacobian_condition = lmax / lmin;
    }
  }
  GateDecision decision = gate_->evaluate(inputs);
  const bool original_gate_allows =
      decision.mode == VisualMode::kAssistUpdate ||
      decision.mode == VisualMode::kHighWeightUpdate;
  NavigationPreDecision nav_pre;
  nav_pre.state = navigation_safety_->state();
  nav_pre.solve_allowed = true;
  nav_pre.apply_allowed = true;
  const bool quality_ok = valid_blocks >= std::max(1, opt_.reproj.min_constraints) &&
      track.tracked.size() >= static_cast<std::size_t>(opt_.gate.min_tracked_features) &&
      std::isfinite(inputs.reprojection_rmse) &&
      inputs.reprojection_rmse <= opt_.gate.max_reprojection_rmse &&
      decision.mode != VisualMode::kRejected;
  nav_pre = navigation_safety_->beginVisualFrame(NavigationFrameInput{
      pose_stamp, quality_ok, degen_severity > 0.3,
      original_gate_allows, anchor_mismatch_fraction, anchor_trusted_existing,
      decision.reason});
  if (nav_pre.entered_fallback) {
    discardPendingCorrection();
    log(LogLevel::kWarn, std::string("[NavSafety] enter fallback: ") +
        nav_pre.reason);
  }
  if (!nav_pre.solve_allowed) {
    decision.visual_weight = 0.0;
    decision.mode = VisualMode::kRejected;
  } else if (nav_pre.verification_only) {
    // Solve on the training blocks for held-out evaluation, but do not let
    // the ordinary gate accept or publish the candidate.
    decision.visual_weight = std::max(decision.visual_weight, 1e-6);
  }
  // Recovery ramp is applied once, to the solved dx in limitCorrection().
  // Do not also scale decision.visual_weight here: that would change the
  // regularized solution and apply the ramp twice.
  stat_visual_constraints_.fetch_add(static_cast<std::size_t>(valid_blocks),
                                     std::memory_order_relaxed);
  const auto t_gate = std::chrono::steady_clock::now();

  // 6) 视觉更新
  VisualUpdateInput update_input;
  update_input.H = H;
  update_input.b = b;
  update_input.cost = cost;
  update_input.valid_constraints = valid_blocks;
  update_input.min_constraints = opt_.reproj.min_constraints;
  const int attempted = static_cast<int>(track.tracked.size()) + track.rejected_fb;
  const double inlier_ratio =
      attempted > 0 ? std::min(1.0, static_cast<double>(track.tracked.size()) / attempted)
                    : 0.0;
  update_input.quality =
      std::clamp(0.5 * inlier_ratio + 0.5 / (1.0 + inputs.reprojection_rmse), 0.0, 1.0);
  update_input.degen_dir_w = degen_dir;
  update_input.degen_severity = degen_severity;

  // 6.1) 组合适配快照：只在注册回调时组装。几何基准与 reproj_->build 完全
  //      相同；block 已按 feature id 配对深度并通过重投影门限，不能再按
  //      depths/features 的数组下标拼接 point_w 与 uv。
  FactorCallback factor_cb;
  {
    std::lock_guard<std::mutex> lk(cb_mutex_);
    factor_cb = factor_cb_;
  }
  FactorSnapshot snapshot;
  if (factor_cb || sync_worker_active_) {
    snapshot = superlivo_a::combo::makeFactorSnapshot(
        stamp, pose_stamp, ++factor_snapshot_sequence_, update_input.quality,
        T_wl_base, T_wl_solve, T_lc_, intrinsics_.fx, intrinsics_.fy,
        intrinsics_.cx, intrinsics_.cy, track.tracked, depths, blocks);
    auto& diag = snapshot.diagnostics;
    diag.pose_ok = 1;
    diag.pose_clamped = pose_clamped ? 1 : 0;
    diag.pose_source = last_visual_pose_source_;
    diag.imu_lookup = imu_lookup;
    if (opt_.use_imu_propagation && future_pose_buffer_.posteriorStamp() >= 0.0) {
      diag.pose_newest_propagated = future_pose_buffer_.newestStamp();
    }
    if (!std::isnan(last_visual_queue_wait_ms_)) {
      diag.image_queue_wait_ms = last_visual_queue_wait_ms_;
    }
    diag.pose_history_gap_limit = pose_history_max_gap_sec_;
    diag.tracked = static_cast<int>(track.tracked.size());
    diag.detected = track.detected;
    diag.klt_rejected_fb = track.rejected_fb;
    std::unordered_map<int, const FeatureObs*> grid_features;
    grid_features.reserve(track.tracked.size() * 2 + 1);
    for (const auto& f : track.tracked) grid_features[f.id] = &f;
    auto grid_stats = [&](const std::vector<VisualResidualBlock>& blocks) {
      constexpr int kGrid = 4;
      int bins[kGrid * kGrid] = {};
      int total = 0;
      for (const auto& block : blocks) {
        if (!block.valid) continue;
        const auto it = grid_features.find(block.id);
        if (it == grid_features.end()) continue;
        const double fu = std::clamp(static_cast<double>(it->second->u) /
                                         std::max(1, intrinsics_.width),
                                     0.0, 0.999999);
        const double fv = std::clamp(static_cast<double>(it->second->v) /
                                         std::max(1, intrinsics_.height),
                                     0.0, 0.999999);
        const int iu = std::min(kGrid - 1, static_cast<int>(fu * kGrid));
        const int iv = std::min(kGrid - 1, static_cast<int>(fv * kGrid));
        ++bins[iv * kGrid + iu];
        ++total;
      }
      int occupied = 0;
      int maximum = 0;
      double entropy = 0.0;
      for (int count : bins) {
        if (count <= 0) continue;
        ++occupied;
        maximum = std::max(maximum, count);
        const double p = static_cast<double>(count) / total;
        entropy -= p * std::log(p);
      }
      return std::array<double, 3>{
          static_cast<double>(occupied),
          total > 0 ? static_cast<double>(maximum) / total
                    : std::numeric_limits<double>::quiet_NaN(),
          total > 0 ? entropy / std::log(static_cast<double>(kGrid * kGrid))
                    : std::numeric_limits<double>::quiet_NaN()};
    };
    const auto holdout_grid = grid_stats(holdout_blocks);
    const auto solve_grid = grid_stats(solve_blocks);
    diag.holdout_grid_cells = static_cast<int>(holdout_grid[0]);
    diag.holdout_grid_max_frac = holdout_grid[1];
    diag.holdout_grid_entropy = holdout_grid[2];
    diag.solve_grid_cells = static_cast<int>(solve_grid[0]);
    diag.depth_valid = 0;
    diag.depth_local_map = 0;
    diag.depth_sweep = 0;
    diag.depth_recent_anchor = 0;
    for (const auto& depth : depths) {
      if (!depth.valid) continue;
      ++diag.depth_valid;
      if (depth.source == "local_map") ++diag.depth_local_map;
      if (depth.source == "sweep") ++diag.depth_sweep;
      if (depth.source == "recent_anchor") ++diag.depth_recent_anchor;
    }
    diag.reprojection_candidates = reproj_stats.blocks_before_min_constraints;
    diag.reprojection_rejected_pixel = reproj_stats.pixel_outliers;
    diag.reprojection_blocks = reproj_stats.returned_blocks;
    diag.depth_missing = reproj_stats.depth_missing;
    diag.behind_camera = reproj_stats.behind_camera;
    diag.pixel_outlier_local_map = reproj_stats.pixel_outliers_local_map;
    diag.pixel_outlier_sweep = reproj_stats.pixel_outliers_sweep;
    diag.pixel_outlier_recent_anchor = reproj_stats.pixel_outliers_recent_anchor;
    diag.local_map_queries = static_cast<int>(depths.size());
    diag.sweep_queries = 0;
    diag.recent_lookups = 0;
    diag.candidates_local_map = 0;
    diag.candidates_sweep = 0;
    diag.consistency_rejected_local_map = 0;
    diag.consistency_rejected_sweep = 0;
    diag.recent_cache_miss = 0;
    diag.recent_stale = 0;
    diag.recent_out_of_depth = 0;
    diag.depth_association_frame = depth_assoc_->currentFrame();
    std::vector<double> recent_ages;
    std::vector<double> recent_frames;
    std::vector<double> recent_stamps;
    std::vector<double> recent_age_s;
    for (const auto& depth : depths) {
      if (depth.candidates_local_map >= 0) {
        diag.candidates_local_map += depth.candidates_local_map;
        diag.consistency_rejected_local_map +=
            std::max(0, depth.consistency_rejected_local_map);
      }
      if (depth.candidates_sweep >= 0) {
        ++diag.sweep_queries;
        diag.candidates_sweep += depth.candidates_sweep;
        diag.consistency_rejected_sweep += std::max(0, depth.consistency_rejected_sweep);
      }
      if (depth.recent_lookup > 0) {
        ++diag.recent_lookups;
        diag.recent_cache_miss += std::max(0, depth.recent_cache_miss);
        diag.recent_stale += std::max(0, depth.recent_stale);
        diag.recent_out_of_depth += std::max(0, depth.recent_out_of_depth);
      }
      if (depth.source == "recent_anchor" && depth.anchor_age_frames >= 0) {
        recent_ages.push_back(static_cast<double>(depth.anchor_age_frames));
        recent_frames.push_back(static_cast<double>(depth.anchor_frame));
        if (std::isfinite(depth.anchor_exposure_stamp)) {
          recent_stamps.push_back(depth.anchor_exposure_stamp);
        }
        if (std::isfinite(depth.anchor_age_s)) {
          recent_age_s.push_back(depth.anchor_age_s);
        }
      }
    }
    if (!recent_ages.empty()) {
      const std::size_t mid = recent_ages.size() / 2;
      std::nth_element(recent_ages.begin(), recent_ages.begin() + mid, recent_ages.end());
      diag.anchor_age_median_recent = recent_ages[mid];
      std::nth_element(recent_frames.begin(), recent_frames.begin() + mid,
                       recent_frames.end());
      diag.anchor_frame_median_recent = recent_frames[mid];
    }
    if (!recent_stamps.empty()) {
      const std::size_t mid = recent_stamps.size() / 2;
      std::nth_element(recent_stamps.begin(), recent_stamps.begin() + mid,
                       recent_stamps.end());
      diag.anchor_exposure_stamp_median_recent = recent_stamps[mid];
    }
    if (!recent_age_s.empty()) {
      const std::size_t mid = recent_age_s.size() / 2;
      std::nth_element(recent_age_s.begin(), recent_age_s.begin() + mid,
                       recent_age_s.end());
      diag.anchor_age_s_median_recent = recent_age_s[mid];
    }
    diag.returned_blocks_local_map = reproj_stats.returned_blocks_local_map;
    diag.returned_blocks_sweep = reproj_stats.returned_blocks_sweep;
    diag.returned_blocks_recent_anchor = reproj_stats.returned_blocks_recent_anchor;
    diag.variance_samples_local_map = reproj_stats.variance_samples_local_map;
    diag.variance_samples_sweep = reproj_stats.variance_samples_sweep;
    diag.variance_samples_recent_anchor = reproj_stats.variance_samples_recent_anchor;
    if (reproj_stats.variance_samples_local_map > 0) {
      diag.variance_mean_local_map = reproj_stats.variance_sum_local_map /
                                     reproj_stats.variance_samples_local_map;
    }
    if (reproj_stats.variance_samples_sweep > 0) {
      diag.variance_mean_sweep =
          reproj_stats.variance_sum_sweep / reproj_stats.variance_samples_sweep;
    }
    if (reproj_stats.variance_samples_recent_anchor > 0) {
      diag.variance_mean_recent_anchor = reproj_stats.variance_sum_recent_anchor /
                                         reproj_stats.variance_samples_recent_anchor;
    }
    diag.lidar_normal_available = reproj_stats.lidar_normal_available;
    diag.lidar_covariance_available = reproj_stats.lidar_covariance_available;
    if (H.rows() == 6 && H.cols() == 6 && H.allFinite() && b.size() == 6 &&
        b.allFinite()) {
      diag.H_norm = H.norm();
      diag.b_norm = b.norm();
      Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(H);
      if (eig.info() == Eigen::Success && eig.eigenvalues().allFinite()) {
        diag.H_eig_min = eig.eigenvalues()(0);
        diag.H_eig_max = eig.eigenvalues()(5);
      }
      // Reuse the actual A update solver, including quality, directional
      // prior and post-prior damping. This remains read-only diagnostics;
      // min-constraint and max-dx acceptance are evaluated by apply() below.
      Eigen::VectorXd predicted_dx;
      if (VisualUpdate::solveRegularized6D(update_input, decision.visual_weight,
                                           opt_.update, &predicted_dx)) {
        diag.predicted_dx_rot = predicted_dx.head<3>().norm();
        diag.predicted_dx_pos = predicted_dx.tail<3>().norm();
      }
    }
    diag.gate_mode = static_cast<int>(decision.mode);
    diag.gate_reason = decision.reason;
    diag.gate_weight = decision.visual_weight;
    diag.spread = inputs.spatial_spread;
    diag.rmse = inputs.reprojection_rmse;
    diag.bias_px = bias_px;
    diag.condition = inputs.jacobian_condition;
    diag.degeneracy = degen_severity;
    if (!opt_.factor_snapshot_after_update) {
      // Legacy standalone A callback has no update result; -1 means not run
      // at callback time rather than a synthetic rejection.
      factor_cb(snapshot);
    }
  }

  VisualUpdateOutput output = visual_update_->apply(update_input, decision);
  NavigationHoldoutMetrics holdout;
  NavigationCorrectionLimit nav_limit;
  bool nav_cumulative_ok = true;
  double nav_cum_rot = 0.0;
  double nav_cum_pos = 0.0;
  std::string nav_reason = nav_pre.reason;
  if (nav_active) {
    if (output.accepted && nav_pre.verification_only) {
      holdout = evaluateNavigationHoldout(holdout_blocks, output.dx,
                                          opt_.navigation_safety);
      if (holdout.passed) {
        navigation_safety_->noteRecoveryEvidence(pose_stamp);
      } else {
        navigation_safety_->rejectCandidate(pose_stamp,
                                             "holdout:" + holdout.reason);
      }
      nav_reason = "holdout:" + holdout.reason;
      output.accepted = false;
    } else if (output.accepted && nav_pre.apply_allowed) {
      nav_limit = navigation_safety_->limitCorrection(output.dx, pose_stamp);
      if (nav_limit.rejected) {
        output.accepted = false;
        nav_reason = nav_limit.reason;
        navigation_safety_->rejectCandidate(pose_stamp, nav_limit.reason);
      } else {
        output.dx = nav_limit.dx;
      }
    } else if (!output.accepted) {
      nav_reason = "visual-update-rejected";
    }
  }
  const auto t_update = std::chrono::steady_clock::now();

  // 7) 若接受：在同一个求解基准 T_wl_solve 上施加 dx；未接受时保留该基准，
  //    不能把已有修正丢掉后跳回原始 LIO。
  Eigen::Matrix4d T_wl_out = T_wl_solve;
  if (output.accepted && nav_active) {
    Eigen::Matrix4d T_candidate = applyLeftPerturbation(T_wc, output.dx) * T_lc_.inverse();
    nav_cumulative_ok = navigation_safety_->cumulativeWithinLimits(
        T_candidate, T_wl_base, &nav_cum_rot, &nav_cum_pos, &nav_reason);
    if (!nav_cumulative_ok) {
      output.accepted = false;
      navigation_safety_->rejectCandidate(pose_stamp, nav_reason);
    }
  }
  if (opt_.eskf_independent_holdout && !holdout_blocks.empty()) {
    holdout = evaluateNavigationHoldout(holdout_blocks, output.dx,
                                        opt_.navigation_safety);
    if (output.dx.size() == 6 && output.dx.allFinite()) {
      // Evaluate the same candidate at the actual nonlinear corrected pose.
      // This remains diagnostic-only: admission and output.dx stay unchanged.
      const Eigen::Matrix4d T_wc_geometric_after =
          applyLeftPerturbation(T_wc, output.dx);
      holdout = evaluateGeometricHoldout(
          holdout, holdout_blocks, track.tracked, depths, T_wc,
          T_wc_geometric_after, intrinsics_.fx, intrinsics_.fy,
          intrinsics_.cx, intrinsics_.cy);
    }
    // Independent holdout is admission evidence only.  It must not change the
    // legacy navigation state or the solved/applied dx here.
    nav_reason += ";injection-holdout:" + holdout.reason;
  }
  if (output.accepted) {
    stat_visual_accepted_.fetch_add(1, std::memory_order_relaxed);
    const Eigen::Matrix4d T_wc_corrected =
        applyLeftPerturbation(T_wc, output.dx);
    T_wl_out = T_wc_corrected * T_lc_.inverse();
    if (opt_.eskf_passive_pose) {
      // The target is still computed for gated admission, but no local pose
      // offset/cache/pending delta is applied below.
    }
    // 注入只传本次新增量 T_out*T_solve^-1；历史绝对修正已在 ESKF
    // 状态中，不能再次注入。T_delta 在 LiDAR/IMU 系下相同（T_wl=T_wb·T_bl）。
    if (!opt_.eskf_passive_pose &&
        (opt_.eskf_inject_enabled || opt_.pose_correction_export_enabled)) {
      std::lock_guard<std::mutex> lk(inject_mutex_);
      inject_delta_ = T_wl_out * T_wl_solve.inverse();
      inject_stamp_ = pose_stamp;
      inject_pending_ = true;
    }
    if (nav_active && !opt_.eskf_passive_pose)
      navigation_safety_->noteCorrectionApplied(pose_stamp);
    if (!opt_.eskf_passive_pose && opt_.reinject) {
      Eigen::Matrix4d delta = clampCorrection(
          T_wl_out * T_wl_base.inverse(), opt_.reinject_max_pos_m,
          opt_.reinject_max_rot_rad);
      T_wl_out = delta * T_wl_base;
      reinject_delta_ = delta;
      last_reinject_stamp_ = pose_stamp;
      rememberPoseCorrection(pose_stamp, delta);
      Eigen::Matrix4d T_own = T_wl_out;
      colorizer::PoseSample own{pose_stamp, T_own};
      if (!own_pose_cache_.empty() &&
          std::abs(own_pose_cache_.back().stamp - pose_stamp) < 1e-6) {
        own_pose_cache_.back() = own;
      } else {
        own_pose_cache_.push_back(own);
      }
      std::sort(own_pose_cache_.begin(), own_pose_cache_.end(),
                [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
      while (own_pose_cache_.size() > opt_.max_pose_samples) {
        own_pose_cache_.erase(own_pose_cache_.begin());
      }
    } else if (!opt_.eskf_passive_pose && !opt_.eskf_inject_enabled &&
               !opt_.external_pose_baseline) {
      // pose_offset_ 是相对原始 LIO 的绝对偏移，必须包含此前历史，
      // 不能只保存本次 dx（否则下一帧会丢掉旧偏移）。
      pose_offset_ = T_wl_out * T_wl_img.inverse();
    }
  }
  // 7.0) reinject 未接受帧：保持修正量连续，并按 τ 向原始 LIO 泄漏衰减，
  //      避免修正冻结在历史最大值或拒绝后突然跳回原始 LIO。
  if (!opt_.eskf_passive_pose && opt_.reinject && !output.accepted) {
    const double dt = last_reinject_stamp_ < 0.0
                          ? 0.0
                          : std::clamp(pose_stamp - last_reinject_stamp_, 0.0, 0.5);
    last_reinject_stamp_ = pose_stamp;
    const double tau = opt_.reinject_decay_tau_sec;
    const double scale = tau > 0.0 ? std::exp(-dt / tau) : 1.0;
    Eigen::Matrix4d delta = reinject_delta_;
    delta.block<3, 1>(0, 3) *= scale;
    delta.block<3, 3>(0, 0) =
        so3Exp(so3Log(delta.block<3, 3>(0, 0)) * scale);
    reinject_delta_ = delta;
    T_wl_out = delta * T_wl_base;
    rememberPoseCorrection(pose_stamp, delta);
    colorizer::PoseSample own{pose_stamp, T_wl_out};
    if (!own_pose_cache_.empty() &&
        std::abs(own_pose_cache_.back().stamp - pose_stamp) < 1e-6) {
      own_pose_cache_.back() = own;
    } else {
      own_pose_cache_.push_back(own);
    }
    std::sort(own_pose_cache_.begin(), own_pose_cache_.end(),
              [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
    while (own_pose_cache_.size() > opt_.max_pose_samples) {
      own_pose_cache_.erase(own_pose_cache_.begin());
    }
  }
  // 彩色/几何位姿：在 reinject 位姿基础上叠加 voxel patch 6DoF 精修
  // （只进颜色/几何缓存，不反馈 VIO/LIO 状态）。
  Eigen::Matrix4d T_wl_refined = T_wl_out;
  bool vp_refine_ok =
      opt_.voxel_patch_pose_refine_enable && vp_pose_refine.valid;
  if (vp_refine_ok) {
    const Eigen::Matrix4d T_ref = T_wl_solve * vp_pose_refine.delta;
    if (T_ref.allFinite()) {
      T_wl_refined = T_ref;
    } else {
      vp_refine_ok = false;
    }
  }
  Eigen::Matrix4d T_wl_color = T_wl_out;
  if (vp_refine_ok && !opt_.voxel_patch_pose_refine_anchor_only) {
    Eigen::Matrix4d delta_out = vp_pose_refine.delta;
    const double tau = opt_.voxel_patch_pose_refine_smooth_tau_sec;
    if (tau > 0.0) {
      const Eigen::Matrix3d R_new = delta_out.block<3, 3>(0, 0);
      const Eigen::Vector3d t_new = delta_out.block<3, 1>(0, 3);
      if (!refine_smooth_init_) {
        refine_smooth_R_ = R_new;
        refine_smooth_t_ = t_new;
        refine_smooth_init_ = true;
      } else {
        const double dt =
            refine_smooth_last_stamp_ >= 0.0
                ? std::max(0.0, pose_stamp - refine_smooth_last_stamp_)
                : 0.0;
        const double alpha = 1.0 - std::exp(-dt / tau);
        const Eigen::Quaterniond q_prev(refine_smooth_R_);
        const Eigen::Quaterniond q_new(R_new);
        const Eigen::Quaterniond q =
            q_prev.slerp(std::clamp(alpha, 0.0, 1.0), q_new).normalized();
        refine_smooth_R_ = q.toRotationMatrix();
        refine_smooth_t_ = (1.0 - alpha) * refine_smooth_t_ + alpha * t_new;
      }
      refine_smooth_last_stamp_ = pose_stamp;
      delta_out.block<3, 3>(0, 0) = refine_smooth_R_;
      delta_out.block<3, 1>(0, 3) = refine_smooth_t_;
    }
    const Eigen::Matrix4d T_color = T_wl_solve * delta_out;
    if (T_color.allFinite() && delta_out.allFinite()) {
      T_wl_color = T_color;
      rememberPoseCorrectionSample(color_refine_delta_cache_, pose_stamp,
                                   delta_out, opt_.max_pose_samples);
    }
  }
  if (voxel_patch_map_ && voxel_patch_frame_ran) {
    const auto t_vp_insert = std::chrono::steady_clock::now();
    Eigen::Matrix4d patch_anchor_delta = Eigen::Matrix4d::Identity();
    const Eigen::Matrix4d& T_wl_anchor = vp_refine_ok ? T_wl_refined : T_wl_out;
    if (opt_.voxel_patch_insert_use_refined_world) {
      const Eigen::Matrix4d delta = T_wl_anchor * T_wl_img.inverse();
      if (delta.allFinite()) patch_anchor_delta = delta;
    }
    for (const auto& pending : pending_patch_inserts) {
      Eigen::Vector3d p_anchor = pending.p_world;
      Eigen::Vector3d n_anchor = pending.normal_world;
      if (opt_.voxel_patch_insert_use_refined_world) {
        const Eigen::Matrix3d delta_R = patch_anchor_delta.block<3, 3>(0, 0);
        p_anchor = delta_R * pending.p_world +
                   patch_anchor_delta.block<3, 1>(0, 3);
        n_anchor = delta_R * pending.normal_world;
      }
      // 参考观测位姿与锚点保持同一坐标系：E19 开启时用当帧修正后的位姿。
      const Eigen::Matrix4d T_wc_ref =
          opt_.voxel_patch_insert_use_refined_world
              ? (T_wl_anchor * T_lc_)
              : T_wc;
      const auto status = voxel_patch_map_->insert(
          pending.feature_id, p_anchor, pending.gray, pending.u, pending.v,
          pose_stamp, pending.has_normal ? &n_anchor : nullptr, &T_wc_ref,
          intrinsics_.fx, intrinsics_.fy, intrinsics_.cx, intrinsics_.cy);
      switch (status) {
        case VoxelPatchMap::InsertStatus::kInserted:
          ++vp_insert.inserted;
          break;
        case VoxelPatchMap::InsertStatus::kRejectedInvalid:
          ++vp_insert.rejected_invalid;
          break;
        case VoxelPatchMap::InsertStatus::kRejectedTexture:
          ++vp_insert.rejected_texture;
          break;
        case VoxelPatchMap::InsertStatus::kRejectedVoxelOccupied:
          ++vp_insert.rejected_voxel_occupied;
          break;
        case VoxelPatchMap::InsertStatus::kRejectedCapacity:
          ++vp_insert.rejected_capacity;
          break;
        case VoxelPatchMap::InsertStatus::kUpdatedCanonical:
          ++vp_insert.updated_canonical;
          break;
      }
    }
    vp_insert_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_vp_insert)
                       .count();
    if (voxel_patch_trace_file_.is_open()) {
      if (!voxel_patch_trace_header_written_) {
        voxel_patch_trace_file_
            << "frame,stamp,map_entries,projected,attempted,matched,"
               "rejected_ncc,rejected_margin,rejected_out_of_image,"
               "rejected_residual,rejected_too_close,inserted,"
               "rejected_invalid,rejected_texture,rejected_voxel_occupied,"
               "rejected_capacity,ncc_mean,ncc_p10,ncc_p50,ncc_p90,"
               "residual_mean_px,residual_p50_px,residual_p90_px,"
               "residual_max_px,match_ms,insert_ms,scanned_entries,"
               "rejected_pre_dedup,warped_entries,rejected_normal_gate,"
               "diagnostic,pose_refine_valid,pose_refine_ms,"
               "pose_refine_matches,pose_refine_rms_px,pose_refine_dx_pos_m,"
               "pose_refine_dx_rot_rad,long_term_attempted,long_term_matched,"
               "long_term_age_sec,canonical_updated,"
               "rejected_canonical_angle\n";
        voxel_patch_trace_header_written_ = true;
      }
      voxel_patch_trace_file_ << std::setprecision(17)
          << voxel_patch_frame_index_ << ',' << pose_stamp << ','
          << vp_stats.map_entries << ',' << vp_stats.projected << ','
          << vp_stats.attempted << ',' << vp_stats.matched << ','
          << vp_stats.rejected_ncc << ',' << vp_stats.rejected_margin << ','
          << vp_stats.rejected_out_of_image << ','
          << vp_stats.rejected_residual << ','
          << vp_stats.rejected_too_close << ',' << vp_insert.inserted << ','
          << vp_insert.rejected_invalid << ','
          << vp_insert.rejected_texture << ','
          << vp_insert.rejected_voxel_occupied << ','
          << vp_insert.rejected_capacity << ',' << vp_stats.ncc_mean << ','
          << vp_stats.ncc_p10 << ',' << vp_stats.ncc_p50 << ','
          << vp_stats.ncc_p90 << ',' << vp_stats.residual_mean_px << ','
          << vp_stats.residual_p50_px << ',' << vp_stats.residual_p90_px << ','
          << vp_stats.residual_max_px << ',' << vp_stats.match_ms << ','
          << vp_insert_ms << ',' << vp_stats.scanned_entries << ','
          << vp_stats.rejected_pre_dedup << ','
          << vp_stats.warped_entries << ','
          << vp_stats.rejected_normal_gate
          << ',' << (opt_.voxel_patch_diagnostic ? 1 : 0)
          << ',' << (vp_pose_refine.valid ? 1 : 0) << ',' << vp_pose_refine_ms
          << ',' << vp_pose_refine.matches << ',' << vp_pose_refine.rms_px
          << ',' << vp_pose_refine.dx_pos_m << ','
          << vp_pose_refine.dx_rot_rad
          << ',' << vp_stats.long_term_attempted
          << ',' << vp_stats.long_term_matched
          << ',' << opt_.voxel_patch.long_term_age_sec
          << ',' << vp_insert.updated_canonical
          << ',' << vp_stats.rejected_canonical_angle << '\n';
      if ((voxel_patch_frame_index_ % 20) == 0) {
        voxel_patch_trace_file_.flush();
      }
    }
  }
  if ((factor_cb && opt_.factor_snapshot_after_update) || sync_worker_active_) {
    auto& diag = snapshot.diagnostics;
    diag.update_accepted = output.accepted ? 1 : 0;
    diag.solved_dx_norm = output.solved_dx_norm;
    diag.update_rejection_reason = output.rejection_reason;
    if (!nav_reason.empty() && nav_reason != "ok")
      diag.update_rejection_reason += ";nav:" + nav_reason;
    diag.pose_stamp = pose_stamp;
    diag.degeneracy_valid = degen_signature_valid ? 1 : 0;
    diag.image_exposure_stamp = t_capture;
    diag.constraint_count = update_input.valid_constraints;
    snapshot.T_wl_corrected = T_wl_out;
    diag.navigation_apply_allowed =
        opt_.navigation_safety.enable ? (nav_pre.apply_allowed ? 1 : 0) : -1;
    diag.holdout_count = holdout.count;
    diag.holdout_before_rmse = holdout.before_rmse_px;
    diag.holdout_after_rmse = holdout.after_rmse_px;
    diag.holdout_passed = holdout.passed ? 1 : 0;
    diag.holdout_reason = holdout.reason;
    diag.geometric_holdout_count = holdout.geometric_count;
    diag.geometric_holdout_before_rmse_px = holdout.geometric_before_rmse_px;
    diag.geometric_holdout_after_rmse_px = holdout.geometric_after_rmse_px;
    diag.geometric_holdout_improved_frac = holdout.geometric_improved_frac;
    diag.geometric_holdout_median_gain_px = holdout.geometric_median_gain_px;
    diag.image_process_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - current_visual_process_start_).count();
    if (!std::isnan(last_visual_queue_wait_ms_)) {
      diag.image_queue_wait_ms = last_visual_queue_wait_ms_;
    }
    if (output.dx.size() == 6 && output.dx.allFinite()) {
      diag.update_dx_rot = output.dx.head<3>().norm();
      diag.update_dx_pos = output.dx.tail<3>().norm();
      diag.dx_rot_rad = diag.update_dx_rot;
      diag.dx_pos_m = diag.update_dx_pos;
    }
    if (factor_cb) factor_cb(snapshot);
    if (sync_worker_active_) {
      finishSyncVisualCommit(sync_worker_token_, true, &snapshot,
                             output.accepted ? "candidate-ready"
                                             : "visual-update-rejected");
      // The waiter owns the result now; prevent the early-return guard from
      // overwriting it when this function returns.
      sync_worker_active_ = false;
    }
  }

  // 7.1) 持久偏移的泄漏
  {
    const double dt =
        last_visual_stamp_ < 0.0 ? 0.0 : std::clamp(stamp - last_visual_stamp_, 0.0, 0.5);
    last_visual_stamp_ = stamp;
    if (!opt_.eskf_passive_pose && !opt_.reinject && !opt_.eskf_inject_enabled &&
        !opt_.external_pose_baseline) {
      decayPoseOffset(dt, degen_severity, degen_dir);
    }
  }
  if (!opt_.eskf_passive_pose && !opt_.reinject && !opt_.eskf_inject_enabled &&
      !opt_.external_pose_baseline) {
    T_wl_ = T_wl_out;  // 纯 A 偏移模式发布自己的最新位姿；inject/external 时原始 LIO 为准
  }

  // 8) 发布修正后里程计与轨迹（按实际取用的位姿时刻打戳）。被动注入实验
  // 只发布求解基准；真正的状态改变只能来自 ESKF，避免双重叠加视觉偏移。
  const Eigen::Matrix4d& T_wl_published =
      opt_.eskf_passive_pose ? T_wl_solve : T_wl_color;
  savePose(T_wl_published, pose_stamp, true);
  // In staged mode the host publishes the two LIO revisions instead. Emitting
  // A's exposure-time visual odom here would introduce a third timestamp path.
  if (!sync_frame) publishOdomAndPath(T_wl_published, pose_stamp);
  if (nav_active && !output.accepted && opt_.eskf_inject_enabled) {
    // Do not leave an older accepted delta pending when this frame rejects.
    discardPendingCorrection();
  }
  const auto t_pub = std::chrono::steady_clock::now();

  if (nav_active && navigation_trace_file_.is_open()) {
    if (!navigation_trace_header_written_) {
      navigation_trace_file_ << std::setprecision(17)
          << "stamp,state,solve_allowed,apply_allowed,verification_only,"
             "quality_ok,gate_allows,degen,recovery_streak,raw_rot,raw_pos,"
             "applied_rot,applied_pos,holdout_n,holdout_before_rmse,"
             "holdout_after_rmse,holdout_pass,cum_rot,cum_pos,cum_ok,reason\n";
      navigation_trace_header_written_ = true;
    }
    navigation_trace_file_ << pose_stamp << ','
        << navigationSafetyStateName(navigation_safety_->state()) << ','
        << nav_pre.solve_allowed << ',' << nav_pre.apply_allowed << ','
        << nav_pre.verification_only << ',' << quality_ok << ','
        << original_gate_allows << ',' << degen_severity << ','
        << navigation_safety_->recovery_streak() << ','
        << (nav_limit.valid ? nav_limit.raw_rot_norm : 0.0) << ','
        << (nav_limit.valid ? nav_limit.raw_pos_norm : 0.0) << ','
        << (output.accepted && output.dx.size() == 6 ? output.dx.head<3>().norm() : 0.0)
        << ',' << (output.accepted && output.dx.size() == 6 ? output.dx.tail<3>().norm() : 0.0)
        << ',' << holdout.count << ',' << holdout.before_rmse_px << ','
        << holdout.after_rmse_px << ',' << (holdout.passed ? 1 : 0) << ','
        << nav_cum_rot << ',' << nav_cum_pos << ',' << nav_cumulative_ok << ','
        << '"' << nav_reason << "\"\n";
    navigation_trace_file_.flush();
  }

  if (pose_trace_file_.is_open()) {
    if (!pose_trace_header_written_) {
      pose_trace_file_ << std::setprecision(17)
          << "stamp,pose_stamp,accepted,gate_mode,visual_weight,"
          << "dx_rot_norm,dx_pos_norm,T_base_tx,T_base_ty,T_base_tz,"
          << "T_solve_tx,T_solve_ty,T_solve_tz,T_out_tx,T_out_ty,T_out_tz,"
          << "T_base_qx,T_base_qy,T_base_qz,T_base_qw,"
          << "T_solve_qx,T_solve_qy,T_solve_qz,T_solve_qw,"
          << "T_out_qx,T_out_qy,T_out_qz,T_out_qw\n";
      pose_trace_header_written_ = true;
    }
    const Eigen::Quaterniond qb(T_wl_base.block<3, 3>(0, 0));
    const Eigen::Quaterniond qs(T_wl_solve.block<3, 3>(0, 0));
    const Eigen::Quaterniond qo(T_wl_out.block<3, 3>(0, 0));
    const auto& dx = output.dx;
    pose_trace_file_ << stamp << ',' << pose_stamp << ',' << (output.accepted ? 1 : 0)
        << ',' << static_cast<int>(decision.mode) << ',' << decision.visual_weight << ','
        << (dx.size() == 6 ? dx.head<3>().norm() : 0.0) << ','
        << (dx.size() == 6 ? dx.tail<3>().norm() : 0.0);
    for (const auto& T : {T_wl_base, T_wl_solve, T_wl_out}) {
      pose_trace_file_ << ',' << T(0, 3) << ',' << T(1, 3) << ',' << T(2, 3);
    }
    for (const auto& q : {qb, qs, qo}) {
      pose_trace_file_ << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
    }
    pose_trace_file_ << '\n';
    pose_trace_file_.flush();
  }

  // 8.5) 缓存本帧修正位姿（按 pose_stamp），供 color.use_own_odom=true 时着色插值。
  if (!opt_.reinject) {
    colorizer::PoseSample own;
    own.stamp = pose_stamp;
    own.T_wl = T_wl_;
    own_pose_cache_.push_back(own);
    if (own_pose_cache_.size() > opt_.max_pose_samples) {
      own_pose_cache_.erase(own_pose_cache_.begin(),
                            own_pose_cache_.begin() +
                                (own_pose_cache_.size() - opt_.max_pose_samples));
    }
    if (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom) {
      pushColorOwnPose(own);
    }
  }
  if (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom) {
    // Publish one exposure-time node for every processed frame, including
    // rejected updates (T_wl_out then retains the prior corrected history).
    updateColorOwnPoseBack(T_wl_color, pose_stamp);
  }
  if (opt_.color_use_factor_pose) {
    // One exact node per processed image exposure time. Rejected frames publish
    // their original LIO baseline, so an accepted neighbor never leaks into a
    // rejection. This cache is consumed only by camera projection in colorizeFrame.
    handleCamOdom(opt_.eskf_passive_pose ? T_wl_solve : T_wl_color, pose_stamp);
  }

  // 9) 彩色点云已拆到独立着色线程：点云事件自行驱动配对/着色，worker 不再触发。
  const auto t_end = std::chrono::steady_clock::now();
  auto ms = [](const std::chrono::steady_clock::time_point& a,
               const std::chrono::steady_clock::time_point& b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };

  if (visual_timing_file_.is_open()) {
    std::vector<int> ages;
    ages.reserve(track.tracked.size());
    int reconnected_active = 0;
    for (const auto& feature : track.tracked) {
      ages.push_back(feature.track_age);
      if (feature.reconnected) ++reconnected_active;
    }
    int age_p50 = -1;
    if (!ages.empty()) {
      std::nth_element(ages.begin(), ages.begin() + ages.size() / 2, ages.end());
      age_p50 = ages[ages.size() / 2];
    }
    visual_timing_file_ << std::setprecision(17) << pose_stamp << ','
        << ms(t_start, t_front) << ',' << ms(t_front, t_depth) << ','
        << ms(t_depth, t_reproj) << ',' << ms(t_reproj, t_gate) << ','
        << ms(t_gate, t_update) << ',' << ms(t_update, t_pub) << ','
        << ms(t_start, t_end) << ',' << valid_blocks << ','
        << track.tracked.size() << ',' << (output.accepted ? 1 : 0) << ','
        << track.detected << ',' << track.lk_failed << ','
        << track.backward_failed << ',' << track.outside_image << ','
        << track.outside_roi << ',' << track.rejected_fb << ','
        << track.patch_reconnect_attempted << ',' << track.patch_reconnected << ','
        << track.patch_reconnect_rejected << ',' << age_p50 << ','
        << reconnected_active << ',' << track.long_term_eligible << ','
        << track.long_term_ok << ',' << track.long_term_fused << ','
        << track.long_term_rejected << ',' << reproj_stats.age_rejected << '\n';
    visual_timing_file_.flush();
  }

  // 10) 诊断日志（1 Hz 节流）
  if (opt_.debug_visual) {
    char buf[768];
    std::snprintf(
        buf, sizeof(buf),
        "视觉帧: tracked=%zu/%d n=%d spread=%.3f rmse=%.2f bias=%.2f cond=%.1f deg=%.2f "
        "mode=%d w=%.2f %s | 耗时 ms: 前端=%.1f 深度=%.1f 重投影=%.1f 门控=%.1f "
        "更新=%.1f 发布=%.1f 彩色=%.1f 合计=%.1f",
        track.tracked.size(), track.detected, valid_blocks, inputs.spatial_spread,
        inputs.reprojection_rmse, bias_px, inputs.jacobian_condition,
        inputs.lidar_degeneracy, static_cast<int>(decision.mode), decision.visual_weight,
        decision.reason.c_str(), ms(t_start, t_front), ms(t_front, t_depth),
        ms(t_depth, t_reproj), ms(t_reproj, t_gate), ms(t_gate, t_update),
        ms(t_update, t_pub), ms(t_pub, t_end), ms(t_start, t_end));
    logThrottled("visual_frame", 1000, LogLevel::kInfo, buf);
  }

  // 10.1) 退化/回灌状态（仅 debug.pose）
  if (opt_.debug_pose) {
    const double dir_norm = degen_dir.norm();
    const Eigen::Vector3d u_w =
        dir_norm > 1e-6 ? Eigen::Vector3d(degen_dir / dir_norm) : Eigen::Vector3d::Zero();
    const double corr_along_u =
        output.accepted ? 1e3 * output.dx.tail<3>().dot(u_w) : 0.0;
    Eigen::Matrix4d off_disp = pose_offset_;
    if (opt_.reinject && !own_pose_cache_.empty() && !pose_cache_.empty()) {
      off_disp = own_pose_cache_.back().T_wl * pose_cache_.back().T_wl.inverse();
    }
    const double off_along_u = 1e3 * off_disp.block<3, 1>(0, 3).dot(u_w);
    char buf[512];
    std::snprintf(
        buf, sizeof(buf),
        "退化状态: sev=%.2f dir=(%+.2f %+.2f %+.2f) 修正=%.1fmm(沿u%+.1f) | "
        "持久偏移=%.1fmm(沿u%+.1f) %.2f°",
        degen_severity, degen_dir.x(), degen_dir.y(), degen_dir.z(),
        output.accepted ? 1e3 * output.dx.tail<3>().norm() : 0.0, corr_along_u,
        1e3 * off_disp.block<3, 1>(0, 3).norm(), off_along_u,
        off_disp.block<3, 3>(0, 0).eulerAngles(0, 1, 2).norm() * 180.0 / M_PI);
    logThrottled("degen_state", 1000, LogLevel::kInfo, buf);
  }

  // 在线时间偏差：记录本帧 LIO source 位姿，供下一帧估计使用。
  if (opt_.temporal_bias.enabled) {
    updatePrevSourcePose(T_wl_img, pose_stamp);
  }
}

// ============================================================================
// 彩色点云
// ============================================================================

void VisualPipeline::drainPendingClouds(const ColorSnapshot& snap, bool final_archive) {
  const auto now = std::chrono::steady_clock::now();
  for (auto it = pending_clouds_.begin(); it != pending_clouds_.end();) {
    // 官方口径配对：比较 |header + img_time_offset - t_cloud|。
    const colorizer::TimedImage* chosen = nullptr;
    double best_dt = std::numeric_limits<double>::max();
    for (const auto& image : snap.images) {
      if (!image.valid || image.image.empty()) {
        continue;
      }
      const double dt = std::abs(image.arrival_stamp + effectiveImgTimeOffset() - it->t_cloud);
      if (dt < best_dt) {
        best_dt = dt;
        chosen = &image;
      }
    }
    if (chosen != nullptr && best_dt <= colorizer_options_.sync.max_offset) {
      PendingColorFrame frame;
      frame.points_lidar = it->points_lidar;
      frame.t_cloud = it->t_cloud;
      frame.t_pair = chosen->arrival_stamp;
      frame.t_img = frame.t_pair + effectiveImgTimeOffset();
      frame.image = chosen->image;
      frame.has_scan_T_wl = it->has_scan_T_wl;
      frame.scan_T_wl = it->scan_T_wl;
      frame.queued_at = now;
      pending_color_.push_back(std::move(frame));
      while (pending_color_.size() > kMaxPendingColorFrames) {
        PendingColorFrame oldest = std::move(pending_color_.front());
        pending_color_.pop_front();
        const std::size_t archived = appendUncolored(
            oldest.points_lidar, oldest.t_cloud, snap,
            oldest.has_scan_T_wl ? &oldest.scan_T_wl : nullptr);
        writeColorAccountingRow(oldest.t_cloud, oldest.points_lidar.size(), 0,
                                oldest.points_lidar.size(), 0, false, 0, archived);
        stat_drop_pose_.fetch_add(1, std::memory_order_relaxed);
        log(LogLevel::kWarn, "彩色[溢出] 待处理队列溢出，最早一帧转未染色归档");
      }
      it = pending_clouds_.erase(it);
      continue;
    }
    // 图像还没到：等下一帧图像/云/里程计再试；等太久（例如相机断流）才真丢弃。
    const double waited = std::chrono::duration<double>(now - it->queued_at).count();
    if (final_archive || waited > kPendingCloudTimeoutSec) {
      stat_drop_no_image_.fetch_add(1, std::memory_order_relaxed);
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "彩色[%s] 等待图像%s: t_cloud=%.4f 最近差=%.4f 阈值=%.4f 已等 %.2fs",
                    final_archive ? "收尾归档" : "丢弃",
                    final_archive ? "未配对" : "超时",
                    it->t_cloud, best_dt, colorizer_options_.sync.max_offset, waited);
      logThrottled("drop_no_image", 5000, LogLevel::kWarn, buf);
      const std::size_t archived = appendUncolored(
          it->points_lidar, it->t_cloud, snap,
          it->has_scan_T_wl ? &it->scan_T_wl : nullptr);
      writeColorAccountingRow(it->t_cloud, it->points_lidar.size(), 0,
                              it->points_lidar.size(), 0, false, 0, archived);
      it = pending_clouds_.erase(it);
      continue;
    }
    ++it;
  }
}

void VisualPipeline::drainPendingColorization(const ColorSnapshot& snap,
                                               bool final_archive) {
  const auto now = std::chrono::steady_clock::now();
  for (auto it = pending_color_.begin(); it != pending_color_.end();) {
    const double waited_for_pose =
        std::chrono::duration<double>(now - it->queued_at).count();
    const bool final_attempt = waited_for_pose > kPendingColorTimeoutSec * 0.75;
    if (colorizeFrame(*it, snap, final_attempt)) {
      it = pending_color_.erase(it);
      continue;
    }
    // 位姿仍未到齐：等一会儿再来（新位姿镜像到后由唤醒/兜底超时重试）。
    // 超过上限说明确实等不到。
    const double waited = std::chrono::duration<double>(now - it->queued_at).count();
    if (final_archive || waited > kPendingColorTimeoutSec || opt_.color_fault_mode == 2) {
      stat_drop_pose_.fetch_add(1, std::memory_order_relaxed);
      if (opt_.color_fault_mode == 2) {
        stat_color_wait_timeout_.fetch_add(1, std::memory_order_relaxed);
        stat_color_fault_injected_.fetch_add(1, std::memory_order_relaxed);
      }
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "彩色[%s] 等待位姿%s: t_cloud=%.4f t_img=%.4f 已等 %.2fs",
                    final_archive ? "收尾归档" : "丢弃",
                    final_archive ? "未完成" : "超时",
                    it->t_cloud, it->t_img, waited);
      logThrottled("drop_pose", 5000, LogLevel::kWarn, buf);
      const std::size_t archived = appendUncolored(
          it->points_lidar, it->t_cloud, snap,
          it->has_scan_T_wl ? &it->scan_T_wl : nullptr);
      writeColorAccountingRow(it->t_cloud, it->points_lidar.size(), 0,
                              it->points_lidar.size(), 0, false, 0, archived);
      it = pending_color_.erase(it);
      continue;
    }
    stat_deferred_.fetch_add(1, std::memory_order_relaxed);
    ++it;
  }
}

namespace {

/// 双线性灰度采样；越界返回 -1。
inline float sampleGrayBilinear(const cv::Mat& img, float u, float v) {
  const int x0 = static_cast<int>(std::floor(u));
  const int y0 = static_cast<int>(std::floor(v));
  if (x0 < 0 || y0 < 0 || x0 + 1 >= img.cols || y0 + 1 >= img.rows) {
    return -1.0F;
  }
  const float ax = u - static_cast<float>(x0);
  const float ay = v - static_cast<float>(y0);
  const auto* r0 = img.ptr<std::uint8_t>(y0);
  const auto* r1 = img.ptr<std::uint8_t>(y0 + 1);
  return (1.0F - ax) * (1.0F - ay) * r0[x0] + ax * (1.0F - ay) * r0[x0 + 1] +
         (1.0F - ax) * ay * r1[x0] + ax * ay * r1[x0 + 1];
}

/// 3x3 图像块中心差分梯度；越界返回 false。
inline bool grayGradient(const cv::Mat& img, float u, float v, float& gx, float& gy) {
  const int x = static_cast<int>(std::lround(u));
  const int y = static_cast<int>(std::lround(v));
  if (x < 1 || y < 1 || x + 1 >= img.cols || y + 1 >= img.rows) {
    return false;
  }
  const auto* rm = img.ptr<std::uint8_t>(y);
  const auto* ru = img.ptr<std::uint8_t>(y - 1);
  const auto* rd = img.ptr<std::uint8_t>(y + 1);
  gx = 0.5F * (static_cast<float>(rm[x + 1]) - static_cast<float>(rm[x - 1]));
  gy = 0.5F * (static_cast<float>(rd[x]) - static_cast<float>(ru[x]));
  return true;
}

}  // namespace

Eigen::Matrix4d VisualPipeline::refineColorPose(
    const cv::Mat& gray_cur, double t_cloud, const Eigen::Matrix4d& T_wl_cloud,
    const std::vector<Eigen::Vector3f>& points_lidar, const Eigen::Matrix4d& T_wc_init,
    bool& ok) {
  ok = false;
  if (!photo_prev_valid_ || photo_prev_gray_.empty() || gray_cur.empty()) {
    return T_wc_init;
  }
  // 帧间间隔过大（相机断流/降频）时不做直接对齐，避免把不相关两帧硬配。
  const double dt = last_colored_cloud_stamp_ - photo_prev_stamp_;
  if (dt <= 0.0 || dt > 0.5) {
    return T_wc_init;
  }

  const int levels = std::max(1, std::min(3, opt_.photo_pyr_levels));
  std::vector<cv::Mat> cur_pyr{gray_cur};
  std::vector<cv::Mat> prev_pyr{photo_prev_gray_.clone()};
  for (int l = 1; l < levels; ++l) {
    cv::Mat c, p;
    cv::pyrDown(cur_pyr.back(), c);
    cv::pyrDown(prev_pyr.back(), p);
    cur_pyr.push_back(c);
    prev_pyr.push_back(p);
  }

  // 采样点：均匀抽稀，只要深度合理、能同时落进两帧画面。
  const std::size_t stride = std::max<std::size_t>(1, points_lidar.size() / 2000);
  std::vector<Eigen::Vector3d> pts_w;
  pts_w.reserve(points_lidar.size() / stride + 1);
  for (std::size_t i = 0; i < points_lidar.size(); i += stride) {
    const Eigen::Vector3d p_l = points_lidar[i].cast<double>();
    if (p_l.norm() < 0.5 || p_l.norm() > 40.0) {
      continue;
    }
    pts_w.push_back(T_wl_cloud.block<3, 3>(0, 0) * p_l + T_wl_cloud.block<3, 1>(0, 3));
  }
  if (pts_w.size() < 60) {
    return T_wc_init;
  }

  Eigen::Matrix4d T_cw = T_wc_init.inverse();
  const Eigen::Matrix4d T_cw_prev = photo_prev_T_cw_;
  double total_rot = 0.0;
  double total_trans = 0.0;
  int used = 0;

  for (int l = levels - 1; l >= 0; --l) {
    const double s = std::pow(0.5, l);
    const double fx = intrinsics_.fx * s, fy = intrinsics_.fy * s;
    const double cx = intrinsics_.cx * s, cy = intrinsics_.cy * s;
    const int w = cur_pyr[l].cols, h = cur_pyr[l].rows;
    const double margin = 6.0;
    for (int it = 0; it < opt_.photo_max_iter; ++it) {
      Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
      used = 0;
      for (const auto& p_w : pts_w) {
        const Eigen::Vector3d p1 = T_cw.block<3, 3>(0, 0) * p_w + T_cw.block<3, 1>(0, 3);
        const Eigen::Vector3d p0 = T_cw_prev.block<3, 3>(0, 0) * p_w + T_cw_prev.block<3, 1>(0, 3);
        if (p1.z() < 0.3 || p0.z() < 0.3) {
          continue;
        }
        const float u1 = static_cast<float>(fx * p1.x() / p1.z() + cx);
        const float v1 = static_cast<float>(fy * p1.y() / p1.z() + cy);
        const float u0 = static_cast<float>(fx * p0.x() / p0.z() + cx);
        const float v0 = static_cast<float>(fy * p0.y() / p0.z() + cy);
        if (u1 < margin || v1 < margin || u1 > w - 1 - margin || v1 > h - 1 - margin ||
            u0 < margin || v0 < margin || u0 > w - 1 - margin || v0 > h - 1 - margin) {
          continue;
        }
        const float i1 = sampleGrayBilinear(cur_pyr[l], u1, v1);
        const float i0 = sampleGrayBilinear(prev_pyr[l], u0, v0);
        if (i1 < 0.0F || i0 < 0.0F) {
          continue;
        }
        float gx = 0.0F, gy = 0.0F;
        if (!grayGradient(cur_pyr[l], u1, v1, gx, gy)) {
          continue;
        }
        // dπ/dp
        const double iz = 1.0 / p1.z();
        Eigen::Matrix<double, 2, 3> dpi;
        dpi << fx * iz, 0.0, -fx * p1.x() * iz * iz,
               0.0, fy * iz, -fy * p1.y() * iz * iz;
        // dp_c/dξ = [-[p1]_×, I]（相机系左扰动，6 DoF：旋转 + 平移）
        Eigen::Matrix3d skew_p;
        skew_p << 0.0, -p1.z(), p1.y(),
                  p1.z(), 0.0, -p1.x(),
                  -p1.y(), p1.x(), 0.0;
        Eigen::Matrix<double, 3, 6> dpdxi;
        dpdxi.block<3, 3>(0, 0) = -skew_p;
        dpdxi.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
        const Eigen::RowVector2d g(static_cast<double>(gx), static_cast<double>(gy));
        const Eigen::Matrix<double, 1, 6> J = g * dpi * dpdxi;
        const double r = static_cast<double>(i1 - i0);
        const double abs_r = std::abs(r);
        const double huber = abs_r <= 12.0 ? 1.0 : 12.0 / abs_r;
        H += huber * J.transpose() * J;
        b += huber * J.transpose() * r;
        ++used;
      }
      if (used < 60) {
        break;
      }
      // 平移自由度在平面场景里偏弱，加一点相对阻尼避免 z 方向被噪声推飞。
      const double damp = 1e-3 * H.trace() / 6.0;
      H.block<3, 3>(3, 3).diagonal().array() += damp;
      const Eigen::Matrix<double, 6, 1> delta = -H.ldlt().solve(b);
      if (!delta.allFinite()) {
        break;
      }
      Eigen::Vector3d d_rot = delta.head<3>();
      Eigen::Vector3d d_trans = delta.tail<3>();
      double step_rot = d_rot.norm();
      double step_trans = d_trans.norm();
      if (step_rot > opt_.photo_max_step_rad) {
        d_rot *= opt_.photo_max_step_rad / step_rot;
        step_rot = opt_.photo_max_step_rad;
      }
      if (step_trans > opt_.photo_max_trans_step) {
        d_trans *= opt_.photo_max_trans_step / step_trans;
        step_trans = opt_.photo_max_trans_step;
      }
      if (total_rot + step_rot > opt_.photo_max_total_rad ||
          total_trans + step_trans > opt_.photo_max_total_trans) {
        break;
      }
      total_rot += step_rot;
      total_trans += step_trans;
      // T' = Exp(ξ) T：先转再平移（平移项为 v）。
      const Eigen::Matrix3d R_inc = so3Exp(d_rot);
      T_cw.block<3, 3>(0, 0) = R_inc * T_cw.block<3, 3>(0, 0);
      T_cw.block<3, 3>(0, 0) = Eigen::Quaterniond(T_cw.block<3, 3>(0, 0)).normalized()
                                   .toRotationMatrix();
      T_cw.block<3, 1>(0, 3) = R_inc * T_cw.block<3, 1>(0, 3) + d_trans;
      if (step_rot < 5e-4 && step_trans < 5e-4) {
        break;
      }
    }
  }

  ok = used >= 60;
  if (!ok) {
    return T_wc_init;
  }
  Eigen::Matrix4d T_wc_ref = T_cw.inverse();
  // ---- 修正量 EMA：T_refined = Δ * T_init，对 Δ 做时间平滑后再应用 ----
  const Eigen::Matrix4d delta_now = T_wc_ref * T_wc_init.inverse();
  double alpha = 1.0;
  if (photo_corr_valid_ && opt_.photo_ema_tau > 1e-3) {
    const double gap = t_cloud - photo_corr_stamp_;
    if (gap > 0.0 && gap < 0.5) {
      alpha = 1.0 - std::exp(-gap / opt_.photo_ema_tau);
    }
  }
  if (!photo_corr_valid_ || alpha >= 1.0) {
    photo_corr_delta_ = delta_now;
  } else {
    Eigen::Quaterniond q_old(photo_corr_delta_.block<3, 3>(0, 0));
    Eigen::Quaterniond q_new(delta_now.block<3, 3>(0, 0));
    if (q_old.dot(q_new) < 0.0) {
      q_new.coeffs() = -q_new.coeffs();
    }
    const Eigen::Quaterniond q = q_old.slerp(alpha, q_new).normalized();
    Eigen::Vector3d t = (1.0 - alpha) * photo_corr_delta_.block<3, 1>(0, 3) +
                        alpha * delta_now.block<3, 1>(0, 3);
    photo_corr_delta_.block<3, 3>(0, 0) = q.toRotationMatrix();
    photo_corr_delta_.block<3, 1>(0, 3) = t;
  }
  // 平滑后仍限幅，防止长时间累积到不合理量级。
  double corr_rot = Eigen::AngleAxisd(photo_corr_delta_.block<3, 3>(0, 0)).angle();
  Eigen::Vector3d corr_t = photo_corr_delta_.block<3, 1>(0, 3);
  if (corr_rot > opt_.photo_max_total_rad) {
    photo_corr_delta_.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(opt_.photo_max_total_rad,
                          Eigen::AngleAxisd(photo_corr_delta_.block<3, 3>(0, 0)).axis())
            .toRotationMatrix();
    corr_rot = opt_.photo_max_total_rad;
  }
  if (corr_t.norm() > opt_.photo_max_total_trans) {
    corr_t *= opt_.photo_max_total_trans / corr_t.norm();
    photo_corr_delta_.block<3, 1>(0, 3) = corr_t;
  }
  photo_corr_stamp_ = t_cloud;
  photo_corr_valid_ = true;

  if (opt_.debug_visual) {
    char buf[224];
    std::snprintf(buf, sizeof(buf),
                  "[光度精修] 本帧 转角=%.1f mrad 平移=%.1f mm α=%.2f | 平滑后 转角=%.1f mrad "
                  "平移=%.1f mm 内点=%d",
                  total_rot * 1000.0, total_trans * 1000.0, alpha, corr_rot * 1000.0,
                  corr_t.norm() * 1000.0, used);
    logThrottled("photo_refine", 1000, LogLevel::kInfo, buf);
  }
  return photo_corr_delta_ * T_wc_init;
}

// ============================================================================
// 纹理投影台架转储（默认关闭）
// ============================================================================

void VisualPipeline::dumpTextureFrame(const PendingColorFrame& frame,
                                      const Eigen::Matrix4d& T_wl_cloud,
                                      const Eigen::Matrix4d& T_wc_lio,
                                      const Eigen::Matrix4d& T_wc_refined) {
  std::error_code ec;
  std::filesystem::create_directories(opt_.texture_dump_dir, ec);
  if (ec) return;
  char stem[128];
  std::snprintf(stem, sizeof(stem), "f_%012.6f", frame.t_cloud);
  const std::string base = (std::filesystem::path(opt_.texture_dump_dir) / stem).string();
  cv::imwrite(base + ".png", frame.image);

  std::ofstream f(base + ".txt", std::ios::out | std::ios::trunc);
  if (!f.is_open()) return;
  f << std::fixed << std::setprecision(9);
  f << "t_cloud " << frame.t_cloud << "\n";
  f << "t_img " << frame.t_img << "\n";
  f << "fx " << intrinsics_.fx << " fy " << intrinsics_.fy
    << " cx " << intrinsics_.cx << " cy " << intrinsics_.cy << "\n";
  auto write_mat = [&f](const char* name, const Eigen::Matrix4d& T) {
    f << name;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) f << " " << T(r, c);
    f << "\n";
  };
  write_mat("T_wl_cloud", T_wl_cloud);
  write_mat("T_wc_lio", T_wc_lio);
  write_mat("T_wc_refined", T_wc_refined);
  f << "points " << frame.points_lidar.size() << "\n";
  for (const auto& p : frame.points_lidar) {
    if (p.allFinite()) {
      f << p.x() << " " << p.y() << " " << p.z() << "\n";
    }
  }
}

// ============================================================================
// 纹理专用逐帧 2D-3D 位姿精修（只影响着色相机缓存）
// ============================================================================

namespace {
struct TextureCorr {
  const FeatureObs* obs{nullptr};
  const FeatureDepth* depth{nullptr};
  bool holdout{false};
};

}  // namespace

Eigen::Matrix4d VisualPipeline::refineTexturePose(
    const std::vector<FeatureObs>& features,
    const std::vector<FeatureDepth>& depths,
    const Eigen::Matrix4d& T_wc_base, double stamp,
    TexturePoseDiagnostics* diag) {
  if (diag != nullptr) *diag = TexturePoseDiagnostics{};
  std::unordered_map<int, const FeatureDepth*> by_id;
  by_id.reserve(depths.size());
  for (const auto& d : depths) {
    if (d.valid && d.xyz_world.allFinite()) by_id[d.id] = &d;
  }
  std::vector<TextureCorr> corr;
  corr.reserve(features.size());
  int n_holdout = 0;
  for (const auto& f : features) {
    auto it = by_id.find(f.id);
    if (it == by_id.end() || !std::isfinite(f.u) || !std::isfinite(f.v)) continue;
    const int gx = static_cast<int>(std::floor(f.u / 32.0));
    const int gy = static_cast<int>(std::floor(f.v / 32.0));
    const bool hold = ((gx * 73856093) ^ (gy * 19349663)) % 4 == 0;
    corr.push_back(TextureCorr{&f, it->second, hold});
    n_holdout += hold ? 1 : 0;
  }
  const int n_train = static_cast<int>(corr.size()) - n_holdout;
  if (n_train < opt_.reproj.min_constraints ||
      n_holdout < opt_.texture_min_holdout) {
    if (diag != nullptr) {
      diag->n_train = n_train;
      diag->n_holdout = n_holdout;
      diag->reason = "insufficient_correspondences";
    }
    if (opt_.debug_visual) {
      char skip[192];
      std::snprintf(skip, sizeof(skip),
                    "[texture-refine] skip t=%.3f corr=%zu depth=%zu train=%d holdout=%d",
                    stamp, corr.size(), depths.size(), n_train, n_holdout);
      logThrottled("texture_skip", 1000, LogLevel::kInfo, skip);
    }
    return T_wc_base;
  }

  // 相机中心的局部扰动：R' = Exp(φ)·R0，t' = t0 + ρ（ρ 为世界系相机位置
  // 修正，单位米）。不能用 Exp(φ)·t0：相机离世界原点几十米时，0.3° 的姿态
  // 修正会被错误放大成十几米的“位置变化”，平移项只能被迫去补偿这个杠杆效应。
  auto make_pose = [&](const Eigen::Matrix<double, 6, 1>& x) {
    Eigen::Matrix4d T = T_wc_base;
    T.block<3, 3>(0, 0) = so3Exp(x.head<3>()) * T_wc_base.block<3, 3>(0, 0);
    T.block<3, 1>(0, 3) = T_wc_base.block<3, 1>(0, 3) + x.tail<3>();
    return T;
  };
  auto residual = [&](const TextureCorr& c, const Eigen::Matrix4d& T_wc) {
    // T_wc 的语义是 Camera -> World（T_wl * T_lc）；投影前必须取逆。
    // 此前误把 R_wc/t_wc 直接当 world->camera，所有世界点落到相机后方，
    // 残差恒为 20px 并被外点门控全部跳过，函数静默回退。
    const Eigen::Matrix3d R_cw = T_wc.block<3, 3>(0, 0).transpose();
    const Eigen::Vector3d t_cw = -R_cw * T_wc.block<3, 1>(0, 3);
    const Eigen::Vector3d pc = R_cw * c.depth->xyz_world + t_cw;
    if (pc.z() <= 0.2) return Eigen::Vector2d(20.0, 20.0);
    const double u = intrinsics_.fx * pc.x() / pc.z() + intrinsics_.cx;
    const double v = intrinsics_.fy * pc.y() / pc.z() + intrinsics_.cy;
    return Eigen::Vector2d(c.obs->u - u, c.obs->v - v);
  };
  auto split_cost = [&](const Eigen::Matrix4d& T, bool holdout) {
    double sum = 0.0;
    int n = 0;
    for (const auto& c : corr) {
      if (c.holdout != holdout) continue;
      const Eigen::Vector2d r = residual(c, T);
      constexpr double kHoldoutCapPx = 20.0;
      if (r.norm() > kHoldoutCapPx) {
        sum += kHoldoutCapPx * kHoldoutCapPx;
      } else {
        sum += r.squaredNorm();
      }
      ++n;
    }
    return n > 0 ? sum / n : 1.0e9;
  };

  Eigen::Matrix<double, 6, 1> x = Eigen::Matrix<double, 6, 1>::Zero();
  const double kr = 1.0 / (opt_.texture_prior_rot_sigma *
                           opt_.texture_prior_rot_sigma);
  const double kt = 1.0 / (opt_.texture_prior_pos_sigma *
                           opt_.texture_prior_pos_sigma);
  bool ok = true;
  for (int iter = 0; iter < 3; ++iter) {
    const Eigen::Matrix4d T = make_pose(x);
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    int used = 0;
    for (const auto& c : corr) {
      if (c.holdout) continue;
      const Eigen::Vector2d r = residual(c, T);
      const double rn = r.norm();
      // 纹理修正使用独立的鲁棒门限：Bright 等运动段的基础残差常达 10–20 px，
      // 直接借用定位更新的 8 px 会让训练集为空；更大的外点由 Huber 降权。
      const double robust_px = std::max(
          opt_.reproj.max_pixel_error,
          0.015 * 0.5 * (intrinsics_.fx + intrinsics_.fy));
      if (rn > robust_px) continue;
      const double w = rn > 2.0 ? 2.0 / std::max(rn, 1e-9) : 1.0;
      Eigen::Matrix<double, 2, 6> J;
      const double eps = 1e-5;
      for (int k = 0; k < 6; ++k) {
        Eigen::Matrix<double, 6, 1> xp = x, xm = x;
        xp[k] += eps;
        xm[k] -= eps;
        const Eigen::Vector2d rp = residual(c, make_pose(xp));
        const Eigen::Vector2d rm = residual(c, make_pose(xm));
        J.col(k) = (rp - rm) / (2.0 * eps);
      }
      H += w * J.transpose() * J;
      b += w * J.transpose() * r;
      ++used;
    }
    if (used < opt_.reproj.min_constraints) {
      ok = false;
      break;
    }
    for (int k = 0; k < 3; ++k) {
      H(k, k) += kr;
      b(k) += kr * x(k);  // 先验残差 r=√σ⁻¹·x 的梯度；漏加会变成纯数据拟合
    }
    for (int k = 3; k < 6; ++k) {
      if (opt_.texture_optimize_translation) {
        H(k, k) += kt;
        b(k) += kt * x(k);
      } else {
        // 旋转优先：保留六维状态接口，但平移增量固定为 0，避免弱可观方向漂移。
        H(k, k) = 1.0;
        H.row(k).setZero();
        H.col(k).setZero();
        H(k, k) = 1.0;
        b(k) = 0.0;
      }
    }
    if (!opt_.texture_optimize_translation) {
      x.tail<3>().setZero();
    }
    H.diagonal().array() += 1e-6 * H.diagonal().array().maxCoeff();
    const Eigen::Matrix<double, 6, 1> dx = -H.ldlt().solve(b);
    if (!dx.allFinite()) {
      ok = false;
      break;
    }
    x += dx;
    const double rn = x.head<3>().norm();
    const double tn = x.tail<3>().norm();
    if (rn > opt_.texture_max_rot_rad) x.head<3>() *= opt_.texture_max_rot_rad / rn;
    if (tn > opt_.texture_max_trans_m) x.tail<3>() *= opt_.texture_max_trans_m / tn;
    if (dx.norm() < 1e-5) break;
  }
  if (!ok || !x.allFinite()) {
    if (diag != nullptr) {
      diag->n_train = n_train;
      diag->n_holdout = n_holdout;
      diag->solve_ok = false;
      diag->reason = "solve_failed_or_nonfinite";
    }
    if (opt_.debug_visual) {
      char buf[192];
      std::snprintf(buf, sizeof(buf),
                    "[texture-refine] reject-solve t=%.3f corr=%zu finite=%d", stamp,
                    corr.size(), x.allFinite() ? 1 : 0);
      logThrottled("texture_solve_fail", 1000, LogLevel::kInfo, buf);
    }
    return T_wc_base;
  }

  const Eigen::Matrix4d T_opt = make_pose(x);
  const double base_hold = split_cost(T_wc_base, true);
  const double opt_hold = split_cost(T_opt, true);
  const double base_train = split_cost(T_wc_base, false);
  const double opt_train = split_cost(T_opt, false);
  const double base_hold_rmse = std::sqrt(std::max(0.0, base_hold));
  const double opt_hold_rmse = std::sqrt(std::max(0.0, opt_hold));
  const double rot_rad = x.head<3>().norm();
  const double trans_m = x.tail<3>().norm();
  const double rot_deg = rot_rad * 180.0 / M_PI;
  const double trans_cm = 100.0 * trans_m;
  constexpr double kLimitEps = 1e-4;
  const bool at_limit =
      (opt_.texture_optimize_translation &&
       trans_m >= opt_.texture_max_trans_m * (1.0 - kLimitEps)) ||
      rot_rad >= opt_.texture_max_rot_rad * (1.0 - kLimitEps);
  const double holdout_gain_rmse = base_hold_rmse - opt_hold_rmse;
  const bool accept =
      opt_hold_rmse <= opt_.texture_max_holdout_rmse_px &&
      opt_hold < base_hold * (1.0 - opt_.texture_min_improve_ratio) &&
      holdout_gain_rmse >= opt_.texture_min_holdout_gain_px &&
      opt_train <= base_train * 1.05 &&
      !(opt_.texture_reject_at_limit && at_limit);
  if (diag != nullptr) {
    diag->n_train = n_train;
    diag->n_holdout = n_holdout;
    diag->base_holdout_mse = base_hold;
    diag->opt_holdout_mse = opt_hold;
    diag->base_train_mse = base_train;
    diag->opt_train_mse = opt_train;
    diag->rot_rad = rot_rad;
    diag->trans_m = trans_m;
    diag->accept = accept;
    diag->solve_ok = true;
    diag->at_limit = at_limit;
    if (accept) {
      diag->reason = "accepted";
    } else if (at_limit && opt_.texture_reject_at_limit) {
      diag->reason = "at_limit";
    } else if (opt_hold_rmse > opt_.texture_max_holdout_rmse_px) {
      diag->reason = "holdout_abs_limit";
    } else if (opt_hold >= base_hold * (1.0 - opt_.texture_min_improve_ratio)) {
      diag->reason = "insufficient_holdout_gain";
    } else if (holdout_gain_rmse < opt_.texture_min_holdout_gain_px) {
      diag->reason = "small_absolute_holdout_gain";
    } else if (opt_train > base_train * 1.05) {
      diag->reason = "train_error_worsened";
    } else {
      diag->reason = "rejected_other";
    }
  }
  if (opt_.debug_visual) {
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "[texture-refine] t=%.3f n=%d/%d rot=%.3fdeg trans=%.1fcm "
                  "holdout_rmse %.3f->%.3f gain=%.3f train_mse %.3f->%.3f "
                  "limit=%d %s",
                  stamp, n_train, n_holdout, rot_deg, trans_cm, base_hold_rmse,
                  opt_hold_rmse, holdout_gain_rmse, base_train, opt_train,
                  at_limit ? 1 : 0, accept ? "ACCEPT" : "reject");
    logThrottled("texture_refine", 1000, LogLevel::kInfo, buf);
  }

  // 台架诊断：只有总开关和 texture_dump 子开关同时打开才允许写盘。
  if (opt_.debug_texture_dump && !opt_.texture_dump_dir.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(opt_.texture_dump_dir, ec);
    std::ofstream f((std::filesystem::path(opt_.texture_dump_dir) / "refine_candidates.txt"),
                    std::ios::out | std::ios::app);
    if (f.is_open()) {
      f << std::fixed << std::setprecision(9) << "t " << stamp << " accept " << (accept ? 1 : 0)
        << " nt " << n_train << " nh " << n_holdout << " base_hold " << base_hold
        << " opt_hold " << opt_hold << " rot " << rot_deg << " trans " << trans_cm;
      for (const auto* M : {&T_wc_base, &T_opt}) {
        f << " T";
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) f << " " << (*M)(r, c);
      }
      f << "\n";
    }
  }
  return accept ? T_opt : T_wc_base;
}

Eigen::Matrix4d VisualPipeline::refineColorPoseMap(
    const cv::Mat& gray_cur, const Eigen::Matrix4d& T_wl_cloud,
    const std::vector<Eigen::Vector3f>& points_lidar, const Eigen::Matrix4d& T_wc_init,
    bool& ok) {
  ok = false;
  if (map_gray_.empty() || gray_cur.empty()) {
    return T_wc_init;
  }
  static const double kMapInv = map_gray_inv_;

  // 采样点 + 地图灰度参考；只保留能在地图里查到颜色的点。
  const std::size_t stride = std::max<std::size_t>(1, points_lidar.size() / 2500);
  std::vector<Eigen::Vector3d> pts_w;
  std::vector<float> ref_gray;
  pts_w.reserve(points_lidar.size() / stride + 1);
  ref_gray.reserve(points_lidar.size() / stride + 1);
  const Eigen::Matrix3d Rw = T_wl_cloud.block<3, 3>(0, 0);
  const Eigen::Vector3d tw = T_wl_cloud.block<3, 1>(0, 3);
  for (std::size_t i = 0; i < points_lidar.size(); i += stride) {
    const Eigen::Vector3d p_l = points_lidar[i].cast<double>();
    if (p_l.norm() < 0.5 || p_l.norm() > 40.0) {
      continue;
    }
    const Eigen::Vector3d pw = Rw * p_l + tw;
    const std::int32_t ix = static_cast<std::int32_t>(std::floor(pw.x() * kMapInv));
    const std::int32_t iy = static_cast<std::int32_t>(std::floor(pw.y() * kMapInv));
    const std::int32_t iz = static_cast<std::int32_t>(std::floor(pw.z() * kMapInv));
    const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 42) ^
                              (static_cast<std::uint64_t>(static_cast<std::uint32_t>(iy)) << 21) ^
                              static_cast<std::uint64_t>(static_cast<std::uint32_t>(iz));
    const auto it = map_gray_.find(key);
    if (it == map_gray_.end()) {
      continue;
    }
    pts_w.push_back(pw);
    ref_gray.push_back(it->second);
  }
  if (pts_w.size() < 200) {
    return T_wc_init;
  }

  Eigen::Matrix4d T_cw = T_wc_init.inverse();
  double bias = 0.0;  // 曝光/增益偏差（灰度级）
  double total_rot = 0.0, total_trans = 0.0;
  int used = 0;

  for (int l = 1; l >= 0; --l) {
    const double s = std::pow(0.5, l);
    const double fx = intrinsics_.fx * s, fy = intrinsics_.fy * s;
    const double cx = intrinsics_.cx * s, cy = intrinsics_.cy * s;
    cv::Mat img = l == 0 ? gray_cur : cv::Mat();
    if (l > 0) {
      cv::pyrDown(gray_cur, img);
    }
    const int w = img.cols, h = img.rows;
    for (int it = 0; it < opt_.photo_max_iter; ++it) {
      Eigen::Matrix<double, 7, 7> H = Eigen::Matrix<double, 7, 7>::Zero();
      Eigen::Matrix<double, 7, 1> b = Eigen::Matrix<double, 7, 1>::Zero();
      used = 0;
      for (std::size_t i = 0; i < pts_w.size(); ++i) {
        const Eigen::Vector3d p1 = T_cw.block<3, 3>(0, 0) * pts_w[i] + T_cw.block<3, 1>(0, 3);
        if (p1.z() < 0.3) continue;
        const float u = static_cast<float>(fx * p1.x() / p1.z() + cx);
        const float v = static_cast<float>(fy * p1.y() / p1.z() + cy);
        if (u < 6 || v < 6 || u > w - 7 || v > h - 7) continue;
        const float iv = sampleGrayBilinear(img, u, v);
        if (iv < 0.0F) continue;
        float gx = 0, gy = 0;
        if (!grayGradient(img, u, v, gx, gy)) continue;
        const double iz = 1.0 / p1.z();
        Eigen::Matrix<double, 2, 3> dpi;
        dpi << fx * iz, 0.0, -fx * p1.x() * iz * iz,
               0.0, fy * iz, -fy * p1.y() * iz * iz;
        Eigen::Matrix3d skew_p;
        skew_p << 0.0, -p1.z(), p1.y(),
                  p1.z(), 0.0, -p1.x(),
                  -p1.y(), p1.x(), 0.0;
        Eigen::Matrix<double, 3, 6> dpdxi;
        dpdxi.block<3, 3>(0, 0) = -skew_p;
        dpdxi.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
        const Eigen::Matrix<double, 1, 6> J6 = (Eigen::RowVector2d(gx, gy) * dpi * dpdxi);
        Eigen::Matrix<double, 1, 7> J;
        J.head<6>() = J6;
        J(6) = -1.0;  // ∂r/∂bias
        const double r = static_cast<double>(iv) - ref_gray[i] - bias;
        const double abs_r = std::abs(r);
        const double huber = abs_r <= 15.0 ? 1.0 : 15.0 / abs_r;
        H += huber * J.transpose() * J;
        b += huber * J.transpose() * r;
        ++used;
      }
      if (used < 200) break;
      const double damp = 1e-3 * H.trace() / 7.0;
      H.block<3, 3>(3, 3).diagonal().array() += damp;
      const Eigen::Matrix<double, 7, 1> delta = -H.ldlt().solve(b);
      if (!delta.allFinite()) break;
      Eigen::Vector3d d_rot = delta.head<3>();
      Eigen::Vector3d d_trans = delta.segment<3>(3);
      double sr = d_rot.norm(), st = d_trans.norm();
      if (sr > opt_.photo_max_step_rad) { d_rot *= opt_.photo_max_step_rad / sr; sr = opt_.photo_max_step_rad; }
      if (st > opt_.photo_max_trans_step) { d_trans *= opt_.photo_max_trans_step / st; st = opt_.photo_max_trans_step; }
      if (total_rot + sr > opt_.photo_max_total_rad || total_trans + st > opt_.photo_max_total_trans) break;
      total_rot += sr;
      total_trans += st;
      const Eigen::Matrix3d R_inc = so3Exp(d_rot);
      T_cw.block<3, 3>(0, 0) = R_inc * T_cw.block<3, 3>(0, 0);
      T_cw.block<3, 3>(0, 0) =
          Eigen::Quaterniond(T_cw.block<3, 3>(0, 0)).normalized().toRotationMatrix();
      T_cw.block<3, 1>(0, 3) = R_inc * T_cw.block<3, 1>(0, 3) + d_trans;
      bias += delta(6);
      if (sr < 5e-4 && st < 5e-4) break;
    }
  }

  ok = used >= 200;
  if (!ok) return T_wc_init;
  if (opt_.debug_visual) {
    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "[地图对齐] 转角=%.1f mrad 平移=%.1f mm 偏置=%.1f 内点=%d",
                  total_rot * 1000.0, total_trans * 1000.0, bias, used);
    logThrottled("photo_map", 1000, LogLevel::kInfo, buf);
  }
  return T_cw.inverse();
}

void VisualPipeline::updatePhotoReference(const cv::Mat& gray_cur,
                                          const Eigen::Matrix4d& T_wc) {
  photo_prev_gray_ = gray_cur.clone();
  photo_prev_T_cw_ = T_wc.inverse();
  photo_prev_stamp_ = last_colored_cloud_stamp_;
  photo_prev_valid_ = !gray_cur.empty();
}

bool VisualPipeline::colorizeFrame(const PendingColorFrame& frame, const ColorSnapshot& snap,
                                   bool allow_pose_fallback) {
  const double t_cloud = frame.t_cloud;
  const double t_img = frame.t_img;

  // 两个时刻的位姿都必须由缓存插值得到，任一失败就稍后重试。
  Eigen::Matrix4d T_wl_cloud = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_wl_img = Eigen::Matrix4d::Identity();
  if (!poseAtStampColor(snap, t_cloud, T_wl_cloud)) return false;
  if (!camPoseAtStampColor(snap, t_img, T_wl_img)) {
    if (!(allow_pose_fallback && opt_.fallback_lio_on_pose_timeout &&
          poseAtStampColor(snap, t_img, T_wl_img, /*clamp_future=*/false))) {
      return false;
    }
    logThrottled("color_pose_timeout_fallback", 5000, LogLevel::kWarn,
                 "factor 曝光节点超时；本帧仅本次使用精确 LIO 曝光相机位姿");
  }
  // 统一时间基准：相机位姿取 t_img，点云世界系变换取 t_cloud。
  colorizer::ColorizerPipeline::Options options = colorizer_options_;
  Eigen::Matrix4d T_wc_img = T_wl_img * T_lc_;
  // 台架基准必须是未经纹理精修的 LIO 曝光位姿；此前直接复制 T_wc_img，
  // 而 T_wl_img 已经来自 cam_pose_cache_，导致 dump 的 LIO/ref 两列相同。
  Eigen::Matrix4d T_wl_lio = T_wl_cloud;
  if (!poseAtStampColor(snap, t_img, T_wl_lio, /*clamp_future=*/true)) {
    T_wl_lio = T_wl_cloud;  // 台架兜底：宁可使用邻近云时刻，也不能误用精修位姿
  }
  const Eigen::Matrix4d T_wc_lio = T_wl_lio * T_lc_;
  if ((opt_.texture_refine || opt_.color_feature_pose_refine) && opt_.debug_visual) {
    double newest_cam = -1.0e300;
    for (const auto& s : snap.cam_poses) newest_cam = std::max(newest_cam, s.stamp);
    const double diff_cm = 100.0 * (T_wl_img.block<3, 1>(0, 3) -
                                    T_wl_lio.block<3, 1>(0, 3))
                                        .norm();
    char dbg[192];
    std::snprintf(dbg, sizeof(dbg),
                  "[texture-color] t_img=%.3f newest=%.3f cam-lio=%.2fcm ncam=%zu",
                  t_img, newest_cam, diff_cm, snap.cam_poses.size());
    logThrottled("texture_color", 1000, LogLevel::kInfo, dbg);
  }
  Eigen::Matrix4d T_wl_use = T_wl_cloud;
  std::vector<colorizer::PoseSample> color_poses =
      (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom)
          ? snap.own_poses
          : snap.poses;
  cv::Mat gray_for_photo;
  // #region debug-point WCM: walk-color-misalignment 逐帧取证（仅观察，不改逻辑）
  const bool dbg_on = opt_.debug_pose && std::getenv("WCM_DEBUG") != nullptr;
  const double dbg_t0 = [] {
    const char* s = std::getenv("WCM_T0");
    return s ? std::atof(s) : 0.0;
  }();
  const bool dbg_auto_t0 = dbg_t0 == 0.0;
  double dbg_rel = dbg_auto_t0 ? -1.0 : (t_cloud - dbg_t0);
  if (dbg_on && dbg_auto_t0) {
    static double dbg_first_cloud = -1.0;
    if (dbg_first_cloud < 0.0) dbg_first_cloud = t_cloud;
    dbg_rel = t_cloud - dbg_first_cloud;
  }
  const double dbg_t1 = [] {
    const char* s = std::getenv("WCM_T1");
    return s ? std::atof(s) : 23.0;
  }();
  const std::string dbg_dir = [] {
    const char* s = std::getenv("WCM_DIR");
    return s ? std::string(s) : std::string("/tmp/wcm_frames");
  }();
  Eigen::Matrix4d T_wc_before_photo = T_wc_img;
  // #endregion debug-point WCM
  if (opt_.photo_refine && !frame.image.empty()) {
    cv::cvtColor(frame.image, gray_for_photo, cv::COLOR_BGR2GRAY);
    bool ok = false;
    if (opt_.photo_map_anchor) {
      // 地图锚定：绝对参考，慢漂移显式可见；默认同时用于着色与建图，
      // photo_map_geometry=false 时仅改变取色投影。
      T_wc_img = refineColorPoseMap(gray_for_photo, T_wl_cloud, frame.points_lidar,
                                    T_wc_img, ok);
      if (ok && opt_.photo_map_geometry) {
        T_wl_use = T_wc_img * T_lc_.inverse();
        color_poses.clear();
        color_poses.push_back(colorizer::PoseSample{t_cloud - 1e-3, T_wl_use});
        color_poses.push_back(colorizer::PoseSample{t_cloud + 1e-3, T_wl_use});
      }
    } else {
      const double photo_dt = t_cloud - photo_prev_stamp_;
      if (photo_dt > 0.0 && photo_dt <= 0.5) {
        T_wc_img = refineColorPose(gray_for_photo, t_cloud, T_wl_cloud,
                                   frame.points_lidar, T_wc_img, ok);
      }
      if (ok && opt_.photo_refine_geometry) {
        T_wl_use = T_wc_img * T_lc_.inverse();
        color_poses.clear();
        color_poses.push_back(colorizer::PoseSample{t_cloud - 1e-3, T_wl_use});
        color_poses.push_back(colorizer::PoseSample{t_cloud + 1e-3, T_wl_use});
      }
      updatePhotoReference(gray_for_photo, ok ? T_wc_img : (T_wl_img * T_lc_));
    }
  }
  options.T_cl = T_wc_img.inverse();  // 实现语义为 T_cw

  if (!opt_.color_pose_dump_dir.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(opt_.color_pose_dump_dir, ec);
    static std::atomic<std::uint64_t> pose_dump_counter{0};
    const auto index = pose_dump_counter.fetch_add(1);
    std::ofstream out(std::filesystem::path(opt_.color_pose_dump_dir) /
                      ("color_pose_" + std::to_string(index) + ".txt"));
    if (out.is_open()) {
      out << std::fixed << std::setprecision(12) << "t_cloud " << t_cloud
          << " t_img " << t_img << "\n";
      const Eigen::Matrix4d* pose_mats[2] = {&T_wc_lio, &T_wc_img};
      for (const Eigen::Matrix4d* M : pose_mats) {
        for (int r = 0; r < 4; ++r) {
          for (int c = 0; c < 4; ++c) out << (*M)(r, c) << (c == 3 ? '\n' : ' ');
        }
      }
    }
  }

  if (opt_.debug_texture_dump && opt_.texture_dump_stride > 0 &&
      !opt_.texture_dump_dir.empty()) {
    static std::atomic<std::uint64_t> dump_counter{0};
    const std::uint64_t n = dump_counter.fetch_add(1) + 1;
    if (n % static_cast<std::uint64_t>(opt_.texture_dump_stride) == 0) {
      dumpTextureFrame(frame, T_wl_cloud, T_wc_lio, T_wc_img);
    }
  }

  colorizer::TimedImage image;
  image.image = frame.image;
  image.exposure_mid_stamp = frame.t_img;
  image.arrival_stamp = frame.t_img;
  image.valid = true;
  std::vector<colorizer::TimedImage> images_for_frame{std::move(image)};
  std::vector<double> point_stamps(frame.points_lidar.size(), t_cloud);

  // Optional bounded old-map reprojection.  These points are only extra color
  // observations; accumulateColoredMap receives their world positions separately
  // through a parallel colored vector and never appends them to the PCD geometry.
  std::vector<Eigen::Vector3f> map_reproj_lidar;
  if (opt_.online_map_reproject_max_points > 0) {
    map_reproj_lidar = selectMapReprojectionPoints(T_wl_cloud, frame.points_lidar);
  }
  std::vector<Eigen::Vector3f> combined_points = frame.points_lidar;
  combined_points.insert(combined_points.end(), map_reproj_lidar.begin(),
                          map_reproj_lidar.end());
  std::vector<double> combined_stamps(combined_points.size(), t_cloud);

  const colorizer::ColorizerPipeline pipeline(options);
  const auto t_proj0 = std::chrono::steady_clock::now();
  colorizer::ColorizerPipeline::Stats stage_stats;
  const bool raw_distorted_sampling =
      opt_.color_raw_distorted_sampling && opt_.color_undistort_enabled &&
      !opt_.visual_localization_enabled;
  std::vector<colorizer::ColoredPoint> colored;
  bool color_process_failed = false;
  if (opt_.color_fault_mode == 1) {
    color_process_failed = true;
    stat_color_fault_injected_.fetch_add(1, std::memory_order_relaxed);
    stat_color_process_exception_.fetch_add(1, std::memory_order_relaxed);
    logThrottled("color_fault", 1000, LogLevel::kWarn,
                 "[FaultInjection] colorizer failure; drop only this color frame");
  } else {
    try {
      colored = pipeline.process(
          combined_points, combined_stamps, images_for_frame, color_poses,
          &stage_stats, raw_distorted_sampling ? &distortion_ : nullptr);
    } catch (const std::exception& e) {
      color_process_failed = true;
      stat_color_process_exception_.fetch_add(1, std::memory_order_relaxed);
      logThrottled("color_exception", 1000, LogLevel::kError,
                   std::string("Colorizer exception isolated: ") + e.what());
    } catch (...) {
      color_process_failed = true;
      stat_color_process_exception_.fetch_add(1, std::memory_order_relaxed);
      logThrottled("color_exception", 1000, LogLevel::kError,
                   "Colorizer unknown exception isolated");
    }
  }
  const auto t_proj1 = std::chrono::steady_clock::now();
  auto add_stage = [](std::size_t& total, std::size_t value) { total += value; };
  add_stage(color_stage_total_.input, stage_stats.input);
  add_stage(color_stage_total_.pose_fail, stage_stats.pose_fail);
  add_stage(color_stage_total_.behind_or_outside_frustum,
            stage_stats.behind_or_outside_frustum);
  add_stage(color_stage_total_.fov_reject, stage_stats.fov_reject);
  add_stage(color_stage_total_.hits, stage_stats.hits);
  add_stage(color_stage_total_.depth_edge_reject, stage_stats.depth_edge_reject);
  add_stage(color_stage_total_.occlusion_reject, stage_stats.occlusion_reject);
  add_stage(color_stage_total_.low_quality_reject, stage_stats.low_quality_reject);
  add_stage(color_stage_total_.rgb_assign_fail, stage_stats.rgb_assign_fail);
  add_stage(color_stage_total_.assigned, stage_stats.assigned);
  if (opt_.debug_visual) {
    char stage_buf[512];
    std::snprintf(
        stage_buf, sizeof(stage_buf),
        "[color-stage] t=%.3f in=%zu pose_fail=%zu outside=%zu fov=%zu hits=%zu "
        "edge=%zu occ=%zu lowq=%zu rgbfail=%zu assigned=%zu",
        t_cloud, stage_stats.input, stage_stats.pose_fail,
        stage_stats.behind_or_outside_frustum, stage_stats.fov_reject,
        stage_stats.hits, stage_stats.depth_edge_reject,
        stage_stats.occlusion_reject, stage_stats.low_quality_reject,
        stage_stats.rgb_assign_fail, stage_stats.assigned);
    logThrottled("color_stage", 1000, LogLevel::kInfo, stage_buf);
  }
  if (colored.empty()) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "彩色点云为空（t_cloud=%.4f t_img=%.4f）", t_cloud,
                  t_img);
    logThrottled("empty_colored", 5000, LogLevel::kWarn, buf);
  }

  std::vector<colorizer::ColoredPoint> current_colored;
  if (colored.size() >= frame.points_lidar.size()) {
    current_colored.assign(colored.begin(),
                           colored.begin() +
                               static_cast<std::ptrdiff_t>(frame.points_lidar.size()));
  } else {
    // Contract guard: early colorizer failure may return no per-point output.
    // Preserve the missing geometry as uncolored instead of silently dropping it.
    current_colored.resize(frame.points_lidar.size());
    for (std::size_t i = 0; i < frame.points_lidar.size(); ++i) {
      current_colored[i].xyz = frame.points_lidar[i];
      if (i < colored.size()) current_colored[i] = colored[i];
    }
  }
  std::size_t colored_count = 0;
  for (const auto& p : current_colored) {
    if (p.quality > 0.0F) {
      ++colored_count;
    }
  }
  const std::size_t frame_no =
      stat_colored_frames_.fetch_add(1, std::memory_order_relaxed) + 1;
  last_colored_cloud_stamp_ = t_cloud;
  if (opt_.debug_visual) {
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "彩色: t_cloud=%.4f t_pair=%.4f t_img=%.4f(offset=%+.3f) "
                  "dt_pair_cloud=%+.4f dt_img_cloud=%+.4f %zu/%zu 点上色 帧#%zu 待处理=%zu",
                  t_cloud, frame.t_pair, t_img, img_time_offset_.load(), frame.t_pair - t_cloud,
                  t_img - t_cloud, colored_count, colored.size(), frame_no,
                  pending_color_.size());
    logThrottled("color_frame", 1000, LogLevel::kInfo, buf);
  }

  // #region debug-point WCM: 逐帧位姿/图像配对/photo 修正 + 投影叠加取证
  if (dbg_on && dbg_rel >= 2.0 && dbg_rel <= dbg_t1) {
    static double dbg_prev_t = -1.0;
    static Eigen::Matrix4d dbg_prev_cloud = Eigen::Matrix4d::Identity();
    static Eigen::Matrix4d dbg_prev_img = Eigen::Matrix4d::Identity();
    const auto dbg_dpose = [](const Eigen::Matrix4d& a, const Eigen::Matrix4d& b,
                              double& dt_m, double& dr_deg) {
      dt_m = (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm();
      const Eigen::Matrix3d dR =
          a.block<3, 3>(0, 0) * b.block<3, 3>(0, 0).transpose();
      dr_deg = Eigen::AngleAxisd(dR).angle() * 180.0 / M_PI;
    };
    double dc_t = 0, dc_r = 0, di_t = 0, di_r = 0;
    if (dbg_prev_t > 0 && std::abs(t_cloud - dbg_prev_t) < 0.5) {
      dbg_dpose(T_wl_cloud, dbg_prev_cloud, dc_t, dc_r);
      dbg_dpose(T_wc_img, dbg_prev_img, di_t, di_r);
    }
    const Eigen::Matrix4d dphoto = T_wc_img * T_wc_before_photo.inverse();
    const double photo_t = dphoto.block<3, 1>(0, 3).norm();
    const double photo_r =
        Eigen::AngleAxisd(dphoto.block<3, 3>(0, 0)).angle() * 180.0 / M_PI;
    char dbgbuf[512];
    std::snprintf(dbgbuf, sizeof(dbgbuf),
                  "[DBGCOLOR] rel=%.3f cloud=%.4f pair=%.4f img=%.4f "
                  "dt_pair=%+.4f dt_imgcloud=%+.4f | dTcloud=%.4fm/%.3fdeg "
                  "dTimg=%.4fm/%.3fdeg | dphoto=%.4fm/%.3fdeg | "
                  "cloud_t=(%.3f,%.3f,%.3f) img_t=(%.3f,%.3f,%.3f) "
                  "pts=%zu colored=%zu",
                  dbg_rel, t_cloud, frame.t_pair, t_img, frame.t_pair - t_cloud,
                  t_img - t_cloud, dc_t, dc_r, di_t, di_r, photo_t, photo_r,
                  T_wl_cloud(0, 3), T_wl_cloud(1, 3), T_wl_cloud(2, 3),
                  T_wc_img(0, 3), T_wc_img(1, 3), T_wc_img(2, 3),
                  frame.points_lidar.size(), colored_count);
    log(LogLevel::kInfo, dbgbuf);

    std::error_code dbg_ec;
    std::filesystem::create_directories(dbg_dir, dbg_ec);
    char name[128];
    std::snprintf(name, sizeof(name), "f%04zu_rel%05.2f", frame_no, dbg_rel);
    const std::string stem = dbg_dir + "/" + name;
    if (!frame.image.empty()) {
      cv::Mat overlay = frame.image.clone();
      const Eigen::Matrix3d R_cw = T_wc_img.block<3, 3>(0, 0).transpose();
      const Eigen::Vector3d t_cw = -R_cw * T_wc_img.block<3, 1>(0, 3);
      int drawn = 0;
      for (const auto& cp : colored) {
        if (cp.quality <= 0.0F) continue;
        const Eigen::Vector3d p_w =
            T_wl_cloud.block<3, 3>(0, 0) * cp.xyz.cast<double>() +
            T_wl_cloud.block<3, 1>(0, 3);
        const Eigen::Vector3d p_c = R_cw * p_w + t_cw;
        if (p_c.z() <= 0.2) continue;
        const double u = opt_.intrinsics.fx * p_c.x() / p_c.z() + opt_.intrinsics.cx;
        const double v = opt_.intrinsics.fy * p_c.y() / p_c.z() + opt_.intrinsics.cy;
        if (u < 0 || u >= overlay.cols || v < 0 || v >= overlay.rows) continue;
        const int b = static_cast<int>(cp.rgb.z());
        const int g = static_cast<int>(cp.rgb.y());
        const int r = static_cast<int>(cp.rgb.x());
        cv::circle(overlay, cv::Point(static_cast<int>(u), static_cast<int>(v)), 1,
                   cv::Scalar(b, g, r), -1);
        if (++drawn >= 60000) break;
      }
      cv::putText(overlay, name, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                  cv::Scalar(0, 255, 255), 1);
      cv::imwrite(stem + "_overlay.png", overlay);
      cv::imwrite(stem + "_img.png", frame.image);
    }
    // 该帧彩色点（LiDAR 系, xyz + rgb），供离线与 LIO 点云逐点对照。
    FILE* fp = std::fopen((stem + "_frame.txt").c_str(), "w");
    if (fp != nullptr) {
      std::fprintf(fp, "# rel=%.4f t_cloud=%.4f t_img=%.4f photo_t=%.5f photo_r=%.4f\n",
                   dbg_rel, t_cloud, t_img, photo_t, photo_r);
      std::fprintf(fp, "# T_wl_cloud\n");
      for (int r = 0; r < 4; ++r) {
        std::fprintf(fp, "# %.9f %.9f %.9f %.9f\n", T_wl_cloud(r, 0), T_wl_cloud(r, 1),
                     T_wl_cloud(r, 2), T_wl_cloud(r, 3));
      }
      const auto write_pose = [&](const char* label, const Eigen::Matrix4d& T) {
        std::fprintf(fp, "# %s\n", label);
        for (int r = 0; r < 4; ++r) {
          std::fprintf(fp, "# %.12f %.12f %.12f %.12f\n",
                       T(r, 0), T(r, 1), T(r, 2), T(r, 3));
        }
      };
      write_pose("T_wc_lio", T_wc_lio);
      write_pose("T_wc_visual_before_photo", T_wc_before_photo);
      write_pose("T_wc_img", T_wc_img);
      std::fprintf(fp, "# fx=%.6f fy=%.6f cx=%.6f cy=%.6f width=%d height=%d\n",
                   opt_.intrinsics.fx, opt_.intrinsics.fy,
                   opt_.intrinsics.cx, opt_.intrinsics.cy,
                   frame.image.empty() ? 0 : frame.image.cols,
                   frame.image.empty() ? 0 : frame.image.rows);
      for (const auto& cp : current_colored) {
        if (cp.quality <= 0.0F) continue;
        std::fprintf(fp, "%.6f %.6f %.6f %.0f %.0f %.0f %d\n", cp.xyz.x(), cp.xyz.y(),
                     cp.xyz.z(), cp.rgb.x(), cp.rgb.y(), cp.rgb.z(),
                     cp.highlight ? 1 : 0);
      }
      std::fclose(fp);
    }
    dbg_prev_t = t_cloud;
    dbg_prev_cloud = T_wl_cloud;
    dbg_prev_img = T_wc_img;
  }
  // #endregion debug-point WCM

  // 高光点并入主彩色点云：highlight 点保留采样原色，视为有效颜色一起累积，
  // 不再单独落盘（appendHighlight 在下方跳过）。
  const std::vector<colorizer::ColoredPoint>* map_points = &current_colored;
  std::vector<colorizer::ColoredPoint> merged_highlight;
  if (opt_.merge_highlight_into_colored) {
    merged_highlight = current_colored;
    for (auto& p : merged_highlight) {
      if (p.quality <= 0.0F && p.highlight) {
        p.quality = 1.0F;
      }
    }
    map_points = &merged_highlight;
  }
  std::vector<colorizer::ColoredPoint> extra_map_colored;
  if (!map_reproj_lidar.empty() && colored.size() == combined_points.size()) {
    extra_map_colored.assign(colored.begin() +
                                 static_cast<std::ptrdiff_t>(frame.points_lidar.size()),
                             colored.end());
  }
  const std::size_t archived_colored = accumulateColoredMap(
      *map_points, t_cloud, snap, frame.image, T_wc_img,
      (opt_.photo_refine &&
       (opt_.photo_refine_geometry ||
        (opt_.photo_map_anchor && opt_.photo_map_geometry)))
          ? &T_wl_use
          : nullptr,
      extra_map_colored.empty() ? nullptr : &extra_map_colored);
  // #region debug-point D: per-frame acquisition order, point indices and poses
  if (!opt_.color_pose_diag_csv.empty()) {
    std::string trace_path = opt_.color_pose_diag_csv;
    const std::size_t slash = trace_path.find_last_of("/\\");
    if (slash != std::string::npos) {
      trace_path = trace_path.substr(0, slash + 1) + "a_color_frame_trace.csv";
      std::ofstream trace(trace_path, std::ios::app);
      if (trace.is_open()) {
        static std::size_t color_frame_trace_rows = 0;
        if (color_frame_trace_rows++ == 0) {
          trace << std::setprecision(17)
                << "t_cloud,t_img,t_pair,input_points,colored_points,"
                   "map_size_after,cloud_img_dp_mm,cloud_img_dr_deg,"
                   "cloud_accum_dp_mm,cloud_accum_dr_deg,"
                   "T_cloud_tx,T_cloud_ty,T_cloud_tz,"
                   "T_img_tx,T_img_ty,T_img_tz,"
                   "T_accum_tx,T_accum_ty,T_accum_tz\n";
        }
        Eigen::Matrix4d T_accum = T_wl_cloud;
        if (opt_.photo_refine &&
            (opt_.photo_refine_geometry ||
             (opt_.photo_map_anchor && opt_.photo_map_geometry))) {
          T_accum = T_wl_use;
        }
        const auto pose_delta = [](const Eigen::Matrix4d& a,
                                    const Eigen::Matrix4d& b,
                                    double& dp_mm, double& dr_deg) {
          dp_mm = (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm() * 1000.0;
          const Eigen::Matrix3d dR =
              a.block<3, 3>(0, 0) * b.block<3, 3>(0, 0).transpose();
          dr_deg = Eigen::AngleAxisd(
                       Eigen::Quaterniond(dR).normalized())
                       .angle() *
                   180.0 / M_PI;
        };
        double cloud_img_dp = 0, cloud_img_dr = 0;
        double cloud_acc_dp = 0, cloud_acc_dr = 0;
        pose_delta(T_wl_cloud, T_wl_img, cloud_img_dp, cloud_img_dr);
        pose_delta(T_wl_cloud, T_accum, cloud_acc_dp, cloud_acc_dr);
        trace << std::setprecision(17) << t_cloud << ',' << t_img << ','
              << frame.t_pair << ',' << frame.points_lidar.size() << ','
              << colored_count << ',' << colored_map_.size() << ','
              << cloud_img_dp << ',' << cloud_img_dr << ',' << cloud_acc_dp << ','
              << cloud_acc_dr << ',' << T_wl_cloud(0, 3) << ','
              << T_wl_cloud(1, 3) << ',' << T_wl_cloud(2, 3) << ','
              << T_wl_img(0, 3) << ',' << T_wl_img(1, 3) << ','
              << T_wl_img(2, 3) << ',' << T_accum(0, 3) << ','
              << T_accum(1, 3) << ',' << T_accum(2, 3) << '\n';
      }
    }
  }
  // #endregion debug-point D
  // 本帧没拿到颜色的点：因高光被拒的进高光地图，其余（视场外/遮挡/采样失败）
  // 进未染色地图。两批互斥，避免同一点在两份文件里重复。
  std::size_t accounted_colored = 0;
  for (const auto& p : current_colored) {
    if (p.quality > 0.0F ||
        (opt_.merge_highlight_into_colored && p.highlight)) {
      ++accounted_colored;
    }
  }
  std::size_t uncolored_count = 0;
  std::size_t highlight_count = 0;
  std::size_t archived_uncolored = 0;
  std::size_t archived_highlight = 0;
  if (colored.empty() && color_process_failed) {
    uncolored_count = frame.points_lidar.size();
    archived_uncolored = appendUncolored(
        frame.points_lidar, t_cloud, snap,
        frame.has_scan_T_wl ? &frame.scan_T_wl : nullptr);
  } else {
    std::vector<Eigen::Vector3f> rest;
    std::vector<Eigen::Vector3f> hl_points;
    std::vector<Eigen::Vector3f> hl_colors;
    for (const auto& p : current_colored) {
      const bool merged_highlight =
          opt_.merge_highlight_into_colored && p.highlight;
      if (p.quality > 0.0F || merged_highlight) {
        continue;
      }
      if (p.highlight) {
        hl_points.push_back(p.xyz);
        hl_colors.push_back(p.rgb);
        ++highlight_count;
      } else {
        rest.push_back(p.xyz);
        ++uncolored_count;
      }
    }
    archived_uncolored = appendUncolored(
        rest, t_cloud, snap, frame.has_scan_T_wl ? &frame.scan_T_wl : nullptr);
    if (!opt_.merge_highlight_into_colored) {
      archived_highlight = appendHighlight(
          hl_points, hl_colors, t_cloud, snap,
          frame.has_scan_T_wl ? &frame.scan_T_wl : nullptr);
    }
  }
  writeColorAccountingRow(t_cloud, frame.points_lidar.size(), accounted_colored,
                          uncolored_count, highlight_count, true,
                          archived_colored, archived_uncolored, archived_highlight);
  const auto t_acc1 = std::chrono::steady_clock::now();
  publishColoredCloud(colored, t_cloud);
  const auto t_pub1 = std::chrono::steady_clock::now();
  if (opt_.timing_en || opt_.debug_timing) {
    const auto ms = [](std::chrono::steady_clock::time_point a,
                       std::chrono::steady_clock::time_point b) {
      return std::chrono::duration<double, std::milli>(b - a).count();
    };
    char buf[192];
    std::snprintf(buf, sizeof(buf), "[彩色耗时] 投影=%.1f 累积=%.1f 发布=%.1f ms (点数=%zu 缓存位姿=%zu)",
                  ms(t_proj0, t_proj1), ms(t_proj1, t_acc1), ms(t_acc1, t_pub1),
                  frame.points_lidar.size(), snap.poses.size());
    logThrottled("color_cost", 1000, LogLevel::kInfo, buf);
  }
  return true;
}

void VisualPipeline::writeColorAccountingRow(double stamp, std::size_t input,
                                               std::size_t colored,
                                               std::size_t uncolored,
                                               std::size_t highlighted,
                                               bool completed,
                                               std::size_t archived_colored,
                                               std::size_t archived_uncolored,
                                               std::size_t archived_highlighted) {
  if (!color_accounting_file_ || !color_accounting_file_.is_open()) return;
  const auto& s = color_stage_total_;
  color_accounting_file_
      << std::setprecision(17) << stamp << ',' << input << ',' << colored << ','
      << uncolored << ',' << highlighted << ',' << (completed ? 1 : 0) << ','
      << s.input << ',' << s.pose_fail << ','
      << s.behind_or_outside_frustum << ',' << s.fov_reject << ',' << s.hits << ','
      << s.depth_edge_reject << ',' << s.occlusion_reject << ','
      << s.low_quality_reject << ',' << s.rgb_assign_fail << ',' << s.assigned << ','
      << stat_input_dropped_.load(std::memory_order_relaxed) << ','
      << stat_drop_pose_.load(std::memory_order_relaxed) << ','
      << archived_colored << ',' << archived_uncolored << ','
      << archived_highlighted << ','
      << (input >= archived_colored + archived_uncolored + archived_highlighted
              ? input - archived_colored - archived_uncolored - archived_highlighted
              : 0)
      << '\n';
  if ((++color_accounting_rows_ % 25) == 0) color_accounting_file_.flush();
}

void VisualPipeline::closeColorAccounting() {
  if (color_accounting_file_.is_open()) {
    color_accounting_file_.flush();
    color_accounting_file_.close();
  }
}

// ============================================================================
// 位姿查询
// ============================================================================

bool VisualPipeline::poseAtFromCache(const std::vector<colorizer::PoseSample>& cache,
                                     double stamp, Eigen::Matrix4d& T_wl,
                                     bool clamp_future) const {
  if (cache.empty()) {
    return false;
  }
  const colorizer::PoseSample* newest = &cache.front();
  for (const auto& sample : cache) {
    if (sample.stamp > newest->stamp) {
      newest = &sample;
    }
  }
  if (stamp > newest->stamp) {
    if (!clamp_future) {
      return false;
    }
    // 硬件级触发同步：最新采样就是当前可用位姿，直接取，绝不推迟到下一帧。
    T_wl = newest->T_wl;
    return true;
  }

  colorizer::LidarPoseInterpolator interpolator(
      colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
  for (const auto& sample : cache) {
    interpolator.addSample(sample);
  }
  return interpolator.poseAt(stamp, T_wl);
}

bool VisualPipeline::poseAtStamp(double stamp, Eigen::Matrix4d& T_wl,
                                 bool clamp_future) const {
  return poseAtFromCache(opt_.color_use_own_odom ? own_pose_cache_ : pose_cache_, stamp,
                         T_wl, clamp_future);
}

bool VisualPipeline::camPoseAtStamp(double stamp, Eigen::Matrix4d& T_wl) const {
  if (cam_pose_cache_.empty()) {
    return poseAtStamp(stamp, T_wl);  // 未配置独立相机位姿源：沿用旧行为
  }
  double newest = -std::numeric_limits<double>::max();
  for (const auto& sample : cam_pose_cache_) {
    newest = std::max(newest, sample.stamp);
  }
  if (stamp > newest) {
    return false;  // 未来时刻：由调用方延后重试
  }
  colorizer::LidarPoseInterpolator interpolator(
      colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
  for (const auto& sample : cam_pose_cache_) {
    interpolator.addSample(sample);
  }
  return interpolator.poseAt(stamp, T_wl);
}

bool VisualPipeline::poseAtStampCorrected(double stamp, Eigen::Matrix4d& T_wl,
                                          bool clamp_future) const {
  return correctedPoseAtStamp(stamp, T_wl, clamp_future);
}

bool VisualPipeline::correctedPoseAtStamp(double stamp, Eigen::Matrix4d& T_wl,
                                          bool clamp_future) const {
  Eigen::Matrix4d T_lio = Eigen::Matrix4d::Identity();
  if (!poseAtFromCache(pose_cache_, stamp, T_lio, clamp_future)) {
    return false;
  }
  Eigen::Matrix4d T_delta = Eigen::Matrix4d::Identity();
  if (!interpolatePoseCorrection(correction_cache_, stamp, T_delta)) {
    return false;
  }
  T_wl = T_delta * T_lio;
  return T_wl.allFinite();
}

void VisualPipeline::rememberPoseCorrection(double stamp,
                                            const Eigen::Matrix4d& T_delta) {
  rememberPoseCorrectionSample(correction_cache_, stamp, T_delta,
                               static_cast<std::size_t>(opt_.max_pose_samples));
}

// ---- 着色线程版本：查镜像缓存快照，插值/clamp 语义与 worker 版完全一致 ----

bool VisualPipeline::poseAtStampColor(const ColorSnapshot& snap, double stamp,
                                      Eigen::Matrix4d& T_wl, bool clamp_future) const {
  // Camera-only TUM/external sources are handled by camPoseAtStampColor. This
  // selector controls the trajectory used to move body points into world.
  const bool use_own = opt_.color_use_own_odom ||
                       opt_.color_geometry_use_own_odom;
  return poseAtFromCache(use_own ? snap.own_poses : snap.poses, stamp,
                         T_wl, clamp_future);
}

bool VisualPipeline::camPoseAtStampColor(const ColorSnapshot& snap, double stamp,
                                         Eigen::Matrix4d& T_wl) const {
  if (opt_.color_tum_pose_source) {
    if (stamp < tum_color_poses_.front().stamp ||
        stamp > tum_color_poses_.back().stamp) return false;
    colorizer::LidarPoseInterpolator interpolator(
        colorizer::LidarPoseInterpolator::Options{0.25});
    for (const auto& sample : tum_color_poses_) {
      if (sample.stamp >= stamp - 0.3 && sample.stamp <= stamp + 0.3)
        interpolator.addSample(sample);
    }
    if (interpolator.poseAt(stamp, T_wl)) return true;
    return poseAtStampColor(snap, stamp, T_wl);
  }
  if (opt_.color_external_cam_pose) {
    if (snap.cam_poses.empty()) return false;
    double oldest = std::numeric_limits<double>::max();
    double newest = -std::numeric_limits<double>::max();
    for (const auto& sample : snap.cam_poses) {
      oldest = std::min(oldest, sample.stamp);
      newest = std::max(newest, sample.stamp);
    }
    if (stamp < oldest || stamp > newest) return false;
    colorizer::LidarPoseInterpolator interpolator(
        colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
    for (const auto& sample : snap.cam_poses) interpolator.addSample(sample);
    return interpolator.poseAt(stamp, T_wl);
  }
  if (opt_.color_feature_pose_refine || opt_.color_use_factor_pose) {
    // 每个图像曝光时刻最多一个独立修正节点。这里必须精确取本帧结果，不能在
    // 相邻图像的修正量之间插值，否则稀疏接受帧的旋转会泄漏到拒绝帧。
    std::vector<ColorPoseSample> exact_samples;
    exact_samples.reserve(snap.cam_poses.size());
    for (const auto& sample : snap.cam_poses) {
      exact_samples.push_back(ColorPoseSample{sample.stamp, sample.T_wl});
    }
    if (lookupExactColorPose(exact_samples, stamp, T_wl)) {
      if (opt_.debug_visual || opt_.color_use_factor_pose) {
          Eigen::Matrix4d T_lio = Eigen::Matrix4d::Identity();
          poseAtStampColor(snap, stamp, T_lio);
          const Eigen::Matrix3d dR =
              T_wl.block<3, 3>(0, 0) * T_lio.block<3, 3>(0, 0).transpose();
          const double dr = Eigen::AngleAxisd(
              Eigen::Quaterniond(dR).normalized()).angle() * 180.0 / M_PI;
          const double dp = (T_wl.block<3, 1>(0, 3) -
                             T_lio.block<3, 1>(0, 3)).norm() * 1000.0;
          char buf[192];
          std::snprintf(buf, sizeof(buf),
                        "[cam-pose-query] t=%.6f exact=1 dR=%.5fdeg dp=%.3fmm",
                        stamp, dr, dp);
          if (!opt_.color_pose_diag_csv.empty()) {
            std::ofstream csv(std::filesystem::path(opt_.color_pose_diag_csv)
                                  .replace_filename("cam_query.csv"),
                              std::ios::app);
            std::lock_guard<std::mutex> lock(cam_query_diag_mutex_);
            if (csv.is_open()) {
              if (cam_query_diag_rows_++ == 0) csv << "stamp,dR_deg,dp_mm\n";
              csv << std::fixed << std::setprecision(9) << stamp << ',' << dr << ',' << dp << '\n';
            }
          }
      }
      return true;
    }
    // The feature worker may publish this image's result after the color
    // worker's first snapshot. Do not permanently substitute LIO here: that
    // would silently discard every accepted correction on the usual one-frame
    // processing lag. colorizeFrame() retries on false until the bounded
    // pending-color timeout; no neighboring correction is interpolated.
    return false;
  }
  if (snap.cam_poses.empty()) {
    return poseAtStampColor(snap, stamp, T_wl);  // 未配置独立相机位姿源：沿用旧行为
  }
  double oldest = std::numeric_limits<double>::max();
  double newest = -std::numeric_limits<double>::max();
  for (const auto& sample : snap.cam_poses) {
    oldest = std::min(oldest, sample.stamp);
    newest = std::max(newest, sample.stamp);
  }
  if (stamp < oldest || stamp > newest) {
    // 新彩色特征路径可能因缺少严格曝光插值而跳过节点；覆盖不完整时回退 LIO，
    // 不能把最新旧样本外推成曝光时刻。旧 visual-debug 保留首节点前回退、
    // 未来节点等待的既有语义。
    if (opt_.color_feature_pose_refine || stamp < oldest) {
      return poseAtStampColor(snap, stamp, T_wl);
    }
    return false;
  }
  colorizer::LidarPoseInterpolator interpolator(
      colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
  for (const auto& sample : snap.cam_poses) {
    interpolator.addSample(sample);
  }
  if (interpolator.poseAt(stamp, T_wl)) {
    return true;
  }
  return opt_.color_feature_pose_refine && poseAtStampColor(snap, stamp, T_wl);
}

// ============================================================================
// 输出与地图累积
// ============================================================================

void VisualPipeline::publishColoredCloud(
    const std::vector<colorizer::ColoredPoint>& points, double stamp) {
  if (opt_.timing_en &&
      img_enqueue_wall_.load().time_since_epoch().count() != 0) {
    latency_timer_.Record(
        "[Img->VisCloud]",
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                  img_enqueue_wall_.load())
            .count());
  }
  ColoredCloudCallback cb;
  {
    std::lock_guard<std::mutex> lk(cb_mutex_);
    cb = colored_cb_;
  }
  if (cb) {
    cb(points, stamp);
  }
}

std::size_t VisualPipeline::accumulateColoredMap(
    const std::vector<colorizer::ColoredPoint>& points, double stamp,
    const ColorSnapshot& snap, const cv::Mat& color_image,
    const Eigen::Matrix4d& T_wc_img, const Eigen::Matrix4d* T_wl_override,
    const std::vector<colorizer::ColoredPoint>* extra_observations) {
  if (points.empty()) {
    return 0;
  }
  // max_colored_map_points=0 表示无限（输出点云不截断；voxmap 上限是 Super-LIO
  // 自己的参数，与此无关）。
  if (opt_.max_colored_map_points > 0 &&
      colored_map_.size() >= opt_.max_colored_map_points) {
    if (!pcd_capacity_warned_) {
      pcd_capacity_warned_ = true;
      log(LogLevel::kWarn, "彩色地图点数达到上限 " +
                               std::to_string(opt_.max_colored_map_points) +
                               "，后续帧不再累积");
    }
    return 0;
  }

  // 与彩色流水线保持一致：点已去畸变到扫描帧头，这里只需在 stamp 时刻取一次 T_wl。
  Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
  if (T_wl_override != nullptr) {
    // 光度精修后的位姿：着色与建图使用同一位姿，避免纹理/几何分家。
    T_wl = *T_wl_override;
  } else {
    colorizer::LidarPoseInterpolator interp(
        colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
    for (const auto& sample :
         (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom)
             ? snap.own_poses
             : snap.poses) {
      interp.addSample(sample);
    }
    if (!interp.poseAt(stamp, T_wl)) {
      // 禁止回退到最新位姿：那会把点云搬到错误时刻的世界系，产生跨帧错位的"重影"。
      stat_drop_accum_.fetch_add(1, std::memory_order_relaxed);
      char buf[160];
      std::snprintf(buf, sizeof(buf), "彩色[丢弃] 累积位姿插值失败: stamp=%.4f 缓存=%zu",
                    stamp, snap.poses.size());
      logThrottled("drop_accum", 5000, LogLevel::kWarn, buf);
      return 0;
    }
  }

  const Eigen::Matrix3d R = T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T_wl.block<3, 1>(0, 3);

  // #region debug-point WCM: 累积位姿 vs 着色位姿逐帧比对（仅观察）
  if (opt_.debug_pose && std::getenv("WCM_DEBUG") != nullptr) {
    static double wcm_acc_t0 = -1.0;
    if (wcm_acc_t0 < 0.0) wcm_acc_t0 = stamp;
    const double rel = stamp - wcm_acc_t0;
    if (rel >= 13.0 && rel <= 23.0 && T_wl_override == nullptr) {
      Eigen::Matrix4d T_ref = Eigen::Matrix4d::Identity();
      poseAtFromCache(snap.poses, stamp, T_ref, false);
      const double dt_m = (T_wl.block<3, 1>(0, 3) - T_ref.block<3, 1>(0, 3)).norm();
      const Eigen::Matrix3d dR = T_wl.block<3, 3>(0, 0) *
                                  T_ref.block<3, 3>(0, 0).transpose();
      const double dr_deg = Eigen::AngleAxisd(dR).angle() * 180.0 / M_PI;
      if (dt_m > 1e-4 || dr_deg > 0.05) {
        char b[256];
        std::snprintf(b, sizeof(b),
                      "[DBGACC] rel=%.3f stamp=%.4f accum_vs_color dt=%.4fm "
                      "dR=%.3fdeg accum_t=(%.3f,%.3f,%.3f) ref_t=(%.3f,%.3f,%.3f)",
                      rel, stamp, dt_m, dr_deg, T_wl(0, 3), T_wl(1, 3), T_wl(2, 3),
                      T_ref(0, 3), T_ref(1, 3), T_ref(2, 3));
        log(LogLevel::kWarn, b);
      }
    }
  }
  // #endregion debug-point WCM

  // ---- 地图锚定光度对齐用的灰度哈希：只存灰度，3 cm 体素，滑动平均 ----
  if (opt_.photo_map_anchor && !map_gray_frozen_) {
    const double kMapInv = map_gray_inv_;
    for (const auto& cp : points) {
      if (cp.quality <= 0.0F) continue;
      const Eigen::Vector3d pw = R * cp.xyz.cast<double>() + t;
      const std::int32_t ix = static_cast<std::int32_t>(std::floor(pw.x() * kMapInv));
      const std::int32_t iy = static_cast<std::int32_t>(std::floor(pw.y() * kMapInv));
      const std::int32_t iz = static_cast<std::int32_t>(std::floor(pw.z() * kMapInv));
      const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 42) ^
                                (static_cast<std::uint64_t>(static_cast<std::uint32_t>(iy)) << 21) ^
                                static_cast<std::uint64_t>(static_cast<std::uint32_t>(iz));
      const float gray = 0.299F * cp.rgb.x() + 0.587F * cp.rgb.y() + 0.114F * cp.rgb.z();
      auto it = map_gray_.find(key);
      if (it == map_gray_.end()) {
        map_gray_.emplace(key, gray);
      } else {
        it->second = 0.8F * it->second + 0.2F * gray;
      }
    }
  }

  // ---- 时间中位数/因果自适应：只统计颜色，几何仍按原逻辑全量 append ----
  std::vector<Eigen::Vector3f> adaptive_rgb(points.size());
  std::vector<std::uint8_t> adaptive_valid(points.size(), 0);
  cv::Mat adaptive_gx, adaptive_gy;
  Eigen::Matrix4d T_cw_adaptive = Eigen::Matrix4d::Identity();
  const bool adaptive = opt_.adaptive_color_fusion && median_map_.enabled() &&
                         !color_image.empty();
  if (adaptive) {
    cv::Mat gray;
    cv::cvtColor(color_image, gray, cv::COLOR_BGR2GRAY);
    cv::Sobel(gray, adaptive_gx, CV_32F, 1, 0, 3);
    cv::Sobel(gray, adaptive_gy, CV_32F, 0, 1, 3);
    T_cw_adaptive = T_wc_img.inverse();
  }
  if (median_map_.enabled()) {
    median_map_.beginFrame();
    auto insert_world_observation = [&](const Eigen::Vector3f& pw,
                                         const Eigen::Vector3f& rgb, float quality) {
      median_map_.insertFrame(pw, rgb, quality);
    };
    if (extra_observations != nullptr) {
      for (const auto& cp : *extra_observations) {
        if (cp.quality <= 0.0F) continue;
        ++stat_map_reproject_colored_;
        const Eigen::Vector3f pw =
            (R * cp.xyz.cast<double>() + t).cast<float>();
        insert_world_observation(pw, cp.rgb, cp.quality);
      }
    }
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto& cp = points[i];
      if (cp.quality <= 0.0F) continue;
      const Eigen::Vector3f pw = (R * cp.xyz.cast<double>() + t).cast<float>();
      if (adaptive) {
        const Eigen::Vector4d pc =
            T_cw_adaptive * pw.cast<double>().homogeneous();
        if (pc.z() > 0.2) {
          const double uf = opt_.colorizer.intrinsics.fx * pc.x() / pc.z() +
                            opt_.colorizer.intrinsics.cx;
          const double vf = opt_.colorizer.intrinsics.fy * pc.y() / pc.z() +
                            opt_.colorizer.intrinsics.cy;
          const int u = static_cast<int>(std::lround(uf));
          const int v = static_cast<int>(std::lround(vf));
          if (u >= 1 && v >= 1 && u < adaptive_gx.cols - 1 &&
              v < adaptive_gx.rows - 1) {
            const float grad = std::hypot(adaptive_gx.at<float>(v, u),
                                          adaptive_gy.at<float>(v, u));
            Eigen::Vector3d resolved;
            // 必须在 insertFrame 之前查询：只允许使用此前帧的历史。
            if (median_map_.adaptiveColorAt(
                    pw, cp.rgb, grad, opt_.adaptive_high_grad,
                    opt_.adaptive_disagree, resolved)) {
              adaptive_rgb[i] = resolved.cast<float>();
              adaptive_valid[i] = 1;
            }
          }
        }
      }
      // 同帧同体素的多个点只更新一个历史 slot，避免单帧主导时间中位数。
      median_map_.insertFrame(pw, cp.rgb, cp.quality);
    }
  }

  const std::size_t room = opt_.max_colored_map_points > 0
                               ? opt_.max_colored_map_points - colored_map_.size()
                               : std::numeric_limits<std::size_t>::max();
  const auto clamp_u8 = [](float v) {
    return static_cast<std::uint8_t>(std::clamp(v, 0.0F, 255.0F));
  };
  // ---- 已建图区域去重：同一 dVox 体素只保留最早的点（先到先得） ----
  // 走动段帧内散布 ~1.3 cm（去畸变残差），重复观测会把静置期已精确着色的
  // 高频纹理（横幅文字笔画 1~3 cm）涂花；体素已被占用则丢弃新点，
  // 静置期的精确点保持主导，未建图区域不受影响。
  const float dedup_inv =
      opt_.map_dedup_voxel > 0.0F ? 1.0F / opt_.map_dedup_voxel : 0.0F;
  std::size_t added = 0;
  for (std::size_t cp_index = 0; cp_index < points.size(); ++cp_index) {
    const auto& cp = points[cp_index];
    if (added >= room) {
      source_sweep_index_invalid_ = true;
      break;
    }
    if (cp.quality <= 0.0F) {
      continue;  // 只保留真正上过色的点
    }
    const Eigen::Vector3f pw = (R * cp.xyz.cast<double>() + t).cast<float>();
    if (dedup_inv > 0.0F) {
      const std::int32_t ix = static_cast<std::int32_t>(std::floor(pw.x() * dedup_inv));
      const std::int32_t iy = static_cast<std::int32_t>(std::floor(pw.y() * dedup_inv));
      const std::int32_t iz = static_cast<std::int32_t>(std::floor(pw.z() * dedup_inv));
      const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 42) ^
                                (static_cast<std::uint64_t>(static_cast<std::uint32_t>(iy)) << 21) ^
                                static_cast<std::uint64_t>(static_cast<std::uint32_t>(iz));
      if (map_dedup_.find(key) != map_dedup_.end()) {
        continue;  // 体素已被占住：先到先得，拒绝走动段散点复涂
      }
      map_dedup_.emplace(key, 1U);
    }
    pcl::PointXYZRGB q;
    q.x = pw.x();
    q.y = pw.y();
    q.z = pw.z();
    q.r = clamp_u8(adaptive_valid[cp_index] ? adaptive_rgb[cp_index].x() : cp.rgb.x());
    q.g = clamp_u8(adaptive_valid[cp_index] ? adaptive_rgb[cp_index].y() : cp.rgb.y());
    q.b = clamp_u8(adaptive_valid[cp_index] ? adaptive_rgb[cp_index].z() : cp.rgb.z());
    q.a = 255;
    colored_map_.push_back(q);
    ++added;
  }

  if (source_sweep_index_file_) {
    const std::size_t end = colored_map_.size();
    const Eigen::Quaterniond q(T_wl.block<3, 3>(0, 0));
    source_sweep_index_file_
        << source_sweep_index_count_ << ',' << std::setprecision(17) << stamp << ','
        << (end - added) << ',' << end << ',' << added << ','
        << T_wl(0, 3) << ',' << T_wl(1, 3) << ',' << T_wl(2, 3) << ','
        << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
        << 0 << ',' << ((opt_.voxel_outlier_filter ||
                         source_sweep_index_invalid_) ? 1 : 0) << '\n';
    ++source_sweep_index_count_;
    // Flush periodically: per-frame lines are tiny, but an aborted replay must
    // still leave enough ranges for partial-window diagnostics.
    if ((source_sweep_index_count_ % 25) == 0) source_sweep_index_file_.flush();
  }

  // 分片落盘：每 N 个真正上过色的帧（或每 N 秒）把一个增量段交给落盘线程
  // （参照 Super-LIO lio.map.save_interval）。段内只含本时间窗新增点，写盘不阻塞工作线程。
  if (shard_mode_ && added > 0) {
    bool due = false;
    if (save_interval_frames_ > 0 && ++frames_since_shard_ >= save_interval_frames_) {
      frames_since_shard_ = 0;
      due = true;
    }
    if (shard_interval_sec_ > 0.0) {
      const auto now = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(now - last_shard_time_).count() >=
          shard_interval_sec_) {
        last_shard_time_ = now;
        due = true;
      }
    }
    if (due) {
      requestColoredMapSave();
      requestUncoloredMapSave();
    }
  }
  return added;
}

std::vector<Eigen::Vector3f> VisualPipeline::selectMapReprojectionPoints(
    const Eigen::Matrix4d& T_wl, const std::vector<Eigen::Vector3f>& current_points) {
  std::vector<Eigen::Vector3f> out;
  const int max_points = opt_.online_map_reproject_max_points;
  if (max_points <= 0 || colored_map_.empty()) return out;

  // Append-only geometry: index just the newly accumulated points.  Rebuilding
  // the whole map every 5k points would make long runs quadratic.
  if (colored_map_.size() < map_reproject_indexed_points_) {
    map_reproject_index_.clear();
    map_reproject_indexed_points_ = 0;
  }
  if (colored_map_.size() > map_reproject_indexed_points_) {
    const float inv = 1.0F / std::max(0.01F, opt_.online_map_reproject_voxel);
    map_reproject_index_.reserve(colored_map_.size() / 4 + 16);
    for (std::size_t i = map_reproject_indexed_points_; i < colored_map_.size(); ++i) {
      const auto& p = colored_map_.points[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const MapVoxelKey key{
          static_cast<std::int32_t>(std::floor(p.x * inv)),
          static_cast<std::int32_t>(std::floor(p.y * inv)),
          static_cast<std::int32_t>(std::floor(p.z * inv))};
      map_reproject_index_.emplace(key, static_cast<std::uint32_t>(i));
    }
    map_reproject_indexed_points_ = colored_map_.size();
  }

  Eigen::Vector3d center = T_wl.block<3, 1>(0, 3);
  if (!current_points.empty()) {
    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    std::size_t n = 0;
    const std::size_t stride = std::max<std::size_t>(1, current_points.size() / 1000);
    for (std::size_t i = 0; i < current_points.size(); i += stride) {
      if (current_points[i].allFinite()) { mean += current_points[i]; ++n; }
    }
    if (n) center = T_wl.block<3, 3>(0, 0) * (mean / static_cast<float>(n)).cast<double>()
                    + T_wl.block<3, 1>(0, 3);
  }

  // Visit only the world-grid cells intersecting the bounding sphere.  This is
  // bounded by radius/voxel rather than scanning the whole map every frame.
  const double radius = std::max(1.0F, opt_.online_map_reproject_radius);
  const double r2 = radius * radius;
  const Eigen::Matrix3d R_wl = T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d t_wl = T_wl.block<3, 1>(0, 3);
  const float inv = 1.0F / std::max(0.01F, opt_.online_map_reproject_voxel);
  const std::size_t cap = static_cast<std::size_t>(max_points);
  out.reserve(std::min(cap, map_reproject_index_.size()));
  std::unordered_set<std::uint32_t> selected;
  const std::size_t stride = std::max<std::size_t>(1, current_points.size() / 3000);
  for (std::size_t ci = 0; ci < current_points.size() && out.size() < cap; ci += stride) {
    const Eigen::Vector3f& plf = current_points[ci];
    if (!plf.allFinite()) continue;
    const Eigen::Vector3d pw = R_wl * plf.cast<double>() + t_wl;
    const int cx = static_cast<int>(std::floor(pw.x() * inv));
    const int cy = static_cast<int>(std::floor(pw.y() * inv));
    const int cz = static_cast<int>(std::floor(pw.z() * inv));
    for (int dx = -1; dx <= 1 && out.size() < cap; ++dx) {
      for (int dy = -1; dy <= 1 && out.size() < cap; ++dy) {
        for (int dz = -1; dz <= 1 && out.size() < cap; ++dz) {
          const auto it = map_reproject_index_.find(MapVoxelKey{cx+dx, cy+dy, cz+dz});
          if (it == map_reproject_index_.end() || !selected.insert(it->second).second) continue;
          const auto& p = colored_map_.points[it->second];
          const Eigen::Vector3d old_w(p.x, p.y, p.z);
          if ((old_w - center).squaredNorm() > r2) continue;
          const Eigen::Vector3d old_l = R_wl.transpose() * (old_w - t_wl);
          if (old_l.z() < 0.3 || old_l.z() > radius) continue;
          out.emplace_back(old_l.cast<float>());
        }
      }
    }
  }
  stat_map_reproject_candidates_ += out.size();
  return out;
}

std::size_t VisualPipeline::appendUncolored(
    const std::vector<Eigen::Vector3f>& points_lidar, double stamp,
    const ColorSnapshot& snap, const Eigen::Matrix4d* scan_T_wl) {
  if (!save_uncolored_ || points_lidar.empty()) {
    return 0;
  }
  const std::size_t cap = opt_.max_colored_map_points;
  if (cap > 0 && uncolored_map_.size() >= cap) {
    if (!uncolored_capacity_warned_) {
      uncolored_capacity_warned_ = true;
      log(LogLevel::kWarn, "未染色地图点数达到上限 " + std::to_string(cap) +
                               "，后续不再累积");
    }
    return 0;
  }
  // 与彩色地图同一位姿口径：stamp 时刻取一次 T_wl，取不到就整帧跳过
  // （不回退最新位姿，避免跨帧错位）。
  colorizer::LidarPoseInterpolator interp(
      colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
  for (const auto& sample :
       (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom)
           ? snap.own_poses
           : snap.poses) {
    interp.addSample(sample);
  }
  Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
  if (!interp.poseAt(stamp, T_wl)) {
    if (scan_T_wl != nullptr && scan_T_wl->allFinite()) {
      T_wl = *scan_T_wl;  // 只用于本帧灰色归档，不用未来/最新位姿替代。
    } else {
      logThrottled("uncolored_pose_fail", 5000, LogLevel::kWarn,
                   "未染色归档缺少扫描时刻位姿，且无 dense 扫描位姿兜底");
      return 0;
    }
  }
  const Eigen::Matrix3d R = T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T_wl.block<3, 1>(0, 3);
  const std::size_t room =
      cap > 0 ? cap - uncolored_map_.size() : std::numeric_limits<std::size_t>::max();
  std::size_t added = 0;
  for (const auto& pl : points_lidar) {
    if (added >= room) {
      break;
    }
    if (!std::isfinite(pl.x()) || !std::isfinite(pl.y()) || !std::isfinite(pl.z())) {
      continue;
    }
    pcl::PointXYZRGB q;
    const Eigen::Vector3f pw = (R * pl.cast<double>() + t).cast<float>();
    q.x = pw.x();
    q.y = pw.y();
    q.z = pw.z();
    q.r = q.g = q.b = 128;  // 灰色占位，CC 里与彩色点区分且黑底可见
    q.a = 255;
    uncolored_map_.push_back(q);
    ++added;
  }
  return added;
}

void VisualPipeline::requestUncoloredMapSave() {
  if (!save_uncolored_) {
    return;
  }
  const std::size_t n = uncolored_map_.size();
  if (n <= uncolored_handed_points_) {
    return;
  }
  ColorSegment seg;
  seg.points.assign(uncolored_map_.points.begin() +
                        static_cast<std::ptrdiff_t>(uncolored_handed_points_),
                    uncolored_map_.points.end());
  seg.points.width = static_cast<std::uint32_t>(seg.points.size());
  seg.points.height = 1;
  seg.points.is_dense = false;
  seg.is_uncolored = true;
  uncolored_handed_points_ = n;
  {
    std::lock_guard<std::mutex> lock(save_mutex_);
    save_segments_.push_back(std::move(seg));
    save_pending_ = true;
  }
  save_cv_.notify_one();
}

void VisualPipeline::saveUncoloredMap() {
  if (!save_uncolored_ || uncolored_map_.empty()) {
    return;
  }
  std::error_code ec;
  std::filesystem::create_directories(opt_.pcd_save_dir, ec);
  if (ec) {
    return;
  }
  const std::string path =
      (std::filesystem::path(opt_.pcd_save_dir) / "super_livo_visual_a_uncolored.pcd")
          .string();
  uncolored_map_.width = static_cast<std::uint32_t>(uncolored_map_.size());
  uncolored_map_.height = 1;
  uncolored_map_.is_dense = false;
  if (opt_.color_fault_mode == 3) {
    stat_color_fault_injected_.fetch_add(1, std::memory_order_relaxed);
    const double sec = std::clamp(opt_.color_fault_save_block_sec, 0.0, 30.0);
    std::this_thread::sleep_for(std::chrono::duration<double>(sec));
  }
  if (pcl::io::savePCDFileBinary(path, uncolored_map_) == 0) {
    log(LogLevel::kInfo, "未染色地图已保存: " + path + "（" +
                             std::to_string(uncolored_map_.size()) + " 点，世界系）");
  } else {
    logThrottled("pcd_save_uncolored", 5000, LogLevel::kWarn, "保存 PCD 失败: " + path);
  }
}

std::size_t VisualPipeline::appendHighlight(
    const std::vector<Eigen::Vector3f>& points_lidar,
    const std::vector<Eigen::Vector3f>& colors, double stamp,
    const ColorSnapshot& snap, const Eigen::Matrix4d* scan_T_wl) {
  if (!save_highlight_ || points_lidar.empty()) {
    return 0;
  }
  const bool has_colors = colors.size() == points_lidar.size();
  const std::size_t cap = opt_.max_colored_map_points;
  if (cap > 0 && highlight_map_.size() >= cap) {
    if (!highlight_capacity_warned_) {
      highlight_capacity_warned_ = true;
      log(LogLevel::kWarn, "高光点云点数达到上限 " + std::to_string(cap) +
                               "，后续不再累积");
    }
    return 0;
  }
  colorizer::LidarPoseInterpolator interp(
      colorizer::LidarPoseInterpolator::Options{pose_history_max_gap_sec_});
  for (const auto& sample :
       (opt_.color_use_own_odom || opt_.color_geometry_use_own_odom)
           ? snap.own_poses
           : snap.poses) {
    interp.addSample(sample);
  }
  Eigen::Matrix4d T_wl = Eigen::Matrix4d::Identity();
  if (!interp.poseAt(stamp, T_wl)) {
    if (scan_T_wl != nullptr && scan_T_wl->allFinite()) {
      T_wl = *scan_T_wl;
    } else {
      return 0;
    }
  }
  const Eigen::Matrix3d R = T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T_wl.block<3, 1>(0, 3);
  const std::size_t room =
      cap > 0 ? cap - highlight_map_.size() : std::numeric_limits<std::size_t>::max();
  std::size_t added = 0;
  for (std::size_t i = 0; i < points_lidar.size(); ++i) {
    if (added >= room) {
      break;
    }
    const Eigen::Vector3f& pl = points_lidar[i];
    if (!std::isfinite(pl.x()) || !std::isfinite(pl.y()) || !std::isfinite(pl.z())) {
      continue;
    }
    pcl::PointXYZRGB q;
    const Eigen::Vector3f pw = (R * pl.cast<double>() + t).cast<float>();
    q.x = pw.x();
    q.y = pw.y();
    q.z = pw.z();
    if (has_colors) {
      // 高光原色：保留采样到的真实颜色，便于后期按颜色/亮度手动分离墙面、灯具。
      const auto clamp_u8 = [](float v) {
        return static_cast<std::uint8_t>(std::clamp(v, 0.0F, 255.0F));
      };
      q.r = clamp_u8(colors[i].x());
      q.g = clamp_u8(colors[i].y());
      q.b = clamp_u8(colors[i].z());
    } else {
      q.r = q.g = q.b = 255;
    }
    q.a = 255;
    highlight_map_.push_back(q);
    ++added;
  }
  return added;
}

void VisualPipeline::requestHighlightMapSave() {
  if (!save_highlight_) {
    return;
  }
  const std::size_t n = highlight_map_.size();
  if (n <= highlight_handed_points_) {
    return;
  }
  ColorSegment seg;
  seg.points.assign(highlight_map_.points.begin() +
                        static_cast<std::ptrdiff_t>(highlight_handed_points_),
                    highlight_map_.points.end());
  seg.points.width = static_cast<std::uint32_t>(seg.points.size());
  seg.points.height = 1;
  seg.points.is_dense = false;
  seg.is_highlight = true;
  highlight_handed_points_ = n;
  {
    std::lock_guard<std::mutex> lock(save_mutex_);
    save_segments_.push_back(std::move(seg));
    save_pending_ = true;
  }
  save_cv_.notify_one();
}

void VisualPipeline::saveHighlightMap() {
  if (!save_highlight_ || highlight_map_.empty()) {
    return;
  }
  std::error_code ec;
  std::filesystem::create_directories(opt_.pcd_save_dir, ec);
  if (ec) {
    return;
  }
  const std::string path =
      (std::filesystem::path(opt_.pcd_save_dir) / "super_livo_visual_a_highlight.pcd")
          .string();
  highlight_map_.width = static_cast<std::uint32_t>(highlight_map_.size());
  highlight_map_.height = 1;
  highlight_map_.is_dense = false;
  if (pcl::io::savePCDFileBinary(path, highlight_map_) == 0) {
    log(LogLevel::kInfo, "高光点云已保存: " + path + "（" +
                             std::to_string(highlight_map_.size()) + " 点，世界系）");
  } else {
    logThrottled("pcd_save_highlight", 5000, LogLevel::kWarn, "保存 PCD 失败: " + path);
  }
}

void VisualPipeline::saveNNColoredMap() {
  if (!opt_.nn_color_transfer) {
    return;
  }
  if (colored_map_.empty()) {
    logThrottled("nn_color", 5000, LogLevel::kWarn,
                 "NN 染色跳过：彩色地图为空，无处借色");
    return;
  }
  std::error_code ec;
  std::filesystem::create_directories(opt_.pcd_save_dir, ec);
  if (ec) {
    return;
  }
  // 未染色/高光两份地图分别借色、各写一份，便于后期手动选区合并。
  const auto dye_and_save = [&](const pcl::PointCloud<pcl::PointXYZRGB>& src,
                                const char* filename, const char* label) {
    if (src.empty()) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZRGB> dyed;
    const auto stats = transferNNColor(colored_map_, src,
                                       opt_.nn_color_transfer_max_dist, dyed);
    const std::string path =
        (std::filesystem::path(opt_.pcd_save_dir) / filename).string();
    dyed.width = static_cast<std::uint32_t>(dyed.size());
    dyed.height = 1;
    dyed.is_dense = false;
    if (pcl::io::savePCDFileBinary(path, dyed) == 0) {
      char buf[288];
      std::snprintf(buf, sizeof(buf),
                    "NN 染色点云(%s)已保存: %s（借色 %zu/%zu 点写入，其余超 %.3f m 未写入）",
                    label, path.c_str(), stats.colored, stats.total,
                    opt_.nn_color_transfer_max_dist);
      log(LogLevel::kInfo, buf);
    } else {
      logThrottled("pcd_save_nn", 5000, LogLevel::kWarn, "保存 PCD 失败: " + path);
    }
  };
  dye_and_save(uncolored_map_, "super_livo_visual_a_nn_colored.pcd", "未染色");
  dye_and_save(highlight_map_, "super_livo_visual_a_nn_highlight.pcd", "高光");
}

std::size_t VisualPipeline::applyVoxelOutlierFilter(
    pcl::PointCloud<pcl::PointXYZRGB>& cloud) const {
  if (!opt_.voxel_outlier_filter || cloud.size() < 16) {
    return 0;
  }
  // 2cm 体素分桶：key = iy<<42 | iz<<21 | ix，各 21bit（±21 km 内无碰撞）。
  // 密度剪枝：悬浮杂点在体素尺度上孤立（所在体素及 26 邻域总点数少），
  // 墙面/文字点连续密集。对"每个体素"先算 27 邻域总点数，再逐点判删。
  constexpr double kInv = 1.0 / 0.02;
  constexpr std::int64_t kOff = 1 << 20;
  constexpr std::uint64_t kMask = (1ull << 21) - 1;
  const int min_nb = opt_.voxel_outlier_min_nb;

  struct VoxelInfo {
    std::vector<std::uint32_t> idx;
    int nb_total = 0;
  };
  std::unordered_map<std::uint64_t, VoxelInfo> grid;
  grid.reserve(cloud.size() / 2 + 8);
  for (std::uint32_t i = 0; i < cloud.size(); ++i) {
    const auto& p = cloud.points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const std::int64_t ix =
        static_cast<std::int64_t>(std::floor(p.x * kInv)) + kOff;
    const std::int64_t iy =
        static_cast<std::int64_t>(std::floor(p.y * kInv)) + kOff;
    const std::int64_t iz =
        static_cast<std::int64_t>(std::floor(p.z * kInv)) + kOff;
    const std::uint64_t key = ((static_cast<std::uint64_t>(iy) & kMask) << 42) |
                              ((static_cast<std::uint64_t>(iz) & kMask) << 21) |
                              (static_cast<std::uint64_t>(ix) & kMask);
    grid[key].idx.push_back(i);
  }
  for (const auto& kv : grid) {
    const std::uint64_t k = kv.first;
    const std::uint64_t iy = (k >> 42) & kMask;
    const std::uint64_t iz = (k >> 21) & kMask;
    const std::uint64_t ix = k & kMask;
    int total = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
          // 邻域坐标回绕在 ±21 km 内不发生（各 21bit，偏移 ±1 只影响低位进位；
          // ix 边界处的进位会撞到 iy 低位，但实际场景坐标远离 ±21 km 边界）。
          const std::uint64_t nk =
              (((iy + dy) & kMask) << 42) | (((iz + dz) & kMask) << 21) |
              ((ix + dx) & kMask);
          auto it = grid.find(nk);
          if (it != grid.end()) {
            total += static_cast<int>(it->second.idx.size());
          }
        }
      }
    }
    grid[k].nb_total = total;
  }

  std::vector<bool> removed(cloud.size(), false);
  std::size_t n_removed = 0;
  for (const auto& kv : grid) {
    if (kv.second.nb_total >= min_nb) {
      continue;
    }
    for (auto i : kv.second.idx) {
      removed[i] = true;
      ++n_removed;
    }
  }
  if (n_removed == 0) {
    return 0;
  }
  // 原地压缩（保序），只挪未删点
  std::size_t w = 0;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (!removed[i]) {
      if (w != i) {
        cloud.points[w] = cloud.points[i];
      }
      ++w;
    }
  }
  cloud.points.resize(w);
  cloud.width = static_cast<std::uint32_t>(w);
  return n_removed;
}

void VisualPipeline::saveColoredMap() {
  if (color_stage_total_.input > 0) {
    const auto& s = color_stage_total_;
    log(LogLevel::kInfo,
        "彩色阶段统计: input=" + std::to_string(s.input) +
        " pose_fail=" + std::to_string(s.pose_fail) +
        " outside=" + std::to_string(s.behind_or_outside_frustum) +
        " fov=" + std::to_string(s.fov_reject) +
        " hits=" + std::to_string(s.hits) +
        " depth_edge=" + std::to_string(s.depth_edge_reject) +
        " occlusion=" + std::to_string(s.occlusion_reject) +
        " low_quality=" + std::to_string(s.low_quality_reject) +
        " rgb_fail=" + std::to_string(s.rgb_assign_fail) +
        " assigned=" + std::to_string(s.assigned) +
        " map_reproj_candidates=" + std::to_string(stat_map_reproject_candidates_) +
        " map_reproj_colored=" + std::to_string(stat_map_reproject_colored_));
  }
  if (colored_map_.empty() || colored_map_.size() == pcd_saved_points_ ||
      colored_map_.size() == async_saved_map_points_) {
    return;
  }

  std::error_code ec;
  std::filesystem::create_directories(opt_.pcd_save_dir, ec);
  if (ec) {
    logThrottled("pcd_dir", 5000, LogLevel::kWarn,
                 "无法创建 PCD 输出目录 " + opt_.pcd_save_dir + ": " + ec.message());
    return;
  }

  const std::string path =
      (std::filesystem::path(opt_.pcd_save_dir) / "super_livo_visual_a_colored.pcd")
          .string();

  // 时间中位数：只回填颜色，几何/点数完全不动（避免体素化把点云变稀）。
  if (median_map_.enabled()) {
    const auto c8 = [](double v) {
      return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0));
    };
    for (auto& p : colored_map_.points) {
      Eigen::Vector3d rgb;
      if (!opt_.adaptive_color_fusion &&
          median_map_.resolveColor(
              Eigen::Vector3f(p.x, p.y, p.z),
              Eigen::Vector3f(p.r, p.g, p.b),
              opt_.median_outlier_distance, opt_.median_min_count, rgb)) {
        p.r = c8(rgb.x());
        p.g = c8(rgb.y());
        p.b = c8(rgb.z());
      }
    }
  }

  colored_map_.width = static_cast<std::uint32_t>(colored_map_.size());
  colored_map_.height = 1;
  colored_map_.is_dense = false;
  const std::size_t filtered = applyVoxelOutlierFilter(colored_map_);
  if (pcl::io::savePCDFileBinary(path, colored_map_) == 0) {
    pcd_saved_points_ = colored_map_.size();
    log(LogLevel::kInfo, "彩色地图已保存: " + path + "（" +
                             std::to_string(colored_map_.size()) + " 点，世界系" +
                             ((opt_.adaptive_color_fusion && median_map_.enabled())
                                  ? "，因果自适应融合色"
                                  : (median_map_.enabled() ? "，时间中位数回填色" : "")) +
                             (filtered > 0 ? ("，体素离群滤除 " + std::to_string(filtered) + " 点")
                                           : "") +
                             "）");
  } else {
    logThrottled("pcd_save", 5000, LogLevel::kWarn, "保存 PCD 失败: " + path);
  }
}

void VisualPipeline::savePose(const Eigen::Matrix4d& T_wl, double stamp, bool corrected) {
  if (opt_.pose_save_interval <= 0) return;
  std::ofstream& file = corrected ? visual_pose_file_ : pose_file_;
  if (!file.is_open()) return;
  std::size_t& count = corrected ? visual_pose_frame_count_ : pose_frame_count_;
  if (count++ % static_cast<std::size_t>(opt_.pose_save_interval) != 0) {
    return;
  }
  const Eigen::Quaterniond q(T_wl.block<3, 3>(0, 0));
  file << std::fixed << std::setprecision(9)
       << stamp << " " << T_wl(0, 3) << " " << T_wl(1, 3) << " " << T_wl(2, 3)
       << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
       << "\n";
}

void VisualPipeline::saveImage(const cv::Mat& bgr, double stamp) {
  if (img_save_dir_resolved_.empty() || opt_.img_save_interval <= 0) {
    return;
  }
  if (opt_.img_save_interval_sec > 0.0) {
    // 按时间抽帧：与相机实际帧率解耦（相机 10 fps、工作线程消费更慢时，
    // 帧号间隔会漂成"每 N 张已消费图"，时间抽帧才能稳定 1 张/秒）。
    // 计时必须用墙钟：消息时间戳在在线时钟标定生效时会从宿主域跳到雷达域。
    const auto now = std::chrono::steady_clock::now();
    if (last_img_save_wall_.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - last_img_save_wall_).count() <
            opt_.img_save_interval_sec) {
      return;
    }
    last_img_save_wall_ = now;
  } else if (img_frame_count_++ % static_cast<std::size_t>(opt_.img_save_interval) != 0) {
    return;
  }
  std::ostringstream name;
  name << std::fixed << std::setprecision(6) << stamp << ".png";
  const std::string path =
      (std::filesystem::path(img_save_dir_resolved_) / name.str()).string();
  std::lock_guard<std::mutex> lock(img_save_mutex_);
  if (img_save_stop_) {
    return;
  }
  // 队列有界：编码慢于抽帧时丢最旧的，守住内存（一帧 1280x1024 的 BGR 约 3.8 MB）。
  constexpr std::size_t kMaxImgSaveQueue = 8;
  while (img_save_queue_.size() >= kMaxImgSaveQueue) {
    img_save_queue_.pop_front();
  }
  // 必须 clone：bgr 通道时输入 Mat 直接引用订阅消息内存（零拷贝，keepalive 是
  // 输入事件而非本队列），事件消费完消息即释放，浅拷贝会在编码线程踩悬空指针。
  img_save_queue_.emplace_back(bgr.clone(), path);  // 深拷贝，编码线程自有数据
  img_save_cv_.notify_one();
}

void VisualPipeline::publishOdomAndPath(const Eigen::Matrix4d& T_wl, double stamp) {
  if (opt_.timing_en && img_enqueue_wall_.load().time_since_epoch().count() != 0) {
    latency_timer_.Record(
        "[Img->VisOdom]",
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                  img_enqueue_wall_.load())
            .count());
  }
  OdomCallback cb;
  {
    std::lock_guard<std::mutex> lk(cb_mutex_);
    cb = odom_cb_;
  }
  if (cb) {
    cb(T_wl, stamp);
  }
}

// ============================================================================
// 辅助
// ============================================================================

cv::Mat VisualPipeline::rectifyBgr(const cv::Mat& bgr) const {
  if (bgr.empty()) {
    return {};
  }
  const cv::Size size(bgr.cols, bgr.rows);
  if (!rectify_maps_ready_) {
    // K/D 与图像同分辨率（bag 里已经是 640x512，内参也按 0.5 缩放好了）。
    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    K.at<double>(0, 0) = intrinsics_.fx;
    K.at<double>(1, 1) = intrinsics_.fy;
    K.at<double>(0, 2) = intrinsics_.cx;
    K.at<double>(1, 2) = intrinsics_.cy;
    cv::Mat D = cv::Mat::zeros(1, static_cast<int>(distortion_.size()), CV_64F);
    for (std::size_t i = 0; i < distortion_.size(); ++i) {
      D.at<double>(0, static_cast<int>(i)) = distortion_[i];
    }
    // 目标相机矩阵仍用 K：去畸变后保持同一内参，便于视觉模块直接使用。
    cv::initUndistortRectifyMap(K, D, cv::Mat(), K, size, CV_32FC1, rectify_map1_,
                                rectify_map2_);
    rectify_maps_ready_ = true;
  }
  cv::Mat rectified;
  cv::remap(bgr, rectified, rectify_map1_, rectify_map2_, cv::INTER_LINEAR);
  return rectified;
}

Eigen::Matrix4d VisualPipeline::makeTlcFromRclPcl(const std::vector<double>& rcl,
                                                  const std::vector<double>& pcl) const {
  // avia_lvi.yaml 的 Rcl/Pcl 与 FAST-LIVO2 用法一致，表示
  //   p_cam = Rcl · p_lidar + Pcl        （即 T_cam_lidar，LiDAR -> Camera）
  // 而流水线内部统一使用 T_lc（Camera -> LiDAR），所以这里要求逆。
  Eigen::Matrix4d T_cl = Eigen::Matrix4d::Identity();
  if (rcl.size() >= 9) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        T_cl(r, c) = rcl[static_cast<std::size_t>(r * 3 + c)];
      }
    }
  }
  if (pcl.size() >= 3) {
    T_cl(0, 3) = pcl[0];
    T_cl(1, 3) = pcl[1];
    T_cl(2, 3) = pcl[2];
  }
  return T_cl.inverse();  // Camera -> LiDAR
}

Eigen::Matrix4d VisualPipeline::applyLeftPerturbation(const Eigen::Matrix4d& T,
                                                      const Eigen::VectorXd& dx) const {
  // dx = [φ(3); ρ(3)]，左扰动：R' = Exp(φ)·R，p' = Exp(φ)·p + ρ。
  if (dx.size() < 6) {
    return T;
  }
  const Eigen::Vector3d phi = dx.head<3>();
  const Eigen::Vector3d rho = dx.tail<3>();
  const Eigen::Matrix3d dR = so3Exp(phi);

  Eigen::Matrix4d T2 = T;
  T2.block<3, 3>(0, 0) = dR * T.block<3, 3>(0, 0);
  T2.block<3, 1>(0, 3) = dR * T.block<3, 1>(0, 3) + rho;
  return T2;
}

bool VisualPipeline::degeneracySignature(double& severity, Eigen::Vector3d& dir_w) const {
  severity = 0.0;
  dir_w.setZero();
  std::lock_guard<std::mutex> lock(degen_mutex_);
  if (degen_recv_time_ < 0.0 || steadyNowSec() - degen_recv_time_ > opt_.degen_timeout) {
    return false;  // 没有签名可用 -> 调用方按"不退化"处理
  }
  // cond=0 说明 Super-LIO 侧根本没跑检测（detect_en 关闭），或非 trans_only 模式。
  if (!degen_sig_.valid()) {
    return false;
  }
  dir_w = degen_sig_.dir;
  severity = degen_sig_.severity(opt_.gate_cond_lo, opt_.gate_cond_hi);
  return true;
}

void VisualPipeline::decayPoseOffset(double dt, double severity,
                                     const Eigen::Vector3d& dir_w) {
  // 把持久偏移改成带泄漏的累积器，衰减率只用 Super-LIO 的退化签名来定：
  //   * 旋转：trans_only 检测不给旋转方向，各向同性按 α_perp 衰减；
  //   * 平移垂直 u：LiDAR 一直看得住，按 α_perp 衰减；
  //   * 平移沿 u：α_perp·(1-sev)，完全退化（sev=1）时不衰减，允许视觉累积。
  if (!opt_.offset_decay_en || opt_.offset_decay_rate <= 0.0 || dt <= 0.0) {
    return;
  }
  const double sev = std::clamp(severity, 0.0, 1.0);
  const double alpha_perp = opt_.offset_decay_rate;
  double alpha_par = alpha_perp;
  Eigen::Vector3d u = Eigen::Vector3d::Zero();
  if (dir_w.norm() > 1e-6) {
    u = dir_w.normalized();
    alpha_par = alpha_perp * (1.0 - sev);
  }

  const Eigen::Matrix3d R_off = pose_offset_.block<3, 3>(0, 0);
  const Eigen::AngleAxisd aa(R_off);
  const double ang = aa.angle();
  const Eigen::Vector3d phi =
      ang > 1e-9 ? Eigen::Vector3d(ang * aa.axis()) : Eigen::Vector3d::Zero();
  Eigen::Vector3d rho = pose_offset_.block<3, 1>(0, 3);

  const double f_perp = std::exp(-alpha_perp * dt);
  if (u.isZero(1e-9)) {
    rho *= f_perp;
  } else {
    const double r_par = rho.dot(u);
    rho = std::exp(-alpha_par * dt) * r_par * u + f_perp * (rho - r_par * u);
  }

  pose_offset_.setIdentity();
  pose_offset_.block<3, 3>(0, 0) = so3Exp(f_perp * phi);
  pose_offset_.block<3, 1>(0, 3) = rho;
}

// ============================================================================
// 在线时间偏差估计（temporal bias）
// ============================================================================

double VisualPipeline::effectiveImgTimeOffset() const {
  const bool locked = temporal_bias_locked_.load(std::memory_order_acquire);
  return img_time_offset_.load() +
         (locked ? temporal_bias_s_.load(std::memory_order_acquire) : 0.0);
}

bool VisualPipeline::queryTemporalPose(double stamp, Eigen::Matrix4d& T_wl) const {
  if (pose_cache_.empty()) return false;
  const colorizer::PoseSample* newest = &pose_cache_.front();
  const colorizer::PoseSample* second = nullptr;
  for (const auto& sample : pose_cache_) {
    if (sample.stamp > newest->stamp) {
      second = newest;
      newest = &sample;
    } else if (&sample != newest &&
               (second == nullptr || sample.stamp > second->stamp)) {
      second = &sample;
    }
  }
  if (stamp <= newest->stamp + 1e-9) {
    return poseAtFromCache(pose_cache_, stamp, T_wl, /*clamp_future=*/false);
  }
  if (!opt_.temporal_bias.extrapolate_pose || second == nullptr) return false;
  const double dt_span = newest->stamp - second->stamp;
  if (!(dt_span > 1e-6)) return false;
  const double dt = stamp - newest->stamp;
  if (dt < 0.0 || dt > opt_.temporal_bias.max_pose_extrapolation_s + 1e-9) {
    return false;
  }
  const Eigen::Matrix3d R_last = newest->T_wl.block<3, 3>(0, 0);
  const Eigen::Matrix3d R_prev = second->T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d p_last = newest->T_wl.block<3, 1>(0, 3);
  const Eigen::Vector3d p_prev = second->T_wl.block<3, 1>(0, 3);
  const Eigen::Vector3d omega = so3Log(R_last * R_prev.transpose()) / dt_span;
  const Eigen::Vector3d v = (p_last - p_prev) / dt_span;
  Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
  const double wnorm = omega.norm();
  if (wnorm > 1e-12) {
    dR = Eigen::AngleAxisd(wnorm * dt, omega / wnorm).toRotationMatrix();
  }
  T_wl = Eigen::Matrix4d::Identity();
  T_wl.block<3, 3>(0, 0) = dR * R_last;
  T_wl.block<3, 1>(0, 3) = p_last + v * dt;
  return T_wl.allFinite();
}

bool VisualPipeline::projectTemporalPoint(const Eigen::Matrix4d& T_wl,
                                          const Eigen::Vector3d& p_w,
                                          Eigen::Vector2d& uv) const {
  if (!T_wl.allFinite() || !p_w.allFinite()) return false;
  const Eigen::Matrix4d T_cw = (T_wl * T_lc_).inverse();
  const Eigen::Vector3d p_c =
      T_cw.block<3, 3>(0, 0) * p_w + T_cw.block<3, 1>(0, 3);
  if (!p_c.allFinite() || p_c.z() <= 0.1) return false;
  const double inv_z = 1.0 / p_c.z();
  uv.x() = intrinsics_.fx * p_c.x() * inv_z + intrinsics_.cx;
  uv.y() = intrinsics_.fy * p_c.y() * inv_z + intrinsics_.cy;
  if (!uv.allFinite()) return false;
  if (uv.x() < 0.0 || uv.y() < 0.0 ||
      uv.x() >= static_cast<double>(intrinsics_.width) ||
      uv.y() >= static_cast<double>(intrinsics_.height)) {
    return false;
  }
  return true;
}

void VisualPipeline::updatePrevSourcePose(const Eigen::Matrix4d& T_wl, double stamp) {
  if (!T_wl.allFinite()) return;
  prev_source_T_wl_ = T_wl;
  prev_source_stamp_ = stamp;
  have_prev_source_pose_ = true;
  prev_shift_v_.setZero();
  prev_shift_omega_.setZero();
  if (pose_cache_.size() < 2) return;
  const colorizer::PoseSample* newest = &pose_cache_.front();
  const colorizer::PoseSample* second = nullptr;
  for (const auto& sample : pose_cache_) {
    if (sample.stamp > newest->stamp) {
      second = newest;
      newest = &sample;
    } else if (&sample != newest &&
               (second == nullptr || sample.stamp > second->stamp)) {
      second = &sample;
    }
  }
  if (second == nullptr) return;
  const double dt = newest->stamp - second->stamp;
  if (!(dt > 1e-6)) return;
  const Eigen::Matrix3d R_last = newest->T_wl.block<3, 3>(0, 0);
  const Eigen::Matrix3d R_prev = second->T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d p_last = newest->T_wl.block<3, 1>(0, 3);
  const Eigen::Vector3d p_prev = second->T_wl.block<3, 1>(0, 3);
  prev_shift_omega_ = so3Log(R_last * R_prev.transpose()) / dt;
  prev_shift_v_ = (p_last - p_prev) / dt;
}

void VisualPipeline::finalizeTemporalBias(double bias_s, const char* reason) {
  temporal_bias_s_.store(bias_s, std::memory_order_release);
  temporal_bias_locked_.store(true, std::memory_order_release);
  char buf[192];
  std::snprintf(buf, sizeof(buf),
                "[temporal_bias] locked bias=%.3fms reason=%s frames_seen=%d accepted=%zu",
                bias_s * 1e3, reason, temporal_bias_frames_seen_,
                temporal_bias_accepted_);
  log(LogLevel::kInfo, buf);
  if (temporal_bias_stream_.is_open()) temporal_bias_stream_.flush();
}

void VisualPipeline::updateTemporalBias(const TrackResult& track, double header_stamp,
                                        double host_stamp) {
  if (!opt_.temporal_bias.enabled || temporal_bias_locked_) return;
  ++temporal_bias_frames_seen_;

  auto log_row = [&](bool accepted, const char* reason, std::size_t n_pairs,
                     double median_flow_px, double frame_best_ms,
                     double frame_best_res_px, double frame_zero_res_px,
                     double curve_range_px, double aggregate_best_ms,
                     double aggregate_improvement_px) {
    if (!temporal_bias_stream_.is_open()) return;
    const double applied_ms = temporal_bias_locked_ ? temporal_bias_s_ * 1e3 : 0.0;
    temporal_bias_stream_ << temporal_bias_frames_seen_ << ','
                          << temporal_bias_image_id_ << ',' << header_stamp << ','
                          << host_stamp << ',' << (accepted ? 1 : 0) << ",\""
                          << reason << "\"," << n_pairs << ',' << median_flow_px
                          << ',' << frame_best_ms << ',' << frame_best_res_px << ','
                          << frame_zero_res_px << ',' << curve_range_px << ','
                          << aggregate_best_ms << ',' << aggregate_improvement_px
                          << ',' << applied_ms << ','
                          << (temporal_bias_locked_ ? 1 : 0) << '\n';
    temporal_bias_stream_.flush();
  };

  const auto reject = [&](const char* reason, std::size_t n_pairs,
                          double median_flow_px, double best_ms = 0.0,
                          double best_res = 0.0, double zero_res = 0.0,
                          double range = 0.0, double agg_ms = 0.0,
                          double agg_improvement = 0.0) {
    if (opt_.temporal_bias.max_wait_frames > 0 &&
        temporal_bias_frames_seen_ >= opt_.temporal_bias.max_wait_frames) {
      finalizeTemporalBias(0.0, "LOCKED_FALLBACK_MAX_WAIT");
      log_row(false, "LOCKED_FALLBACK_MAX_WAIT", n_pairs, median_flow_px, best_ms,
              best_res, zero_res, range, agg_ms, agg_improvement);
      return;
    }
    log_row(false, reason, n_pairs, median_flow_px, best_ms, best_res, zero_res,
            range, agg_ms, agg_improvement);
  };

  if (!have_prev_source_pose_) {
    reject("NO_PREV_SOURCE", 0, std::numeric_limits<double>::quiet_NaN());
    return;
  }
  std::vector<Eigen::Vector3f> cloud_points;
  Eigen::Matrix4d host_T_wl = Eigen::Matrix4d::Identity();
  bool host_valid = false;
  {
    std::lock_guard<std::mutex> lk(temporal_host_mutex_);
    host_valid = temporal_host_valid_ && !temporal_host_points_.empty();
    if (host_valid) {
      cloud_points = temporal_host_points_;
      host_T_wl = temporal_host_T_wl_;
    }
  }
  if (!host_valid) {
    reject("NO_CLOUD", 0, std::numeric_limits<double>::quiet_NaN());
    return;
  }

  struct Pair {
    Eigen::Vector3d p_w;
    Eigen::Vector2d flow_uv;
  };
  struct GridPoint {
    double u;
    double v;
    Eigen::Vector3d p_w;
  };
  const double cell_px = 4.0;
  const auto cellKey = [](int ix, int iy) -> std::int64_t {
    return (static_cast<std::int64_t>(ix) << 32) |
           static_cast<std::int64_t>(static_cast<std::uint32_t>(iy));
  };
  std::unordered_map<std::int64_t, std::vector<GridPoint>> grid;
  grid.reserve(cloud_points.size() / 2 + 64);
  const Eigen::Matrix3d host_R = host_T_wl.block<3, 3>(0, 0);
  const Eigen::Vector3d host_p = host_T_wl.block<3, 1>(0, 3);
  for (const auto& p : cloud_points) {
    const Eigen::Vector3d p_w =
        host_R * Eigen::Vector3d(p.x(), p.y(), p.z()) + host_p;
    Eigen::Vector2d uv;
    if (!projectTemporalPoint(prev_source_T_wl_, p_w, uv)) continue;
    const int ix = static_cast<int>(std::floor(uv.x() / cell_px));
    const int iy = static_cast<int>(std::floor(uv.y() / cell_px));
    grid[cellKey(ix, iy)].push_back(GridPoint{uv.x(), uv.y(), p_w});
  }

  std::vector<Pair> pairs;
  std::vector<double> flows;
  pairs.reserve(track.tracked.size());
  flows.reserve(track.tracked.size());
  for (const auto& feature : track.tracked) {
    if (!feature.has_prev_uv) continue;
    const double pu = feature.prev_u;
    const double pv = feature.prev_v;
    const int ix = static_cast<int>(std::floor(pu / cell_px));
    const int iy = static_cast<int>(std::floor(pv / cell_px));
    double best_dist_sq = 3.0 * 3.0;
    const GridPoint* best_point = nullptr;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const auto it = grid.find(cellKey(ix + dx, iy + dy));
        if (it == grid.end()) continue;
        for (const auto& gp : it->second) {
          const double du = gp.u - pu;
          const double dv = gp.v - pv;
          const double d2 = du * du + dv * dv;
          if (d2 <= best_dist_sq) {
            best_dist_sq = d2;
            best_point = &gp;
          }
        }
      }
    }
    if (best_point == nullptr) continue;
    Pair pair;
    pair.p_w = best_point->p_w;
    pair.flow_uv = Eigen::Vector2d(static_cast<double>(feature.u) - pu,
                                   static_cast<double>(feature.v) - pv);
    pairs.push_back(pair);
    flows.push_back(pair.flow_uv.norm());
  }
  const double median_flow_px = medianOf(flows);
  if (pairs.size() < static_cast<std::size_t>(opt_.temporal_bias.min_tracks)) {
    reject("TOO_FEW_TRACKS", pairs.size(), median_flow_px);
    return;
  }
  if (!(median_flow_px >= opt_.temporal_bias.min_flow_px)) {
    reject("LOW_FLOW", pairs.size(), median_flow_px);
    return;
  }

  const double nominal_exposure = header_stamp + img_time_offset_.load();
  const std::size_t grid_size = temporal_bias_grid_.size();
  std::vector<double> curve(grid_size, std::numeric_limits<double>::quiet_NaN());
  const int zero_index = [&]() {
    int idx = 0;
    for (std::size_t i = 1; i < grid_size; ++i) {
      if (std::abs(temporal_bias_grid_[i]) < std::abs(temporal_bias_grid_[idx])) {
        idx = static_cast<int>(i);
      }
    }
    return idx;
  }();
  for (std::size_t c = 0; c < grid_size; ++c) {
    const double delta = temporal_bias_grid_[c];
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    if (!queryTemporalPose(nominal_exposure + delta, pose)) continue;
    Eigen::Matrix4d prev_pose_shifted = Eigen::Matrix4d::Identity();
    if (!queryTemporalPose(prev_source_stamp_ + delta, prev_pose_shifted)) {
      const double prev_norm = prev_shift_omega_.norm();
      Eigen::Matrix3d prev_dR = Eigen::Matrix3d::Identity();
      if (prev_norm > 1e-12) {
        prev_dR = Eigen::AngleAxisd(prev_norm * delta,
                                    prev_shift_omega_ / prev_norm)
                      .toRotationMatrix();
      }
      prev_pose_shifted.block<3, 3>(0, 0) =
          prev_dR * prev_source_T_wl_.block<3, 3>(0, 0);
      prev_pose_shifted.block<3, 1>(0, 3) =
          prev_source_T_wl_.block<3, 1>(0, 3) + prev_shift_v_ * delta;
    }
    std::vector<Eigen::Vector2d> residuals;
    residuals.reserve(pairs.size());
    for (const auto& pair : pairs) {
      Eigen::Vector2d prev_uv;
      Eigen::Vector2d cur_uv;
      if (!projectTemporalPoint(prev_pose_shifted, pair.p_w, prev_uv)) continue;
      if (!projectTemporalPoint(pose, pair.p_w, cur_uv)) continue;
      const Eigen::Vector2d projected_flow = cur_uv - prev_uv;
      residuals.push_back(projected_flow - pair.flow_uv);
    }
    if (residuals.size() <
        static_cast<std::size_t>(opt_.temporal_bias.min_tracks)) {
      continue;
    }
    curve[c] = medianVectorNorm(residuals);
  }

  int best_idx = -1;
  int min_idx = -1;
  int max_idx = -1;
  for (std::size_t c = 0; c < grid_size; ++c) {
    if (!std::isfinite(curve[c])) continue;
    if (best_idx < 0 || curve[c] < curve[best_idx]) best_idx = static_cast<int>(c);
    if (min_idx < 0 || curve[c] < curve[min_idx]) min_idx = static_cast<int>(c);
    if (max_idx < 0 || curve[c] > curve[max_idx]) max_idx = static_cast<int>(c);
  }
  if (best_idx < 0 || min_idx < 0 || max_idx < 0) {
    reject("NO_VALID_CANDIDATES", pairs.size(), median_flow_px);
    return;
  }
  const double best_res = curve[best_idx];
  const double zero_res =
      std::isfinite(curve[zero_index])
          ? curve[zero_index]
          : std::numeric_limits<double>::quiet_NaN();
  const double curve_range = curve[max_idx] - curve[min_idx];
  const double frame_best_ms = temporal_bias_grid_[best_idx] * 1e3;
  if (best_idx == 0 || best_idx == static_cast<int>(grid_size) - 1) {
    reject("BEST_AT_SEARCH_BOUNDARY", pairs.size(), median_flow_px,
           frame_best_ms, best_res, zero_res, curve_range);
    return;
  }
  if (!(best_res <= opt_.temporal_bias.max_best_residual_px)) {
    reject("RESIDUAL_TOO_HIGH", pairs.size(), median_flow_px, frame_best_ms,
           best_res, zero_res, curve_range);
    return;
  }
  if (!(curve_range >= opt_.temporal_bias.min_curve_range_px)) {
    reject("FLAT_CURVE", pairs.size(), median_flow_px, frame_best_ms, best_res,
           zero_res, curve_range);
    return;
  }

  temporal_bias_curves_.push_back(curve);
  ++temporal_bias_accepted_;
  const std::size_t accepted_count = temporal_bias_curves_.size();
  std::vector<double> aggregate(grid_size,
                                std::numeric_limits<double>::quiet_NaN());
  int agg_best_idx = -1;
  for (std::size_t c = 0; c < grid_size; ++c) {
    std::vector<double> values;
    values.reserve(accepted_count);
    for (const auto& stored : temporal_bias_curves_) {
      if (std::isfinite(stored[c])) values.push_back(stored[c]);
    }
    if (values.size() * 2 < accepted_count) continue;
    aggregate[c] = medianOf(std::move(values));
    if (agg_best_idx < 0 || aggregate[c] < aggregate[agg_best_idx]) {
      agg_best_idx = static_cast<int>(c);
    }
  }
  if (agg_best_idx < 0) {
    reject("AGGREGATE_EMPTY", pairs.size(), median_flow_px, frame_best_ms,
           best_res, zero_res, curve_range);
    return;
  }

  double refined_ms = temporal_bias_grid_[agg_best_idx] * 1e3;
  if (agg_best_idx > 0 && agg_best_idx < static_cast<int>(grid_size) - 1 &&
      std::isfinite(aggregate[agg_best_idx - 1]) &&
      std::isfinite(aggregate[agg_best_idx + 1])) {
    const double y0 = aggregate[agg_best_idx - 1];
    const double y1 = aggregate[agg_best_idx];
    const double y2 = aggregate[agg_best_idx + 1];
    const double denom = y0 - 2.0 * y1 + y2;
    if (denom > 1e-12) {
      const double offset = std::clamp(0.5 * (y0 - y2) / denom, -0.5, 0.5);
      refined_ms += offset * opt_.temporal_bias.search_step_ms;
    }
  }
  const double agg_improvement =
      std::isfinite(aggregate[zero_index])
          ? aggregate[zero_index] - aggregate[agg_best_idx]
          : 0.0;
  temporal_bias_best_history_.push_back(refined_ms);
  bool stable = false;
  if (temporal_bias_best_history_.size() >= 4) {
    const std::size_t window =
        static_cast<std::size_t>(opt_.temporal_bias.stability_window);
    const std::size_t begin =
        temporal_bias_best_history_.size() > window
            ? temporal_bias_best_history_.size() - window
            : 0;
    double lo = temporal_bias_best_history_[begin];
    double hi = lo;
    for (std::size_t i = begin + 1; i < temporal_bias_best_history_.size(); ++i) {
      lo = std::min(lo, temporal_bias_best_history_[i]);
      hi = std::max(hi, temporal_bias_best_history_[i]);
    }
    stable = (hi - lo) <= opt_.temporal_bias.max_stability_ms;
  }
  const bool improved = agg_improvement >= opt_.temporal_bias.min_improvement_px;
  const bool interior =
      agg_best_idx > 0 && agg_best_idx < static_cast<int>(grid_size) - 1;
  const char* reason = "ACCEPT";
  if (temporal_bias_accepted_ >=
          static_cast<std::size_t>(opt_.temporal_bias.min_frames) &&
      improved && stable && interior) {
    finalizeTemporalBias(refined_ms * 1e-3, "LOCKED_STABLE");
    reason = "LOCKED_STABLE";
  } else if (temporal_bias_accepted_ >=
             static_cast<std::size_t>(opt_.temporal_bias.max_frames)) {
    if (improved && interior) {
      finalizeTemporalBias(refined_ms * 1e-3, "LOCKED_MAX_FRAMES");
      reason = "LOCKED_MAX_FRAMES";
    } else {
      finalizeTemporalBias(0.0, "LOCKED_FALLBACK_NO_IMPROVEMENT");
      reason = "LOCKED_FALLBACK_NO_IMPROVEMENT";
    }
  }
  log_row(true, reason, pairs.size(), median_flow_px, frame_best_ms, best_res,
          zero_res, curve_range, refined_ms, agg_improvement);
}

// ============================================================================
// 日志
// ============================================================================

double VisualPipeline::steadyNowSec() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void VisualPipeline::log(LogLevel level, const std::string& msg) const {
  LogCallback cb;
  {
    std::lock_guard<std::mutex> lk(cb_mutex_);
    cb = log_cb_;
  }
  if (cb) {
    cb(level, msg);
  }
}

void VisualPipeline::logThrottled(const std::string& key, int period_ms, LogLevel level,
                                  const std::string& msg) const {
  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lk(log_last_mutex_);
    auto it = log_last_.find(key);
    if (it != log_last_.end()) {
      const double dt = std::chrono::duration<double>(now - it->second).count();
      if (dt * 1000.0 < static_cast<double>(period_ms)) {
        return;
      }
    }
    log_last_[key] = now;
  }
  log(level, msg);
}

}  // namespace superlivo_a
