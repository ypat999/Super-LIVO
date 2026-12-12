#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <fstream>
#include <future>
#include <sys/stat.h>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "super_livo_visual_c/geometry/se3.hpp"
#include "super_livo_visual_c/imu/preintegration.hpp"

namespace superlivo_c {

VisualCPipeline::VisualCPipeline(ParamSource& params) {
  loadParameters(params);
  tracker_ = std::make_unique<DirectTracker>(cam_, tracker_opt_);
  selector_ = std::make_unique<PointSelector>(selector_opt_);
  kf_selector_ = std::make_unique<KeyframeSelector>(kf_opt_);
  bootstrap_ = std::make_unique<VisualBootstrap>(cam_, bootstrap_opt_);
  estimator_ = std::make_unique<SlidingWindowEstimator>(cam_, T_i_c_, est_opt_);
  estimator_->imu = &imu_buf_;
  if (lio_metric_) {
    metric_frontend_ = std::make_unique<MetricFrontend>(
        cam_, T_i_c_, tracker_opt_, selector_opt_, kf_opt_, stereo_opt_,
        metric_opt_);
    metric_frontend_->setPoseCallback(metric_pose_cb_);
    metric_frontend_->setDepthCallback(external_depth_cb_);
    logf(LogLevel::kWarn,
         "[c-metric] constructed external_depth=%d max_pose_gap=%.3f",
         static_cast<int>(use_external_metric_depth_),
         metric_opt_.max_pose_gap_s);
  }
  // Iteration15：滑窗 KF 跨度在死推/重建期可达 40s+（i15v9 实证 window=20、
  // [imu-cost] miss=13@keep=20s → IMU 因子样本缺失、prop 漂移 -41m、
  // track_ok 446 vs keep=1e9 的 646；5s 档 i15v7 同病）。全保留 ~14000 样本
  // ≈0.8MB，消除该失败模式。i15v9b（keep=1e9）与 i15v7b 日志逐字一致。
  imu_buf_.setKeepSec(1e9);
  worker_ = std::thread([this]() { workerLoop(); });
}

VisualCPipeline::~VisualCPipeline() {
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    stop_ = true;
    queue_.push_back({InputEvent::Kind::kQuit});
  }
  queue_cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void VisualCPipeline::setOdomCallback(OdomCallback cb) { odom_cb_ = std::move(cb); }
void VisualCPipeline::setFactorCallback(FactorCallback cb) { factor_cb_ = std::move(cb); }
void VisualCPipeline::setLogCallback(LogCallback cb) { log_cb_ = std::move(cb); }
void VisualCPipeline::setExternalDepthCallback(ExternalDepthCallback cb) {
  external_depth_cb_ = std::move(cb);
  if (metric_frontend_) metric_frontend_->setDepthCallback(external_depth_cb_);
}

void VisualCPipeline::setMetricPoseCallback(MetricPoseCallback cb) {
  metric_pose_cb_ = std::move(cb);
  if (metric_frontend_) metric_frontend_->setPoseCallback(metric_pose_cb_);
}

void VisualCPipeline::logf(LogLevel lv, const char* fmt, ...) const {
  if (!log_cb_) return;
  char buf[512];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  log_cb_(lv, buf);
}

void VisualCPipeline::loadParameters(ParamSource& p) {
  // ---- 相机 ----
  scale_ = p.getDouble("scale", 0.5);
  // IMU 加速度单位换算：Retail bag 静止段 |acc|≈1.0 → g 单位
  acc_scale_ = p.getDouble("imu.acc_scale", 9.80665);
  const int w = static_cast<int>(p.getDouble("cam_width", 640) );
  const int h = static_cast<int>(p.getDouble("cam_height", 512));
  const double fx = p.getDouble("cam_fx", 646.78472);
  const double fy = p.getDouble("cam_fy", 646.65775);
  const double cx = p.getDouble("cam_cx", 313.456795);
  const double cy = p.getDouble("cam_cy", 261.399612);
  std::vector<double> dist = p.getDoubleArray(
      "cam_d", std::vector<double>{-0.076160, 0.123001, -0.00113, 0.000251});
  cam_ = Pinhole(fx, fy, cx, cy, w, h, dist);

  std::vector<double> Tic = p.getDoubleArray(
      "calib.T_imu_cam",
      std::vector<double>{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
  if (Tic.size() == 16) {
    Eigen::Matrix4d m;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        m(r, c) = Tic[4 * r + c];
      }
    }
    T_i_c_.linear() = m.block<3, 3>(0, 0);
    T_i_c_.translation() = m.block<3, 1>(0, 3);
    logf(LogLevel::kInfo, "T_imu_cam 生效（位姿为相机在 IMU 系）");
  }

  // ---- 前端 ----
  tracker_opt_.iterations_per_level = p.getInt("frontend.max_gn_iterations", 15) / 4 + 1;
  tracker_opt_.outlier_photo_ssd = p.getDouble("frontend.outlier_photo_thresh", 20.0);
  tracker_opt_.sigma_photo = p.getDouble("frontend.sigma_photo", 8.0);
  tracker_opt_.max_track_points = p.getInt("frontend.max_active_points", 1200);
  selector_opt_.cell_size = p.getInt("frontend.block_size", 16);
  selector_opt_.min_gradient = static_cast<float>(p.getDouble("frontend.min_gradient", 20.0));
  selector_opt_.max_points = p.getInt("frontend.max_active_points", 1200);
  pyr_levels_ = p.getInt("frontend.pyramid_levels", 4);

  kf_opt_.min_flow_px = p.getDouble("kf.min_flow_px", 25.0);
  kf_opt_.min_rot_deg = p.getDouble("kf.min_rot_deg", 6.0);
  kf_opt_.min_visibility = p.getDouble("kf.min_visibility", 0.6);
  kf_opt_.exposure_force_frames = p.getInt("kf.exposure_force_frames", 3);

  stereo_opt_.min_depth = p.getDouble("stereo.min_depth", 0.4);
  stereo_opt_.max_depth = p.getDouble("stereo.max_depth", 30.0);
  track_min_depth_ = stereo_opt_.min_depth;
  track_max_depth_ = stereo_opt_.max_depth;
  stereo_opt_.accept_err = p.getDouble("stereo.accept_err", 14.0);
  use_external_metric_depth_ =
      p.getBool("depth.use_external_metric", false);
  lio_metric_ = p.getBool("depth.lio_metric", false) ||
                std::getenv("VC_LIO_METRIC") != nullptr;
  metric_opt_.max_pose_gap_s =
      p.getDouble("depth.lio_metric_max_pose_gap_s", 0.30);
  metric_opt_.min_host_interval_s =
      p.getDouble("depth.lio_metric_min_host_interval_s", 0.15);
  metric_opt_.min_ref_baseline_m =
      p.getDouble("depth.lio_metric_min_ref_baseline_m", 0.06);
  metric_opt_.max_ref_baseline_m =
      p.getDouble("depth.lio_metric_max_ref_baseline_m", 6.0);
  metric_opt_.preferred_ref_baseline_m =
      p.getDouble("depth.lio_metric_preferred_ref_baseline_m", 1.0);
  metric_opt_.max_ref_age_s =
      p.getDouble("depth.lio_metric_max_ref_age_s", 10.0);
  metric_opt_.max_visual_rot_deg =
      p.getDouble("depth.lio_metric_max_visual_rot_deg", rot_gate_deg_);
  metric_opt_.max_visual_speed_mps =
      p.getDouble("depth.lio_metric_max_visual_speed_mps", 2.5);
  metric_opt_.visual_gate_position_bias_m =
      p.getDouble("depth.lio_metric_visual_gate_position_bias_m", 0.15);
  metric_opt_.retire_after_consecutive_failures =
      p.getInt("depth.lio_metric_retire_after_failures", 30);
  metric_opt_.reset_after_consecutive_tracking_failures =
      p.getInt("depth.lio_metric_reset_after_tracking_failures", 3);
  metric_opt_.max_point_age_s =
      p.getDouble("depth.lio_metric_max_point_age_s", 10.0);
  metric_opt_.max_track_baseline_m =
      p.getDouble("depth.lio_metric_max_track_baseline_m", 4.0);
  metric_opt_.duplicate_radius_px =
      p.getDouble("depth.lio_metric_duplicate_radius_px", 4.0);
  metric_opt_.rotation_prior_weight =
      p.getDouble("depth.lio_metric_rotation_prior_weight", 100.0);
  metric_opt_.min_active_points =
      p.getInt("depth.lio_metric_min_active_points", 40);
  metric_opt_.target_coverage =
      p.getInt("depth.lio_metric_target_coverage", 180);
  metric_opt_.max_references =
      p.getInt("depth.lio_metric_max_references", 4);
  metric_opt_.use_external_depth = use_external_metric_depth_;
  // Independent per-KF CSV; disabled by default and never changes depth gates.
  depth_diag_csv_ = p.getBool("depth.diagnostic_csv", false) ||
                    std::getenv("VC_DEPTH_KF_CSV") != nullptr;
  if (const char* path = std::getenv("VC_DEPTH_KF_CSV")) {
    if (*path != '\0') depth_diag_csv_path_ = path;
  }

  bootstrap_opt_.max_features = p.getInt("init.max_features", 400);
  bootstrap_opt_.min_flow_px = p.getDouble("kf.min_flow_px", 25.0);
  bootstrap_opt_.min_inliers = p.getInt("init.bootstrap_min_kfs", 30);
  bootstrap_opt_.still_gyro_thresh = p.getDouble("init.still_gyro_thresh", 0.05);
  min_acc_excitation_ = p.getDouble("init.min_acc_excitation", 0.25);

  // ---- 后端 ----
  est_opt_.window_size = p.getInt("backend.window_size", 8);
  est_opt_.sigma_photo = p.getDouble("frontend.sigma_photo", 8.0);
  est_opt_.huber_delta = p.getDouble("backend.huber_delta", 10.0);
  est_opt_.max_iterations = p.getInt("backend.max_iterations", 8);
  est_opt_.num_threads = p.getInt("backend.num_threads", 4);
  est_opt_.imu.gyro_noise = p.getDouble("imu.gyro_noise", 0.001);
  est_opt_.imu.acc_noise = p.getDouble("imu.acc_noise", 0.01);
  est_opt_.imu.bias_gyro_noise = p.getDouble("imu.bias_gyro_noise", 0.00001);
  est_opt_.imu.bias_acc_noise = p.getDouble("imu.bias_acc_noise", 0.0001);
  est_opt_.gravity_norm = p.getDouble("imu.gravity_norm", 9.7946);
  est_opt_.max_bg = p.getDouble("vio.max_bg", 0.006);
  est_opt_.max_ba = p.getDouble("vio.max_ba", 0.1);
  est_opt_.min_obs_mature = p.getInt("backend.min_obs_per_landmark", 3);
  delay_marg_kfs_ = p.getInt("init.delay_marg_kfs", 8);
  still_gyro_thresh_ = p.getDouble("init.still_gyro_thresh", 0.05);
  rot_gate_deg_ = p.getDouble("vio.rot_gate_deg", 1.0);
  imu_rot_weight_ = p.getDouble("vio.imu_rot_weight", 100.0);
  vbias_alpha_ = p.getDouble("vio.vbias_alpha", 0.02);
  vbias_warm_ = p.getDouble("vio.vbias_warm", 20.0);
  vbias_inlier_min_ = p.getInt("vio.vbias_inlier_min", 40);
  factor_max_observations_ =
      std::clamp(p.getInt("factor.max_observations", 400), 0, 2000);

  // ---- 输出 ----
  enable_tf_ = p.getBool("odom.enable_tf", false);
  tum_save_dir_ = p.getString("odom.tum_save_dir", "/home/ywj/slam_data/output/visual_c");
  if (depth_diag_csv_path_.empty()) {
    depth_diag_csv_path_ = tum_save_dir_ + "/depth_kf.csv";
  }
}

void VisualCPipeline::writeDepthKfCsv(
    double stamp, KfId kf_id, int selected, const ExternalDepthStats& before,
    const ExternalDepthStats& after, int ref0_created, int ref1_created,
    int n_new, int n_new_vio, bool kf_committed, double base, double qmean) {
  if (!use_external_metric_depth_ && !depth_diag_csv_) return;
  const auto delta = [](long a, long b) { return b - a; };
  const long ext_used = delta(before.external_used, after.external_used);
  logf(LogLevel::kInfo,
       "[depth-kf] id=%ld stamp=%.9f commit=%d selected=%d query=%ld "
       "external_valid=%ld external_used=%ld external_rejected_photo=%ld "
       "metric_rejected=%ld callback_miss=%ld fallback_photo_success=%ld "
       "ref0_created=%d ref0_backend_total=%ld ref1_mapping=%d n_new=%d "
       "n_new_vio=%d base=%.4f qmean=%.3f",
       static_cast<long>(kf_id), stamp, kf_committed ? 1 : 0, selected,
       delta(before.query, after.query),
       delta(before.external_valid, after.external_valid), ext_used,
       delta(before.external_rejected_photo, after.external_rejected_photo),
       delta(before.metric_rejected, after.metric_rejected),
       delta(before.callback_miss, after.callback_miss),
       delta(before.fallback_photo_success, after.fallback_photo_success),
       ref0_created, after.ref0_created, ref1_created, n_new, n_new_vio, base,
       qmean);
  if (!depth_diag_csv_) return;
  if (depth_diag_csv_path_ == tum_save_dir_ + "/depth_kf.csv") {
    mkdir(tum_save_dir_.c_str(), 0755);
  }
  std::ifstream existing(depth_diag_csv_path_, std::ios::binary | std::ios::ate);
  const bool write_header = !existing.good() || existing.tellg() == 0;
  std::ofstream f(depth_diag_csv_path_, std::ios::app);
  if (!f) {
    logf(LogLevel::kWarn, "[depth-kf] 无法写入 %s", depth_diag_csv_path_.c_str());
    return;
  }
  if (write_header) {
    f << "stamp,kf_id,committed,selected,external_query,external_valid,"
         "external_used,external_rejected_photo,metric_rejected,callback_miss,"
         "fallback_photo_success,ref0_created,ref0_created_total,ref1_mapping,"
         "n_new,n_new_vio,base,qmean\n";
  }
  f.precision(12);
  f << stamp << ',' << kf_id << ',' << (kf_committed ? 1 : 0) << ',' << selected
    << ',' << delta(before.query, after.query) << ','
    << delta(before.external_valid, after.external_valid) << ',' << ext_used
    << ',' << delta(before.external_rejected_photo,
                    after.external_rejected_photo)
    << ',' << delta(before.metric_rejected, after.metric_rejected) << ','
    << delta(before.callback_miss, after.callback_miss) << ','
    << delta(before.fallback_photo_success, after.fallback_photo_success) << ','
    << ref0_created << ',' << after.ref0_created << ',' << ref1_created << ','
    << n_new << ',' << n_new_vio << ',' << base << ',' << qmean << '\n';
}

void VisualCPipeline::submitImage(const cv::Mat& image, double stamp,
                                  std::shared_ptr<const void> keepalive) {
  InputEvent ev;
  ev.kind = InputEvent::Kind::kImage;
  ev.image = image;
  ev.stamp = stamp;
  ev.keepalive = std::move(keepalive);
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    if (queue_.size() > 30) {
      // 背压只丢最旧的图像事件；IMU 绝不可丢——bag 头部是纯 IMU 段，第一帧
      // 图像入队时队列已积压 >30 条 IMU，此前的 pop_front 会误杀最旧的 IMU，
      // 静止段 bg_init_ 的 gyroStats 窗口差 1 条样本（实测 n=204 vs 203）→
      // bias 差 2e-5 rad/s → run-to-run 混沌分叉（log 证据：[init-fp]）。
      bool dropped = false;
      for (auto it = queue_.begin(); it != queue_.end(); ++it) {
        if (it->kind == InputEvent::Kind::kImage) {
          logf(LogLevel::kWarn, "[queue-drop] image stamp=%.9f qsize=%zu",
               it->stamp, queue_.size());
          queue_.erase(it);
          dropped = true;
          break;
        }
      }
      if (!dropped) {
        logf(LogLevel::kWarn, "[queue-full] 全为 IMU，不丢（qsize=%zu）",
             queue_.size());
      }
    }
    queue_.push_back(std::move(ev));
  }
  queue_cv_.notify_all();
}

void VisualCPipeline::submitImu(const Eigen::Vector3d& acc,
                                const Eigen::Vector3d& gyro, double stamp) {
  InputEvent ev;
  ev.kind = InputEvent::Kind::kImu;
  ev.acc = acc;
  ev.gyro = gyro;
  ev.stamp = stamp;
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    queue_.push_back(std::move(ev));
  }
  queue_cv_.notify_all();
}

void VisualCPipeline::flush() {
  auto barrier = std::make_shared<std::promise<void>>();
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    InputEvent ev;
    ev.kind = InputEvent::Kind::kBarrier;
    ev.barrier = barrier;
    queue_.push_back(std::move(ev));
  }
  queue_cv_.notify_all();
  barrier->get_future().wait();
}

void VisualCPipeline::workerLoop() {
  // 固定 OpenCV 线程局部 RNG：bootstrap 里 cv::findEssentialMat(cv::RANSAC)
  // 使用 cv::theRNG()（默认按时间/线程随机播种）→ 每次 run 的初始姿态/尺度
  // 不同 → VIO 中途分叉。这是离线单线程仍 run-to-run 不一致的根因。
  cv::theRNG().state = 0x9e3779b9U;
  while (true) {
    InputEvent ev;
    {
      std::unique_lock<std::mutex> lock(queue_mtx_);
      queue_cv_.wait(lock, [this]() { return stop_ || !queue_.empty(); });
      if (stop_ && queue_.empty()) break;
      ev = std::move(queue_.front());
      queue_.pop_front();
    }
    switch (ev.kind) {
      case InputEvent::Kind::kImage:
        onImage(ev.image, ev.stamp);
        break;
      case InputEvent::Kind::kImu:
        onImu(ev.acc, ev.gyro, ev.stamp);
        break;
      case InputEvent::Kind::kBarrier:
        ev.barrier->set_value();
        break;
      case InputEvent::Kind::kQuit:
        return;
    }
  }
}

void VisualCPipeline::onImage(const cv::Mat& image, double stamp) {
  if (image.empty()) return;
  // bag 原图带畸变：统一 rectify 到无畸变口径（cam_ 的 rectify 口径覆盖选点/
  // 跟踪/BA 全链路；未 rectify 时光度 warp 与投影模型系统失配）
  const cv::Mat gray = cam_.rectifyGray(image);
  ++frame_count_;
  processFrame(gray, stamp);
}

void VisualCPipeline::onImu(const Eigen::Vector3d& acc,
                            const Eigen::Vector3d& gyro, double stamp) {
  ImuSample s;
  s.stamp = stamp;
  // Retail bag（Livox）加速度以 g 为单位（静止段 |acc|≈1.0），换算 m/s²
  s.acc = acc * acc_scale_;
  s.gyro = gyro;
  imu_buf_.add(s);
}

// ---------------------------------------------------------------------------
// 主流程
// ---------------------------------------------------------------------------
void VisualCPipeline::processFrame(const cv::Mat& gray8, double stamp) {
  if (lio_metric_ && metric_frontend_) {
    const auto pyr = Pyramid::build(gray8, pyr_levels_);
    handleLioMetric(pyr, stamp);
    return;
  }
  if (stage_ == Stage::kWaitAnchor) {
    // 静止检测：等待 IMU 缓冲有数据且有激励再进入 bootstrap。
    // 静止期间窗口陀螺均值即真实 bias——直接估计（Retail 实测 0.003 rad/s，
    // 而对齐闭式解被短窗口视觉旋转误差污染到 0.056）。
    // 注意：gyroStats 失败（缓冲不足 1s）时 mean 未填充，绝不可采信。
    double max_gyro = 0.0;
    Eigen::Vector3d mean;
    const bool have_stats =
        imu_buf_.size() >= 200 &&
        imu_buf_.gyroStats(imu_buf_.backStamp() - 1.0, imu_buf_.backStamp(),
                           mean, max_gyro);
    if (have_stats && max_gyro > still_gyro_thresh_) {
      stage_ = Stage::kBootstrap;
      logf(LogLevel::kInfo, "[init] 检测到运动，进入视觉 bootstrap");
    } else if (have_stats) {
      if (!bg_init_valid_) {
        bg_init_ = mean;
        bg_init_valid_ = true;
        // [init-fp] bg_init_ 指纹（%.17g）：定位静止段 bias 的 run-to-run 差异
        {
          std::vector<ImuSample> seg;
          const double t1 = imu_buf_.backStamp();
          const double t0 = t1 - 1.0;
          double fg = 0.0;
          if (imu_buf_.range(t0, t1, seg)) {
            // Iteration14：静止段加计均值 = f_body（-Rᵀg_true），供 bootstrap
            // 初始姿态重力对齐。模长防呆（非 g 量级=单位错/未静止，不修正）。
            Eigen::Vector3d fa = Eigen::Vector3d::Zero();
            for (const auto& s : seg) {
              fg += s.gyro.sum();
              fa += s.acc;
            }
            fa /= static_cast<double>(seg.size());
            if (fa.norm() > 5.0 && fa.norm() < 20.0) {
              acc_init_ = fa;
              acc_init_valid_ = true;
              acc_init_stamp_ = t1;
            }
          }
          logf(LogLevel::kInfo,
               "[init-fp] n=%zu front=%.9f t0=%.9f t1=%.9f fg=%.15e "
               "bg=%.17g,%.17g,%.17g",
               seg.size(), imu_buf_.frontStamp(), t0, t1, fg, bg_init_.x(),
               bg_init_.y(), bg_init_.z());
        }
        logf(LogLevel::kInfo,
             "[init] 静止段陀螺 bias 估计 bg=[%.4f,%.4f,%.4f] rad/s（|bg|=%.4f）",
             bg_init_.x(), bg_init_.y(), bg_init_.z(), bg_init_.norm());
      }
      return;
    } else {
      return;
    }
  }
  if (stage_ == Stage::kBootstrap) {
    if (handleBootstrap(gray8, stamp)) {
      stage_ = Stage::kVo;
      logf(LogLevel::kInfo, "[init] 视觉 bootstrap 成功，进入纯视觉 VO");
    }
    return;
  }
  const auto pyr = Pyramid::build(gray8, pyr_levels_);
  if (lio_metric_ && metric_frontend_) {
    handleLioMetric(pyr, stamp);
    return;
  }
  handleVoVio(pyr, stamp);
}

void VisualCPipeline::handleLioMetric(const PyramidPtr& pyr, double stamp) {
  ++metric_frame_count_;
  MetricFrameReport report = metric_frontend_->processFrame(stamp, pyr);
  if (!report.pose_valid) {
    ++metric_pose_miss_;
    if (std::getenv("VC_C_METRIC_TRACE") != nullptr) {
      std::fprintf(stderr,
                   "[cmf] t=%.17g pose=0 reason=%s misses=%ld\n", stamp,
                   report.reason.c_str(), metric_pose_miss_);
    }
    return;
  }
  if (report.snapshot.tracking_valid && factor_cb_) {
    FactorSnapshot snapshot = std::move(report.snapshot);
    snapshot.sequence = ++factor_sequence_;
    snapshot.stamp = stamp;
    snapshot.scale_valid = true;
    snapshot.metric_anchored = true;
    snapshot.generation = report.map_generation;
    snapshot.lio_generation = report.lio_generation;
    snapshot.T_w_i = report.T_w_i;
    if (snapshot.metric_anchored) snapshot.T_i_c = report.T_i_c;
    for (auto& obs : snapshot.observations) {
      obs.generation = report.map_generation;
      obs.scale_valid = true;
      obs.depth_valid = true;
      if (obs.depth_source.empty()) obs.depth_source = "lio_or_metric_stereo";
    }
    metric_observation_count_ +=
        static_cast<long>(snapshot.observations.size());
    ++metric_snapshot_count_;
    factor_cb_(snapshot);
  }
  last_T_w_i_ = report.T_w_i;
  last_pose_stamp_ = stamp;
  last_pose_valid_ = true;
  // Do not publish LIO poses as a C-estimated trajectory and do not append them
  // to odom.tum. The exporter records anchor geometry independently.
}

bool VisualCPipeline::handleBootstrap(const cv::Mat& gray8, double stamp) {
  BootstrapResult res;
  if (!bootstrap_->processFrame(gray8, stamp, res)) {
    publishPose(Eigen::Isometry3d::Identity(), stamp, false);
    return false;
  }

  // ---- 平移激励门：光流须显著超出纯旋转预测 ----
  // 旋转主导窗口的 recoverPose t 方向与三角化深度不可信（运行方差大的根源）。
  // 纯旋转光流中位幅值 ≈ θ_rot·r_med（θ_rot 来自陀螺预积分，无需初速/重力
  // 对齐；单窗口 IMU 双积分定不出绝对位移，尺度留给 tryAlign 闭式解）。
  // 观测中位光流不足纯旋转预测 1.6 倍 → 激励不足，重锚定再等真实平移。
  {
    const double t1 = std::min(stamp, imu_buf_.backStamp());
    std::vector<ImuSample> seg;
    if (t1 - res.stamp0 >= 0.1 && imu_buf_.range(res.stamp0, t1, seg) &&
        seg.size() >= 2) {
      Preintegration pre(est_opt_.imu, Eigen::Vector3d::Zero(),
                         Eigen::Vector3d::Zero());
      pre.integrate(seg);
      const double th = Eigen::AngleAxisd(pre.dR).angle();
      // r_med：640x512 画面内点离中心的典型半径（全幅中位 ~200px）
      const double rot_flow = th * 200.0;
      if (std::getenv("VC_ALIGN_TRACE") != nullptr) {
        std::fprintf(stderr,
                     "[align-fp3] bootstrap-flow stamp0=%.17g stamp1=%.17g "
                     "flow=%.17g rot_flow=%.17g theta_deg=%.17g pass=%d\n",
                     res.stamp0, stamp, res.median_flow_px, rot_flow,
                     th * 180.0 / M_PI,
                     static_cast<int>(res.median_flow_px >= 1.6 * rot_flow));
      }
      if (res.median_flow_px < 1.6 * rot_flow) {
        logf(LogLevel::kInfo,
             "[init] bootstrap 平移激励不足：flow=%.1fpx < 1.6×纯旋转 %.1fpx"
             "（θ=%.1f°），重锚定等待",
             res.median_flow_px, rot_flow, th * 180.0 / M_PI);
        bootstrap_->restart(gray8, stamp);
        publishPose(Eigen::Isometry3d::Identity(), stamp, false);
        return false;
      }
    }
    // 质量统计：深度以基线为单位（|t10|=1），健康值应 ~[1,30]
    {
      std::vector<double> depths;
      for (const auto& p : res.points_cam0) depths.push_back(p.norm());
      std::nth_element(depths.begin(), depths.begin() + depths.size() / 2,
                       depths.end());
      logf(LogLevel::kInfo, "[init] bootstrap 质量：n=%zu depth_med=%.1fB "
                           "flow=%.0fpx",
           depths.size(), depths[depths.size() / 2], res.median_flow_px);
      if (std::getenv("VC_ALIGN_TRACE") != nullptr && !depths.empty()) {
        std::fprintf(stderr,
                     "[align-fp3] bootstrap-depth n=%zu depth_med_B=%.17g "
                     "T10=(%.17g,%.17g,%.17g)\n",
                     depths.size(), depths[depths.size() / 2],
                     res.T_w_c1.translation().x(),
                     res.T_w_c1.translation().y(),
                     res.T_w_c1.translation().z());
      }
    }
  }

  // ---- IMU 平移激励门（i16）：去重力线加速度窗口均值 ----
  // flow 门可被手持晃动骗过（晃动光流 ≈ 小旋转×大半径，i15v10 实证 flow 门
  // 通过后锚定）：真实平移≈0 时 bootstrap 仍按构造钉 1 unit 基线 → VO 世界
  // 尺度从源头即假 → 对齐 pair0 残差 |rv|=1.992（后续 pair 的 40 倍）、
  // δ(free,ref)=8.78°、假速度 1.29 m/s 进入全状态（[0,10) 假位移 7.55m）。
  // 全程激励分布（i16_excitation.py，去重力 a_w=R·acc+g_w）：晃动段
  // mean≈0.09-0.11，行走段 ≥0.38 m/s²，阈值 0.25 取 2× 余量。
  // 注意 g_w 必须把静止段重力方向经陀螺传播到锚定帧（晃动期设备持续旋转，
  // 不传播则 g 失配引入 ~g·sin(θ) 假激励使门失效）——同 stillGravityRef 的
  // dRᵀ 模式。
  {
    const double t1b = std::min(stamp, imu_buf_.backStamp());
    std::vector<ImuSample> seg0;
    std::vector<ImuSample> seg;
    if (bg_init_valid_ && acc_init_valid_ && acc_init_stamp_ > 0.0 &&
        res.stamp0 > acc_init_stamp_ && t1b - res.stamp0 >= 0.3 &&
        imu_buf_.range(acc_init_stamp_, res.stamp0, seg0) && seg0.size() >= 3 &&
        imu_buf_.range(res.stamp0, t1b, seg) && seg.size() >= 10) {
      Preintegration pre0(est_opt_.imu, bg_init_, Eigen::Vector3d::Zero());
      pre0.integrate(seg0);
      // 重力方向传播到锚定帧体坐标系（世界 := 锚定帧体系）
      const Eigen::Vector3d g_w = pre0.dR.transpose() * (-acc_init_);
      Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
      double sum = 0.0;
      for (size_t i = 0; i < seg.size(); ++i) {
        if (i > 0) {
          const double dt = seg[i].stamp - seg[i - 1].stamp;
          const Eigen::Vector3d w =
              0.5 * (seg[i - 1].gyro + seg[i].gyro) - bg_init_;
          const double th = w.norm() * dt;
          if (th > 1e-12) {
            R = R * Eigen::AngleAxisd(th, w.normalized()).toRotationMatrix();
          }
        }
        sum += (R * seg[i].acc + g_w).norm();
      }
      const double excitation = sum / static_cast<double>(seg.size());
      if (std::getenv("VC_ALIGN_TRACE") != nullptr) {
        std::fprintf(stderr,
                     "[align-fp3] bootstrap-excitation value=%.17g "
                     "threshold=%.17g samples=%zu pass=%d\n",
                     excitation, min_acc_excitation_, seg.size(),
                     static_cast<int>(excitation >= min_acc_excitation_));
      }
      if (excitation < min_acc_excitation_) {
        logf(LogLevel::kInfo,
             "[init] bootstrap IMU 平移激励不足：%.3f m/s² < %.2f（疑似手持"
             "晃动），重锚定等待",
             excitation, min_acc_excitation_);
        bootstrap_->restart(gray8, stamp);
        publishPose(Eigen::Isometry3d::Identity(), stamp, false);
        return false;
      }
    }
  }

  // Optional evidence/gate for landmarks accepted by the existing depth and
  // host-patch bounds. Disabled by default so normal initialization keeps its
  // original path. The gate was not beneficial on Retail short windows.
  const bool bootstrap_trace = std::getenv("VC_ALIGN_TRACE") != nullptr;
  const bool bootstrap_depth_gate =
      std::getenv("VC_BOOTSTRAP_DEPTH_GATE") != nullptr;
  PyramidPtr pyr0;
  if (bootstrap_trace || bootstrap_depth_gate) {
    pyr0 = Pyramid::build(res.gray0, pyr_levels_);
    int bootstrap_depth_reject = 0;
    int bootstrap_color_reject = 0;
    int bootstrap_valid_lm = 0;
    for (size_t i = 0; i < res.points_cam0.size() && i < res.uv0.size(); ++i) {
      const double depth = res.points_cam0[i].norm();
      if (depth < stereo_opt_.min_depth || depth > stereo_opt_.max_depth) {
        ++bootstrap_depth_reject;
        continue;
      }
      bool colors_ok = true;
      for (int k = 0; k < kPatternSize; ++k) {
        float val;
        const Eigen::Vector2d& uv = res.uv0[i];
        if (!pyr0->sample(0, static_cast<float>(uv.x() + kPatternOffset[k][0]),
                          static_cast<float>(uv.y() + kPatternOffset[k][1]), val,
                          nullptr, nullptr, 0)) {
          colors_ok = false;
          break;
        }
      }
      if (!colors_ok) {
        ++bootstrap_color_reject;
        continue;
      }
      ++bootstrap_valid_lm;
    }
    if (bootstrap_trace) {
      std::fprintf(stderr,
                   "[align-fp3] bootstrap-valid triangulated=%zu valid_lm=%d "
                   "depth_reject=%d color_reject=%d depth_range=(%.3f,%.3f)\n",
                   res.points_cam0.size(), bootstrap_valid_lm,
                   bootstrap_depth_reject, bootstrap_color_reject,
                   stereo_opt_.min_depth, stereo_opt_.max_depth);
    }
    if (bootstrap_depth_gate && bootstrap_valid_lm < 10) {
      if (bootstrap_trace) {
        std::fprintf(stderr,
                     "[align-fp3] bootstrap-reject reason=valid_lm_lt_10 "
                     "valid_lm=%d\n",
                     bootstrap_valid_lm);
      }
      bootstrap_->restart(gray8, stamp);
      publishPose(Eigen::Isometry3d::Identity(), stamp, false);
      return false;
    }
  }

  // ---- 成功：创建锚定 KF（id 0，位姿单位阵）与当前帧 KF ----
  const Eigen::Isometry3d T_c_i = T_i_c_.inverse();
  // Iteration14：T_w_i0 重力对齐旋转已回滚（恢复 Identity）。实测倾角仅
  // 1.1°，对齐本身无害，但处于稳定边界的运行被该初值扰动推进混沌分支
  // （i14v5 实测 path 101.7、track_fail 250 vs i13v1 66.8/50，日志对齐 diff
  // 证明分歧恰好始于该旋转行）——初值敏感性 > 倾角收益。acc_init_ 保留，
  // 供 VO 阶段 kImu 重力先验（setPropRef）。
  const Eigen::Isometry3d T_w_i0 = Eigen::Isometry3d::Identity();

  if (!pyr0) pyr0 = Pyramid::build(res.gray0, pyr_levels_);
  KfPtr kf0 = std::make_shared<KfState>();
  kf0->id = next_kf_id_++;
  kf0->stamp = res.stamp0;
  // kf0 是 anchor 帧：金字塔必须用 anchor 帧图像（uv0/host_color 与之对应），
  // 不能用当前帧图像，否则光度预测整体错位
  kf0->pyr = pyr0;
  kf0->T_w_i = T_w_i0 * T_c_i;
  if (bg_init_valid_) {
    Eigen::Map<Eigen::Vector3d>(kf0->bg) = bg_init_;
  }
  estimator_->addKeyframe(kf0);

  // Iteration19：计算 VO 世界系重力。世界系定义在 kf0（T_w_i0=T_c_i，因
  // T_w_c0=I），而 acc_init_ 是静止初始 IMU 系下的 f_body（≈-Rᵀg），必须
  // 先用陀螺把重力方向从 acc_init_stamp_ 传播到 kf0->stamp（同 applyAlignment
  // 的 g_vo_ref 口径），再经 kf0->T_w_i.linear() 转到世界系。旧代码在
  // setPropRef 里直接用 (0,0,-g)，与该 ~90° 外参/锚定姿态不符。
  if (acc_init_valid_ && bg_init_valid_ && acc_init_stamp_ > 0.0) {
    std::vector<ImuSample> seg_g;
    if (imu_buf_.range(acc_init_stamp_, kf0->stamp, seg_g) &&
        seg_g.size() >= 3) {
      Preintegration pre_g(est_opt_.imu, bg_init_, Eigen::Vector3d::Zero());
      pre_g.integrate(seg_g);
      const Eigen::Vector3d g_body = -acc_init_.normalized();
      const Eigen::Vector3d g_body_f = pre_g.dR.transpose() * g_body;
      g_vo_w_ = kf0->T_w_i.linear() * g_body_f * est_opt_.gravity_norm;
      g_vo_w_valid_ = true;
      const double tilt =
          std::acos(std::clamp(g_body_f.z(), -1.0, 1.0)) * 180.0 / M_PI;
      logf(LogLevel::kInfo,
           "[init] VO 重力先验：|g|=%.3f g_w=[%.3f,%.3f,%.3f]（传播旋转 "
           "%.1f°，静止 f_body=[%.3f,%.3f,%.3f]）",
           g_vo_w_.norm(), g_vo_w_.x(), g_vo_w_.y(), g_vo_w_.z(),
           logR(pre_g.dR).norm() * 180.0 / M_PI, acc_init_.x(), acc_init_.y(),
           acc_init_.z());
      (void)tilt;
    }
  }

  // 当前帧作为第二个 KF
  KfPtr kf1 = std::make_shared<KfState>();
  kf1->id = next_kf_id_++;
  kf1->stamp = stamp;
  kf1->pyr = Pyramid::build(gray8, pyr_levels_);
  kf1->T_w_i = T_w_i0 * res.T_w_c1 * T_c_i;
  if (bg_init_valid_) {
    Eigen::Map<Eigen::Vector3d>(kf1->bg) = bg_init_;
  }
  estimator_->addKeyframe(kf1);

  // 地标：anchor 相机系点；观测 = anchor 自身 + 当前帧
  for (size_t i = 0; i < res.points_cam0.size(); ++i) {
    const Eigen::Vector3d& p = res.points_cam0[i];
    SelectedPoint sp;
    sp.uv = res.uv0[i];
    const double depth = p.norm();
    if (depth < stereo_opt_.min_depth || depth > stereo_opt_.max_depth) continue;
    bool colors_ok = true;
    for (int k = 0; k < kPatternSize; ++k) {
      float val;
      if (!pyr0->sample(0, static_cast<float>(sp.uv.x() + kPatternOffset[k][0]),
                        static_cast<float>(sp.uv.y() + kPatternOffset[k][1]), val,
                        nullptr, nullptr, 0)) {
        colors_ok = false;
        break;
      }
      sp.color[k] = val;
    }
    if (!colors_ok) continue;
    const LmPtr lm = estimator_->addLandmarkFromPoint(
        kf0, sp, 1.0 / depth, stereo_opt_.min_depth, stereo_opt_.max_depth);
    estimator_->addObservation(lm, kf1, res.uv1[i], 1.0);
  }

  latest_kf_ = kf1;
  last_T_w_i_ = kf1->T_w_i;
  last_pose_stamp_ = stamp;
  last_pose_valid_ = true;
  setPropRef(kf1->T_w_i, stamp, VelMode::kKeep);  // bootstrap 后速度未知，零速起步
  ++kf_count_total_;
  consec_fail_ = 0;
  tum_active_ = true;  // bootstrap 成功：之后的位姿才允许进 TUM
  publishPose(kf1->T_w_i, stamp, true);
  return true;
}

void VisualCPipeline::reanchorVisualMap(const PyramidPtr& pyr, double stamp,
                                       const Eigen::Isometry3d& T_w_i) {
  // kVio 安全恢复（P2）：只重建"视觉地图"，保留位姿/速度/bias/重力/尺度。
  // Iteration4 ab9/ab11 实测旧实现是永久失败的根源：它拿崩坏前的 latest_kf_
  // 当 host（图像陈旧）、且要求参考 KF 基线 ∈[0.3,2.5]m（本数据旋转主导段
  // 相邻 KF 基线只有毫米级，永远选不到）→ 重建 0/978 → 地标池清空后再也无
  // 点可跟、也无成功帧可建 KF → 之后整段轨迹 100% 失败。
  // 现在改为：
  //   1) 用"当前帧图像 + 陀螺锚定的传播位姿"作新 host（图像与位姿同源）；
  //   2) 参考 KF 取窗口内基线最大者（下限 0.06m，保证深度可观测）；
  //   3) 只有成功初始化足够多新点才提交清空旧图，否则保留旧图下帧重试。
  const size_t n_old_lm = estimator_->landmarks.size();
  consec_fail_ = 0;  // 本轮已处理，避免同帧/每帧重复触发

  // ---- 新 host（仅候选，提交时再入窗）----
  const KfPtr host = std::make_shared<KfState>();
  host->id = next_kf_id_++;
  host->stamp = stamp;
  host->pyr = pyr;
  host->T_w_i = T_w_i;
  host->affine_a = 1.0;
  host->affine_b = 0.0;
  const Eigen::Isometry3d T_w_c_host = host->T_w_i * T_i_c_;

  // ---- 参考 KF：基线最接近 1.5m 者（深度最可观测；Iteration8 放宽）----
  // 旧规则"基线最大者、上限 3.0m"在饿死段被两处实测否决：基线漂到 4-12m
  // 全部超上限 → 无参考 → 重建永久推迟。现接受 [0.06, 6.0]m 并优先选深度
  // 可观测性最好的 ~1.5m（过大基线遮挡/出画风险高，纯最大基线并不优）。
  // Iteration18 F2"时间最近优先"已否决（i18v3）：err min 25.9→0.5 证明相对
  // 位姿质量改善，但近基线深度分辨率不足，重建产出仍个位数/550 点，全局
  // track_ok 736→466、landmarks 52→9——死推段真正缺的不是"旧参考"，是位姿
  // 发散本身（[100,120) kf 行 flow>60px 占 62%，初值错 → 匹配全灭）。
  KfPtr ref;
  double ref_baseline = 0.0;
  int n_blk = 0;
  double blk_min = 1e18, blk_max = 0.0;
  for (const auto& cand : estimator_->window) {
    if (!cand || !cand->pyr || cand->id == host->id) continue;
    const double baseline =
        (cand->T_w_i.translation() - host->T_w_i.translation()).norm();
    ++n_blk;
    blk_min = std::min(blk_min, baseline);
    blk_max = std::max(blk_max, baseline);
    if (baseline < 0.06 || baseline > 6.0) continue;
    if (!ref || std::abs(baseline - 1.5) < std::abs(ref_baseline - 1.5)) {
      ref = cand;
      ref_baseline = baseline;
    }
  }
  if (!ref) {
    // 8c 兜底：窗口 KF 基线全部超 [0.06,6.0]m 说明旧地图已整体失配（8b 实测
    // 基线漂到 17m 后"无参考"推迟重复到轨迹结束，无 KF 无新点、全靠死推）。
    // 连续 3 次无参考 → 放弃旧窗口的深度参考资格，提交"锚重建"：清空地标池、
    // 当前帧入窗作新锚，不初始化深度（等基线恢复后由常规重建/KF 路径补点）。
    // 保留位姿/速度/bias/重力，IMU 链不撕裂。
    ++reanchor_noref_streak_;
    if (reanchor_noref_streak_ < 3) {
      logf(LogLevel::kWarn,
           "[track] 视觉地图重建推迟：无可用参考 KF（window=%zu 基线=[%.3f,"
           "%.3f]m，阈值=[0.06,6.0]）；保留旧地图",
           estimator_->window.size(), n_blk ? blk_min : 0.0,
           n_blk ? blk_max : 0.0);
      return;
    }
    const size_t n_lm_stale = estimator_->landmarks.size();
    accumulateLandmarksToDump();  // 8f：清池前累积历史点云
    estimator_->dropPrior();
    estimator_->landmarks.clear();
    for (const auto& kf : estimator_->window) kf->hosted.clear();
    lm_fail_count_.clear();
    lm_consec_fail_.clear();
    // Iteration10：窗口里漂离 host >6m 的 KF 必须清理，否则下一轮参考基线恒
    // 22m（实测）→「无可用参考 KF」每 3s 锚重建循环到轨迹结尾。漂离块若是
    // 锚定帧（pose_fixed，k=0 永不可边缘化——实测 22m 老锚正是视觉健康期的
    // KF，死推冻结期锚 KF 全堆在 host 同点基线 0.000）则无法逐个边缘化，只能
    // 整窗重置：dropPrior 已执行，窗口清空后 host 即新锚定帧（addKeyframe 对
    // 空窗自动 pose_fixed）。
    {
      bool far_fixed = false, far_any = false;
      for (const auto& kf : estimator_->window) {
        if ((kf->T_w_i.translation() - host->T_w_i.translation()).norm() >
            6.0) {
          far_any = true;
          if (kf->pose_fixed) far_fixed = true;
        }
      }
      if (far_fixed) {
        estimator_->window.clear();
        estimator_->clearPreintCache();
      } else {
        int guard = 0;
        while (far_any && guard++ < 8) {
          std::string why;
          if (!estimator_->marginalizeOne(&why)) break;
          far_any = false;
          for (const auto& kf : estimator_->window) {
            if ((kf->T_w_i.translation() - host->T_w_i.translation()).norm() >
                6.0) {
              far_any = true;
              break;
            }
          }
        }
      }
    }
    estimator_->addKeyframe(host);
    latest_kf_ = host;
    last_a_ = 1.0;
    last_b_ = 0.0;
    ++kf_count_total_;
    setPropRef(host->T_w_i, stamp, VelMode::kKeep);
    syncPropVelFromBA();
    reanchor_noref_streak_ = 0;
    // 锚重建不入深度点，但窗口会随重建增长 → 立即按窗口大小裁剪
    {
      int guard = 0;
      while (static_cast<int>(estimator_->window.size()) >
                 est_opt_.window_size &&
             guard++ < 4) {
        std::string why;
        if (!estimator_->marginalizeOne(&why)) break;
      }
    }
    logf(LogLevel::kWarn,
         "[track] kVio 锚重建（无参考深度）t=%.3f：旧地标 %zu 清除，host KF %ld 当前帧"
         "（连续 %d 次无参考，基线=[%.3f,%.3f]m）；地图空窗期由死推衔接",
         stamp, n_lm_stale, static_cast<long>(host->id), 3,
         n_blk ? blk_min : 0.0, n_blk ? blk_max : 0.0);
    return;
  }
  reanchor_noref_streak_ = 0;

  // ---- 深度初始化（先收集，成功才提交）----
  std::vector<std::pair<SelectedPoint, double>> accepted;
  accepted.reserve(1200);
  int n_cand = 0, n_err_ok = 0;
  double err_sum = 0.0, err_min = 1e18, err_max = 0.0;
  const Eigen::Isometry3d T_w_c_ref = ref->T_w_i * T_i_c_;
  for (const auto& sp : selector_->select(pyr)) {
    ++n_cand;
    double rho = 0.0, quality = 0.0, best_err = 1e18;
    if (!searchDepth(cam_, ref->pyr, T_w_c_ref, T_w_c_host, stereo_opt_, sp, rho,
                     quality, &best_err)) {
      if (best_err <= stereo_opt_.accept_err) ++n_err_ok;
      err_sum += best_err;
      err_min = std::min(err_min, best_err);
      err_max = std::max(err_max, best_err);
      continue;
    }
    accepted.emplace_back(sp, rho);
  }
  const int n_new = static_cast<int>(accepted.size());
  const int n_fail = n_cand - n_new;
  const double err_mean = n_fail > 0 ? err_sum / n_fail : 0.0;

  // 重建成功才提交：少于 30 个可用深度说明参考帧仍不可用，保留旧图避免
  // "清空后无点可用"死锁（下帧用更新后的传播位姿再试）。
  // 8d 低产升级：位姿失配期间光度搜索凑不齐新点是常态，单纯"保留旧地图"
  // 无终止条件（实测推迟 80+ 次/锚重建循环到轨迹结束）。连续 4 次低产推迟
  // 即强制提交（哪怕 0 新点）：锚重置到当前位姿 → 光度搜索从最新位姿重新
  // 开始；短暂失配时重建通常 1-2 次内成功，升级不会误伤。
  if (n_new < 30) {
    ++reanchor_lownew_streak_;
    if (reanchor_lownew_streak_ < 4) {
      logf(LogLevel::kWarn,
           "[track] 视觉地图重建推迟（第 %d 次）：新地标仅 %d/%d（参考 KF %ld "
           "基线 %.2fm）；err min/mean/max=%.1f/%.1f/%.1f err≤阈 %d；保留旧地图",
           reanchor_lownew_streak_, n_new, n_cand, static_cast<long>(ref->id),
           ref_baseline, err_min, err_mean, err_max, n_err_ok);
      return;
    }
    logf(LogLevel::kWarn,
         "[track] kVio 强制低产重建 t=%.3f（连续 %d 次新地标不足）：旧地标 %zu 清除，"
         "新地标 %d/%d（参考 KF %ld 基线 %.2fm）；空窗期死推衔接",
         stamp, reanchor_lownew_streak_, n_old_lm, n_new, n_cand,
         static_cast<long>(ref->id), ref_baseline);
    reanchor_lownew_streak_ = 0;
  } else {
    reanchor_lownew_streak_ = 0;
  }

  // 8f：清池前把当前成熟地标追加进历史点云（关机时与现池合并导出）——
  // 8e 末次低产重建清空池后到结束无恢复，PCD 只写现池 → 0 点。
  accumulateLandmarksToDump();
  estimator_->dropPrior();  // 先验可能引用即将销毁的地标参数块
  estimator_->landmarks.clear();
  for (const auto& kf : estimator_->window) kf->hosted.clear();
  estimator_->addKeyframe(host);  // 继承 back 的 v/bg/ba
  for (const auto& pr : accepted) {
    estimator_->addLandmarkFromPoint(host, pr.first, pr.second,
                                     stereo_opt_.min_depth,
                                     stereo_opt_.max_depth);
  }
  latest_kf_ = host;
  last_a_ = 1.0;
  last_b_ = 0.0;
  ++kf_count_total_;
  // 传播基准设回"当前帧位姿"：崩坏期间速度已按帧衰减，冻结在 host 只会让
  // 下一帧初值继续落后于真实运动。
  setPropRef(host->T_w_i, stamp, VelMode::kKeep);
  // 死推速度同步为 BA 速度（8b）：host 继承了 back 的 v，比衰减的差分速度
  // 可信——否则下一帧 searchDepth 仍沿错误方向搜索，重建继续全灭。
  syncPropVelFromBA();
  logf(LogLevel::kWarn,
       "[track] kVio 视觉地图重建成功 t=%.3f：旧地标 %zu → 新地标 %d/%d（host KF "
       "%ld 当前帧, 参考 KF %ld, 基线 %.2fm）；err min/mean/max=%.1f/%.1f/%.1f",
       stamp, n_old_lm, n_new, n_cand, static_cast<long>(host->id),
       static_cast<long>(ref->id), ref_baseline, err_min, err_mean, err_max);
}

void VisualCPipeline::resetToBootstrap() {
  // 滑窗/地标已不可信（初始化几何差或跟踪崩坏后池坍缩无法自愈）：
  // 全部推倒，重做 bootstrap。世界系重新定义，之前发布的轨迹不回改。
  logf(LogLevel::kWarn, "[track] 连续 %d 帧跟踪失败，重置滑窗并重做 bootstrap",
       consec_fail_);
  // 整体重建：prior/缓存/计数器等任何残留都可能引用已销毁 KF 的参数块
  estimator_ = std::make_unique<SlidingWindowEstimator>(cam_, T_i_c_, est_opt_);
  estimator_->imu = &imu_buf_;
  bootstrap_ = std::make_unique<VisualBootstrap>(cam_, bootstrap_opt_);
  latest_kf_.reset();
  kf_count_total_ = 0;
  last_pose_valid_ = false;
  prop_ref_stamp_ = 0.0;
  prop_ref_T_w_i_ = Eigen::Isometry3d::Identity();
  prop_ref_vel_w_.setZero();
  last_a_ = 1.0;
  last_b_ = 0.0;
  consec_fail_ = 0;
  reanchor_noref_streak_ = 0;
  reanchor_lownew_streak_ = 0;
  // Estimator landmark/KF IDs restart at zero. Do not carry failure counters
  // or host de-duplication state from the demolished world/window into them.
  lm_fail_count_.clear();
  lm_fail_reason_.clear();
  lm_consec_fail_.clear();
  factor_host_stamps_.clear();
  // g_vo_w_ is expressed in the old bootstrap world. The next anchor defines a
  // new world frame, so it must be recomputed from the stationary acc estimate.
  g_vo_w_valid_ = false;
  vio_dbg_frames_ = 0;
  track_min_depth_ = stereo_opt_.min_depth;
  track_max_depth_ = stereo_opt_.max_depth;
  tum_active_ = false;  // 推倒重来：占位帧不进 TUM，待重新 bootstrap
  stage_ = Stage::kBootstrap;
}

bool VisualCPipeline::propagateTo(double stamp, Eigen::Isometry3d& T_w_i_out,
                                  Eigen::Matrix3d* dR_gyro_out,
                                  double* sigma_rot_out) {
  if (dR_gyro_out) *dR_gyro_out = Eigen::Matrix3d::Identity();
  if (sigma_rot_out) *sigma_rot_out = -1.0;
  const double dt = stamp - prop_ref_stamp_;
  if (prop_ref_stamp_ <= 0.0 || dt <= 0.0 || dt > 0.5) {
    // 间隔异常（首帧/大丢帧）不做速度外推，保持基准位姿
    ++stat_prop_bad_dt_;
    T_w_i_out = prop_ref_T_w_i_;
    return false;
  }
  Eigen::Isometry3d T = prop_ref_T_w_i_;
  // 1) 陀螺预积分定旋转（bias 取窗口最新 KF 估计；窗口空时按 bg=0——
  //    bootstrap/VO 阶段也要推进旋转，失败帧旋转冻结是旋转 HF 主因）
  {
    std::vector<ImuSample> seg;
    bool have = imu_buf_.range(prop_ref_stamp_, stamp, seg) && seg.size() >= 2;
    if (!have) {
      // 图像 stamp = header + img_time_offset(0.1s)，离线按 stamp 序回放时
      // 处理图像的瞬间 IMU 只到 header 时刻 → 尾部恒缺 0.1s（无IMU 51% 的
      // 根源）。尾部缺失用最后样本零阶外推补齐（0.1s 内陀螺变化可忽略）。
      const double back = imu_buf_.backStamp();
      if (imu_buf_.size() >= 2 && prop_ref_stamp_ >= imu_buf_.frontStamp() &&
          stamp > back && back >= prop_ref_stamp_) {
        if (imu_buf_.range(prop_ref_stamp_, back, seg) && seg.size() >= 2) {
          ImuSample tail = seg.back();
          tail.stamp = stamp;
          seg.push_back(tail);
          have = true;
        }
      }
    }
    if (have) {
      Eigen::Vector3d bg = Eigen::Vector3d::Zero();
      if (!estimator_->window.empty()) {
        bg = Eigen::Vector3d(estimator_->window.back()->bg);
      } else if (bg_init_valid_) {
        bg = bg_init_;  // bootstrap/VO 阶段用静止段 bias，不用 0
      }
      Preintegration pre(est_opt_.imu, bg, Eigen::Vector3d::Zero());
      pre.integrate(seg);
      // [fp-prop] 传播指纹：n=积分段样本数、g/a=段陀螺/加计校验和、bg=偏置、
      // dR=旋转增量。n/g/a/bg 任一不一致 → IMU 缓冲内容或插值边界有非确定；
      // 全一致而 dR 不一致 → Preintegration/expR 内部非确定。
      {
        double fg = 0.0, fa = 0.0;
        for (const auto& s : seg) {
          fg += s.gyro.sum();
          fa += s.acc.sum();
        }
        if (std::getenv("VC_VERBOSE_FP") != nullptr) {
          logf(LogLevel::kInfo,
               "[fp-prop] #%ld t=%.3f ref=%.6f n=%zu g=%.15e a=%.15e bg=%.15e "
               "dR=%.15e",
               frame_count_, stamp, prop_ref_stamp_, seg.size(), fg, fa, bg.sum(),
               pre.dR.sum());
        }
      }
      T.linear() = T.linear() * pre.dR;
      if (dR_gyro_out) *dR_gyro_out = pre.dR;
      if (sigma_rot_out) {
        // 预积分协方差旋转块对角均值开方（1σ，rad）
        const double v = 0.5 * (pre.cov(0, 0) + pre.cov(1, 1) + pre.cov(2, 2));
        *sigma_rot_out = std::sqrt(std::max(v, 0.0));
      }
    } else {
      ++stat_prop_no_imu_;  // IMU 覆盖不足：旋转不推进（零增量帧来源）
    }
  }
  // 2) 匀速外推定平移
  T.translation() += prop_ref_vel_w_ * dt;
  T_w_i_out = T;
  return true;
}

void VisualCPipeline::setPropRef(const Eigen::Isometry3d& T_w_i, double stamp,
                                 VelMode mode, int visual_inliers) {
  const double dt = stamp - prop_ref_stamp_;
  if (mode == VelMode::kDiff && prop_ref_stamp_ > 0.0 && dt > 1e-3) {
    // 真实跟踪帧：用位姿差分更新速度。
    // 8f：差分必须先过合理性门——退化位姿跳变（4-6m/帧）会让差分炸到几十
    // m/s，随后被 3.0 钳制成"以 3m/s 死推数十秒"（8h 实测 |v|=3.00 持续
    // 60s → path 170m vs ref 67m）。超过 1.5m/s 的瞬时差分只可能来自位姿
    // 跳变（步行 <1.5m/s），拒绝并沿用旧速度。
    // Iteration11：上限 2.5→1.5。2.5 门下实测差分冲到 2.41 被采信 → pts=0
    // 段 kKeep 冻结 13.3s（ref 1.17 m/s）。
    const Eigen::Vector3d v_new =
        (T_w_i.translation() - prop_ref_T_w_i_.translation()) / dt;
    // Iteration17：stance 期豁免近零门。8i 的 0.12 下限防"GN 退化冻结帧差分
    // ≈0 把速度归零"，但真停步（IMU stance 证据：陀螺安静+比力≈重力）时差分
    // 本应≈0——i17 实测 tail（130-135s）5 次 stance ZUPT 后 v_old 恒 0.25，
    // 8 连 [vel] 拒绝 v_new=0.00（accept=0），停步期 est 仍以 0.25 m/s 匀速
    // 外推（1.18m vs ref 0.05m）。防冻结语义由 IMU stance 证据区分：GN 冻结
    // 但 IMU 仍行走（stance=false）的帧，0.12 门照常生效。
    const bool kdiff_accept =
        (v_new.norm() >= 0.12 && v_new.norm() <= 1.5) ||
        (prop_stance_ && v_new.norm() < 0.12);
    // Iteration14 诊断：[10,20) 欠速 0.17 vs ref 0.57——记录 kDiff 决策
    // （v_new 量级/采信与否），定位欠速来源（GN 差分 vs 门控拒绝）。
    {
      static int dbg_vel = 0;
      if (dbg_vel < 1500) {
        ++dbg_vel;
        logf(LogLevel::kInfo,
             "[vel] t=%.3f mode=diff v_new=%.3f v_old=%.3f accept=%d",
             stamp, v_new.norm(), prop_ref_vel_w_.norm(),
             kdiff_accept ? 1 : 0);
      }
    }
    if (kdiff_accept) {
      // Iteration25 实验（VC_VBIAS）：高内点视觉帧上估计世界系 IMU 残差
      // 偏置。IMU 预测 Δv（=dv_raw-anchor_ba_w_·dt）与视觉 Δv 的差只含
      // 残差与视觉噪声；真实步态加速度在两侧相消（区别于 i23 直接低通
      // dv_raw，后者把步态加速度当偏置吃掉）。α=0.02 慢更新，|b|≤1.5。
      const char* vb_env = std::getenv("VC_VBIAS");
      const double alpha_vb = vb_env ? std::atof(vb_env) : vbias_alpha_;
      const char* vi_env = std::getenv("VC_VBIAS_INL");
      const int inl_min = vi_env ? std::atoi(vi_env) : vbias_inlier_min_;
      const char* warm_env = std::getenv("VC_VBIAS_WARM");
      const double warm_rel = warm_env ? std::atof(warm_env) : vbias_warm_;
      // 预热以首个 VIO 帧时间为原点（t_rel 由日志外部对照，无需硬编码 bag T0）
      if (stage_ == Stage::kVio && !vbias_t0_set_) {
        vbias_t0_ = stamp;
        vbias_t0_set_ = true;
      }
      if (stage_ == Stage::kVio && alpha_vb > 0.0 &&
          stamp - vbias_t0_ >= warm_rel && visual_inliers >= inl_min &&
          dt > 0.03 && dt < 0.2) {
        std::vector<ImuSample> seg;
        if (imu_buf_.range(prop_ref_stamp_, stamp, seg) && seg.size() >= 3) {
          Eigen::Vector3d bg = Eigen::Vector3d::Zero();
          Eigen::Vector3d ba = Eigen::Vector3d::Zero();
          if (!estimator_->window.empty()) {
            bg = Eigen::Vector3d(estimator_->window.back()->bg);
            ba = Eigen::Vector3d(estimator_->window.back()->ba);
          }
          Preintegration pre(est_opt_.imu, bg, ba);
          pre.integrate(seg);
          const Eigen::Vector3d g_w(0.0, 0.0, -est_opt_.gravity_norm);
          const Eigen::Vector3d dv_raw =
              prop_ref_T_w_i_.linear() * pre.dv + g_w * pre.duration();
          const Eigen::Vector3d dv_imu_pred =
              dv_raw - anchor_ba_w_ * pre.duration();
          const Eigen::Vector3d dv_vis = v_new * dt;
          const Eigen::Vector3d resid =
              (dv_imu_pred - dv_vis) / std::max(pre.duration(), 1e-3);
          if (resid.norm() < 3.0) {
            anchor_ba_w_ = (1.0 - alpha_vb) * anchor_ba_w_ + alpha_vb * resid;
            const double bn = anchor_ba_w_.norm();
            if (bn > 1.5) anchor_ba_w_ *= 1.5 / bn;
            static int vbias_cnt = 0;
            if (++vbias_cnt <= 12 || vbias_cnt % 100 == 0) {
              logf(LogLevel::kInfo,
                   "[vbias] #%d resid=%.3f |b_w|=%.3f inl=%d", vbias_cnt,
                   resid.norm(), anchor_ba_w_.norm(), visual_inliers);
            }
          }
        }
      }
      prop_ref_vel_w_ = v_new;
    }
  } else if (mode == VelMode::kDecay) {
    // 完全失败帧：速度缓慢衰减，防止持续失败时匀速外推发散。
    // 注意（8c）：imu_dominant 帧绝不能用衰减——8b 实测衰减把死推速度 20
    // 帧内打到 ~0 → 死推位置冻结 → 与窗口 KF 基线 <0.06m → 重建永久"无参考"
    // → 后 100s 零 KF 零地标。imu_dominant 用 kKeep 保持 BA 速度。
    prop_ref_vel_w_ *= 0.85;
  } else if (mode == VelMode::kImu) {
    // Iteration11：点池全灭失败帧——速度锚定 IMU 预积分增量，不再 kKeep 纯
    // 保持。实测 pts=0 全灭段（58.1-71.4s，13.3s）kKeep 冻结 |v|=2.41、
    // （28.3-32.2s，3.9s）冻结 0.43：匀速外推对步行加减速完全失明，加计
    // 预积分直接量测速度变化。对齐后 g_w 精确已知（applyAlignment 将世界
    // z 对齐重力）。
    // Iteration14：VO 阶段同样激活（修复 [10,20) 欠速 0.17 vs ref 0.57——
    // VO 期重力未知曾使 kImu 不生效、退化 kKeep）。世界系=初始体系
    // （T_w_i0=Identity），重力用静止段先验 g_w=-g·f_body_norm（实测倾角
    // 仅 1.1°，残余常量由 anchor_ba_w_ 低通吸收）；无静止段先验
    // （acc_init_valid_=false）时 VO 不激活（等价 kKeep）。
    Eigen::Vector3d g_w(0.0, 0.0, -est_opt_.gravity_norm);
    bool imu_active = (stage_ == Stage::kVio);
    if (stage_ == Stage::kVo && acc_init_valid_) {
      imu_active = true;
      // Iteration19：必须用 bootstrap 锚定世界系下的重力（含外参旋转与
      // acc_init_stamp_→kf0 的陀螺传播），不能直接把 IMU 体系的 acc_init_
      // 当世界向量，更不能用 (0,0,-g)（T_i_c ~90°）。
      if (g_vo_w_valid_) {
        g_w = g_vo_w_;
      } else {
        g_w = -est_opt_.gravity_norm * acc_init_.normalized();
      }
    }
    if (imu_active && prop_ref_stamp_ > 0.0 && dt > 1e-3 && dt < 0.5) {
      std::vector<ImuSample> seg;
      bool have = imu_buf_.range(prop_ref_stamp_, stamp, seg);
      if (!have) {
        // 尾部缺 0.1s（图像 stamp=header+0.1s）：末端样本零阶外推，
        // 同 propagateTo。
        const double back = imu_buf_.backStamp();
        if (imu_buf_.size() >= 2 && prop_ref_stamp_ >= imu_buf_.frontStamp() &&
            stamp > back && back >= prop_ref_stamp_) {
          if (imu_buf_.range(prop_ref_stamp_, back, seg)) {
            ImuSample tail = seg.back();
            tail.stamp = stamp;
            seg.push_back(tail);
            have = true;
          }
        }
      }
      if (have && seg.size() >= 2) {
        // bg/ba 取窗口最新估计（与 propagateTo 的 bg 同源；ba 必须补偿——
        // 首版 ba=0 时失败段速度以 ~1.3 m/s² 系统漂移，30s 内冲到 3.0 钳制，
        // path 133.7 vs ref 67（2× 过冲）；估计器在 VIO 模式下优化 ba，
        // BA 拟合值才是真实偏置）。
        Eigen::Vector3d bg = Eigen::Vector3d::Zero();
        Eigen::Vector3d ba = Eigen::Vector3d::Zero();
        if (!estimator_->window.empty()) {
          bg = Eigen::Vector3d(estimator_->window.back()->bg);
          ba = Eigen::Vector3d(estimator_->window.back()->ba);
        } else if (bg_init_valid_) {
          bg = bg_init_;  // bootstrap/VO 阶段用静止段 bias
        }
        Preintegration pre(est_opt_.imu, bg, ba);
        pre.integrate(seg);
        double max_gyr = 0.0, max_af = 0.0;
        for (const auto& s : seg) {
          max_gyr = std::max(max_gyr, s.gyro.norm());
          max_af = std::max(max_af, std::abs(s.acc.norm() - est_opt_.gravity_norm));
        }
        const bool stance = max_gyr < 0.15 && max_af < 1.0;
        // Iteration17：记录 stance 供 kDiff 门与钳制下限使用（非 kImu 帧
        // 沿用最近一次判定，帧间 0.1s stance 状态延续性高）。
        prop_stance_ = stance;
        // dv 口径与后端 IMU 残差 rv 一致（preintegration.cpp:49：
        // dv = ∫dR·am dt，区间起始体系、不含重力）：
        //   dv = R_iᵀ(Δv_w − g·dt) ⇒ v1 = v0 + R_i·dv + g_w·dt，
        // R_i 取区间起点旋转（此刻 prop_ref_T_w_i_ 尚未更新）；g_w 按阶段取
        // （VIO=对齐后 (0,0,-g)，VO=静止段先验，见上方 imu_active 推导）。
        const Eigen::Matrix3d R_ref = prop_ref_T_w_i_.linear();
        const double dur = pre.duration();
        // Iteration13：世界系残差偏置（重力方向对齐残差 1.36° → 世界系常量
        // [-2.33,0.03,-0.03] m/s²，i12v2 [anchor-dv] 实测；含 ba 未覆盖项）。
        // 每帧在预积分内扣除；世界系观测无需 Rᵀ、不被姿态变化稀释。
        const Eigen::Vector3d dv_raw = R_ref * pre.dv + g_w * dur;
        const Eigen::Vector3d dv_w = dv_raw - anchor_ba_w_ * dur;
        // 支撑相（陀螺安静+比力≈重力）真实 Δv≈0 ⇒ dv_raw/dt 即世界系加速度
        // 残差观测，低通跟踪（α=0.1，静止帧多时收敛快）。姿态变化帧 Rᵀ 变换
        // 会把体系系观测搅混——世界系观测天然免疫（Iteration12 体系系模型
        // 的 residual 被姿态旋转稀释，长期漂移增速 0.7 m/s² 量级）。
        if (stance) {
          anchor_ba_w_ = 0.7 * anchor_ba_w_ + 0.3 * (dv_raw / dt);
        }
        prop_ref_vel_w_ += dv_w;
        // 步行 ZUPT（恢复）：纯惯性无法感知停步（静止期加计只读重力，Δv≈0
        // ⇒ 速度保持——i12v1 实测 [125,140) 停步期 |v|=1.5 保持 15s 冲出
        // 14.3m vs ref 2.0）。残差偏置每帧扣除只压漂移增速，停步仍需
        // stance 阻尼收敛到 0。重力对齐残差 ~1.4° 由 anchor_ba_w_ 吸收，
        // 补偿后 stance 帧 dv_w≈0，ZUPT 不再吞真实运动。
        if (stance) {
          prop_ref_vel_w_ *= 0.5;
        }
        // [anchor] 诊断（Iteration11b/12/13）：dv/|ba|/|bw|/stance/残差轨迹。
        // res=|dv_raw|/dt 为未补偿加速度级残差（与 p50=0.19 口径可比）。
        {
          static int dbg_anchor = 0;
          if (dbg_anchor < 1500) {
            ++dbg_anchor;
            logf(LogLevel::kInfo,
                 "[anchor] t=%.3f |dv|=%.4f |ba|=%.4f |bw|=%.4f st=%d "
                 "res=%.4f |v|=%.4f",
                 stamp, pre.dv.norm(), ba.norm(), anchor_ba_w_.norm(),
                 stance ? 1 : 0, dv_raw.norm() / std::max(dt, 1e-6),
                 prop_ref_vel_w_.norm());
          }
        }
      }
    }
  }
  // 绝对钳制（Iteration8）：视觉差分在部分内点/曝光跳变帧会炸出荒谬速度
  // （实测饿死段基线漂到 4-12m → reanchor 参考基线超上限 → 重建永久推迟，
  // 且 stereo 搜索平移垃圾化 → err=1e18 结构性全灭）。
  // Iteration11：总钳制 3.0→1.5。kImu 锚定后失败段速度仍可漂移（ba 未收敛 +
  // 重力方向残差 ~0.13 m/s²，实测 3.9s 失败段 0.27→3.00 vs ref 1.34）；3.0
  // 钳制下 kDiff 差分(3.0·dt>1.5 门)也被拒 → v 卡死在 3.0 无法回收。1.5 与
  // kDiff/sync 门一致，漂移被截断在步行区间。
  {
    const double kMaxPropVel = 1.5;
    // Iteration17：stance 期下限 0.25→0.05。0.25 下限把 stance ZUPT（×0.5）
    // 的收敛成果每帧顶回 0.25（i17 实测 tail 5 次 stance ZUPT 后 v_old 恒
    // 0.25，停步期 est 仍以 0.25 m/s 匀速外推 1.18m vs ref 0.05m）；8i 防冻
    // 结下限只对非 stance 生效（stance 由 IMU 证据判定，非 stance 期防冻结
    // 语义不变）。
    const double kMinPropVel = prop_stance_ ? 0.05 : 0.25;
    const double vn = prop_ref_vel_w_.norm();
    if (vn > kMaxPropVel) {
      prop_ref_vel_w_ *= kMaxPropVel / vn;
    } else if (vn > 1e-6 && vn < kMinPropVel) {
      // 8f：死推速度下限（0.25m/s，真实步行 0.6m/s）。8i 实测衰减到 ~0 后
      // 位置冻结且无法自恢复（视觉差分同时为 0）。
      prop_ref_vel_w_ *= kMinPropVel / vn;
    }
  }
  prop_ref_T_w_i_ = T_w_i;
  prop_ref_stamp_ = stamp;
}

void VisualCPipeline::syncPropVelFromBA() {
  if (stage_ != Stage::kVio || estimator_->window.empty()) return;
  const auto& back = estimator_->window.back();
  if (!back->has_velocity) return;
  Eigen::Vector3d v_ba(back->v[0], back->v[1], back->v[2]);
  const double vn = v_ba.norm();
  // 8f：退化段 BA 速度同样会冲到钳制上限（3m/s）；超过 1.5m/s 的估计不可信
  // （步行平台 ~1.1m/s；Iteration11 实测 2.41 被采信后 pts=0 段 kKeep 冻结
  // 13.3s），保留原死推速度，避免重建后立刻以荒谬速度外推。
  if (vn > 1.5) return;
  // Iteration10：点池全灭/窗口退化期间 BA 速度会被估成 ~0（窗口 KF 全由死推
  // 锚成、基线不增长 → 平移无观测）。采纳近零速度会让死推速度归零 → 位置
  // 冻结（实测 [10-58]s v=0.00 vs ref 0.61 m/s，丢 29m 行程）→ 基线恒定 →
  // 后续重建 searchDepth 沿错误位姿搜索 err=1e18 → 自愈永久失效。低于真实
  // 步行（0.6m/s）一半的 BA 速度不采信，保持原死推速度。
  // Iteration11：下限 0.15→0.2。实测对齐后 IMU 因子把 BA 速度压到 ~0.11
  // （窗口平移欠约束的退化解），kKeep 采信后死推近停（ref 1.15）。
  if (vn < 0.2) return;
  // Iteration14 诊断：v_old p50 全程 0.25-0.35（ref 0.47-0.68）——嫌疑 sync
  // 用欠速 BA 速度每帧覆盖死推速度。记录 v_ba 分布定位。
  {
    static int dbg_sync = 0;
    if (dbg_sync < 1500) {
      ++dbg_sync;
      logf(LogLevel::kInfo, "[sync] v_ba=%.3f v_old=%.3f", vn,
           prop_ref_vel_w_.norm());
    }
  }
  prop_ref_vel_w_ = v_ba;
}

namespace {
// 0.05m 体素键：建图点跨帧去重（沿用原 PCD 导出分辨率）。
std::uint64_t mappingVoxelKey(const Eigen::Vector3d& p) {
  const long long x = static_cast<long long>(std::llround(p.x() / 0.05));
  const long long y = static_cast<long long>(std::llround(p.y() / 0.05));
  const long long z = static_cast<long long>(std::llround(p.z() / 0.05));
  return (static_cast<std::uint64_t>(x) * 73856093ULL) ^
         (static_cast<std::uint64_t>(y) * 19349663ULL) ^
         (static_cast<std::uint64_t>(z) * 83492791ULL);
}
}  // namespace

int VisualCPipeline::buildMappingPoints(
    const PyramidPtr& pyr, const Eigen::Isometry3d& T_w_c_cur) {
  if (!pyr || !latest_kf_) return 0;
  const Eigen::Isometry3d T_w_c_ref = latest_kf_->T_w_i * T_i_c_;
  // 近参考优先；失败时用窗口内最远 KF 补充。所有点只进独立建图容器。
  std::vector<std::pair<KfPtr, Eigen::Isometry3d>> refs;
  refs.emplace_back(latest_kf_, T_w_c_ref);
  KfPtr far_ref;
  double far_base = 0.0;
  for (const auto& kf : estimator_->window) {
    if (!kf || !kf->pyr || kf->id == latest_kf_->id) continue;
    const double b =
        ((kf->T_w_i * T_i_c_).translation() - T_w_c_cur.translation()).norm();
    if (b > far_base) {
      far_base = b;
      far_ref = kf;
    }
  }
  if (far_ref) refs.emplace_back(far_ref, far_ref->T_w_i * T_i_c_);
  const auto selected = selector_->select(pyr);
  int n_new = 0;
  for (const auto& sp : selected) {
    double rho = 0.0, quality = 0.0;
    bool ok = false;
    for (const auto& ref : refs) {
      if (searchDepth(cam_, ref.first->pyr, ref.second, T_w_c_cur,
                      stereo_opt_, sp, rho, quality)) {
        ok = true;
        break;
      }
    }
    if (!ok) continue;
    const Eigen::Vector3d p_h =
        cam_.unprojectNormalized(sp.uv.x(), sp.uv.y()) / rho;
    const Eigen::Vector3d p_w = T_w_c_cur * p_h;
    if (!p_w.allFinite()) continue;
    if (!mapping_voxels_.insert(mappingVoxelKey(p_w)).second) continue;
    MappingPoint mp;
    mp.p_w = p_w;
    mp.depth = p_h.z();
    mapping_points_[next_mapping_id_++] = mp;
    ++n_new;
  }
  return n_new;
}

int VisualCPipeline::accumulateLandmarksToDump() {
  // Iteration28：点云导出不再只保留"mature 且 host 在窗"的幸存者。
  // i27 实测累计新建 6577 个地标，却只导出 128 点——绝大多数已成功三角化
  // （searchDepth 通过、rho 有效）但观测数 <3 或 host 已出窗的点被过滤。
  // 现在归档两类点：
  //   1) 后端退役/清理时进入 archived_world_points_ 的最后世界坐标；
  //   2) 当前池中所有具有有效 last_p_w 的地标（无论 mature/host 是否在窗）。
  // 仍拒绝 rho 非法、非有限坐标与超深度范围者，不引入新的质量阈值。
  if (!estimator_) return 0;
  estimator_->refreshLandmarkWorldPoints();
  int added = 0;
  int n_pool = 0, n_have_p = 0, n_arch = 0;
  auto store = [&](LmId id, const Eigen::Vector3d& p_w, double depth = -1.0) {
    if (!p_w.allFinite()) return;
    // 用既有 stereo 物理范围剔除病态飞点（2× 余量给 BA/位姿误差）。
    if (depth > 0.0 &&
        (depth < 0.5 * stereo_opt_.min_depth ||
         depth > 2.0 * stereo_opt_.max_depth)) {
      return;
    }
    auto it = pcd_by_lm_.find(id);
    if (it == pcd_by_lm_.end()) {
      pcd_by_lm_[id] = p_w.cast<float>();
      ++added;
    } else {
      it->second = p_w.cast<float>();  // 同一地标只保留最后优化坐标
    }
  };
  for (const auto& item : estimator_->archivedWorldPoints()) {
    ++n_arch;
    store(item.first, item.second);
  }
  estimator_->clearArchivedWorldPoints();
  for (const auto& kv : estimator_->landmarks) {
    const LmPtr& lm = kv.second;
    if (!lm) continue;
    ++n_pool;
    if (!lm->has_last_p_w) continue;
    ++n_have_p;
    store(lm->id, lm->last_p_w);
  }
  for (const auto& kv : mapping_points_) {
    store(kv.first, kv.second.p_w, kv.second.depth);
  }
  // i28 诊断：当前池深度/观测分层（区分 searchDepth 远端解与 BA 漂移）。
  if (n_pool > 0) {
    int d_near = 0, d_far = 0, o1 = 0, o2 = 0, o3 = 0;
    double depth_sum = 0.0;
    int depth_n = 0;
    for (const auto& kv : estimator_->landmarks) {
      const LmPtr& lm = kv.second;
      if (!lm || lm->rho <= 1e-6) continue;
      const double d = Pinhole::cameraZFromRho(lm->bearing, lm->rho);
      if (!std::isfinite(d)) continue;
      ++depth_n;
      depth_sum += d;
      if (d < 15.0) ++d_near;
      if (d > 27.0) ++d_far;
      const int no = static_cast<int>(lm->obs.size());
      if (no <= 1) ++o1;
      else if (no == 2) ++o2;
      else ++o3;
    }
    logf(LogLevel::kInfo,
         "[pcd-depth] n=%d dmean=%.1f near<15=%d far>27=%d obs1=%d obs2=%d "
         "obs3+=%d",
         depth_n, depth_n ? depth_sum / depth_n : 0.0, d_near, d_far, o1, o2,
         o3);
  }
  logf(LogLevel::kInfo,
       "[pcd] 累积：池=%d 有世界点=%d 退役归档=%d 新增ID=%d 地标合计=%zu",
       n_pool, n_have_p, n_arch, added, pcd_by_lm_.size());
  return added;
}

int VisualCPipeline::writeLandmarksPcd(const std::string& path) const {
  std::ofstream ofs(path, std::ios::trunc);
  if (!ofs.is_open()) return -1;
  ofs << "# .PCD v0.7 - Point Cloud Data file format\n"
      << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
      << "WIDTH " << pcd_by_lm_.size()
      << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << pcd_by_lm_.size() << "\nDATA ascii\n";
  for (const auto& kv : pcd_by_lm_) {
    const Eigen::Vector3f& p = kv.second;
    ofs << p.x() << " " << p.y() << " " << p.z() << "\n";
  }
  return static_cast<int>(pcd_by_lm_.size());
}

void VisualCPipeline::handleVoVio(const PyramidPtr& pyr, double stamp) {
  if (!last_pose_valid_ || !latest_kf_) {
    return;
  }
  // ---- 收集跟踪点：最新 KF 内有观测的活跃地标 ----
  std::vector<DirectTracker::TrackPoint> points;
  std::vector<LmId> point_lms;
  const bool frame_trace = std::getenv("VC_C_FRAME_TRACE") != nullptr;
  int trace_total = 0, trace_obs = 0, trace_host = 0;
  int trace_near = 0, trace_far = 0, trace_rho_bad = 0;
  const Eigen::Isometry3d T_c_i = T_i_c_.inverse();
  for (const auto& kv : estimator_->landmarks) {
    if (frame_trace) ++trace_total;
    const LmPtr& lm = kv.second;
    if (!lm->in_backend) continue;
    // Iteration18 候选规则实验结论：放宽观测来源已否决。
    // i18v1（窗口内任意 KF）：40s 级陈旧观测混入 → behind=11302、flow 中位
    // 146px、ok 736→146、PCD 52→0；i18v2（年龄≤2 KF）：起步段 base≈0 退化
    // 几何下 stale 点把 GN 拉进 affine 饱和（kf11 a=0.300/b=80、flow=152），
    // 崩溃从 kf~40 提前到 kf~11、ok→86。latest_kf 新鲜观测是光度跟踪初值
    // 质量的核心，真正的点池崩溃杠杆在 reanchor 重建失败（见 F2）。
    const Landmark::Obs* obs_use = nullptr;
    for (const auto& o : lm->obs) {
      if (o.kf == latest_kf_->id) {
        obs_use = &o;
        break;
      }
    }
    if (!obs_use) continue;
    if (frame_trace) ++trace_obs;
    // host KF 当前位姿
    KfPtr host;
    for (const auto& kf : estimator_->window) {
      if (kf->id == lm->host) {
        host = kf;
        break;
      }
    }
    if (!host) continue;
    if (frame_trace) ++trace_host;
    // 深度未成熟（rho<=0 哨兵）或超界：无法光度 warp，参与跟踪必产生
    // projection 失败（实测 top20 失败地标全为 rho=-1，占失败 56%）。
    const double depth =
        lm->rho > 0.0 ? Pinhole::cameraZFromRho(lm->bearing, lm->rho) : 0.0;
    if (lm->rho <= 0.0 || !std::isfinite(depth)) {
      if (frame_trace) ++trace_rho_bad;
      continue;
    }
    if (depth < track_min_depth_) {
      if (frame_trace) ++trace_near;
      continue;
    }
    if (depth > track_max_depth_) {
      if (frame_trace) ++trace_far;
      continue;
    }
    DirectTracker::TrackPoint tp;
    tp.T_w_c = host->T_w_i * T_i_c_;
    tp.bearing = lm->bearing;
    tp.rho = lm->rho;
    tp.host_pyr = host->pyr.get();  // host 按层采样图案色
    for (int k = 0; k < kPatternSize; ++k) tp.color[k] = lm->host_color[k];
    tp.uv_ref = obs_use->uv;
    points.push_back(std::move(tp));
    point_lms.push_back(lm->id);
  }

  // ---- 跟踪（初值：IMU 陀螺传播 + 匀速外推；旋转带 IMU 先验）----
  Eigen::Isometry3d T_w_i_prop;
  Eigen::Matrix3d prop_dR_gyro;
  double prop_sigma_rot = -1.0;
  propagateTo(stamp, T_w_i_prop, &prop_dR_gyro, &prop_sigma_rot);
  const Eigen::Isometry3d T_w_c_init = T_w_i_prop * T_i_c_;
  // λ = w / σ_prior²，σ_prior = max(陀螺 1σ, 0.01rad)：间隔越长先验越弱；
  // IMU 覆盖不足（σ<0）或权重 0 时关闭（纯光度）。
  double lambda_rot = 0.0;
  if (imu_rot_weight_ > 0.0 && prop_sigma_rot >= 0.0) {
    const double sig = std::max(prop_sigma_rot, 0.01);
    lambda_rot = imu_rot_weight_ / (sig * sig);
  }
  TrackResult tr =
      tracker_->track(points, pyr, T_w_c_init, last_a_, last_b_, lambda_rot);
  if (frame_trace) {
    const Eigen::Vector3d p_vis = (tr.T_w_c * T_c_i).translation();
    const Eigen::Vector3d p_init = (T_w_c_init * T_c_i).translation();
    std::fprintf(stderr,
                 "[cft] t=%.17g stage=%d pool=%zu total=%d obs=%d host=%d "
                 "near=%d far=%d rho_bad=%d inl=%d ok=%d imudom=%d "
                 "reason=%d behind=%d oob=%d photo=%d used0=%d "
                 "p=(%.6f,%.6f,%.6f) init=(%.6f,%.6f,%.6f) a=%.3f b=%.2f\n",
                 stamp, static_cast<int>(stage_), points.size(), trace_total,
                 trace_obs, trace_host, trace_near, trace_far, trace_rho_bad,
                 tr.inliers, static_cast<int>(tr.ok),
                 static_cast<int>(tr.imu_dominant),
                 static_cast<int>(tr.frame_reason), tr.dbg_behind, tr.dbg_oob,
                 tr.dbg_photo, tr.dbg_used0, p_vis.x(), p_vis.y(), p_vis.z(),
                 p_init.x(), p_init.y(), p_init.z(), tr.a, tr.b);
  }
  // [fp] 确定性指纹（Iteration9）：%.15e 可见 1ulp 级差异。两次 run 逐行 diff
  // 首个不一致行即分歧帧：iR/ip=GN 初值位姿、rR/rp=参考 KF 位姿、in/ρ/hp=
  // 跟踪点集（uv/逆深度/host 位姿）、out=输出 uv、a/b/λ=仿射与旋转先验权重。
  // 全部一致而 R/p 不一致 → DirectTracker 内部非确定。
  {
    double fp_in = 0.0, fp_out = 0.0, fp_rho = 0.0, fp_hp = 0.0;
    for (const auto& tp : points) {
      fp_in += tp.uv_ref.x() + tp.uv_ref.y();
      fp_rho += tp.rho;
      const Eigen::Quaterniond hq(tp.T_w_c.linear());
      fp_hp += hq.w() + hq.x() + hq.y() + hq.z() + tp.T_w_c.translation().sum();
    }
    for (const auto& u : tr.uvs) fp_out += u.x() + u.y();
    const Eigen::Quaterniond fq(tr.T_w_c.linear());
    const Eigen::Quaterniond iq(T_w_c_init.linear());
    const Eigen::Quaterniond rq(latest_kf_->T_w_i.linear());
    if (std::getenv("VC_VERBOSE_FP") != nullptr) {
      logf(LogLevel::kInfo,
           "[fp] #%ld t=%.3f R=%.15e p=%.15e iR=%.15e ip=%.15e rR=%.15e rp=%.15e "
           "in=%.15e rho=%.15e hp=%.15e out=%.15e a=%.15e b=%.15e lam=%.15e",
           frame_count_, stamp, fq.w() + fq.x() + fq.y() + fq.z(),
           tr.T_w_c.translation().sum(), iq.w() + iq.x() + iq.y() + iq.z(),
           T_w_c_init.translation().sum(), rq.w() + rq.x() + rq.y() + rq.z(),
           latest_kf_->T_w_i.translation().sum(), fp_in, fp_rho, fp_hp, fp_out,
           last_a_, last_b_, lambda_rot);
    }
  }
  // ---- 失败分类统计 + 点池死点清理（Iteration8b）----
  // 连续 kPoolCleanConsecFail 帧跟踪失败的地标从池中退役。环境健康门：仅
  // inl>=30 的帧才累计连续失败计数——曝光跳变/大视角变化段所有点都会失败
  //（与点好坏无关），此时清理会把整个池误杀清空（8a 实测 retired=537 后
  // points=0 死局）；环境崩坏帧冻结计数，恢复后继续累计。kSkipped 是抽样
  // 截断（未被评估），不计数。
  const bool clean_env_ok = tr.ok && tr.inliers >= 30;
  for (size_t i = 0; i < tr.fail_reason.size() && i < points.size(); ++i) {
    const LmId id = point_lms[i];
    if (tr.inlier[i]) {
      lm_consec_fail_.erase(id);  // 跟踪成功：连续失败计数清零
      continue;
    }
    const std::uint8_t r = tr.fail_reason[i];
    if (r < static_cast<std::uint8_t>(TrackFailReason::kCount)) {
      ++stat_reason_point_[r];
    }
    ++lm_fail_count_[id];
    lm_fail_reason_[id] = r;
    if (clean_env_ok &&
        r != static_cast<std::uint8_t>(TrackFailReason::kSkipped)) {
      if (++lm_consec_fail_[id] >= kPoolCleanConsecFail) {
        if (estimator_->retireLandmark(id)) {
          ++stat_pool_retired_;
          ++stat_pool_clean_events_;
        }
        lm_consec_fail_.erase(id);
      }
    }
  }
  if (tr.ok) {
    ++stat_track_ok_;
  } else {
    int fr = static_cast<int>(tr.frame_reason);
    if (fr <= 0 || fr >= static_cast<int>(TrackFailReason::kCount)) {
      fr = static_cast<int>(TrackFailReason::kInsufficient);
    }
    ++stat_reason_frame_[fr];
  }
  // 对齐后逐帧诊断（Iteration4）：定位点池塌缩/速度污染
  if (stage_ == Stage::kVio && vio_dbg_frames_ < 600) {
    ++vio_dbg_frames_;
    logf(LogLevel::kInfo,
         "[vio] ok=%d pts=%zu inl=%d err=%.1f flow=%.1f |v|=%.2f "
         "v_kf=%.2f |bg|=%.4f prop_t=[%.2f,%.2f,%.2f]",
         tr.ok ? 1 : 0, points.size(), tr.inliers, tr.mean_err, tr.mean_flow,
         prop_ref_vel_w_.norm(),
         estimator_->window.empty()
             ? 0.0
             : Eigen::Map<const Eigen::Vector3d>(
                   estimator_->window.back()->v).norm(),
         estimator_->window.empty()
             ? 0.0
             : Eigen::Map<const Eigen::Vector3d>(
                   estimator_->window.back()->bg).norm(),
         prop_ref_T_w_i_.translation().x(),
         prop_ref_T_w_i_.translation().y(),
         prop_ref_T_w_i_.translation().z());
  }
  if (!tr.ok) {
    ++stat_track_fail_;
    ++consec_fail_;
    // 未对齐（VO）阶段：推倒重来（世界系重新定义，代价可接受）
    if (stage_ == Stage::kVo && consec_fail_ >= 20) {
      resetToBootstrap();
      return;
    }
    // kVio 阶段不能推倒重来（会撕裂已收敛的尺度/速度/bias），但也不能永远
    // 靠盲传播顶过：实测盲传播后地标全部落到相机后方、投影逐帧外扩，
    // 一旦失败就再无恢复。这里只重建视觉地图，运动状态原样保留。
    if (stage_ == Stage::kVio && consec_fail_ >= 10) {
      reanchorVisualMap(pyr, stamp, T_w_i_prop);
      return;
    }
    static int dbg_fail_cnt = 0;
    if (++dbg_fail_cnt <= 20 || dbg_fail_cnt % 50 == 0) {
      logf(LogLevel::kWarn,
           "[track] 失败 #%d：points=%zu behind=%d oob=%d photo=%d used0=%d "
           "uv_nan=%d uv_out=%d uv_x=[%.1f,%.1f] uv_y=[%.1f,%.1f] z=[%.2f,%.2f]",
           dbg_fail_cnt, points.size(), tr.dbg_behind, tr.dbg_oob, tr.dbg_photo,
           tr.dbg_used0, tr.dbg_uv_nan, tr.dbg_uv_out, tr.dbg_uv_x_min,
           tr.dbg_uv_x_max, tr.dbg_uv_y_min, tr.dbg_uv_y_max, tr.dbg_z_min,
           tr.dbg_z_max);
    }
    // 失败帧：旋转由陀螺预积分推进（DM-VIO：帧间旋转由 IMU 主导）。
    // Iteration11：pts=0 全灭段平移同样未观测，kImu 锚定速度（bg/ba 已有
    // 物理上界）沿传播位姿推进——与 imu_dominant 分支同构。原实现平移取
    // last_T_w_i_（冻结），每帧锚重置使死推位移逐帧归零（实测 [33,47) 与
    // [90,140) TUM 位移=0，path 丢 ~33m）。有候选但光度全灭（kDecay）时
    // 仍冻结平移：衰减是防发散保护，不叠加开环推进。
    Eigen::Isometry3d T_pub = last_T_w_i_;
    if (points.empty()) {
      T_pub = T_w_i_prop;
      last_T_w_i_ = T_pub;
      last_pose_stamp_ = stamp;
    } else {
      T_pub.linear() = T_w_i_prop.linear();
    }
    // 8c：空地图（0 候选点）的失败帧绝不衰减速度——没有视觉证据表明速度错。
    // Iteration11：kKeep 纯保持会把速度冻结在失真值（实测 pts=0 段 |v|=2.41
    // 保持 13.3s、|v|=0.43 保持 3.9s，均 vs ref ~1.1-1.2），改为锚定 IMU 预
    // 积分增量（kImu），步行加减速可跟随。有候选但光度全灭时才衰减（防匀速
    // 外推发散）。
    setPropRef(T_pub, stamp, points.empty() ? VelMode::kImu : VelMode::kDecay);
    publishPose(T_pub, stamp, false);
    // i28：失败帧仍可用传播位姿尝试建图；searchDepth 的光度/边界检验会
    // 滤掉大部分错误投影，产出的点只进独立地图。
    if (stage_ == Stage::kVio) {
      buildMappingPoints(pyr, T_pub * T_i_c_);
    }
    return;
  }
  last_a_ = tr.a;
  last_b_ = tr.b;
  if (tr.imu_dominant) {
    // 分级判定（Iteration 7）：光度差但 IMU 先验一致 → IMU 主导帧仍算 ok。
    // 位姿发布（旋转=陀螺先验主导），但绝不落 KF/不记观测：7b 实测 inl=2-8
    // 的帧建 KF 会产生 n_new=0 的空锚（id=38），候选点池瞬间归零后全程
    // points=0 死亡（fail 12%→93%）；平移按未观测处理（匀速外推 + 衰减）。
    ++stat_track_imu_dom_;
    ++consec_fail_;
    // 8f：imu_dominant 帧（光度内点<10）的平移几乎无约束，GN 可解出数米级
    // 逐帧跳变（8e 实测 3-6m/帧、47 帧成串 → path 195m vs ref 67m）。按本
    // 分支既有设计意图「平移按未观测处理（匀速外推）」，位姿整体取传播值：
    // 旋转本就是 IMU 先验主导，平移取匀速外推，两者同源不撕裂。
    const Eigen::Isometry3d T_w_i_cur = T_w_i_prop;
    if (stage_ == Stage::kVio && consec_fail_ >= 10) {
      reanchorVisualMap(pyr, stamp, T_w_i_cur);
      return;
    }
    // VO has not fixed a metric gauge yet. Persistent IMU-dominant frames are
    // reported as ok by the tracker, but this branch neither creates KFs nor
    // records observations. Without the same recovery used for !ok frames, a
    // bad bootstrap anchor can leave the window permanently below the align
    // size while consec_fail_ grows indefinitely. Re-bootstrap instead of
    // lowering the inlier gate or injecting inconsistent visual observations.
    if (stage_ == Stage::kVo && consec_fail_ >= 20 &&
        std::getenv("VC_DISABLE_VO_IMUDOM_RESET") == nullptr) {
      logf(LogLevel::kWarn,
           "[track] VO 连续 %d 帧 IMU 主导（inl=%d pts=%zu），重置失效锚并重做 "
           "bootstrap",
           consec_fail_, tr.inliers, points.size());
      resetToBootstrap();
      return;
    }
    publishPose(T_w_i_cur, stamp, true);
    last_T_w_i_ = T_w_i_cur;
    last_pose_stamp_ = stamp;
    // Iteration11：imu_dominant 帧平移同样未观测，速度锚定 IMU 预积分增量
    // （原 kKeep 实测把 0.25 m/s 冻结 57s → path 21.7 vs ref 67，scale 1.73）。
    // 8c 的顾虑只针对 kDecay；kImu 跟随加计加减速，且 bg 已受 vio.max_bg
    // box bounds 保护。VO 阶段用静止段重力先验激活（Iteration14）。
    setPropRef(T_w_i_cur, stamp, VelMode::kImu);
    // i28：imu_dominant 帧也尝试建图（传播位姿 + searchDepth 几何把关），
    // 独立点不影响 VIO。
    if (stage_ == Stage::kVio) {
      buildMappingPoints(pyr, T_w_i_cur * T_i_c_);
    }
    return;
  }
  consec_fail_ = 0;
  // ---- 旋转 IMU 一致性门（DM-VIO：帧间旋转由 IMU 主导）----
  // 视觉 GN 把旋转从 IMU 初值拉走超过 max(5σ_gyro, rot_gate_deg) 时，判定
  // 光度旋转不可信（远深度/少点/光照突变），旋转取 IMU 积分值、平移保留
  // 视觉解；该帧不落 KF 也不记录观测（uv 与替换后旋转不一致，会污染地图）。
  Eigen::Isometry3d T_w_i_cur = tr.T_w_c * T_c_i;
  // ---- 发布平移合理性门（8f）----
  bool translation_gated = false;
  // 退化段（曝光跳变 a=0.300 b=80.0、flow 400-470px）GN 平移几乎无约束，
  // 实测单帧跳 4-9m（8e/8h：47 帧 >1m，path 170-195m vs ref 67m）。以传播
  // 位姿为参照，单帧位移超过 2.5m/s·dt+0.15m 即判定 GN 平移不可信，取传播
  // 值；旋转保留视觉解（已由旋转门约束）。阈值对步行（<1.5m/s）足够宽松。
  {
    const double dt_pub = stamp - prop_ref_stamp_;
    if (dt_pub > 1e-3 && dt_pub <= 0.5) {
      const double max_step = 2.5 * dt_pub + 0.15;
      const double dp =
          (T_w_i_cur.translation() - T_w_i_prop.translation()).norm();
      if (dp > max_step) {
        static long gate_cnt = 0;
        if (++gate_cnt <= 10 || gate_cnt % 50 == 0) {
          logf(LogLevel::kWarn,
               "[pub-gate] #%ld t=%.3f 平移偏离传播 %.2fm > %.2fm（dt=%.2f），"
               "平移取传播值",
               gate_cnt, stamp, dp, max_step, dt_pub);
        }
        T_w_i_cur.translation() = T_w_i_prop.translation();
        translation_gated = true;
      }
    }
  }
  bool rot_gated = false;
  {
    const double sigma_rot = prop_sigma_rot;
    if (sigma_rot >= 0.0 && rot_gate_deg_ > 0.0) {
      const Eigen::Matrix3d dR_vis =
          T_w_i_prop.linear().transpose() * T_w_i_cur.linear();
      const double angle = logR(dR_vis).norm();
      const double gate =
          std::max(5.0 * sigma_rot, rot_gate_deg_ * M_PI / 180.0);
      if (angle > gate) {
        T_w_i_cur.linear() = T_w_i_prop.linear();
        tr.T_w_c.linear() = T_w_i_prop.linear() * T_i_c_.linear();
        ++stat_rot_gate_;
        rot_gated = true;
        static long gate_log_cnt = 0;
        if (++gate_log_cnt <= 10 || gate_log_cnt % 100 == 0) {
          logf(LogLevel::kWarn,
               "[rot-gate] #%ld 视觉旋转偏离陀螺 %.2f°（门限 %.2f°，σ=%.3f°），"
               "旋转取 IMU",
               gate_log_cnt, angle * 180.0 / M_PI, gate * 180.0 / M_PI,
               sigma_rot * 180.0 / M_PI);
        }
      }
    }
  }

  // Iteration28：每帧独立建图（mapping-only）。VIO 的 KF 稀疏（约 14 帧/KF），
  // 仅靠 KF 建点最多数千个。这里在每个健康跟踪帧重新选点，与最近 KF 做
  // searchDepth，成功点存入独立 mapping_points_，不进入 landmarks/BA/跟踪，
  // 因此不改变位姿；同一物理点在不同帧以新 ID 存入，导出前按体素合并。
  if (stage_ == Stage::kVio && !rot_gated) {
    buildMappingPoints(pyr, tr.T_w_c);
  }

  // ---- KF 判定 ----
  double rot_deg = 0.0;
  if (latest_kf_) {
    const Eigen::Matrix3d dR =
        latest_kf_->T_w_i.linear().transpose() * T_w_i_cur.linear();
    rot_deg = logR(dR).norm() * 180.0 / M_PI;
  }
  // 可见性骤降强制落锚的参考点数必须用"本帧从 latest KF 取到的候选数"，
  // 不能用 latest_kf_->hosted.size()：hosted 是"该 KF 创建过/换锚接手过"的
  // 生命周期计数（含已退役、已丢失的点，换锚还会持续往最新 KF 累加），
  // 永远远大于当前可见数 → 对齐后每帧都判"可见性骤降"→ 每帧建 KF →
  // 相邻 KF 基线退化到 0.06m → 深度搜索不可观测（err min 30.9）→ 无新地标
  // → 点池归零永久跟踪失败（Iteration4 ab5 实测）。
  bool make_kf = kf_selector_->shouldCreateKeyframe(
      tr, rot_deg, static_cast<int>(points.size()),
      static_cast<int>(points.size()));
  if (rot_gated) {
    // 旋转已替换为 IMU 值，tr.uvs 与新旋转不一致，落 KF/记观测会污染地图。
    make_kf = false;
  }
  publishPose(T_w_i_cur, stamp, true);
  // Export only observations consistent with tr.uvs. Rotation/translation
  // publish gates replace the pose AFTER tracking without recomputing pixels;
  // imu_dominant frames likewise have no trustworthy visual translation.
  // These frames are already excluded from KF observation recording.
  const bool factor_pose_consistent =
      tr.ok && !rot_gated && !translation_gated && !tr.imu_dominant;
  publishFactorSnapshot(stamp, point_lms, tr.uvs, tr.inlier,
                         factor_pose_consistent);
  last_T_w_i_ = T_w_i_cur;
  last_pose_stamp_ = stamp;
  // imu_dominant 平移不可信 → 不参与速度差分也不衰减（8c，kKeep 保持 BA 速度）
  setPropRef(T_w_i_cur, stamp,
             tr.imu_dominant ? VelMode::kKeep : VelMode::kDiff, tr.inliers);

  if (!make_kf) {
    return;
  }

  // ---- 建新 KF：先收集后提交（Iteration8 空锚门槛，仅 VIO 期）----
  // 7b1 教训 + 基线日志实锤：VIO 期 n_new 过少的锚是点池崩塌起点——KF34
  // （flow=238、曝光跳变 a=0.47）n_new=1，池 943→53 后全程只出不进；7b1 中
  // imu_dominant 帧建 KF 产生 n_new=0 空锚（id=38）后候选池归零全灭。
  // n_new 不足 → 放弃建 KF、保持旧锚旧池（死点已由点池清理保持健康）。
  // VO 期例外：bootstrap 锚曝光失配（b≈46）→ searchDepth 前几帧全灭，VO 期
  // 本来就是"小锚起步、换参考帧后阶梯恢复"（基线 run KF2 n_new=2 → KF4 20
  // → KF5 243）；VO 期设门槛会锁死对齐前唯一的锚交换路径（本次实测锁死后
  // 连续 reset 循环 7 次、永不 tryAlign）。门槛=15 只在 VIO 期生效。
  const int kMinNewPerKf = (stage_ == Stage::kVio) ? 15 : 0;
  {
    const Eigen::Isometry3d T_w_c_ref = latest_kf_->T_w_i * T_i_c_;
    // Iteration28：多参考深度初始化。多数 KF 与 latest_kf 基线只有 0.08-0.35m，
    // 对 10m 外点视差不足，searchDepth 成功率长期只有 10-14%（健康段亦然）。
    // 增加窗口内与当前帧基线最大的 KF 作为第二参考：同一深度假设在两个参考
    // 上分别做光度评分，取成功且误差更小者。不放宽 accept_err，也不改变
    // 新点的 host（仍是当前待建 KF），仅提高深度可观测性。
    struct DepthRef {
      KfPtr kf;
      Eigen::Isometry3d T_w_c;
    };
    std::vector<DepthRef> refs;
    refs.push_back({latest_kf_, T_w_c_ref});
    KfPtr far_ref;
    double far_base = 0.0;
    const Eigen::Vector3d t_new = tr.T_w_c.translation();
    for (const auto& kf : estimator_->window) {
      if (!kf || !kf->pyr || kf->id == latest_kf_->id) continue;
      const double b =
          ((kf->T_w_i * T_i_c_).translation() - t_new).norm();
      if (b > far_base) {
        far_base = b;
        far_ref = kf;
      }
    }
    if (far_ref) {
      refs.push_back({far_ref, far_ref->T_w_i * T_i_c_});
    }
    auto selected = selector_->select(pyr);
    struct AcceptedPoint {
      SelectedPoint sp;
      double rho;
      int ref;
    };
    std::vector<AcceptedPoint> accepted;
    accepted.reserve(selected.size());
    double q_sum = 0.0;
    int ref_win[4] = {0, 0, 0, 0};
    const ExternalDepthStats ext_before = ext_depth_stats_;
    if (stage_ == Stage::kVio) ext_depth_stats_.selected +=
        static_cast<long>(selected.size());
    for (const auto& sp : selected) {
      // ref0 only: query current-KF pixel metric z and validate it with the
      // same projection/patch/exposure/accept_err as searchDepth. Any miss,
      // invalid z or photo rejection falls through to the original search.
      double rho = 0.0, quality = 0.0, err = 1e18;
      int chosen = -1;
      if (!refs.empty()) {
        const Ref0DepthResult dr = initializeRef0Depth(
            cam_, refs[0].kf->pyr, refs[0].T_w_c, tr.T_w_c, stereo_opt_, sp,
            stamp, stage_ == Stage::kVio, use_external_metric_depth_,
            external_depth_cb_, rho, quality, err);
        ext_depth_stats_.query += dr.query_called ? 1 : 0;
        ext_depth_stats_.external_valid += dr.external_valid ? 1 : 0;
        ext_depth_stats_.external_used += dr.external_used ? 1 : 0;
        ext_depth_stats_.external_rejected_photo += dr.photo_rejected ? 1 : 0;
        ext_depth_stats_.metric_rejected += dr.metric_rejected ? 1 : 0;
        ext_depth_stats_.callback_miss += dr.callback_miss ? 1 : 0;
        ext_depth_stats_.fallback_photo_success += dr.fallback_success ? 1 : 0;
        if (dr.initialized) chosen = 0;
      }
      // A successful external hypothesis terminates here. Otherwise ref0's
      // legacy search has already run exactly once (including default mode);
      // only its failure continues to the pre-existing far-reference path.
      for (size_t ri = (chosen == 0 ? refs.size() : 1); ri < refs.size(); ++ri) {
        if (searchDepth(cam_, refs[ri].kf->pyr, refs[ri].T_w_c, tr.T_w_c,
                        stereo_opt_, sp, rho, quality, &err)) {
          chosen = static_cast<int>(ri);
          break;
        }
      }
      if (chosen < 0) continue;
      ++ref_win[chosen];
      accepted.push_back({sp, rho, chosen});
      q_sum += quality;
    }
    const int n_new = static_cast<int>(accepted.size());
    int n_new_vio = 0;
    for (const auto& pr : accepted) {
      if (pr.ref == 0) ++n_new_vio;
    }
    // [fp-kf] KF 级指纹：sel/col=选点输出（uv+颜色校验和），rho=深度初始化
    // 输出，ref=参考 KF 位姿。若 sel/col/ref 一致而 rho 不一致 → searchDepth
    // 内部或其输入（金字塔）有未捕获的非确定性。
    double fp_sel = 0.0, fp_col = 0.0, fp_rho = 0.0, fp_ref = 0.0;
    for (const auto& sp : selected) {
      fp_sel += sp.uv.x() + sp.uv.y();
      for (int j = 0; j < kPatternSize; ++j) fp_col += sp.color[j];
    }
    for (const auto& pr : accepted) fp_rho += pr.rho;
    {
      const Eigen::Quaterniond fq(latest_kf_->T_w_i.linear());
      fp_ref = fq.w() + fq.x() + fq.y() + fq.z() +
               latest_kf_->T_w_i.translation().sum();
    }
    const double base = (tr.T_w_c.translation() - T_w_c_ref.translation()).norm();
    if (n_new_vio < kMinNewPerKf) {
      static long kf_gate_cnt = 0;
      if (++kf_gate_cnt <= 10 || kf_gate_cnt % 100 == 0) {
        logf(LogLevel::kWarn,
             "[kf-gate] #%ld 放弃建 KF：n_new=%d/%zu<%d（基线 %.3fm）inl=%d "
             "pts=%zu flow=%.1f a=%.3f b=%.1f；保持旧锚",
             kf_gate_cnt, n_new, selected.size(), kMinNewPerKf, base, tr.inliers,
             points.size(), tr.mean_flow, tr.a, tr.b);
      }
      writeDepthKfCsv(stamp, -1, static_cast<int>(selected.size()), ext_before,
                      ext_depth_stats_, 0, ref_win[1], n_new, n_new_vio, false,
                      base, n_new > 0 ? q_sum / n_new : 0.0);
      return;
    }

    // 提交：建 KF + 记录观测 + 新地标入图
    KfPtr kf = std::make_shared<KfState>();
    kf->id = next_kf_id_++;
    kf->stamp = stamp;
    kf->pyr = pyr;
    kf->T_w_i = T_w_i_cur;
    kf->affine_a = tr.a;
    kf->affine_b = tr.b;
    kf->last_track_flow = tr.mean_flow;
    kf->last_track_inliers = tr.inliers;
    estimator_->addKeyframe(kf);
    if (std::getenv("VC_ALIGN_TRACE") != nullptr) {
      const Eigen::Vector3d p = kf->T_w_i.translation();
      std::fprintf(stderr,
                   "[align-fp3] kf-before-ba id=%d stamp=%.17g "
                   "p=(%.17g,%.17g,%.17g) inl=%d pts=%zu imu_dom=%d\n",
                   kf->id, kf->stamp, p.x(), p.y(), p.z(), tr.inliers,
                   points.size(), static_cast<int>(tr.imu_dominant));
    }

    // 观测记录（跟踪到的地标在本帧的 uv）
    for (size_t i = 0; i < points.size(); ++i) {
      if (i >= tr.uvs.size() || !tr.inlier[i]) continue;
      const LmPtr lm = estimator_->findLandmark(point_lms[i]);
      if (!lm) continue;
      estimator_->addObservation(lm, kf, tr.uvs[i], 1.0);
    }
    int ref0_created = 0;
    for (const auto& pr : accepted) {
      if (pr.ref == 0) {
        estimator_->addLandmarkFromPoint(kf, pr.sp, pr.rho,
                                         stereo_opt_.min_depth,
                                         stereo_opt_.max_depth);
        ++ref0_created;
      } else {
        // 远参考补充点独立归档：以当前待建 KF 的位姿为 host 计算世界点，
        // 不进入后端 landmarks，因此对 BA/跟踪/边缘化零影响。
        const Eigen::Vector3d p_h =
            cam_.unprojectNormalized(pr.sp.uv.x(), pr.sp.uv.y()) / pr.rho;
        MappingPoint mp;
        mp.p_w = tr.T_w_c * p_h;
        mp.depth = p_h.z();
        if (mp.p_w.allFinite() &&
            mapping_voxels_.insert(mappingVoxelKey(mp.p_w)).second) {
          mapping_points_[next_mapping_id_++] = mp;
        }
      }
    }
    {
      // 诊断：建 KF 时的立体基线与新点初始化成功率（不改变行为）
      logf(LogLevel::kInfo,
           "[kf] id=%d n_sel=%zu n_new=%d base=%.3f qmean=%.2f inl=%d pts=%zu "
           "flow=%.1f a=%.3f b=%.1f ref0=%d ref1=%d",
           kf->id, selected.size(), n_new, base,
           n_new > 0 ? q_sum / n_new : 0.0, tr.inliers, points.size(),
           tr.mean_flow, tr.a, tr.b, ref_win[0], ref_win[1]);
      const Eigen::Quaterniond fq(kf->T_w_i.linear());
      logf(LogLevel::kInfo,
           "[fp-kf] id=%d pose=%.15e ref=%.15e sel=%.15e col=%.15e rho=%.15e",
           kf->id, fq.w() + fq.x() + fq.y() + fq.z() +
                       kf->T_w_i.translation().sum(),
           fp_ref, fp_sel, fp_col, fp_rho);
    }
    ext_depth_stats_.ref0_created += ref0_created;
    writeDepthKfCsv(stamp, kf->id, static_cast<int>(selected.size()), ext_before,
                    ext_depth_stats_, ref0_created, ref_win[1], n_new,
                    n_new_vio, true, base,
                    n_new > 0 ? q_sum / n_new : 0.0);
    latest_kf_ = kf;
    ++kf_count_total_;
  }  // 空锚门槛作用域结束

  // ---- 优化 ----
  estimator_->optimize();
  if (std::getenv("VC_ALIGN_TRACE") != nullptr && !estimator_->window.empty()) {
    const KfPtr& kf = estimator_->window.back();
    const Eigen::Vector3d p = kf->T_w_i.translation();
    std::fprintf(stderr,
                 "[align-fp3] kf-after-ba id=%d stamp=%.17g "
                 "p=(%.17g,%.17g,%.17g) v=(%.17g,%.17g,%.17g)\n",
                 kf->id, kf->stamp, p.x(), p.y(), p.z(),
                 kf->v[0], kf->v[1], kf->v[2]);
  }
  // BA 速度同步到死推（8b）：曝光跳变帧的视觉差分速度方向不可信，沿错误
  // 方向积分会让后续重建 searchDepth 结构性全灭（err=1e18 → 永久推迟）。
  syncPropVelFromBA();

  // ---- 边缘化（delayed：仅对齐成功后开启）----
  // VO 阶段窗口小、几何未收敛，此时消元产生的退化先验既撕裂尺度又踩
  // 残差块一致性（曾致堆损坏）；对齐前窗口自然增长（每窗 ≤ 数十 KF，
  // 光度 BA 规模可承受）。
  const bool marg_enabled = (stage_ == Stage::kVio) && (std::getenv("VC_NO_MARG") == nullptr);
  if (marg_enabled) {
    int guard = 0;
    std::string why;
    while (static_cast<int>(estimator_->window.size()) > est_opt_.window_size &&
           guard++ < 4) {
      if (!estimator_->marginalizeOne(&why)) {
        break;
      }
    }
  }

  // Iteration28：每次 KF/BA 后把退役队列与当前有效点归档，避免只在清池
  // 时快照导致大量中间点遗漏。体素去重保证重复调用成本与点数可控。
  // 对齐前的点仍处 VO 任意尺度/朝向，统一在对齐重基准后再归档，避免
  // pcd_by_lm_/队列的缩放时序依赖。
  if (stage_ == Stage::kVio) accumulateLandmarksToDump();

  // ---- VIO 对齐尝试 ----
  if (stage_ == Stage::kVo && kf_count_total_ >= delay_marg_kfs_ + 1) {
    tryAlign();
  }
}

bool VisualCPipeline::stillGravityRef(Eigen::Vector3d& g_vo_ref) const {
  if (!acc_init_valid_ || !bg_init_valid_ || acc_init_stamp_ <= 0.0 ||
      estimator_->window.empty()) {
    return false;
  }
  std::vector<ImuSample> seg;
  const double tf = estimator_->window.front()->stamp;
  if (!imu_buf_.range(acc_init_stamp_, tf, seg) || seg.size() < 3) {
    return false;
  }
  Preintegration pre(est_opt_.imu, bg_init_, Eigen::Vector3d::Zero());
  pre.integrate(seg);
  // 世界系重力恒定 + R_j = R_i·dR ⇒ g_B(front) = dRᵀ·g_B(still)
  const Eigen::Vector3d g_body_f =
      pre.dR.transpose() * (-acc_init_.normalized());
  g_vo_ref = estimator_->window.front()->T_w_i.linear() * g_body_f;
  return true;
}

void VisualCPipeline::tryAlign() {
  ++align_attempts_;
  AlignOptions ao;
  ao.imu = est_opt_.imu;
  ao.gravity_norm = est_opt_.gravity_norm;
  ao.min_pairs = 3;
  ao.max_gravity_err = 0.05;
  if (bg_init_valid_) {
    ao.bg_prior = bg_init_;
    ao.has_bg_prior = true;
  }
  // Iteration15：起步行走的重力-加速度简并使自由闭式解方向偏离陀螺传播参照
  // 8.78°（i15v8 实测 δ(free,ref)=8.78°）。曾按参照钉死方向只解幅值/速度，
  // 但 i15v8 证明参照本身偏离真实重力 ~8.78°：约束解 pair1/2 IMU 残差
  // |rv|=0.111/0.106 是自由解（0.042/0.046）的 2.5 倍，且速度分布
  // [1.32→0.35] 物理荒谬（起步减速），自由解 [~1.28 匀速] 合理；track_ok
  // 142 vs 无约束 636/646。参照误差来源待查（嫌疑：dR 积分段含拿起快旋转 /
  // 窗口首 KF 姿态误差），精度未验证前不启用方向约束——只保留参照计算与
  // [align-ref] δ 诊断日志。
  Eigen::Vector3d g_ref;
  if (stillGravityRef(g_ref)) {
    (void)g_ref;  // 默认仅诊断：applyAlignment 内独立重算参照并打印 δ
    // Iteration24 实验开关 VC_GREF：在 i19/i20 修复 bg/ba 污染后重测重力
    // 方向约束（i15 曾因参照误差 + 后端污染否决）。
    if (std::getenv("VC_GREF") != nullptr) {
      ao.g_dir_ref = g_ref;
      ao.has_g_dir_ref = true;
    }
  }
  VioAligner aligner(ao, imu_buf_);
  AlignResult r = aligner.align(estimator_->window);
  if (std::getenv("VC_ALIGN_TRACE") != nullptr) {
    std::fprintf(stderr,
                 "[align-fp3] attempt=%ld ok=%d reason=%s s=%.17g "
                 "|g|=%.17g cond=%.17g win=%zu\n",
                 align_attempts_, static_cast<int>(r.ok),
                 r.fail_reason.c_str(), r.s, r.g_vo.norm(), r.cond,
                 estimator_->window.size());
  }
  if (!r.ok) {
    if (align_attempts_ % 10 == 1) {
      logf(LogLevel::kWarn, "[align] 第 %ld 次尝试失败：%s", align_attempts_,
           r.fail_reason.c_str());
    }
    return;
  }
  applyAlignment(r);
}

void VisualCPipeline::applyAlignment(const AlignResult& r) {
  const double s = r.s;
  // Iteration15：i15v3 的 Rg 修正已回退——δ=171° 证明闭式解 g_vo 本身反向
  // （朝上），用 acc 参照做最小旋转修正只会把 Rg 转向另一个错误方向（i15v3
  // 实测 kf 447→47、track_fail 50→1040）。真正根因待查（方程病态 vs 符号
  // 约定），先保留诊断：g_vo 原始值 + 条件数 + acc 参照对比，不修改 Rg。
  Eigen::Matrix3d Rg = r.R_g;
  Eigen::Vector3d g_vo_ref = Eigen::Vector3d::Zero();
  bool g_vo_ref_ok = false;
  if (acc_init_valid_ && !estimator_->window.empty()) {
    const Eigen::Vector3d g_body = -acc_init_.normalized();
    const Eigen::Matrix3d R_vo_b0 = estimator_->window.front()->T_w_i.linear();
    const Eigen::Vector3d g_vo_meas = R_vo_b0 * g_body;
    const Eigen::Vector3d z = Rg * g_vo_meas;
    const double delta_deg =
        std::acos(std::clamp(z.normalized().z(), -1.0, 1.0)) * 180.0 / M_PI;
    const double delta_sol =
        std::acos(std::clamp((Rg * r.g_vo).normalized().z(), -1.0, 1.0)) *
        180.0 / M_PI;
    // Iteration15 决定性诊断：静止段重力方向经陀螺积分传播到窗口首 KF
    // （g_body_f = dRᵀ·g_body，世界系重力恒定、R_j=R_i·dR），与闭式解
    // g_vo 直接对比——分解 8.8° 倾斜来源（闭式方向误差 vs acc 参照过时）。
    // 陀螺积分只含旋转且 bg 已知（静止段 0.003），对重力-加速度简并免疫；
    // 区间多含静止样本无贡献（gyro−bg≈0）。
    double rot_deg = 0.0;
    double delta_ref = -1.0;
    if (bg_init_valid_ && acc_init_stamp_ > 0.0) {
      std::vector<ImuSample> seg;
      if (imu_buf_.range(acc_init_stamp_, estimator_->window.front()->stamp,
                         seg) &&
          seg.size() >= 3) {
        Preintegration pre(est_opt_.imu, bg_init_, Eigen::Vector3d::Zero());
        pre.integrate(seg);
        const Eigen::Vector3d g_body_f = pre.dR.transpose() * g_body;
        g_vo_ref = R_vo_b0 * g_body_f;
        g_vo_ref_ok = g_vo_ref.norm() > 0.0;
        rot_deg = logR(pre.dR).norm() * 180.0 / M_PI;
        const double c = std::clamp(
            g_vo_ref.dot(r.g_vo) / (g_vo_ref.norm() * r.g_vo.norm()), -1.0, 1.0);
        delta_ref = std::acos(c) * 180.0 / M_PI;
      }
    }
    const double delta_meas = std::acos(std::clamp(
        g_vo_meas.dot(r.g_vo) / (g_vo_meas.norm() * r.g_vo.norm()), -1.0,
        1.0)) * 180.0 / M_PI;
    // 方向约束生效时 r.g_vo≈参照（自检 δ≈0），倾斜证据改用自由解 g_vo_free
    const Eigen::Vector3d& g_free =
        r.g_vo_free.norm() > 0.0 ? r.g_vo_free : r.g_vo;
    double delta_free_ref = -1.0;
    double delta_free_meas = -1.0;
    if (g_vo_ref.norm() > 0.0) {
      const double c1 = std::clamp(
          g_vo_ref.dot(g_free) / (g_vo_ref.norm() * g_free.norm()), -1.0, 1.0);
      delta_free_ref = std::acos(c1) * 180.0 / M_PI;
    }
    {
      const double c2 = std::clamp(
          g_vo_meas.dot(g_free) / (g_vo_meas.norm() * g_free.norm()), -1.0, 1.0);
      delta_free_meas = std::acos(c2) * 180.0 / M_PI;
    }
    logf(LogLevel::kInfo,
         "[align] g_vo=(%.4f,%.4f,%.4f) |g_vo|=%.4f cond=%.3g "
         "δ(acc)=%.2f° δ(sol)=%.2f°",
         r.g_vo.x(), r.g_vo.y(), r.g_vo.z(), r.g_vo.norm(), r.cond, delta_deg,
         delta_sol);
    logf(LogLevel::kInfo,
         "[align-ref] acc_init=(%.4f,%.4f,%.4f) rot=%.2f° g_vo_ref=(%.4f,%.4f,"
         "%.4f) |g_free|=%.4f δ(free,ref)=%.2f° δ(free,meas)=%.2f° δ(ref,sol)="
         "%.2f°",
         acc_init_.x(), acc_init_.y(), acc_init_.z(), rot_deg, g_vo_ref.x(),
         g_vo_ref.y(), g_vo_ref.z(), g_free.norm(), delta_free_ref,
         delta_free_meas, delta_ref);
  }
  // Iteration24 实验（VC_GFIX）：有界重力方向精修。i20v1 轨迹 z 漂移 +10m
  // ≈水平行程×sin(8.78°)，而 [align-ref] 显示闭式重力与陀螺传播参照差
  // 8.78°。只叠加最小旋转把参照重力方向转到世界 -z，不改尺度/速度闭式解；
  // 偏差 >20° 拒绝（防止 i15v3 的 171° 反向修正重演）。
  if (g_vo_ref_ok && std::getenv("VC_GFIX") != nullptr) {
    const Eigen::Vector3d g_new = Rg * g_vo_ref.normalized();
    const double err_deg =
        std::acos(std::clamp(-g_new.z(), -1.0, 1.0)) * 180.0 / M_PI;
    if (err_deg <= 20.0 && err_deg > 0.05) {
      const Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(
          g_new, Eigen::Vector3d(0.0, 0.0, -1.0));
      Rg = q.toRotationMatrix() * Rg;
      logf(LogLevel::kWarn,
           "[align] VC_GFIX 重力精修 %.2f°（<=20° 接受）", err_deg);
    } else {
      logf(LogLevel::kWarn,
           "[align] VC_GFIX 拒绝：重力偏差 %.2f°（>20° 或过小）", err_deg);
    }
  }
  if (std::getenv("VC_FP") != nullptr) {
    // 确定性取证：对齐入口处的 KF 状态指纹（VO 阶段解是否已跨 run 分叉）。
    for (size_t i = 0; i < estimator_->window.size(); ++i) {
      const auto& kf = estimator_->window[i];
      logf(LogLevel::kInfo, "[pre-align] k=%zu stamp=%.17g", i, kf->stamp);
      logf(LogLevel::kInfo,
           "[pre-align] k=%zu pp=(%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g)",
           i, kf->pose_param[0], kf->pose_param[1], kf->pose_param[2],
           kf->pose_param[3], kf->pose_param[4], kf->pose_param[5],
           kf->pose_param[6]);
    }
    for (size_t k = 0; k + 1 < estimator_->window.size(); ++k) {
      std::vector<ImuSample> seg;
      const bool ok = imu_buf_.range(estimator_->window[k]->stamp,
                                     estimator_->window[k + 1]->stamp, seg);
      // 段内原始 IMU 数据指纹：Σgyro/Σacc 全精度。若跨 run 不同 => 馈入数据
      // 不同；若相同则预积分差异来自代码路径（缓存/偏置更新）。
      Eigen::Vector3d sg = Eigen::Vector3d::Zero();
      Eigen::Vector3d sa = Eigen::Vector3d::Zero();
      for (const auto& s : seg) {
        sg += s.gyro;
        sa += s.acc;
      }
      (void)sa;
      logf(LogLevel::kInfo,
           "[seg-fp] k=%zu n=%zu t0=%.17g t1=%.17g sf=%.17g sl=%.17g "
           "gy=(%.17g,%.17g,%.17g)",
           k, ok ? seg.size() : static_cast<size_t>(0),
           estimator_->window[k]->stamp, estimator_->window[k + 1]->stamp,
           ok && !seg.empty() ? seg.front().stamp : 0.0,
           ok && !seg.empty() ? seg.back().stamp : 0.0, sg.x(), sg.y(), sg.z());
      // 直接用对齐后的 bg 积分该段，打印预积分 dv/dp —— 验证同输入是否同输出。
      if (ok && seg.size() >= 3) {
        Preintegration pre(est_opt_.imu, Eigen::Vector3d(r.bg),
                           Eigen::Vector3d::Zero());
        pre.integrate(seg);
        logf(LogLevel::kInfo,
             "[preint-fp] k=%zu dv=(%.17g,%.17g,%.17g) dp=(%.17g,%.17g,%.17g)",
             k, pre.dv.x(), pre.dv.y(), pre.dv.z(), pre.dp.x(), pre.dp.y(),
             pre.dp.z());
      }
    }
    // 对齐输出全精度指纹。
    logf(LogLevel::kInfo,
         "[align-fp] s=%.17g bg=(%.17g,%.17g,%.17g) win=%zu",
         r.s, r.bg.x(), r.bg.y(), r.bg.z(), estimator_->window.size());
    const Eigen::Quaterniond q(Rg);
    std::string vs;
    for (size_t i = 0; i < r.v.size(); ++i) {
      char b[96];
      std::snprintf(b, sizeof(b), "%s%.17g,%.17g,%.17g",
                    i ? "|" : "", r.v[i].x(), r.v[i].y(), r.v[i].z());
      vs += b;
    }
    logf(LogLevel::kInfo,
         "[align-fp2] qw=%.17g qx=%.17g qy=%.17g qz=%.17g v=%s",
         q.w(), q.x(), q.y(), q.z(), vs.c_str());
  }
  // ---- 门控（根因修复）：VO 窗口相对旋转 vs 陀螺预积分一致性 ----
  // rR = log(ΔR_imu^T · R_i^T·R_j) 与 Rg/尺度无关，可在位姿变换前计算。
  // 实测 healthy 窗口 mean|rR|≈0.012rad；崩坏窗口 0.045~0.070rad，此时闭式解
  // 出的速度/尺度不可信（|v| 冲到 1.7~3.0 m/s），直接应用会立刻发散并永久
  // 崩坏。此处拒绝该次对齐、保持 VO 继续积累窗口，下个 KF 再试——只收紧
  // 验收、不放宽任何阈值，符合 Iteration4 约束。
  {
    const double kMaxRotResid = 0.035;  // rad
    double sr = 0.0;
    int n = 0;
    const auto& win = estimator_->window;
    for (size_t k = 0; k + 1 < win.size(); ++k) {
      std::vector<ImuSample> seg;
      if (!imu_buf_.range(win[k]->stamp, win[k + 1]->stamp, seg) || seg.size() < 3)
        continue;
      Preintegration pre(est_opt_.imu, Eigen::Vector3d(win[k]->bg),
                         Eigen::Vector3d(win[k]->ba));
      pre.integrate(seg);
      const Eigen::Vector3d rR = logR(pre.dR.transpose() *
                                      win[k]->T_w_i.linear().transpose() *
                                      win[k + 1]->T_w_i.linear());
      sr += rR.norm();
      ++n;
    }
    if (n > 0 && std::getenv("VC_ALIGN_TRACE") != nullptr) {
      std::fprintf(stderr,
                   "[align-fp3] rot-gate n=%d mean_rR=%.17g limit=%.17g "
                   "reject=%d\n",
                   n, sr / n, kMaxRotResid,
                   static_cast<int>(sr / n > kMaxRotResid));
    }
    if (n > 0 && sr / n > kMaxRotResid) {
      logf(LogLevel::kWarn,
           "[align] 拒绝对齐：VO 窗口旋转与 IMU 不一致 mean|rR|=%.4f>%.3f rad"
           "（窗口 %zu KF），继续积累后重试",
           sr / n, kMaxRotResid, estimator_->window.size());
      return;
    }
  }
  // 陀螺 bias：静止段估计优先于对齐闭式解。闭式解在 0.8s KF 窗口内 bias 项
  // 与视觉旋转误差同量级（Retail 实测被污染到 0.056 rad/s，静止段真实 0.003），
  // 用错 bg 会让 IMU 因子与帧间传播系统性旋转偏差 → 旋转 HF 主因。
  Eigen::Vector3d bg_apply = r.bg;
  if (bg_init_valid_ && (r.bg - bg_init_).norm() > 0.02) {
    logf(LogLevel::kWarn,
         "[align] 闭式解 bg=[%.4f,%.4f,%.4f] 与静止段估计 [%.4f,%.4f,%.4f] 差 %.4f "
         "rad/s，采用静止段估计",
         r.bg.x(), r.bg.y(), r.bg.z(), bg_init_.x(), bg_init_.y(), bg_init_.z(),
         (r.bg - bg_init_).norm());
    bg_apply = bg_init_;
  }
  // 位姿/速度重定向与缩放
  // 速度优先用对齐闭式解 v_k（VO 世界系）→ s·Rg·v_k 转米制；回退时才用旧值。
  // 旧实现直接 s·Rg·kf->v，而 kf->v 在 VO 阶段始终是继承来的 0，导致进入 kVio
  // 的首批 IMU 因子残差骤增（Iteration4 实测 cost 立刻 ×12），BA 拖坏位姿。
  const bool align_trace = std::getenv("VC_ALIGN_TRACE") != nullptr;
  for (size_t i = 0; i < estimator_->window.size(); ++i) {
    const auto& kf = estimator_->window[i];
    const double vn_before = Eigen::Map<const Eigen::Vector3d>(kf->v).norm();
    Eigen::Isometry3d T = kf->T_w_i;
    T.linear() = Rg * T.linear();
    T.translation() = s * (Rg * T.translation());
    kf->T_w_i = T;
    isoToParam(T, kf->pose_param);
    Eigen::Vector3d v;
    double vn_closed = -1.0;
    bool velocity_fallback = false;
    if (i < r.v.size()) {
      // 对齐闭式解里位置项带 s、速度项不带：v 已是米制速度，只做世界系旋转
      v = Rg * r.v[i];
      vn_closed = v.norm();
      // Iteration11：逐 KF 闭式速度在边缘化先验下首尾 KF 病态（实测注入窗口
      // |v|∈[0.03,2.07] m/s，窗口中部 ~1.2 合理），首批 IMU 因子残差骤增、
      // 死推速度被污染。超出步行合理区间 [0.2,1.5] m/s 回退旧速度 s·Rg·kf->v。
      if (!std::isfinite(vn_closed) || vn_closed < 0.2 || vn_closed > 1.5) {
        v = s * (Rg * Eigen::Map<const Eigen::Vector3d>(kf->v));
        velocity_fallback = true;
      }
    } else {
      v = s * (Rg * Eigen::Map<const Eigen::Vector3d>(kf->v));
      velocity_fallback = true;
    }
    if (align_trace) {
      std::fprintf(stderr,
                   "[align-fp3] apply-kf=%zu stamp=%.17g vn_closed=%.17g "
                   "vn_old=%.17g fallback=%d v=(%.17g,%.17g,%.17g)\n",
                   i, kf->stamp, vn_closed, vn_before,
                   static_cast<int>(velocity_fallback), v.x(), v.y(), v.z());
    }
    Eigen::Map<Eigen::Vector3d>(kf->v) = v;
    Eigen::Map<Eigen::Vector3d>(kf->bg) = bg_apply;
    Eigen::Map<Eigen::Vector3d>(kf->ba) = Eigen::Vector3d::Zero();
    kf->has_velocity = true;
  }
  // 最近位姿同样按 s、Rg 变换（旧写法 s*Rg*Isometry 会把旋转部分也乘 s）
  {
    Eigen::Isometry3d T = last_T_w_i_;
    T.linear() = Rg * T.linear();
    T.translation() = s * (Rg * T.translation());
    last_T_w_i_ = T;
  }
  // 已落盘的历史轨迹同步重基准（与窗口 KF 同一变换），消除对齐处轨迹撕裂
  tum_.rewriteTransform(Rg, s);
  // 帧间传播基准必须与窗口位姿同处新坐标系，否则对齐后首帧初值仍在旧 VO 系，
  // 全部地标会落到相机后方（z<0.05），且 kVio 不重置 → 永久发散。
  prop_ref_T_w_i_.linear() = Rg * prop_ref_T_w_i_.linear();
  prop_ref_T_w_i_.translation() = s * (Rg * prop_ref_T_w_i_.translation());
  prop_ref_vel_w_ = s * (Rg * prop_ref_vel_w_);
  if (align_trace) {
    std::fprintf(stderr,
                 "[align-fp3] apply-prop t=%.17g v=(%.17g,%.17g,%.17g) "
                 "|v|=%.17g p=(%.17g,%.17g,%.17g)\n",
                 prop_ref_stamp_, prop_ref_vel_w_.x(), prop_ref_vel_w_.y(),
                 prop_ref_vel_w_.z(), prop_ref_vel_w_.norm(),
                 prop_ref_T_w_i_.translation().x(),
                 prop_ref_T_w_i_.translation().y(),
                 prop_ref_T_w_i_.translation().z());
  }
  // 死推世界系残差偏置随对齐系同步变换（与速度同口径：×s·Rg）。
  anchor_ba_w_ = s * (Rg * anchor_ba_w_);
  // 地标逆深度必须与位姿同尺度：世界尺度 ×s ⇒ 深度 ×s ⇒ 逆深度 ÷s。
  // 否则 p_w = T_w_c(host)·(bearing/rho) 的相机-地标相对项仍为旧尺度，
  // 对齐后每帧投影系统性越界（Iteration4 失败分类显示 projection 占 76%）。
  std::vector<double> aligned_depths;
  aligned_depths.reserve(estimator_->landmarks.size());
  for (auto& kv : estimator_->landmarks) {
    if (!kv.second) continue;
    kv.second->rho /= s;
    if (kv.second->rho > 0.0 && std::isfinite(kv.second->rho)) {
      aligned_depths.push_back(
          Pinhole::cameraZFromRho(kv.second->bearing, kv.second->rho));
    }
    // Iteration28：缓存的世界点与 KF/TUM 同口径重基准，否则对齐前的旧坐标
    // （VO 任意尺度/朝向）会在 host 出窗后永久留在 PCD 中，形成远距飞点。
    if (kv.second->has_last_p_w) {
      kv.second->last_p_w = s * (Rg * kv.second->last_p_w);
    }
  }
  estimator_->transformArchivedWorldPoints(Rg, s);
  if (std::getenv("VC_SCALED_DEPTH_GATE") != nullptr) {
    track_min_depth_ = stereo_opt_.min_depth * s;
    track_max_depth_ = stereo_opt_.max_depth * s;
    if (align_trace) {
      std::fprintf(stderr,
                   "[align-fp3] scaled-track-gate min=%.17g max=%.17g s=%.17g\n",
                   track_min_depth_, track_max_depth_, s);
    }
  }
  if (align_trace && !aligned_depths.empty()) {
    std::sort(aligned_depths.begin(), aligned_depths.end());
    auto qdepth = [&](double q) {
      return aligned_depths[static_cast<size_t>(
          q * static_cast<double>(aligned_depths.size() - 1))];
    };
    std::fprintf(stderr,
                 "[align-fp3] aligned-depth n=%zu p10=%.17g p50=%.17g "
                 "p90=%.17g max=%.17g filter=(%.3f,%.3f) beyond_max=%zu\n",
                 aligned_depths.size(), qdepth(0.1), qdepth(0.5), qdepth(0.9),
                 aligned_depths.back(), stereo_opt_.min_depth,
                 stereo_opt_.max_depth,
                 static_cast<size_t>(std::count_if(
                     aligned_depths.begin(), aligned_depths.end(),
                     [&](double d) { return d > stereo_opt_.max_depth; })));
  }
  // 已写入导出表的历史点同样处于旧 VO 世界系，必须一起重基准；否则首次
  // 累积（可能在对齐后首次 BA，但缓存的是对齐前坐标）会留下整片错位点云。
  for (auto& kvp : pcd_by_lm_) {
    kvp.second = (s * (Rg * kvp.second.cast<double>())).cast<float>();
  }
  for (auto& kvp : mapping_points_) {
    kvp.second.p_w = s * (Rg * kvp.second.p_w);
    kvp.second.depth *= s;
  }
  // 体素键随世界系变换失效：按新坐标重建去重集合。
  mapping_voxels_.clear();
  for (const auto& kvp : mapping_points_) {
    mapping_voxels_.insert(mappingVoxelKey(kvp.second.p_w));
  }
  // ---- Iteration4 诊断：对齐后米制深度分布与窗口 KF 间距 ----
  // 用于判定"对齐后 points 减半/深度 5~15cm"是否因 s 取值失真（s 随 VO 窗口
  // 尺度漂移，历史实测 0.034~0.183，差 5 倍）。
  {
    std::vector<double> depths;
    depths.reserve(estimator_->landmarks.size());
    for (const auto& kv : estimator_->landmarks) {
      if (!kv.second) continue;
      const double d = 1.0 / kv.second->rho;
      if (std::isfinite(d)) depths.push_back(d);
    }
    std::sort(depths.begin(), depths.end());
    auto pct = [&](double p) {
      if (depths.empty()) return 0.0;
      return depths[static_cast<size_t>(p * (depths.size() - 1))];
    };
    double span = 0.0;
    std::vector<double> steps;
    for (size_t i = 0; i < estimator_->window.size(); ++i) {
      for (size_t j = i + 1; j < estimator_->window.size(); ++j) {
        span = std::max(span, (estimator_->window[i]->T_w_i.translation() -
                               estimator_->window[j]->T_w_i.translation())
                                  .norm());
      }
      if (i + 1 < estimator_->window.size()) {
        steps.push_back((estimator_->window[i + 1]->T_w_i.translation() -
                         estimator_->window[i]->T_w_i.translation())
                            .norm());
      }
    }
    std::sort(steps.begin(), steps.end());
    logf(LogLevel::kInfo,
         "[align-dbg] 深度 min/p10/p50/p90/max=%.3f/%.3f/%.3f/%.3f/%.3f m "
         "n=%zu | 窗口 KF 间距 p10/p50/max=%.3f/%.3f/%.3f m 跨度=%.2f m "
         "|v|=%.3f m/s",
         pct(0.0), pct(0.10), pct(0.50), pct(0.90), pct(1.0), depths.size(),
         steps.empty() ? 0.0 : steps[steps.size() / 10],
         steps.empty() ? 0.0 : steps[steps.size() / 2],
         steps.empty() ? 0.0 : steps.back(), span,
         estimator_->window.empty()
             ? 0.0
             : Eigen::Map<const Eigen::Vector3d>(
                   estimator_->window.back()->v)
                   .norm());
  }
  // ---- Iteration4 诊断：对齐后逐对 IMU 残差（物理量，未白化）----
  // 用于判定 kVio 首帧 ICost 爆炸来自旋转/速度/位置哪一项，以及是否随窗口
  // 长度累积（单目尺度漂移）还是常值偏置（对齐/重力口径错误）。
  {
    const Eigen::Vector3d g_new(0.0, 0.0, -est_opt_.gravity_norm);
    double sr = 0.0, sv = 0.0, sp = 0.0;
    double vmin = 1e9, vmax = -1e9;
    int n = 0;
    const auto& win = estimator_->window;
    for (size_t k = 0; k + 1 < win.size(); ++k) {
      const auto& ki = win[k];
      const auto& kj = win[k + 1];
      std::vector<ImuSample> seg;
      if (!imu_buf_.range(ki->stamp, kj->stamp, seg) || seg.size() < 3) continue;
      Preintegration pre(est_opt_.imu, Eigen::Vector3d(ki->bg),
                         Eigen::Vector3d(ki->ba));
      pre.integrate(seg);
      const double dt = pre.duration();
      const Eigen::Matrix3d Ri = ki->T_w_i.linear();
      const Eigen::Vector3d vi(ki->v), vj(kj->v);
      const Eigen::Vector3d rR =
          logR(pre.dR.transpose() * ki->T_w_i.linear().transpose() * kj->T_w_i.linear());
      const Eigen::Vector3d rv =
          Ri.transpose() * (vj - vi - g_new * dt) - pre.dv;
      const Eigen::Vector3d rp =
          Ri.transpose() *
              (kj->T_w_i.translation() - ki->T_w_i.translation() - vi * dt -
               0.5 * g_new * dt * dt) -
          pre.dp;
      sr += rR.norm();
      sv += rv.norm();
      sp += rp.norm();
      vmin = std::min(vmin, vi.norm());
      vmax = std::max(vmax, vi.norm());
      ++n;
      const bool edge = (k < 3 || k + 2 == win.size());
      if (edge) {
        logf(LogLevel::kInfo,
             "[align-dbg] pair=%zu dt=%.3f |rR|=%.4f |rv|=%.3f |rp|=%.3f "
             "|dv_pre|=%.3f |dp_pre|=%.3f |vi|=%.3f",
             k, dt, rR.norm(), rv.norm(), rp.norm(), pre.dv.norm(),
             pre.dp.norm(), vi.norm());
      }
    }
    if (n > 0) {
      logf(LogLevel::kInfo,
           "[align-dbg] n=%d mean |rR|=%.4f |rv|=%.3f |rp|=%.3f |v|=[%.2f,%.2f] "
           "s=%.3f |bg|=%.4f",
           n, sr / n, sv / n, sp / n, vmin, vmax, s, r.bg.norm());
    }
  }
  estimator_->gravity_w = Eigen::Vector3d(0.0, 0.0, -est_opt_.gravity_norm);
  estimator_->setVioMode(estimator_->gravity_w);
  estimator_->dropPrior();
  // P2 恢复路径：VO 期窗口可涨到 30+ KF，若不折叠，进入 kVio 后每帧要连续
  // 边缘化数十次（实测每次 ~2s），直接卡死处理线程并丢帧。折叠只丢历史
  // 视觉关联，位姿/速度/Bias/尺度已在上方转换为米制并保留。
  estimator_->trimWindowForVio(est_opt_.window_size);
  stage_ = Stage::kVio;
  logf(LogLevel::kInfo,
       "[align] 对齐成功：scale=%.3f |bg_apply|=%.4f（闭式 |bg|=%.4f） |g|=%.3f"
       "（进入全状态 VIO）", s, bg_apply.norm(), r.bg.norm(),
       est_opt_.gravity_norm);
}

void VisualCPipeline::publishPose(const Eigen::Isometry3d& T_w_i, double stamp,
                                  bool initialized) {
  // 8f 诊断：发布位姿逐帧跳变检测（定位 path 过冲来源；仅日志，不改行为）。
  if (last_pose_valid_) {
    const double d =
        (T_w_i.translation() - last_pub_T_w_i_.translation()).norm();
    if (d > 0.5) {
      static long jump_cnt = 0;
      if (++jump_cnt <= 40 || jump_cnt % 20 == 0) {
        logf(LogLevel::kWarn,
             "[pub-jump] #%ld t=%.3f d=%.2fm dt=%.3f 位姿从(%.1f,%.1f,%.1f)到"
             "(%.1f,%.1f,%.1f)",
             jump_cnt, stamp, d, stamp - last_pub_stamp_,
             last_pub_T_w_i_.translation().x(), last_pub_T_w_i_.translation().y(),
             last_pub_T_w_i_.translation().z(), T_w_i.translation().x(),
             T_w_i.translation().y(), T_w_i.translation().z());
      }
    }
  }
  last_pub_T_w_i_ = T_w_i;
  last_pub_stamp_ = stamp;
  PoseSample s;
  s.stamp = stamp;
  s.T_w_i = T_w_i;
  s.initialized = initialized;
  if (tum_active_) tum_.add(stamp, T_w_i);
  ++stat_frames_published_;
  if (odom_cb_) odom_cb_(s);
  // 周期性落盘（防 SIGINT 失效/强杀丢轨迹；shutdownAndSave 仍做最终写）
  if (stat_frames_published_ % 200 == 0) {
    mkdir(tum_save_dir_.c_str(), 0755);
    tum_.save(tum_save_dir_ + "/odom.tum");
    dumpTrackDiagnostics();  // 强杀也能拿到阶段性分类统计
  }
}

void VisualCPipeline::publishFactorSnapshot(
    double stamp, const std::vector<LmId>& point_lms,
    const std::vector<Eigen::Vector2d>& uvs,
    const std::vector<bool>& inliers, bool tracking_valid) {
  if (!factor_cb_) return;
  // The bridge keeps 30s of LIO poses; older hosts can no longer be
  // interpolated. Bound this cache on long-running datasets.
  for (auto it = factor_host_stamps_.begin(); it != factor_host_stamps_.end();) {
    if (it->second + 30.0 < stamp) {
      it = factor_host_stamps_.erase(it);
    } else {
      ++it;
    }
  }
  FactorSnapshot snapshot;
  snapshot.stamp = stamp;
  snapshot.tracking_valid = tracking_valid;
  // VO/monocular scale is not metric. Only aligned VIO landmarks may supply
  // depth for a metric LIO update; the bridge applies a second freshness gate.
  snapshot.scale_valid = stage_ == Stage::kVio;
  snapshot.sequence = ++factor_sequence_;
  if (tracking_valid && estimator_) {
    snapshot.observations.reserve(std::min(factor_max_observations_,
                                           static_cast<int>(point_lms.size())));
    for (size_t i = 0; i < point_lms.size() && i < uvs.size() && i < inliers.size(); ++i) {
      if (!inliers[i]) continue;
      const LmPtr lm = estimator_->findLandmark(point_lms[i]);
      if (!lm || !lm->in_backend || !(lm->rho > 1e-9) ||
          !lm->bearing.allFinite() || !uvs[i].allFinite()) {
        continue;
      }
      // Host pose is queried by the bridge from its own LIO history. Keep a
      // compact host-id -> timestamp cache so marginalized KFs remain usable
      // without dereferencing their destroyed visual state.
      auto host_it = factor_host_stamps_.find(lm->host);
      double host_stamp = host_it == factor_host_stamps_.end() ? 0.0 : host_it->second;
      if (!(host_stamp > 0.0)) {
        for (const auto& kf : estimator_->window) {
          if (kf && kf->id == lm->host) {
            host_stamp = kf->stamp;
            factor_host_stamps_[lm->host] = host_stamp;
            break;
          }
        }
      }
      if (!(host_stamp > 0.0)) continue;
      ReprojectionObservation out;
      out.stamp = stamp;
      out.host_stamp = host_stamp;
      out.uv = uvs[i];
      out.bearing = lm->bearing;
      out.rho = lm->rho;
      // Per-point photometric quality is not retained by TrackResult yet.
      // -1 means unavailable; do not fabricate a passing quality score.
      out.quality = -1.0;
      out.scale_valid = snapshot.scale_valid;
      out.landmark_id = lm->id;
      snapshot.observations.push_back(out);
      if (static_cast<int>(snapshot.observations.size()) >= factor_max_observations_) {
        break;
      }
    }
  }
  factor_cb_(snapshot);
}

namespace {
const char* trackReasonName(int r) {
  static const char* kNames[] = {"none",       "no_candidate", "skipped",
                                 "behind",     "projection",   "host_patch",
                                 "photometric", "forward_backward", "geometric",
                                 "depth",      "parallax",     "backend",
                                 "insufficient"};
  const int n = static_cast<int>(sizeof(kNames) / sizeof(kNames[0]));
  if (r < 0 || r >= n) return "unknown";
  return kNames[r];
}
}  // namespace

void VisualCPipeline::dumpTrackDiagnostics() {
  if (tum_save_dir_.empty()) return;
  mkdir(tum_save_dir_.c_str(), 0755);
  const std::string path = tum_save_dir_ + "/track_fail_stats.csv";
  std::ofstream f(path);
  if (!f) {
    logf(LogLevel::kError, "[diag] 跟踪诊断写入失败：%s", path.c_str());
    return;
  }
  const int kCount = static_cast<int>(TrackFailReason::kCount);

  // 汇总
  long total_point_fail = 0;
  long total_frame_fail = 0;
  for (int r = 1; r < kCount; ++r) {
    if (r == static_cast<int>(TrackFailReason::kInsufficient)) continue;
    total_point_fail += stat_reason_point_[r];
  }
  for (int r = 0; r < kCount; ++r) total_frame_fail += stat_reason_frame_[r];

  f << "# summary\n";
  f << "metric,value\n";
  f << "track_ok_frames," << stat_track_ok_ << "\n";
  f << "track_imu_dominant_frames," << stat_track_imu_dom_ << "\n";
  f << "track_fail_frames," << stat_track_fail_ << "\n";
  f << "frames_counted," << (stat_track_ok_ + total_frame_fail) << "\n";
  f << "total_point_failures," << total_point_fail << "\n";
  f << "kf_total," << kf_count_total_ << "\n";
  f << "pool_retired_landmarks," << stat_pool_retired_ << "\n";
  f << "pool_clean_events," << stat_pool_clean_events_ << "\n\n";

  // 逐原因：点计数 + 帧计数
  f << "# reason_histogram\n";
  f << "reason,point_count,frame_count\n";
  for (int r = 0; r < kCount; ++r) {
    f << trackReasonName(r) << "," << stat_reason_point_[r] << ","
      << stat_reason_frame_[r] << "\n";
  }
  f << "\n";

  // 地标级失败集中度
  std::vector<std::pair<LmId, long>> offenders(lm_fail_count_.begin(),
                                               lm_fail_count_.end());
  std::sort(offenders.begin(), offenders.end(),
            [](const std::pair<LmId, long>& a, const std::pair<LmId, long>& b) {
              return a.second > b.second;
            });
  long top10 = 0;
  const size_t ntop = std::min<size_t>(10, offenders.size());
  for (size_t i = 0; i < ntop; ++i) top10 += offenders[i].second;
  const double share =
      total_point_fail > 0 ? static_cast<double>(top10) / total_point_fail : 0.0;

  f << "# concentration\n";
  f << "metric,value\n";
  f << "distinct_failing_landmarks," << offenders.size() << "\n";
  f << "top10_fail_points," << top10 << "\n";
  f << "top10_share_of_all_failures," << share << "\n\n";

  f << "# landmark_offenders_top20\n";
  f << "lm_id,fail_count,last_reason,rho\n";
  const size_t nout = std::min<size_t>(20, offenders.size());
  for (size_t i = 0; i < nout; ++i) {
    const LmId id = offenders[i].first;
    double rho = -1.0;
    if (estimator_) {
      LmPtr lm = estimator_->findLandmark(id);
      if (lm) rho = lm->rho;
    }
    const int lr = static_cast<int>(lm_fail_reason_[id]);
    f << id << "," << offenders[i].second << "," << trackReasonName(lr) << ","
      << rho << "\n";
  }
  f.close();
  logf(LogLevel::kInfo,
       "[diag] 跟踪失败分类已写入 %s（ok=%ld fail=%ld 点失败=%ld top10占比=%.2f）",
       path.c_str(), stat_track_ok_, stat_track_fail_, total_point_fail, share);
  logf(LogLevel::kInfo, "[diag] rot-gate 触发帧数=%ld（旋转取 IMU）",
       stat_rot_gate_);
  logf(LogLevel::kInfo, "[diag] IMU 主导 ok 帧数=%ld（光度内点<10 分级判定）",
       stat_track_imu_dom_);
  logf(LogLevel::kInfo,
       "[diag] propagateTo 无IMU=%ld 间隔异常=%ld（旋转不推进来源）",
       stat_prop_no_imu_, stat_prop_bad_dt_);
}

void VisualCPipeline::shutdownAndSave() {
  std::call_once(save_once_, [this]() {
    mkdir(tum_save_dir_.c_str(), 0755);
    const std::string path = tum_save_dir_ + "/odom.tum";
    if (tum_.save(path)) {
      logf(LogLevel::kInfo, "[out] TUM 轨迹已写入 %s（%zu 帧）", path.c_str(),
           tum_.size());
    } else {
      logf(LogLevel::kError, "[out] TUM 写入失败：%s", path.c_str());
    }
    dumpTrackDiagnostics();
    if (estimator_) {
      // 8f：历史累积 + 现池（现池也走累积去重，避免重建后短期存活点遗漏）
      accumulateLandmarksToDump();
      const std::string pcd_path = tum_save_dir_ + "/landmarks.pcd";
      const int n = writeLandmarksPcd(pcd_path);
      if (n >= 0) {
        logf(LogLevel::kInfo, "[out] 地标点云已写入 %s（%d 点，含历史累积）",
             pcd_path.c_str(), n);
      } else {
        logf(LogLevel::kError, "[out] 点云写入失败：%s", pcd_path.c_str());
      }
    }
  });
}

std::string VisualCPipeline::statsString() const {
  char buf[256];
  snprintf(buf, sizeof(buf), "frames=%ld kf=%ld track_fail=%ld marg=%s",
           frame_count_, kf_count_total_, stat_track_fail_,
           estimator_ ? estimator_->statsString().c_str() : "-");
  return std::string(buf);
}

}  // namespace superlivo_c
