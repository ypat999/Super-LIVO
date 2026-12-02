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
  // 杠杆①（诊断）：放宽 IMU 缓冲裁剪，使对齐窗口各段样本集合与"当前帧时刻/
  // 5s 边界"解耦，验证段样本数抖动（43/44）是否为 s/Rg 分支根因。
  if (std::getenv("VC_LEVER_IMU") != nullptr) {
    imu_buf_.setKeepSec(1e9);
  }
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
void VisualCPipeline::setLogCallback(LogCallback cb) { log_cb_ = std::move(cb); }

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
  stereo_opt_.accept_err = p.getDouble("stereo.accept_err", 14.0);

  bootstrap_opt_.max_features = p.getInt("init.max_features", 400);
  bootstrap_opt_.min_flow_px = p.getDouble("kf.min_flow_px", 25.0);
  bootstrap_opt_.min_inliers = p.getInt("init.bootstrap_min_kfs", 30);
  bootstrap_opt_.still_gyro_thresh = p.getDouble("init.still_gyro_thresh", 0.05);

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
  est_opt_.min_obs_mature = p.getInt("backend.min_obs_per_landmark", 3);
  delay_marg_kfs_ = p.getInt("init.delay_marg_kfs", 8);
  still_gyro_thresh_ = p.getDouble("init.still_gyro_thresh", 0.05);
  rot_gate_deg_ = p.getDouble("vio.rot_gate_deg", 1.0);
  imu_rot_weight_ = p.getDouble("vio.imu_rot_weight", 100.0);

  // ---- 输出 ----
  enable_tf_ = p.getBool("odom.enable_tf", false);
  tum_save_dir_ = p.getString("odom.tum_save_dir", "/home/ywj/slam_data/output/visual_c");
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
      // 丢最旧的图像帧（保留 IMU 顺序）：跟踪帧可丢，KF 不能丢——
      // 但队列级只做简单丢弃，KF 决策在工作线程内。
      queue_.pop_front();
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
  handleVoVio(pyr, stamp);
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
    }
  }

  // ---- 成功：创建锚定 KF（id 0，位姿单位阵）与当前帧 KF ----
  const Eigen::Isometry3d T_c_i = T_i_c_.inverse();

  KfPtr kf0 = std::make_shared<KfState>();
  kf0->id = next_kf_id_++;
  kf0->stamp = res.stamp0;
  // kf0 是 anchor 帧：金字塔必须用 anchor 帧图像（uv0/host_color 与之对应），
  // 不能用当前帧图像，否则光度预测整体错位
  const auto pyr0 = Pyramid::build(res.gray0, pyr_levels_);
  kf0->pyr = pyr0;
  kf0->T_w_i = T_c_i;
  if (bg_init_valid_) {
    Eigen::Map<Eigen::Vector3d>(kf0->bg) = bg_init_;
  }
  estimator_->addKeyframe(kf0);

  // 当前帧作为第二个 KF
  KfPtr kf1 = std::make_shared<KfState>();
  kf1->id = next_kf_id_++;
  kf1->stamp = stamp;
  kf1->pyr = Pyramid::build(gray8, pyr_levels_);
  kf1->T_w_i = res.T_w_c1 * T_c_i;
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
  setPropRef(kf1->T_w_i, stamp, false);  // bootstrap 后速度未知，零速起步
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

  // ---- 参考 KF：基线最大者（够大才可观测深度）----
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
    if (baseline < 0.06 || baseline > 3.0) continue;
    if (baseline > ref_baseline) {
      ref = cand;
      ref_baseline = baseline;
    }
  }
  if (!ref) {
    logf(LogLevel::kWarn,
         "[track] 视觉地图重建推迟：无可用参考 KF（window=%zu 基线=[%.3f,"
         "%.3f]m，阈值=[0.06,3.0]）；保留旧地图",
         estimator_->window.size(), n_blk ? blk_min : 0.0,
         n_blk ? blk_max : 0.0);
    return;
  }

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
  if (n_new < 30) {
    logf(LogLevel::kWarn,
         "[track] 视觉地图重建推迟：新地标仅 %d/%d（参考 KF %ld 基线 %.2fm）；"
         "err min/mean/max=%.1f/%.1f/%.1f err≤阈 %d；保留旧地图",
         n_new, n_cand, static_cast<long>(ref->id), ref_baseline, err_min,
         err_mean, err_max, n_err_ok);
    return;
  }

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
  setPropRef(host->T_w_i, stamp, false);
  logf(LogLevel::kWarn,
       "[track] kVio 视觉地图重建成功：旧地标 %zu → 新地标 %d/%d（host KF "
       "%ld 当前帧, 参考 KF %ld, 基线 %.2fm）；err min/mean/max=%.1f/%.1f/%.1f",
       n_old_lm, n_new, n_cand, static_cast<long>(host->id),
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
                                 bool observed) {
  const double dt = stamp - prop_ref_stamp_;
  if (observed && prop_ref_stamp_ > 0.0 && dt > 1e-3) {
    // 真实跟踪帧：用位姿差分更新速度
    prop_ref_vel_w_ = (T_w_i.translation() - prop_ref_T_w_i_.translation()) / dt;
  } else if (!observed) {
    // 传播帧：速度缓慢衰减，防止持续失败时匀速外推发散
    prop_ref_vel_w_ *= 0.85;
  }
  prop_ref_T_w_i_ = T_w_i;
  prop_ref_stamp_ = stamp;
}

void VisualCPipeline::handleVoVio(const PyramidPtr& pyr, double stamp) {
  if (!last_pose_valid_ || !latest_kf_) {
    return;
  }
  // ---- 收集跟踪点：最新 KF 内有观测的活跃地标 ----
  std::vector<DirectTracker::TrackPoint> points;
  std::vector<LmId> point_lms;
  const Eigen::Isometry3d T_c_i = T_i_c_.inverse();
  for (const auto& kv : estimator_->landmarks) {
    const LmPtr& lm = kv.second;
    if (!lm->in_backend) continue;
    for (const auto& o : lm->obs) {
      if (o.kf != latest_kf_->id) continue;
      // host KF 当前位姿
      KfPtr host;
      for (const auto& kf : estimator_->window) {
        if (kf->id == lm->host) {
          host = kf;
          break;
        }
      }
      if (!host) continue;
      // 深度未成熟（rho<=0 哨兵）或超界：无法光度 warp，参与跟踪必产生
      // projection 失败（实测 top20 失败地标全为 rho=-1，占失败 56%）。
      const double depth = lm->rho > 0.0 ? 1.0 / lm->rho : 0.0;
      if (depth < stereo_opt_.min_depth || depth > stereo_opt_.max_depth) {
        continue;
      }
      DirectTracker::TrackPoint tp;
      tp.T_w_c = host->T_w_i * T_i_c_;
      tp.bearing = lm->bearing;
      tp.rho = lm->rho;
      tp.host_pyr = host->pyr.get();  // host 按层采样图案色
      for (int k = 0; k < kPatternSize; ++k) tp.color[k] = lm->host_color[k];
      tp.uv_ref = o.uv;
      points.push_back(std::move(tp));
      point_lms.push_back(lm->id);
      break;
    }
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
  // ---- 失败分类统计（每次跟踪都记录；不改任何跟踪逻辑）----
  for (size_t i = 0; i < tr.fail_reason.size() && i < points.size(); ++i) {
    if (tr.inlier[i]) continue;
    const std::uint8_t r = tr.fail_reason[i];
    if (r < static_cast<std::uint8_t>(TrackFailReason::kCount)) {
      ++stat_reason_point_[r];
    }
    ++lm_fail_count_[point_lms[i]];
    lm_fail_reason_[point_lms[i]] = r;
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
    // 失败帧：平移不可信（实测盲传播偏差 18–23 m）→ 保持最后可信平移；
    // 旋转由陀螺预积分推进（DM-VIO：帧间旋转由 IMU 主导）。若旋转也冻结，
    // track_fail 段的 1s 旋转误差会完全失控（旋转 HF 5.95° 的主因）。
    // 基准旋转随之推进，下一帧陀螺增量从新旋转继续积分。
    Eigen::Isometry3d T_pub = last_T_w_i_;
    T_pub.linear() = T_w_i_prop.linear();
    setPropRef(T_pub, stamp, false);
    publishPose(T_pub, stamp, false);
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
    if (stage_ == Stage::kVio && consec_fail_ >= 10) {
      reanchorVisualMap(pyr, stamp, tr.T_w_c * T_c_i);
      return;
    }
    const Eigen::Isometry3d T_w_i_cur = tr.T_w_c * T_c_i;
    publishPose(T_w_i_cur, stamp, true);
    last_T_w_i_ = T_w_i_cur;
    last_pose_stamp_ = stamp;
    setPropRef(T_w_i_cur, stamp, false);
    return;
  }
  consec_fail_ = 0;
  // ---- 旋转 IMU 一致性门（DM-VIO：帧间旋转由 IMU 主导）----
  // 视觉 GN 把旋转从 IMU 初值拉走超过 max(5σ_gyro, rot_gate_deg) 时，判定
  // 光度旋转不可信（远深度/少点/光照突变），旋转取 IMU 积分值、平移保留
  // 视觉解；该帧不落 KF 也不记录观测（uv 与替换后旋转不一致，会污染地图）。
  Eigen::Isometry3d T_w_i_cur = tr.T_w_c * T_c_i;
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
  last_T_w_i_ = T_w_i_cur;
  last_pose_stamp_ = stamp;
  // imu_dominant 平移不可信 → 不参与速度差分，仅衰减（防匀速外推发散）
  setPropRef(T_w_i_cur, stamp, !tr.imu_dominant);

  if (!make_kf) {
    return;
  }

  // ---- 建新 KF ----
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

  // 观测记录（跟踪到的地标在本帧的 uv）
  for (size_t i = 0; i < points.size(); ++i) {
    if (i >= tr.uvs.size() || !tr.inlier[i]) continue;
    const LmPtr lm = estimator_->findLandmark(point_lms[i]);
    if (!lm) continue;
    estimator_->addObservation(lm, kf, tr.uvs[i], 1.0);
  }

  // ---- 新点选点 + 深度初始化（相对上一 KF 立体）----
  auto selected = selector_->select(pyr);
  int n_new = 0;
  double q_sum = 0.0;
  for (const auto& sp : selected) {
    double rho, quality;
    const Eigen::Isometry3d T_w_c_ref = latest_kf_->T_w_i * T_i_c_;
    if (!searchDepth(cam_, latest_kf_->pyr, T_w_c_ref, tr.T_w_c, stereo_opt_, sp,
                     rho, quality)) {
      continue;
    }
    estimator_->addLandmarkFromPoint(kf, sp, rho, stereo_opt_.min_depth,
                                     stereo_opt_.max_depth);
    ++n_new;
    q_sum += quality;
  }
  {
    // 诊断：建 KF 时的立体基线与新点初始化成功率（不改变行为）
    const double base =
        (tr.T_w_c.translation() - (latest_kf_->T_w_i * T_i_c_).translation()).norm();
    logf(LogLevel::kInfo,
         "[kf] id=%d n_sel=%zu n_new=%d base=%.3f qmean=%.2f inl=%d pts=%zu "
         "flow=%.1f a=%.3f b=%.1f",
         kf->id, selected.size(), n_new, base, n_new > 0 ? q_sum / n_new : 0.0,
         tr.inliers, points.size(), tr.mean_flow, tr.a, tr.b);
  }
  latest_kf_ = kf;
  ++kf_count_total_;

  // ---- 优化 ----
  estimator_->optimize();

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

  // ---- VIO 对齐尝试 ----
  if (stage_ == Stage::kVo && kf_count_total_ >= delay_marg_kfs_ + 1) {
    tryAlign();
  }
}

void VisualCPipeline::tryAlign() {
  ++align_attempts_;
  AlignOptions ao;
  ao.imu = est_opt_.imu;
  ao.gravity_norm = est_opt_.gravity_norm;
  ao.min_pairs = 3;
  ao.max_gravity_err = 0.05;
  VioAligner aligner(ao, imu_buf_);
  AlignResult r = aligner.align(estimator_->window);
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
  const Eigen::Matrix3d& Rg = r.R_g;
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
  for (size_t i = 0; i < estimator_->window.size(); ++i) {
    const auto& kf = estimator_->window[i];
    Eigen::Isometry3d T = kf->T_w_i;
    T.linear() = Rg * T.linear();
    T.translation() = s * (Rg * T.translation());
    kf->T_w_i = T;
    isoToParam(T, kf->pose_param);
    Eigen::Vector3d v;
    if (i < r.v.size()) {
      // 对齐闭式解里位置项带 s、速度项不带：v 已是米制速度，只做世界系旋转
      v = Rg * r.v[i];
    } else {
      v = s * (Rg * Eigen::Map<const Eigen::Vector3d>(kf->v));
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
  // 地标逆深度必须与位姿同尺度：世界尺度 ×s ⇒ 深度 ×s ⇒ 逆深度 ÷s。
  // 否则 p_w = T_w_c(host)·(bearing/rho) 的相机-地标相对项仍为旧尺度，
  // 对齐后每帧投影系统性越界（Iteration4 失败分类显示 projection 占 76%）。
  for (auto& kv : estimator_->landmarks) {
    if (kv.second) kv.second->rho /= s;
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
       "[align] 对齐成功：scale=%.3f |bg|=%.4f |g|=%.3f（进入全状态 VIO）", s,
       r.bg.norm(), est_opt_.gravity_norm);
}

void VisualCPipeline::publishPose(const Eigen::Isometry3d& T_w_i, double stamp,
                                  bool initialized) {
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
  f << "kf_total," << kf_count_total_ << "\n\n";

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
      const std::string pcd_path = tum_save_dir_ + "/landmarks.pcd";
      const int n = estimator_->exportLandmarksPcd(
          pcd_path, T_i_c_, stereo_opt_.min_depth, stereo_opt_.max_depth);
      if (n >= 0) {
        logf(LogLevel::kInfo, "[out] 地标点云已写入 %s（%d 点）",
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
