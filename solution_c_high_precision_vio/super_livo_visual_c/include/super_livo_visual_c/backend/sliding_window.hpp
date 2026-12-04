// ============================================================================
// 方案 C · 固定滑窗非线性 VIO 优化器（Ceres DENSE_SCHUR）
// ----------------------------------------------------------------------------
// 状态：窗口内每 KF [T_w_i(7), v(3), bg(3), ba(3), a(1), b(1)] + 地标逆深度 ρ。
// 因子：光度（9 行解析）+ IMU 预积分（15 行解析）+ 仿射弱先验 + 边缘化先验。
// 规范固定：锚定 KF（首帧）pose 与 affine 恒定且永不出窗；重力对齐后固定为
// (0,0,−g)（对齐时整体旋转/缩放世界系）。
// 模式：kVo（纯视觉，无 v/bg/ba/g）与 kVio（全状态）。
// ============================================================================
#pragma once

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <ceres/ceres.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/backend/marginalization.hpp"
#include "super_livo_visual_c/camera/pinhole.hpp"
#include "super_livo_visual_c/frontend/point_selector.hpp"
#include "super_livo_visual_c/imu/imu_buffer.hpp"
#include "super_livo_visual_c/imu/preintegration.hpp"
#include "super_livo_visual_c/map/stereo_depth.hpp"
#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

struct EstimatorOptions {
  int window_size{8};
  double sigma_photo{8.0};
  double huber_delta{10.0};
  int max_iterations{8};
  int num_threads{4};
  bool verbose{false};
  PreintParams imu;
  double gravity_norm{9.7946};
  double lin_bias_thresh{0.002};  // 预积分重线性化触发（rad/s）
  // 陀螺零偏物理上界（rad/s/轴）。视觉全灭窗口（inl=0）里 KF 位姿冻结而真实
  // 陀螺仍在转，IMU 因子会无约束地把 bg 推到真实角速度量级去吸收失配
  // （Iteration11 实测 |bg|=0.2006 ≈ 该段平均角速度）。Iteration19 进一步
  // 把 0.05 收紧到 0.006：即使非全灭段，BA 也会把 bg 拉到 0.0187 并形成
  // 持续 40s 的 0.072rad/s 假角速度（LIO 参考对照真实零偏 <0.004）。
  double max_bg{0.006};
  // 加计零偏物理上界（m/s²/轴）。与 max_bg 同机制：视觉死窗内 ba 吸收
  // "KF 位姿冻结 vs 真实比力"失配（Iteration11 实测 |ba| 冲到 174-213，
  // 真值 ~0.01-0.07），经死推 kImu 的 dv 灌爆速度（|v| 顶死 1.5 钳制，
  // 真值 ~0.6）。本机真值量级的 10× 冗余。
  double max_ba{0.5};
  int min_obs_mature{3};
  // 深度初始化搜索范围
  StereoDepthOptions stereo;
};

/// VO/VIO 阶段。
enum class EstStage { kVo, kVio };

inline void isoToParam(const Eigen::Isometry3d& T, double* p) {
  const Eigen::Quaterniond q(T.linear());
  p[0] = q.w();
  p[1] = q.x();
  p[2] = q.y();
  p[3] = q.z();
  p[4] = T.translation().x();
  p[5] = T.translation().y();
  p[6] = T.translation().z();
}

inline Eigen::Isometry3d paramToIso(const double* p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::Quaterniond(p[0], p[1], p[2], p[3]).toRotationMatrix();
  T.translation() = Eigen::Vector3d(p[4], p[5], p[6]);
  return T;
}

class SlidingWindowEstimator {
 public:
  SlidingWindowEstimator(const Pinhole& cam, const Eigen::Isometry3d& T_i_c,
                         const EstimatorOptions& opt);

  // ---- 窗口与地图（pipeline 工作线程独占访问）----
  std::deque<KfPtr> window;
  std::map<LmId, LmPtr> landmarks;
  LmId next_lm_id{1};
  ImuBuffer* imu{nullptr};

  EstStage stage{EstStage::kVo};
  Eigen::Vector3d gravity_w{0.0, 0.0, -9.7946};

  // ---- 构图 ----
  void addKeyframe(const KfPtr& kf);
  LmPtr addLandmarkFromPoint(const KfPtr& host, const SelectedPoint& p,
                             double rho, double depth_min, double depth_max);
  void addObservation(const LmPtr& lm, const KfPtr& kf,
                      const Eigen::Vector2d& uv, double quality);
  LmPtr findLandmark(LmId id) const;

  /// 前端触发的地标退役（Iteration8 点池清理）：移出活跃图，in_backend=false，
  /// 对象保活 parked_landmarks_（防边缘化先验参数地址被复用）。返回 false 表示
  /// 地标不存在。
  bool retireLandmark(LmId id);

  /// Iteration28：用 host 当前位姿刷新所有可计算地标的 last_p_w。
  /// host 已出窗但曾由 reanchor 更新的地标同样可算；无法计算者保留旧值。
  void refreshLandmarkWorldPoints();

  /// Iteration28：已退役/清理地标的最后世界点归档队列（供前端 PCD 导出）。
  const std::vector<std::pair<LmId, Eigen::Vector3d>>& archivedWorldPoints()
      const {
    return archived_world_points_;
  }
  void clearArchivedWorldPoints() { archived_world_points_.clear(); }
  /// VIO 对齐时与 KF/TUM 同口径重基准：p -> s·Rg·p。
  void transformArchivedWorldPoints(const Eigen::Matrix3d& Rg, double s) {
    for (auto& item : archived_world_points_) {
      item.second = s * (Rg * item.second);
    }
  }

  // ---- 优化 ----
  /// 全量窗口 BA。返回求解是否成功。
  bool optimize();

  /// 切换到 VIO 模式（对齐成功后调用；gravity_w 为已规范化的世界重力）。
  void setVioMode(const Eigen::Vector3d& gravity_w_in);
  void dropPrior() { prior_.reset(); }
  bool hasPrior() const { return prior_ != nullptr; }
  /// 清空预积分缓存（锚重建整窗重置时调用：旧窗口 KF 已不在，条目成死键）。
  void clearPreintCache() { preint_cache_.clear(); }

  /// 边缘化一个非锚定、非最新两帧的 KF（换锚/退役处理 + Schur 先验）。
  bool marginalizeOne(std::string* why = nullptr);

  /// 对齐成功后把 VO 期累积的长窗口折叠到最近 keep_n 个 KF（P2 恢复路径）：
  /// 丢弃历史 KF 的视觉关联（换锚/退役处理），保留位姿/速度/Bias/全局尺度，
  /// 避免进入 kVio 后每帧连续边缘化数十次导致丢帧。
  void trimWindowForVio(int keep_n);

  // ---- 收尾统计 ----
  std::string statsString() const;

  /// 导出成熟地标为世界系 XYZ PCD（点云评估用）。host 出窗的地标跳过。
  /// 返回写入点数；写文件失败返回 -1。
  int exportLandmarksPcd(const std::string& path,
                         const Eigen::Isometry3d& T_i_c, double depth_min,
                         double depth_max) const;

  size_t activeLandmarks() const {
    size_t n = 0;
    for (const auto& kv : landmarks) {
      if (kv.second->in_backend) ++n;
    }
    return n;
  }

 private:
  struct PreintEntry {
    std::shared_ptr<Preintegration> preint;
    Eigen::Vector3d bg;
    Eigen::Vector3d ba;
    double built_for_dt{0.0};
  };
  const Preintegration* preintFor(const KfPtr& i, const KfPtr& j);
  void buildProblem(ceres::Problem& problem, bool with_prior,
                    std::vector<ceres::ResidualBlockId>* residual_ids = nullptr,
                    std::vector<const double*>* involved_params = nullptr);
  bool reanchorLandmark(const LmPtr& lm, const KfPtr& leaving);
  void pruneLandmarks();
  /// 移出“host 已出窗且窗口内无观测”的失效地标。对象保留在 parked_landmarks_：
  /// 边缘化先验按参数地址身份过滤块，地址若被新地标复用会误保留陈旧 rho。
  void pruneStaleLandmarks();

  const Pinhole& cam_;
  Eigen::Isometry3d T_i_c_;
  EstimatorOptions opt_;
  std::map<std::pair<KfId, KfId>, PreintEntry> preint_cache_;
  std::shared_ptr<PriorData> prior_;
  std::vector<LmPtr> parked_landmarks_;  // 失效地标对象池（见 pruneStaleLandmarks）
  std::vector<std::pair<LmId, Eigen::Vector3d>> archived_world_points_;
  // 统计
  long stat_solves_{0};
  long stat_marg_{0};
  long stat_retired_{0};
  long stat_stale_{0};  // 因“出窗且无观测”移出活跃图的地标数
  double stat_last_solve_ms_{0.0};
  long stat_reanchored_{0};
  double stat_last_cost_{0.0};
  double stat_last_initial_cost_{0.0};  // 本次求解的初始 cost（诊断用）
};

}  // namespace superlivo_c
