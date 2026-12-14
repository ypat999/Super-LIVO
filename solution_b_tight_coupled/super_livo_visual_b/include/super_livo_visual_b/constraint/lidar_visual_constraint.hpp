#pragma once

#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "super_livo_visual_b/feature_map/feature_track.hpp"

namespace superlivo_b {

// ============================================================================
// 方案 B · 第一种视觉约束：LiDAR 地图辅助 2D-3D 重投影（对应 gpt §3.3）
// ----------------------------------------------------------------------------
// 三维锚点来自 OctVox 地图点（通过 setMapPoints 注入），投影到图像计算残差。
// 优势是尺度/深度明确；地图扭曲时会继承误差，因此需与 MSCKF 约束配合。
// 输出逐特征重投影残差；当前 VisualPipeline 只把这些 lv_residuals 投递给宿主
// ESKF。历史 UnifiedEstimator 实现保留，但不在当前 pipeline/app 调用链中。
// ============================================================================

/// 视觉残差块。
struct VisualResidual {
  int feature_id{0};
  Eigen::Vector2d residual{Eigen::Vector2d::Zero()};
  Eigen::Matrix<double, 2, 6> jacobian{Eigen::Matrix<double, 2, 6>::Zero()};
  double weight{1.0};
  /// 固定世界点及对应观测，供宿主 ESKF 每次迭代重新线性化。
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  Eigen::Vector2d uv_observed{Eigen::Vector2d::Zero()};
  double sigma_pix{1.5};
  double anchor_age_s{0.0};
  /// Camera-frame depth of the fixed world anchor; diagnostic only.
  double depth_c{0.0};
  /// 0 = track triangulation, 1 = saved feature anchor,
  /// 2 = inherited historical anchor, 3 = current LiDAR-map grid association,
  /// 4 = isolated anchor recovered by history fit and current holdout.
  int anchor_source{0};
  /// 该残差的测量方差（像素²）。accumulate 里按 1/variance 加权，
  /// 等价于 R = variance·I 的白化。默认 1.0 表示不缩放（光度残差用）。
  double variance{1.0};
  bool valid{false};
};

/// LiDAR 地图辅助的 2D-3D 重投影约束。
class LidarVisualConstraint {
 public:
  struct Options {
    double fx{0.0};  ///< 相机内参（必须设置）
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    int image_width{0};
    int image_height{0};
    int pixel_radius{3};
    double huber_delta{1.0};
    int min_constraints{8};
    double max_pixel_error{8.0};        ///< 新建锚点首帧的离群门限（px）
    /// 持久锚点硬外点门限（px）。超过该值的观测不进入优化。
    double max_pixel_error_anchored{60.0};
    /// 持续失配警戒线（px）。超过该值但仍在硬门限内的观测只作弱约束，
    /// 且不刷新锚点寿命；连续 mismatch_streak 帧后暂时隔离该锚点。
    /// <=0 关闭失配状态机，保持旧行为。默认 12 px；可由 YAML 关闭。
    double mismatch_pixel_error{12.0};
    int mismatch_streak{3};
    /// 失配观察期的额外方差倍数；隔离后保留锚点，便于恢复而不是立即重建。
    double mismatch_variance_scale{4.0};
    /// 同一帧超过该比例的活跃老锚点越线时，视为全局位姿/时间异常而非
    /// 局部坏点：本帧不做失配计数、隔离或额外降权。<=0 关闭此保护。
    double mismatch_global_fraction{0.6};
    /// 隔离后是否允许用失配段的历史观测重新三角化，并以当前帧做留出验证。
    /// 当前帧绝不参与拟合；全局失配保护期间禁止恢复。默认关闭。
    bool recover_isolated_anchors{false};
    /// For tracks without a persistent anchor, triangulate from strictly
    /// prior observations and accept only after a current-frame holdout.
    /// The current pixel never enters the fit. Default off; source=5.
    bool recover_unanchored_tracks{false};
    /// Refine a persistent anchor originally associated with a LiDAR grid or
    /// an inherited historical point. Uses all strictly prior retained
    /// observations and a current-frame holdout; at most one success per ID.
    /// Default off; source=6. This is not an anchor-age replacement policy.
    bool refine_map_anchors{false};
    double refinement_min_initial_error_px{12.0};
    double refinement_retry_interval_s{1.0};
    int recovery_min_observations{4};
    double recovery_min_parallax_deg{1.0};
    double recovery_max_fit_p80_px{4.0};
    double recovery_max_fit_max_px{8.0};
    double recovery_max_holdout_px{5.0};
    double recovery_max_depth_m{100.0};
    /// 新三角化锚点在普通测量方差上的额外倍数；下一健康帧恢复正常方差。
    double recovery_variance_scale{4.0};
    // ---- 测量噪声模型（此前完全没有，等价于 σ_pix = 1 px 且锚点无误差）----
    // 单像素特征跟踪/亚像素拟合噪声（px）。
    double sigma_pix{1.5};
    // 三维锚点（LiDAR 地图点）的横向位置不确定度（m）。它投影到像素上是
    // f·σ_anchor/z，在 z=4 m、σ_anchor=5 cm 时约 7.6 px，远大于 σ_pix。
    // 这一项才是"视觉不能一帧压塌协方差"的关键：地图点带有 LIO 漂移造成的
    // 系统性误差，绝不能当成精确真值。
    double sigma_anchor{0.05};
    /// 历史锚点存活时长（秒，按最后成功观测时刻计）。超过该时长未被任何轨迹
    /// 跟住的锚点才会被清除。温和漂移段的纠正力依赖健康期锚点长期存活。
    double anchor_keep_sec{20.0};
    /// 锚点总量上限，超出时按最久未观测的先淘汰（防御长跑内存膨胀）。
    int max_anchors{20000};
  };

  explicit LidarVisualConstraint(const Options& options);

  /// 注入 OctVox 地图点（世界系）。
  void setMapPoints(std::vector<Eigen::Vector3d> points_world);

  /// 对每条轨迹的最后一次观测建立 2D-3D 残差。
  /// 绝对锚定：每个 feature_id 的三维锚点只在首次观测帧建立一次（当时的位姿 +
  /// 当时的地图），随后跨帧持久复用，不再逐帧重新关联。这样估计位姿一旦相对
  /// 锚点建立时刻漂移，重投影残差就会如实增大，产生真实回拉力；逐帧重关联会让
  /// 锚点跟着漂移走，残差恒为 0（自洽），视觉约束等于不存在。
  /// 历史锚点保留：本帧未被跟住的特征其锚点不再立即丢弃，而是保留
  /// anchor_keep_sec 秒；新建锚点时优先关联到投影位置重合的历史锚点
  /// （而不是当前漂移地图），从而把健康期建立的绝对坐标传递下去。
  std::vector<VisualResidual> build(
      const std::vector<FeatureTrack>& tracks, const Eigen::Matrix4d& T_wc,
      const std::unordered_map<int, FeatureTrack>& observation_history = {});

  /// 汇总为 6 维法方程。
  void accumulate(const std::vector<VisualResidual>& residuals,
                  Eigen::MatrixXd& H,
                  Eigen::VectorXd& b,
                  double& cost) const;

  const Options& options() const;

 private:
  /// 持久锚点：feature_id -> 首次观测时建立的世界系三维坐标。
  struct AnchorEntry {
    Eigen::Vector3d xyz{Eigen::Vector3d::Zero()};
    double stamp{0.0};       ///< 建立时刻
    double last_seen{0.0};   ///< 最后一次健康观测时刻（失配观测不刷新）
    int mismatch_count{0};   ///< 连续超过警戒线的观测帧数
    bool isolated{false};    ///< 连续失配后暂停发送，直到重新出现健康观测
    int creation_source{0};  ///< source at creation: 2=inherited, 3=grid
    bool map_refined{false}; ///< successful source=6 refinement already applied
    double last_refinement_attempt{0.0};
  };

  Options options_;
  std::vector<Eigen::Vector3d> map_points_;
  std::unordered_map<int, AnchorEntry> anchors_;
};

}  // namespace superlivo_b
