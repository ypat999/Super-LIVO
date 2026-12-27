#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>

namespace superlivo_a {

// ============================================================================
// 方案 A · 轻量视觉前端（对应 gpt双方案设计.md §2.2）
// ----------------------------------------------------------------------------
// 流程：灰度化/金字塔 -> FAST 或 Shi-Tomasi 检测 -> PyrLK 跟踪 ->
//       前后向一致性检查 -> 短期轨迹缓存（最近 trace_window 帧）。
//
// 设计要点：
//   - 视觉不恢复尺度，深度由 LiDAR 提供（见 depth_association.hpp）。
//   - 短期轨迹用于 LiDAR 退化时的多帧交叉验证，不依赖全局地图。
// ============================================================================

/// 单个视觉特征在当前帧的观测。
struct FeatureObs {
  int id{0};          ///< 跨帧稳定 ID
  float u{0.0F};      ///< 像素坐标 u
  float v{0.0F};      ///< 像素坐标 v
  int level{0};       ///< 金字塔层
  double stamp{0.0};  ///< 观测时刻
  /// Consecutive successful observations, restarted after a patch reconnect.
  /// Diagnostic only unless an explicit downstream maturity gate is enabled.
  int track_age{0};
  /// True only for a fixed-patch reconnection, not ordinary LK propagation.
  bool reconnected{false};
  /// Previous-frame pixel coordinates when this observation came from
  /// adjacent-frame LK tracking (used by online temporal-bias estimation).
  float prev_u{0.0F};
  float prev_v{0.0F};
  bool has_prev_uv{false};
};

/// 方案 A 的短期特征轨迹（gpt §2.2 "保留最近 3~5 帧的特征轨迹"）。
/// 与方案 B 的 FeatureTrack 不同：不三角化、不恢复尺度、不做关键帧管理。
struct FeatureTrace {
  int id{0};
  std::vector<FeatureObs> observations;  ///< 最近若干帧观测（时间升序）
  int frames_seen{0};                    ///< 累计成功跟踪帧数
  bool active{true};                     ///< 是否仍在跟踪
};

/// 前端输出。
struct TrackResult {
  std::vector<FeatureObs> tracked;   ///< 本帧成功跟踪到的特征
  std::vector<FeatureTrace> traces;  ///< 短期轨迹（供交叉验证）
  int detected{0};                   ///< 本帧新检测到的角点数
  int rejected_fb{0};                ///< 前后向误差超过阈值的数量
  int backward_failed{0};            ///< Backward flow returned status=0.
  int lk_failed{0};                  ///< Forward flow returned status=0.
  int verify_rejected{0};            ///< 相邻帧 patch LSSD 验证未通过的数量。
  int outside_image{0};              ///< Forward flow point left the image.
  int outside_roi{0};                ///< Forward flow point left tracking ROI.
  int patch_reconnect_attempted{0};  ///< Lost IDs with a stored reference patch.
  int patch_reconnected{0};          ///< Reconnected IDs passing NCC and geometry.
  int patch_reconnect_rejected{0};   ///< Candidate local maxima below NCC threshold.
  int long_term_eligible{0};         ///< Adjacent-LK tracks with a reference N frames back.
  int long_term_ok{0};               ///< Long-span forward/backward LK passed.
  int long_term_fused{0};            ///< Long-span result agreed and was fused.
  int long_term_rejected{0};         ///< Failed status, FB, out-of-image/ROI or disagreement.
  cv::Mat gray;                      ///< 去畸变灰度图
};

/// 轻量视觉前端：灰度金字塔 + FAST/Shi-Tomasi + PyrLK + 前后向一致性。
class KltFrontend {
 public:
  struct Options {
    /// "klt" (PyrLK) or "dis" (dense inverse-search flow sampled at features).
    std::string backend{"klt"};
    /// DIS preset: "ultrafast", "fast" or "medium".
    std::string dis_preset{"medium"};
    /// "off" preserves the original tracker. "reconnect" keeps a fixed
    /// creation-frame patch and can briefly restore a lost ID by local NCC.
    std::string patch_mode{"off"};
    int patch_half_size{5};
    double patch_ncc_threshold{0.80};
    int patch_search_radius{12};
    /// Maximum number of processed frames since the ID was last seen. A
    /// one-frame gap means reconnecting on the immediately following image.
    int patch_max_gap_frames{3};
    /// Reject a local-match maximum whose NCC advantage over the second-best
    /// separated peak is smaller than this. 0 disables the margin check.
    double patch_peak_margin{0.03};
    /// Experimental long-span temporal fusion. For an ID observed N frames
    /// ago, run reference->current LK and fuse it with adjacent-frame LK only
    /// when both directions and the position agreement check pass.
    bool long_term_fusion{false};
    int long_term_window{10};
    double long_term_fb_threshold{1.0};
    double long_term_agreement_px{2.0};
    double long_term_weight{0.5};
    int max_features{150};
    int pyramid_levels{3};
    double min_distance{10.0};
    double fb_error_threshold{1.0};
    /// 是否做前后向一致性校验（额外一次反向 LK，约占前端一半耗时）。
    bool use_backward_check{true};
    int min_track_length{3};
    int trace_window{5};
    bool use_fast{true};
    int fast_threshold{20};
    double quality_level{0.01};
    int lk_window{21};
    /// 实验项（默认关闭）：按图像网格轮询补点，改善特征空间分布。
    bool fast_grid_enable{false};
    int fast_grid_cols{4};
    int fast_grid_rows{4};
    /// 每帧新增上限，0 表示不额外限制（仅受 max_features 约束）。
    int max_new_per_frame{0};
    /// 实验项（默认关闭）：相邻帧 PyrLK 使用三通道彩色图（RGB 联合 KLT），
    /// 检测/模板仍用灰度。joint_lk_max_level 直接作为 OpenCV maxLevel 传入。
    bool joint_rgb_klt{false};
    int joint_lk_window{31};
    int joint_lk_max_level{3};
    /// 参考 B 的配套实验开关（默认关闭）：
    /// joint_b_channel=true 时用彩色图 B 通道作为检测/模板/输出灰度（模拟 B 的 klt_patch_channel=b）。
    bool joint_b_channel{false};
    /// >0 时拒绝 LK 光流误差超过该值的轨迹（B 默认 12.0）。
    double max_lk_error{0.0};
    /// 相邻帧 patch LSSD 验证（B 默认半径 3、阈值 0.55）。
    bool verify_enable{false};
    int verify_patch_radius{3};
    double verify_lssd_threshold{0.55};
    /// 跟踪 ROI：只在图像中心 crop_ratio×宽高窗口内检测/保留特征（1.0=全幅）。
    /// 与着色 ROI（color.crop_ratio）相互独立：可只跟踪中心、全图染色。
    double crop_ratio{1.0};
  };

  explicit KltFrontend(const Options& options);

  /// 处理一帧图像（BGR 或灰度均可）。color 可选：非空且为 CV_8UC3 时，
  /// 在 joint_rgb_klt 打开的情况下用于相邻帧 PyrLK。
  TrackResult process(const cv::Mat& gray, double stamp,
                      const cv::Mat& color = cv::Mat());

  /// 清空内部状态（重定位时调用）。
  void reset();

  const Options& options() const;

 private:
  struct ImageStamp {
    int frame{0};
    cv::Mat gray;
    std::unordered_map<int, cv::Point2f> positions;
  };

  struct PatchTemplate {
    cv::Mat values;  ///< Fixed creation-frame patch, CV_8UC1.
    cv::Point2f last_position;  ///< Last tracked center in full-image pixels.
    cv::Point2f velocity;  ///< Last successful adjacent-frame displacement.
    bool has_velocity{false};
    int last_seen_frame{0};
  };

  /// 角点检测（fast 或 shi-tomasi），已按 min_distance 抑制。
  std::vector<cv::Point2f> detect(const cv::Mat& gray, std::size_t budget) const;

  /// 网格轮询补点：每格按响应排序，轮询选取，避开已跟踪点。
  std::vector<cv::Point2f> detectGrid(const cv::Mat& gray, std::size_t budget,
                                      const std::vector<FeatureObs>& tracked) const;

  /// 跟踪 ROI（图像中心窗口）；crop_ratio>=1 时返回整幅。
  cv::Rect roiRect(const cv::Mat& gray) const;

  /// Integer-search zero-mean NCC against the fixed reference. The returned
  /// center is refined by quadratic interpolation of the 3x3 score surface.
  bool matchPatch(const cv::Mat& gray, const PatchTemplate& patch,
                  const cv::Point2f& predicted, const cv::Rect& roi,
                  cv::Point2f* matched, float* score) const;

  Options options_;
  cv::Mat prev_gray_;                  ///< 上一帧灰度图
  cv::Mat prev_color_;                 ///< 上一帧彩色图（joint_rgb_klt 用）
  std::vector<FeatureObs> prev_obs_;   ///< 上一帧特征观测
  std::unordered_map<int, FeatureTrace> traces_;  ///< 短期轨迹缓存
  std::unordered_map<int, PatchTemplate> patches_;
  std::vector<ImageStamp> image_history_;
  cv::Ptr<cv::DISOpticalFlow> dis_;    ///< created lazily for backend=dis
  int next_id_{0};                     ///< 特征 ID 分配器
  int frame_index_{0};
};

}  // namespace superlivo_a
