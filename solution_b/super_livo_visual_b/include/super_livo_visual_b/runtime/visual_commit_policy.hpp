#pragma once

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace superlivo_b {
namespace runtime {

struct LidarDegeneracyAnalysis {
  bool valid{false};
  double min_eigenvalue{0.0};
  double max_eigenvalue{0.0};
  double min_eigen_ratio{0.0};
  double condition_number{std::numeric_limits<double>::infinity()};
  bool degenerate{false};
};

// B 独立提交闸门：根据 LiDAR 位姿观测信息矩阵的特征值退化签名，为视觉
// ESKF 更新选择健康/退化两套位姿修正上限。健康时收紧以防止视觉与 LiDAR
// 竞争；退化时放宽以允许视觉补足 LiDAR 弱方向。策略不改变纯 LIO 逻辑。
class VisualCommitPolicy {
 public:
  struct Options {
    bool enabled{false};
    // 6x6 位姿信息矩阵 [rot(0-2), pos(3-5)] 的最小/最大特征值比阈值；
    // 或条件数阈值，任一超限即判为退化。
    double degenerate_min_eigen_ratio{1e-3};
    double degenerate_max_condition_number{1.0e3};
    double healthy_max_pose_translation_m{0.10};
    double healthy_max_pose_rotation_deg{2.0};
    double degraded_max_pose_translation_m{0.50};
    double degraded_max_pose_rotation_deg{10.0};
  };

  struct Decision {
    bool enabled{false};
    bool degraded{false};
    bool lidar_information_used{false};
    double max_translation_delta_m{-1.0};
    double max_rotation_delta_deg{-1.0};
    std::string reason;
    LidarDegeneracyAnalysis analysis;
  };

  struct Stats {
    std::uint64_t decisions{0};
    std::uint64_t healthy{0};
    std::uint64_t degraded{0};
    std::uint64_t unavailable{0};
  };

  VisualCommitPolicy() = default;
  explicit VisualCommitPolicy(Options options) : options_(options) {}

  void setOptions(const Options& options) { options_ = options; }
  const Options& options() const { return options_; }

  LidarDegeneracyAnalysis analyzeLidarInformation(
      bool has_information,
      const Eigen::Matrix<double, 6, 6>& information) const {
    LidarDegeneracyAnalysis out;
    if (!has_information || !information.allFinite()) return out;
    const Eigen::Matrix<double, 6, 6> symmetric =
        0.5 * (information + information.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(symmetric);
    if (solver.info() != Eigen::Success) return out;
    const auto eigenvalues = solver.eigenvalues();
    out.valid = true;
    out.min_eigenvalue = eigenvalues.minCoeff();
    out.max_eigenvalue = eigenvalues.maxCoeff();
    const double scale = std::max(1.0, std::abs(out.max_eigenvalue));
    const double clamped_min = std::max(0.0, out.min_eigenvalue);
    out.min_eigen_ratio = clamped_min / scale;
    out.condition_number =
        out.min_eigenvalue > 1e-12
            ? out.max_eigenvalue / out.min_eigenvalue
            : std::numeric_limits<double>::infinity();
    out.degenerate =
        out.min_eigenvalue <= 1e-12 ||
        out.min_eigen_ratio < options_.degenerate_min_eigen_ratio ||
        out.condition_number > options_.degenerate_max_condition_number;
    return out;
  }

  Decision decide(bool has_lidar_information,
                  const Eigen::Matrix<double, 6, 6>& information) {
    Decision out;
    ++stats_.decisions;
    if (!options_.enabled) {
      out.reason = "COMMIT_POLICY_DISABLED";
      return out;
    }
    out.enabled = true;
    out.analysis = analyzeLidarInformation(has_lidar_information, information);
    out.lidar_information_used = out.analysis.valid;
    if (!out.analysis.valid) {
      // 没有同源 LiDAR 信息时按退化处理：仅放宽上限，不关闭既有安全检查。
      ++stats_.unavailable;
      out.degraded = true;
      out.max_translation_delta_m = options_.degraded_max_pose_translation_m;
      out.max_rotation_delta_deg = options_.degraded_max_pose_rotation_deg;
      out.reason = "LIDAR_INFORMATION_UNAVAILABLE_DEGRADED";
      return out;
    }
    if (out.analysis.degenerate) {
      ++stats_.degraded;
      out.degraded = true;
      out.max_translation_delta_m = options_.degraded_max_pose_translation_m;
      out.max_rotation_delta_deg = options_.degraded_max_pose_rotation_deg;
      out.reason = "LIDAR_DEGENERATE_VISUAL_WIDE_GATE";
    } else {
      ++stats_.healthy;
      out.degraded = false;
      out.max_translation_delta_m = options_.healthy_max_pose_translation_m;
      out.max_rotation_delta_deg = options_.healthy_max_pose_rotation_deg;
      out.reason = "LIDAR_HEALTHY_VISUAL_TIGHT_GATE";
    }
    return out;
  }

  Stats stats() const { return stats_; }

 private:
  Options options_;
  Stats stats_;
};

}  // namespace runtime
}  // namespace superlivo_b
