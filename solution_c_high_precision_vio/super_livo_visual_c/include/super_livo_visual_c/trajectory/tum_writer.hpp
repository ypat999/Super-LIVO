// ============================================================================
// 方案 C · TUM 轨迹落盘（t x y z qx qy qz qw，时间为真实图像时刻）
// ============================================================================
#pragma once

#include <fstream>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "super_livo_visual_c/types.hpp"

namespace superlivo_c {

class TumWriter {
 public:
  void add(double stamp, const Eigen::Isometry3d& T_w) {
    samples_.emplace_back();
    PoseSample& s = samples_.back();
    s.stamp = stamp;
    s.T_w_i = T_w;
    s.initialized = true;
  }

  bool save(const std::string& path) const {
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open()) return false;
    for (const auto& s : samples_) {
      const Eigen::Vector3d p = s.T_w_i.translation();
      const Eigen::Quaterniond q(s.T_w_i.linear());
      char buf[256];
      snprintf(buf, sizeof(buf), "%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n",
               s.stamp, p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w());
      ofs << buf;
    }
    return true;
  }

  size_t size() const { return samples_.size(); }

  // 世界系重基准（VIO 对齐后调用）：与 KF 窗口同一变换 R→Rg·R、p→s·Rg·p。
  // 已发布的历史样本若不跟随变换，对齐瞬间轨迹会出现 85° 级撕裂（Iteration7
  // run1 实测，污染 RPE/HF 指标）。
  void rewriteTransform(const Eigen::Matrix3d& Rg, double s) {
    for (auto& smp : samples_) {
      smp.T_w_i.linear() = Rg * smp.T_w_i.linear();
      smp.T_w_i.translation() = s * (Rg * smp.T_w_i.translation());
    }
  }

 private:
  std::vector<PoseSample> samples_;
};

}  // namespace superlivo_c
