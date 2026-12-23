#include "super_livo_visual_a/constraint/depth_association.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

// 注意：Matrix4d::inverse() 的求值依赖 LU 模块提供的 Inverse 表达式特化。
// 若只包含 <Eigen/Core>，代码仍可编译，但运行期会退化为无限递归并栈溢出。
#include <Eigen/LU>
#include <Eigen/Eigenvalues>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace superlivo_a {

namespace {
/// 像素栅格边长（像素），用于加速"投影点 -> 特征"的邻域查询。
constexpr int kCellSize = 8;

/// 取中位数（会拷贝并排序，规模很小，可接受）。
double medianOf(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + static_cast<long>(mid), values.end());
  return values[mid];
}
}  // namespace

LidarDepthAssociation::LidarDepthAssociation(const Options& options) : options_(options) {
  if (options_.fx > 1e-9 && options_.fy > 1e-9 && options_.image_width > 0 &&
      options_.image_height > 0) {
    x_min_ = (0.0 - options_.cx) / options_.fx;
    x_max_ = (static_cast<double>(options_.image_width) - options_.cx) / options_.fx;
    y_min_ = (0.0 - options_.cy) / options_.fy;
    y_max_ = (static_cast<double>(options_.image_height) - options_.cy) / options_.fy;
    frustum_ready_ = true;
  }
}

void LidarDepthAssociation::setSweep(std::vector<LidarWorldPoint> points_world) {
  sweep_ = std::move(points_world);
}

std::vector<FeatureDepth> LidarDepthAssociation::associate(
    const std::vector<FeatureObs>& features, const Eigen::Matrix4d& T_wc,
    bool allow_recent_anchors, double exposure_stamp) const {
  ++frame_index_;
  std::vector<FeatureDepth> results;
  results.reserve(features.size());

  // 投影每个候选来源，建立"像素坐标 -> 点索引"的栅格。
  // 这里重新计算像素而不是解析 source 字符串（保持结构体语义清晰）。
  const Eigen::Matrix4d T_cw = T_wc.inverse();
  const Eigen::Matrix3d R_cw = T_cw.block<3, 3>(0, 0);
  const Eigen::Vector3d t_cw = T_cw.block<3, 1>(0, 3);

  // 用一个内部结构同时保存像素与三维点。
  struct Projected {
    double u{0.0};
    double v{0.0};
    double depth{0.0};
    LidarWorldPoint point;
  };

  auto projectAll = [&](const std::vector<LidarWorldPoint>& cloud, std::vector<Projected>& out) {
    out.clear();
    if (options_.fx <= 0.0) {
      return;
    }
    const int n = static_cast<int>(cloud.size());
    out.reserve(cloud.size());
    // 逐点投影互相独立，可并行；先写定长临时数组再按原顺序压缩，
    // 保证输出顺序与单线程一致（栅格/近邻挑选依赖该顺序）。
    std::vector<Projected> tmp(static_cast<std::size_t>(n));
    std::vector<char> keep(static_cast<std::size_t>(n), 0);
#pragma omp parallel for schedule(static)
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3d& p_w = cloud[static_cast<std::size_t>(i)].xyz;
      const Eigen::Vector3d p_c = R_cw * p_w + t_cw;
      const double z = p_c.z();
      if (z < options_.min_depth || z > options_.max_depth) {
        continue;
      }
      // 视野粗筛（无除法）：x/z、y/z 超出画面范围的点直接丢弃。
      // 局部地图 6 万点里通常只有约 1/5 落在画面上，先筛掉可省掉大部分除法
      // 与像素栅格插入（栅格是本函数最重的分配/哈希开销）。
      if (frustum_ready_) {
        const double x = p_c.x();
        const double y = p_c.y();
        if (x < z * x_min_ || x > z * x_max_ || y < z * y_min_ || y > z * y_max_) {
          continue;
        }
      }
      const double u = options_.fx * p_c.x() / z + options_.cx;
      const double v = options_.fy * p_c.y() / z + options_.cy;
      if (options_.image_width > 0 && options_.image_height > 0 &&
          (u < 0.0 || v < 0.0 || u >= options_.image_width || v >= options_.image_height)) {
        continue;
      }
      tmp[static_cast<std::size_t>(i)] = Projected{u, v, z, cloud[static_cast<std::size_t>(i)]};
      keep[static_cast<std::size_t>(i)] = 1;
    }
    for (int i = 0; i < n; ++i) {
      if (keep[static_cast<std::size_t>(i)] != 0) {
        out.push_back(tmp[static_cast<std::size_t>(i)]);
      }
    }
  };

  auto buildGrid = [](const std::vector<Projected>& pts) {
    std::unordered_map<long long, std::vector<int>> grid;
    grid.reserve(pts.size() * 2);
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const long long key =
          (static_cast<long long>(pts[i].u) / kCellSize) * 100000 +
          (static_cast<long long>(pts[i].v) / kCellSize);
      grid[key].push_back(static_cast<int>(i));
    }
    return grid;
  };

  std::vector<Projected> map_proj;
  std::vector<Projected> sweep_proj;
  static const std::vector<LidarWorldPoint> kEmptyMap;
  projectAll(local_map_ptr_ != nullptr ? *local_map_ptr_ : kEmptyMap, map_proj);
  projectAll(sweep_, sweep_proj);
  const auto map_grid = buildGrid(map_proj);
  const auto sweep_grid = buildGrid(sweep_proj);

  const double pixel_radius = std::max(0.5, static_cast<double>(options_.pixel_radius));

  // 在给定栅格中查询某个特征附近的候选点。
  auto queryNeighbors = [&](const std::unordered_map<long long, std::vector<int>>& grid,
                            const std::vector<Projected>& pts, const FeatureObs& feature,
                            std::vector<const Projected*>& neighbors) {
    const long long cx = static_cast<long long>(feature.u) / kCellSize;
    const long long cy = static_cast<long long>(feature.v) / kCellSize;
    for (long long dx = -1; dx <= 1; ++dx) {
      for (long long dy = -1; dy <= 1; ++dy) {
        const long long key = (cx + dx) * 100000 + (cy + dy);
        auto it = grid.find(key);
        if (it == grid.end()) {
          continue;
        }
        for (int index : it->second) {
          const Projected& p = pts[index];
          const double du = p.u - feature.u;
          const double dv = p.v - feature.v;
          if (std::sqrt(du * du + dv * dv) <= pixel_radius) {
            neighbors.push_back(&p);
          }
        }
      }
    }
  };

  // 从候选集合中按"深度一致性 + 数量上限"求锚点。
  auto makeDepth = [&](std::vector<const Projected*>& neighbors, const std::string& source,
                       const FeatureObs& feature, FeatureDepth& out) -> bool {
    if (neighbors.empty()) {
      return false;
    }
    int rejected_by_consistency = 0;
    std::vector<double> depths;
    depths.reserve(neighbors.size());
    for (const auto* n : neighbors) {
      depths.push_back(n->depth);
    }
    const double med = medianOf(depths);

    // 只保留与中位数深度一致的近邻（过滤跨越前后景的候选）。
    std::vector<const Projected*> kept;
    for (const auto* n : neighbors) {
      if (std::fabs(n->depth - med) <= options_.search_radius) {
        kept.push_back(n);
      } else {
        ++rejected_by_consistency;
      }
    }
    if (source == "local_map") {
      out.consistency_rejected_local_map = rejected_by_consistency;
    } else if (source == "sweep") {
      out.consistency_rejected_sweep = rejected_by_consistency;
    }
    if (kept.empty()) {
      return false;
    }
    if (static_cast<int>(kept.size()) > options_.max_neighbors) {
      std::partial_sort(kept.begin(), kept.begin() + options_.max_neighbors, kept.end(),
                        [&](const Projected* a, const Projected* b) {
                          return std::fabs(a->depth - med) < std::fabs(b->depth - med);
                        });
      kept.resize(static_cast<std::size_t>(options_.max_neighbors));
    }

    if (options_.ray_plane_enable && !options_.single_point_anchor &&
        static_cast<int>(kept.size()) >= std::max(3, options_.ray_plane_min_neighbors)) {
      Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
      for (const auto* n : kept) centroid += n->point.xyz;
      centroid /= static_cast<double>(kept.size());
      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (const auto* n : kept) {
        const Eigen::Vector3d d = n->point.xyz - centroid;
        cov += d * d.transpose();
      }
      cov /= static_cast<double>(kept.size());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
      if (solver.info() == Eigen::Success) {
        const Eigen::Vector3d eig = solver.eigenvalues();
        const double rms = std::sqrt(std::max(0.0, eig(0)));
        const Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
        const Eigen::Matrix3d R_wc = T_wc.block<3, 3>(0, 0);
        const Eigen::Vector3d C = T_wc.block<3, 1>(0, 3);
        const Eigen::Vector3d ray_cam((feature.u - options_.cx) / options_.fx,
                                      (feature.v - options_.cy) / options_.fy, 1.0);
        const Eigen::Vector3d ray_world = R_wc * ray_cam;
        const double denom = normal.dot(ray_world);
        if (normal.allFinite() && rms <= options_.ray_plane_max_rms_m &&
            std::fabs(denom) >= options_.ray_plane_min_cos) {
          const double t = normal.dot(centroid - C) / denom;
          const double delta_ratio =
              std::fabs(t - med) / std::max(1e-6, std::fabs(med));
          if (std::isfinite(t) && t >= options_.min_depth &&
              t <= options_.max_depth &&
              delta_ratio <= options_.ray_plane_max_depth_delta_ratio) {
            out.xyz_world = C + t * ray_world;
            out.depth = t;
            out.has_normal = true;
            out.normal_world = normal;
            out.geometry_neighbors = static_cast<int>(kept.size());
            if (options_.ray_plane_covariance_enable) {
              const double sigma = std::max(options_.ray_plane_sigma_m, rms);
              out.has_covariance = true;
              out.covariance_world = (sigma * sigma) * normal * normal.transpose();
            }
            out.valid = true;
            out.source = source;
            out.anchor_frame = frame_index_;
            out.anchor_age_frames = 0;
            out.anchor_exposure_stamp = exposure_stamp;
            out.anchor_age_s = std::isfinite(exposure_stamp)
                                   ? 0.0
                                   : std::numeric_limits<double>::quiet_NaN();
            return true;
          }
        }
      }
    }

    if (options_.single_point_anchor) {
      const double fu = feature.u;
      const double fv = feature.v;
      const Projected* best = *std::min_element(
          kept.begin(), kept.end(), [&](const Projected* a, const Projected* b) {
            const double da = std::hypot(a->u - fu, a->v - fv) +
                              0.02 * std::fabs(a->depth - med);
            const double db = std::hypot(b->u - fu, b->v - fv) +
                              0.02 * std::fabs(b->depth - med);
            return da < db;
          });
      out.xyz_world = best->point.xyz;
      out.depth = best->depth;
      out.has_normal = best->point.has_normal;
      out.normal_world = best->point.normal;
      out.has_covariance = best->point.has_covariance;
      out.covariance_world = best->point.covariance;
      out.geometry_neighbors = 1;
    } else {
      Eigen::Vector3d sum = Eigen::Vector3d::Zero();
      Eigen::Vector3d normal_sum = Eigen::Vector3d::Zero();
      Eigen::Matrix3d covariance_sum = Eigen::Matrix3d::Zero();
      double depth_sum = 0.0;
      int normal_count = 0;
      int covariance_count = 0;
      for (const auto* n : kept) {
        sum += n->point.xyz;
        depth_sum += n->depth;
        if (n->point.has_normal) {
          normal_sum += n->point.normal;
          ++normal_count;
        }
        if (n->point.has_covariance) {
          covariance_sum += n->point.covariance;
          ++covariance_count;
        }
      }
      const double count = static_cast<double>(kept.size());
      out.xyz_world = sum / count;
      out.depth = depth_sum / count;
      out.geometry_neighbors = static_cast<int>(kept.size());
      if (normal_count > 0 && normal_sum.norm() > 1e-9) {
        out.has_normal = true;
        out.normal_world = normal_sum.normalized();
      }
      if (covariance_count > 0) {
        out.has_covariance = true;
        out.covariance_world = covariance_sum / covariance_count;
      }
    }
    out.valid = true;
    out.source = source;
    out.anchor_frame = frame_index_;
    out.anchor_age_frames = 0;
    out.anchor_exposure_stamp = exposure_stamp;
    out.anchor_age_s = std::isfinite(exposure_stamp)
                           ? 0.0
                           : std::numeric_limits<double>::quiet_NaN();
    return true;
  };

  // 逐特征查询只读栅格、互相独立，可并行；锚点缓存的写回放到串行段，
  // 避免多个线程同时改 recent_anchors_。
  const int nf = static_cast<int>(features.size());
  results.assign(static_cast<std::size_t>(nf), FeatureDepth{});
  std::vector<char> anchor_ok(static_cast<std::size_t>(nf), 0);
  std::vector<CachedAnchor> anchor_new(static_cast<std::size_t>(nf));
#pragma omp parallel for schedule(dynamic, 8)
  for (int i = 0; i < nf; ++i) {
    const FeatureObs& feature = features[static_cast<std::size_t>(i)];
    FeatureDepth fd;
    fd.id = feature.id;

    std::vector<const Projected*> neighbors;
    neighbors.reserve(16);

    // 来源 1：OctVox 局部地图（主来源）
    queryNeighbors(map_grid, map_proj, feature, neighbors);
    fd.candidates_local_map = static_cast<int>(neighbors.size());
    fd.consistency_rejected_local_map = 0;
    bool ok = makeDepth(neighbors, "local_map", feature, fd);

    // 来源 2：当前扫描（局部地图稀疏时兜底）
    if (!ok) {
      neighbors.clear();
      queryNeighbors(sweep_grid, sweep_proj, feature, neighbors);
      fd.candidates_sweep = static_cast<int>(neighbors.size());
      fd.consistency_rejected_sweep = 0;
      ok = makeDepth(neighbors, "sweep", feature, fd);
    }

    // 来源 3：最近 anchor_window 帧内的锚点缓存（不依赖全局地图，gpt §2.2）
    if (!ok && allow_recent_anchors) {
      fd.recent_lookup = 1;
      fd.recent_cache_miss = 0;
      fd.recent_stale = 0;
      fd.recent_out_of_depth = 0;
      auto it = recent_anchors_.find(feature.id);
      if (it == recent_anchors_.end()) {
        fd.recent_cache_miss = 1;
      } else if ((frame_index_ - it->second.frame) >
                 static_cast<long>(options_.anchor_window)) {
        fd.recent_stale = 1;
      } else {
        const Eigen::Vector3d p_c = R_cw * it->second.xyz_world + t_cw;
        if (p_c.z() >= options_.min_depth && p_c.z() <= options_.max_depth) {
          fd.xyz_world = it->second.xyz_world;
          fd.has_normal = it->second.has_normal;
          fd.normal_world = it->second.normal_world;
          fd.has_covariance = it->second.has_covariance;
          fd.covariance_world = it->second.covariance_world;
          fd.depth = p_c.z();
          fd.valid = true;
          fd.source = "recent_anchor";
          fd.anchor_frame = it->second.frame;
          fd.anchor_age_frames = frame_index_ - it->second.frame;
          fd.anchor_exposure_stamp = it->second.exposure_stamp;
          fd.anchor_age_s = std::isfinite(exposure_stamp) &&
                                    std::isfinite(it->second.exposure_stamp)
                                ? exposure_stamp - it->second.exposure_stamp
                                : std::numeric_limits<double>::quiet_NaN();
          ok = true;
        } else {
          fd.recent_out_of_depth = 1;
        }
      }
    }

    if (ok) {
      anchor_ok[static_cast<std::size_t>(i)] = 1;
      anchor_new[static_cast<std::size_t>(i)].xyz_world = fd.xyz_world;
      anchor_new[static_cast<std::size_t>(i)].has_normal = fd.has_normal;
      anchor_new[static_cast<std::size_t>(i)].normal_world = fd.normal_world;
      anchor_new[static_cast<std::size_t>(i)].has_covariance = fd.has_covariance;
      anchor_new[static_cast<std::size_t>(i)].covariance_world = fd.covariance_world;
      anchor_new[static_cast<std::size_t>(i)].frame = frame_index_;
      anchor_new[static_cast<std::size_t>(i)].exposure_stamp = fd.anchor_exposure_stamp;
    }
    results[static_cast<std::size_t>(i)] = fd;
  }
  if (allow_recent_anchors) {
    for (int i = 0; i < nf; ++i) {
      if (anchor_ok[static_cast<std::size_t>(i)] != 0) {
        recent_anchors_[features[static_cast<std::size_t>(i)].id] =
            anchor_new[static_cast<std::size_t>(i)];
      }
    }
  }

  // 清理过期的锚点缓存。
  for (auto it = recent_anchors_.begin(); it != recent_anchors_.end();) {
    if (frame_index_ - it->second.frame > static_cast<long>(options_.anchor_window)) {
      it = recent_anchors_.erase(it);
    } else {
      ++it;
    }
  }

  return results;
}

const LidarDepthAssociation::Options& LidarDepthAssociation::options() const { return options_; }

}  // namespace superlivo_a
