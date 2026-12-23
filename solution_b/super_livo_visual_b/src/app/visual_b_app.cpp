#include "super_livo_visual_b/color_sampling.hpp"
#include "super_livo_visual_b/colored_map_store.hpp"
#include "super_livo_visual_b/image_frontend.hpp"
#include "super_livo_visual_b/online_view_fusion.hpp"
#include "super_livo_visual_b/patch_map_builder.hpp"
#include "super_livo_visual_b/persistent_anchor_store.hpp"
#include "super_livo_visual_b/rotation_refiner.hpp"
#include "super_livo_visual_b/rotation_estimator.hpp"
#include "super_livo_visual_b/visual_diagnostics.hpp"
#include "super_livo_visual_b/voxel_patch_map.hpp"
#include "super_livo_visual_b/voxel_pose_refiner.hpp"
#include "super_livo_visual_b/runtime/color_worker.hpp"
#include "super_livo_visual_b/runtime/exposure_pose_buffer.hpp"
#include "super_livo_visual_b/runtime/visual_commit_policy.hpp"

#include "lio/super_lio.h"
#include "ros/ROSWrapper.h"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using superlivo_b::BodyCameraExtrinsic;
using superlivo_b::BodyPose;
using superlivo_b::CameraIntrinsics;
using superlivo_b::ColoredMapStore;
using superlivo_b::ImageFrame;
using superlivo_b::PhotometricObservation;
using superlivo_b::PatchMapBuildOptions;
using superlivo_b::ObservationSet;
using superlivo_b::OnlineViewFusion;
using superlivo_b::RelativeMotion;
using superlivo_b::ReprojectionObservation;

template <typename T>
T param(rclcpp::Node& node, const std::string& name, const T& fallback) {
  if (node.has_parameter(name)) return node.get_parameter(name).get_value<T>();
  return node.declare_parameter<T>(name, fallback);
}

struct LidarOffsetRepair {
  bool repaired{false};
  std::uint64_t jump_ns{0};
  std::size_t shifted_points{0};
};

struct RuntimeVelocityState {
  bool valid{false};
  double timestamp{0.0};
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v{Eigen::Vector3d::Zero()};
  Eigen::Vector3d pvv_diag{Eigen::Vector3d::Zero()};
};

RuntimeVelocityState readRuntimeVelocityState(LI2Sup::ESKF& eskf,
                                               bool with_covariance) {
  RuntimeVelocityState out;
  const auto state = eskf.GetSysState();
  out.valid = true;
  out.timestamp = state.timestamp;
  out.p = state.p.cast<double>();
  out.v = state.v.cast<double>();
  if (with_covariance) {
    const auto P = eskf.GetCov();
    for (int i = 0; i < 3; ++i) out.pvv_diag[i] = P(i + 6, i + 6);
  }
  return out;
}

RuntimeVelocityState propagationEndState(
    const std::vector<LI2Sup::DynamicState>& states) {
  RuntimeVelocityState out;
  if (states.empty()) return out;
  const auto& s = states.back();
  out.valid = true;
  out.timestamp = s.time;
  out.p = s.p.cast<double>();
  out.v = s.v.cast<double>();
  return out;
}

double distanceNorm(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
  return a.allFinite() && b.allFinite() ? (a - b).norm()
                                        : std::numeric_limits<double>::quiet_NaN();
}

LidarOffsetRepair repairLidarOffsetJump(
    livox_ros_driver2::msg::CustomMsg& msg) {
  LidarOffsetRepair report;
  for (std::size_t i = 1; i < msg.points.size(); ++i) {
    const auto previous = static_cast<std::uint64_t>(msg.points[i - 1].offset_time);
    const auto current = static_cast<std::uint64_t>(msg.points[i].offset_time);
    if (current <= previous || current - previous < 500000000ULL) continue;
    const std::uint64_t jump = current - previous;
    const auto last = static_cast<std::uint64_t>(msg.points.back().offset_time);
    if (last < jump || last - jump > 250000000ULL) continue;
    for (std::size_t j = i; j < msg.points.size(); ++j) {
      auto& offset = msg.points[j].offset_time;
      offset = static_cast<std::uint32_t>(
          static_cast<std::uint64_t>(offset) - jump);
    }
    report.repaired = true;
    report.jump_ns = jump;
    report.shifted_points = msg.points.size() - i;
    return report;
  }
  return report;
}

Eigen::Matrix3d rotationFromRcl(const std::vector<double>& values) {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  if (values.size() == 9) {
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) R(r, c) = values[3 * r + c];
  }
  return R;
}

struct RunOutput {
  std::filesystem::path dir;
  std::ofstream tum;
  std::ofstream frames;
  std::ofstream information;
  std::ofstream information_modalities;
  std::ofstream holdout_frames;
  std::ofstream photometric_sample_stream;
  std::ofstream frontend_queue_stream;
  std::ofstream propagation_stream;
  std::ofstream frame_runtime_stream;
  std::ofstream track_stream;
  std::ofstream rot_refined_stream;
  bool rot_refined_enabled{false};
  std::ofstream body_index;
  std::filesystem::path body_dir;
  bool record_body_xyz{false};
  std::uint64_t body_scans{0};
  std::uint64_t body_points{0};
  bool body_record_ok{true};
  bool information_enabled{false};
  std::uint64_t propagation_rows{0};
  std::mutex mutex;
  std::uint64_t pose_rows{0};
  std::uint64_t dense_scans{0};
  std::uint64_t dense_points{0};
  std::uint64_t colored_points{0};
  std::uint64_t scans_with_color{0};
  std::uint64_t color_projection_valid{0};
  std::uint64_t color_occlusion_rejected{0};
  std::uint64_t color_depth_edge_rejected{0};
  std::uint64_t photometric_candidates{0};
  std::uint64_t photometric_accepted{0};
  std::uint64_t photometric_rejected{0};
  std::uint64_t photometric_budget_skipped{0};
  std::uint64_t photometric_samples{0};
  std::uint64_t map_build_candidates{0};
  std::uint64_t map_build_added{0};
  std::uint64_t visual_map_size{0};
  bool holdout_enabled{false};
  std::uint64_t holdout_modulus{0};
  std::uint64_t holdout_remainder{0};
  bool color_bilinear_{false};
  bool color_occlusion_{true};
  double color_depth_tolerance_{0.10};
  double color_depth_edge_threshold_m_{0.50};
  bool color_multi_view_{false};
  int color_max_views_{3};
  int color_min_views_{2};
  bool color_time_select_{false};
  double color_view_max_age_s_{0.5};
  bool color_fill_uncolored_{false};
  double color_fill_radius_m_{0.03};
  double color_fill_grid_m_{0.005};
  int color_fill_neighbors_{4};
  std::uint64_t color_fill_filled{0};
  std::uint64_t color_fill_remaining_uncolored{0};
  std::uint64_t color_fill_colored_before{0};
  bool color_texel_consensus_{false};
  double color_texel_size_m_{0.018};
  double color_texel_normal_bin_m_{0.16};
  int color_texel_max_source_points_{64};
  double color_texel_trim_fraction_{0.16};
  bool color_texel_adaptive_cap_{true};
  int color_texel_min_source_points_{16};
  double color_texel_adaptive_target_{600.0};
  int color_texel_effective_max_source_points_{0};
  bool color_texel_consensus_ran{false};
  std::uint64_t color_texel_groups{0};
  std::uint64_t color_texel_dense_skipped_groups{0};
  std::uint64_t color_texel_dense_skipped_points{0};
  std::uint64_t color_texel_valid_points{0};
  std::uint64_t color_texel_source_points{0};
  std::uint64_t color_texel_recolored_points{0};
  std::uint64_t color_texel_uncolored_filled{0};
  std::uint64_t color_texel_skipped_overflow{0};
  Eigen::Vector3d color_texel_normal_{0.0, 0.0, 1.0};
  Eigen::Vector3d color_texel_e1_{1.0, 0.0, 0.0};
  Eigen::Vector3d color_texel_e2_{0.0, 1.0, 0.0};
  bool color_surfel_enhance_{false};
  double color_surfel_cell_m_{0.006};
  double color_surfel_blur_sigma_m_{0.006};
  double color_surfel_blur_radius_mult_{2.0};
  double color_surfel_sharpen_amount_{0.0};
  double color_surfel_saturation_{1.0};
  bool color_surfel_ran{false};
  std::uint64_t color_surfel_total_cells{0};
  std::uint64_t color_surfel_cells{0};
  std::uint64_t color_surfel_uncolored_cells_skipped{0};
  std::uint64_t color_surfel_neighbor_offsets{0};
  std::uint64_t color_surfel_points_recolored{0};
  std::uint64_t color_surfel_uncolored_filled{0};
  std::uint64_t color_surfel_skipped_overflow{0};
  pcl::PointCloud<pcl::PointXYZRGBA> world_cloud;

  // 离线颜色补全：仅对 alpha==0 的未着色点，在 color_fill_radius_m 内取最近的
  // color_fill_neighbors 个已着色点（原始已着色点，不聚合、不改坐标），按距离
  // 高斯加权插值出 RGB（sigma=radius/2）并置 alpha=255；半径内无已着色点则保持
  // 未着色。不改变点数、坐标、顺序，不做体素降采样/空间去重。
  void fillUncoloredColors() {
    color_fill_filled = 0;
    color_fill_remaining_uncolored = 0;
    color_fill_colored_before = colored_points;
    if (!color_fill_uncolored_ || world_cloud.empty()) return;
    const double radius = std::max(0.0, color_fill_radius_m_);
    if (radius <= 0.0) return;
    const double radius2 = static_cast<double>(
        static_cast<float>(radius * radius));
    auto& pts = world_cloud.points;
    std::uint64_t colored_n = 0;
    for (const auto& p : pts) {
      if (p.a != 0) ++colored_n;
    }
    if (colored_n == 0) {
      color_fill_remaining_uncolored = pts.size();
      return;
    }
    auto donors = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    donors->points.resize(static_cast<std::size_t>(colored_n));
    donors->width = static_cast<std::uint32_t>(colored_n);
    donors->height = 1;
    donors->is_dense = true;
    std::vector<std::array<std::uint8_t, 3>> donor_rgb(
        static_cast<std::size_t>(colored_n));
    std::size_t k = 0;
    for (const auto& p : pts) {
      if (p.a == 0) continue;
      auto& q = donors->points[k];
      q.x = p.x;
      q.y = p.y;
      q.z = p.z;
      donor_rgb[k] = {p.r, p.g, p.b};
      ++k;
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(donors);
    const std::size_t npts = pts.size();
    const int neighbors =
        std::max(1, std::min(16, color_fill_neighbors_));
    const double sigma = std::max(radius * 0.5, 1e-6);
    const double inv2s2 = 1.0 / (2.0 * sigma * sigma);
    const unsigned hw = std::max(
        1u, std::min(8u, static_cast<unsigned>(
                             std::thread::hardware_concurrency() ?
                             std::thread::hardware_concurrency() : 1u)));
    std::vector<std::uint64_t> filled_t(hw, 0);
    std::vector<std::uint64_t> remain_t(hw, 0);
    std::vector<std::thread> workers;
    workers.reserve(hw);
    for (unsigned t = 0; t < hw; ++t) {
      const std::size_t begin = npts * t / hw;
      const std::size_t end = npts * (t + 1) / hw;
      workers.emplace_back([&, t, begin, end]() {
        std::uint64_t filled = 0;
        std::uint64_t remain = 0;
        std::vector<int> nn_idx(static_cast<std::size_t>(neighbors));
        std::vector<float> nn_d2(static_cast<std::size_t>(neighbors));
        for (std::size_t i = begin; i < end; ++i) {
          auto& p = pts[i];
          if (p.a != 0) continue;
          pcl::PointXYZ query(p.x, p.y, p.z);
          const int found =
              tree.nearestKSearch(query, neighbors, nn_idx, nn_d2);
          if (found <= 0 || static_cast<double>(nn_d2[0]) > radius2) {
            ++remain;
            continue;
          }
          double wr = 0.0, wg = 0.0, wb = 0.0, wsum = 0.0;
          int used = 0;
          for (int j = 0; j < found; ++j) {
            const double d2 = static_cast<double>(nn_d2[static_cast<std::size_t>(j)]);
            if (d2 > radius2) continue;
            const double w = std::exp(-d2 * inv2s2);
            const auto& c =
                donor_rgb[static_cast<std::size_t>(nn_idx[static_cast<std::size_t>(j)])];
            wr += w * c[0];
            wg += w * c[1];
            wb += w * c[2];
            wsum += w;
            ++used;
          }
          if (used == 0 || wsum <= 0.0) {
            ++remain;
            continue;
          }
          const double inv = 1.0 / wsum;
          p.r = static_cast<std::uint8_t>(
              std::clamp(std::lround(wr * inv), 0L, 255L));
          p.g = static_cast<std::uint8_t>(
              std::clamp(std::lround(wg * inv), 0L, 255L));
          p.b = static_cast<std::uint8_t>(
              std::clamp(std::lround(wb * inv), 0L, 255L));
          p.a = 255;
          ++filled;
        }
        filled_t[t] = filled;
        remain_t[t] = remain;
      });
    }
    for (auto& w : workers) w.join();
    for (unsigned t = 0; t < hw; ++t) {
      color_fill_filled += filled_t[t];
      color_fill_remaining_uncolored += remain_t[t];
    }
    colored_points += color_fill_filled;
  }

  // 仅颜色后处理：按全局 PCA 最小方差方向构建局部各向异性 texel 网格，
  // 在每个 texel 内对已着色点 RGB 逐通道取对称截尾均值（trim<=0 时退化为中值），
  // 并把该颜色写回组内所有点（包括同组未着色点，置 alpha=255）。
  // 不删除/合并/降采样任何点，不改变点数、xyz 或点序；也不做空间去重。仅修改颜色通道。
  void refineColorsTexelConsensus() {
    color_texel_consensus_ran = false;
    color_texel_effective_max_source_points_ = 0;
    color_texel_groups = 0;
    color_texel_dense_skipped_groups = 0;
    color_texel_dense_skipped_points = 0;
    color_texel_valid_points = 0;
    color_texel_source_points = 0;
    color_texel_recolored_points = 0;
    color_texel_uncolored_filled = 0;
    color_texel_skipped_overflow = 0;
    if (!color_texel_consensus_ || world_cloud.empty()) return;
    const double texel = color_texel_size_m_;
    const double normal_bin = color_texel_normal_bin_m_;
    if (!(texel > 0.0) || !(normal_bin > 0.0)) return;
    auto& pts = world_cloud.points;
    const std::size_t npts = pts.size();
    if (npts < 2) return;

    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& p : pts) {
      mean += Eigen::Vector3d(p.x, p.y, p.z);
    }
    mean /= static_cast<double>(npts);
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& p : pts) {
      const Eigen::Vector3d d =
          Eigen::Vector3d(p.x, p.y, p.z) - mean;
      cov.noalias() += d * d.transpose();
    }
    cov /= static_cast<double>(npts);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    if (eig.info() != Eigen::Success) return;
    Eigen::Vector3d n = eig.eigenvectors().col(0).normalized();
    if (!n.allFinite()) return;
    int max_abs = 0;
    for (int i = 1; i < 3; ++i) {
      if (std::abs(n[i]) > std::abs(n[max_abs])) max_abs = i;
    }
    if (n[max_abs] < 0.0) n = -n;
    int wa = 0;
    for (int i = 1; i < 3; ++i) {
      if (std::abs(n[i]) < std::abs(n[wa])) wa = i;
    }
    Eigen::Vector3d axis = Eigen::Vector3d::Zero();
    axis[wa] = 1.0;
    Eigen::Vector3d e1 = axis - n * n.dot(axis);
    const double e1n = e1.norm();
    if (!(e1n > 1e-9)) return;
    e1 /= e1n;
    Eigen::Vector3d e2 = n.cross(e1);
    const double e2n = e2.norm();
    if (!(e2n > 1e-9)) return;
    e2 /= e2n;
    if (e2.z() < 0.0) e2 = -e2;
    color_texel_normal_ = n;
    color_texel_e1_ = e1;
    color_texel_e2_ = e2;
    color_texel_consensus_ran = true;

    constexpr std::int64_t kOffset = 1LL << 20;
    constexpr std::int64_t kMaxBin = (1LL << 21);
    std::vector<std::pair<std::uint64_t, std::uint32_t>> entries;
    entries.reserve(npts);
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < npts; ++i) {
      const auto& p = pts[i];
      const Eigen::Vector3d q = Eigen::Vector3d(p.x, p.y, p.z) - origin;
      const double fu = q.dot(e1) / texel;
      const double fv = q.dot(e2) / texel;
      const double fw = q.dot(n) / normal_bin;
      if (!std::isfinite(fu) || !std::isfinite(fv) || !std::isfinite(fw)) {
        ++color_texel_skipped_overflow;
        continue;
      }
      const std::int64_t ub =
          static_cast<std::int64_t>(std::floor(fu)) + kOffset;
      const std::int64_t vb =
          static_cast<std::int64_t>(std::floor(fv)) + kOffset;
      const std::int64_t wb =
          static_cast<std::int64_t>(std::floor(fw)) + kOffset;
      if (ub < 0 || ub >= kMaxBin || vb < 0 || vb >= kMaxBin ||
          wb < 0 || wb >= kMaxBin) {
        ++color_texel_skipped_overflow;
        continue;
      }
      const std::uint64_t key =
          (static_cast<std::uint64_t>(ub) << 42) |
          (static_cast<std::uint64_t>(vb) << 21) |
          static_cast<std::uint64_t>(wb);
      entries.emplace_back(key, static_cast<std::uint32_t>(i));
    }
    if (entries.empty()) return;
    std::sort(entries.begin(), entries.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    // 密度自适应门控阈值：按全量点云的平均每 texel 点数调整源观测上限，
    // 使不同点云密度下保护细文字的收益保持一致（密集点云自动收紧上限）。
    int effective_max_source = color_texel_max_source_points_;
    if (color_texel_adaptive_cap_) {
      std::uint64_t total_groups = 0;
      for (std::size_t k = 0; k < entries.size();) {
        const std::uint64_t key = entries[k].first;
        ++total_groups;
        do {
          ++k;
        } while (k < entries.size() && entries[k].first == key);
      }
      if (total_groups > 0 && color_texel_adaptive_target_ > 0.0) {
        const double mean_occ = static_cast<double>(entries.size()) /
                                static_cast<double>(total_groups);
        if (std::isfinite(mean_occ) && mean_occ > 0.0) {
          const int lo = std::max(1, color_texel_min_source_points_);
          const int hi = std::max(lo, color_texel_max_source_points_);
          const long long adaptive =
              std::llround(color_texel_adaptive_target_ / mean_occ);
          effective_max_source =
              static_cast<int>(std::clamp<long long>(adaptive, lo, hi));
        }
      }
    }
    color_texel_effective_max_source_points_ = effective_max_source;
    const bool use_trim =
        std::isfinite(color_texel_trim_fraction_) &&
        color_texel_trim_fraction_ > 0.0;
    const double trim_fraction = use_trim ? color_texel_trim_fraction_ : 0.0;
    auto median_or_trimmed_channel =
        [&](const std::array<std::uint32_t, 256>& h,
            std::uint32_t n) -> std::uint8_t {
      if (!use_trim) {
        const std::uint32_t lo_rank = (n - 1) / 2;
        const std::uint32_t hi_rank = n / 2;
        std::uint32_t acc = 0;
        int lo_v = -1;
        int hi_v = 0;
        for (int v = 0; v < 256; ++v) {
          acc += h[v];
          if (lo_v < 0 && acc > lo_rank) lo_v = v;
          if (acc > hi_rank) {
            hi_v = v;
            break;
          }
        }
        if (lo_v < 0) lo_v = hi_v;
        return static_cast<std::uint8_t>((lo_v + hi_v + 1) / 2);
      }
      std::uint32_t trim = static_cast<std::uint32_t>(
          std::floor(static_cast<double>(n) * trim_fraction));
      if (2 * trim >= n) {
        const std::uint32_t lo_rank = (n - 1) / 2;
        const std::uint32_t hi_rank = n / 2;
        std::uint32_t acc = 0;
        int lo_v = -1;
        int hi_v = 0;
        for (int v = 0; v < 256; ++v) {
          acc += h[v];
          if (lo_v < 0 && acc > lo_rank) lo_v = v;
          if (acc > hi_rank) {
            hi_v = v;
            break;
          }
        }
        if (lo_v < 0) lo_v = hi_v;
        return static_cast<std::uint8_t>((lo_v + hi_v + 1) / 2);
      }
      const std::uint32_t hi_rank = n - trim;
      std::uint32_t idx = 0;
      std::uint64_t sum = 0;
      for (int v = 0; v < 256; ++v) {
        const std::uint32_t seg_lo = idx;
        const std::uint32_t seg_hi = idx + h[v];
        idx = seg_hi;
        const std::uint32_t take_lo = std::max(seg_lo, trim);
        const std::uint32_t take_hi = std::min(seg_hi, hi_rank);
        if (take_hi > take_lo) {
          sum += static_cast<std::uint64_t>(v) *
                 static_cast<std::uint64_t>(take_hi - take_lo);
        }
      }
      const std::uint64_t cnt = n - 2 * trim;
      return static_cast<std::uint8_t>((sum + cnt / 2) / cnt);
    };
    std::array<std::array<std::uint32_t, 256>, 3> hist;
    std::size_t pos = 0;
    while (pos < entries.size()) {
      std::size_t end = pos + 1;
      while (end < entries.size() &&
             entries[end].first == entries[pos].first) {
        ++end;
      }
      for (auto& h : hist) h.fill(0);
      std::uint32_t source_n = 0;
      for (std::size_t k = pos; k < end; ++k) {
        const auto& p = pts[entries[k].second];
        if (p.a == 0) continue;
        ++hist[0][p.r];
        ++hist[1][p.g];
        ++hist[2][p.b];
        ++source_n;
      }
      ++color_texel_groups;
      color_texel_valid_points += static_cast<std::uint64_t>(end - pos);
      color_texel_source_points += source_n;
      // 密度自适应门控：源观测数超过有效上限的致密 texel 不做颜色覆盖，
      // 避免细文字等高频颜色被截尾均值抹平；保留其原始/fill 颜色。
      if (static_cast<int>(source_n) > effective_max_source) {
        ++color_texel_dense_skipped_groups;
        color_texel_dense_skipped_points +=
            static_cast<std::uint64_t>(end - pos);
        pos = end;
        continue;
      }
      if (source_n > 0) {
        const std::uint8_t mr =
            median_or_trimmed_channel(hist[0], source_n);
        const std::uint8_t mg =
            median_or_trimmed_channel(hist[1], source_n);
        const std::uint8_t mb =
            median_or_trimmed_channel(hist[2], source_n);
        for (std::size_t k = pos; k < end; ++k) {
          auto& p = pts[entries[k].second];
          p.r = mr;
          p.g = mg;
          p.b = mb;
          if (p.a == 0) {
            p.a = 255;
            ++color_texel_uncolored_filled;
          }
          ++color_texel_recolored_points;
        }
      }
      pos = end;
    }
    colored_points += color_texel_uncolored_filled;
  }

  // 离线 3D 颜色场重建 + 局部对比/饱和度增强（仅颜色后处理）：
  // 将全量点按轴对齐立方网格（默认 6 mm）组织为颜色场单元，单元只用于
  // 估计局部颜色，不合并/移动/删除任何点；单元 RGB = 组内已着色点均值。
  // 以 3D 高斯核（sigma，截断半径=radius_mult*sigma）对邻域单元均值加权
  // 模糊，每单元 out = base + sharpen*(base - blur)，再按亮度
  // lum=0.299R+0.587G+0.114B 做饱和度放大，最后写回该单元全部原始点 RGB
  // 并置 alpha=255；全未着色单元保持原样。点数、xyz、点序完全不变；不做
  // 体素降采样、点合并或空间去重，仅修改颜色通道。
  void enhanceColorsSurfelField() {
    color_surfel_ran = false;
    color_surfel_total_cells = 0;
    color_surfel_cells = 0;
    color_surfel_uncolored_cells_skipped = 0;
    color_surfel_neighbor_offsets = 0;
    color_surfel_points_recolored = 0;
    color_surfel_uncolored_filled = 0;
    color_surfel_skipped_overflow = 0;
    if (!color_surfel_enhance_ || world_cloud.empty()) return;
    const double h = color_surfel_cell_m_;
    const double sigma = color_surfel_blur_sigma_m_;
    const double radius_mult = color_surfel_blur_radius_mult_;
    const double sharpen = color_surfel_sharpen_amount_;
    const double saturation = color_surfel_saturation_;
    if (!(h > 0.0) || !(sigma > 0.0) || !(radius_mult > 0.0)) return;
    if (!std::isfinite(sharpen) || !std::isfinite(saturation) ||
        saturation < 0.0) {
      return;
    }
    auto& pts = world_cloud.points;
    const std::size_t npts = pts.size();
    constexpr std::int64_t kOffset = 1LL << 20;
    constexpr std::int64_t kMinQ = -kOffset;
    constexpr std::int64_t kMaxQ = kOffset - 1;
    constexpr std::uint64_t kMask21 = (1ULL << 21) - 1ULL;
    struct Entry {
      std::uint64_t key;
      std::uint32_t idx;
    };
    std::vector<Entry> entries;
    entries.reserve(npts);
    for (std::size_t i = 0; i < npts; ++i) {
      const auto& p = pts[i];
      const double fx = static_cast<double>(p.x) / h;
      const double fy = static_cast<double>(p.y) / h;
      const double fz = static_cast<double>(p.z) / h;
      if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        ++color_surfel_skipped_overflow;
        continue;
      }
      const double qxf = std::floor(fx);
      const double qyf = std::floor(fy);
      const double qzf = std::floor(fz);
      if (qxf < static_cast<double>(kMinQ) ||
          qxf > static_cast<double>(kMaxQ) ||
          qyf < static_cast<double>(kMinQ) ||
          qyf > static_cast<double>(kMaxQ) ||
          qzf < static_cast<double>(kMinQ) ||
          qzf > static_cast<double>(kMaxQ)) {
        ++color_surfel_skipped_overflow;
        continue;
      }
      const std::uint64_t qx =
          static_cast<std::uint64_t>(static_cast<std::int64_t>(qxf) + kOffset);
      const std::uint64_t qy =
          static_cast<std::uint64_t>(static_cast<std::int64_t>(qyf) + kOffset);
      const std::uint64_t qz =
          static_cast<std::uint64_t>(static_cast<std::int64_t>(qzf) + kOffset);
      const std::uint64_t key = (qx << 42) | (qy << 21) | qz;
      entries.push_back({key, static_cast<std::uint32_t>(i)});
    }
    if (entries.empty()) return;
    std::sort(entries.begin(), entries.end(),
              [](const Entry& a, const Entry& b) { return a.key < b.key; });
    struct CellInfo {
      std::uint64_t key;
      std::uint32_t begin;
      std::uint32_t end;
      float mean[3];
      std::uint8_t out[3];
    };
    // 第一遍：统计含已着色点的单元数量，避免 vector 扩容造成内存峰值。
    std::size_t colored_cells = 0;
    std::size_t total_groups = 0;
    for (std::size_t pos = 0; pos < entries.size();) {
      const std::uint64_t key = entries[pos].key;
      std::size_t end = pos + 1;
      bool has_color = false;
      for (; end < entries.size() && entries[end].key == key; ++end) {
        has_color = has_color || (pts[entries[end].idx].a != 0);
      }
      has_color = has_color || (pts[entries[pos].idx].a != 0);
      ++total_groups;
      if (has_color) ++colored_cells;
      pos = end;
    }
    color_surfel_total_cells = total_groups;
    color_surfel_uncolored_cells_skipped = total_groups - colored_cells;
    if (colored_cells == 0) {
      color_surfel_ran = true;
      return;
    }
    std::vector<CellInfo> cells;
    cells.reserve(colored_cells);
    for (std::size_t pos = 0; pos < entries.size();) {
      const std::uint64_t key = entries[pos].key;
      std::size_t end = pos + 1;
      while (end < entries.size() && entries[end].key == key) ++end;
      double sr = 0.0, sg = 0.0, sb = 0.0;
      std::uint64_t cnt = 0;
      for (std::size_t k = pos; k < end; ++k) {
        const auto& p = pts[entries[k].idx];
        if (p.a == 0) continue;
        sr += p.r;
        sg += p.g;
        sb += p.b;
        ++cnt;
      }
      if (cnt > 0) {
        CellInfo c;
        c.key = key;
        c.begin = static_cast<std::uint32_t>(pos);
        c.end = static_cast<std::uint32_t>(end);
        c.mean[0] = static_cast<float>(sr / static_cast<double>(cnt));
        c.mean[1] = static_cast<float>(sg / static_cast<double>(cnt));
        c.mean[2] = static_cast<float>(sb / static_cast<double>(cnt));
        c.out[0] = c.out[1] = c.out[2] = 0;
        cells.push_back(c);
      }
      pos = end;
    }
    const std::size_t ncell = cells.size();
    auto mix64 = [](std::uint64_t x) -> std::uint64_t {
      x += 0x9e3779b97f4a7c15ULL;
      x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
      x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
      return x ^ (x >> 31);
    };
    constexpr std::uint32_t kEmpty = 0xFFFFFFFFu;
    std::size_t cap = 16;
    while (cap < ncell * 2) cap <<= 1;
    std::vector<std::uint32_t> table(cap, kEmpty);
    const std::size_t cap_mask = cap - 1;
    for (std::size_t i = 0; i < ncell; ++i) {
      std::size_t slot = static_cast<std::size_t>(mix64(cells[i].key)) & cap_mask;
      while (table[slot] != kEmpty) slot = (slot + 1) & cap_mask;
      table[slot] = static_cast<std::uint32_t>(i);
    }
    auto lookup = [&](std::uint64_t key) -> std::uint32_t {
      std::size_t slot = static_cast<std::size_t>(mix64(key)) & cap_mask;
      while (true) {
        const std::uint32_t v = table[slot];
        if (v == kEmpty) return kEmpty;
        if (cells[v].key == key) return v;
        slot = (slot + 1) & cap_mask;
      }
    };
    const double radius = radius_mult * sigma;
    const int nmax = static_cast<int>(std::ceil(radius / h));
    if (nmax < 0 || nmax > 256) return;
    struct Offset {
      int dx;
      int dy;
      int dz;
      float w;
    };
    std::vector<Offset> offsets;
    const double inv2s2 = 1.0 / (2.0 * sigma * sigma);
    const double radius2 = radius * radius;
    for (int dx = -nmax; dx <= nmax; ++dx) {
      for (int dy = -nmax; dy <= nmax; ++dy) {
        for (int dz = -nmax; dz <= nmax; ++dz) {
          const double ddx = dx * h, ddy = dy * h, ddz = dz * h;
          const double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
          if (d2 <= radius2 + 1e-12) {
            offsets.push_back(
                {dx, dy, dz, static_cast<float>(std::exp(-d2 * inv2s2))});
          }
        }
      }
    }
    color_surfel_neighbor_offsets = offsets.size();
    const unsigned hw = std::max(
        1u, std::min(8u, static_cast<unsigned>(
                             std::thread::hardware_concurrency()
                                 ? std::thread::hardware_concurrency()
                                 : 1u)));
    const unsigned workers_n = ncell < 200000 ? 1u : hw;
    std::vector<std::thread> workers;
    workers.reserve(workers_n);
    for (unsigned t = 0; t < workers_n; ++t) {
      const std::size_t begin = ncell * t / workers_n;
      const std::size_t end = ncell * (t + 1) / workers_n;
      workers.emplace_back([&, begin, end]() {
        for (std::size_t i = begin; i < end; ++i) {
          auto& c = cells[i];
          const std::int64_t qx =
              static_cast<std::int64_t>((c.key >> 42) & kMask21);
          const std::int64_t qy =
              static_cast<std::int64_t>((c.key >> 21) & kMask21);
          const std::int64_t qz = static_cast<std::int64_t>(c.key & kMask21);
          double acc[3] = {0.0, 0.0, 0.0};
          double ws = 0.0;
          for (const auto& o : offsets) {
            const std::int64_t nx = qx + o.dx;
            const std::int64_t ny = qy + o.dy;
            const std::int64_t nz = qz + o.dz;
            if (nx < 0 || nx > kMaxQ - kMinQ || ny < 0 ||
                ny > kMaxQ - kMinQ || nz < 0 || nz > kMaxQ - kMinQ) {
              continue;
            }
            const std::uint64_t nkey =
                (static_cast<std::uint64_t>(nx) << 42) |
                (static_cast<std::uint64_t>(ny) << 21) |
                static_cast<std::uint64_t>(nz);
            const std::uint32_t ni = lookup(nkey);
            if (ni == kEmpty) continue;
            const auto& m = cells[ni].mean;
            const double w = static_cast<double>(o.w);
            acc[0] += w * m[0];
            acc[1] += w * m[1];
            acc[2] += w * m[2];
            ws += w;
          }
          float blur[3];
          if (ws > 1e-12) {
            blur[0] = static_cast<float>(acc[0] / ws);
            blur[1] = static_cast<float>(acc[1] / ws);
            blur[2] = static_cast<float>(acc[2] / ws);
          } else {
            blur[0] = c.mean[0];
            blur[1] = c.mean[1];
            blur[2] = c.mean[2];
          }
          float base[3];
          float out[3];
          for (int ch = 0; ch < 3; ++ch) {
            const float rounded = std::floor(c.mean[ch] + 0.5f);
            base[ch] = std::clamp(rounded, 0.0f, 255.0f);
            out[ch] = base[ch] + static_cast<float>(sharpen) *
                                     (base[ch] - blur[ch]);
          }
          const float lum = 0.299f * out[0] + 0.587f * out[1] +
                            0.114f * out[2];
          const float sat = static_cast<float>(saturation);
          for (int ch = 0; ch < 3; ++ch) {
            const float v = lum + sat * (out[ch] - lum);
            const float rounded = std::floor(v + 0.5f);
            c.out[ch] = static_cast<std::uint8_t>(
                std::clamp(rounded, 0.0f, 255.0f));
          }
        }
      });
    }
    for (auto& w : workers) w.join();
    for (const auto& c : cells) {
      for (std::uint32_t k = c.begin; k < c.end; ++k) {
        auto& p = pts[entries[k].idx];
        p.r = c.out[0];
        p.g = c.out[1];
        p.b = c.out[2];
        if (p.a == 0) {
          p.a = 255;
          ++color_surfel_uncolored_filled;
        }
        ++color_surfel_points_recolored;
      }
    }
    color_surfel_cells = ncell;
    colored_points += color_surfel_uncolored_filled;
    color_surfel_ran = true;
  }

  struct ColorContext {
    std::uint64_t image_id{0};
    cv::Mat rgb;
    BodyPose source;
    BodyCameraExtrinsic extrinsic;
    CameraIntrinsics intrinsics;
    bool has_pose_delta{false};
    Eigen::Matrix3d R_delta{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d t_delta{Eigen::Vector3d::Zero()};
  };
  std::map<double, ColorContext> color_contexts;

  bool open(const std::string& output_dir, bool enable_information,
            bool enable_body_xyz, bool enable_frontend_queue,
            bool enable_propagation, bool enable_frame_runtime,
            bool enable_tracks, bool enable_photometric_samples,
            std::string& error) {
    dir = output_dir;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
      error = ec.message();
      return false;
    }
    tum.open(dir / "lio.tum", std::ios::out | std::ios::trunc);
    frames.open(dir / "runtime_frames.csv", std::ios::out | std::ios::trunc);
    if (!tum.is_open() || !frames.is_open()) {
      error = "cannot open TUM/runtime CSV";
      return false;
    }
    holdout_frames.open(dir / "photometric_holdout_frames.csv",
                        std::ios::out | std::ios::trunc);
    if (!holdout_frames.is_open()) {
      error = "cannot open photometric holdout frame CSV";
      return false;
    }
    record_body_xyz = enable_body_xyz;
    if (record_body_xyz) {
      body_dir = dir / "body_xyz";
      std::filesystem::create_directories(body_dir, ec);
      if (ec) {
        error = "create body_xyz: " + ec.message();
        return false;
      }
      body_index.open(dir / "body_scans.csv", std::ios::out | std::ios::trunc);
      if (!body_index.is_open()) {
        error = "cannot open body_scans.csv";
        return false;
      }
      body_index << std::setprecision(17)
                 << "scan,stamp,n_points,file,old_host_R_colmajor,"
                    "old_host_p,coordinate_semantics\n";
    }
    if (enable_photometric_samples) {
      photometric_sample_stream.open(dir / "photometric_sample_audit.csv",
                                     std::ios::out | std::ios::trunc);
      if (!photometric_sample_stream.is_open()) {
        error = "cannot open photometric sample audit CSV";
        return false;
      }
      photometric_sample_stream << std::setprecision(17)
          << "frame,image_id,scope,patch_index,sample_index,observation_index,"
             "anchor_id,source_frame,map_epoch,p_w_x,p_w_y,p_w_z,offset_u,"
             "offset_v,reference,stage,center_valid,valid,rejection_reason,"
             "u,v,depth,current,residual,after_state,run_applied,run_accepted,"
             "run_rolled_back\n";
    }
    holdout_frames << std::setprecision(17)
                   << "frame,image_id,applied,accepted,rolled_back,reason,"
                      "map_items,train_candidates,train_accepted,"
                      "train_rejected,train_budget_skipped,"
                      "holdout_candidates,before_valid,after_valid,paired,"
                      "improved,worsened,unchanged,before_invalid,after_invalid,"
                      "source_frames,paired_source_frames,before_sse,after_sse,"
                      "before_weighted_cost,after_weighted_cost,"
                      "before_valid_sse,after_valid_sse,exposure_gain,"
                      "exposure_bias,initial_total_cost,final_total_cost,"
                      "candidate_total_cost,final_cost_at_restored_state\n";
    information_enabled = enable_information;
    if (information_enabled) {
      information.open(dir / "information_frames.csv",
                       std::ios::out | std::ios::trunc);
      if (!information.is_open()) {
        error = "cannot open information_frames.csv";
        return false;
      }
      information << std::setprecision(17)
                  << "frame,stamp,image_id,valid,lidar_points,lidar_flags,"
                     "host_R_colmajor,host_p,P18_colmajor,"
                     "Lambda_L6_colmajor,Lambda_V6_colmajor,"
                     "Lambda_L_last_iteration6_colmajor\n";
      information_modalities.open(dir / "information_modalities.csv",
                                  std::ios::out | std::ios::trunc);
      if (!information_modalities.is_open()) {
        error = "cannot open information_modalities.csv";
        return false;
      }
      information_modalities << std::setprecision(17)
                             << "frame,lio_frame,image_id,stamp,computed,"
                                "pose_layout,length_scale_m,"
                                "Lambda_V_geom6_colmajor,"
                                "Lambda_V_photo6_colmajor,"
                                "Lambda_V6_colmajor\n";
    }
    if (enable_frontend_queue) {
      frontend_queue_stream.open(dir / "frontend_queue.csv",
                                 std::ios::out | std::ios::trunc);
      if (!frontend_queue_stream.is_open()) {
        error = "cannot open frontend queue CSV";
        return false;
      }
      frontend_queue_stream << std::setprecision(17)
          << "frame,stamp,image_id,pushed,dropped_overflow,latest_calls,"
             "selected,no_eligible,age_rejected,future_candidates_skipped,"
             "empty_rejected,queue_wait_s,header_age_s,exposure_age_s,"
             "images_received,latest_received_header\n";
    }
    if (enable_propagation) {
      propagation_stream.open(dir / "propagation_states.csv",
                              std::ios::out | std::ios::trunc);
      if (!propagation_stream.is_open()) {
        error = "cannot open propagation states CSV";
        return false;
      }
      propagation_stream << std::setprecision(17)
          << "frame,image_id,host_stamp,image_exposure_stamp,queried_stamp,"
             "query_error_s,reason,state_index,state_time,scan_start,scan_end,"
             "R_colmajor,p,v,w,a\n";
    }
    if (enable_frame_runtime) {
      frame_runtime_stream.open(dir / "frame_runtime.csv",
                                std::ios::out | std::ios::trunc);
      if (!frame_runtime_stream.is_open()) {
        error = "cannot open frame runtime CSV";
        return false;
      }
      frame_runtime_stream << std::setprecision(17)
          << "frame,stamp,scan_start,scan_end,scan_dt,image_id,claimed,"
             "claim_wait_s,selected_queue_wait_s,header_age_s,exposure_age_s,"
             "v_prop,p_prop,v_pre,p_pre,pvv_pre,v_post,p_post,pvv_post,"
             "dv_lio_mps,dv_visual_mps,v_pre_norm,v_post_norm,result_reason\n";
    }
    if (enable_tracks) {
      track_stream.open(dir / "track_observations.csv",
                        std::ios::out | std::ios::trunc);
      if (!track_stream.is_open()) {
        error = "cannot open track observations CSV";
        return false;
      }
      track_stream << std::setprecision(17)
          << "frame,image_id,image_exposure_stamp,track_id,anchor_id,"
             "u,v,quality,host_stamp,source_stamp,map_epoch,matched,p_w\n";
    }
    tum << "# timestamp tx ty tz qx qy qz qw\n" << std::setprecision(17);
    frames << std::setprecision(17)
           << "frame,stamp,map_epoch,mode,image_id,image_age_s,source_stamp,"
              "source_query_error_s,tracked,observations,valid_projections,"
              "nis_rejected,pose_rank,applied,accepted,"
              "images_received,latest_received_header,"
              "reason,position_delta_m,rotation_delta_deg,cost_before,cost_after\n";
    return true;
  }

  std::uint64_t poseCount() {
    std::lock_guard<std::mutex> lock(mutex);
    return pose_rows;
  }

  void writePose(const LI2Sup::NavState& state) {
    std::lock_guard<std::mutex> lock(mutex);
    const Eigen::Quaterniond q(state.R.R_.cast<double>());
    tum << state.timestamp << ' ' << state.p.x() << ' ' << state.p.y() << ' '
        << state.p.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' '
        << q.w() << '\n';
    tum.flush();
    ++pose_rows;
  }

  void writeRotRefined(double stamp, const Eigen::Matrix3d& R_wb,
                       const Eigen::Vector3d& p_wb) {
    if (!rot_refined_enabled || !rot_refined_stream.is_open()) return;
    std::lock_guard<std::mutex> lock(mutex);
    const Eigen::Quaterniond q(R_wb);
    rot_refined_stream << std::setprecision(17) << stamp << ' ' << p_wb.x()
                       << ' ' << p_wb.y() << ' ' << p_wb.z() << ' ' << q.x()
                       << ' ' << q.y() << ' ' << q.z() << ' ' << q.w()
                       << '\n';
  }

  void writeFrame(int frame, double stamp, std::uint64_t epoch,
                  const std::string& mode, std::uint64_t image_id,
                  double image_age, double source_stamp, double source_error,
                  int tracked, const superlivo_b::VisualUpdateResult& result,
                  const std::string& reason, std::uint64_t images_received = 0,
                  double latest_received_header = 0.0,
                  const superlivo_b::ImageFrontend::QueueStats& queue = {}) {
    std::lock_guard<std::mutex> lock(mutex);
    frames << frame << ',' << stamp << ',' << epoch << ",\"" << mode << "\","
           << image_id << ',' << image_age << ',' << source_stamp << ','
           << source_error << ',' << tracked << ','
           << result.total_observations << ','
           << result.valid_projection_observations << ','
           << result.nis_rejected_observations << ',' << result.pose_rank << ','
           << result.applied << ',' << result.accepted << ',' << images_received << ','
           << latest_received_header << ",\"" << reason << "\","
           << result.position_delta_m << ',' << result.rotation_delta_deg << ','
           << result.initial_cost << ',' << result.final_cost << '\n';
    frames.flush();
    if (frontend_queue_stream.is_open()) {
      frontend_queue_stream
          << frame << ',' << stamp << ',' << image_id << ',' << queue.pushed
          << ',' << queue.dropped_overflow << ',' << queue.latest_before_calls
          << ',' << queue.selected << ',' << queue.no_eligible << ','
          << queue.rejected_age << ',' << queue.future_candidates_skipped
          << ',' << queue.rejected_empty << ',' << queue.last_queue_wait_s
          << ',' << queue.last_header_age_s << ','
          << queue.last_selected_exposure_age_s << ',' << images_received
          << ',' << latest_received_header << '\n';
      frontend_queue_stream.flush();
    }
  }

  void writeFrameRuntime(
      int frame, double stamp, double scan_start, double scan_end,
      std::uint64_t image_id, bool claimed, double claim_wait,
      const superlivo_b::ImageFrontend::QueueStats& queue,
      const RuntimeVelocityState& prop, const RuntimeVelocityState& pre,
      const RuntimeVelocityState& post, const std::string& reason) {
    if (!frame_runtime_stream.is_open()) return;
    std::lock_guard<std::mutex> lock(mutex);
    const auto vec = [](const Eigen::Vector3d& v) {
      return std::string("\"") + std::to_string(v.x()) + ';' +
             std::to_string(v.y()) + ';' + std::to_string(v.z()) + '"';
    };
    const auto optional_vec = [&](const RuntimeVelocityState& s) {
      return s.valid ? vec(s.v) : std::string("\";;\"");
    };
    const auto optional_p = [&](const RuntimeVelocityState& s) {
      return s.valid ? vec(s.p) : std::string("\";;\"");
    };
    const double scan_dt = scan_end - scan_start;
    const double dv_lio = prop.valid && pre.valid
        ? distanceNorm(pre.v, prop.v)
        : std::numeric_limits<double>::quiet_NaN();
    const double dv_visual = pre.valid && post.valid
        ? distanceNorm(post.v, pre.v)
        : std::numeric_limits<double>::quiet_NaN();
    frame_runtime_stream
        << frame << ',' << stamp << ',' << scan_start << ',' << scan_end << ','
        << scan_dt << ',' << image_id << ',' << (claimed ? 1 : 0) << ','
        << claim_wait << ',' << queue.last_queue_wait_s << ','
        << queue.last_header_age_s << ',' << queue.last_selected_exposure_age_s
        << ',' << optional_vec(prop) << ',' << optional_p(prop) << ','
        << optional_vec(pre) << ',' << optional_p(pre) << ','
        << (pre.valid ? vec(pre.pvv_diag) : "\";;\"") << ','
        << optional_vec(post) << ',' << optional_p(post) << ','
        << (post.valid ? vec(post.pvv_diag) : "\";;\"") << ',' << dv_lio << ','
        << dv_visual << ','
        << (pre.valid ? std::to_string(pre.v.norm()) : std::string()) << ','
        << (post.valid ? std::to_string(post.v.norm()) : std::string())
        << ",\"" << reason << "\"\n";
    frame_runtime_stream.flush();
  }

  void writeTracks(
      int frame, std::uint64_t image_id, double image_exposure_stamp,
      const std::vector<superlivo_b::TrackedPixel>& tracks,
      double host_stamp, double source_stamp, std::uint64_t map_epoch,
      const std::unordered_map<std::uint64_t, Eigen::Vector3d>& matched_world) {
    if (!track_stream.is_open()) return;
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto& track : tracks) {
      const auto match = matched_world.find(track.track_id);
      const bool matched = match != matched_world.end();
      track_stream << frame << ',' << image_id << ',' << image_exposure_stamp
                   << ',' << track.track_id << ',' << track.anchor_id << ','
                   << track.uv.x << ',' << track.uv.y << ',' << track.quality
                   << ',' << host_stamp << ',' << source_stamp << ','
                   << map_epoch << ',' << (matched ? 1 : 0) << ',';
      if (matched) {
        const auto& p = match->second;
        track_stream << '"' << p.x() << ';' << p.y() << ';' << p.z() << '"';
      }
      track_stream << '\n';
    }
    track_stream.flush();
  }

  void writePropagationStates(
      int frame, std::uint64_t image_id, double host_stamp,
      double exposure_stamp, double queried_stamp, double query_error,
      const std::string& reason, double scan_start, double scan_end,
      const std::vector<LI2Sup::DynamicState>& states) {
    if (!propagation_stream.is_open()) return;
    std::lock_guard<std::mutex> lock(mutex);
    auto vec = [](const BASIC::V3& v) {
      return std::to_string(v.x()) + ';' + std::to_string(v.y()) + ';' +
             std::to_string(v.z());
    };
    for (std::size_t i = 0; i < states.size(); ++i) {
      const auto& s = states[i];
      propagation_stream << frame << ',' << image_id << ',' << host_stamp << ','
                         << exposure_stamp << ',' << queried_stamp << ','
                         << query_error << ",\"" << reason << "\"," << i << ','
                         << s.time << ',' << scan_start << ',' << scan_end << ',';
      for (int c = 0; c < 3; ++c) {
        for (int r = 0; r < 3; ++r) {
          if (r != 0 || c != 0) propagation_stream << ';';
          propagation_stream << s.R(r, c);
        }
      }
      propagation_stream << ',' << vec(s.p) << ',' << vec(s.v) << ','
                         << vec(s.w) << ',' << vec(s.a) << '\n';
      ++propagation_rows;
    }
    propagation_stream.flush();
  }

  void writePhotometricSampleRecords(
      int frame, const superlivo_b::VisualUpdateResult& result) {
    if (!photometric_sample_stream.is_open()) return;
    std::lock_guard<std::mutex> lock(mutex);
    auto number = [](double value) -> std::string {
      if (!std::isfinite(value)) return {};
      std::ostringstream out;
      out << std::setprecision(17) << value;
      return out.str();
    };
    auto text = [](const std::string& value) {
      std::string escaped;
      escaped.reserve(value.size() + 2);
      escaped.push_back('"');
      for (char c : value) {
        if (c == '"') escaped.push_back('"');
        escaped.push_back(c);
      }
      escaped.push_back('"');
      return escaped;
    };
    auto write_stage = [&](const superlivo_b::PhotometricSampleRecord& s,
                           const std::string& scope,
                           const std::string& stage) {
      const auto& a = stage == "before" ? s.before : s.after;
      const std::string& rejection = stage == "before"
          ? s.before_patch_rejection_reason : s.after_patch_rejection_reason;
      photometric_sample_stream
          << frame << ',' << result.image_id << ',' << scope << ','
          << s.patch_index << ',' << s.sample_index << ','
          << s.observation_index << ',' << s.anchor_id << ','
          << s.source_frame << ',' << s.map_epoch << ','
          << number(s.p_w.x()) << ',' << number(s.p_w.y()) << ','
          << number(s.p_w.z()) << ',' << number(s.offset.x()) << ','
          << number(s.offset.y()) << ',' << number(s.reference) << ','
          << stage << ',' << a.center_valid << ',' << a.valid << ','
          << text(a.rejection_reason.empty() ? rejection : a.rejection_reason)
          << ',' << number(a.uv.x()) << ',' << number(a.uv.y()) << ','
          << number(a.depth) << ',' << number(a.current) << ','
          << number(a.residual) << ',' << text(s.after_state) << ','
          << result.applied << ',' << result.accepted << ','
          << result.rolled_back << '\n';
    };
    for (const auto& s : result.photometric_sample_audit) {
      write_stage(s, "training", "before");
      if (s.after_state != "not_evaluated") {
        write_stage(s, "training", "after");
      }
    }
    for (const auto& patch : result.holdout.patches) {
      const std::size_t count = std::max(patch.before_samples.size(),
                                         patch.after_samples.size());
      for (std::size_t i = 0; i < count; ++i) {
        if (i < patch.before_samples.size()) {
          write_stage(patch.before_samples[i], "holdout", "before");
        }
        if (i < patch.after_samples.size()) {
          write_stage(patch.after_samples[i], "holdout", "after");
        }
      }
    }
    photometric_sample_stream.flush();
  }

  void writePhotometricHoldoutFrame(
      int frame, const superlivo_b::VisualUpdateResult& result) {
    if (!holdout_enabled) return;
    const auto& h = result.holdout;
    std::lock_guard<std::mutex> lock(mutex);
    holdout_frames
        << frame << ',' << result.image_id << ',' << result.applied << ','
        << result.accepted << ',' << result.rolled_back << ",\""
        << result.reason << "\"," << result.photometric_map_items << ','
        << result.photometric_candidate_patches << ','
        << result.photometric_accepted_patches << ','
        << result.photometric_rejected_patches << ','
        << result.photometric_budget_skipped << ',' << h.candidates << ','
        << h.before_valid << ',' << h.after_valid << ',' << h.paired << ','
        << h.improved << ',' << h.worsened << ',' << h.unchanged << ','
        << h.before_invalid << ',' << h.after_invalid << ','
        << h.source_frames << ',' << h.paired_source_frames << ','
        << h.before_sse << ',' << h.after_sse << ','
        << h.before_weighted_cost << ',' << h.after_weighted_cost << ','
        << h.before_valid_sse << ',' << h.after_valid_sse << ','
        << result.exposure.gain << ',' << result.exposure.bias << ','
        << result.initial_total_cost << ',' << result.final_total_cost << ','
        << result.candidate_total_cost << ','
        << result.final_cost_at_restored_state << '\n';
    holdout_frames.flush();
  }

  static std::string matrixCell(const Eigen::MatrixXd& values) {
    std::ostringstream out;
    out << '"' << std::setprecision(17);
    for (int c = 0; c < values.cols(); ++c) {
      for (int r = 0; r < values.rows(); ++r) {
        if (r || c) out << ';';
        out << values(r, c);
      }
    }
    out << '"';
    return out.str();
  }

  static std::string vectorCell(const Eigen::VectorXd& values) {
    return matrixCell(values);
  }

  void writeInformation(
      int frame, double stamp, std::uint64_t image_id, bool valid,
      const LI2Sup::SuperLIO::LidarInformationSnapshot& lidar,
      const Eigen::Matrix3d& host_R, const Eigen::Vector3d& host_p,
      const Eigen::Matrix<double, 18, 18>& P,
      const Eigen::Matrix<double, 6, 6>& vision_H) {
    if (!information_enabled) return;
    const int flags = (lidar.fine_channel_enabled ? 1 : 0) |
                      (lidar.photometry_enabled ? 2 : 0) |
                      (lidar.degeneracy_truncation_enabled ? 4 : 0) |
                      (lidar.motion_direction_truncation_enabled ? 8 : 0) |
                      (lidar.information_gate_enabled ? 16 : 0) |
                      (lidar.ground_constraint_enabled ? 32 : 0) |
                      (lidar.quality_weights_available ? 64 : 0);
    std::lock_guard<std::mutex> lock(mutex);
    information << frame << ',' << stamp << ',' << image_id << ','
                << (valid && lidar.valid ? 1 : 0) << ',' << lidar.points << ','
                << flags << ',' << matrixCell(host_R) << ','
                << vectorCell(host_p) << ',' << matrixCell(P) << ','
                << matrixCell(lidar.H) << ',' << matrixCell(vision_H) << ','
                << matrixCell(lidar.last_iteration_H) << '\n';
    information.flush();
  }

  void writeInformationModalities(
      int frame, double stamp,
      const superlivo_b::VisualUpdateResult& result) {
    if (!information_enabled) return;
    const Eigen::Matrix<double, 6, 6> zero =
        Eigen::Matrix<double, 6, 6>::Zero();
    const auto& geom = result.information6_computed
                           ? result.information6.geometric
                           : zero;
    const auto& photo = result.information6_computed
                            ? result.information6.photometric
                            : zero;
    const Eigen::Matrix<double, 6, 6> total =
        result.information6_computed ? geom + photo : zero;
    std::lock_guard<std::mutex> lock(mutex);
    information_modalities
        << frame << ',' << result.lio_frame << ',' << result.image_id << ','
        << stamp << ',' << (result.information6_computed ? 1 : 0)
        << ",\"right_body_rotation0-2_world_translation3-5\",1.0,"
        << matrixCell(geom) << ',' << matrixCell(photo) << ','
        << matrixCell(total) << '\n';
    information_modalities.flush();
  }

  void setColorContext(double stamp, ColorContext context) {
    std::lock_guard<std::mutex> lock(mutex);
    color_contexts[stamp] = std::move(context);
    while (color_contexts.size() > 32) color_contexts.erase(color_contexts.begin());
  }

  void addDense(double stamp, const BASIC::CloudPtr& cloud,
                const BASIC::SE3& T_wb, bool color_bilinear,
                bool color_occlusion, double depth_tolerance,
                double depth_edge_threshold_m) {
    if (!cloud || cloud->empty()) return;
    Eigen::Matrix3f R = T_wb.R_;
    Eigen::Vector3f t = T_wb.t_;
    std::vector<ColorContext> contexts;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (color_multi_view_) {
        // 吸收自旧 B OnlineViewFusion：保留最近多个视角，按相机中心距离
        // 排序取 top-K 中值。不改变点云几何，也不做空间去重/降采样。
        std::vector<std::pair<double, std::map<double, ColorContext>::iterator>>
            candidates;
        for (auto it = color_contexts.begin(); it != color_contexts.end();
             ++it) {
          if (it->second.rgb.empty()) continue;
          const double dt = std::abs(it->first - stamp);
          if (dt > color_view_max_age_s_) continue;
          candidates.emplace_back(dt, it);
        }
        std::sort(candidates.begin(), candidates.end(),
                  [](const auto& a, const auto& b) {
                    return a.first < b.first;
                  });
        const int pool_limit = std::max(color_max_views_, 16);
        const int limit = std::min<int>(static_cast<int>(candidates.size()),
                                        pool_limit);
        for (int i = 0; i < limit; ++i) {
          contexts.push_back(candidates[i].second->second);
        }
      } else {
        auto it = color_contexts.find(stamp);
        if (it != color_contexts.end()) {
          ColorContext context = std::move(it->second);
          color_contexts.erase(it);
          if (!context.rgb.empty()) contexts.push_back(std::move(context));
        }
      }
    }
    const std::size_t point_count = cloud->size();
    if (!contexts.empty() && contexts.front().has_pose_delta) {
      const auto& delta = contexts.front();
      const Eigen::Matrix3d R_new =
          delta.R_delta * R.cast<double>();
      const Eigen::Vector3d t_new =
          delta.R_delta * t.cast<double>() + delta.t_delta;
      R = R_new.cast<float>();
      t = t_new.cast<float>();
    }
    pcl::PointCloud<pcl::PointXYZRGBA> scan;
    scan.reserve(point_count);
    std::vector<Eigen::Vector3f> world_points;
    world_points.reserve(point_count);
    for (const auto& p : cloud->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const Eigen::Vector3f pw = R * Eigen::Vector3f(p.x, p.y, p.z) + t;
      if (!pw.allFinite()) continue;
      world_points.push_back(pw);
      pcl::PointXYZRGBA out;
      out.x = pw.x(); out.y = pw.y(); out.z = pw.z();
      out.r = out.g = out.b = 0;
      out.a = 0;  // No valid color. Alpha=255 distinguishes real black.
      scan.push_back(out);
    }

    std::uint64_t scan_projection_valid = 0;
    std::uint64_t scan_colored = 0;
    std::uint64_t scan_occlusion_rejected = 0;
    std::uint64_t scan_depth_edge_rejected = 0;
    struct Projection {
      Eigen::Vector2d uv{Eigen::Vector2d::Zero()};
      double depth{0.0};
      bool valid{false};
    };
    std::vector<Projection> projections(scan.size());

    auto projectContext = [&](const ColorContext& context,
                              superlivo_b::ScanDepthBuffer& depth_buffer,
                              bool build_depth) {
      if (build_depth) depth_buffer.begin(context.rgb.cols, context.rgb.rows);
      for (std::size_t i = 0; i < scan.size(); ++i) {
        const auto projection = superlivo_b::projectWorldPoint(
            context.source, context.extrinsic, world_points[i].cast<double>(),
            context.intrinsics, 1e-3, 0);
        projections[i] = Projection{};
        if (!projection.valid) continue;
        projections[i].uv = projection.uv;
        projections[i].depth = projection.p_c.z();
        projections[i].valid = true;
        if (build_depth) depth_buffer.insert(projection.uv, projections[i].depth);
      }
    };
    auto sampleContextPoint = [&](const ColorContext& context,
                                  const superlivo_b::ScanDepthBuffer& depth_buffer,
                                  std::size_t i, superlivo_b::Rgb8& rgb) {
      if (!projections[i].valid) return false;
      ++scan_projection_valid;
      if (color_occlusion) {
        if (depth_buffer.isDepthEdge(projections[i].uv,
                                     depth_edge_threshold_m)) {
          ++scan_depth_edge_rejected;
          return false;
        }
        if (!depth_buffer.isVisible(projections[i].uv, projections[i].depth,
                                    depth_tolerance)) {
          ++scan_occlusion_rejected;
          return false;
        }
      }
      return superlivo_b::sampleRgb8(context.rgb, projections[i].uv,
                                     color_bilinear, rgb);
    };

    if (!contexts.empty() && !color_multi_view_) {
      const auto& context = contexts.front();
      superlivo_b::ScanDepthBuffer depth_buffer;
      projectContext(context, depth_buffer, color_occlusion);
      for (std::size_t i = 0; i < scan.size(); ++i) {
        superlivo_b::Rgb8 rgb;
        if (!sampleContextPoint(context, depth_buffer, i, rgb)) continue;
        scan.points[i].r = rgb.r;
        scan.points[i].g = rgb.g;
        scan.points[i].b = rgb.b;
        scan.points[i].a = 255;
        ++scan_colored;
      }
    } else if (!contexts.empty()) {
      const int max_views = std::max(1, color_max_views_);
      const int min_views = std::clamp(color_min_views_, 1, max_views);
      OnlineViewFusion fusion(scan.size(), max_views, min_views);
      std::vector<bool> has_fallback(scan.size(), false);
      std::vector<superlivo_b::Rgb8> fallback(scan.size());
      std::size_t context_rank = 0;
      for (const auto& context : contexts) {
        const std::size_t view_rank = context_rank++;
        superlivo_b::ScanDepthBuffer depth_buffer;
        projectContext(context, depth_buffer, color_occlusion);
        const Eigen::Vector3d camera_center =
            context.source.p_wb + context.source.R_wb * context.extrinsic.t_bc;
        for (std::size_t i = 0; i < scan.size(); ++i) {
          superlivo_b::Rgb8 rgb;
          if (!sampleContextPoint(context, depth_buffer, i, rgb)) continue;
          if (!has_fallback[i]) {
            fallback[i] = rgb;
            has_fallback[i] = true;
          }
          const float distance_sq = static_cast<float>(
              (world_points[i].cast<double>() - camera_center).squaredNorm());
          const float rank_weight = color_time_select_
              ? static_cast<float>(view_rank) : distance_sq;
          fusion.add(i, Eigen::Vector3f(static_cast<float>(rgb.r),
                                        static_cast<float>(rgb.g),
                                        static_cast<float>(rgb.b)),
                     rank_weight, 1.0F);
        }
      }
      for (std::size_t i = 0; i < scan.size(); ++i) {
        Eigen::Vector3f fused;
        float quality = 0.0F;
        if (fusion.fusedColor(i, fused, quality)) {
          scan.points[i].r = static_cast<std::uint8_t>(
              std::clamp(std::lround(fused.x()), 0L, 255L));
          scan.points[i].g = static_cast<std::uint8_t>(
              std::clamp(std::lround(fused.y()), 0L, 255L));
          scan.points[i].b = static_cast<std::uint8_t>(
              std::clamp(std::lround(fused.z()), 0L, 255L));
          scan.points[i].a = 255;
          ++scan_colored;
        } else if (has_fallback[i]) {
          scan.points[i].r = fallback[i].r;
          scan.points[i].g = fallback[i].g;
          scan.points[i].b = fallback[i].b;
          scan.points[i].a = 255;
          ++scan_colored;
        }
      }
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (record_body_xyz) {
      const std::uint64_t scan_index = dense_scans;
      std::ostringstream name;
      name << std::setw(6) << std::setfill('0') << scan_index << ".xyz";
      const std::filesystem::path body_path = body_dir / name.str();
      std::ofstream body(body_path, std::ios::out | std::ios::binary |
                                        std::ios::trunc);
      for (const auto& point : scan) {
        const float xyz[3] = {point.x, point.y, point.z};
        body.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
      }
      body.close();
      if (!body.good()) {
        body_record_ok = false;
      } else {
        std::ostringstream rcell;
        rcell << '"' << std::setprecision(17);
        for (int c = 0; c < 3; ++c) {
          for (int r = 0; r < 3; ++r) {
            if (r || c) rcell << ';';
            rcell << T_wb.R_(r, c);
          }
        }
        rcell << '"';
        body_index << scan_index << ',' << stamp << ',' << scan.size() << ','
                   << "body_xyz/" << name.str() << ',' << rcell.str() << ",\""
                   << T_wb.t_.x() << ';' << T_wb.t_.y() << ';' << T_wb.t_.z()
                   << "\",undistorted_scan_end_body_with_old_lio_delta\n";
        body_index.flush();
        if (!body_index.good()) body_record_ok = false;
        ++body_scans;
        body_points += scan.size();
      }
    }
    world_cloud += scan;
    ++dense_scans;
    if (scan_colored > 0) ++scans_with_color;
    colored_points += scan_colored;
    color_projection_valid += scan_projection_valid;
    color_occlusion_rejected += scan_occlusion_rejected;
    color_depth_edge_rejected += scan_depth_edge_rejected;
    dense_points = world_cloud.size();
  }

  bool close(std::string& error) {
    std::lock_guard<std::mutex> lock(mutex);
    if (tum.is_open()) tum.close();
    if (frames.is_open()) frames.close();
    if (information.is_open()) information.close();
    if (information_modalities.is_open()) information_modalities.close();
    if (holdout_frames.is_open()) holdout_frames.close();
    if (photometric_sample_stream.is_open()) photometric_sample_stream.close();
    if (frontend_queue_stream.is_open()) frontend_queue_stream.close();
    if (propagation_stream.is_open()) propagation_stream.close();
    if (frame_runtime_stream.is_open()) frame_runtime_stream.close();
    if (track_stream.is_open()) track_stream.close();
    if (rot_refined_stream.is_open()) rot_refined_stream.close();
    if (body_index.is_open()) body_index.close();
    if (!body_record_ok || !photometric_sample_stream.good() ||
        !holdout_frames.good()) {
      error = "failed while writing photometric/body diagnostics";
      return false;
    }
    if (!world_cloud.empty()) {
      fillUncoloredColors();
      refineColorsTexelConsensus();
      enhanceColorsSurfelField();
      const auto path = dir / "lio_dense_world.pcd";
      if (pcl::io::savePCDFileBinary(path.string(), world_cloud) != 0) {
        error = "failed to save dense world PCD";
        return false;
      }
    }
    std::ofstream metadata(dir / "recording_complete.json",
                           std::ios::out | std::ios::trunc);
    metadata << "{\n"
             << "  \"complete\": true,\n"
             << "  \"pose_rows\": " << pose_rows << ",\n"
             << "  \"dense_scans\": " << dense_scans << ",\n"
             << "  \"dense_points\": " << dense_points << ",\n"
             << "  \"colored_points\": " << colored_points << ",\n"
             << "  \"uncolored_points\": " << dense_points - colored_points << ",\n"
             << "  \"scans_with_color\": " << scans_with_color << ",\n"
             << "  \"color_projection_valid\": " << color_projection_valid << ",\n"
             << "  \"color_occlusion_rejected\": " << color_occlusion_rejected << ",\n"
             << "  \"color_depth_edge_rejected\": " << color_depth_edge_rejected << ",\n"
             << "  \"color_bilinear\": " << (color_bilinear_ ? "true" : "false") << ",\n"
             << "  \"color_occlusion_enabled\": " << (color_occlusion_ ? "true" : "false") << ",\n"
             << "  \"color_multi_view\": " << (color_multi_view_ ? "true" : "false") << ",\n"
             << "  \"color_max_views\": " << color_max_views_ << ",\n"
             << "  \"color_min_views\": " << color_min_views_ << ",\n"
             << "  \"color_time_select\": " << (color_time_select_ ? "true" : "false") << ",\n"
             << "  \"color_view_max_age_s\": " << color_view_max_age_s_ << ",\n"
             << "  \"color_depth_tolerance\": " << color_depth_tolerance_ << ",\n"
             << "  \"color_depth_edge_threshold_m\": " << color_depth_edge_threshold_m_ << ",\n"
             << "  \"color_fill_uncolored\": " << (color_fill_uncolored_ ? "true" : "false") << ",\n"
             << "  \"color_fill_radius_m\": " << color_fill_radius_m_ << ",\n"
             << "  \"color_fill_grid_m\": " << color_fill_grid_m_ << ",\n"
             << "  \"color_fill_method\": \"multi-point Gaussian-weighted interpolation over up to color_fill_neighbors nearest colored points (original point rgb, PCL KdTreeFLANN) within color_fill_radius_m, sigma=radius/2, rounded and clamped; a=255; point count/xyz/order unchanged; no voxel downsample or spatial dedup; color_fill_grid_m unused (kept for config compatibility)\",\n"
             << "  \"color_fill_neighbors\": " << color_fill_neighbors_ << ",\n"
             << "  \"color_fill_colored_points_before\": " << color_fill_colored_before << ",\n"
             << "  \"color_fill_filled_points\": " << color_fill_filled << ",\n"
             << "  \"color_fill_remaining_uncolored_points\": " << color_fill_remaining_uncolored << ",\n"
             << "  \"color_texel_consensus\": " << (color_texel_consensus_ ? "true" : "false") << ",\n"
             << "  \"color_texel_size_m\": " << color_texel_size_m_ << ",\n"
             << "  \"color_texel_normal_bin_m\": " << color_texel_normal_bin_m_ << ",\n"
             << "  \"color_texel_max_source_points\": " << color_texel_max_source_points_ << ",\n"
             << "  \"color_texel_trim_fraction\": " << color_texel_trim_fraction_ << ",\n"
             << "  \"color_texel_adaptive_cap\": " << (color_texel_adaptive_cap_ ? "true" : "false") << ",\n"
             << "  \"color_texel_min_source_points\": " << color_texel_min_source_points_ << ",\n"
             << "  \"color_texel_adaptive_target\": " << color_texel_adaptive_target_ << ",\n"
             << "  \"color_texel_effective_max_source_points\": " << color_texel_effective_max_source_points_ << ",\n"
             << "  \"color_texel_consensus_ran\": " << (color_texel_consensus_ran ? "true" : "false") << ",\n"
             << "  \"color_texel_basis_normal\": [" << color_texel_normal_[0] << ", " << color_texel_normal_[1] << ", " << color_texel_normal_[2] << "],\n"
             << "  \"color_texel_basis_e1\": [" << color_texel_e1_[0] << ", " << color_texel_e1_[1] << ", " << color_texel_e1_[2] << "],\n"
             << "  \"color_texel_basis_e2\": [" << color_texel_e2_[0] << ", " << color_texel_e2_[1] << ", " << color_texel_e2_[2] << "],\n"
             << "  \"color_texel_groups\": " << color_texel_groups << ",\n"
             << "  \"color_texel_dense_skipped_groups\": " << color_texel_dense_skipped_groups << ",\n"
             << "  \"color_texel_dense_skipped_points\": " << color_texel_dense_skipped_points << ",\n"
             << "  \"color_texel_valid_points\": " << color_texel_valid_points << ",\n"
             << "  \"color_texel_source_points\": " << color_texel_source_points << ",\n"
             << "  \"color_texel_recolored_points\": " << color_texel_recolored_points << ",\n"
             << "  \"color_texel_uncolored_filled_points\": " << color_texel_uncolored_filled << ",\n"
             << "  \"color_texel_skipped_overflow_points\": " << color_texel_skipped_overflow << ",\n"
             << "  \"color_texel_consensus_method\": \"color-only robust RGB symmetric trimmed-mean (trim=color_texel_trim_fraction, trim<=0 falls back to median) consensus in local anisotropic texel cells aligned to global cloud minimum-variance PCA plane (tangent texel + normal layer); only cells with source observations <= effective max source points are recolored (density-adaptive cap = clamp(round(adaptive_target / mean_group_occupancy), min_source_points, max_source_points); dense cells skipped to preserve fine texture); assigns consensus color to all points in cell, a=255; point count/xyz/order unchanged; no voxel downsample, no point merge, no spatial dedup; output-only color refinement distinct from LIO internal voxel/feature filtering\",\n"
             << "  \"color_surfel_enhance\": " << (color_surfel_enhance_ ? "true" : "false") << ",\n"
             << "  \"color_surfel_cell_m\": " << color_surfel_cell_m_ << ",\n"
             << "  \"color_surfel_blur_sigma_m\": " << color_surfel_blur_sigma_m_ << ",\n"
             << "  \"color_surfel_blur_radius_mult\": " << color_surfel_blur_radius_mult_ << ",\n"
             << "  \"color_surfel_sharpen_amount\": " << color_surfel_sharpen_amount_ << ",\n"
             << "  \"color_surfel_saturation\": " << color_surfel_saturation_ << ",\n"
             << "  \"color_surfel_ran\": " << (color_surfel_ran ? "true" : "false") << ",\n"
             << "  \"color_surfel_total_cells\": " << color_surfel_total_cells << ",\n"
             << "  \"color_surfel_colored_cells\": " << color_surfel_cells << ",\n"
             << "  \"color_surfel_uncolored_cells_skipped\": " << color_surfel_uncolored_cells_skipped << ",\n"
             << "  \"color_surfel_neighbor_offsets\": " << color_surfel_neighbor_offsets << ",\n"
             << "  \"color_surfel_points_recolored\": " << color_surfel_points_recolored << ",\n"
             << "  \"color_surfel_uncolored_filled_points\": " << color_surfel_uncolored_filled << ",\n"
             << "  \"color_surfel_skipped_overflow_points\": " << color_surfel_skipped_overflow << ",\n"
             << "  \"color_surfel_enhance_method\": \"output-only color field reconstruction and local enhancement: axis-aligned cell grid (color_surfel_cell_m) over the full cloud is used ONLY to estimate local color (cell RGB = mean of colored points in cell; cells are never emitted, merged or deduplicated); 3D Gaussian neighborhood blur of cell means (sigma=color_surfel_blur_sigma_m, support radius=radius_mult*sigma, existing colored cells only); per-cell unsharp out=base+sharpen*(base-blur) then luminance-preserving saturation gain (lum=0.299R+0.587G+0.114B, out=lum+saturation*(out-lum)), rounded and clamped; enhanced color written back to every original point in the cell (a=255), cells without any colored point unchanged; point count/xyz/order unchanged; no voxel downsample, no point merge, no spatial dedup; distinct from LIO internal voxel/feature filtering\",\n"
             << "  \"photometric_candidate_patches\": " << photometric_candidates << ",\n"
             << "  \"photometric_accepted_patches\": " << photometric_accepted << ",\n"
             << "  \"photometric_rejected_patches\": " << photometric_rejected << ",\n"
             << "  \"photometric_budget_skipped\": " << photometric_budget_skipped << ",\n"
             << "  \"photometric_samples\": " << photometric_samples << ",\n"
             << "  \"map_build_candidates\": " << map_build_candidates << ",\n"
             << "  \"map_build_added\": " << map_build_added << ",\n"
             << "  \"visual_map_size_at_end\": " << visual_map_size << ",\n"
             << "  \"photometric_holdout_enabled\": "
             << (holdout_enabled ? "true" : "false") << ",\n"
             << "  \"photometric_holdout_source_frame_modulus\": "
             << holdout_modulus << ",\n"
             << "  \"photometric_holdout_source_frame_remainder\": "
             << holdout_remainder << ",\n"
             << "  \"photometric_holdout_scope\": \"source-frame-disjoint historical patches; not independent scenes or full trajectories\",\n"
             << "  \"color_alpha_semantics\": \"255=valid RGB, 0=no valid color/projection or rejected occlusion/edge\",\n"
             << "  \"pcd\": \"lio_dense_world.pcd\",\n"
             << "  \"pcd_point_type\": \"pcl::PointXYZRGBA\",\n"
             << "  \"pcd_voxel_downsample\": false,\n"
             << "  \"spatial_dedup\": false,\n"
             << "  \"body_xyz_recorded\": " << (record_body_xyz ? "true" : "false") << ",\n"
             << "  \"body_scans\": " << body_scans << ",\n"
             << "  \"body_points\": " << body_points << ",\n"
             << "  \"body_coordinate_semantics\": \"undistorted scan-end body after this run's LIO delta; not raw per-point-time coordinates\"\n"
             << "}\n";
    metadata.close();
    return metadata.good();
  }
};

class BLiteLIO : public LI2Sup::SuperLIO {
 public:
  void configure(rclcpp::Node& node, RunOutput* output,
                 superlivo_b::runtime::ColorWorker* color_worker = nullptr) {
    output_ = output;
    color_worker_ = color_worker;
    mode_ = param<std::string>(node, "visual_lite.mode", "disabled");
    if (mode_ == "off") mode_ = "disabled";
    if (mode_ == "on") mode_ = "enabled";
    if (mode_ != "disabled" && mode_ != "shadow" && mode_ != "enabled") {
      throw std::runtime_error(
          "visual_lite.mode must be disabled/shadow/enabled");
    }
    options_.shadow = mode_ == "shadow";
    options_.min_observations = param<int>(node, "visual_lite.min_observations", 12);
    options_.min_pose_rank = param<int>(node, "visual_lite.min_pose_rank", 6);
    options_.max_observation_nis =
        param<double>(node, "visual_lite.max_observation_nis", 25.0);
    options_.max_host_age_s = param<double>(node, "visual_lite.max_host_age_s", 0.25);
    options_.max_source_query_error_s =
        param<double>(node, "visual_lite.max_source_query_error_s", 0.02);
    frontend_queue_enabled_ =
        param<bool>(node, "visual_lite.dump_frontend_queue", false);
    frame_runtime_enabled_ =
        param<bool>(node, "visual_lite.dump_frame_runtime", false);
    track_dump_enabled_ =
        param<bool>(node, "visual_lite.dump_track_observations", false);
    propagation_dump_enabled_ =
        param<bool>(node, "visual_lite.dump_propagation_states", false);
    propagation_dump_min_image_ = static_cast<std::uint64_t>(
        std::max(0, param<int>(node, "visual_lite.propagation_dump_min_image", 500)));
    propagation_dump_max_image_ = static_cast<std::uint64_t>(
        std::max(0, param<int>(node, "visual_lite.propagation_dump_max_image", 1050)));
    options_.max_host_time_error_s = 0.05;
    options_.pixel_margin = 2;
    options_.min_photometric_patches =
        param<int>(node, "visual_lite.min_photometric_patches", 8);
    options_.photometric_max_patch_nis =
        param<double>(node, "visual_lite.photometric_max_patch_nis", 2500.0);
    options_.max_photometric_patches_per_frame = static_cast<std::size_t>(
        std::max(1, param<int>(node, "visual_lite.photometric_max_patches_per_frame", 48)));
    photometric_enabled_ =
        param<bool>(node, "visual_lite.photometric_enabled", true);
    photometric_split_.enabled =
        param<bool>(node, "visual_lite.photometric_holdout_enabled", false);
    photometric_split_.source_frame_modulus = static_cast<std::uint64_t>(
        std::max(1, param<int>(node,
                               "visual_lite.photometric_holdout_modulus", 5)));
    photometric_split_.holdout_remainder = static_cast<std::uint64_t>(
        std::max(0, param<int>(node,
                               "visual_lite.photometric_holdout_remainder", 0)));
    if (!photometric_split_.isValid()) {
      throw std::runtime_error(
          "photometric holdout requires 0 <= remainder < modulus");
    }
    output_->holdout_enabled = photometric_split_.enabled;
    output_->holdout_modulus = photometric_split_.source_frame_modulus;
    output_->holdout_remainder = photometric_split_.holdout_remainder;
    photometric_max_rms_ =
        param<double>(node, "visual_lite.photometric_max_rms", 30.0);
    photometric_candidates_per_frame_ = static_cast<std::size_t>(std::max(
        1, param<int>(node, "visual_lite.photometric_candidates_per_frame", 300)));
    map_build_stride_ = std::max(
        1, param<int>(node, "visual_lite.map_build_point_stride", 8));
    map_build_max_added_ = static_cast<std::size_t>(std::max(
        1, param<int>(node, "visual_lite.map_build_max_added", 80)));
    PatchMapBuildOptions build;
    build.patch_radius =
        param<int>(node, "visual_lite.photometric_patch_radius", 2);
    build.min_mean_gradient =
        param<double>(node, "visual_lite.map_min_mean_gradient", 8.0);
    build.max_reference_rms =
        param<double>(node, "visual_lite.map_max_reference_rms", 60.0);
    build.sigma_gray =
        param<double>(node, "visual_lite.photometric_sigma_gray", 3.0);
    patch_build_options_ = build;
    colored_map_ = std::make_unique<ColoredMapStore>(static_cast<std::size_t>(
        std::max(32, param<int>(node, "visual_lite.photometric_map_capacity", 4000))));
    map_sigma_m_ = param<double>(node, "visual_lite.map_sigma_m", 0.06);
    observation_stride_ =
        param<int>(node, "visual_lite.observation_point_stride", 1);
    if (observation_stride_ < 1) observation_stride_ = 1;
    audit_every_n_ = param<int>(node, "visual_lite.full_audit_every_n", 30);
    export_information_ =
        param<bool>(node, "visual_lite.export_information", false);
    color_pcd_ = param<bool>(node, "visual_lite.color_pcd", true);
    output_->color_bilinear_ =
        param<bool>(node, "visual_lite.color_bilinear", false);
    output_->color_occlusion_ =
        param<bool>(node, "visual_lite.color_occlusion", true);
    output_->color_depth_tolerance_ =
        param<double>(node, "visual_lite.color_depth_tolerance", 0.10);
    output_->color_depth_edge_threshold_m_ =
        param<double>(node, "visual_lite.color_depth_edge_threshold_m", 0.50);
    // 吸收自旧 B OnlineViewFusion 的在线多视角着色（默认关闭，保持基线单视角）。
    output_->color_multi_view_ =
        param<bool>(node, "visual_lite.color_multi_view", false);
    output_->color_max_views_ = std::clamp(
        param<int>(node, "visual_lite.color_max_views", 3), 1,
        OnlineViewFusion::kMaxViews);
    output_->color_min_views_ = std::clamp(
        param<int>(node, "visual_lite.color_min_views", 2), 1,
        output_->color_max_views_);
    output_->color_time_select_ =
        param<bool>(node, "visual_lite.color_time_select", false);
    output_->color_view_max_age_s_ =
        std::max(0.0, param<double>(node, "visual_lite.color_view_max_age_s", 0.5));
    if (output_->color_multi_view_) {
      output_->color_view_max_age_s_ = std::max(
          output_->color_view_max_age_s_, options_.max_host_age_s);
    }
    // 离线密集点云颜色补全（对标 FL2 已着色点云：消除未着色灰点对文字边缘对比度的稀释）。
    output_->color_fill_uncolored_ =
        param<bool>(node, "visual_lite.color_fill_uncolored", false);
    output_->color_fill_radius_m_ =
        param<double>(node, "visual_lite.color_fill_radius_m", 0.03);
    output_->color_fill_grid_m_ =
        param<double>(node, "visual_lite.color_fill_grid_m", 0.005);
    output_->color_fill_neighbors_ =
        param<int>(node, "visual_lite.color_fill_neighbors", 4);
    output_->color_texel_consensus_ =
        param<bool>(node, "visual_lite.color_texel_consensus", false);
    output_->color_texel_size_m_ =
        param<double>(node, "visual_lite.color_texel_size_m", 0.018);
    output_->color_texel_normal_bin_m_ =
        param<double>(node, "visual_lite.color_texel_normal_bin_m", 0.16);
    output_->color_texel_max_source_points_ = std::max(
        0, param<int>(node, "visual_lite.color_texel_max_source_points", 64));
    output_->color_texel_trim_fraction_ =
        param<double>(node, "visual_lite.color_texel_trim_fraction", 0.16);
    output_->color_texel_adaptive_cap_ =
        param<bool>(node, "visual_lite.color_texel_adaptive_cap", true);
    output_->color_texel_min_source_points_ = std::max(
        1, param<int>(node, "visual_lite.color_texel_min_source_points", 16));
    output_->color_texel_adaptive_target_ =
        param<double>(node, "visual_lite.color_texel_adaptive_target", 600.0);
    // 离线 3D 颜色场重建 + 局部对比/饱和度增强（仅颜色，默认开启）。
    output_->color_surfel_enhance_ =
        param<bool>(node, "visual_lite.color_surfel_enhance", false);
    output_->color_surfel_cell_m_ =
        param<double>(node, "visual_lite.color_surfel_cell_m", 0.006);
    output_->color_surfel_blur_sigma_m_ =
        param<double>(node, "visual_lite.color_surfel_blur_sigma_m", 0.006);
    output_->color_surfel_blur_radius_mult_ =
        param<double>(node, "visual_lite.color_surfel_blur_radius_mult", 2.0);
    output_->color_surfel_sharpen_amount_ =
        param<double>(node, "visual_lite.color_surfel_sharpen_amount", 0.0);
    output_->color_surfel_saturation_ =
        param<double>(node, "visual_lite.color_surfel_saturation", 1.0);
    // 吸收自旧 B 的持久 2D-3D 锚点与失配状态机（默认关闭，启用后跨帧复用锚点）。
    superlivo_b::PersistentAnchorOptions anchor_options;
    anchor_options.enabled =
        param<bool>(node, "visual_lite.persistent_anchor_enabled", false);
    anchor_options.sigma_anchor_m =
        param<double>(node, "visual_lite.persistent_anchor_sigma_m", 0.05);
    anchor_options.anchor_keep_sec =
        param<double>(node, "visual_lite.persistent_anchor_keep_sec", 20.0);
    anchor_options.max_anchors = static_cast<std::size_t>(std::max(
        32, param<int>(node, "visual_lite.persistent_anchor_max_count", 20000)));
    anchor_options.max_pixel_error_anchored =
        param<double>(node, "visual_lite.persistent_anchor_max_pixel_error", 60.0);
    anchor_options.mismatch_pixel_error =
        param<double>(node, "visual_lite.persistent_anchor_mismatch_pixel_error", 12.0);
    anchor_options.mismatch_streak =
        param<int>(node, "visual_lite.persistent_anchor_mismatch_streak", 3);
    anchor_options.mismatch_variance_scale =
        param<double>(node, "visual_lite.persistent_anchor_mismatch_variance_scale", 4.0);
    anchor_options.mismatch_global_fraction =
        param<double>(node, "visual_lite.persistent_anchor_mismatch_global_fraction", 0.6);
    anchor_options.recover_isolated_anchors =
        param<bool>(node, "visual_lite.persistent_anchor_recover_isolated", false);
    anchor_options.recovery_max_holdout_px =
        param<double>(node, "visual_lite.persistent_anchor_recovery_max_px", 5.0);
    anchor_options.recovery_variance_scale =
        param<double>(node, "visual_lite.persistent_anchor_recovery_variance_scale", 4.0);
    anchor_store_ = std::make_unique<superlivo_b::PersistentAnchorStore>(
        anchor_options);
    // 吸收自旧 B RotationEstimator + RotationRefiner 的旋转后处理。
    rot_refine_enabled_ =
        param<bool>(node, "visual_lite.rot_refine.enable", false);
    superlivo_b::RotationEstimator::Options rot_est_options;
    {
      const double camera_scale_rot = param<double>(node, "cam_scale", 1.0);
      rot_est_options.fx = param<double>(
          node, "visual_lite.fx",
          param<double>(node, "cam_fx", 1293.56944) * camera_scale_rot);
      rot_est_options.fy = param<double>(
          node, "visual_lite.fy",
          param<double>(node, "cam_fy", 1293.3155) * camera_scale_rot);
      rot_est_options.cx = param<double>(
          node, "visual_lite.cx",
          param<double>(node, "cam_cx", 626.91359) * camera_scale_rot);
      rot_est_options.cy = param<double>(
          node, "visual_lite.cy",
          param<double>(node, "cam_cy", 522.799224) * camera_scale_rot);
    }
    rot_est_options.min_inl = std::max(
        8, param<int>(node, "visual_lite.rot_refine.min_inliers", 25));
    rot_est_options.seed_px =
        param<double>(node, "visual_lite.rot_refine.seed_px", 2.0);
    rot_est_options.f_scale =
        param<double>(node, "visual_lite.rot_refine.f_scale", 3e-4);
    rot_estimator_ =
        std::make_unique<superlivo_b::RotationEstimator>(rot_est_options);
    superlivo_b::RotationRefiner::Options rot_ref_options;
    rot_ref_options.window = std::max(
        1, param<int>(node, "visual_lite.rot_refine.window", 15));
    rot_ref_options.sigma_prior_deg = param<double>(
        node, "visual_lite.rot_refine.sigma_prior_deg", 0.30);
    rot_ref_options.sigma_accel_deg = param<double>(
        node, "visual_lite.rot_refine.sigma_accel_deg", 0.50);
    rot_ref_options.clip_deg =
        param<double>(node, "visual_lite.rot_refine.clip_deg", 0.30);
    rot_ref_options.slew_factor =
        param<double>(node, "visual_lite.rot_refine.slew_factor", 2.0);
    rot_ref_options.enable_bounds =
        param<bool>(node, "visual_lite.rot_refine.enable_bounds", true);
    rot_sigma_deg_ = param<double>(
        node, "visual_lite.rot_refine.noise_sigma_deg", 0.05);
    rot_refiner_ =
        std::make_unique<superlivo_b::RotationRefiner>(rot_ref_options);
    if (rot_refine_enabled_ && output_) {
      output_->rot_refined_stream.open(output_->dir / "odom_rot_refined.tum",
                                       std::ios::out | std::ios::trunc);
      if (!output_->rot_refined_stream.is_open()) {
        throw std::runtime_error("cannot open odom_rot_refined.tum");
      }
      output_->rot_refined_stream
          << "# timestamp tx ty tz qx qy qz qw\n" << std::setprecision(17);
      output_->rot_refined_enabled = true;
    }
    track_sigma_px_ = param<double>(node, "visual_lite.track_sigma_px", 1.5);
    image_offset_ = param<double>(node, "visual_lite.img_time_offset", 0.1);
    rgb_remap_interp_ = param<int>(node, "visual_lite.rgb_remap_interp", 2);
    undistort_images_ =
        param<bool>(node, "visual_lite.undistort_images", true);
    max_propagation_gap_s_ =
        param<double>(node, "visual_lite.max_propagation_query_gap_s", 0.02);

    // 独立运行层：曝光位姿查询与提交闸门参数。
    superlivo_b::runtime::ExposurePoseBuffer::Options pose_options;
    pose_options.max_endpoint_error_s = options_.max_source_query_error_s;
    pose_options.max_interval_gap_s = max_propagation_gap_s_;
    pose_buffer_.setOptions(pose_options);

    superlivo_b::runtime::VisualCommitPolicy::Options commit_options;
    commit_options.enabled = param<bool>(
        node, "visual_lite.commit_policy.enabled", false);
    commit_options.degenerate_min_eigen_ratio = param<double>(
        node, "visual_lite.commit_policy.degenerate_min_eigen_ratio", 1e-3);
    commit_options.degenerate_max_condition_number = param<double>(
        node, "visual_lite.commit_policy.degenerate_max_condition_number", 1e3);
    commit_options.healthy_max_pose_translation_m = param<double>(
        node, "visual_lite.commit_policy.healthy_max_pose_translation_m", 0.10);
    commit_options.healthy_max_pose_rotation_deg = param<double>(
        node, "visual_lite.commit_policy.healthy_max_pose_rotation_deg", 2.0);
    commit_options.degraded_max_pose_translation_m = param<double>(
        node, "visual_lite.commit_policy.degraded_max_pose_translation_m", 0.50);
    commit_options.degraded_max_pose_rotation_deg = param<double>(
        node, "visual_lite.commit_policy.degraded_max_pose_rotation_deg", 10.0);
    commit_policy_.setOptions(commit_options);
    if (commit_options.enabled && output_) {
      commit_policy_stream_.open(output_->dir / "commit_policy.csv",
                                 std::ios::out | std::ios::trunc);
      if (commit_policy_stream_.is_open()) {
        commit_policy_stream_
            << "frame,degraded,lidar_info_used,min_eig_ratio,condition,max_t_m,max_rot_deg,reason\n"
            << std::setprecision(9);
      }
    }

    const double camera_scale = param<double>(node, "cam_scale", 1.0);
    intrinsics_.fx = param<double>(
        node, "visual_lite.fx", param<double>(node, "cam_fx", 1293.56944) * camera_scale);
    intrinsics_.fy = param<double>(
        node, "visual_lite.fy", param<double>(node, "cam_fy", 1293.3155) * camera_scale);
    intrinsics_.cx = param<double>(
        node, "visual_lite.cx", param<double>(node, "cam_cx", 626.91359) * camera_scale);
    intrinsics_.cy = param<double>(
        node, "visual_lite.cy", param<double>(node, "cam_cy", 522.799224) * camera_scale);
    intrinsics_.width = param<int>(
        node, "visual_lite.width",
        static_cast<int>(param<int>(node, "cam_width", 1280) * camera_scale));
    intrinsics_.height = param<int>(
        node, "visual_lite.height",
        static_cast<int>(param<int>(node, "cam_height", 1024) * camera_scale));
    const auto Rcl = param<std::vector<double>>(
        node, "visual_lite.Rcl",
        {0.00610193, -0.999863, -0.0154172, -0.00615449, 0.0153796,
         -0.999863, 0.999962, 0.00619598, -0.0060598});
    const auto Pcl = param<std::vector<double>>(
        node, "visual_lite.Pcl", {0.0194384, 0.104689, -0.0251952});
    // Rcl/Pcl map LiDAR points into camera: p_c = Rcl p_b + Pcl.
    extrinsic_.R_bc = rotationFromRcl(Rcl).transpose();
    if (Pcl.size() == 3) {
      extrinsic_.t_bc = -extrinsic_.R_bc *
                        Eigen::Vector3d(Pcl[0], Pcl[1], Pcl[2]);
    }

    if (undistort_images_) {
      const std::vector<double> distortion = {
          param<double>(node, "cam_d0", 0.0),
          param<double>(node, "cam_d1", 0.0),
          param<double>(node, "cam_d2", 0.0),
          param<double>(node, "cam_d3", 0.0)};
      cv::Mat camera_matrix = (cv::Mat_<double>(3, 3)
          << intrinsics_.fx, 0.0, intrinsics_.cx,
             0.0, intrinsics_.fy, intrinsics_.cy,
             0.0, 0.0, 1.0);
      cv::initUndistortRectifyMap(
          camera_matrix, distortion, cv::Mat(), camera_matrix,
          cv::Size(intrinsics_.width, intrinsics_.height), CV_32FC1,
          undistort_map1_, undistort_map2_);
      if (undistort_map1_.empty() || undistort_map2_.empty()) {
        throw std::runtime_error(
            "failed to initialize B-Lite undistortion maps");
      }
    }

    superlivo_b::ImageFrontendOptions frontend_options;
    frontend_options.max_features =
        param<int>(node, "visual_lite.klt_max_features", 150);
    frontend_options.min_distance_px =
        param<int>(node, "visual_lite.klt_min_distance_px", 11);
    frontend_options.patch_verify_enabled =
        param<bool>(node, "visual_lite.klt_lssd_enabled", true);
    frontend_options.verify_patch_radius =
        param<int>(node, "visual_lite.klt_lssd_patch_radius", 3);
    frontend_options.lssd_threshold =
        param<double>(node, "visual_lite.klt_lssd_threshold", 0.55);
    frontend_options.refill_to_max_features =
        param<bool>(node, "visual_lite.klt_refill_to_max_features", true);
    frontend_options.pose_prediction_enabled =
        param<bool>(node, "visual_lite.klt_pose_prediction", false);
    frontend_options.pose_prediction_fallback_standard =
        param<bool>(node, "visual_lite.klt_pose_prediction_fallback", true);
    frontend_options.pose_prediction_fallback_only =
        param<bool>(node, "visual_lite.klt_pose_prediction_fallback_only", false);
    frontend_options.forward_backward_check =
        param<bool>(node, "visual_lite.klt_forward_backward_check", false);
    {
      const std::string channel =
          param<std::string>(node, "visual_lite.klt_color_channel", "gray");
      klt_color_channel_ = 0;
      if (channel == "r" || channel == "R" || channel == "red") {
        klt_color_channel_ = 1;
      } else if (channel == "g" || channel == "G" || channel == "green") {
        klt_color_channel_ = 2;
      } else if (channel == "b" || channel == "B" || channel == "blue") {
        klt_color_channel_ = 3;
      } else if (channel == "joint" || channel == "rgb" ||
                 channel == "rgb_joint") {
        klt_color_channel_ = 4;
      }
    }
    {
      const std::string channel =
          param<std::string>(node, "visual_lite.klt_patch_channel", "auto");
      klt_patch_channel_ = 0;
      if (channel == "r" || channel == "R" || channel == "red") {
        klt_patch_channel_ = 1;
      } else if (channel == "g" || channel == "G" || channel == "green") {
        klt_patch_channel_ = 2;
      } else if (channel == "b" || channel == "B" || channel == "blue") {
        klt_patch_channel_ = 3;
      } else if (channel == "auto") {
        klt_patch_channel_ = (klt_color_channel_ == 4) ? 3 : 0;
      } else if (channel == "joint" || channel == "rgb" ||
                 channel == "rgb_joint") {
        klt_patch_channel_ = 4;
      }
    }
    frontend_options.rgb_joint_klt = (klt_color_channel_ == 4);
    {
      const std::string mode =
          param<std::string>(node, "visual_lite.klt_joint_detect", "single");
      frontend_options.rgb_joint_single_feature =
          (mode == "single" || mode == "patch" || mode == "gray" ||
           mode == "b");
      const std::string verify =
          param<std::string>(node, "visual_lite.klt_joint_verify", "single");
      frontend_options.rgb_joint_single_verify =
          (verify == "single" || verify == "patch" || verify == "gray" ||
           verify == "b");
      frontend_options.joint_lk_window =
          param<int>(node, "visual_lite.klt_joint_lk_window", 31);
      frontend_options.joint_lk_max_level =
          param<int>(node, "visual_lite.klt_joint_lk_max_level", 3);
    }
    klt_pose_prediction_ = frontend_options.pose_prediction_enabled;
    klt_pose_prediction_relative_ =
        param<bool>(node, "visual_lite.klt_pose_prediction_relative", false);
    frontend_ = std::make_unique<superlivo_b::ImageFrontend>(
        frontend_options);

    voxel_patch_enabled_ =
        param<bool>(node, "visual_lite.voxel_patch_enabled", true);
    factor_pose_enabled_ =
        param<bool>(node, "visual_lite.factor_pose_enabled", true);
    if (voxel_patch_enabled_) {
      superlivo_b::VoxelPatchMap::Options vo;
      vo.voxel_size =
          param<double>(node, "visual_lite.voxel_patch_voxel_size", 0.25);
      vo.patch_half_size =
          param<int>(node, "visual_lite.voxel_patch_half_size", 5);
      vo.search_radius =
          param<int>(node, "visual_lite.voxel_patch_search_radius", 4);
      vo.ncc_threshold =
          param<double>(node, "visual_lite.voxel_patch_ncc_threshold", 0.75);
      vo.peak_margin =
          param<double>(node, "visual_lite.voxel_patch_peak_margin", 0.03);
      vo.min_peak_separation = param<double>(
          node, "visual_lite.voxel_patch_min_peak_separation", 4.0);
      vo.max_residual_px = param<double>(
          node, "visual_lite.voxel_patch_max_residual_px", 8.0);
      vo.min_distance_px = param<double>(
          node, "visual_lite.voxel_patch_min_distance_px", 5.0);
      vo.min_texture_std = param<double>(
          node, "visual_lite.voxel_patch_min_texture_std", 8.0);
      vo.max_saturated_ratio = param<double>(
          node, "visual_lite.voxel_patch_max_saturated_ratio", 0.5);
      vo.max_entries = param<int>(
          node, "visual_lite.voxel_patch_max_entries", 20000);
      vo.min_depth =
          param<double>(node, "visual_lite.voxel_patch_min_depth", 0.3);
      vo.max_depth =
          param<double>(node, "visual_lite.voxel_patch_max_depth", 80.0);
      vo.min_track_age =
          param<int>(node, "visual_lite.voxel_patch_min_track_age", 1);
      vo.enable_spatial_cull = param<bool>(
          node, "visual_lite.voxel_patch_enable_spatial_cull", true);
      vo.spatial_cell_size = param<double>(
          node, "visual_lite.voxel_patch_spatial_cell_size", 8.0);
      vo.pre_dedup_px = param<double>(
          node, "visual_lite.voxel_patch_pre_dedup_px", 3.0);
      vo.refresh_occupied = param<bool>(
          node, "visual_lite.voxel_patch_refresh_occupied", false);
      vo.refresh_update_world = param<bool>(
          node, "visual_lite.voxel_patch_refresh_update_world", false);
      vo.adaptive_search_m = param<double>(
          node, "visual_lite.voxel_patch_adaptive_search_m", 0.0);
      vo.adaptive_search_min_px = param<int>(
          node, "visual_lite.voxel_patch_adaptive_search_min_px", 4);
      vo.adaptive_search_max_px = param<int>(
          node, "visual_lite.voxel_patch_adaptive_search_max_px", 16);
      vo.photometric_refine = param<bool>(
          node, "visual_lite.voxel_patch_photometric_refine", false);
      vo.photometric_refine_iterations = std::max(
          1, param<int>(node,
                        "visual_lite.voxel_patch_photometric_refine_iterations", 4));
      vo.photometric_refine_max_step_px = std::max(
          0.05, param<double>(
                    node, "visual_lite.voxel_patch_photometric_refine_max_step_px",
                    0.5));
      vo.photometric_refine_max_shift_px = std::max(
          0.1, param<double>(
                   node, "visual_lite.voxel_patch_photometric_refine_max_shift_px",
                   1.0));
      voxel_patch_map_ = std::make_unique<superlivo_b::VoxelPatchMap>(vo);
    }
    factor_pose_options_.min_matches =
        std::max(4, param<int>(node, "visual_lite.factor_pose_min_matches", 8));
    factor_pose_options_.max_iterations =
        std::max(1, param<int>(node, "visual_lite.factor_pose_max_iterations", 4));
    factor_pose_options_.robust_px =
        param<double>(node, "visual_lite.factor_pose_robust_px", 2.0);
    factor_pose_options_.max_rms_px =
        param<double>(node, "visual_lite.factor_pose_max_rms_px", 6.0);
    factor_pose_options_.max_pos_m =
        param<double>(node, "visual_lite.factor_pose_max_pos_m", 0.03);
    factor_pose_options_.max_rot_rad =
        param<double>(node, "visual_lite.factor_pose_max_rot_rad", 0.00872664626);
    factor_pose_options_.min_depth = options_.min_depth;
    factor_pose_options_.prior_pos_sigma_m = std::max(
        0.0, param<double>(node, "visual_lite.factor_pose_prior_pos_sigma_m", 0.0));
    factor_pose_options_.prior_rot_sigma_rad = std::max(
        0.0, param<double>(node, "visual_lite.factor_pose_prior_rot_sigma_rad", 0.0));
    factor_pose_filter_tau_s_ =
        std::max(0.0, param<double>(node, "visual_lite.factor_pose_filter_tau_s", 0.0));
    factor_pose_relocalize_search_radius_ = param<int>(
        node, "visual_lite.factor_pose_relocalize_search_radius", 0);
    factor_pose_relocalize_max_residual_px_ = param<double>(
        node, "visual_lite.factor_pose_relocalize_max_residual_px", 0.0);
    factor_pose_relocalize_min_matches_ = param<int>(
        node, "visual_lite.factor_pose_relocalize_min_matches", 0);
    voxel_patch_insert_use_refined_world_ = param<bool>(
        node, "visual_lite.voxel_patch_insert_use_refined_world", true);
    association_ray_point_ =
        param<bool>(node, "visual_lite.association_ray_point", false);
    voxel_anchor_ray_ =
        param<bool>(node, "visual_lite.voxel_anchor_ray", false);
    association_mode_ =
        param<int>(node, "visual_lite.association_mode", 0);
    association_pixel_radius_px_ =
        std::max(1.0, param<double>(node, "visual_lite.association_pixel_radius_px", 3.0));
    association_search_radius_m_ =
        std::max(0.01, param<double>(node, "visual_lite.association_search_radius_m", 0.3));
    association_max_neighbors_ =
        std::max(1, param<int>(node, "visual_lite.association_max_neighbors", 5));
    association_map_stride_ =
        std::max(1, param<int>(node, "visual_lite.association_map_stride", 3));
    association_max_map_points_ = static_cast<std::size_t>(std::max(
        1000, param<int>(node, "visual_lite.association_max_map_points", 60000)));
    // 深度聚类/时间连续性/法向门控的 3D 关联选项（默认关闭，保持旧行为）。
    association_depth_aware_ =
        param<bool>(node, "visual_lite.association_depth_aware", false);
    association_radius_px_ =
        std::max(2.0, param<double>(node, "visual_lite.association_radius_px",
                                    6.0));
    association_depth_cluster_tol_m_ =
        std::max(0.002, param<double>(
                            node, "visual_lite.association_depth_cluster_tol_m",
                            0.02));
    association_depth_max_spread_m_ =
        std::max(0.005, param<double>(
                            node, "visual_lite.association_depth_max_spread_m",
                            0.06));
    association_depth_min_points_ =
        std::max(1, param<int>(node, "visual_lite.association_depth_min_points",
                               2));
    association_temporal_depth_tol_m_ =
        std::max(0.01, param<double>(
                           node, "visual_lite.association_temporal_depth_tol_m",
                           0.10));
    association_require_temporal_ =
        param<bool>(node, "visual_lite.association_require_temporal", false);
    association_prefer_front_ =
        param<bool>(node, "visual_lite.association_prefer_front", true);
    association_normal_gating_ =
        param<bool>(node, "visual_lite.association_normal_gating", false);
    association_normal_radius_px_ =
        std::max(6.0, param<double>(node,
                                    "visual_lite.association_normal_radius_px",
                                    15.0));
    association_normal_min_cos_ =
        std::clamp(param<double>(node,
                                 "visual_lite.association_normal_min_cos", 0.8),
                   0.0, 1.0);
    association_normal_max_plane_ratio_ =
        std::clamp(param<double>(
                       node, "visual_lite.association_normal_max_plane_ratio",
                       0.2),
                   0.0, 1.0);
    voxel_use_host_pose_ =
        param<bool>(node, "visual_lite.voxel_use_host_pose", false);
    if ((voxel_patch_enabled_ || factor_pose_enabled_) && output_) {
      voxel_trace_stream_.open(output_->dir / "voxel_patch_trace.csv",
                               std::ios::out | std::ios::trunc);
      if (voxel_trace_stream_.is_open()) {
        voxel_trace_stream_
            << "frame,stamp,map_entries,scanned,attempted,matched,inserted,"
               "refine_valid,inliers,rms_px,dx_pos_m,dx_rot_rad,match_ms,reason\n"
            << std::setprecision(9);
      }
    }
    // 诊断：逐帧记录体素 patch 位姿精修前后的完整位姿/增量，供离线比对
    // 投影位姿（默认关闭，不影响生产输出）。
    dump_voxel_pose_refinement_ =
        param<bool>(node, "visual_lite.dump_voxel_pose_refinement", false);
    if (dump_voxel_pose_refinement_ && output_) {
      voxel_refinement_stream_.open(output_->dir / "voxel_pose_refinement.csv",
                                    std::ios::out | std::ios::trunc);
      if (voxel_refinement_stream_.is_open()) {
        voxel_refinement_stream_
            << "frame,image_id,header_stamp,exposure_stamp,host_stamp,source_stamp,"
               "refine_valid,reason,matched,inliers,rms_px,dx_pos_m,dx_rot_rad,"
               "source_R_colmajor9,source_p3,color_R_colmajor9,color_p3,"
               "R_delta_colmajor9,t_delta3,inserted,map_entries\n"
            << std::setprecision(12);
      }
    }
    // 诊断：逐帧导出 KLT 帧间匹配点与对应去畸变图像，供离线连线可视化。
    // 默认关闭；开启后写入 <output_dir>/klt_debug/，不影响跟踪与 PCD。
    dump_klt_matches_ = param<bool>(node, "visual_lite.dump_klt_matches", false);
    if (dump_klt_matches_ && output_) {
      klt_dump_dir_ = output_->dir / "klt_debug";
      std::filesystem::create_directories(klt_dump_dir_ / "images");
      klt_dump_stream_.open(klt_dump_dir_ / "klt_matches.csv",
                            std::ios::out | std::ios::trunc);
      if (klt_dump_stream_.is_open()) {
        klt_dump_stream_
            << "frame,image_id,prev_image_id,exposure_stamp,host_stamp,"
               "track_id,anchor_id,age,quality,prev_u,prev_v,cur_u,cur_v\n"
            << std::setprecision(9);
      }
    }
    // 启动阶段在线估计图像与 LIO 轨迹之间的时间偏差：以名义曝光时间为基准，
    // 用 KLT 当前像素与上一帧关联世界点投影的残差扫描标量偏移；有效帧足够后锁定。
    temporal_bias_enabled_ =
        param<bool>(node, "visual_lite.temporal_bias.enabled", true);
    temporal_bias_min_frames_ = std::max(
        4, param<int>(node, "visual_lite.temporal_bias.min_frames", 20));
    temporal_bias_max_frames_ = std::max(
        temporal_bias_min_frames_,
        param<int>(node, "visual_lite.temporal_bias.max_frames", 40));
    temporal_bias_max_wait_frames_ = std::max(
        temporal_bias_max_frames_,
        param<int>(node, "visual_lite.temporal_bias.max_wait_frames", 200));
    temporal_bias_min_tracks_ = std::max(
        4, param<int>(node, "visual_lite.temporal_bias.min_tracks", 25));
    temporal_bias_min_flow_px_ = param<double>(
        node, "visual_lite.temporal_bias.min_flow_px", 0.8);
    temporal_bias_min_curve_range_px_ = param<double>(
        node, "visual_lite.temporal_bias.min_curve_range_px", 0.10);
    temporal_bias_min_improvement_px_ = param<double>(
        node, "visual_lite.temporal_bias.min_improvement_px", 0.05);
    temporal_bias_max_best_residual_px_ = std::max(
        0.5, param<double>(node, "visual_lite.temporal_bias.max_best_residual_px",
                           3.0));
    temporal_bias_min_ms_ = param<double>(
        node, "visual_lite.temporal_bias.search_min_ms", -15.0);
    temporal_bias_max_ms_ = param<double>(
        node, "visual_lite.temporal_bias.search_max_ms", 25.0);
    temporal_bias_step_ms_ = std::max(
        0.25, param<double>(node, "visual_lite.temporal_bias.search_step_ms", 1.0));
    temporal_bias_max_stability_ms_ = param<double>(
        node, "visual_lite.temporal_bias.max_stability_ms", 2.5);
    max_pose_extrapolation_s_ = std::max(
        0.0, param<double>(node, "visual_lite.temporal_bias.max_pose_extrapolation_s",
                           0.04));
    pose_extrapolation_enabled_ =
        param<bool>(node, "visual_lite.temporal_bias.extrapolate_pose", true);
    if (!temporal_bias_enabled_) pose_extrapolation_enabled_ = false;
    temporal_bias_grid_.clear();
    if (temporal_bias_max_ms_ > temporal_bias_min_ms_) {
      for (double ms = temporal_bias_min_ms_;
           ms <= temporal_bias_max_ms_ + 1e-6; ms += temporal_bias_step_ms_) {
        temporal_bias_grid_.push_back(ms * 1e-3);
      }
    }
    if (temporal_bias_grid_.size() < 3) {
      temporal_bias_enabled_ = false;
    }
    if (temporal_bias_enabled_ && output_) {
      temporal_bias_stream_.open(output_->dir / "temporal_bias.csv",
                                 std::ios::out | std::ios::trunc);
      if (temporal_bias_stream_.is_open()) {
        temporal_bias_stream_
            << "frame,image_id,header_stamp,host_stamp,accepted,reason,"
               "n_pairs,median_flow_px,frame_best_dt_ms,frame_best_res_px,"
               "frame_zero_res_px,curve_range_px,aggregate_best_dt_ms,"
               "aggregate_improvement_px,applied_bias_ms,locked\n"
            << std::setprecision(9);
      }
    }
  }

  const std::string& mode() const { return mode_; }

  void submitImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (mode_ == "disabled") return;
    ++images_received_;
    last_received_header_stamp_ = rclcpp::Time(msg->header.stamp).seconds();
    try {
      auto gray_cv = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
      auto rgb_cv = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8);
      ImageFrame frame;
      frame.id = ++image_id_;
      frame.header_stamp = rclcpp::Time(msg->header.stamp).seconds();
      frame.exposure_stamp = frame.header_stamp + image_offset_;
      if (undistort_images_) {
        cv::remap(gray_cv->image, frame.gray, undistort_map1_, undistort_map2_,
                  cv::INTER_LINEAR);
        cv::remap(rgb_cv->image, frame.rgb, undistort_map1_, undistort_map2_,
                  rgb_remap_interp_);
      } else {
        frame.gray = gray_cv->image.clone();
        frame.rgb = rgb_cv->image.clone();
      }
      if (klt_color_channel_ > 0 && klt_color_channel_ <= 3 &&
          !frame.rgb.empty()) {
        cv::extractChannel(frame.rgb, frame.klt, klt_color_channel_ - 1);
      } else if (klt_color_channel_ == 4 && klt_patch_channel_ >= 1 &&
                 klt_patch_channel_ <= 3 && !frame.rgb.empty()) {
        cv::extractChannel(frame.rgb, frame.klt, klt_patch_channel_ - 1);
      } else {
        frame.klt = frame.gray;
      }
      frontend_->push(std::move(frame));
    } catch (const cv_bridge::Exception&) {
      ++image_conversion_failures_;
    }
  }

  void PostDeltaExternalObserve() override {
    if (mode_ == "disabled") return;
    auto state = eskf()->GetSysState();
    const double host_stamp = state.timestamp;
    extrap_base_R_ = state.R.R_.cast<double>();
    extrap_base_p_ = state.p.cast<double>();
    extrap_base_v_ = state.v.cast<double>();
    extrap_base_time_ = state.timestamp;
    extrap_omega_.setZero();
    {
      const auto& pstates = currentPropagationStates();
      if (!pstates.empty()) {
        const auto& last = pstates.back();
        extrap_base_time_ = last.time;
        extrap_base_R_ = last.R.cast<double>();
        extrap_base_p_ = last.p.cast<double>();
        if (pstates.size() >= 2) {
          const auto& prev = pstates[pstates.size() - 2];
          const double dt = last.time - prev.time;
          if (dt > 1e-9) {
            const Eigen::Matrix3d R_last = last.R.cast<double>();
            const Eigen::Matrix3d R_prev = prev.R.cast<double>();
            const Eigen::AngleAxisd delta_R(R_last * R_prev.transpose());
            if (std::abs(delta_R.angle()) > 1e-12) {
              extrap_omega_ = delta_R.axis() * (delta_R.angle() / dt);
            }
            extrap_base_v_ =
                (last.p.cast<double>() - prev.p.cast<double>()) / dt;
          }
        }
      }
    }
    extrap_context_valid_ = true;
    const std::uint64_t epoch = mapEpoch();
    const RuntimeVelocityState pre_visual = frame_runtime_enabled_
        ? readRuntimeVelocityState(*eskf(), true) : RuntimeVelocityState{};
    const RuntimeVelocityState propagation_end = frame_runtime_enabled_
        ? propagationEndState(currentPropagationStates()) : RuntimeVelocityState{};
    RuntimeVelocityState post_visual;
    const bool constraint_diagnostics =
        frame_runtime_enabled_ || frontend_queue_enabled_;
    bool claimed = false;
    double claim_wait = 0.0;
    std::uint64_t runtime_image_id = 0;

    auto write_runtime = [&](const std::string& reason) {
      if (!output_ || !frame_runtime_enabled_) return;
      output_->writeFrameRuntime(
          currentFrameNumber(), host_stamp, currentScanStartTime(),
          currentScanEndTime(), runtime_image_id, claimed, claim_wait,
          frontend_->queueStats(), propagation_end, pre_visual, post_visual,
          reason);
    };

    ImageFrame image;
    bool have_image = false;
    {
      // latestBefore is synchronized internally. Age is checked by the core;
      // a failed lookup is recorded as a rejection below.
      have_image = frontend_->latestBefore(host_stamp, options_.max_host_age_s,
                                           image);
    }
    const auto queue_stats = frontend_->queueStats();
    if (!have_image) {
      superlivo_b::VisualUpdateResult empty;
      empty.lio_frame = currentFrameNumber();
      if (output_) {
        output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_, 0,
                          0, 0, 0, 0, empty, "NO_IMAGE_WITHIN_AGE",
                          images_received_, last_received_header_stamp_, queue_stats);
      }
      if (constraint_diagnostics) {
        frontend_->recordConstraintResult("NO_IMAGE_WITHIN_AGE", false, false,
                                          false, false, false);
      }
      write_runtime("NO_IMAGE_WITHIN_AGE");
      return;
    }
    runtime_image_id = image.id;
    if (constraint_diagnostics) {
      claimed = frontend_->claim(image.id);
      claim_wait = frontend_->queueStats().last_claim_wait_s;
    }
    if (image.id == last_processed_image_id_) {
      if (temporal_bias_locked_) {
        image.exposure_stamp =
            image.header_stamp + image_offset_ + temporal_bias_s_;
      }
      superlivo_b::VisualUpdateResult empty;
      empty.lio_frame = currentFrameNumber();
      BodyPose duplicate_source;
      double duplicate_query_error = 0.0;
      double duplicate_source_stamp = image.exposure_stamp;
      std::string duplicate_reason;
      if (color_pcd_ && !image.rgb.empty() &&
          interpolateSourcePose(image.exposure_stamp, duplicate_source,
                                duplicate_source_stamp, duplicate_query_error,
                                duplicate_reason)) {
        RunOutput::ColorContext color;
        color.image_id = image.id;
        color.rgb = image.rgb;
        color.source = duplicate_source;
        color.extrinsic = extrinsic_;
        color.intrinsics = intrinsics_;
        if (output_) output_->setColorContext(host_stamp, std::move(color));
      }
      if (output_) {
        output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_,
                            image.id, host_stamp - image.exposure_stamp, 0, 0,
                            0, empty, "IMAGE_ALREADY_CONSUMED",
                            images_received_, last_received_header_stamp_, queue_stats);
      }
      if (constraint_diagnostics) {
        frontend_->recordConstraintResult("IMAGE_ALREADY_CONSUMED", false, false,
                                          false, false, false);
      }
      write_runtime("IMAGE_ALREADY_CONSUMED");
      return;
    }
    last_processed_image_id_ = image.id;
    if (temporal_bias_locked_) {
      image.exposure_stamp =
          image.header_stamp + image_offset_ + temporal_bias_s_;
    }

    BodyPose host{state.R.R_.cast<double>(), state.p.cast<double>()};
    std::unordered_map<std::uint64_t, cv::Point2f> predicted_uv;
    if (klt_pose_prediction_ && !prev_track_world_.empty()) {
      BodyPose pred_source = host;
      double pred_queried = image.exposure_stamp;
      double pred_error = 0.0;
      std::string pred_reason;
      if (interpolateSourcePose(image.exposure_stamp, pred_source, pred_queried,
                                pred_error, pred_reason)) {
        if (voxel_use_host_pose_ && have_last_host_ &&
            host_stamp - last_host_stamp_ > 1e-4 &&
            host_stamp - last_host_stamp_ < 0.5) {
          const double alpha = std::clamp(
              (image.exposure_stamp - last_host_stamp_) /
                  (host_stamp - last_host_stamp_), 0.0, 1.0);
          BodyPose interp;
          interp.p_wb = (1.0 - alpha) * last_host_p_wb_ + alpha * host.p_wb;
          const Eigen::Quaterniond q0(last_host_R_wb_);
          const Eigen::Quaterniond q1(host.R_wb);
          interp.R_wb = q0.slerp(alpha, q1).toRotationMatrix();
          pred_source = interp;
        } else if (voxel_use_host_pose_) {
          pred_source = host;
        }
        predicted_uv.reserve(prev_track_world_.size());
        if (klt_pose_prediction_relative_) {
          if (have_prev_source_pose_) {
            BodyPose prev_source{prev_source_R_, prev_source_p_};
            for (const auto& [track_id, p_w] : prev_track_world_) {
              const auto uv_it = prev_track_uv_.find(track_id);
              if (uv_it == prev_track_uv_.end()) continue;
              const auto proj_pred = superlivo_b::projectWorldPoint(
                  pred_source, extrinsic_, p_w, intrinsics_, options_.min_depth,
                  0);
              const auto proj_prev = superlivo_b::projectWorldPoint(
                  prev_source, extrinsic_, p_w, intrinsics_, options_.min_depth,
                  0);
              if (!proj_pred.valid || !proj_prev.valid) continue;
              const Eigen::Vector2d duv = proj_pred.uv - proj_prev.uv;
              predicted_uv.emplace(
                  track_id, uv_it->second + cv::Point2f(
                                               static_cast<float>(duv.x()),
                                               static_cast<float>(duv.y())));
            }
          }
        } else {
          for (const auto& [track_id, p_w] : prev_track_world_) {
            const auto proj = superlivo_b::projectWorldPoint(
                pred_source, extrinsic_, p_w, intrinsics_, options_.min_depth,
                0);
            if (!proj.valid) continue;
            predicted_uv.emplace(
                track_id, cv::Point2f(static_cast<float>(proj.uv.x()),
                                      static_cast<float>(proj.uv.y())));
          }
        }
      }
    }
    std::string frontend_status;
    const auto tracks =
        frontend_->track(image, frontend_status, predicted_uv);
    updateTemporalBias(image, tracks, host, host_stamp);
    if (temporal_bias_locked_) {
      image.exposure_stamp =
          image.header_stamp + image_offset_ + temporal_bias_s_;
    }
    if (dump_klt_matches_ && klt_dump_stream_.is_open()) {
      for (const auto& track : tracks) {
        if (!track.has_previous_uv) continue;
        klt_dump_stream_ << currentFrameNumber() << "," << image.id << ","
                         << last_klt_dump_image_id_ << ","
                         << image.exposure_stamp << "," << host_stamp << ","
                         << track.track_id << "," << track.anchor_id << ","
                         << track.age << "," << track.quality << ","
                         << track.previous_uv.x << "," << track.previous_uv.y
                         << "," << track.uv.x << "," << track.uv.y << "\n";
      }
      if (!image.rgb.empty()) {
        cv::Mat bgr;
        cv::cvtColor(image.rgb, bgr, cv::COLOR_RGB2BGR);
        char name[64];
        std::snprintf(name, sizeof(name), "img_%08llu.jpg",
                      static_cast<unsigned long long>(image.id));
        cv::imwrite((klt_dump_dir_ / "images" / name).string(), bgr,
                    {cv::IMWRITE_JPEG_QUALITY, 92});
      }
      last_klt_dump_image_id_ = image.id;
    }
    prev_track_uv_.clear();
    BodyPose source;
    double source_error = 0.0;
    std::string time_reason;
    double source_stamp = image.exposure_stamp;
    const bool dump_propagation = propagation_dump_enabled_ &&
        image.id >= propagation_dump_min_image_ &&
        image.id <= propagation_dump_max_image_;
    auto dump_states = [&](const std::string& reason) {
      if (!dump_propagation || !output_) return;
      output_->writePropagationStates(
          currentFrameNumber(), image.id, host_stamp, image.exposure_stamp,
          source_stamp, source_error, reason, currentScanStartTime(),
          currentScanEndTime(), currentPropagationStates());
    };
    if (!interpolateSourcePose(image.exposure_stamp, source, source_stamp,
                               source_error, time_reason)) {
      superlivo_b::VisualUpdateResult empty;
      empty.lio_frame = currentFrameNumber();
      if (output_) {
        output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_,
                            image.id, host_stamp - image.exposure_stamp,
                            source_stamp, source_error,
                            static_cast<int>(tracks.size()),
                            empty, time_reason, images_received_,
                            last_received_header_stamp_, queue_stats);
      }
      dump_states(time_reason);
      if (constraint_diagnostics) {
        frontend_->recordConstraintResult(time_reason, false, false, false,
                                          false, false);
      }
      write_runtime(time_reason);
      return;
    }
    dump_states("INTERPOLATED");

    if (voxel_use_host_pose_) {
      if (have_last_host_ && host_stamp - last_host_stamp_ > 1e-4 &&
          host_stamp - last_host_stamp_ < 0.5) {
        const double alpha = std::clamp(
            (image.exposure_stamp - last_host_stamp_) /
                (host_stamp - last_host_stamp_), 0.0, 1.0);
        BodyPose interp;
        interp.p_wb = (1.0 - alpha) * last_host_p_wb_ + alpha * host.p_wb;
        const Eigen::Quaterniond q0(last_host_R_wb_);
        const Eigen::Quaterniond q1(host.R_wb);
        interp.R_wb = q0.slerp(alpha, q1).toRotationMatrix();
        source = interp;
        source_stamp = image.exposure_stamp;
      } else {
        source = host;
        source_stamp = host_stamp;
      }
      last_host_R_wb_ = host.R_wb;
      last_host_p_wb_ = host.p_wb;
      last_host_stamp_ = host_stamp;
      have_last_host_ = true;
    }
    ObservationSet set;
    std::unordered_map<std::uint64_t, Eigen::Vector3d> matched_world;
    set.image_id = image.id;
    set.lio_frame = currentFrameNumber();
    set.map_epoch = epoch;
    set.time = {image.header_stamp, image_offset_ + temporal_bias_s_,
                image.exposure_stamp, source_stamp, host_stamp};
    set.extrinsic = extrinsic_;
    set.intrinsics = intrinsics_;
    set.has_relative_motion = true;
    set.relative_motion = RelativeMotion::fromPoses(host, source);
    set.photometric_enabled = photometric_enabled_ && !image.gray.empty();
    set.gray = image.gray;
    set.photometric_max_rms = photometric_max_rms_;
    set.photometric_split = photometric_split_;
    colored_map_->resetEpoch(epoch);
    // Split after bounded recent-candidate retrieval. Both train and holdout
    // counts refer to this same deterministic candidate set.
    set.photometric_observations = colored_map_->candidates(
        currentFrameNumber(), photometric_candidates_per_frame_);

    const auto& cloud = currentUndistortedBodyCloud();
    const bool anchors_enabled =
        anchor_store_ && anchor_store_->options().enabled;
    const auto pixel_ray_point = [&](const BodyPose& pose,
                                     const Eigen::Vector2d& uv,
                                     const Eigen::Vector3d& p_w_depth)
        -> Eigen::Vector3d {
      if (!association_ray_point_) return p_w_depth;
      const Eigen::Matrix3d R_wc = pose.R_wb * extrinsic_.R_bc;
      const Eigen::Vector3d p_wc = pose.p_wb + pose.R_wb * extrinsic_.t_bc;
      const Eigen::Vector3d p_c = R_wc.transpose() * (p_w_depth - p_wc);
      const double z = p_c.z();
      if (!std::isfinite(z) || z <= options_.min_depth) return p_w_depth;
      const Eigen::Vector3d ray_c(
          z * (uv.x() - intrinsics_.cx) / intrinsics_.fx,
          z * (uv.y() - intrinsics_.cy) / intrinsics_.fy, z);
      return R_wc * ray_c + p_wc;
    };
    if (anchors_enabled) {
      // 持久锚点模式（吸收自旧 B）：已有锚点的 track 复用首帧建立的世界
      // 坐标，产生真实跨帧残差；仅无锚点 track 用当前 LiDAR 点建立新锚点。
      anchor_store_->beginFrame();
      struct PendingAnchorObs {
        ReprojectionObservation obs;
      };
      std::vector<PendingAnchorObs> pending;
      std::vector<bool> needs_new_anchor(tracks.size(), false);
      for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const auto& track = tracks[ti];
        const auto lookup = anchor_store_->observe(
            track.anchor_id, Eigen::Vector2d(track.uv.x, track.uv.y),
            track_sigma_px_, track.quality, source, extrinsic_, intrinsics_,
            image.exposure_stamp, options_.min_depth, 0);
        if (lookup.status == superlivo_b::AnchorLookup::Status::kAccepted ||
            lookup.status == superlivo_b::AnchorLookup::Status::kWeakAccepted) {
          ReprojectionObservation obs = lookup.observation;
          obs.observation_id = track.track_id;
          obs.map_epoch = epoch;
          obs.quality = track.quality;
          pending.push_back({obs});
        } else if (lookup.status ==
                   superlivo_b::AnchorLookup::Status::kNoAnchor) {
          needs_new_anchor[ti] = true;
        }
      }
      const bool global_mismatch = anchor_store_->globalMismatchActive();
      if (!global_mismatch) {
        for (const auto& p : pending) {
          set.observations.push_back(p.obs);
          matched_world[p.obs.observation_id] = p.obs.p_w;
        }
        if (cloud && !cloud->empty()) {
          std::vector<std::optional<ReprojectionObservation>> best_per_track(
              tracks.size());
          std::vector<double> best_distance(tracks.size(), 6.0);
          for (std::size_t point_index = 0; point_index < cloud->size();
               point_index += static_cast<std::size_t>(observation_stride_)) {
            const auto& p = cloud->points[point_index];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
                !std::isfinite(p.z)) {
              continue;
            }
            const Eigen::Vector3d p_b(p.x, p.y, p.z);
            const Eigen::Vector3d p_w =
                superlivo_b::deskewedBodyPointToWorld(host, p_b);
            const auto projection = superlivo_b::projectWorldPoint(
                source, extrinsic_, p_w, intrinsics_, options_.min_depth, 0);
            if (!projection.valid) continue;
            std::size_t best_track = tracks.size();
            double nearest_distance = 6.0;
            for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
              if (!needs_new_anchor[ti]) continue;
              const double distance =
                  (projection.uv -
                   Eigen::Vector2d(tracks[ti].uv.x, tracks[ti].uv.y))
                      .norm();
              if (distance < nearest_distance) {
                nearest_distance = distance;
                best_track = ti;
              }
            }
            if (best_track == tracks.size()) continue;
            const auto& track = tracks[best_track];
            ReprojectionObservation obs;
            obs.p_w = pixel_ray_point(
                source, Eigen::Vector2d(track.uv.x, track.uv.y), p_w);
            obs.uv_observed = {track.uv.x, track.uv.y};
            obs.anchor_id = track.anchor_id;
            obs.observation_id = track.track_id;
            obs.map_epoch = epoch;
            obs.map_covariance_declared = true;
            obs.sigma_world = anchor_store_->options().sigma_anchor_m *
                              anchor_store_->options().sigma_anchor_m *
                              Eigen::Matrix3d::Identity();
            obs.sigma_track_px = track_sigma_px_;
            obs.sigma_association_px = 0.5;
            obs.quality = track.quality;
            obs.anchor_source = 3;
            obs.anchor_age_s = 0.0;
            if (!best_per_track[best_track].has_value() ||
                nearest_distance < best_distance[best_track]) {
              best_distance[best_track] = nearest_distance;
              best_per_track[best_track] = obs;
            }
          }
          for (std::size_t ti = 0; ti < best_per_track.size(); ++ti) {
            if (!best_per_track[ti]) continue;
            const auto& obs = *best_per_track[ti];
            anchor_store_->add(obs.anchor_id, obs.p_w, image.exposure_stamp, 3);
            set.observations.push_back(obs);
            matched_world[obs.observation_id] = obs.p_w;
          }
        }
      }
      anchor_store_->endFrame(image.exposure_stamp);
    } else if (cloud && !cloud->empty() && association_mode_ == 1) {
      // A-style depth association: project a recent dense local map and the
      // current sweep into the image, then for each KLT pixel gather neighbors
      // within pixel radius, filter by depth consistency and average world xyz.
      struct AssocCandidate {
        double u{0.0};
        double v{0.0};
        double depth{0.0};
        Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
      };
      const int cell_px = 8;
      auto cell_key = [&](double u, double v) {
        const std::int64_t gx =
            static_cast<std::int64_t>(std::floor(u / cell_px));
        const std::int64_t gy =
            static_cast<std::int64_t>(std::floor(v / cell_px));
        return (gx << 32) ^ (gy & 0xffffffffLL);
      };
      std::vector<AssocCandidate> map_cands;
      std::unordered_map<std::int64_t, std::vector<int>> map_grid;
      auto fill = [&](const std::vector<Eigen::Vector3d>& world_pts, int stride,
                      std::vector<AssocCandidate>& cands,
                      std::unordered_map<std::int64_t, std::vector<int>>& grid) {
        cands.clear();
        grid.clear();
        for (std::size_t pi = 0; pi < world_pts.size();
             pi += static_cast<std::size_t>(stride)) {
          const auto& p_w = world_pts[pi];
          if (!p_w.allFinite()) continue;
          const auto proj = superlivo_b::projectWorldPoint(
              source, extrinsic_, p_w, intrinsics_, options_.min_depth, 0);
          if (!proj.valid) continue;
          AssocCandidate c;
          c.u = proj.uv.x();
          c.v = proj.uv.y();
          c.depth = proj.p_c.z();
          c.p_w = p_w;
          const int idx = static_cast<int>(cands.size());
          cands.push_back(c);
          grid[cell_key(c.u, c.v)].push_back(idx);
        }
      };
      fill(association_local_map_, 1, map_cands, map_grid);
      std::vector<Eigen::Vector3d> sweep_world;
      sweep_world.reserve(cloud->size());
      for (const auto& p : cloud->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
          continue;
        sweep_world.push_back(superlivo_b::deskewedBodyPointToWorld(
            host, Eigen::Vector3d(p.x, p.y, p.z)));
      }
      std::vector<AssocCandidate> sweep_cands;
      std::unordered_map<std::int64_t, std::vector<int>> sweep_grid;
      fill(sweep_world, 1, sweep_cands, sweep_grid);

      auto gather = [&](
          const std::vector<AssocCandidate>& cands,
          const std::unordered_map<std::int64_t, std::vector<int>>& grid,
          const Eigen::Vector2d& uv, Eigen::Vector3d* out_anchor) -> bool {
        const int gx = static_cast<int>(std::floor(uv.x() / cell_px));
        const int gy = static_cast<int>(std::floor(uv.y() / cell_px));
        struct Neighbor {
          double dist_px;
          double depth;
          Eigen::Vector3d p_w;
        };
        std::vector<Neighbor> near;
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            const std::int64_t key =
                (static_cast<std::int64_t>(gx + dx) << 32) ^
                (static_cast<std::int64_t>(gy + dy) & 0xffffffffLL);
            const auto it = grid.find(key);
            if (it == grid.end()) continue;
            for (const int idx : it->second) {
              const auto& c = cands[idx];
              const double d = std::hypot(c.u - uv.x(), c.v - uv.y());
              if (d > association_pixel_radius_px_) continue;
              near.push_back({d, c.depth, c.p_w});
            }
          }
        }
        if (near.empty()) return false;
        std::vector<double> depths;
        depths.reserve(near.size());
        for (const auto& n : near) depths.push_back(n.depth);
        std::sort(depths.begin(), depths.end());
        const double median_depth = depths[depths.size() / 2];
        std::vector<Neighbor> consistent;
        for (const auto& n : near) {
          if (std::abs(n.depth - median_depth) <=
              association_search_radius_m_) {
            consistent.push_back(n);
          }
        }
        if (consistent.empty()) return false;
        std::sort(consistent.begin(), consistent.end(),
                  [](const Neighbor& a, const Neighbor& b) {
                    return a.dist_px < b.dist_px;
                  });
        if (static_cast<int>(consistent.size()) >
            association_max_neighbors_) {
          consistent.resize(
              static_cast<std::size_t>(association_max_neighbors_));
        }
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (const auto& n : consistent) sum += n.p_w;
        *out_anchor = sum / static_cast<double>(consistent.size());
        return out_anchor->allFinite();
      };

      for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
        const Eigen::Vector2d uv(tracks[ti].uv.x, tracks[ti].uv.y);
        Eigen::Vector3d anchor = Eigen::Vector3d::Zero();
        if (!gather(map_cands, map_grid, uv, &anchor) &&
            !gather(sweep_cands, sweep_grid, uv, &anchor)) {
          continue;
        }
        const auto& track = tracks[ti];
        ReprojectionObservation obs;
        obs.p_w = anchor;
        obs.uv_observed = uv;
        obs.anchor_id = track.anchor_id;
        obs.observation_id = track.track_id;
        obs.map_epoch = epoch;
        obs.map_covariance_declared = true;
        obs.sigma_world =
            map_sigma_m_ * map_sigma_m_ * Eigen::Matrix3d::Identity();
        obs.sigma_track_px = track_sigma_px_;
        obs.sigma_association_px = 0.5;
        obs.quality = track.quality;
        obs.anchor_source = 1;
        set.observations.push_back(obs);
        matched_world[obs.observation_id] = obs.p_w;
      }
    } else if (cloud && !cloud->empty()) {
      if (!association_depth_aware_) {
        // Match KLT pixels to projections of current scan points. The associated
        // LiDAR point only supplies depth; the world point is placed on the
        // tracked pixel's camera ray so that the template center and the 3D
        // anchor are consistent (no lateral projection offset).
        std::vector<std::optional<ReprojectionObservation>> best_per_track(
            tracks.size());
        std::vector<double> best_distance(tracks.size(), 6.0);
        for (std::size_t point_index = 0; point_index < cloud->size();
             point_index += static_cast<std::size_t>(observation_stride_)) {
          const auto& p = cloud->points[point_index];
          if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
              !std::isfinite(p.z)) {
            continue;
          }
          const Eigen::Vector3d p_b(p.x, p.y, p.z);
          // scan_undistort_full_ is already deskewed to the scan-end/host body
          // frame. Its fixed world point uses the host posterior; only the
          // projection source pose moves to image time.
          const Eigen::Vector3d p_w =
              superlivo_b::deskewedBodyPointToWorld(host, p_b);
          const auto projection = superlivo_b::projectWorldPoint(
              source, extrinsic_, p_w, intrinsics_, options_.min_depth, 0);
          if (!projection.valid) continue;

          std::size_t best_track = tracks.size();
          double nearest_distance = 6.0;
          for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
            const double distance =
                (projection.uv -
                 Eigen::Vector2d(tracks[ti].uv.x, tracks[ti].uv.y))
                    .norm();
            if (distance < nearest_distance) {
              nearest_distance = distance;
              best_track = ti;
            }
          }
          if (best_track == tracks.size()) continue;
          const auto& track = tracks[best_track];
          ReprojectionObservation obs;
          obs.p_w = pixel_ray_point(
              source, Eigen::Vector2d(track.uv.x, track.uv.y), p_w);
          obs.uv_observed = {track.uv.x, track.uv.y};
          obs.anchor_id = track.anchor_id;
          obs.observation_id = track.track_id;
          obs.map_epoch = epoch;
          obs.map_covariance_declared = true;
          obs.sigma_world =
              map_sigma_m_ * map_sigma_m_ * Eigen::Matrix3d::Identity();
          obs.sigma_track_px = track_sigma_px_;
          obs.sigma_association_px = 0.5;
          obs.quality = track.quality;
          obs.anchor_source = 1;
          if (!best_per_track[best_track].has_value() ||
              nearest_distance < best_distance[best_track]) {
            best_distance[best_track] = nearest_distance;
            best_per_track[best_track] = obs;
          }
        }
        for (std::size_t ti = 0; ti < best_per_track.size(); ++ti) {
          if (!best_per_track[ti]) continue;
          auto obs = *best_per_track[ti];
          obs.quality = tracks[ti].quality;
          set.observations.push_back(obs);
          matched_world[obs.observation_id] =
              voxel_anchor_ray_
                  ? pixel_ray_point(source, obs.uv_observed, obs.p_w)
                  : obs.p_w;
        }
      } else {
        // 深度感知关联：对每个 KLT 像素收集投影邻域内的多个 LiDAR 点，
        // 按深度聚类后结合上一帧预测深度/前表面/局部法向选择，避免在倾斜
        // 视角下用单个最近 2D 点误选立体字侧面或背景深度。
        struct AssocCandidate {
          double depth{0.0};
          double pixel_dist{0.0};
          Eigen::Vector3d p_w{Eigen::Vector3d::Zero()};
        };
        struct AssocCluster {
          std::vector<AssocCandidate> pts;
          double median_depth{0.0};
          double spread{0.0};
          double min_dist{0.0};
        };
        const double assoc_radius = association_radius_px_;
        std::vector<std::vector<AssocCandidate>> candidates(tracks.size());
        std::vector<std::vector<AssocCandidate>> normal_candidates;
        if (association_normal_gating_) normal_candidates.resize(tracks.size());
        for (std::size_t point_index = 0; point_index < cloud->size();
             point_index += static_cast<std::size_t>(observation_stride_)) {
          const auto& p = cloud->points[point_index];
          if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
              !std::isfinite(p.z)) {
            continue;
          }
          const Eigen::Vector3d p_b(p.x, p.y, p.z);
          const Eigen::Vector3d p_w =
              superlivo_b::deskewedBodyPointToWorld(host, p_b);
          const auto projection = superlivo_b::projectWorldPoint(
              source, extrinsic_, p_w, intrinsics_, options_.min_depth, 0);
          if (!projection.valid) continue;
          const double depth = projection.p_c.z();
          if (!std::isfinite(depth)) continue;
          for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
            const double distance =
                (projection.uv -
                 Eigen::Vector2d(tracks[ti].uv.x, tracks[ti].uv.y))
                    .norm();
            if (distance <= assoc_radius) {
              candidates[ti].push_back({depth, distance, p_w});
            }
            if (association_normal_gating_ &&
                distance <= association_normal_radius_px_) {
              normal_candidates[ti].push_back({depth, distance, p_w});
            }
          }
        }
        const auto make_clusters =
            [&](std::vector<AssocCandidate>& cand) {
              std::vector<AssocCluster> clusters;
              if (cand.empty()) return clusters;
              std::sort(cand.begin(), cand.end(),
                        [](const AssocCandidate& a, const AssocCandidate& b) {
                          return a.depth < b.depth;
                        });
              std::size_t i = 0;
              while (i < cand.size()) {
                std::size_t j = i + 1;
                while (j < cand.size() &&
                       cand[j].depth - cand[j - 1].depth <=
                           association_depth_cluster_tol_m_) {
                  ++j;
                }
                AssocCluster cl;
                cl.pts.assign(cand.begin() + static_cast<std::ptrdiff_t>(i),
                              cand.begin() + static_cast<std::ptrdiff_t>(j));
                cl.median_depth = cl.pts[cl.pts.size() / 2].depth;
                cl.spread = cl.pts.back().depth - cl.pts.front().depth;
                cl.min_dist = cl.pts.front().pixel_dist;
                for (const auto& c : cl.pts) {
                  cl.min_dist = std::min(cl.min_dist, c.pixel_dist);
                }
                clusters.push_back(std::move(cl));
                i = j;
              }
              return clusters;
            };
        const auto plane_normal = [](const std::vector<AssocCandidate>& pts,
                                     Eigen::Vector3d& normal,
                                     double& ratio) -> bool {
          if (pts.size() < 4) return false;
          Eigen::Vector3d mean = Eigen::Vector3d::Zero();
          for (const auto& c : pts) mean += c.p_w;
          mean /= static_cast<double>(pts.size());
          Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
          for (const auto& c : pts) {
            const Eigen::Vector3d d = c.p_w - mean;
            cov += d * d.transpose();
          }
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
          if (es.info() != Eigen::Success) return false;
          const Eigen::Vector3d ev = es.eigenvalues();
          if (!(ev(1) > 1e-10)) return false;
          ratio = ev(0) / ev(1);
          normal = es.eigenvectors().col(0);
          if (!normal.allFinite() || normal.norm() < 1e-9) return false;
          normal.normalize();
          return true;
        };
        const Eigen::Matrix3d R_wc = source.R_wb * extrinsic_.R_bc;
        const Eigen::Vector3d p_wc =
            source.p_wb + source.R_wb * extrinsic_.t_bc;
        for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
          const auto& track = tracks[ti];
          auto clusters = make_clusters(candidates[ti]);
          std::vector<AssocCluster> valid;
          for (auto& cl : clusters) {
            if (cl.pts.size() >=
                    static_cast<std::size_t>(association_depth_min_points_) &&
                cl.spread <= association_depth_max_spread_m_) {
              valid.push_back(std::move(cl));
            }
          }
          if (valid.empty()) continue;

          bool has_prev = false;
          double z_pred = 0.0;
          const auto prev_it = prev_track_world_.find(track.track_id);
          if (prev_it != prev_track_world_.end()) {
            const Eigen::Vector3d p_c =
                R_wc.transpose() * (prev_it->second - p_wc);
            if (std::isfinite(p_c.z()) && p_c.z() > options_.min_depth) {
              has_prev = true;
              z_pred = p_c.z();
            }
          }
          int chosen = -1;
          if (has_prev) {
            double best_diff = std::numeric_limits<double>::infinity();
            for (std::size_t k = 0; k < valid.size(); ++k) {
              const double diff =
                  std::abs(valid[k].median_depth - z_pred);
              if (diff < best_diff) {
                best_diff = diff;
                chosen = static_cast<int>(k);
              }
            }
            if (best_diff > association_temporal_depth_tol_m_) chosen = -1;
          }
          if (chosen < 0) {
            if (has_prev && association_require_temporal_) continue;
            if (association_prefer_front_) {
              double best_depth =
                  std::numeric_limits<double>::infinity();
              for (std::size_t k = 0; k < valid.size(); ++k) {
                if (valid[k].median_depth < best_depth) {
                  best_depth = valid[k].median_depth;
                  chosen = static_cast<int>(k);
                }
              }
            } else {
              std::size_t best_count = 0;
              double best_dist = std::numeric_limits<double>::infinity();
              for (std::size_t k = 0; k < valid.size(); ++k) {
                if (valid[k].pts.size() > best_count ||
                    (valid[k].pts.size() == best_count &&
                     valid[k].min_dist < best_dist)) {
                  best_count = valid[k].pts.size();
                  best_dist = valid[k].min_dist;
                  chosen = static_cast<int>(k);
                }
              }
            }
          }
          if (chosen < 0) continue;
          const auto& sel = valid[static_cast<std::size_t>(chosen)];

          if (association_normal_gating_) {
            auto nclusters = make_clusters(normal_candidates[ti]);
            int dom = -1;
            std::size_t dom_count = 0;
            for (std::size_t k = 0; k < nclusters.size(); ++k) {
              if (nclusters[k].pts.size() > dom_count) {
                dom_count = nclusters[k].pts.size();
                dom = static_cast<int>(k);
              }
            }
            Eigen::Vector3d n_sel = Eigen::Vector3d::Zero();
            Eigen::Vector3d n_dom = Eigen::Vector3d::Zero();
            double ratio_sel = 1.0;
            double ratio_dom = 1.0;
            const bool ok_sel = plane_normal(sel.pts, n_sel, ratio_sel);
            const bool ok_dom =
                dom >= 0 &&
                plane_normal(nclusters[static_cast<std::size_t>(dom)].pts,
                             n_dom, ratio_dom);
            if (ok_sel && ok_dom &&
                ratio_sel <= association_normal_max_plane_ratio_ &&
                ratio_dom <= association_normal_max_plane_ratio_ &&
                std::abs(n_sel.dot(n_dom)) <
                    association_normal_min_cos_) {
              continue;
            }
          }

          std::size_t best_pt = 0;
          for (std::size_t k = 1; k < sel.pts.size(); ++k) {
            if (sel.pts[k].pixel_dist < sel.pts[best_pt].pixel_dist) {
              best_pt = k;
            }
          }
          const auto& cand = sel.pts[best_pt];
          ReprojectionObservation obs;
          obs.p_w = pixel_ray_point(
              source, Eigen::Vector2d(track.uv.x, track.uv.y), cand.p_w);
          obs.uv_observed = {track.uv.x, track.uv.y};
          obs.anchor_id = track.anchor_id;
          obs.observation_id = track.track_id;
          obs.map_epoch = epoch;
          obs.map_covariance_declared = true;
          obs.sigma_world =
              map_sigma_m_ * map_sigma_m_ * Eigen::Matrix3d::Identity();
          obs.sigma_track_px = track_sigma_px_;
          obs.sigma_association_px = 0.5;
          obs.quality = track.quality;
          obs.anchor_source = 1;
          set.observations.push_back(obs);
          matched_world[obs.observation_id] =
              voxel_anchor_ray_
                  ? pixel_ray_point(source, obs.uv_observed, obs.p_w)
                  : obs.p_w;
        }
      }
    }

    if (association_mode_ == 1 && cloud) {
      for (std::size_t pi = 0; pi < cloud->size();
           pi += static_cast<std::size_t>(association_map_stride_)) {
        const auto& p = cloud->points[pi];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
          continue;
        association_local_map_.push_back(
            superlivo_b::deskewedBodyPointToWorld(
                host, Eigen::Vector3d(p.x, p.y, p.z)));
      }
      if (association_local_map_.size() > association_max_map_points_) {
        const std::size_t drop =
            association_local_map_.size() - association_max_map_points_;
        association_local_map_.erase(
            association_local_map_.begin(),
            association_local_map_.begin() +
                static_cast<std::ptrdiff_t>(drop));
      }
    }

    BodyPose color_source = source;
    bool color_has_pose_delta = false;
    Eigen::Matrix3d color_R_delta = Eigen::Matrix3d::Identity();
    Eigen::Vector3d color_t_delta = Eigen::Vector3d::Zero();
    const bool joint_rgb_patch =
        klt_color_channel_ == 4 && klt_patch_channel_ == 4;
    const cv::Mat& patch_image =
        joint_rgb_patch ? image.rgb
                        : (image.klt.empty() ? image.gray : image.klt);
    if (voxel_patch_map_ && mode_ == "enabled" && !patch_image.empty()) {
      superlivo_b::VoxelPatchMap::MatchStats voxel_stats;
      Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
      T_wc.block<3, 3>(0, 0) = source.R_wb * extrinsic_.R_bc;
      T_wc.block<3, 1>(0, 3) =
          source.p_wb + source.R_wb * extrinsic_.t_bc;
      auto voxel_matches = voxel_patch_map_->match(
          patch_image, T_wc, intrinsics_.fx, intrinsics_.fy, intrinsics_.cx,
          intrinsics_.cy, &voxel_stats);

      superlivo_b::VoxelPoseRefinement refinement;
      if (factor_pose_enabled_) {
        refinement = superlivo_b::refinePoseWithVoxelPatches(
            voxel_matches, source, extrinsic_, intrinsics_,
            factor_pose_options_);
        const int reloc_min_matches =
            factor_pose_relocalize_min_matches_ > 0
                ? factor_pose_relocalize_min_matches_
                : factor_pose_options_.min_matches;
        if (factor_pose_relocalize_search_radius_ >
                voxel_patch_map_->options().search_radius &&
            (!refinement.valid ||
             static_cast<int>(voxel_matches.size()) < reloc_min_matches)) {
          superlivo_b::VoxelPatchMap::MatchStats reloc_stats;
          auto reloc_matches = voxel_patch_map_->match(
              patch_image, T_wc, intrinsics_.fx, intrinsics_.fy,
              intrinsics_.cx, intrinsics_.cy, &reloc_stats,
              factor_pose_relocalize_search_radius_,
              factor_pose_relocalize_max_residual_px_);
          auto reloc_refinement = superlivo_b::refinePoseWithVoxelPatches(
              reloc_matches, source, extrinsic_, intrinsics_,
              factor_pose_options_);
          if (reloc_refinement.valid ||
              reloc_matches.size() > voxel_matches.size()) {
            voxel_matches = std::move(reloc_matches);
            voxel_stats = reloc_stats;
            refinement = reloc_refinement;
          }
        }
        if (refinement.valid) {
          Eigen::Matrix3d R_delta = refinement.R_delta;
          Eigen::Vector3d t_delta = refinement.t_delta;
          if (factor_pose_filter_tau_s_ > 0.0) {
            if (!factor_pose_filter_has_) {
              factor_pose_filtered_R_ = R_delta;
              factor_pose_filtered_t_ = t_delta;
              factor_pose_filter_has_ = true;
            } else {
              const double dt = std::clamp(
                  image.exposure_stamp - factor_pose_filter_last_stamp_, 0.0, 0.5);
              const double alpha =
                  1.0 - std::exp(-dt / factor_pose_filter_tau_s_);
              factor_pose_filtered_t_ =
                  (1.0 - alpha) * factor_pose_filtered_t_ + alpha * t_delta;
              const Eigen::Matrix3d dR =
                  factor_pose_filtered_R_.transpose() * R_delta;
              const Eigen::AngleAxisd aa(dR);
              if (aa.angle() > 0.0) {
                const Eigen::Matrix3d step =
                    Eigen::AngleAxisd(alpha * aa.angle(), aa.axis())
                        .toRotationMatrix();
                factor_pose_filtered_R_ = factor_pose_filtered_R_ * step;
              }
            }
            factor_pose_filter_last_stamp_ = image.exposure_stamp;
            R_delta = factor_pose_filtered_R_;
            t_delta = factor_pose_filtered_t_;
          }
          color_source.R_wb = R_delta * source.R_wb;
          color_source.p_wb = R_delta * source.p_wb + t_delta;
          color_has_pose_delta = true;
          color_R_delta = R_delta;
          color_t_delta = t_delta;
        }
      }
      voxel_patch_map_->noteMatches(voxel_matches, image.exposure_stamp);

      int inserted = 0;
      const int min_track_age =
          voxel_patch_map_->options().min_track_age;
      for (const auto& track : tracks) {
        if (track.age < min_track_age) continue;
        const auto it = matched_world.find(track.track_id);
        if (it == matched_world.end()) continue;
        // Store new patches using the raw map coordinates so the persistent
        // map frame stays fixed at its creation-time anchor.
        Eigen::Vector3d p_insert = it->second;
        if (voxel_patch_insert_use_refined_world_ && refinement.valid) {
          p_insert = color_R_delta * p_insert + color_t_delta;
        }
        const auto status = voxel_patch_map_->insert(
            static_cast<int>(track.track_id), p_insert, patch_image,
            track.uv.x, track.uv.y, image.exposure_stamp);
        if (status == superlivo_b::VoxelPatchMap::InsertStatus::kInserted) {
          ++inserted;
        }
      }
      if (voxel_trace_stream_.is_open()) {
        voxel_trace_stream_
            << currentFrameNumber() << ',' << image.exposure_stamp << ','
            << voxel_stats.map_entries << ',' << voxel_stats.scanned_entries
            << ',' << voxel_stats.attempted << ',' << voxel_stats.matched
            << ',' << inserted << ',' << (refinement.valid ? 1 : 0) << ','
            << refinement.inliers << ',' << refinement.rms_px << ','
            << refinement.dx_pos_m << ',' << refinement.dx_rot_rad << ','
            << voxel_stats.match_ms << ',' << refinement.reason << '\n';
      }
      if (voxel_refinement_stream_.is_open()) {
        const auto write_mat = [this](const Eigen::Matrix3d& M) {
          for (int c = 0; c < 3; ++c) {
            for (int r = 0; r < 3; ++r) {
              if (r || c) voxel_refinement_stream_ << ';';
              voxel_refinement_stream_ << M(r, c);
            }
          }
        };
        const auto write_vec = [this](const Eigen::Vector3d& v) {
          voxel_refinement_stream_ << v.x() << ';' << v.y() << ';' << v.z();
        };
        voxel_refinement_stream_
            << currentFrameNumber() << ',' << image.id << ','
            << image.header_stamp << ',' << image.exposure_stamp << ','
            << host_stamp << ',' << source_stamp << ','
            << (refinement.valid ? 1 : 0) << ",\"" << refinement.reason << "\","
            << voxel_stats.matched << ',' << refinement.inliers << ','
            << refinement.rms_px << ',' << refinement.dx_pos_m << ','
            << refinement.dx_rot_rad << ',';
        write_mat(source.R_wb);
        voxel_refinement_stream_ << ',';
        write_vec(source.p_wb);
        voxel_refinement_stream_ << ',';
        write_mat(color_source.R_wb);
        voxel_refinement_stream_ << ',';
        write_vec(color_source.p_wb);
        voxel_refinement_stream_ << ',';
        write_mat(color_R_delta);
        voxel_refinement_stream_ << ',';
        write_vec(color_t_delta);
        voxel_refinement_stream_ << ',' << inserted << ','
                                 << voxel_stats.map_entries << '\n';
      }
    }
    if (rot_refine_enabled_ && rot_estimator_ && rot_refiner_) {
      // 吸收自旧 B：相邻帧 KLT 对应 + LIO 基线平移估计相对旋转，经滑窗
      // 先验/平滑校正后输出 odom_rot_refined.tum（位置不修改）。
      const Eigen::Matrix3d& R_bc = extrinsic_.R_bc;
      const auto camera_pose = [&](const BodyPose& body) {
        return std::make_pair(body.R_wb * R_bc,
                              body.p_wb + body.R_wb * extrinsic_.t_bc);
      };
      if (has_previous_image_pose_) {
        std::vector<Eigen::Vector2d> previous_uv;
        std::vector<Eigen::Vector2d> current_uv;
        for (const auto& track : tracks) {
          if (!track.has_previous_uv) continue;
          previous_uv.emplace_back(track.previous_uv.x, track.previous_uv.y);
          current_uv.emplace_back(track.uv.x, track.uv.y);
        }
        const auto [R_wc_current, p_wc_current] = camera_pose(source);
        const auto [R_wc_previous, p_wc_previous] =
            camera_pose(previous_image_pose_);
        (void)R_wc_previous;
        const Eigen::Vector3d t_c =
            R_wc_current.transpose() * (p_wc_previous - p_wc_current);
        const auto estimate =
            rot_estimator_->estimate(previous_uv, current_uv, t_c);
        Eigen::Vector3d r_vis_body = Eigen::Vector3d::Zero();
        const bool usable = estimate.usable;
        if (usable) {
          const Eigen::Matrix3d R_b2b1_vis =
              R_bc * estimate.R * R_bc.transpose();
          const Eigen::AngleAxisd aa(R_b2b1_vis);
          r_vis_body = aa.angle() * aa.axis();
        }
        const Eigen::Matrix3d Cw =
            superlivo_b::RotationRefiner::isotropicWhitening(rot_sigma_deg_);
        rot_refiner_->addFrame(source.R_wb, r_vis_body, Cw, usable);
        if (usable) {
          last_refined_R_ = rot_refiner_->correctedRotation();
          last_refined_valid_ = true;
        }
      } else {
        rot_refiner_->addFrame(source.R_wb, Eigen::Vector3d::Zero(),
                               Eigen::Matrix3d::Identity(), false);
      }
      previous_image_pose_ = source;
      previous_image_stamp_ = image.exposure_stamp;
      has_previous_image_pose_ = true;
    }
    if (output_ && track_dump_enabled_) {
      output_->writeTracks(currentFrameNumber(), image.id,
                           image.exposure_stamp, tracks, host_stamp,
                           source_stamp, epoch, matched_world);
    }

    if (color_pcd_ && !image.rgb.empty()) {
      RunOutput::ColorContext color;
      color.image_id = image.id;
      color.rgb = image.rgb;
      color.source = color_source;
      color.extrinsic = extrinsic_;
      color.intrinsics = intrinsics_;
      color.has_pose_delta = color_has_pose_delta;
      color.R_delta = color_R_delta;
      color.t_delta = color_t_delta;
      if (output_) output_->setColorContext(host_stamp, std::move(color));
    }

    // PostDeltaExternalObserve is called exactly once per trusted frame.
    superlivo_b::UpdateOptions frame_options = options_;
    superlivo_b::runtime::VisualCommitPolicy::Decision policy_decision;
    if (commit_policy_.options().enabled && mode_ == "enabled") {
      const auto lidar_information = currentLidarInformation();
      const Eigen::Matrix<double, 6, 6> lidar_H =
          lidar_information.H.cast<double>();
      policy_decision = commit_policy_.decide(lidar_information.valid, lidar_H);
      frame_options.max_pose_translation_delta_m =
          policy_decision.max_translation_delta_m;
      frame_options.max_pose_rotation_delta_deg =
          policy_decision.max_rotation_delta_deg;
      if (commit_policy_stream_.is_open()) {
        commit_policy_stream_
            << currentFrameNumber() << ',' << (policy_decision.degraded ? 1 : 0)
            << ',' << (policy_decision.lidar_information_used ? 1 : 0) << ','
            << policy_decision.analysis.min_eigen_ratio << ','
            << policy_decision.analysis.condition_number << ','
            << policy_decision.max_translation_delta_m << ','
            << policy_decision.max_rotation_delta_deg << ','
            << policy_decision.reason << '\n';
      }
    }
    auto result = superlivo_b::EskfVisualUpdater::apply(
        *eskf(), set, epoch, frame_options);
    if (frame_runtime_enabled_) {
      post_visual = readRuntimeVelocityState(*eskf(), true);
    }

    std::size_t map_added = 0;
    std::size_t map_build_candidates = 0;
    if (photometric_enabled_ && !image.gray.empty() && cloud && !cloud->empty()) {
      // p_w was defined with the pre-visual-update host. Do not transform the
      // same deskewed cloud again with a post-update host or another delta.
      for (std::size_t pi = 0; pi < cloud->size();
           pi += static_cast<std::size_t>(map_build_stride_)) {
        if (map_added >= map_build_max_added_) break;
        const auto& p = cloud->points[pi];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          continue;
        }
        ++map_build_candidates;
        const Eigen::Vector3d p_b(p.x, p.y, p.z);
        const Eigen::Vector3d p_w =
            superlivo_b::deskewedBodyPointToWorld(host, p_b);
        PhotometricObservation item;
        if (makePhotometricMapItem(
                image.gray, image.rgb, source, extrinsic_, intrinsics_, p_w,
                currentFrameNumber(), source_stamp, epoch, ++next_anchor_id_,
                patch_build_options_, item)) {
          if (colored_map_->add(item)) ++map_added;
        }
      }
    }

    prev_track_world_ = matched_world;
    prev_track_uv_.clear();
    for (const auto& track : tracks) {
      if (prev_track_world_.find(track.track_id) != prev_track_world_.end()) {
        prev_track_uv_[track.track_id] = track.uv;
      }
    }
    prev_source_R_ = source.R_wb;
    prev_source_p_ = source.p_wb;
    prev_source_stamp_ = source_stamp;
    prev_shift_v_ = extrap_base_v_;
    prev_shift_omega_ = extrap_omega_;
    have_prev_source_pose_ = true;
    if (output_) {
      output_->photometric_candidates += result.photometric_candidate_patches;
      output_->photometric_accepted += result.photometric_accepted_patches;
      output_->photometric_rejected += result.photometric_rejected_patches;
      output_->photometric_budget_skipped += result.photometric_budget_skipped;
      output_->photometric_samples += result.photometric_samples;
      output_->map_build_candidates += map_build_candidates;
      output_->map_build_added += map_added;
      output_->visual_map_size = colored_map_->size();
      const std::string reason = result.reason + ";" + frontend_status;
      output_->writeFrame(currentFrameNumber(), host_stamp, epoch, mode_,
                          image.id, host_stamp - image.exposure_stamp,
                          image.exposure_stamp, source_error,
                          static_cast<int>(tracks.size()), result, reason,
                          images_received_, last_received_header_stamp_, queue_stats);
      if (constraint_diagnostics) {
        frontend_->recordConstraintResult(
            result.reason, result.attempted, result.applied, result.accepted,
            result.rolled_back, result.shadow);
      }
      write_runtime(result.reason + ";" + frontend_status);
      output_->writePhotometricSampleRecords(currentFrameNumber(), result);
      output_->writePhotometricHoldoutFrame(currentFrameNumber(), result);
      if (export_information_) {
        const auto lidar_information = currentLidarInformation();
        Eigen::Matrix<double, 6, 6> vision_H =
            Eigen::Matrix<double, 6, 6>::Zero();
        if (result.H_pose.allFinite()) vision_H = result.H_pose;
        output_->writeInformation(
            currentFrameNumber(), host_stamp, image.id,
            result.accepted_observations >= options_.min_observations,
            lidar_information, host.R_wb, host.p_wb, result.P_before,
            vision_H);
        output_->writeInformationModalities(currentFrameNumber(), host_stamp,
                                            result);
      }
      if (result.applied || result.rolled_back ||
          currentFrameNumber() % std::max(1, audit_every_n_) == 0) {  // NOLINT
        std::string error;
        superlivo_b::writeVisualUpdateAudit(
            output_->dir / "visual_audit",
            "f" + std::to_string(currentFrameNumber()), result, error);
      }
    }
  }

  void onLioOutput(const OutputData& data) override {
    if (!output_) return;
    output_->writePose(data.state);
    if (rot_refine_enabled_ && last_refined_valid_) {
      output_->writeRotRefined(data.state.timestamp, last_refined_R_,
                               data.state.p.cast<double>());
    }
  }

  void closeTraceStreams() {
    if (voxel_trace_stream_.is_open()) {
      voxel_trace_stream_.flush();
      voxel_trace_stream_.close();
    }
    if (voxel_refinement_stream_.is_open()) {
      voxel_refinement_stream_.flush();
      voxel_refinement_stream_.close();
    }
  }

  void onDenseCloudPose(const BASIC::CloudPtr& cloud, double stamp, double,
                        const BASIC::SE3& T_wb) override {
    if (!output_) return;
    const bool bilinear = output_->color_bilinear_;
    const bool occlusion = output_->color_occlusion_;
    const double depth_tolerance = output_->color_depth_tolerance_;
    const double depth_edge_threshold = output_->color_depth_edge_threshold_m_;
    RunOutput* output = output_;
    if (color_worker_) {
      // 异步着色：按 FIFO 顺序执行，任务队列不丢帧；调用前由 main drain。
      auto cloud_copy = cloud;
      const auto world_pose = T_wb;
      color_worker_->submit(
          [output, cloud_copy, stamp, world_pose, bilinear, occlusion,
           depth_tolerance, depth_edge_threshold]() {
            output->addDense(stamp, cloud_copy, world_pose, bilinear,
                             occlusion, depth_tolerance,
                             depth_edge_threshold);
          });
      return;
    }
    output_->addDense(stamp, cloud, T_wb, bilinear, occlusion,
                      depth_tolerance, depth_edge_threshold);
  }

 private:
  static double medianVectorNorm(
      const std::vector<Eigen::Vector2d>& values) {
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

  static double medianOf(std::vector<double> values) {
    if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
    const size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + mid, values.end());
    const double hi = values[mid];
    if (values.size() % 2 == 1) return hi;
    const double lo =
        *std::max_element(values.begin(), values.begin() + mid);
    return 0.5 * (lo + hi);
  }

  bool loadPoseSamples(std::string& reason) {
    const auto& states = currentPropagationStates();
    std::vector<superlivo_b::runtime::TimedPoseSample> samples;
    samples.reserve(states.size());
    for (const auto& state : states) {
      superlivo_b::runtime::TimedPoseSample sample;
      sample.time = state.time;
      sample.R_wb = state.R.cast<double>();
      sample.p_wb = state.p.cast<double>();
      samples.push_back(sample);
    }
    pose_front_time_ = samples.empty() ? 0.0 : samples.front().time;
    pose_back_time_ = samples.empty() ? 0.0 : samples.back().time;
    return pose_buffer_.load(std::move(samples), reason);
  }

  bool queryPoseFromLoaded(double stamp, BodyPose& pose,
                           double& queried_stamp, double& error,
                           std::string& reason) {
    if (pose_extrapolation_enabled_ && extrap_context_valid_ &&
        !currentPropagationStates().empty() &&
        stamp > pose_back_time_ + 1e-9) {
      const double dt = stamp - extrap_base_time_;
      if (dt >= 0.0 && dt <= max_pose_extrapolation_s_ + 1e-9) {
        Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
        const double wnorm = extrap_omega_.norm();
        if (wnorm > 1e-12) {
          dR = Eigen::AngleAxisd(wnorm * dt, extrap_omega_ / wnorm)
                   .toRotationMatrix();
        }
        pose.R_wb = dR * extrap_base_R_;
        pose.p_wb = extrap_base_p_ + extrap_base_v_ * dt;
        queried_stamp = stamp;
        error = 0.0;
        reason = "EXTRAPOLATED";
        return true;
      }
      reason = "EXTRAPOLATION_OUT_OF_RANGE";
      return false;
    }
    const auto result = pose_buffer_.query(stamp);
    pose = result.pose;
    queried_stamp = result.queried_stamp;
    error = result.error;
    reason = result.reason;
    return result.ok;
  }

  void finalizeTemporalBias(double bias_s, const char* reason) {
    temporal_bias_s_ = bias_s;
    temporal_bias_locked_ = true;
    std::fprintf(stderr,
                 "[temporal_bias] locked bias=%.3fms reason=%s frames_seen=%d "
                 "accepted=%zu\n",
                 bias_s * 1e3, reason, temporal_bias_frames_seen_,
                 temporal_bias_accepted_);
    if (temporal_bias_stream_.is_open()) temporal_bias_stream_.flush();
  }

  void updateTemporalBias(const ImageFrame& image,
                          const std::vector<superlivo_b::TrackedPixel>& tracks,
                          const BodyPose& host, double host_stamp) {
    if (!temporal_bias_enabled_ || temporal_bias_locked_) return;
    ++temporal_bias_frames_seen_;

    auto log_row = [&](bool accepted, const char* reason,
                       std::size_t n_pairs, double median_flow_px,
                       double frame_best_ms, double frame_best_res_px,
                       double frame_zero_res_px, double curve_range_px,
                       double aggregate_best_ms,
                       double aggregate_improvement_px) {
      if (!temporal_bias_stream_.is_open()) return;
      const double applied_ms =
          temporal_bias_locked_ ? temporal_bias_s_ * 1e3 : 0.0;
      temporal_bias_stream_
          << temporal_bias_frames_seen_ << ',' << image.id << ','
          << image.header_stamp << ',' << host_stamp << ','
          << (accepted ? 1 : 0) << ",\"" << reason << "\"," << n_pairs
          << ',' << median_flow_px << ',' << frame_best_ms << ','
          << frame_best_res_px << ',' << frame_zero_res_px << ','
          << curve_range_px << ',' << aggregate_best_ms << ','
          << aggregate_improvement_px << ',' << applied_ms << ','
          << (temporal_bias_locked_ ? 1 : 0) << '\n';
      temporal_bias_stream_.flush();
    };

    const auto reject = [&](const char* reason, std::size_t n_pairs,
                            double median_flow_px, double best_ms = 0.0,
                            double best_res = 0.0, double zero_res = 0.0,
                            double range = 0.0, double agg_ms = 0.0,
                            double agg_improvement = 0.0) {
      if (temporal_bias_max_wait_frames_ > 0 &&
          temporal_bias_frames_seen_ >= temporal_bias_max_wait_frames_) {
        finalizeTemporalBias(0.0, "LOCKED_FALLBACK_MAX_WAIT");
        log_row(false, "LOCKED_FALLBACK_MAX_WAIT", n_pairs, median_flow_px,
                best_ms, best_res, zero_res, range, agg_ms,
                agg_improvement);
        return;
      }
      log_row(false, reason, n_pairs, median_flow_px, best_ms, best_res,
              zero_res, range, agg_ms, agg_improvement);
    };

    if (!have_prev_source_pose_) {
      reject("NO_PREV_SOURCE", 0,
             std::numeric_limits<double>::quiet_NaN());
      return;
    }
    const auto cloud = currentUndistortedBodyCloud();
    if (!cloud || cloud->empty()) {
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
    const std::size_t cloud_step =
        cloud->size() > 40000 ? cloud->size() / 40000 : 1;
    grid.reserve(cloud->size() / cloud_step / 2 + 64);
    const BodyPose prev_pose_nominal{prev_source_R_, prev_source_p_};
    for (std::size_t i = 0; i < cloud->size(); i += cloud_step) {
      const auto& p = cloud->points[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
          !std::isfinite(p.z)) {
        continue;
      }
      const Eigen::Vector3d p_w = superlivo_b::deskewedBodyPointToWorld(
          host, Eigen::Vector3d(p.x, p.y, p.z));
      const auto projection = superlivo_b::projectWorldPoint(
          prev_pose_nominal, extrinsic_, p_w, intrinsics_, options_.min_depth,
          0);
      if (!projection.valid) continue;
      const int ix = static_cast<int>(
          std::floor(projection.uv.x() / cell_px));
      const int iy = static_cast<int>(
          std::floor(projection.uv.y() / cell_px));
      grid[cellKey(ix, iy)].push_back(
          GridPoint{projection.uv.x(), projection.uv.y(), p_w});
    }
    std::vector<Pair> pairs;
    std::vector<double> flows;
    pairs.reserve(tracks.size());
    flows.reserve(tracks.size());
    for (const auto& track : tracks) {
      if (!track.has_previous_uv) continue;
      const double pu = track.previous_uv.x;
      const double pv = track.previous_uv.y;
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
      if (!best_point) continue;
      Pair pair;
      pair.p_w = best_point->p_w;
      pair.flow_uv = Eigen::Vector2d(
          static_cast<double>(track.uv.x - track.previous_uv.x),
          static_cast<double>(track.uv.y - track.previous_uv.y));
      pairs.push_back(pair);
      flows.push_back(pair.flow_uv.norm());
    }
    const double median_flow_px = medianOf(flows);
    if (pairs.size() < static_cast<std::size_t>(temporal_bias_min_tracks_)) {
      reject("TOO_FEW_TRACKS", pairs.size(), median_flow_px);
      return;
    }
    if (!(median_flow_px >= temporal_bias_min_flow_px_)) {
      reject("LOW_FLOW", pairs.size(), median_flow_px);
      return;
    }

    std::string load_reason;
    if (!loadPoseSamples(load_reason)) {
      reject("NO_POSE_SAMPLES", pairs.size(), median_flow_px);
      return;
    }

    const double nominal_exposure = image.header_stamp + image_offset_;
    const std::size_t grid_size = temporal_bias_grid_.size();
    std::vector<double> curve(grid_size,
                              std::numeric_limits<double>::quiet_NaN());
    const int zero_index = [&]() {
      int idx = 0;
      for (std::size_t i = 1; i < grid_size; ++i) {
        if (std::abs(temporal_bias_grid_[i]) <
            std::abs(temporal_bias_grid_[idx])) {
          idx = static_cast<int>(i);
        }
      }
      return idx;
    }();
    for (std::size_t c = 0; c < grid_size; ++c) {
      const double delta = temporal_bias_grid_[c];
      BodyPose pose;
      double queried_stamp = 0.0;
      double error = 0.0;
      std::string reason;
      if (!queryPoseFromLoaded(nominal_exposure + delta, pose,
                               queried_stamp, error, reason)) {
        continue;
      }
      BodyPose prev_pose_shifted;
      double prev_queried_stamp = 0.0;
      double prev_error = 0.0;
      std::string prev_reason;
      if (!queryPoseFromLoaded(prev_source_stamp_ + delta,
                               prev_pose_shifted, prev_queried_stamp,
                               prev_error, prev_reason)) {
        const double prev_norm = prev_shift_omega_.norm();
        Eigen::Matrix3d prev_dR = Eigen::Matrix3d::Identity();
        if (prev_norm > 1e-12) {
          prev_dR =
              Eigen::AngleAxisd(prev_norm * delta,
                                prev_shift_omega_ / prev_norm)
                  .toRotationMatrix();
        }
        prev_pose_shifted.R_wb = prev_dR * prev_source_R_;
        prev_pose_shifted.p_wb =
            prev_source_p_ + prev_shift_v_ * delta;
      }
      std::vector<Eigen::Vector2d> residuals;
      residuals.reserve(pairs.size());
      for (const auto& pair : pairs) {
        const auto prev_projection = superlivo_b::projectWorldPoint(
            prev_pose_shifted, extrinsic_, pair.p_w, intrinsics_,
            options_.min_depth, 0);
        const auto cur_projection = superlivo_b::projectWorldPoint(
            pose, extrinsic_, pair.p_w, intrinsics_, options_.min_depth, 0);
        if (!prev_projection.valid || !cur_projection.valid) continue;
        const Eigen::Vector2d projected_flow =
            cur_projection.uv - prev_projection.uv;
        residuals.push_back(projected_flow - pair.flow_uv);
      }
      if (residuals.size() <
          static_cast<std::size_t>(temporal_bias_min_tracks_)) {
        continue;
      }
      curve[c] = medianVectorNorm(residuals);
    }

    int best_idx = -1;
    int min_idx = -1;
    int max_idx = -1;
    for (std::size_t c = 0; c < grid_size; ++c) {
      if (!std::isfinite(curve[c])) continue;
      if (best_idx < 0 || curve[c] < curve[best_idx]) {
        best_idx = static_cast<int>(c);
      }
      if (min_idx < 0 || curve[c] < curve[min_idx]) {
        min_idx = static_cast<int>(c);
      }
      if (max_idx < 0 || curve[c] > curve[max_idx]) {
        max_idx = static_cast<int>(c);
      }
    }
    if (best_idx < 0 || min_idx < 0 || max_idx < 0) {
      reject("NO_VALID_CANDIDATES", pairs.size(), median_flow_px);
      return;
    }
    const double best_res = curve[best_idx];
    const double zero_res = std::isfinite(curve[zero_index])
                                ? curve[zero_index]
                                : std::numeric_limits<double>::quiet_NaN();
    const double curve_range = curve[max_idx] - curve[min_idx];
    const double frame_best_ms = temporal_bias_grid_[best_idx] * 1e3;
    if (best_idx == 0 || best_idx == static_cast<int>(grid_size) - 1) {
      reject("BEST_AT_SEARCH_BOUNDARY", pairs.size(), median_flow_px,
             frame_best_ms, best_res, zero_res, curve_range);
      return;
    }
    if (!(best_res <= temporal_bias_max_best_residual_px_)) {
      reject("RESIDUAL_TOO_HIGH", pairs.size(), median_flow_px,
             frame_best_ms, best_res, zero_res, curve_range);
      return;
    }
    if (!(curve_range >= temporal_bias_min_curve_range_px_)) {
      reject("FLAT_CURVE", pairs.size(), median_flow_px, frame_best_ms,
             best_res, zero_res, curve_range);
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
    if (agg_best_idx > 0 &&
        agg_best_idx < static_cast<int>(grid_size) - 1 &&
        std::isfinite(aggregate[agg_best_idx - 1]) &&
        std::isfinite(aggregate[agg_best_idx + 1])) {
      const double y0 = aggregate[agg_best_idx - 1];
      const double y1 = aggregate[agg_best_idx];
      const double y2 = aggregate[agg_best_idx + 1];
      const double denom = y0 - 2.0 * y1 + y2;
      if (denom > 1e-12) {
        const double offset = std::clamp(0.5 * (y0 - y2) / denom, -0.5, 0.5);
        refined_ms += offset * temporal_bias_step_ms_;
      }
    }
    const double agg_improvement =
        std::isfinite(aggregate[zero_index])
            ? aggregate[zero_index] - aggregate[agg_best_idx]
            : 0.0;
    temporal_bias_best_history_.push_back(refined_ms);
    double stability_ms = 0.0;
    bool stable = false;
    if (temporal_bias_best_history_.size() >= 4) {
      const std::size_t begin =
          temporal_bias_best_history_.size() >
                  static_cast<std::size_t>(temporal_bias_stability_window_)
              ? temporal_bias_best_history_.size() -
                    static_cast<std::size_t>(temporal_bias_stability_window_)
              : 0;
      double lo = temporal_bias_best_history_[begin];
      double hi = lo;
      for (std::size_t i = begin + 1; i < temporal_bias_best_history_.size();
           ++i) {
        lo = std::min(lo, temporal_bias_best_history_[i]);
        hi = std::max(hi, temporal_bias_best_history_[i]);
      }
      stability_ms = hi - lo;
      stable = stability_ms <= temporal_bias_max_stability_ms_;
    }
    const bool improved = agg_improvement >= temporal_bias_min_improvement_px_;
    const bool interior =
        agg_best_idx > 0 &&
        agg_best_idx < static_cast<int>(grid_size) - 1;
    const char* reason = "ACCEPT";
    if (temporal_bias_accepted_ >=
            static_cast<std::size_t>(temporal_bias_min_frames_) &&
        improved && stable && interior) {
      finalizeTemporalBias(refined_ms * 1e-3, "LOCKED_STABLE");
      reason = "LOCKED_STABLE";
    } else if (temporal_bias_accepted_ >=
               static_cast<std::size_t>(temporal_bias_max_frames_)) {
      if (improved && interior) {
        finalizeTemporalBias(refined_ms * 1e-3, "LOCKED_MAX_FRAMES");
        reason = "LOCKED_MAX_FRAMES";
      } else {
        finalizeTemporalBias(0.0, "LOCKED_FALLBACK_NO_IMPROVEMENT");
        reason = "LOCKED_FALLBACK_NO_IMPROVEMENT";
      }
    }
    log_row(true, reason, pairs.size(), median_flow_px, frame_best_ms,
            best_res, zero_res, curve_range, refined_ms, agg_improvement);
  }

  bool interpolateSourcePose(double stamp, BodyPose& pose,
                             double& queried_stamp, double& error,
                             std::string& reason) {
    std::string load_reason;
    if (!loadPoseSamples(load_reason)) {
      reason = load_reason;
      return false;
    }
    return queryPoseFromLoaded(stamp, pose, queried_stamp, error, reason);
  }

  RunOutput* output_{nullptr};
  std::string mode_{"off"};
  double prev_source_stamp_{0.0};
  Eigen::Vector3d prev_shift_v_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d prev_shift_omega_{Eigen::Vector3d::Zero()};
  double image_offset_{0.1};
  double map_sigma_m_{0.06};
  int observation_stride_{1};
  int audit_every_n_{30};
  bool export_information_{false};
  double track_sigma_px_{1.5};
  bool undistort_images_{true};
  int rgb_remap_interp_{2};
  int klt_color_channel_{0};
  int klt_patch_channel_{0};
  cv::Mat undistort_map1_;
  cv::Mat undistort_map2_;
  double max_propagation_gap_s_{0.02};
  bool frontend_queue_enabled_{false};
  bool frame_runtime_enabled_{false};
  bool track_dump_enabled_{false};
  bool propagation_dump_enabled_{false};
  std::uint64_t propagation_dump_min_image_{500};
  std::uint64_t propagation_dump_max_image_{1050};
  superlivo_b::runtime::ColorWorker* color_worker_{nullptr};
  superlivo_b::runtime::ExposurePoseBuffer pose_buffer_;
  double pose_front_time_{0.0};
  double pose_back_time_{0.0};
  bool pose_extrapolation_enabled_{true};
  double max_pose_extrapolation_s_{0.04};
  bool extrap_context_valid_{false};
  double extrap_base_time_{0.0};
  Eigen::Matrix3d extrap_base_R_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d extrap_base_p_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d extrap_base_v_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d extrap_omega_{Eigen::Vector3d::Zero()};
  bool temporal_bias_enabled_{true};
  bool temporal_bias_locked_{false};
  double temporal_bias_s_{0.0};
  int temporal_bias_min_frames_{20};
  int temporal_bias_max_frames_{40};
  int temporal_bias_max_wait_frames_{200};
  int temporal_bias_min_tracks_{25};
  double temporal_bias_min_flow_px_{0.8};
  double temporal_bias_min_curve_range_px_{0.10};
  double temporal_bias_min_improvement_px_{0.05};
  double temporal_bias_max_best_residual_px_{3.0};
  double temporal_bias_min_ms_{-15.0};
  double temporal_bias_max_ms_{25.0};
  double temporal_bias_step_ms_{1.0};
  double temporal_bias_max_stability_ms_{2.5};
  int temporal_bias_stability_window_{5};
  std::vector<double> temporal_bias_grid_;
  std::vector<std::vector<double>> temporal_bias_curves_;
  std::vector<double> temporal_bias_best_history_;
  int temporal_bias_frames_seen_{0};
  std::size_t temporal_bias_accepted_{0};
  std::ofstream temporal_bias_stream_;
  superlivo_b::runtime::VisualCommitPolicy commit_policy_;
  std::ofstream commit_policy_stream_;
  CameraIntrinsics intrinsics_;
  BodyCameraExtrinsic extrinsic_;
  superlivo_b::UpdateOptions options_;
  std::unique_ptr<superlivo_b::ImageFrontend> frontend_;
  std::unique_ptr<superlivo_b::ColoredMapStore> colored_map_;
  bool voxel_patch_enabled_{true};
  bool factor_pose_enabled_{true};
  std::unique_ptr<superlivo_b::VoxelPatchMap> voxel_patch_map_;
  superlivo_b::VoxelPoseRefinerOptions factor_pose_options_;
  double factor_pose_filter_tau_s_{0.0};
  int factor_pose_relocalize_search_radius_{0};
  double factor_pose_relocalize_max_residual_px_{0.0};
  int factor_pose_relocalize_min_matches_{0};
  bool voxel_patch_insert_use_refined_world_{true};
  bool klt_pose_prediction_{false};
  bool klt_pose_prediction_relative_{false};
  std::unordered_map<std::uint64_t, Eigen::Vector3d> prev_track_world_;
  std::unordered_map<std::uint64_t, cv::Point2f> prev_track_uv_;
  Eigen::Matrix3d prev_source_R_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d prev_source_p_{Eigen::Vector3d::Zero()};
  bool have_prev_source_pose_{false};
  bool factor_pose_filter_has_{false};
  double factor_pose_filter_last_stamp_{0.0};
  Eigen::Matrix3d factor_pose_filtered_R_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d factor_pose_filtered_t_{Eigen::Vector3d::Zero()};
  bool association_ray_point_{false};
  bool voxel_anchor_ray_{false};
  int association_mode_{0};
  double association_pixel_radius_px_{3.0};
  double association_search_radius_m_{0.3};
  int association_max_neighbors_{5};
  int association_map_stride_{3};
  std::size_t association_max_map_points_{60000};
  bool association_depth_aware_{false};
  double association_radius_px_{6.0};
  double association_depth_cluster_tol_m_{0.02};
  double association_depth_max_spread_m_{0.06};
  int association_depth_min_points_{2};
  double association_temporal_depth_tol_m_{0.10};
  bool association_require_temporal_{false};
  bool association_prefer_front_{true};
  bool association_normal_gating_{false};
  double association_normal_radius_px_{15.0};
  double association_normal_min_cos_{0.8};
  double association_normal_max_plane_ratio_{0.2};
  std::vector<Eigen::Vector3d> association_local_map_;
  bool voxel_use_host_pose_{false};
  bool have_last_host_{false};
  double last_host_stamp_{0.0};
  Eigen::Matrix3d last_host_R_wb_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d last_host_p_wb_{Eigen::Vector3d::Zero()};
  std::ofstream voxel_trace_stream_;
  bool dump_voxel_pose_refinement_{false};
  std::ofstream voxel_refinement_stream_;
  bool dump_klt_matches_{false};
  std::filesystem::path klt_dump_dir_;
  std::ofstream klt_dump_stream_;
  std::uint64_t last_klt_dump_image_id_{0};
  superlivo_b::PatchMapBuildOptions patch_build_options_;
  bool photometric_enabled_{true};
  superlivo_b::PhotometricSplit photometric_split_;
  double photometric_max_rms_{30.0};
  std::size_t photometric_candidates_per_frame_{300};
  int map_build_stride_{8};
  std::size_t map_build_max_added_{80};
  std::uint64_t next_anchor_id_{0};
  std::atomic<std::uint64_t> image_id_{0};
  std::atomic<std::uint64_t> images_received_{0};
  std::atomic<double> last_received_header_stamp_{0.0};
  std::uint64_t last_processed_image_id_{0};
  std::uint64_t image_conversion_failures_{0};
  bool color_pcd_{true};
  // 吸收自旧 B 的持久锚点、旋转估计与旋转细化。
  std::unique_ptr<superlivo_b::PersistentAnchorStore> anchor_store_;
  bool rot_refine_enabled_{false};
  std::unique_ptr<superlivo_b::RotationEstimator> rot_estimator_;
  std::unique_ptr<superlivo_b::RotationRefiner> rot_refiner_;
  double rot_sigma_deg_{0.05};
  Eigen::Matrix3d last_refined_R_{Eigen::Matrix3d::Identity()};
  bool last_refined_valid_{false};
  bool has_previous_image_pose_{false};
  BodyPose previous_image_pose_;
  double previous_image_stamp_{0.0};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>();
  auto lio = std::make_shared<BLiteLIO>();
  lio->setROSWrapper(wrapper);
  wrapper->setSuperLIO(lio);

  const std::string output_dir =
      param<std::string>(*wrapper, "visual_lite.output_dir", "");
  RunOutput output;
  std::string output_error;
  const bool export_information =
      param<bool>(*wrapper, "visual_lite.export_information", false);
  const bool record_body_xyz =
      param<bool>(*wrapper, "visual_lite.record_body_xyz", false);
  const bool dump_frontend_queue =
      param<bool>(*wrapper, "visual_lite.dump_frontend_queue", false);
  const bool dump_propagation_states =
      param<bool>(*wrapper, "visual_lite.dump_propagation_states", false);
  const bool dump_frame_runtime =
      param<bool>(*wrapper, "visual_lite.dump_frame_runtime", false);
  const bool dump_tracks =
      param<bool>(*wrapper, "visual_lite.dump_track_observations", false);
  const bool dump_photometric_samples =
      param<bool>(*wrapper, "visual_lite.dump_photometric_samples", true);
  if (output_dir.empty() ||
      !output.open(output_dir, export_information, record_body_xyz,
                   dump_frontend_queue, dump_propagation_states,
                   dump_frame_runtime, dump_tracks, dump_photometric_samples,
                   output_error)) {
    RCLCPP_ERROR(wrapper->get_logger(), "invalid visual_lite.output_dir: %s",
                 output_error.c_str());
    return 2;
  }
  const bool async_color =
      param<bool>(*wrapper, "visual_lite.async_color", false);
  std::unique_ptr<superlivo_b::runtime::ColorWorker> color_worker;
  if (async_color) {
    const int capacity = std::max(
        2, param<int>(*wrapper, "visual_lite.async_color_queue_capacity", 64));
    color_worker =
        std::make_unique<superlivo_b::runtime::ColorWorker>(capacity);
    RCLCPP_INFO(wrapper->get_logger(),
                "async color worker enabled, queue capacity=%d", capacity);
  }
  lio->configure(*wrapper, &output, color_worker.get());
  lio->init();

  const std::string image_topic =
      param<std::string>(*wrapper, "visual_lite.image_topic", "/left_camera/image");
  const std::string imu_topic =
      param<std::string>(*wrapper, "lio.ros.imu_topic", "/livox/imu");
  const std::string lidar_topic =
      param<std::string>(*wrapper, "lio.ros.lidar_topic", "/livox/lidar");
  const std::string offline_bag =
      param<std::string>(*wrapper, "visual_lite.offline_bag", "");

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::TimerBase::SharedPtr process_timer;
  rclcpp::TimerBase::SharedPtr report_timer;
  if (offline_bag.empty()) {
    auto image_callback_group = wrapper->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions image_options;
    image_options.callback_group = image_callback_group;
    image_sub = wrapper->create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        [lio](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          lio->submitImage(msg);
        }, image_options);
    process_timer = wrapper->create_wall_timer(
        std::chrono::milliseconds(2), [lio]() { lio->process(); },
        wrapper->getProcessCallbackGroup());
    report_timer = wrapper->create_wall_timer(
        std::chrono::seconds(1), [lio]() { lio->periodicTimeReport(); },
        wrapper->getReportCallbackGroup());
  }

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                    5);
  executor.add_node(wrapper);
  std::thread executor_thread;
  if (offline_bag.empty()) {
    executor_thread = std::thread([&executor]() { executor.spin(); });
  }

  int exit_code = 0;
  if (!offline_bag.empty()) {
    const double offline_duration_s =
        param<double>(*wrapper, "visual_lite.offline_duration_s", 0.0);
    const bool offline_drain_each_lidar =
        param<bool>(*wrapper, "visual_lite.offline_drain_each_lidar", true);
    const bool repair_lidar_offset_jumps =
        param<bool>(*wrapper, "visual_lite.repair_lidar_offset_jumps", false);
    std::ofstream repair_log(output.dir / "offline_input_repair.jsonl",
                             std::ios::out | std::ios::trunc);
    bool bag_started = false;
    std::int64_t bag_start_ns = 0;
    RCLCPP_INFO(wrapper->get_logger(), "deterministic offline bag: %s",
                offline_bag.c_str());
    rosbag2_cpp::Reader reader;
    reader.open({offline_bag, "sqlite3"}, {"cdr", "cdr"});
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_serialization;
    rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> lidar_serialization;
    rclcpp::Serialization<sensor_msgs::msg::PointCloud2> cloud_serialization;
    rclcpp::Serialization<sensor_msgs::msg::Image> image_serialization;
    const std::string lidar_type =
        param<std::string>(*wrapper, "visual_lite.offline_lidar_type", "livox_custom");
    const double offline_lookahead_s = std::max(
        0.0,
        param<double>(*wrapper, "visual_lite.offline_image_lookahead_s", 0.05));
    const std::int64_t offline_lookahead_ns =
        static_cast<std::int64_t>(offline_lookahead_s * 1e9);
    struct PendingOfflineMessage {
      std::shared_ptr<rosbag2_storage::SerializedBagMessage> message;
      bool image_submitted{false};
    };
    std::deque<PendingOfflineMessage> lookahead;
    std::uint64_t imu_count = 0, lidar_count = 0, image_count = 0;
    auto submit_offline_image = [&](PendingOfflineMessage& pending) {
      if (pending.image_submitted) return;
      pending.image_submitted = true;
      if (pending.message->topic_name != image_topic ||
          lio->mode() == "disabled") {
        return;
      }
      auto msg = std::make_shared<sensor_msgs::msg::Image>();
      rclcpp::SerializedMessage serialized(*pending.message->serialized_data);
      image_serialization.deserialize_message(&serialized, msg.get());
      lio->submitImage(msg);
      ++image_count;
    };
    while (rclcpp::ok()) {
      if (lookahead.empty()) {
        if (!reader.has_next()) break;
        lookahead.push_back(PendingOfflineMessage{reader.read_next(), false});
      }
      const std::int64_t horizon_ns =
          lookahead.front().message->time_stamp + offline_lookahead_ns;
      while (reader.has_next() &&
             lookahead.back().message->time_stamp < horizon_ns) {
        lookahead.push_back(PendingOfflineMessage{reader.read_next(), false});
      }
      PendingOfflineMessage current = std::move(lookahead.front());
      lookahead.pop_front();
      if (!bag_started) {
        bag_started = true;
        bag_start_ns = current.message->time_stamp;
      }
      if (offline_duration_s > 0.0 &&
          static_cast<double>(current.message->time_stamp - bag_start_ns) * 1e-9 >
              offline_duration_s) {
        RCLCPP_INFO(wrapper->get_logger(),
                    "offline duration limit reached: %.3f s",
                    offline_duration_s);
        break;
      }
      // Offline bag ordering delivers the image matching a scan a few
      // milliseconds after the scan message. Pre-submitting images inside the
      // lookahead window keeps the image-exposure pair aligned with the scan.
      for (auto& pending : lookahead) {
        if (pending.message->time_stamp <= horizon_ns) {
          submit_offline_image(pending);
        }
      }
      if (current.message->topic_name == image_topic) {
        submit_offline_image(current);
        continue;
      }
      auto& message = current.message;
      if (message->topic_name == imu_topic) {
        auto msg = std::make_shared<sensor_msgs::msg::Imu>();
        rclcpp::SerializedMessage serialized(*message->serialized_data);
        imu_serialization.deserialize_message(&serialized, msg.get());
        wrapper->offlineFeedImu(msg);
        lio->process();
        ++imu_count;
      } else if (message->topic_name == lidar_topic) {
        if (lidar_type == "pointcloud2") {
          auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
          rclcpp::SerializedMessage serialized(*message->serialized_data);
          cloud_serialization.deserialize_message(&serialized, msg.get());
          wrapper->offlineFeedPointCloud2(msg);
        } else if (lidar_type == "livox_custom") {
          auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
          rclcpp::SerializedMessage serialized(*message->serialized_data);
          lidar_serialization.deserialize_message(&serialized, msg.get());
          if (repair_lidar_offset_jumps) {
            const auto repair = repairLidarOffsetJump(*msg);
            if (repair.repaired) {
              repair_log << "{\"lidar_message\":" << lidar_count + 1
                         << ",\"jump_ns\":" << repair.jump_ns
                         << ",\"shifted_points\":" << repair.shifted_points
                         << ",\"coordinates_modified\":false}\n";
              repair_log.flush();
              RCLCPP_WARN(wrapper->get_logger(),
                          "offline lidar offset repair at message %lu: jump=%.6f s points=%lu",
                          static_cast<unsigned long>(lidar_count + 1),
                          repair.jump_ns * 1e-9,
                          static_cast<unsigned long>(repair.shifted_points));
            }
          }
          wrapper->offlineFeedLivoxCustom(msg);
        } else {
          RCLCPP_ERROR(wrapper->get_logger(),
                       "unsupported visual_lite.offline_lidar_type=%s",
                       lidar_type.c_str());
          exit_code = 2;
          break;
        }
        lio->process();
        ++lidar_count;
        if (offline_drain_each_lidar && !lio->drainOfflineOutputs(30.0)) {
          RCLCPP_ERROR(wrapper->get_logger(),
                       "offline output drain failed at lidar %lu",
                       static_cast<unsigned long>(lidar_count));
          exit_code = 2;
          break;
        }
      }
    }
    RCLCPP_INFO(wrapper->get_logger(),
                "offline feed complete imu=%lu lidar=%lu image=%lu",
                static_cast<unsigned long>(imu_count),
                static_cast<unsigned long>(lidar_count),
                static_cast<unsigned long>(image_count));
    if (!lio->drainOfflineOutputs(30.0)) {
      RCLCPP_ERROR(wrapper->get_logger(), "final offline output drain failed");
      exit_code = 2;
    }
    lio->pauseProcessing();
  } else {
    // Online mode runs until SIGINT; executor.spin() is on another thread.
    while (rclcpp::ok()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  executor.cancel();
  if (executor_thread.joinable()) executor_thread.join();
  // 先排空异步着色队列，再关闭输出，确保 dense 点云完整落盘且无任务丢帧。
  if (color_worker) {
    color_worker->drainAndStop();
    const auto stats = color_worker->stats();
    RCLCPP_INFO(wrapper->get_logger(),
                "async color worker drained: submitted=%lu executed=%lu rejected=%lu dropped=%lu busy=%.3fs",
                static_cast<unsigned long>(stats.submitted),
                static_cast<unsigned long>(stats.executed),
                static_cast<unsigned long>(stats.rejected),
                static_cast<unsigned long>(stats.dropped_oldest), stats.busy_s);
  }

  std::string close_error;
  lio->closeTraceStreams();
  if (!output.close(close_error)) {
    RCLCPP_ERROR(wrapper->get_logger(), "%s", close_error.c_str());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
