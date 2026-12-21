#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "super_livo_visual_a/frontend/voxel_patch_map.hpp"

namespace {

int failures = 0;

void check(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++failures;
  }
}

cv::Mat makeTexture(int width, int height, double shift_x, double shift_y) {
  cv::Mat image(height, width, CV_8UC1);
  for (int y = 0; y < height; ++y) {
    std::uint8_t* row = image.ptr<std::uint8_t>(y);
    for (int x = 0; x < width; ++x) {
      const double px = static_cast<double>(x) - shift_x;
      const double py = static_cast<double>(y) - shift_y;
      const double value =
          128.0 + 45.0 * std::sin(0.11 * px) * std::cos(0.09 * py) +
          25.0 * std::sin(0.23 * px + 0.17 * py) +
          15.0 * std::cos(0.31 * py - 0.13 * px);
      row[x] = static_cast<std::uint8_t>(
          std::clamp(std::lround(value), 0L, 255L));
    }
  }
  return image;
}

Eigen::Vector3d worldPointForPixel(double u, double v, double z,
                                   double fx, double fy, double cx, double cy) {
  return Eigen::Vector3d((u - cx) * z / fx, (v - cy) * z / fy, z);
}

}  // namespace

int main() {
  using superlivo_a::VoxelPatchMap;

  // ---- 构造参数校验 --------------------------------------------------------
  {
    bool threw = false;
    try {
      VoxelPatchMap::Options bad;
      bad.voxel_size = 0.0;
      VoxelPatchMap map(bad);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, "invalid voxel_size must throw");
  }

  VoxelPatchMap::Options options;
  options.voxel_size = 0.25;
  options.patch_half_size = 5;
  options.search_radius = 6;
  options.ncc_threshold = 0.75;
  options.peak_margin = 0.03;
  options.max_residual_px = 8.0;
  options.min_distance_px = 5.0;
  options.min_texture_std = 8.0;
  VoxelPatchMap map(options);

  const double fx = 500.0;
  const double fy = 500.0;
  const double cx = 100.0;
  const double cy = 100.0;
  const int u0 = 100;
  const int v0 = 100;
  const cv::Mat image_a = makeTexture(200, 200, 0.0, 0.0);
  const cv::Mat flat(200, 200, CV_8UC1, cv::Scalar(128));
  const Eigen::Vector3d p0 =
      worldPointForPixel(u0, v0, 5.0, fx, fy, cx, cy);
  const Eigen::Matrix4d identity = Eigen::Matrix4d::Identity();

  // ---- 插入：平坦 patch 拒绝、体素占用、成功插入 ---------------------------
  {
    check(map.insert(1, p0, flat, static_cast<float>(u0), static_cast<float>(v0),
                     1.0) == VoxelPatchMap::InsertStatus::kRejectedTexture,
          "flat patch must be rejected");
    check(map.size() == 0, "rejected patch must not enter map");
    check(map.insert(1, p0, image_a, static_cast<float>(u0),
                     static_cast<float>(v0),
                     1.0) == VoxelPatchMap::InsertStatus::kInserted,
          "textured patch must be inserted");
    check(map.size() == 1, "map size should be 1 after insert");
    const Eigen::Vector3d same_voxel = p0 + Eigen::Vector3d(0.02, 0.01, 0.01);
    check(map.insert(2, same_voxel, image_a, static_cast<float>(u0 + 20),
                     static_cast<float>(v0 + 20),
                     1.1) == VoxelPatchMap::InsertStatus::kRejectedVoxelOccupied,
          "same voxel must keep first patch");
    check(map.insert(3, p0, flat, static_cast<float>(u0),
                     static_cast<float>(v0),
                     1.2) == VoxelPatchMap::InsertStatus::kRejectedTexture,
          "flat patch rejection must precede voxel check");
  }

  // ---- 同一图像匹配：应回到原像素 ------------------------------------------
  {
    VoxelPatchMap::MatchStats stats;
    const auto matches = map.match(image_a, identity, fx, fy, cx, cy, &stats);
    check(stats.map_entries == 1, "stats.map_entries");
    check(stats.projected == 1, "stats.projected");
    check(stats.attempted == 1, "stats.attempted");
    check(stats.matched == 1, "same image should match once");
    check(matches.size() == 1, "same image match vector size");
    if (matches.size() == 1) {
      check(matches[0].ncc > 0.99F, "same image ncc should be near 1");
      check(std::fabs(matches[0].u - u0) < 0.25F, "same image u");
      check(std::fabs(matches[0].v - v0) < 0.25F, "same image v");
      check(matches[0].residual_px < 0.25F, "same image residual");
    }
    check(stats.ncc_mean > 0.99, "stats ncc mean");
    check(stats.residual_mean_px < 0.25, "stats residual mean");
    check(stats.match_ms >= 0.0, "stats match_ms");
  }

  // ---- 亚像素平移匹配 ------------------------------------------------------
  {
    const double shift_u = 2.3;
    const double shift_v = -1.4;
    const cv::Mat image_b = makeTexture(200, 200, shift_u, shift_v);
    VoxelPatchMap::MatchStats stats;
    const auto matches = map.match(image_b, identity, fx, fy, cx, cy, &stats);
    check(matches.size() == 1, "shifted image should match once");
    if (matches.size() == 1) {
      check(matches[0].ncc > 0.9F, "shifted image ncc");
      check(std::fabs(matches[0].u - (u0 + shift_u)) < 0.35F,
            "shifted image subpixel u");
      check(std::fabs(matches[0].v - (v0 + shift_v)) < 0.35F,
            "shifted image subpixel v");
      check(std::fabs(matches[0].predicted_u - u0) < 0.01F,
            "predicted u stays at prior projection");
      const double expected_residual = std::hypot(shift_u, shift_v);
      check(std::fabs(matches[0].residual_px - expected_residual) < 0.5F,
            "shifted image residual");
    }
    check(stats.matched == 1, "shifted stats matched");
    check(stats.residual_p50_px > 1.0, "shifted stats residual p50");
  }

  // ---- 位姿变化导致预测像素偏移，匹配仍能找到原图像位置 -------------------
  {
    // 相机沿 x 平移后，p0 的预测像素应左移；用同一张图检验预测/匹配残差。
    Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();
    T_wc.block<3, 1>(0, 3) = Eigen::Vector3d(0.05, 0.0, 0.0);
    VoxelPatchMap::MatchStats stats;
    const auto matches = map.match(image_a, T_wc, fx, fy, cx, cy, &stats);
    check(matches.size() == 1, "pose-shifted match count");
    if (matches.size() == 1) {
      const double predicted_u = u0 - fx * 0.05 / 5.0;
      check(std::fabs(matches[0].predicted_u - predicted_u) < 0.05F,
            "pose-shifted predicted u");
      check(std::fabs(matches[0].u - u0) < 0.2F,
            "pose-shifted matched u returns to image location");
      check(matches[0].residual_px > 4.0F,
            "pose-shifted residual reflects pose error");
    }
  }

  // ---- NCC 阈值拒绝 --------------------------------------------------------
  {
    VoxelPatchMap::Options strict = options;
    strict.ncc_threshold = 0.9999;
    strict.search_radius = 3;
    VoxelPatchMap strict_map(strict);
    check(strict_map.insert(1, p0, image_a, static_cast<float>(u0),
                            static_cast<float>(v0),
                            1.0) == VoxelPatchMap::InsertStatus::kInserted,
          "strict map insert");
    const cv::Mat image_b = makeTexture(200, 200, 2.3, -1.4);
    VoxelPatchMap::MatchStats stats;
    const auto matches =
        strict_map.match(image_b, identity, fx, fy, cx, cy, &stats);
    check(matches.empty(), "strict threshold should reject shifted patch");
    check(stats.rejected_ncc >= 1, "strict threshold rejected_ncc");
  }

  // ---- 视场外拒绝 ----------------------------------------------------------
  {
    Eigen::Matrix4d behind = Eigen::Matrix4d::Identity();
    behind.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
    VoxelPatchMap::MatchStats stats;
    const auto matches = map.match(image_a, behind, fx, fy, cx, cy, &stats);
    check(matches.empty(), "behind camera must not match");
    check(stats.attempted == 0, "behind camera attempted 0");
  }

  // ---- 相邻体素重复匹配抑制 ------------------------------------------------
  {
    VoxelPatchMap::Options dedup = options;
    dedup.voxel_size = 0.25;
    dedup.min_distance_px = 5.0;
    dedup.pre_dedup_px = 0.0;
    VoxelPatchMap dedup_map(dedup);
    const Eigen::Vector3d p_near =
        worldPointForPixel(u0, v0, 5.0, fx, fy, cx, cy);
    const Eigen::Vector3d p_far =
        worldPointForPixel(u0, v0, 6.0, fx, fy, cx, cy);
    check(dedup_map.insert(1, p_near, image_a, static_cast<float>(u0),
                           static_cast<float>(v0),
                           1.0) == VoxelPatchMap::InsertStatus::kInserted,
          "dedup insert near");
    check(dedup_map.insert(2, p_far, image_a, static_cast<float>(u0),
                           static_cast<float>(v0),
                           1.0) == VoxelPatchMap::InsertStatus::kInserted,
          "dedup insert far");
    VoxelPatchMap::MatchStats stats;
    const auto matches =
        dedup_map.match(image_a, identity, fx, fy, cx, cy, &stats);
    check(matches.size() == 1, "nearby matches should be deduplicated");
    check(stats.attempted == 2, "dedup attempted both entries");
    check(stats.rejected_too_close == 1, "dedup rejected_too_close");
  }

  if (failures == 0) {
    std::printf("test_voxel_patch_map: OK\n");
    return 0;
  }
  std::fprintf(stderr, "test_voxel_patch_map: %d failure(s)\n", failures);
  return 1;
}
