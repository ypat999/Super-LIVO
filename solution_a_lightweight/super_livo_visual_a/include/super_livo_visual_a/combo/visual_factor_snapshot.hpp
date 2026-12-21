#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"

namespace superlivo_a::combo {

/// 从当前帧已经构造的重投影块生成观测快照。block 按 id 同时关联 FeatureObs
/// 与 FeatureDepth，禁止依赖两个输入数组的相对顺序。
inline VisualPipeline::FactorSnapshot makeFactorSnapshot(
    double image_stamp, double exposure_stamp, std::uint64_t sequence,
    double quality, const Eigen::Matrix4d& T_wl_raw,
    const Eigen::Matrix4d& T_wl, const Eigen::Matrix4d& T_lc, double fx,
    double fy, double cx, double cy, const std::vector<FeatureObs>& features,
    const std::vector<FeatureDepth>& depths,
    const std::vector<VisualResidualBlock>& blocks) {
  VisualPipeline::FactorSnapshot snapshot;
  snapshot.stamp = image_stamp;
  snapshot.exposure_stamp = exposure_stamp;
  snapshot.sequence = sequence;
  snapshot.quality = quality;
  snapshot.T_wl_raw = T_wl_raw;
  snapshot.T_wl = T_wl;
  snapshot.T_lc = T_lc;
  snapshot.fx = fx;
  snapshot.fy = fy;
  snapshot.cx = cx;
  snapshot.cy = cy;

  if (!T_wl.allFinite() || !T_lc.allFinite() || !T_wl_raw.allFinite() ||
      !(fx > 0.0) || !(fy > 0.0)) {
    return snapshot;
  }

  std::unordered_map<int, const FeatureObs*> feature_by_id;
  feature_by_id.reserve(features.size());
  for (const auto& feature : features) feature_by_id[feature.id] = &feature;
  std::unordered_map<int, const FeatureDepth*> depth_by_id;
  depth_by_id.reserve(depths.size());
  for (const auto& depth : depths) depth_by_id[depth.id] = &depth;

  snapshot.observations.reserve(blocks.size());
  for (const auto& block : blocks) {
    if (!block.valid) continue;
    const auto fit = feature_by_id.find(block.id);
    const auto dit = depth_by_id.find(block.id);
    if (fit == feature_by_id.end() || dit == depth_by_id.end() ||
        fit->second == nullptr || dit->second == nullptr ||
        !dit->second->valid || !dit->second->xyz_world.allFinite() ||
        !std::isfinite(fit->second->u) || !std::isfinite(fit->second->v) ||
        !std::isfinite(block.weight) || block.weight <= 0.0 ||
        !std::isfinite(block.variance) || block.variance <= 0.0) {
      continue;
    }
    VisualPipeline::FactorObservation observation;
    observation.feature_id = block.id;
    observation.p_world = dit->second->xyz_world;
    observation.uv = Eigen::Vector2d(fit->second->u, fit->second->v);
    observation.weight = block.weight;
    observation.variance = block.variance;
    observation.valid = true;
    snapshot.observations.push_back(observation);
  }
  snapshot.valid = !snapshot.observations.empty();
  return snapshot;
}

}  // namespace superlivo_a::combo
