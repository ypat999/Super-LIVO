#include "OctVoxMap/adaptive_voxel.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace LI2Sup {
namespace octvox {
namespace {

constexpr std::size_t kHardMaxNodes = 10000000;
constexpr std::size_t kHardMaxPoints = 1000000000;
constexpr double kMinResolution = 1e-6;
constexpr double kMaxResolution = 1e4;

bool finiteVector(const Vec3& v) { return v.allFinite(); }

int occupiedCount(std::uint8_t mask) {
  int count = 0;
  for (int i = 0; i < 8; ++i) count += (mask >> i) & 1U;
  return count;
}

}  // namespace

AdaptiveVoxelMap::AdaptiveVoxelMap(const Options& options) : options_(options) {
  if (!std::isfinite(options_.coarse_resolution) ||
      options_.coarse_resolution <= 0.0) {
    options_.coarse_resolution = 0.5;
  }
  options_.coarse_resolution =
      std::clamp(options_.coarse_resolution, kMinResolution, kMaxResolution);

  options_.max_nodes =
      std::clamp<std::size_t>(options_.max_nodes, 1, kHardMaxNodes);
  options_.min_points =
      std::clamp<std::size_t>(options_.min_points, 1, kHardMaxPoints);
  options_.min_occupied_slots =
      std::clamp<std::size_t>(options_.min_occupied_slots, 4, 8);
  options_.max_depth = std::clamp(options_.max_depth, 0, maxAllowedDepth());

  if (!std::isfinite(options_.planar_threshold)) options_.planar_threshold = 0.9;
  options_.planar_threshold = std::clamp(options_.planar_threshold, 0.0, 1.0);

  inv_resolution_ = 1.0 / options_.coarse_resolution;
  nodes_.reserve(std::min<std::size_t>(options_.max_nodes, 256));
  roots_.reserve(std::min<std::size_t>(options_.max_nodes, 64));
}

void AdaptiveVoxelMap::clear() {
  roots_.clear();
  lru_.clear();
  nodes_.clear();
  free_nodes_.clear();
  live_nodes_ = 0;
  total_points_ = 0;
  counters_ = Counters{};
}

void AdaptiveVoxelMap::resetStatistics() {
  counters_ = Counters{};
  for (Node& node : nodes_) {
    if (!node.alive) continue;
    node.candidate_counted = false;
    node.depth_block_counted = false;
  }
}

bool AdaptiveVoxelMap::worldToKey(const Vec3& world_point, Key& key) {
  if (!finiteVector(world_point)) {
    ++counters_.rejected_nonfinite;
    return false;
  }

  const Vec3 scaled = world_point * inv_resolution_;
  if (!finiteVector(scaled)) {
    ++counters_.rejected_outside;
    return false;
  }

  constexpr double kMinInt = -2147483648.0;
  constexpr double kMaxIntExclusive = 2147483648.0;
  for (int axis = 0; axis < 3; ++axis) {
    const double s = scaled[axis];
    if (s < kMinInt || s >= kMaxIntExclusive) {
      ++counters_.rejected_outside;
      return false;
    }
    const double floored = std::floor(s);
    if (!std::isfinite(floored) || floored < kMinInt ||
        floored >= kMaxIntExclusive) {
      ++counters_.rejected_outside;
      return false;
    }
    key[axis] = static_cast<int>(floored);
  }
  return true;
}

bool AdaptiveVoxelMap::insertWorld(const Vec3& world_point) {
  Key key;
  if (!worldToKey(world_point, key)) return false;
  return insertKeyed(key, world_point);
}

bool AdaptiveVoxelMap::insertLocal(const Key& coarse_key,
                                   const Vec3& local_point) {
  if (!finiteVector(local_point)) {
    ++counters_.rejected_nonfinite;
    return false;
  }
  const double resolution = options_.coarse_resolution;
  for (int axis = 0; axis < 3; ++axis) {
    if (local_point[axis] < 0.0 || local_point[axis] >= resolution) {
      ++counters_.rejected_outside;
      return false;
    }
  }

  const Vec3 origin = coarse_key.cast<double>() * resolution;
  return insertKeyed(coarse_key, origin + local_point);
}

bool AdaptiveVoxelMap::insertKeyed(const Key& coarse_key,
                                   const Vec3& world_point) {
  const NodeId root = getOrCreateRoot(coarse_key);
  if (root == kInvalidNode) {
    ++counters_.capacity_blocked;
    return false;
  }

  if (!insertRec(root, world_point, coarse_key)) {
    ++counters_.rejected_numeric;
    return false;
  }

  ++counters_.accepted;
  ++total_points_;
  return true;
}

NodeId AdaptiveVoxelMap::getOrCreateRoot(const Key& coarse_key) {
  auto existing = roots_.find(coarse_key);
  if (existing != roots_.end()) {
    lru_.splice(lru_.begin(), lru_, existing->second.lru);
    return existing->second.root;
  }

  if (live_nodes_ >= options_.max_nodes && !makeRoom(coarse_key)) {
    return kInvalidNode;
  }

  const double resolution = options_.coarse_resolution;
  const Vec3 origin = coarse_key.cast<double>() * resolution;
  const NodeId id = allocateNode(coarse_key, 0, origin, resolution);
  if (id == kInvalidNode) return kInvalidNode;

  lru_.push_front(coarse_key);
  auto lru_it = lru_.begin();
  RootEntry entry;
  entry.root = id;
  entry.lru = lru_it;
  roots_.emplace(coarse_key, entry);
  return id;
}

NodeId AdaptiveVoxelMap::allocateNode(const Key& coarse_key, int depth,
                                       const Vec3& origin, double size) {
  // The argument may alias a Node inside nodes_.  emplace_back() can reallocate
  // that vector and invalidate the reference, so own the key before growing.
  const Key owned_coarse_key = coarse_key;
  if (live_nodes_ >= options_.max_nodes) return kInvalidNode;

  NodeId id = kInvalidNode;
  if (!free_nodes_.empty()) {
    id = free_nodes_.back();
    free_nodes_.pop_back();
  } else {
    if (nodes_.size() >= static_cast<std::size_t>(kInvalidNode)) {
      return kInvalidNode;
    }
    id = static_cast<NodeId>(nodes_.size());
    nodes_.emplace_back();
  }

  Node& node = nodes_[id];
  node = Node{};
  node.coarse_key = owned_coarse_key;
  node.origin = origin;
  node.size = size;
  node.depth = depth;
  node.alive = true;
  ++live_nodes_;
  return id;
}

bool AdaptiveVoxelMap::makeRoom(const Key& protected_key) {
  while (live_nodes_ >= options_.max_nodes) {
    Key victim;
    bool found = false;
    for (auto it = lru_.rbegin(); it != lru_.rend(); ++it) {
      if (*it != protected_key) {
        victim = *it;
        found = true;
        break;
      }
    }
    if (!found) return false;
    if (!evict(victim)) return false;
  }
  return true;
}

bool AdaptiveVoxelMap::touch(const Key& coarse_key) {
  auto it = roots_.find(coarse_key);
  if (it == roots_.end()) return false;
  lru_.splice(lru_.begin(), lru_, it->second.lru);
  return true;
}

bool AdaptiveVoxelMap::evict(const Key& coarse_key) {
  auto it = roots_.find(coarse_key);
  if (it == roots_.end()) return false;

  const NodeId root = it->second.root;
  const std::size_t removed_points =
      (root != kInvalidNode && root < nodes_.size()) ? nodes_[root].points : 0;

  lru_.erase(it->second.lru);
  roots_.erase(it);
  if (root != kInvalidNode) releaseSubtree(root);
  total_points_ =
      (removed_points <= total_points_) ? total_points_ - removed_points : 0;
  ++counters_.evictions;

  if (eviction_callback_) eviction_callback_(coarse_key);
  return true;
}

void AdaptiveVoxelMap::releaseSubtree(NodeId root) {
  std::vector<NodeId> stack;
  stack.reserve(static_cast<std::size_t>(options_.max_depth) + 1);
  stack.push_back(root);

  while (!stack.empty()) {
    const NodeId id = stack.back();
    stack.pop_back();
    if (id == kInvalidNode || id >= nodes_.size()) continue;
    Node& node = nodes_[id];
    if (!node.alive) continue;

    for (NodeId child : node.children) {
      if (child != kInvalidNode) stack.push_back(child);
    }
    node.alive = false;
    --live_nodes_;
    free_nodes_.push_back(id);
  }
}

int AdaptiveVoxelMap::childIndex(const Node& node, const Vec3& point) const {
  int index = 0;
  const double half = node.size * 0.5;
  for (int axis = 0; axis < 3; ++axis) {
    if (point[axis] >= node.origin[axis] + half) index |= (1 << axis);
  }
  return index;
}

bool AdaptiveVoxelMap::updateAggregate(Node& node, const Vec3& point) {
  const std::size_t old_count = node.points;
  const std::size_t new_count = old_count + 1;
  if (new_count == 0) return false;

  const Vec3 delta = point - node.mean;
  const Vec3 new_mean =
      (old_count == 0)
          ? point
          : node.mean + delta / static_cast<double>(new_count);
  const double weight =
      static_cast<double>(old_count) / static_cast<double>(new_count);
  Mat3 new_m2 = Mat3::Zero();
  if (old_count != 0) new_m2 = node.m2 + weight * delta * delta.transpose();

  if (!finiteVector(new_mean) || !new_m2.allFinite()) return false;

  node.mean = new_mean;
  node.m2 = new_m2;
  node.points = new_count;
  node.occupied_mask |=
      static_cast<std::uint8_t>(1U << childIndex(node, point));
  return true;
}

void AdaptiveVoxelMap::addRetained(Node& node, const Vec3& point) {
  const std::size_t old_count = node.retained_points;
  const std::size_t new_count = old_count + 1;
  const Vec3 delta = point - node.retained_mean;
  const Vec3 new_mean =
      (old_count == 0)
          ? point
          : node.retained_mean + delta / static_cast<double>(new_count);

  ++node.retained_points;
  if (finiteVector(new_mean)) node.retained_mean = new_mean;

  const Vec3 center = node.origin + Vec3::Constant(node.size * 0.5);
  long double dist2 = 0.0L;
  for (int axis = 0; axis < 3; ++axis) {
    const long double d =
        static_cast<long double>(point[axis]) -
        static_cast<long double>(center[axis]);
    dist2 += d * d;
  }
  if (!node.has_anchor || dist2 < node.nearest_dist2) {
    node.nearest_dist2 = dist2;
    node.nearest = point;
  }
  node.has_anchor = true;
}

bool AdaptiveVoxelMap::insertRec(NodeId node_id, const Vec3& point,
                                 const Key& protected_key) {
  assert(node_id != kInvalidNode && node_id < nodes_.size());
  assert(nodes_[node_id].alive);
  assert(nodes_[node_id].depth >= 0 && nodes_[node_id].depth <= options_.max_depth);
  if (!updateAggregate(nodes_[node_id], point)) return false;
  maybeRequestSplit(node_id);

  NodeId child = kInvalidNode;
  bool attempted_child = false;
  int slot = -1;

  // Re-read after PCA; no node allocation has happened yet.
  Node& node = nodes_[node_id];
  if (node.split_requested && node.depth < options_.max_depth) {
    attempted_child = true;
    slot = childIndex(node, point);
    child = node.children[slot];

    if (child == kInvalidNode) {
      if (live_nodes_ >= options_.max_nodes && !makeRoom(protected_key)) {
        ++counters_.capacity_blocked;
      } else {
        const double child_size = node.size * 0.5;
        Vec3 child_origin = node.origin;
        for (int axis = 0; axis < 3; ++axis) {
          if (slot & (1 << axis)) child_origin[axis] += child_size;
        }
        child = allocateNode(node.coarse_key, node.depth + 1, child_origin,
                             child_size);
        if (child == kInvalidNode) ++counters_.capacity_blocked;
      }
    } else if (child >= nodes_.size() || !nodes_[child].alive) {
      child = kInvalidNode;
    }
  }

  if (child != kInvalidNode) {
    // allocateNode() may reallocate nodes_; reacquire the parent by id.
    assert(node_id < nodes_.size() && nodes_[node_id].alive);
    assert(slot >= 0 && slot < kChildCount);
    assert(child < nodes_.size() && nodes_[child].alive);
    Node& parent = nodes_[node_id];
    parent.children[slot] = child;
    parent.subdivided = true;

    if (insertRec(child, point, protected_key)) return true;
    // Numerical failure in a descendant is rare for finite bounded input.
    // Preserve the observation at the parent instead of losing the whole scan.
    ++counters_.rejected_numeric;
  } else if (attempted_child) {
    // Capacity exhaustion has already been counted when allocation failed.
    // The point is retained at this node below.
  }

  addRetained(nodes_[node_id], point);
  return true;
}

void AdaptiveVoxelMap::maybeRequestSplit(NodeId node_id) {
  Node& node = nodes_[node_id];
  if (node.split_requested) return;

  if (node.points < options_.min_points) {
    ++counters_.below_min_points;
    return;
  }
  if (occupiedCount(node.occupied_mask) <
      static_cast<int>(options_.min_occupied_slots)) {
    ++counters_.below_min_slots;
    return;
  }

  if (!node.candidate_counted) {
    node.candidate_counted = true;
    ++counters_.pca_candidates;
  }
  ++counters_.pca_evaluations;

  const PcaResult pca = computePca(node);
  node.pca = pca;
  if (!pca.valid) {
    node.classification = Classification::Unknown;
    ++counters_.pca_failures;
    return;
  }

  if (pca.planar) {
    node.classification = Classification::Planar;
    ++counters_.planar_evaluations;
    return;
  }

  node.classification = Classification::Nonplanar;
  ++counters_.nonplanar_evaluations;
  if (node.depth >= options_.max_depth) {
    if (!node.depth_block_counted) {
      node.depth_block_counted = true;
      node.depth_blocked = true;
      ++counters_.depth_blocked;
    }
    return;
  }

  node.split_requested = true;
  ++counters_.split_requests;
}

PcaResult AdaptiveVoxelMap::computePca(const Node& node) const {
  PcaResult result;
  result.points = node.points;
  result.occupied_slots = static_cast<std::uint8_t>(occupiedCount(node.occupied_mask));
  result.mean = node.mean;

  if (node.points < 2) return result;
  const double denominator = static_cast<double>(node.points - 1);
  Mat3 covariance = node.m2 / denominator;
  covariance = 0.5 * (covariance + covariance.transpose());
  if (!covariance.allFinite()) return result;

  Eigen::SelfAdjointEigenSolver<Mat3> solver(covariance);
  if (solver.info() != Eigen::Success) return result;

  Vec3 eigenvalues = solver.eigenvalues();
  if (!eigenvalues.allFinite()) return result;
  for (int i = 0; i < 3; ++i) {
    if (eigenvalues[i] < 0.0 && eigenvalues[i] > -1e-12) eigenvalues[i] = 0.0;
  }
  if (!(eigenvalues[0] >= 0.0) || !(eigenvalues[1] >= 0.0) ||
      !(eigenvalues[2] > 0.0)) {
    return result;
  }

  const double size_scale = std::max(node.size, kMinResolution);
  const double min_lambda2 = 1e-24 * size_scale * size_scale;
  if (!(eigenvalues[2] > min_lambda2)) return result;

  const double lambda0 = eigenvalues[0];
  const double lambda1 = eigenvalues[1];
  const double lambda2 = eigenvalues[2];
  const double sum = lambda0 + lambda1 + lambda2;
  if (!std::isfinite(sum) || sum <= 0.0) return result;

  result.valid = true;
  result.eigenvalues = eigenvalues;
  result.normal = solver.eigenvectors().col(0);
  const double normal_norm = result.normal.norm();
  if (!(normal_norm > 0.0) || !std::isfinite(normal_norm)) {
    result.normal = Vec3::UnitZ();
  } else {
    result.normal /= normal_norm;
  }
  result.planarity = std::clamp((lambda2 - lambda0) / lambda2, 0.0, 1.0);
  result.surface_variation = lambda0 / sum;
  result.planar = result.planarity >= options_.planar_threshold;
  return result;
}

PcaResult AdaptiveVoxelMap::currentPca(const Node& node) const {
  if (node.points >= options_.min_points &&
      occupiedCount(node.occupied_mask) >=
          static_cast<int>(options_.min_occupied_slots)) {
    return computePca(node);
  }
  return node.pca;
}

bool AdaptiveVoxelMap::anchorOf(const Node& node, Vec3& anchor) const {
  if (!node.has_anchor || node.retained_points == 0) return false;
  if (options_.representative_mode == RepresentativeMode::NearestReal) {
    anchor = node.nearest;
  } else {
    anchor = node.retained_mean.allFinite() ? node.retained_mean : node.nearest;
  }
  return anchor.allFinite();
}

NodeId AdaptiveVoxelMap::rootId(const Key& coarse_key) const {
  auto it = roots_.find(coarse_key);
  return it == roots_.end() ? kInvalidNode : it->second.root;
}

PcaResult AdaptiveVoxelMap::pca(NodeId node_id) const {
  if (node_id == kInvalidNode || node_id >= nodes_.size() ||
      !nodes_[node_id].alive) {
    return PcaResult{};
  }
  return currentPca(nodes_[node_id]);
}

PcaResult AdaptiveVoxelMap::pca(const Key& coarse_key) const {
  return pca(rootId(coarse_key));
}

bool AdaptiveVoxelMap::nodeInfo(NodeId node_id, NodeInfo& info) const {
  if (node_id == kInvalidNode || node_id >= nodes_.size() ||
      !nodes_[node_id].alive) {
    return false;
  }
  const Node& node = nodes_[node_id];
  info = NodeInfo{};
  info.id = node_id;
  info.coarse_key = node.coarse_key;
  info.depth = node.depth;
  info.origin = node.origin;
  info.size = node.size;
  info.points = node.points;
  info.retained_points = node.retained_points;
  info.occupied_slots =
      static_cast<std::uint8_t>(occupiedCount(node.occupied_mask));
  info.occupied_mask = node.occupied_mask;
  info.subdivided = node.subdivided;
  info.split_requested = node.split_requested;
  info.depth_blocked = node.depth_blocked;
  info.has_anchor = node.has_anchor && node.retained_points > 0;
  info.pca = currentPca(node);
  if (info.has_anchor) anchorOf(node, info.anchor);
  return true;
}

std::vector<NodeInfo> AdaptiveVoxelMap::nodeInfos() const {
  std::vector<NodeInfo> result;
  result.reserve(live_nodes_);
  for (NodeId id = 0; id < nodes_.size(); ++id) {
    if (!nodes_[id].alive) continue;
    NodeInfo info;
    if (nodeInfo(id, info)) result.push_back(std::move(info));
  }
  return result;
}

std::vector<Vec3> AdaptiveVoxelMap::anchors(const Key& coarse_key,
                                            AnchorMode mode) const {
  std::vector<Vec3> result;
  collectAnchors(coarse_key, result, mode);
  return result;
}

std::vector<Vec3> AdaptiveVoxelMap::allAnchors(AnchorMode mode) const {
  std::vector<Vec3> result;
  result.reserve(live_nodes_);
  for (const Key& key : lru_) collectAnchors(key, result, mode);
  return result;
}

std::size_t AdaptiveVoxelMap::collectAnchors(const Key& coarse_key,
                                             std::vector<Vec3>& out,
                                             AnchorMode mode) const {
  const NodeId root = rootId(coarse_key);
  if (root == kInvalidNode) return 0;
  const std::size_t before = out.size();

  struct Item {
    NodeId id;
    bool root_level;
  };
  std::vector<Item> stack;
  stack.push_back({root, true});
  while (!stack.empty()) {
    const Item item = stack.back();
    stack.pop_back();
    const Node& node = nodes_[item.id];
    if (!node.alive) continue;

    Vec3 anchor;
    const bool has_anchor = anchorOf(node, anchor);
    bool descend = true;

    if (mode == AnchorMode::CoarseOnly) {
      if (item.root_level && has_anchor) out.push_back(anchor);
      descend = false;
    } else if (mode == AnchorMode::FineOnly) {
      if (!node.subdivided && has_anchor) out.push_back(anchor);
      descend = node.subdivided;
    } else if (has_anchor) {
      out.push_back(anchor);
    }

    if (descend) {
      for (NodeId child : node.children) {
        if (child != kInvalidNode && child < nodes_.size()) {
          stack.push_back({child, false});
        }
      }
    }
  }
  return out.size() - before;
}

bool AdaptiveVoxelMap::coarseAnchor(const Key& coarse_key, Vec3& anchor) const {
  const NodeId root = rootId(coarse_key);
  if (root == kInvalidNode) return false;
  return anchorOf(nodes_[root], anchor);
}

Stats AdaptiveVoxelMap::stats() const {
  Stats result;
  result.nodes = live_nodes_;
  result.roots = roots_.size();
  result.points = total_points_;

  for (const Node& node : nodes_) {
    if (!node.alive) continue;
    Vec3 anchor;
    if (anchorOf(node, anchor)) ++result.anchors;
    const PcaResult current = currentPca(node);
    if (current.valid) {
      if (current.planar) {
        ++result.planar;
      } else {
        ++result.nonplanar;
      }
    }
    if (node.subdivided) ++result.subdivided;
    if (node.split_requested) ++result.split_requested;
    result.max_depth =
        std::max<std::uint32_t>(result.max_depth,
                                static_cast<std::uint32_t>(node.depth));
  }

  result.accepted = counters_.accepted;
  result.rejected_nonfinite = counters_.rejected_nonfinite;
  result.rejected_outside = counters_.rejected_outside;
  result.rejected_numeric = counters_.rejected_numeric;
  result.below_min_points = counters_.below_min_points;
  result.below_min_slots = counters_.below_min_slots;
  result.pca_candidates = counters_.pca_candidates;
  result.pca_evaluations = counters_.pca_evaluations;
  result.pca_failures = counters_.pca_failures;
  result.planar_evaluations = counters_.planar_evaluations;
  result.nonplanar_evaluations = counters_.nonplanar_evaluations;
  result.split_requests = counters_.split_requests;
  result.depth_blocked = counters_.depth_blocked;
  result.capacity_blocked = counters_.capacity_blocked;
  result.evictions = counters_.evictions;
  return result;
}

}  // namespace octvox
}  // namespace LI2Sup
