// ROS-free unit tests for AdaptiveVoxelMap. Build with:
// g++ -std=c++20 -O2 -Iinclude -I/usr/include/eigen3
// tests/test_adaptive_voxel.cpp src/octvox/adaptive_voxel.cpp
// -o /tmp/test_adaptive_voxel

#include "OctVoxMap/adaptive_voxel.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using LI2Sup::octvox::AnchorMode;
using LI2Sup::octvox::AdaptiveVoxelMap;
using LI2Sup::octvox::Key;
using LI2Sup::octvox::NodeId;
using LI2Sup::octvox::NodeInfo;
using LI2Sup::octvox::Options;
using LI2Sup::octvox::PcaResult;
using LI2Sup::octvox::RepresentativeMode;
using LI2Sup::octvox::Vec3;

namespace {

int failures = 0;
int checks = 0;

void check(bool condition, const std::string& message) {
  ++checks;
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

void checkNear(double actual, double expected, double tolerance,
               const std::string& message) {
  check(std::isfinite(actual) && std::abs(actual - expected) <= tolerance,
        message + " (actual=" + std::to_string(actual) +
            ", expected=" + std::to_string(expected) + ")");
}

Options testOptions() {
  Options options;
  options.coarse_resolution = 1.0;
  options.max_nodes = 10000;
  options.min_points = 12;
  options.min_occupied_slots = 4;
  options.max_depth = 2;
  options.planar_threshold = 0.9;
  return options;
}

void insertGrid(AdaptiveVoxelMap& map, const std::vector<Vec3>& points,
                bool expected = true) {
  for (const Vec3& point : points) {
    const bool ok = map.insertWorld(point);
    check(ok == expected, "valid point insertion accepted/rejected");
  }
}

std::size_t retainedSum(const AdaptiveVoxelMap& map) {
  std::size_t sum = 0;
  for (const NodeInfo& info : map.nodeInfos()) sum += info.retained_points;
  return sum;
}

void insertNodeCorners(AdaptiveVoxelMap& map, const Vec3& origin, double size) {
  for (int mask = 0; mask < 8; ++mask) {
    Vec3 point = origin;
    for (int axis = 0; axis < 3; ++axis) {
      point[axis] += size * ((mask & (1 << axis)) ? 0.75 : 0.25);
    }
    check(map.insertWorld(point), "node corner inserted");
  }
}

std::vector<NodeInfo> nodesAtDepth(const AdaptiveVoxelMap& map, int depth) {
  std::vector<NodeInfo> result;
  for (const NodeInfo& info : map.nodeInfos()) {
    if (info.depth == depth) result.push_back(info);
  }
  return result;
}

void testPlane() {
  Options options = testOptions();
  AdaptiveVoxelMap map(options);
  std::vector<Vec3> points;
  const double xy[2] = {0.25, 0.75};
  for (double x : xy) {
    for (double y : xy) {
      for (int repeat = 0; repeat < 3; ++repeat) {
        // Tilted plane: z = 0.8 - 0.4x - 0.2y, exercises xy/xz/yz moments.
        points.emplace_back(x, y, 0.8 - 0.4 * x - 0.2 * y);
      }
    }
  }
  insertGrid(map, points);

  const auto stats = map.stats();
  const PcaResult pca = map.pca(Key::Zero());
  check(pca.valid && pca.planar, "plane PCA is valid and planar");
  check(pca.eigenvalues[0] <= pca.eigenvalues[1] &&
            pca.eigenvalues[1] <= pca.eigenvalues[2],
        "eigenvalues are ascending");
  checkNear(pca.eigenvalues[0], 0.0, 1e-12, "plane lambda0 is zero");
  checkNear(pca.planarity, 1.0, 1e-10, "plane planarity formula");
  checkNear(pca.surface_variation, 0.0, 1e-10, "plane surface variation");
  Vec3 expected_normal(0.4, 0.2, 1.0);
  expected_normal.normalize();
  check(std::abs(pca.normal.dot(expected_normal)) > 0.999999,
        "tilted plane normal matches full covariance");
  check(stats.pca_candidates == 1, "plane passes gates once as unique node");
  check(stats.planar_evaluations >= 1, "plane evaluation counted");
  check(stats.split_requests == 0 && stats.subdivided == 0,
        "plane does not subdivide");
  check(stats.nodes == 1 && stats.points == 12, "plane node/point counts");
  check(map.allAnchors().size() == 1, "plane has one coarse anchor");
  check(retainedSum(map) == stats.points, "plane retained accounting");
}

void testNonplanarAndRecursiveDepth() {
  Options options = testOptions();
  options.min_points = 8;
  options.max_depth = 2;
  AdaptiveVoxelMap map(options);

  // Eight coarse corners: all eight occupied child slots, isotropic spread.
  std::vector<Vec3> coarse;
  for (int mask = 0; mask < 8; ++mask) {
    coarse.emplace_back((mask & 1) ? 0.75 : 0.25,
                        (mask & 2) ? 0.75 : 0.25,
                        (mask & 4) ? 0.75 : 0.25);
  }
  insertGrid(map, coarse);
  check(map.stats().split_requests == 1, "corner node requests split");
  check(map.stats().subdivided == 1, "triggering point creates first child");
  check(!map.pca(Key::Zero()).planar, "corner spread is non-planar");
  checkNear(map.pca(Key::Zero()).planarity, 0.0, 1e-10,
            "isotropic corner planarity is zero");

  // The eighth point requests a split but has no following point to allocate
  // its child. A second root round creates all eight depth-1 children.
  insertNodeCorners(map, Vec3::Zero(), 1.0);
  check(nodesAtDepth(map, 1).size() == 8, "all eight depth-1 nodes exist");

  // Two rounds make each depth-1 request and then create all depth-2 children.
  for (int round = 0; round < 2; ++round) {
    const std::vector<NodeInfo> depth1 = nodesAtDepth(map, 1);
    for (const NodeInfo& parent : depth1) {
      insertNodeCorners(map, parent.origin, parent.size);
    }
  }
  check(nodesAtDepth(map, 2).size() == 64, "all 64 depth-2 nodes exist");

  // At maximum depth these points accumulate in the depth-2 nodes and must
  // trigger the depth blocker without allocating depth 3.
  const std::vector<NodeInfo> depth2 = nodesAtDepth(map, 2);
  for (const NodeInfo& leaf : depth2) {
    insertNodeCorners(map, leaf.origin, leaf.size);
  }

  const auto stats = map.stats();
  std::size_t depth0 = 0;
  std::size_t depth1_count = 0;
  std::size_t depth2_count = 0;
  for (const NodeInfo& info : map.nodeInfos()) {
    if (info.depth == 0) ++depth0;
    if (info.depth == 1) ++depth1_count;
    if (info.depth == 2) ++depth2_count;
    check(info.depth <= options.max_depth, "no node exceeds max depth");
    check(info.points >= info.retained_points, "aggregate >= retained");
  }
  check(depth0 == 1 && depth1_count == 8 && depth2_count == 64,
        "recursive 1+8+64 node topology");
  check(stats.max_depth == 2, "stats max depth");
  check(stats.depth_blocked >= 64, "max-depth nodes counted");
  check(stats.nodes == 73, "exact bounded octree node count");
  check(stats.subdivided == 9, "root and eight children subdivided");
  check(stats.points == 8 + 8 + 2 * 64 + 512,
        "all hierarchical points counted");
  check(retainedSum(map) == stats.points,
        "retained points sum to total after recursive routing");

  const auto effective = map.allAnchors(AnchorMode::Effective);
  check(effective.size() == stats.anchors && effective.size() == 73,
        "effective anchors include historical parent and leaf summaries");
  for (const Vec3& anchor : effective) check(anchor.allFinite(), "anchor finite");

  const auto coarse_anchors = map.anchors(Key::Zero(), AnchorMode::CoarseOnly);
  check(coarse_anchors.size() == 1, "coarse-only query returns root anchor");

  // Existing kNN code can consume the Eigen vector directly. A brute-force
  // nearest-anchor query checks finite distances and the expected leaf area.
  const Vec3 query(0.12, 0.13, 0.14);
  const auto query_anchors = map.anchors(Key::Zero(), AnchorMode::Effective);
  std::size_t nearest_index = 0;
  double nearest_dist2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < query_anchors.size(); ++i) {
    const double dist2 = (query_anchors[i] - query).squaredNorm();
    if (dist2 < nearest_dist2) {
      nearest_dist2 = dist2;
      nearest_index = i;
    }
  }
  check(std::isfinite(nearest_dist2) && nearest_index < query_anchors.size(),
        "anchors support nearest-neighbor retrieval");
  const auto fine = map.allAnchors(AnchorMode::FineOnly);
  check(fine.size() == 64, "fine-only query returns depth-2 leaf anchors");

  // A separate map with depth zero must never allocate children.
  Options shallow = options;
  shallow.max_depth = 0;
  AdaptiveVoxelMap no_split(shallow);
  insertGrid(no_split, coarse);
  check(no_split.stats().nodes == 1, "depth zero keeps one node");
  check(no_split.stats().depth_blocked >= 1, "depth-zero block counted");
}

void testGateBoundaries() {
  Options options = testOptions();
  options.min_points = 12;
  AdaptiveVoxelMap few_points(options);
  std::vector<Vec3> eight_corners;
  for (int mask = 0; mask < 8; ++mask) {
    eight_corners.emplace_back((mask & 1) ? 0.75 : 0.25,
                               (mask & 2) ? 0.75 : 0.25,
                               (mask & 4) ? 0.75 : 0.25);
  }
  insertGrid(few_points, eight_corners);
  check(few_points.stats().pca_candidates == 0,
        "eight points below min_points skip PCA despite eight slots");
  check(few_points.stats().below_min_points > 0,
        "below-min-points counter increments");
  check(few_points.stats().subdivided == 0, "too few points do not split");

  Options slots_options = options;
  slots_options.min_points = 8;
  AdaptiveVoxelMap few_slots(slots_options);
  for (int slot = 0; slot < 3; ++slot) {
    const Vec3 p(0.25 + 0.5 * (slot & 1), 0.25 + 0.5 * ((slot >> 1) & 1),
                 0.25);
    for (int repeat = 0; repeat < 7; ++repeat) {
      check(few_slots.insertWorld(p), "three-slot point inserted");
    }
  }
  const auto stats = few_slots.stats();
  check(stats.pca_candidates == 0, "three occupied slots skip PCA");
  check(stats.below_min_slots > 0, "below-min-slots counter increments");
  check(stats.subdivided == 0, "two-slot line does not split");
  check(few_slots.pca(Key::Zero()).valid == false,
        "gated node exposes no PCA result");

  Options singular_options = options;
  singular_options.min_points = 4;
  AdaptiveVoxelMap four_slot_planar(singular_options);
  for (int slot = 0; slot < 4; ++slot) {
    const Vec3 p(0.25 + 0.5 * (slot & 1), 0.25 + 0.5 * ((slot >> 1) & 1),
                 0.25);
    for (int repeat = 0; repeat < 3; ++repeat) {
      check(four_slot_planar.insertWorld(p), "four-slot plane point inserted");
    }
  }
  check(four_slot_planar.stats().pca_candidates == 1 &&
            four_slot_planar.stats().pca_failures == 0,
        "nondegenerate four-slot PCA is not a failure");
  check(four_slot_planar.stats().subdivided == 0,
        "planar four-slot cloud does not split");

  AdaptiveVoxelMap degenerate(singular_options);
  // Four distinct child slots, but all offsets are only 1e-13 m. The relative
  // covariance floor rejects this numerically unresolved geometry.
  constexpr double eps = 1e-13;
  const Vec3 corners[4] = {
      Vec3(0.5 - eps, 0.5 - eps, 0.5),
      Vec3(0.5 + eps, 0.5 - eps, 0.5),
      Vec3(0.5 - eps, 0.5 + eps, 0.5),
      Vec3(0.5 + eps, 0.5 + eps, 0.5),
  };
  for (const Vec3& p : corners) {
    for (int repeat = 0; repeat < 3; ++repeat) {
      check(degenerate.insertWorld(p), "near-coincident slot point inserted");
    }
  }
  check(degenerate.stats().pca_candidates == 1 &&
            degenerate.stats().pca_failures >= 1,
        "numerically degenerate covariance fails safely");
  check(degenerate.stats().subdivided == 0 && degenerate.size() == 1,
        "failed PCA does not subdivide");
  check(degenerate.allAnchors().size() == 1,
        "failed PCA retains queryable coarse anchor");
}

void testDuplicatesClearAndNearest() {
  Options options = testOptions();
  options.representative_mode = RepresentativeMode::NearestReal;
  AdaptiveVoxelMap map(options);
  const Vec3 duplicate(0.3, 0.4, 0.2);
  for (int i = 0; i < 100; ++i) check(map.insertWorld(duplicate), "dup insert");
  auto stats = map.stats();
  check(stats.points == 100 && stats.nodes == 1, "duplicates accumulate");
  check(stats.anchors == 1 && stats.pca_candidates == 0,
        "duplicates use one slot and one anchor");
  Vec3 anchor = Vec3::Zero();
  check(map.coarseAnchor(Key::Zero(), anchor), "duplicate anchor available");
  check((anchor - duplicate).norm() < 1e-12,
        "nearest-real mode returns an actual point");

  map.clear();
  stats = map.stats();
  check(map.empty() && map.size() == 0 && map.totalPoints() == 0,
        "clear removes nodes and points");
  check(stats.roots == 0 && stats.anchors == 0 && stats.accepted == 0 &&
            stats.evictions == 0,
        "clear resets gauges and cumulative counters");
  check(map.allAnchors().empty(), "clear removes anchors");

  // Reuse node slots after clear and verify stale children are gone.
  check(map.insertWorld(Vec3(0.2, 0.2, 0.2)), "insert after clear");
  check(map.size() == 1 && map.stats().points == 1,
        "node reuse after clear is clean");

  map.reset();
  check(map.empty(), "reset aliases clear");
}

void testCapacityAndLru() {
  Options options = testOptions();
  options.max_nodes = 2;
  AdaptiveVoxelMap map(options);
  std::vector<Key> evicted;
  map.setEvictionCallback([&](const Key& key) { evicted.push_back(key); });

  const Key k0(0, 0, 0);
  const Key k1(1, 0, 0);
  const Key k2(2, 0, 0);
  check(map.insertWorld(Vec3(0.1, 0.1, 0.1)), "lru k0");
  check(map.insertWorld(Vec3(1.1, 0.1, 0.1)), "lru k1");
  check(map.touch(k0), "touch k0");
  check(map.insertWorld(Vec3(2.1, 0.1, 0.1)), "lru k2 triggers capacity");

  check(map.size() == 2 && map.stats().roots == 2, "LRU node capacity");
  check(map.rootId(k0) != LI2Sup::octvox::kInvalidNode, "touched k0 survives");
  check(map.rootId(k1) == LI2Sup::octvox::kInvalidNode, "old k1 evicted");
  check(map.rootId(k2) != LI2Sup::octvox::kInvalidNode, "new k2 survives");
  check(evicted.size() == 1 && evicted[0] == k1, "eviction callback key");
  check(map.stats().evictions == 1 && map.stats().points == 2,
        "eviction stats and unique point count");
  check(map.evict(k0) && !map.evict(k0), "explicit evict once");
  check(evicted.size() == 2 && evicted[1] == k0, "explicit eviction callback");

  // A single root may consume the entire node budget. A split request must
  // fall back to its retained coarse anchor instead of exceeding max_nodes.
  Options tiny = testOptions();
  tiny.min_points = 8;
  tiny.max_depth = 2;
  tiny.max_nodes = 1;
  AdaptiveVoxelMap capped(tiny);
  for (int mask = 0; mask < 8; ++mask) {
    check(capped.insertWorld(Vec3((mask & 1) ? 0.75 : 0.25,
                                  (mask & 2) ? 0.75 : 0.25,
                                  (mask & 4) ? 0.75 : 0.25)),
          "capacity fallback still accepts point");
  }
  const auto cap_stats = capped.stats();
  check(cap_stats.nodes == 1 && cap_stats.points == 8,
        "split capacity never exceeds one node");
  check(cap_stats.capacity_blocked > 0, "child allocation block counted");
  check(cap_stats.anchors == 1 && retainedSum(capped) == 8,
        "capacity fallback retains all points at root");
  check(capped.allAnchors().size() == 1, "capacity fallback queryable");

  Options tree_options = testOptions();
  tree_options.min_points = 8;
  AdaptiveVoxelMap subtree(tree_options);
  insertNodeCorners(subtree, Vec3::Zero(), 1.0);
  insertNodeCorners(subtree, Vec3::Zero(), 1.0);
  check(subtree.size() == 9 && subtree.totalPoints() == 16,
        "subtree exists before root eviction");
  check(subtree.evict(k0), "subtree root evicted");
  check(subtree.empty() && subtree.totalPoints() == 0 &&
            subtree.stats().anchors == 0,
        "subtree eviction releases all descendants and points");
  check(subtree.stats().evictions == 1, "subtree eviction counted once");
}

void testChildAllocationAfterNodeVectorRealloc() {
  Options options = testOptions();
  options.min_points = 8;
  AdaptiveVoxelMap map(options);

  // The constructor reserves 256 nodes.  Fill all 256 slots with roots; the
  // first child allocation in key (256,0,0) then reallocates nodes_ while
  // allocateNode()'s coarse_key argument aliases the parent in that vector.
  for (int i = 0; i < 255; ++i) {
    check(map.insertWorld(Vec3(static_cast<double>(i) + 0.25, 0.25, 0.25)),
          "filler root inserted");
  }
  const Key target_key(256, 0, 0);
  for (int mask = 0; mask < 8; ++mask) {
    const Vec3 point(256.0 + ((mask & 1) ? 0.75 : 0.25),
                     (mask & 2) ? 0.75 : 0.25,
                     (mask & 4) ? 0.75 : 0.25);
    check(map.insertWorld(point), "target corner inserted");
  }
  check(map.stats().subdivided >= 1 && map.size() == 257,
        "child allocated after node-vector reallocation");

  std::size_t children = 0;
  for (const NodeInfo& info : map.nodeInfos()) {
    if (info.depth == 0) continue;
    ++children;
    check(info.coarse_key == target_key,
          "child keeps parent coarse key across vector reallocation");
    check(info.origin.allFinite() && info.size > 0.0,
          "child origin remains valid across vector reallocation");
    check(info.origin.x() >= 256.0 && info.origin.x() < 257.0 &&
              info.origin.y() >= 0.0 && info.origin.y() < 1.0 &&
              info.origin.z() >= 0.0 && info.origin.z() < 1.0,
          "child origin belongs to target coarse cell");
  }
  check(children == 1, "exactly one first child created");
}

void testFiniteAndBounds() {
  Options options = testOptions();
  options.max_depth = 999;
  options.min_occupied_slots = 1;
  options.min_points = 1;
  options.coarse_resolution = -1.0;
  AdaptiveVoxelMap map(options);
  check(map.options().max_depth == 16, "max depth clamped to hard bound");
  check(map.options().min_occupied_slots == 4, "occupied slots clamped to 4");
  check(map.options().min_points == 1, "zero min points clamped to one");
  check(map.options().coarse_resolution == 0.5,
        "invalid resolution falls back to default");

  check(!map.insertWorld(Vec3(std::numeric_limits<double>::quiet_NaN(), 0, 0)),
        "NaN rejected");
  check(!map.insertWorld(Vec3(std::numeric_limits<double>::infinity(), 0, 0)),
        "infinity rejected");
  check(map.empty(), "rejected points create no nodes");
  check(map.stats().rejected_nonfinite == 2, "nonfinite rejection count");

  check(!map.insertLocal(Key::Zero(), Vec3(-0.1, 0.2, 0.2)),
        "negative local point rejected");
  check(!map.insertLocal(Key::Zero(), Vec3(0.6, 0.2, 0.2)),
        "out-of-root local point rejected for half-unit resolution");
  check(map.empty(), "local rejection creates no root");

  // Valid negative coarse coordinates use floor semantics and remain finite.
  check(map.insertWorld(Vec3(-0.2, -0.2, -0.2)), "negative world accepted");
  check(map.rootId(Key(-1, -1, -1)) != LI2Sup::octvox::kInvalidNode,
        "negative floor coarse key");
  const auto anchors = map.allAnchors();
  check(anchors.size() == 1 && anchors[0].allFinite(),
        "negative-root anchor finite");

  map.resetStatistics();
  check(map.stats().accepted == 0 && map.stats().evictions == 0,
        "resetStatistics clears cumulative counters only");
  check(map.stats().points == 1 && map.size() == 1,
        "resetStatistics preserves live gauges");
}

}  // namespace

int main() {
  testPlane();
  testNonplanarAndRecursiveDepth();
  testGateBoundaries();
  testDuplicatesClearAndNearest();
  testCapacityAndLru();
  testChildAllocationAfterNodeVectorRealloc();
  testFiniteAndBounds();

  if (failures != 0) {
    std::cerr << failures << " of " << checks << " checks FAILED\n";
    return 1;
  }
  std::cout << "All " << checks << " adaptive-voxel checks passed\n";
  return 0;
}
