#pragma once

// Independent adaptive octree-voxel math/container core (ROS-free).
//
// Coarse root keys are compatible with OctVoxMap's KEY:
//   key = floor(world_point / coarse_resolution)
// Every node owns [origin, origin + size)^3 and at most 8 children.
//
// A node's aggregate points/mean/M2/mask include all descendants. Its
// retained_* fields summarize only observations accepted by that node itself.
// When a node requests a split, subsequent observations are routed to children;
// earlier observations stay in the parent's retained coarse anchor. Effective
// anchor enumeration returns parent and child representatives without
// duplicating those earlier observations.

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <list>
#include <unordered_map>
#include <utility>
#include <vector>

namespace LI2Sup {
namespace octvox {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Key = Eigen::Vector3i;
using NodeId = std::uint32_t;

constexpr NodeId kInvalidNode = std::numeric_limits<NodeId>::max();

struct KeyHash {
  std::size_t operator()(const Key& key) const noexcept {
    std::size_t h = static_cast<std::size_t>(static_cast<std::uint32_t>(key[0]));
    h ^= static_cast<std::size_t>(static_cast<std::uint32_t>(key[1])) *
             0x9e3779b97f4a7c15ULL +
         (h << 6U) + (h >> 2U);
    h ^= static_cast<std::size_t>(static_cast<std::uint32_t>(key[2])) *
             0xbf58476d1ce4e5b9ULL +
         (h << 6U) + (h >> 2U);
    return h;
  }
};

enum class RepresentativeMode : std::uint8_t {
  Mean = 0,
  NearestReal = 1,
};

enum class AnchorMode : std::uint8_t {
  // Retained anchor of every node: parent historical + descendant anchors.
  Effective = 0,
  // Only each coarse root's retained anchor.
  CoarseOnly = 1,
  // Nodes without children only. A subdivided parent's historical anchor is
  // intentionally omitted; use Effective when pre-split points must remain
  // queryable.
  FineOnly = 2,
};

struct Options {
  double coarse_resolution = 0.5;  // clamped to [1e-6, 1e4]
  std::size_t max_nodes = 100000;  // hard live-node limit, at least 1
  std::size_t min_points = 12;     // clamped to [1, 1e9]; PCA needs >= 2
  std::size_t min_occupied_slots = 4;  // clamped to [4, 8] per AC-5
  int max_depth = 2;                   // clamped to [0, 16]
  // Primary metric: (lambda2 - lambda0) / lambda2, lambda0<=lambda1<=lambda2.
  double planar_threshold = 0.9;  // clamped to [0, 1]
  RepresentativeMode representative_mode = RepresentativeMode::Mean;
};

struct PcaResult {
  bool valid = false;
  bool planar = false;
  std::size_t points = 0;
  std::uint8_t occupied_slots = 0;  // count, not bit mask
  Vec3 mean = Vec3::Zero();
  Vec3 eigenvalues = Vec3::Zero();  // ascending lambda0 <= lambda1 <= lambda2
  Vec3 normal = Vec3::UnitZ();      // eigenvector of lambda0
  double planarity = 0.0;           // (lambda2 - lambda0) / lambda2
  double surface_variation = 0.0;   // lambda0 / (lambda0 + lambda1 + lambda2)
};

struct Stats {
  // Current gauges computed from live nodes.
  std::size_t nodes = 0;
  std::size_t roots = 0;
  std::size_t points = 0;  // unique accepted observations, not ancestor sums
  std::size_t anchors = 0;
  std::size_t planar = 0;      // live nodes classified planar at last PCA
  std::size_t nonplanar = 0;   // live nodes classified non-planar at last PCA
  std::size_t subdivided = 0;  // live nodes with at least one child
  std::size_t split_requested = 0;
  std::uint32_t max_depth = 0;

  // Cumulative event counters since clear()/resetStatistics().
  std::uint64_t accepted = 0;
  std::uint64_t rejected_nonfinite = 0;
  std::uint64_t rejected_outside = 0;
  std::uint64_t rejected_numeric = 0;
  std::uint64_t below_min_points = 0;
  std::uint64_t below_min_slots = 0;
  std::uint64_t pca_candidates = 0;   // unique nodes passing both gates
  std::uint64_t pca_evaluations = 0;   // repeated evaluations on those nodes
  std::uint64_t pca_failures = 0;
  std::uint64_t planar_evaluations = 0;
  std::uint64_t nonplanar_evaluations = 0;
  std::uint64_t split_requests = 0;
  std::uint64_t depth_blocked = 0;  // unique nodes blocked by max depth
  std::uint64_t capacity_blocked = 0;  // insertion/routing attempts blocked
  std::uint64_t evictions = 0;  // whole coarse roots evicted
};

struct NodeInfo {
  NodeId id = kInvalidNode;
  Key coarse_key = Key::Zero();
  int depth = 0;
  Vec3 origin = Vec3::Zero();
  double size = 0.0;
  std::size_t points = 0;
  std::size_t retained_points = 0;
  std::uint8_t occupied_slots = 0;
  std::uint8_t occupied_mask = 0;
  bool subdivided = false;
  bool split_requested = false;
  bool depth_blocked = false;
  bool has_anchor = false;
  Vec3 anchor = Vec3::Zero();
  PcaResult pca;
};

class AdaptiveVoxelMap {
 public:
  using EvictionCallback = std::function<void(const Key& coarse_key)>;
  using LruIterator = std::list<Key>::iterator;

  explicit AdaptiveVoxelMap(const Options& options = Options{});

  void clear();
  void reset() { clear(); }
  void resetStatistics();

  const Options& options() const { return options_; }

  // World insertion. Rejects non-finite and out-of-int32-range coordinates
  // without creating a root.
  bool insertWorld(const Vec3& world_point);

  // local_point is relative to the coarse root minimum corner and must be
  // finite in [0, coarse_resolution)^3.
  bool insertLocal(const Key& coarse_key, const Vec3& local_point);

  // LRU is maintained at coarse-root granularity. Successful insertion touches
  // the root; evict() removes its entire subtree.
  bool touch(const Key& coarse_key);
  bool evict(const Key& coarse_key);
  void setEvictionCallback(EvictionCallback callback) {
    eviction_callback_ = std::move(callback);
  }

  NodeId rootId(const Key& coarse_key) const;
  bool hasRoot(const Key& coarse_key) const { return roots_.find(coarse_key) != roots_.end(); }
  PcaResult pca(NodeId node) const;
  PcaResult pca(const Key& coarse_key) const;
  bool nodeInfo(NodeId node, NodeInfo& info) const;
  std::vector<NodeInfo> nodeInfos() const;

  std::vector<Vec3> anchors(const Key& coarse_key,
                            AnchorMode mode = AnchorMode::Effective) const;
  std::vector<Vec3> allAnchors(
      AnchorMode mode = AnchorMode::Effective) const;
  std::size_t collectAnchors(const Key& coarse_key, std::vector<Vec3>& out,
                             AnchorMode mode = AnchorMode::Effective) const;
  bool coarseAnchor(const Key& coarse_key, Vec3& anchor) const;

  Stats stats() const;
  std::size_t size() const { return live_nodes_; }
  std::size_t totalPoints() const { return total_points_; }
  bool empty() const { return live_nodes_ == 0; }

  static constexpr int maxAllowedDepth() { return 16; }
  static constexpr std::size_t kChildCount = 8;

 private:
  enum class Classification : std::uint8_t {
    Unknown = 0,
    Planar = 1,
    Nonplanar = 2
  };

  struct Node {
    Key coarse_key = Key::Zero();
    Vec3 origin = Vec3::Zero();
    Vec3 mean = Vec3::Zero();
    Vec3 retained_mean = Vec3::Zero();
    Vec3 nearest = Vec3::Zero();
    Mat3 m2 = Mat3::Zero();
    long double nearest_dist2 = std::numeric_limits<long double>::infinity();
    double size = 0.0;
    std::array<NodeId, kChildCount> children{};
    std::size_t points = 0;           // aggregate, including descendants
    std::size_t retained_points = 0;  // only this node's own observations
    int depth = 0;
    std::uint8_t occupied_mask = 0;
    bool alive = false;
    bool has_anchor = false;
    bool subdivided = false;
    bool split_requested = false;
    bool depth_blocked = false;
    bool depth_block_counted = false;
    bool candidate_counted = false;
    Classification classification = Classification::Unknown;
    PcaResult pca;

    Node() { children.fill(kInvalidNode); }
  };

  struct RootEntry {
    NodeId root = kInvalidNode;
    LruIterator lru;
  };

  struct Counters {
    std::uint64_t accepted = 0;
    std::uint64_t rejected_nonfinite = 0;
    std::uint64_t rejected_outside = 0;
    std::uint64_t rejected_numeric = 0;
    std::uint64_t below_min_points = 0;
    std::uint64_t below_min_slots = 0;
    std::uint64_t pca_candidates = 0;
    std::uint64_t pca_evaluations = 0;
    std::uint64_t pca_failures = 0;
    std::uint64_t planar_evaluations = 0;
    std::uint64_t nonplanar_evaluations = 0;
    std::uint64_t split_requests = 0;
    std::uint64_t depth_blocked = 0;
    std::uint64_t capacity_blocked = 0;
    std::uint64_t evictions = 0;
  };

  using NodeAllocator = Eigen::aligned_allocator<Node>;
  using NodeVector = std::vector<Node, NodeAllocator>;
  using RootMap = std::unordered_map<Key, RootEntry, KeyHash>;

  bool worldToKey(const Vec3& world_point, Key& key);
  bool insertKeyed(const Key& coarse_key, const Vec3& world_point);
  NodeId getOrCreateRoot(const Key& coarse_key);
  NodeId allocateNode(const Key& coarse_key, int depth, const Vec3& origin,
                      double size);
  bool makeRoom(const Key& protected_key);
  bool insertRec(NodeId node, const Vec3& point, const Key& protected_key);
  bool updateAggregate(Node& node, const Vec3& point);
  void addRetained(Node& node, const Vec3& point);
  int childIndex(const Node& node, const Vec3& point) const;
  void maybeRequestSplit(NodeId node);
  PcaResult computePca(const Node& node) const;
  PcaResult currentPca(const Node& node) const;
  bool anchorOf(const Node& node, Vec3& anchor) const;
  void releaseSubtree(NodeId root);

  Options options_;
  double inv_resolution_ = 2.0;
  std::size_t live_nodes_ = 0;
  std::size_t total_points_ = 0;
  NodeVector nodes_;
  std::vector<NodeId> free_nodes_;
  RootMap roots_;
  std::list<Key> lru_;
  Counters counters_;
  EvictionCallback eviction_callback_;
};

}  // namespace octvox
}  // namespace LI2Sup
