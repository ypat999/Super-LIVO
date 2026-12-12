#include "OctVoxMap/OctVoxMap.hpp"

#include <Eigen/Core>

#include <iostream>

int main() {
  using Point = Eigen::Vector3f;
  using Map = LI2Sup::OctVoxMap<Point, float>;
  using Heap = Map::KNNHeapType;

  LI2Sup::g_multimap_en = true;
  LI2Sup::g_multimap_min_points = 4;
  LI2Sup::g_multimap_min_slots = 4;
  LI2Sup::g_multimap_max_depth = 0;
  // Force the side index to evict its first root while the authoritative
  // OctVox and its coarse LRU still retain every inserted cell.
  LI2Sup::g_multimap_max_nodes = 1;
  LI2Sup::g_hknn_max_group = -1;
  LI2Sup::g_plane_knn_k = 5;

  Map::Options options(0.5f, 1000);
  Map map(options);
  Map::Points cloud;
  cloud.emplace_back(0.2f, 0.2f, 0.2f);
  cloud.emplace_back(2.2f, 2.2f, 2.2f);
  map.insert(cloud);

  const auto stats = map.adaptiveStats();
  if (stats.evictions == 0) {
    std::cerr << "adaptive capacity eviction was not exercised\n";
    return 1;
  }

  Point query(0.25f, 0.25f, 0.25f);
  Heap heap;
  map.getTopK(query, heap);
  if (heap.count == 0) {
    std::cerr << "adaptive eviction left an empty legacy map neighborhood\n";
    return 2;
  }
  Heap vn_heap;
  map.getTopK_VN(query, vn_heap);
  if (vn_heap.count == 0) {
    std::cerr << "VN adaptive eviction fallback returned no candidates\n";
    return 3;
  }

  // Regression: an adaptive root evicted independently of the authoritative
  // OctVox must not be treated as complete if a later point revisits that
  // still-live legacy cell.  Re-creating it from only the new observation
  // silently drops all pre-eviction anchors.  Put the competing root far
  // outside the query's 3x3x3 neighborhood so the generic missing-root check
  // cannot trigger and mask the stale rebuilt root.
  {
    Map revisit_map(options);
    Map::Points seed;
    seed.emplace_back(0.10f, 0.10f, 0.10f);
    seed.emplace_back(0.40f, 0.10f, 0.10f);
    seed.emplace_back(0.10f, 0.40f, 0.10f);
    seed.emplace_back(0.10f, 0.10f, 0.40f);
    revisit_map.insert(seed);

    Map::Points far_point;
    far_point.emplace_back(10.2f, 10.2f, 10.2f);
    revisit_map.insert(far_point);  // adaptive evicts root (0,0,0)

    Map::Points revisit;
    revisit.emplace_back(0.40f, 0.40f, 0.40f);
    revisit_map.insert(revisit);  // rebuilds (0,0,0) from just one point

    Point revisit_query(0.25f, 0.25f, 0.25f);
    Heap adaptive;
    revisit_map.getTopK_VN(revisit_query, adaptive);

    LI2Sup::g_multimap_en = false;
    Heap legacy;
    revisit_map.getTopK_VN(revisit_query, legacy);
    LI2Sup::g_multimap_en = true;

    if (legacy.count < 4) {
      std::cerr << "regression setup did not retain enough legacy points\n";
      return 4;
    }
    if (adaptive.count != legacy.count) {
      std::cerr << "stale rebuilt adaptive root changed VN candidates: "
                << static_cast<int>(adaptive.count) << " vs legacy "
                << static_cast<int>(legacy.count) << "\n";
      return 5;
    }
  }

  LI2Sup::g_multimap_en = false;
  std::cout << "test_octvox_fallback: PASS\n";
  return 0;
}
