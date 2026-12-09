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

  LI2Sup::g_multimap_en = false;
  std::cout << "test_octvox_fallback: PASS\n";
  return 0;
}
