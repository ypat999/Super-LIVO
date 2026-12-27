#include "OctVoxMap/adaptive_voxel.hpp"

#include <random>
#include <vector>

int main() {
  using namespace LI2Sup::octvox;
  Options options;
  options.coarse_resolution = 0.5;
  options.max_nodes = 97;
  options.min_points = 5;
  options.min_occupied_slots = 4;
  options.max_depth = 3;
  AdaptiveVoxelMap map(options);
  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> unit(0.0, 0.499);
  std::uniform_int_distribution<int> cell(-4, 4);
  for (int step = 0; step < 200000; ++step) {
    Key key(cell(rng), cell(rng), cell(rng));
    Vec3 p(key.cast<double>() * 0.5 + Vec3(unit(rng), unit(rng), unit(rng)));
    if (!map.insertWorld(p)) return 1;
    if ((step % 37) == 0) {
      const auto anchors = map.anchors(key, AnchorMode::Effective);
      for (const auto &a : anchors)
        if (!a.allFinite()) return 2;
    }
    if ((step % 1009) == 0) {
      const auto infos = map.nodeInfos();
      if (infos.size() > options.max_nodes) return 3;
      for (const auto &info : infos) {
        if (!info.coarse_key.allFinite() || info.size <= 0.0) return 4;
      }
    }
    if ((step % 17001) == 0) map.resetStatistics();
  }
  map.clear();
  if (map.stats().nodes != 0 || !map.allAnchors().empty()) return 5;
  return 0;
}
