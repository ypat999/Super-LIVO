#include <cstdio>

#include "pointcloud_colorizer/occlusion_check.hpp"

namespace {
int failures = 0;
void expect(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++failures;
  }
}
}  // namespace

int main() {
  colorizer::OcclusionChecker::Options options;
  options.check_depth_edges = true;
  options.edge_threshold = 0.5;
  options.edge_reject_far_only = true;
  colorizer::OcclusionChecker checker(options);
  checker.beginFrame(9, 9);
  // Near foreground at the center and far background on one side.
  for (int v = 3; v <= 5; ++v) {
    for (int u = 3; u <= 5; ++u) checker.insertDepth({u, v}, 3.0);
  }
  checker.insertDepth({6, 4}, 5.0);

  colorizer::ProjectionResult p;
  p.in_fov = true;
  p.pixel = {4, 4};
  p.depth = 3.0;
  expect(!checker.isDepthEdge(p), "near-side foreground point must be retained");
  p.pixel = {6, 4};
  p.depth = 5.0;
  expect(checker.isDepthEdge(p), "far-side depth-discontinuous point must be rejected");

  colorizer::OcclusionChecker flat(options);
  flat.beginFrame(9, 9);
  for (int v = 3; v <= 5; ++v) {
    for (int u = 3; u <= 5; ++u) flat.insertDepth({u, v}, 3.0);
  }
  p.pixel = {4, 4};
  p.depth = 3.0;
  expect(!flat.isDepthEdge(p), "flat surface must not be classified as an edge");

  if (failures == 0) std::puts("test_occlusion_check: ALL PASS");
  return failures ? 1 : 0;
}
