#include <cassert>
#include <cmath>
#include <cstddef>
#include <vector>

#include "super_livo_visual_b/pipeline/online_view_fusion.hpp"

using super_livo_visual_b::OnlineViewFusion;

namespace {

void expectVec(const Eigen::Vector3f& value, float r, float g, float b) {
  assert(std::abs(value.x() - r) < 1e-5F);
  assert(std::abs(value.y() - g) < 1e-5F);
  assert(std::abs(value.z() - b) < 1e-5F);
}

}  // namespace

int main() {
  {
    OnlineViewFusion fusion(2, 3, 2);
    fusion.add(0, Eigen::Vector3f(10, 20, 30), 4.0F, 0.8F);
    assert(!fusion.enoughViews(0));
    Eigen::Vector3f rgb;
    float quality = 0.0F;
    assert(!fusion.fusedColor(0, rgb, quality));

    fusion.add(0, Eigen::Vector3f(20, 40, 60), 1.0F, 0.6F);
    assert(fusion.enoughViews(0));
    assert(fusion.fusedColor(0, rgb, quality));
    expectVec(rgb, 15, 30, 45);
    assert(std::abs(quality - 0.8F) < 1e-6F);

    fusion.add(0, Eigen::Vector3f(30, 60, 90), 9.0F, 0.4F);
    assert(fusion.fusedColor(0, rgb, quality));
    expectVec(rgb, 20, 40, 60);
  }

  {
    OnlineViewFusion fusion(1, 3, 2);
    fusion.add(0, Eigen::Vector3f(1, 2, 3), 1.0F, 0.9F);
    fusion.add(0, Eigen::Vector3f(100, 100, 100), 8.0F, 0.9F);
    fusion.add(0, Eigen::Vector3f(2, 4, 6), 2.0F, 0.7F);
    fusion.add(0, Eigen::Vector3f(200, 200, 200), 3.0F, 0.9F);
    // Distances 1,2,3 survive; distance 8 is evicted by the closer third view.
    Eigen::Vector3f rgb;
    float quality = 0.0F;
    assert(fusion.fusedColor(0, rgb, quality));
    expectVec(rgb, 2, 4, 6);
    assert(fusion.viewCount(0) == 3);
  }

  {
    OnlineViewFusion fusion(1, 3, 3);
    fusion.add(0, Eigen::Vector3f(10, 10, 10), 1.0F, 0.5F);
    fusion.add(0, Eigen::Vector3f(20, 20, 20), 2.0F, 0.5F);
    Eigen::Vector3f rgb;
    float quality = 0.0F;
    assert(!fusion.fusedColor(0, rgb, quality));
  }
  return 0;
}
