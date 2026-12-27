#ifndef FAST_LIVO_VIO_SAMPLING_HPP_
#define FAST_LIVO_VIO_SAMPLING_HPP_

#include <algorithm>

namespace fast_livo_port {
namespace fl2 {

// Direct patch sampling reads the bilinear base pixel, its +/-scale
// neighbours and the same offsets one image row above/below.  u0/v0 are the
// top-left samples for the patch and last_u/last_v locate its final base
// sample.  Keep this check independent of the coarse projection border, which
// uses the maximum pyramid level rather than the point's actual search level.
inline int patchSampleMargin(int u_ref_i, int v_ref_i, int scale,
                             int patch_size_half, int patch_size,
                             int image_width, int image_height,
                             bool gradient_neighbours)
{
  const int u0 = u_ref_i - patch_size_half * scale;
  const int v0 = v_ref_i - patch_size_half * scale;
  const int last_u = u0 + (patch_size - 1) * scale;
  const int last_v = v0 + (patch_size - 1) * scale;
  // Bilinear interpolation at the final patch sample accesses +scale in x/y.
  // The image gradients access one more pixel on each side: -scale and
  // +2*scale relative to the final patch base sample.
  const int lo = gradient_neighbours ? -scale : 0;
  const int hi = gradient_neighbours ? 2 * scale : scale;
  return std::min({u0 + lo, v0 + lo, image_width - 1 - (last_u + hi),
                   image_height - 1 - (last_v + hi)});
}

inline bool patchSampleRegionValid(int u_ref_i, int v_ref_i, int scale,
                                   int patch_size_half, int patch_size,
                                   int image_width, int image_height,
                                   bool gradient_neighbours = true,
                                   int *min_margin = nullptr)
{
  const int margin = patchSampleMargin(u_ref_i, v_ref_i, scale,
                                       patch_size_half, patch_size,
                                       image_width, image_height,
                                       gradient_neighbours);
  if (min_margin) *min_margin = margin;
  return margin >= 0;
}

}  // namespace fl2
}  // namespace fast_livo_port

#endif
