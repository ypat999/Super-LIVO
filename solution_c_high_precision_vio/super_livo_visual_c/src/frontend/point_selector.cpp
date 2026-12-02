#include "super_livo_visual_c/frontend/point_selector.hpp"

#include <algorithm>

namespace superlivo_c {

std::vector<SelectedPoint> PointSelector::select(const PyramidPtr& pyr) const {
  std::vector<SelectedPoint> out;
  if (!pyr || pyr->levels < 1) {
    return out;
  }
  const cv::Mat& gray = pyr->gray[0];
  const cv::Mat& gx = pyr->gx[0];
  const cv::Mat& gy = pyr->gy[0];
  const int cols = gray.cols;
  const int rows = gray.rows;
  const int cell = std::max(4, opt_.cell_size);
  const int ncols = cols / cell;
  const int nrows = rows / cell;

  struct CellBest {
    float score{-1.0f};
    int x{-1};
    int y{-1};
  };
  std::vector<CellBest> grid(ncols * nrows);

  for (int y = opt_.border_margin; y < rows - opt_.border_margin; ++y) {
    const float* gxp = gx.ptr<float>(y);
    const float* gyp = gy.ptr<float>(y);
    const int cy = y / cell;
    if (cy >= nrows) continue;
    for (int x = opt_.border_margin; x < cols - opt_.border_margin; ++x) {
      const float g = gxp[x] * gxp[x] + gyp[x] * gyp[x];
      CellBest& c = grid[cy * ncols + x / cell];
      if (g > c.score) {
        c.score = g;
        c.x = x;
        c.y = y;
      }
    }
  }

  // 收集有效格并按梯度排序截断
  struct Cand {
    float score;
    int x, y;
  };
  std::vector<Cand> cands;
  cands.reserve(grid.size());
  for (const auto& c : grid) {
    if (c.x < 0) continue;
    const float norm = std::sqrt(c.score);
    if (norm < opt_.min_gradient) continue;
    cands.push_back({norm, c.x, c.y});
  }
  std::sort(cands.begin(), cands.end(),
            [](const Cand& a, const Cand& b) { return a.score > b.score; });
  if (static_cast<int>(cands.size()) > opt_.max_points) {
    cands.resize(static_cast<size_t>(opt_.max_points));
  }

  out.reserve(cands.size());
  for (const auto& c : cands) {
    SelectedPoint p;
    p.uv << static_cast<double>(c.x), static_cast<double>(c.y);
    p.grad_norm = c.score;
    bool ok = true;
    for (int k = 0; k < kPatternSize; ++k) {
      float val;
      const float px = c.x + kPatternOffset[k][0];
      const float py = c.y + kPatternOffset[k][1];
      if (!pyr->sample(0, px, py, val, nullptr, nullptr, 0)) {
        ok = false;
        break;
      }
      p.color[k] = val;
    }
    if (ok) {
      out.push_back(p);
    }
  }
  return out;
}

}  // namespace superlivo_c
