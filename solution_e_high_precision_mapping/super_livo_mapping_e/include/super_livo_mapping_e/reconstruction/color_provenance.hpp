#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "super_livo_mapping_e/reconstruction/optimized_deskew.hpp"

namespace super_livo_mapping_e {

// Fixed little-endian-on-host record, one per WorldPoint in PCD row order.
// Padding is explicitly zeroed. PCD itself remains unchanged and source-only.
struct ColorProvenanceRecord {
  std::uint64_t point_index;
  std::uint64_t frame_id;
  double image_stamp;
  double u, v, depth_m, score;
  std::uint32_t scan_id;
  std::uint32_t point_id;
  std::int32_t camera_index;
  std::uint8_t selection_path;
  std::uint8_t has_color;
  std::uint8_t reserved[2];
};

struct ColorProvenanceSummary {
  std::uint64_t records{0};
  std::uint64_t colored{0};
  std::uint64_t missing_view{0};
};

ColorProvenanceSummary writeColorProvenance(
    const std::string& binary_path, const std::string& json_path,
    const std::vector<WorldPoint>& points,
    const std::vector<CameraFrame>& cameras);

}  // namespace super_livo_mapping_e
