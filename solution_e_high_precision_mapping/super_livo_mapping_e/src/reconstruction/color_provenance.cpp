#include "super_livo_mapping_e/reconstruction/color_provenance.hpp"

#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

namespace super_livo_mapping_e {

ColorProvenanceSummary writeColorProvenance(
    const std::string& binary_path, const std::string& json_path,
    const std::vector<WorldPoint>& points,
    const std::vector<CameraFrame>& cameras) {
  static_assert(sizeof(ColorProvenanceRecord) == 72,
                "Keep provenance record layout stable; update schema version on change");
  std::ofstream out(binary_path, std::ios::binary | std::ios::trunc);
  if (!out) throw std::runtime_error("cannot write color provenance: " + binary_path);
  ColorProvenanceSummary summary;
  summary.records = points.size();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    ColorProvenanceRecord r{};
    r.point_index = i;
    r.frame_id = p.selected_frame_id;
    r.image_stamp = p.selected_image_stamp;
    r.u = p.selected_u;
    r.v = p.selected_v;
    r.depth_m = p.selected_depth_m;
    r.score = p.selected_score;
    r.scan_id = p.scan_id;
    r.point_id = p.point_id;
    r.camera_index = p.selected_camera_index;
    r.selection_path = p.selection_path;
    r.has_color = p.has_color ? 1 : 0;
    if (p.has_color) {
      ++summary.colored;
      if (p.selected_camera_index < 0 ||
          static_cast<std::size_t>(p.selected_camera_index) >= cameras.size() ||
          cameras[p.selected_camera_index].stamp != p.selected_image_stamp) {
        ++summary.missing_view;
      }
    }
    out.write(reinterpret_cast<const char*>(&r), sizeof(r));
  }
  out.close();
  if (!out) throw std::runtime_error("failed writing complete color provenance");
  nlohmann::json j;
  j["schema"] = "super_livo_mapping_e/color_provenance/v1";
  j["record_bytes"] = sizeof(ColorProvenanceRecord);
  j["record_count"] = summary.records;
  j["colored_records"] = summary.colored;
  j["missing_or_inconsistent_view"] = summary.missing_view;
  j["row_order"] = "exactly the paired PCD point order; point_index is zero-based";
  j["selection_path"] = {{"0", "uncolored"}, {"1", "best"}, {"2", "nearest"},
                         {"3", "medoid"}, {"4", "fallback"}};
  j["fields"] = {
      {"point_index", "uint64 offset 0"}, {"frame_id", "uint64 offset 8"},
      {"image_stamp", "float64 offset 16"}, {"u", "float64 offset 24"},
      {"v", "float64 offset 32"}, {"depth_m", "float64 offset 40"},
      {"score", "float64 offset 48"}, {"scan_id", "uint32 offset 56"},
      {"point_id", "uint32 offset 60"}, {"camera_index", "int32 offset 64"},
      {"selection_path", "uint8 offset 68"}, {"has_color", "uint8 offset 69"},
      {"reserved", "2 bytes offset 70"}};
  j["cameras"] = nlohmann::json::array();
  for (std::size_t i = 0; i < cameras.size(); ++i) {
    j["cameras"].push_back({{"camera_index", i}, {"frame_id", cameras[i].frame_id},
                            {"stamp", cameras[i].stamp},
                            {"raw_header_stamp", cameras[i].raw_header_stamp},
                            {"width", cameras[i].width}, {"height", cameras[i].height},
                            {"in_requested_time_window", cameras[i].in_requested_time_window}});
  }
  std::ofstream meta(json_path);
  if (!meta) throw std::runtime_error("cannot write provenance metadata: " + json_path);
  meta << j.dump(2) << '\n';
  if (summary.missing_view != 0)
    throw std::runtime_error("color provenance has missing/inconsistent selected views: " +
                             std::to_string(summary.missing_view));
  return summary;
}

}  // namespace super_livo_mapping_e
