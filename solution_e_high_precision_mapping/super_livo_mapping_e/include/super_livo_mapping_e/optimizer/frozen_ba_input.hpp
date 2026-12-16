#pragma once

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"

namespace super_livo_mapping_e {

// Complete numerical front end needed to rerun LocalBundleAdjuster without
// opening a rosbag or rerunning KLT/plane association. The dense trajectory is
// retained separately for holdout-image queries and reconstruction export.
struct FrozenBaSnapshot {
  BaInput input;
  std::vector<KeyFrameState> dense_initial;
  Calibration calibration;
  MappingConfig config;
  nlohmann::json metadata = nlohmann::json::object();
};

// Schema version 1 uses full-precision JSON arrays and PNG-encoded optional
// photometric target images. Saving never mutates the input.
bool saveFrozenBaSnapshot(const std::string& path, const FrozenBaSnapshot& snapshot,
                          std::string* error = nullptr);

// Validates schema, counts, unique state/landmark IDs, keyframe references,
// finite measurements, image decoding and calibration before returning.
bool loadFrozenBaSnapshot(const std::string& path, FrozenBaSnapshot* snapshot,
                          std::string* error = nullptr);

}  // namespace super_livo_mapping_e
