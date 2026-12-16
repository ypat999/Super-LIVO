#include <filesystem>
#include <fstream>
#include <unistd.h>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/evaluation/experiment.hpp"

namespace fs = std::filesystem;
using super_livo_mapping_e::MappingConfig;
using super_livo_mapping_e::makeRunManifest;

TEST(RunManifest, SnapshotsActualConfigAndInputWithHashes) {
  const fs::path root = fs::temp_directory_path() /
      ("e_manifest_test_" + std::to_string(::getpid()));
  fs::remove_all(root);
  fs::create_directories(root / "run");
  const fs::path config = root / "actual.yaml";
  const fs::path calibration = root / "calibration.yaml";
  const fs::path tum = root / "initial.tum";
  {
    std::ofstream(config) << "profile: actual-test\n";
    std::ofstream(calibration) << "cam_fx: 123\n";
    std::ofstream(tum) << "1 0 0 0 0 0 0 1\n";
  }
  MappingConfig mapping;
  mapping.source_path = config.string();
  mapping.calibration_yaml = calibration.string();
  makeRunManifest((root / "run").string(), "OK", "test", mapping, {tum.string()});
  const auto j = nlohmann::json::parse(std::ifstream(root / "run/manifest.json"));
  EXPECT_EQ(j["status"], "OK");
  EXPECT_TRUE(j["mapping_config_snapshot"]["copied"].get<bool>());
  EXPECT_TRUE(j["calibration_snapshot"]["copied"].get<bool>());
  EXPECT_EQ(j["mapping_config_snapshot"]["sha256"].get<std::string>().size(), 64u);
  EXPECT_EQ(j["inputs"].size(), 1u);
  EXPECT_TRUE(j["executable"]["sha256"].get<std::string>().size() == 64u);
  EXPECT_TRUE(fs::exists(root / "run/provenance/mapping_config.yaml"));
  EXPECT_TRUE(fs::exists(root / "run/provenance/calibration.yaml"));

  // Missing optional inputs are explicit, never fabricated as copied.
  makeRunManifest((root / "run").string(), "OK", "test", mapping,
                  {root / "does_not_exist.tum"});
  const auto updated = nlohmann::json::parse(std::ifstream(root / "run/manifest.json"));
  EXPECT_FALSE(updated["inputs"].begin().value()["copied"].get<bool>());
  fs::remove_all(root);
}
