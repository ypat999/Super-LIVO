#include "super_livo_b_lite/visual_diagnostics.hpp"

#include <fstream>
#include <iostream>
#include <sstream>

int main(int argc, char** argv) {
  using namespace superlivo_b_lite;
  if (argc != 2) {
    std::cerr << "usage: test_diagnostics <output-dir>\n";
    return 2;
  }

  VisualUpdateResult result;
  result.image_id = 55;
  result.lio_frame = 9;
  result.applied = true;
  result.accepted = true;
  result.reason = "APPLIED";
  result.state_before.setLinSpaced(18, 0.0, 17.0);
  result.state_after = result.state_before.array() + 1.0;
  result.P_before = StateMatrix::Identity() * 2.0;
  result.P_after = StateMatrix::Identity();

  LinearizedObservation obs;
  obs.source.observation_id = 7;
  obs.source.anchor_id = 3;
  obs.source.map_epoch = 2;
  obs.source.p_w = {1.0, 2.0, 3.0};
  obs.source.uv_observed = {10.0, 20.0};
  obs.projection.valid = true;
  obs.projection.uv = {10.5, 20.5};
  obs.projection.p_c = {0.1, 0.2, 4.0};
  obs.r = {-0.5, -0.5};
  obs.mahalanobis_sq = 0.25;
  obs.innovation_nis = 0.125;
  obs.H.setOnes();
  obs.R = Eigen::Matrix2d::Identity();
  result.initial_observations.push_back(obs);

  PhotometricSampleRecord training;
  training.observation_index = 2;
  training.sample_index = 4;
  training.anchor_id = 81;
  training.source_frame = 77;
  training.map_epoch = 3;
  training.p_w = {4.0, 5.0, 6.0};
  training.offset = {1.0, -1.0};
  training.reference = 123.0;
  training.before_patch_valid = true;
  training.before.uv = {320.25, 240.5};
  training.before.depth = 5.5;
  training.before.center_valid = true;
  training.before.valid = true;
  training.before.current = 120.0;
  training.before.residual = 3.0;
  training.after = training.before;
  training.after_state = "candidate_host_after";
  training.after_patch_valid = true;
  result.photometric_sample_audit.push_back(training);

  PhotometricHoldoutPatchResult holdout;
  holdout.anchor_id = 82;
  holdout.source_frame = 70;
  holdout.map_epoch = 3;
  auto before = training;
  before.anchor_id = 82;
  before.source_frame = 70;
  before.before.rejection_reason = "OUTSIDE_IMAGE";
  before.before.valid = false;
  before.before.uv = {1300.0, 10.0};
  before.before.depth = 4.0;
  holdout.before_samples.push_back(before);
  auto after = before;
  after.after_state = "restored_host_before";
  after.after = before.before;
  holdout.after_samples.push_back(after);
  result.holdout.patches.push_back(holdout);

  std::string error;
  if (!writeVisualUpdateAudit(argv[1], "unit", result, error)) {
    std::cerr << error << '\n';
    return 1;
  }

  const auto read = [](const std::filesystem::path& path) {
    std::ifstream in(path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
  };
  const std::filesystem::path dir(argv[1]);
  const std::string summary = read(dir / "unit_summary.csv");
  const std::string states = read(dir / "unit_states.csv");
  const std::string observations = read(dir / "unit_observations.csv");
  if (summary.find("55,9,0,1,0,0,1") == std::string::npos) {
    std::cerr << "summary row missing\n";
    return 1;
  }
  if (states.find("before,") == std::string::npos ||
      states.find("after,") == std::string::npos ||
      states.find("0;1;2;3;4;5;6;7;8;9;10;11;12;13;14;15;16;17") ==
          std::string::npos) {
    std::cerr << "full state vector not serialized\n";
    return 1;
  }
  if (observations.find("mahalanobis_sq,innovation_nis") ==
          std::string::npos ||
      observations.find("7,3,2,0,1,2,3,10,20,10.5,20.5,4") ==
          std::string::npos) {
    std::cerr << "observation audit row/header missing\n";
    return 1;
  }
  const std::string photo_samples = read(dir / "unit_photometric_samples.csv");
  const std::string holdout_samples = read(dir / "unit_holdout_samples.csv");
  if (photo_samples.find("before_u,before_v,before_depth") ==
          std::string::npos ||
      photo_samples.find("81,77,3,2,0,4,4,0,1,-1,4,5,6,123") ==
          std::string::npos ||
      photo_samples.find("320.25,240.5,5.5,1,1") == std::string::npos ||
      photo_samples.find("candidate_host_after") == std::string::npos) {
    std::cerr << "training per-sample audit missing fields/values\n";
    return 1;
  }
  if (holdout_samples.find("82,70,3") == std::string::npos ||
      holdout_samples.find(",1300,10,4,1,0,\"OUTSIDE_IMAGE\",120,3,") ==
          std::string::npos ||
      holdout_samples.find("restored_host_before") == std::string::npos) {
    std::cerr << "holdout per-sample audit merge/state missing\n";
    return 1;
  }

  std::cout << "test_diagnostics PASS\n";
  return 0;
}
