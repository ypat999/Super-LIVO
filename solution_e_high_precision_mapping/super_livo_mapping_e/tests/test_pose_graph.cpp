#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/optimizer/pose_graph_optimizer.hpp"

using namespace super_livo_mapping_e;

namespace {

LoopConstraint makeLoop(KfId from = 100, KfId to = 103) {
  LoopConstraint loop;
  loop.from = from;
  loop.to = to;
  loop.T_from_to = makePose(Matrix3d::Identity(), Vector3d(3, 0, 0));
  loop.geometrically_verified = true;
  loop.fitness = 0.1;
  loop.rotation_information = Matrix3d::Identity() * 100.0;
  loop.translation_information = Matrix3d::Identity() * 100.0;
  return loop;
}

std::vector<KeyFrameState> makeFourStates(double drift_y) {
  std::vector<KeyFrameState> states(4);
  for (int i = 0; i < 4; ++i) {
    states[i].id = 100 + i;
    states[i].stamp = 10.0 + 0.25 * i;
    states[i].v = Vector3d(i, 0, 0);
    states[i].T_wi = makePose(Matrix3d::Identity(), Vector3d(i, drift_y * i, 0));
  }
  return states;
}

std::string rejectionText(const PoseGraphReport& report) {
  std::string text;
  for (const auto& audit : report.loop_audits) text += audit.reason + "\n";
  return text;
}

std::string readFile(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot read " + path.string());
  std::ostringstream contents;
  contents << input.rdbuf();
  return contents.str();
}

void writeFile(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) throw std::runtime_error("cannot write " + path.string());
  output << contents;
}

std::string shellQuote(const std::string& value) {
  std::string quoted = "'";
  for (char c : value) {
    if (c == '\'') quoted += "'\\''";
    else quoted += c;
  }
  return quoted + "'";
}

int runCli(const std::filesystem::path& trajectory,
           const std::filesystem::path& out_dir,
           const std::filesystem::path& loops = {}) {
  std::string command = shellQuote(E_POSE_GRAPH_BINARY) +
                        " --trajectory " + shellQuote(trajectory.string()) +
                        " --out-dir " + shellQuote(out_dir.string()) +
                        " --max-iterations 30";
  if (!loops.empty()) command += " --loops " + shellQuote(loops.string());
  command += " >/dev/null";
  return std::system(command.c_str());
}

}  // namespace

TEST(PoseGraph, RejectsUnverifiedAndOptimizesVerifiedLoop) {
  auto states = makeFourStates(0.0);
  LoopConstraint bad = makeLoop();
  bad.geometrically_verified = false;
  auto report = optimizePoseGraph(&states, {bad}, 10);
  EXPECT_EQ(report.rejected_loops, 1u);
  EXPECT_EQ(report.accepted_loops, 0u);
  ASSERT_EQ(report.loop_audits.size(), 1u);
  EXPECT_FALSE(report.loop_audits[0].accepted);
  EXPECT_NE(report.loop_audits[0].reason.find("geometrically_verified"),
            std::string::npos);
}

TEST(PoseGraph, NontrivialRelativePoseHasZeroResidualInDeclaredDirection) {
  const Pose3d from = makePose(expSO3(Vector3d(0.2, -0.1, 0.05)),
                               Vector3d(4.0, -2.0, 0.5));
  const Pose3d measured = makePose(expSO3(Vector3d(0.1, 0.15, -0.2)),
                                   Vector3d(1.5, 0.4, -0.2));
  const Pose3d to = from * measured;
  const auto residual = evaluateBetweenFactorResidual(
      measured, Matrix3d::Identity(), Matrix3d::Identity(), from, to);
  EXPECT_LT(residual.norm(), 1e-9);
  auto perturbed = to;
  perturbed.translation().x() += 0.1;
  EXPECT_GT(evaluateBetweenFactorResidual(
                measured, Matrix3d::Identity(), Matrix3d::Identity(),
                from, perturbed).norm(), 0.05);
}

TEST(PoseGraph, FullSquareRootInformationChangesWhitenedResidual) {
  Pose3d from = Pose3d::Identity();
  Pose3d to = makePose(expSO3(Vector3d(0.0, 0.0, 0.1)), Vector3d(0.2, 0.1, 0.0));
  Pose3d measured = Pose3d::Identity();
  const Matrix3d Ri = (Matrix3d() << 1.0, 2.0, 0.0,
                          0.0, 3.0, 4.0,
                          0.0, 0.0, 5.0).finished();
  const Matrix3d ti = (Matrix3d() << 2.0, 1.0, 0.0,
                          0.0, 3.0, 0.0,
                          0.0, 0.0, 4.0).finished();

  const auto raw = evaluateBetweenFactorResidual(
      measured, Matrix3d::Identity(), Matrix3d::Identity(), from, to);
  const auto whitened = evaluateBetweenFactorResidual(measured, Ri, ti, from, to);
  const Eigen::Vector3d expected_rotation = Ri * raw.head<3>();
  const Eigen::Vector3d expected_translation = ti * raw.tail<3>();
  EXPECT_TRUE(whitened.head<3>().isApprox(expected_rotation, 1e-12));
  EXPECT_TRUE(whitened.tail<3>().isApprox(expected_translation, 1e-12));
  EXPECT_NEAR(whitened[0], raw[0] + 2.0 * raw[1], 1e-12);
  EXPECT_NEAR(whitened[1], 3.0 * raw[1] + 4.0 * raw[2], 1e-12);
  EXPECT_NEAR(whitened[3], 2.0 * raw[3] + raw[4], 1e-12);
  EXPECT_NEAR(whitened[4], 3.0 * raw[4], 1e-12);
  const auto diagonal_only = evaluateBetweenFactorResidual(
      measured, Matrix3d::Identity(), Matrix3d::Identity(), from, to);
  EXPECT_GT((whitened.head<3>() - diagonal_only.head<3>()).norm(), 0.01);
  EXPECT_GT((whitened.tail<3>() - diagonal_only.tail<3>()).norm(), 0.01);
}

TEST(PoseGraph, NonDiagonalInformationChangesOptimizedTrajectory) {
  LoopConstraint coupled = makeLoop(100, 103);
  coupled.T_from_to = makePose(Matrix3d::Identity(), Vector3d(3, 0, 0));
  coupled.translation_information = (Matrix3d() << 10.0, 9.0, 0.0,
                                        0.0, 1.0, 0.0,
                                        0.0, 0.0, 1.0).finished();
  LoopConstraint diagonal = coupled;
  diagonal.translation_information = (Matrix3d() << 10.0, 0.0, 0.0,
                                         0.0, 1.0, 0.0,
                                         0.0, 0.0, 1.0).finished();

  auto states_coupled = makeFourStates(0.1);
  auto states_diagonal = states_coupled;
  const auto report_coupled = optimizePoseGraph(&states_coupled, {coupled}, 30);
  const auto report_diagonal = optimizePoseGraph(&states_diagonal, {diagonal}, 30);
  ASSERT_TRUE(report_coupled.ok);
  ASSERT_TRUE(report_diagonal.ok);
  ASSERT_EQ(report_coupled.accepted_loops, 1u);
  ASSERT_EQ(report_diagonal.accepted_loops, 1u);

  bool different = false;
  for (std::size_t i = 1; i < states_coupled.size(); ++i) {
    different |= !states_coupled[i].T_wi.translation().isApprox(
        states_diagonal[i].T_wi.translation(), 1e-8);
  }
  EXPECT_TRUE(different);
}

TEST(PoseGraph, RejectsInvalidIdsAndNumericsWithReasons) {
  std::vector<KeyFrameState> states = makeFourStates(0.05);
  std::vector<LoopConstraint> loops;

  LoopConstraint unknown_from = makeLoop(999, 103);
  loops.push_back(unknown_from);
  LoopConstraint unknown_to = makeLoop(100, 888);
  loops.push_back(unknown_to);
  LoopConstraint self = makeLoop(102, 102);
  loops.push_back(self);

  LoopConstraint nonfinite = makeLoop();
  nonfinite.T_from_to.translation().x() = std::numeric_limits<double>::quiet_NaN();
  loops.push_back(nonfinite);

  LoopConstraint invalid_rotation = makeLoop();
  invalid_rotation.T_from_to.linear() = Matrix3d::Identity() * 2.0;
  loops.push_back(invalid_rotation);

  LoopConstraint singular_rotation = makeLoop();
  singular_rotation.rotation_information.col(2).setZero();
  loops.push_back(singular_rotation);

  LoopConstraint indefinite_translation = makeLoop();
  indefinite_translation.translation_information = Matrix3d::Identity();
  indefinite_translation.translation_information(1, 1) = -1.0;
  loops.push_back(indefinite_translation);

  LoopConstraint nonfinite_translation = makeLoop();
  nonfinite_translation.translation_information(0, 1) =
      std::numeric_limits<double>::infinity();
  loops.push_back(nonfinite_translation);

  LoopConstraint bad_fitness = makeLoop();
  bad_fitness.fitness = 1.5;
  loops.push_back(bad_fitness);

  auto report = optimizePoseGraph(&states, loops, 20);
  EXPECT_EQ(report.accepted_loops, 0u);
  EXPECT_EQ(report.rejected_loops, loops.size());
  ASSERT_EQ(report.loop_audits.size(), loops.size());
  for (const auto& audit : report.loop_audits) {
    EXPECT_FALSE(audit.accepted);
    EXPECT_FALSE(audit.reason.empty());
  }
  const std::string text = rejectionText(report);
  EXPECT_NE(text.find("unknown from id 999"), std::string::npos);
  EXPECT_NE(text.find("unknown to id 888"), std::string::npos);
  EXPECT_NE(text.find("different states"), std::string::npos);
  EXPECT_NE(text.find("non-finite"), std::string::npos);
  EXPECT_NE(text.find("orthonormal"), std::string::npos);
  EXPECT_NE(text.find("positive-definite"), std::string::npos);
  EXPECT_NE(text.find("fitness"), std::string::npos);
}

TEST(PoseGraph, FixesGaugeAndAcceptsConsistentLoop) {
  auto states = makeFourStates(0.05);
  const auto original = states;
  const Vector3d first_p = states[0].T_wi.translation();
  const Eigen::Quaterniond first_q(states[0].T_wi.linear());
  LoopConstraint loop = makeLoop(100, 103);

  const double initial_closure_error =
      (states[3].T_wi.translation() - Vector3d(3.0, 0.0, 0.0)).norm();
  ASSERT_NEAR(initial_closure_error, 0.15, 1e-12);
  auto report = optimizePoseGraph(&states, {loop}, 30);
  ASSERT_TRUE(report.ok) << report.message;
  EXPECT_EQ(report.accepted_loops, 1u);
  EXPECT_EQ(report.rejected_loops, 0u);
  ASSERT_EQ(report.loop_audits.size(), 1u);
  EXPECT_TRUE(report.loop_audits[0].accepted);
  EXPECT_TRUE(report.loop_audits[0].reason.empty());

  EXPECT_TRUE(states[0].T_wi.translation().isApprox(first_p, 1e-12));
  EXPECT_TRUE(Eigen::Quaterniond(states[0].T_wi.linear()).isApprox(first_q, 1e-12));
  for (std::size_t i = 0; i < states.size(); ++i) {
    EXPECT_EQ(states[i].id, original[i].id);
    EXPECT_EQ(states[i].stamp, original[i].stamp);
    EXPECT_EQ(states[i].v, original[i].v);
  }
  const double final_closure_error =
      (states[3].T_wi.translation() - Vector3d(3.0, 0.0, 0.0)).norm();
  EXPECT_LT(final_closure_error, initial_closure_error);
  EXPECT_LT(report.final_cost, report.initial_cost);
}

TEST(PoseGraphCli, WritesContractAuditsHashesAndRejectsBadTimestamps) {
  using json = nlohmann::json;
  const auto temp = std::filesystem::temp_directory_path() /
                    ("e_pose_graph_cli_" + std::to_string(::getpid()));
  std::filesystem::remove_all(temp);
  std::filesystem::create_directories(temp);
  const std::string tum =
      "# timestamp tx ty tz qx qy qz qw\n"
      "10 0 0 0 0 0 0 1\n"
      "10.25 1 0.05 0 0 0 0 1\n"
      "10.5 2 0.1 0 0 0 0 1\n"
      "10.75 3 0.15 0 0 0 0 1\n";
  const auto trajectory = temp / "trajectory.tum";
  writeFile(trajectory, tum);

  const auto empty_out = temp / "empty";
  ASSERT_EQ(runCli(trajectory, empty_out), 0);
  const auto empty_report = json::parse(readFile(empty_out / "pose_graph_report.json"));
  EXPECT_TRUE(empty_report.at("ok").get<bool>());
  EXPECT_EQ(empty_report.at("accepted").get<int>(), 0);
  EXPECT_EQ(empty_report.at("rejected").get<int>(), 0);
  EXPECT_TRUE(empty_report.at("inputs").at("sha256").at("loops").is_null());
  EXPECT_EQ(readFile(empty_out / "trajectory_initial.tum"),
            readFile(empty_out / "trajectory_optimized.tum"));
  const auto empty_audit = json::parse(readFile(empty_out / "loops_audit.json"));
  EXPECT_EQ(empty_audit.at("loops").size(), 0u);

  json loops = json::array();
  loops.push_back({
      {"from", 0}, {"to", 3},
      {"T_from_to", {{"translation", {3, 0, 0}},
                     {"quaternion_xyzw", {0, 0, 0, 1}}}},
      {"geometrically_verified", true}, {"fitness", 0.1},
      {"rotation_information", {100, 100, 100}},
      {"translation_information", {{20, 2, 0}, {0, 20, 0}, {0, 0, 20}}}
  });
  loops.push_back({
      {"from", 0}, {"to", 99},
      {"T_from_to", {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}},
      {"geometrically_verified", true}, {"fitness", 0.1},
      {"rotation_information", {10, 10, 10}},
      {"translation_information", {10, 10, 10}}
  });
  loops.push_back({
      {"from", 0}, {"to", 3},
      {"T_from_to", {{"translation", {3, 0, 0}},
                     {"quaternion_xyzw", {0, 0, 0, 1}}}},
      {"geometrically_verified", false}, {"fitness", 0.1},
      {"rotation_information", {10, 10, 10}},
      {"translation_information", {10, 10, 10}}
  });
  const auto loops_path = temp / "loops.json";
  writeFile(loops_path, json({{"loops", loops}}).dump());
  const auto mixed_out = temp / "mixed";
  ASSERT_EQ(runCli(trajectory, mixed_out, loops_path), 0);

  const auto report = json::parse(readFile(mixed_out / "pose_graph_report.json"));
  EXPECT_TRUE(report.at("ok").get<bool>());
  EXPECT_EQ(report.at("accepted").get<int>(), 1);
  EXPECT_EQ(report.at("rejected").get<int>(), 2);
  const auto audit = json::parse(readFile(mixed_out / "loops_audit.json"));
  ASSERT_EQ(audit.at("loops").size(), 3u);
  EXPECT_TRUE(audit.at("loops")[0].at("accepted").get<bool>());
  EXPECT_FALSE(audit.at("loops")[1].at("accepted").get<bool>());
  EXPECT_NE(audit.at("loops")[1].at("reason").get<std::string>().find("unknown to id 99"),
            std::string::npos);
  EXPECT_NE(audit.at("loops")[2].at("reason").get<std::string>().find("geometrically_verified"),
            std::string::npos);

  const auto count_data_rows = [](const std::string& text) {
    std::istringstream input(text);
    std::string line;
    int count = 0;
    while (std::getline(input, line)) {
      if (!line.empty() && line[0] != '#') ++count;
    }
    return count;
  };
  EXPECT_EQ(count_data_rows(readFile(mixed_out / "trajectory_initial.tum")), 4);
  EXPECT_EQ(count_data_rows(readFile(mixed_out / "trajectory_optimized.tum")), 4);
  std::istringstream initial(readFile(mixed_out / "trajectory_initial.tum"));
  std::istringstream optimized(readFile(mixed_out / "trajectory_optimized.tum"));
  std::string initial_line;
  std::string optimized_line;
  int row = 0;
  while (std::getline(initial, initial_line) && std::getline(optimized, optimized_line)) {
    if (initial_line.empty() || initial_line[0] == '#') continue;
    std::istringstream a(initial_line), b(optimized_line);
    double ta = 0.0, tb = 0.0;
    a >> ta;
    b >> tb;
    EXPECT_EQ(ta, tb);
    if (row == 0) EXPECT_EQ(initial_line, optimized_line);
    ++row;
  }
  EXPECT_EQ(row, 4);

  const std::string hash_check =
      "import hashlib,json,sys; "
      "p=sys.argv[1]; r=json.load(open(p+'/pose_graph_report.json')); "
      "paths={'trajectory_initial':'trajectory_initial.tum',"
      "'trajectory_optimized':'trajectory_optimized.tum',"
      "'loops_audit':'loops_audit.json'}; "
      "[(_ for _ in ()).throw(AssertionError(k)) for k,f in paths.items() "
      "if hashlib.sha256(open(p+'/'+f,'rb').read()).hexdigest() "
      "!= r['output_sha256'][k]]; "
      "assert hashlib.sha256(open(sys.argv[2],'rb').read()).hexdigest() "
      "== r['input_sha256']['trajectory']";
  const std::string python_command = "python3 -c " + shellQuote(hash_check) + " " +
                                     shellQuote(mixed_out.string()) + " " +
                                     shellQuote(trajectory.string());
  EXPECT_EQ(std::system(python_command.c_str()), 0);

  const auto bad_stamps = temp / "bad_stamps.tum";
  writeFile(bad_stamps,
            "10 0 0 0 0 0 0 1\n10 1 0 0 0 0 0 1\n");
  const auto bad_out = temp / "bad";
  EXPECT_NE(runCli(bad_stamps, bad_out), 0);
  EXPECT_FALSE(std::filesystem::exists(bad_out / "pose_graph_report.json"));

  std::filesystem::remove_all(temp);
}
