#include "super_livo_b_lite/visual_update.hpp"

#include "lio/ESKF.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace superlivo_b_lite;

namespace {

Eigen::Matrix3d expR(const Eigen::Vector3d& w) {
  const double a = w.norm();
  if (a < 1e-12) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(a, w.normalized()).toRotationMatrix();
}

double angleDeg(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  Eigen::Quaterniond qa(a), qb(b);
  qa.normalize();
  qb.normalize();
  return Eigen::AngleAxisd(qa.inverse() * qb).angle() * 180.0 / M_PI;
}

BodyPose perturbedPose(const BodyPose& target, const Eigen::Vector3d& dr,
                       const Eigen::Vector3d& dp) {
  return {target.R_wb * expR(dr), target.p_wb + dp};
}

ObservationSet makeSet(const BodyPose& target, const BodyPose& source,
                       const BodyCameraExtrinsic& bc,
                       const CameraIntrinsics& cam) {
  ObservationSet set;
  set.image_id = 100;
  set.lio_frame = 7;
  set.map_epoch = 3;
  set.time = {100.0, 0.1, 100.1, 100.1, 100.2};
  set.extrinsic = bc;
  set.intrinsics = cam;
  set.has_relative_motion = true;
  set.relative_motion = RelativeMotion::fromPoses(target, source);
  for (int row = 0; row < 5; ++row) {
    for (int col = 0; col < 7; ++col) {
      const Eigen::Vector3d p_c(-1.5 + 0.5 * col, -1.0 + 0.5 * row,
                                3.5 + 0.3 * row + 0.05 * col);
      const Eigen::Vector3d p_b = bc.R_bc * p_c + bc.t_bc;
      ReprojectionObservation obs;
      obs.anchor_id = row * 7 + col + 1;
      obs.observation_id = obs.anchor_id;
      obs.p_w = target.R_wb * p_b + target.p_wb;
      const auto uv = projectWorldPoint(source, bc, obs.p_w, cam, 1e-3, 0);
      if (uv.valid) obs.uv_observed = uv.uv;
      obs.sigma_world = 0.01 * 0.01 * Eigen::Matrix3d::Identity();
      obs.map_covariance_declared = true;
      obs.sigma_track_px = 1.0;
      obs.sigma_association_px = 0.25;
      set.observations.push_back(obs);
    }
  }
  return set;
}

double cost(const ObservationSet& set, const BodyPose& host) {
  const RelativeMotion* rel = &set.relative_motion;
  double value = 0.0;
  for (const auto& obs : set.observations) {
    auto row = linearizeReprojection(obs, host, set.extrinsic, set.intrinsics,
                                     rel, 1e-3, 0);
    if (row.valid) value += row.r.squaredNorm();
  }
  return value;
}

LI2Sup::ESKF::COV tightCovariance() {
  LI2Sup::ESKF::COV p = 1e-4 * LI2Sup::ESKF::COV::Identity();
  p.block<3, 3>(0, 0) =
      (1e-6 * Eigen::Matrix3d::Identity()).cast<BASIC::scalar>();
  p.block<3, 3>(3, 3) =
      (5e-6 * Eigen::Matrix3d::Identity()).cast<BASIC::scalar>();
  return p;
}

bool readCovariance(const std::string& path, LI2Sup::ESKF::COV& p) {
  std::ifstream in(path);
  if (!in) return false;
  std::vector<double> values;
  double value = 0.0;
  while (in >> value) values.push_back(value);
  if (values.size() != 324) return false;
  // Text exporter uses row-major whitespace for this standalone experiment.
  for (int r = 0; r < 18; ++r)
    for (int c = 0; c < 18; ++c) p(r, c) = values[r * 18 + c];
  return p.allFinite();
}

struct Case {
  std::string kind;
  int axis;
  double translation_m;
  double rotation_deg;
  Eigen::Vector3d dr;
  Eigen::Vector3d dp;
};

}  // namespace

int main(int argc, char** argv) {
  const std::string output_csv = argc > 1 ? argv[1] : "";
  const std::string prior_file = argc > 2 ? argv[2] : "";
  CameraIntrinsics cam;
  cam.fx = 700.0; cam.fy = 710.0; cam.cx = 640.0; cam.cy = 512.0;
  cam.width = 1280; cam.height = 1024;
  BodyCameraExtrinsic bc;
  bc.R_bc = expR({0.025, -0.015, 0.06});
  bc.t_bc = {0.05, -0.025, 0.03};
  BodyPose target;
  target.R_wb = expR({0.10, -0.06, 0.18});
  target.p_wb = {0.8, -0.5, 0.3};
  BodyPose source;
  source.R_wb = expR({0.06, -0.02, 0.13});
  source.p_wb = {0.95, -0.43, 0.36};
  ObservationSet set = makeSet(target, source, bc, cam);
  UpdateOptions options;
  options.min_observations = 12;
  options.min_pose_rank = 6;
  options.max_observation_nis = 1e12;
  options.max_host_age_s = 0.2;

  std::vector<Case> cases;
  for (double magnitude : {0.01, 0.05, 0.10}) {
    for (int axis = 0; axis < 3; ++axis) {
      Case c{"translation", axis, magnitude, 0.0,
              Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
      c.dp[axis] = magnitude;
      cases.push_back(c);
    }
  }
  for (double degrees : {0.1, 0.5, 1.0}) {
    for (int axis = 0; axis < 3; ++axis) {
      Case c{"rotation", axis, 0.0, degrees,
              Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
      c.dr[axis] = degrees * M_PI / 180.0;
      cases.push_back(c);
    }
  }
  const Eigen::Vector3d rotation_direction(0.5, -0.3, 0.812403840463596);
  const Eigen::Vector3d translation_direction(0.6, -0.8, 0.0);
  for (int level = 0; level < 3; ++level) {
    const double dp = std::vector<double>{0.01, 0.05, 0.10}[level];
    const double dg = std::vector<double>{0.1, 0.5, 1.0}[level];
    cases.push_back({"combined", -1, dp, dg,
                     rotation_direction * dg * M_PI / 180.0,
                     translation_direction * dp});
  }

  std::ofstream csv;
  if (!output_csv.empty()) {
    csv.open(output_csv, std::ios::out | std::ios::trunc);
    csv << "prior,kind,axis,translation_m,rotation_deg,applied,rolled_back,"
           "iterations,initial_pos_error_m,final_pos_error_m,"
           "initial_rot_error_deg,final_rot_error_deg,pos_correction_m,"
           "rot_correction_deg,cost_before,cost_after,reason\n";
    csv << std::setprecision(17);
  }
  int failures = 0;
  for (const std::string prior_name : {"weak", "tight"}) {
    LI2Sup::ESKF::COV tight = tightCovariance();
    if (prior_name == std::string("tight") && !prior_file.empty()) {
      if (!readCovariance(prior_file, tight)) {
        std::cerr << "invalid P18 file: " << prior_file << '\n';
        return 2;
      }
    }
    for (const auto& c : cases) {
      const BodyPose initial = perturbedPose(target, c.dr, c.dp);
      LI2Sup::ESKF::Options eskf_options;
      eskf_options.num_iterations_ = 10;
      LI2Sup::ESKF eskf(eskf_options);
      eskf.SetX(LI2Sup::SysState(
          100.2, BASIC::SO3(initial.R_wb.cast<float>()),
          initial.p_wb.cast<float>()));
      LI2Sup::ESKF::COV p = prior_name == std::string("weak")
          ? LI2Sup::ESKF::COV::Identity() : tight;
      eskf.SetCov(p.cast<BASIC::scalar>());
      const double initial_pos = (initial.p_wb - target.p_wb).norm();
      const double initial_rot = angleDeg(initial.R_wb, target.R_wb);
      const double cost_before = cost(set, initial);
      const auto result = EskfVisualUpdater::apply(eskf, set, 3, options);
      const auto after = eskf.GetSE3();
      const BodyPose final_pose{after.R().cast<double>(),
                                after.t().cast<double>()};
      const double final_pos = (final_pose.p_wb - target.p_wb).norm();
      const double final_rot = angleDeg(final_pose.R_wb, target.R_wb);
      const double correction_pos = (final_pose.p_wb - initial.p_wb).norm();
      const double correction_rot = angleDeg(final_pose.R_wb, initial.R_wb);
      const double cost_after = cost(set, final_pose);
      if (prior_name == "weak" &&
          (!result.applied || final_pos > 0.005 || final_rot > 0.1)) {
        ++failures;
        std::cerr << "weak-prior recovery failed: " << c.kind
                  << " axis=" << c.axis << " dp=" << c.translation_m
                  << " dr=" << c.rotation_deg << " reason=" << result.reason
                  << " pos=" << initial_pos << "->" << final_pos
                  << " rot=" << initial_rot << "->" << final_rot << '\n';
      }
      if (csv.is_open()) {
        csv << prior_name << ',' << c.kind << ',' << c.axis << ','
            << c.translation_m << ',' << c.rotation_deg << ','
            << result.applied << ',' << result.rolled_back << ','
            << result.eskf_iterations << ',' << initial_pos << ',' << final_pos
            << ',' << initial_rot << ',' << final_rot << ',' << correction_pos
            << ',' << correction_rot << ',' << cost_before << ',' << cost_after
            << ",\"" << result.reason << "\"\n";
      }
      std::cout << prior_name << ' ' << c.kind << ' ' << c.axis
                << " dp=" << c.translation_m << " dr=" << c.rotation_deg
                << " applied=" << result.applied
                << " pos=" << initial_pos << "->" << final_pos
                << " rot=" << initial_rot << "->" << final_rot
                << " correction=" << correction_pos << "m/"
                << correction_rot << "deg"
                << " reason=" << result.reason << '\n';
    }
  }
  if (failures) {
    std::cerr << failures << " perturbation recovery failures\n";
    return 1;
  }
  std::cout << "perturbation_recovery PASS\n";
  return 0;
}
