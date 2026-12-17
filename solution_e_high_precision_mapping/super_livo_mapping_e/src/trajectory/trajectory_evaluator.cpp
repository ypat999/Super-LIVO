#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

#include "super_livo_mapping_e/common/se3.hpp"

namespace super_livo_mapping_e {
namespace {

bool finitePose(const Pose3d& T) {
  return T.matrix().allFinite();
}

}  // namespace

TrajectoryEvaluator::TrajectoryEvaluator(std::vector<KeyFrameState> states) {
  setStates(std::move(states));
}

void TrajectoryEvaluator::setStates(std::vector<KeyFrameState> states) {
  states_ = std::move(states);
  states_.erase(std::remove_if(states_.begin(), states_.end(),
                               [](const KeyFrameState& s) {
                                 return !std::isfinite(s.stamp) || !finitePose(s.T_wi);
                               }),
                states_.end());
  std::stable_sort(states_.begin(), states_.end(),
                   [](const KeyFrameState& a, const KeyFrameState& b) {
                     return a.stamp < b.stamp;
                   });
  std::vector<KeyFrameState> unique;
  unique.reserve(states_.size());
  for (auto& s : states_) {
    if (!unique.empty() && std::abs(s.stamp - unique.back().stamp) <= 1e-9) {
      unique.back() = std::move(s);
    } else {
      unique.push_back(std::move(s));
    }
  }
  states_ = std::move(unique);
  ++version_;
}

double TrajectoryEvaluator::startTime() const {
  return states_.empty() ? std::numeric_limits<double>::quiet_NaN() : states_.front().stamp;
}

double TrajectoryEvaluator::endTime() const {
  return states_.empty() ? std::numeric_limits<double>::quiet_NaN() : states_.back().stamp;
}

TrajectoryQueryStatus TrajectoryEvaluator::query(Timestamp t, Pose3d* T_wi,
                                                 const TrajectoryQueryOptions& options) const {
  if (T_wi == nullptr) return TrajectoryQueryStatus::kNonFinite;
  if (states_.empty()) return TrajectoryQueryStatus::kEmpty;
  if (!std::isfinite(t)) return TrajectoryQueryStatus::kNonFinite;
  if (states_.size() == 1) {
    if (std::abs(t - states_.front().stamp) < 1e-9) {
      *T_wi = states_.front().T_wi;
      return TrajectoryQueryStatus::kOk;
    }
    return t < states_.front().stamp ? TrajectoryQueryStatus::kBeforeStart
                                     : TrajectoryQueryStatus::kAfterEnd;
  }
  if (t < states_.front().stamp) return TrajectoryQueryStatus::kBeforeStart;
  if (t > states_.back().stamp) {
    if (options.allow_endpoint_extrapolation &&
        t - states_.back().stamp <= options.endpoint_extrapolation_window_s) {
      const auto& a = states_[states_.size() - 2];
      const auto& b = states_.back();
      const double dt = b.stamp - a.stamp;
      if (dt > 0.0 && t - b.stamp <= dt) {
        const double alpha = (t - a.stamp) / dt;
        *T_wi = interpolateSE3(a.T_wi, b.T_wi, alpha);
        return TrajectoryQueryStatus::kOk;
      }
    }
    return TrajectoryQueryStatus::kAfterEnd;
  }
  auto it = std::lower_bound(states_.begin(), states_.end(), t,
                             [](const KeyFrameState& s, double value) { return s.stamp < value; });
  if (it == states_.end()) return TrajectoryQueryStatus::kAfterEnd;
  if (std::abs(it->stamp - t) < 1e-9) {
    *T_wi = it->T_wi;
    return TrajectoryQueryStatus::kOk;
  }
  if (it == states_.begin()) {
    *T_wi = it->T_wi;
    return TrajectoryQueryStatus::kOk;
  }
  const auto& b = *it;
  const auto& a = *(it - 1);
  const double dt = b.stamp - a.stamp;
  if (!(dt > 0.0) || dt > options.max_interpolation_gap_s) {
    return TrajectoryQueryStatus::kGap;
  }
  *T_wi = interpolateSE3(a.T_wi, b.T_wi, (t - a.stamp) / dt);
  return TrajectoryQueryStatus::kOk;
}

Pose3d TrajectoryEvaluator::queryOrIdentity(Timestamp t) const {
  Pose3d T = Pose3d::Identity();
  query(t, &T);
  return T;
}

KeyframeTrajectoryAlignment alignReferenceTrajectoryToKeyframes(
    std::vector<KeyFrameState>* reference,
    const std::vector<KeyFrameState>& query_keyframes) {
  if (reference == nullptr || reference->empty())
    throw std::runtime_error("Empty reference trajectory");
  if (query_keyframes.size() < 3)
    throw std::runtime_error("Reference alignment requires at least three query KFs");
  TrajectoryEvaluator evaluator(*reference);
  std::vector<Pose3d> source_poses;
  std::vector<Vector3d> target_positions;
  for (const auto& kf : query_keyframes) {
    Pose3d T;
    if (evaluator.query(kf.stamp, &T) != TrajectoryQueryStatus::kOk)
      throw std::runtime_error("Reference trajectory cannot cover query KF at t=" +
                               std::to_string(kf.stamp));
    source_poses.push_back(T);
    target_positions.push_back(kf.T_wi.translation());
  }
  Vector3d source_mean = Vector3d::Zero();
  Vector3d target_mean = Vector3d::Zero();
  for (std::size_t i = 0; i < source_poses.size(); ++i) {
    source_mean += source_poses[i].translation();
    target_mean += target_positions[i];
  }
  const double count = static_cast<double>(source_poses.size());
  source_mean /= count;
  target_mean /= count;
  Matrix3d covariance = Matrix3d::Zero();
  for (std::size_t i = 0; i < source_poses.size(); ++i) {
    covariance += (target_positions[i] - target_mean) *
                  (source_poses[i].translation() - source_mean).transpose();
  }
  Eigen::JacobiSVD<Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Matrix3d U = svd.matrixU();
  Matrix3d V = svd.matrixV();
  Matrix3d correction = Matrix3d::Identity();
  if ((U * V.transpose()).determinant() < 0.0) correction(2, 2) = -1.0;
  KeyframeTrajectoryAlignment result;
  result.rotation = U * correction * V.transpose();
  result.translation = target_mean - result.rotation * source_mean;
  result.matched_keyframes = source_poses.size();
  result.time_start_s = query_keyframes.front().stamp;
  result.time_end_s = query_keyframes.back().stamp;
  double squared_error = 0.0;
  for (std::size_t i = 0; i < source_poses.size(); ++i) {
    const double error = (result.rotation * source_poses[i].translation() +
                          result.translation - target_positions[i]).norm();
    squared_error += error * error;
    result.fit_max_error_m = std::max(result.fit_max_error_m, error);
  }
  result.fit_rmse_m = std::sqrt(squared_error / count);
  for (auto& state : *reference) {
    // Evaluate into a local pose before assignment: direct Eigen product
    // write-back into the same translation/rotation storage may alias.
    const Pose3d original = state.T_wi;
    state.T_wi = makePose(result.rotation * original.linear(),
                          result.rotation * original.translation() + result.translation);
  }
  return result;
}

bool readTum(const std::string& path, std::vector<KeyFrameState>* states,
             TumReadReport* report, const TumIoOptions& options) {
  if (states == nullptr) return false;
  std::ifstream input(path);
  if (!input) return false;
  TumReadReport local;
  std::vector<KeyFrameState> parsed;
  std::string line;
  while (std::getline(input, line)) {
    ++local.total_rows;
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    double t, tx, ty, tz, qx, qy, qz, qw;
    if (!(ss >> t >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) {
      ++local.malformed;
      continue;
    }
    if (!std::isfinite(t) || !std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(tz) ||
        !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) || !std::isfinite(qw)) {
      ++local.nonfinite;
      continue;
    }
    Eigen::Quaterniond q(qw, qx, qy, qz);
    if (q.norm() < 1e-12) {
      ++local.nonfinite;
      continue;
    }
    q.normalize();
    KeyFrameState s;
    s.id = static_cast<KfId>(parsed.size());
    s.stamp = t;
    s.T_wi = makePose(q.toRotationMatrix(), Vector3d(tx, ty, tz));
    if (options.input_is_lidar_origin) s.T_wi = s.T_wi * options.T_il.inverse();
    ++local.accepted;
    parsed.push_back(s);
  }
  std::stable_sort(parsed.begin(), parsed.end(),
                   [](const KeyFrameState& a, const KeyFrameState& b) { return a.stamp < b.stamp; });
  std::vector<KeyFrameState> unique;
  for (auto& s : parsed) {
    if (!unique.empty() && std::abs(s.stamp - unique.back().stamp) <= 1e-9) {
      ++local.duplicates;
      if (options.duplicate_keep_last) unique.back() = s;
      continue;
    }
    unique.push_back(s);
  }
  for (std::size_t i = 0; i < unique.size(); ++i) unique[i].id = static_cast<KfId>(i);
  *states = std::move(unique);
  if (report != nullptr) *report = local;
  return !states->empty();
}

bool writeTum(const std::string& path, const std::vector<KeyFrameState>& states,
             bool lidar_origin, const Pose3d& T_il) {
  std::ofstream out(path);
  if (!out) return false;
  out << "# timestamp tx ty tz qx qy qz qw\n" << std::setprecision(17);
  for (const auto& s : states) {
    if (!std::isfinite(s.stamp) || !finitePose(s.T_wi)) continue;
    Pose3d T = s.T_wi;
    if (lidar_origin) T = T * T_il;
    const Eigen::Quaterniond q(T.linear());
    const Vector3d p = T.translation();
    out << s.stamp << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' '
        << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  }
  return static_cast<bool>(out);
}

std::vector<KeyFrameState> applyKeyframeCorrections(
    const std::vector<KeyFrameState>& dense_initial,
    const std::vector<KeyFrameState>& initial_keyframes,
    const std::vector<KeyFrameState>& optimized_keyframes) {
  std::vector<KeyFrameState> result = dense_initial;
  if (initial_keyframes.size() != optimized_keyframes.size() || initial_keyframes.empty()) {
    return result;
  }
  std::vector<KeyFrameState> corrections;
  corrections.reserve(initial_keyframes.size());
  for (std::size_t k = 0; k < initial_keyframes.size(); ++k) {
    if (std::abs(initial_keyframes[k].stamp - optimized_keyframes[k].stamp) > 1e-6) continue;
    KeyFrameState c;
    c.id = initial_keyframes[k].id;
    c.stamp = initial_keyframes[k].stamp;
    c.T_wi = optimized_keyframes[k].T_wi * initial_keyframes[k].T_wi.inverse();
    corrections.push_back(c);
  }
  if (corrections.empty()) return result;
  TrajectoryEvaluator correction_traj(corrections);
  const double t0 = corrections.front().stamp;
  const double t1 = corrections.back().stamp;
  for (auto& state : result) {
    if (state.stamp < t0 || state.stamp > t1) continue;
    Pose3d C;
    TrajectoryQueryOptions options;
    options.max_interpolation_gap_s = std::numeric_limits<double>::infinity();
    if (correction_traj.query(state.stamp, &C, options) == TrajectoryQueryStatus::kOk) {
      state.T_wi = C * state.T_wi;
    }
  }
  return result;
}

const char* toString(TrajectoryQueryStatus status) {
  switch (status) {
    case TrajectoryQueryStatus::kOk: return "ok";
    case TrajectoryQueryStatus::kBeforeStart: return "before_start";
    case TrajectoryQueryStatus::kAfterEnd: return "after_end";
    case TrajectoryQueryStatus::kGap: return "gap";
    case TrajectoryQueryStatus::kEmpty: return "empty";
    case TrajectoryQueryStatus::kNonFinite: return "nonfinite";
  }
  return "unknown";
}

}  // namespace super_livo_mapping_e
