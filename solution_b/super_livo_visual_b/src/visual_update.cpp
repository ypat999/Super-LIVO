#include "super_livo_visual_b/visual_update.hpp"

#include "lio/ESKF.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace superlivo_b {
namespace {

using ESKF = LI2Sup::ESKF;

BodyPose toBodyPose(const BASIC::SE3& pose) {
  return {pose.R().cast<double>(), pose.t().cast<double>()};
}

double rotationAngleDeg(const Eigen::Matrix3d& R_a,
                        const Eigen::Matrix3d& R_b) {
  // SysState uses single-precision SO3 storage. Normalize through Eigen's
  // quaternion conversion before log; a raw trace/acos is ill-conditioned
  // enough at sub-millidegree increments to report spurious large angles.
  Eigen::Quaterniond q_a(R_a);
  Eigen::Quaterniond q_b(R_b);
  q_a.normalize();
  q_b.normalize();
  return Eigen::AngleAxisd(q_a.inverse() * q_b).angle() * 180.0 / M_PI;
}

bool covarianceUsable(const ESKF::COV& P, double tolerance) {
  if (!P.allFinite()) return false;
  const ESKF::COV symmetric = 0.5 * (P + P.transpose());
  Eigen::SelfAdjointEigenSolver<ESKF::COV> eig(symmetric);
  if (eig.info() != Eigen::Success) return false;
  const double scale = std::max(
      1.0, static_cast<double>(eig.eigenvalues().cwiseAbs().maxCoeff()));
  return eig.eigenvalues().minCoeff() >= -tolerance * scale;
}

void snapshotState(const LI2Sup::ESKF& eskf, const LI2Sup::SysState& state,
                  StateVector& x) {
  x.segment<3>(0) = state.R.log_vee().cast<double>();
  x.segment<3>(3) = state.p.cast<double>();
  x.segment<3>(6) = state.v.cast<double>();
  x.segment<3>(9) = state.bg.cast<double>();
  x.segment<3>(12) = state.ba.cast<double>();
  x.segment<3>(15) = eskf.GetGravity().cast<double>();
}

struct IterationAccumulator {
  std::vector<LinearizedObservation> observations;
  std::vector<PhotometricPatchResult> photometric_patches;
  std::vector<PhotometricPatchResult> photometric_audit;
  std::vector<PhotometricSampleRecord> photometric_sample_audit;
  std::vector<PhotometricInformationBlock> photometric_blocks;
  Eigen::MatrixXd H;
  Eigen::VectorXd r;
  Eigen::MatrixXd R;
  std::vector<std::size_t> source_indices;
  std::vector<std::size_t> photometric_indices;
  int valid_projection_observations{0};
  int nis_rejected_observations{0};
  int photometric_candidate_patches{0};
  int photometric_rejected_patches{0};
  int photometric_budget_skipped{0};
  double geometric_cost{0.0};  // Raw squared pixel residual, for legacy audit.
  double geometric_weighted_cost{0.0};
  double photometric_cost{0.0};  // Raw squared gray residual, for audit.
  double photometric_eskf_cost{0.0};  // Compressed/projected ESKF r^T r.
  double photometric_weighted_cost{0.0};  // Full r^T R^-1 r.
  ExposureParameters exposure;

  // Geometry cost is already weighted by R^-1 in LinearizedObservation.
  // Photometric cost is the full whitened residual norm, including the part
  // orthogonal to the local Jacobian and therefore absent from compressed r.
  double cost() const {
    return geometric_weighted_cost + photometric_weighted_cost;
  }
};

// When fixed_indices is non-null, exactly those already accepted observations
// are relinearized. A point that becomes invalid later fails the whole frame;
// it must not be silently replaced by previously rejected observations.
bool buildIteration(const ObservationSet& set, const BodyPose& host,
                    const UpdateOptions& options,
                    const ExposureParameters& exposure,
                    const StateMatrix* P_before,
                    const std::vector<std::size_t>* fixed_indices,
                    const std::vector<std::size_t>* fixed_photometric_indices,
                    IterationAccumulator& acc, std::string& reason) {
  acc = IterationAccumulator{};
  // The caller fits once before the first linearization and passes the same
  // frozen parameters to every ESKF iteration and the final cost evaluation.
  acc.exposure = exposure;
  const RelativeMotion* rel =
      set.has_relative_motion ? &set.relative_motion : nullptr;

  std::vector<std::size_t> candidate_indices;
  if (fixed_indices != nullptr) {
    candidate_indices = *fixed_indices;
  } else {
    candidate_indices.resize(set.observations.size());
    for (std::size_t i = 0; i < candidate_indices.size(); ++i) {
      candidate_indices[i] = i;
    }
  }

  for (const std::size_t i : candidate_indices) {
    LinearizedObservation obs = linearizeReprojection(
        set.observations[i], host, set.extrinsic, set.intrinsics, rel,
        options.min_depth, options.pixel_margin);
    if (!obs.valid) {
      if (fixed_indices != nullptr) {
        reason = "FIXED_OBSERVATION_BECAME_INVALID:" + obs.rejection_reason;
        return false;
      }
      continue;
    }

    if (P_before != nullptr) {
      const Eigen::Matrix2d S =
          obs.H * (*P_before) * obs.H.transpose() + obs.R;
      Eigen::LDLT<Eigen::Matrix2d> ldlt(S);
      if (ldlt.info() != Eigen::Success || !S.allFinite()) {
        if (fixed_indices != nullptr) {
          reason = "INVALID_INNOVATION_COVARIANCE";
          return false;
        }
        continue;
      }
      obs.innovation_nis = obs.r.dot(ldlt.solve(obs.r));
      ++acc.valid_projection_observations;
      if (fixed_indices == nullptr &&
          obs.innovation_nis > options.max_observation_nis) {
        ++acc.nis_rejected_observations;
        continue;
      }
    }

    acc.geometric_cost += obs.r.squaredNorm();
    acc.geometric_weighted_cost += obs.mahalanobis_sq;
    acc.observations.push_back(std::move(obs));
    acc.source_indices.push_back(i);
  }

  std::vector<std::size_t> photo_candidates;
  if (set.photometric_enabled) {
    if (fixed_photometric_indices != nullptr) {
      photo_candidates = *fixed_photometric_indices;
    } else {
      photo_candidates.reserve(set.photometric_observations.size());
      for (std::size_t i = 0; i < set.photometric_observations.size(); ++i) {
        if (set.photometric_split.isHoldout(
                set.photometric_observations[i].source_frame)) {
          continue;
        }
        photo_candidates.push_back(i);
      }
    }
  }

  for (const std::size_t i : photo_candidates) {
    ++acc.photometric_candidate_patches;
    // After the first pass, keep exactly the accepted sample set and do not
    // re-run patch-level RMS/NIS gating. Otherwise a normal iterative pose
    // change can reject a previously accepted patch and abort the whole frame.
    const double rms_limit = fixed_photometric_indices == nullptr
                                 ? set.photometric_max_rms
                                 : std::numeric_limits<double>::infinity();
    PhotometricPatchResult patch = linearizePhotometricPatch(
        set.photometric_observations[i], set.gray, host, set.extrinsic,
        set.intrinsics, rel, acc.exposure, options.min_depth,
        options.pixel_margin, rms_limit);
    if (P_before != nullptr && fixed_photometric_indices == nullptr) {
      const PhotometricObservation& item = set.photometric_observations[i];
      const auto stages = auditPhotometricSampleStages(
          item, set.gray, host, set.extrinsic, set.intrinsics, rel,
          acc.exposure, options.min_depth, options.pixel_margin);
      for (std::size_t k = 0; k < item.patch.offsets.size(); ++k) {
        PhotometricSampleRecord record;
        record.observation_index = i;
        record.patch_index = 0;
        record.sample_index = k;
        record.anchor_id = item.anchor_id;
        record.source_frame = item.source_frame;
        record.map_epoch = item.map_epoch;
        record.p_w = item.p_w;
        record.offset = item.patch.offsets[k];
        record.reference = k < item.patch.intensities.size()
                               ? item.patch.intensities[k]
                               : std::numeric_limits<double>::quiet_NaN();
        record.before_patch_valid = patch.valid;
        record.before_patch_rejection_reason = patch.rejection_reason;
        record.before = stages[k];
        acc.photometric_sample_audit.push_back(std::move(record));
      }
    }
    if (!patch.valid) {
      ++acc.photometric_rejected_patches;
      if (P_before != nullptr && fixed_photometric_indices == nullptr) {
        acc.photometric_audit.push_back(patch);
      }
      if (fixed_photometric_indices != nullptr) {
        reason = "FIXED_PHOTOMETRIC_PATCH_BECAME_INVALID:" +
                 patch.rejection_reason;
        return false;
      }
      continue;
    }

    double patch_nis = 0.0;
    bool covariance_ok = true;
    if (P_before != nullptr) {
      for (auto& sample : patch.samples) {
        const double s =
            (sample.H * (*P_before) * sample.H.transpose())(0, 0) +
            sample.variance;
        if (!std::isfinite(s) || s <= 0.0) {
          covariance_ok = false;
          break;
        }
        sample.innovation_nis = sample.r * sample.r / s;
        patch_nis += sample.innovation_nis;
      }
    }
    if (!covariance_ok) {
      ++acc.photometric_rejected_patches;
      if (fixed_photometric_indices != nullptr) {
        reason = "INVALID_PHOTOMETRIC_INNOVATION_COVARIANCE";
        return false;
      }
      continue;
    }
    if (P_before != nullptr && fixed_photometric_indices == nullptr &&
        patch_nis > options.photometric_max_patch_nis) {
      patch.valid = false;
      patch.rejection_reason = "PATCH_NIS_ABOVE_LIMIT";
      ++acc.photometric_rejected_patches;
      acc.photometric_audit.push_back(patch);
      continue;
    }

    if (P_before != nullptr && fixed_photometric_indices == nullptr) {
      acc.photometric_audit.push_back(patch);
    }
    PhotometricInformationBlock info;
    if (!compressPhotometricPatch(patch, info)) {
      ++acc.photometric_rejected_patches;
      continue;
    }
    if (fixed_photometric_indices == nullptr &&
        acc.photometric_blocks.size() >=
            options.max_photometric_patches_per_frame) {
      ++acc.photometric_budget_skipped;
      continue;
    }
    for (const auto& sample : patch.samples) {
      acc.photometric_cost += sample.r * sample.r;
    }
    acc.photometric_eskf_cost += info.r.squaredNorm();
    // raw_cost is already whitened by sample.variance. Do not substitute the
    // compressed r norm: its orthogonal residual component would be lost.
    acc.photometric_weighted_cost += info.raw_cost;
    acc.photometric_indices.push_back(i);
    acc.photometric_patches.push_back(std::move(patch));
    acc.photometric_blocks.push_back(std::move(info));
  }

  const int geometric_blocks = static_cast<int>(acc.observations.size());
  const int photometric_patches =
      static_cast<int>(acc.photometric_patches.size());
  if (geometric_blocks < options.min_observations &&
      photometric_patches < options.min_photometric_patches) {
    reason = "TOO_FEW_VALID_OBSERVATIONS";
    return false;
  }

  int photometric_dimensions = 0;
  for (const auto& block : acc.photometric_blocks) {
    photometric_dimensions += block.dimensions;
  }
  const int m = static_cast<int>(2 * geometric_blocks + photometric_dimensions);
  acc.H.resize(m, kErrorStateDim);
  acc.r.resize(m);
  acc.R = Eigen::MatrixXd::Zero(m, m);
  int row = 0;
  for (const auto& obs : acc.observations) {
    acc.H.block<2, kErrorStateDim>(row, 0) = obs.H;
    acc.r.segment<2>(row) = obs.r;
    acc.R.block<2, 2>(row, row) = obs.R;
    row += 2;
  }
  for (const auto& block : acc.photometric_blocks) {
    for (int k = 0; k < block.dimensions; ++k) {
      acc.H.block<1, kErrorStateDim>(row, 0) = block.H.row(k);
      acc.r(row) = block.r(k);
      acc.R(row, row) = block.R(k, k);
      ++row;
    }
  }
  if (row != m || !acc.H.allFinite() || !acc.r.allFinite() ||
      !acc.R.allFinite()) {
    reason = "NON_FINITE_LINEAR_SYSTEM";
    return false;
  }
  return true;
}

void evaluateTrainingSampleAfter(
    const ObservationSet& set, const BodyPose& host,
    const UpdateOptions& options, const ExposureParameters& exposure,
    const std::string& after_state,
    std::vector<PhotometricSampleRecord>& records) {
  const RelativeMotion* rel =
      set.has_relative_motion ? &set.relative_motion : nullptr;
  for (auto& record : records) {
    if (record.observation_index >= set.photometric_observations.size()) {
      continue;
    }
    const PhotometricObservation& item =
        set.photometric_observations[record.observation_index];
    const auto stages = auditPhotometricSampleStages(
        item, set.gray, host, set.extrinsic, set.intrinsics, rel, exposure,
        options.min_depth, options.pixel_margin);
    const PhotometricPatchResult patch = linearizePhotometricPatch(
        item, set.gray, host, set.extrinsic, set.intrinsics, rel, exposure,
        options.min_depth, options.pixel_margin,
        std::numeric_limits<double>::infinity());
    record.after_patch_valid = patch.valid;
    record.after_patch_rejection_reason = patch.rejection_reason;
    record.after_state = after_state;
    if (record.sample_index < stages.size()) {
      record.after = stages[record.sample_index];
    }
  }
}

PhotometricHoldoutFrame evaluatePhotometricHoldout(
    const ObservationSet& set, const BodyPose& host,
    const UpdateOptions& options, const ExposureParameters& exposure,
    bool after_evaluation, const std::string& after_state = "") {
  PhotometricHoldoutFrame summary;
  summary.enabled = set.photometric_enabled && set.photometric_split.enabled;
  summary.after_evaluated = after_evaluation;
  summary.modulus = set.photometric_split.source_frame_modulus;
  summary.remainder = set.photometric_split.holdout_remainder;
  summary.exposure = exposure;
  if (!summary.enabled || !set.photometric_split.isValid()) return summary;

  std::vector<std::uint64_t> source_frames;
  for (const auto& item : set.photometric_observations) {
    if (!set.photometric_split.isHoldout(item.source_frame)) continue;
    ++summary.candidates;
    source_frames.push_back(item.source_frame);
    PhotometricHoldoutPatchResult row;
    row.anchor_id = item.anchor_id;
    row.source_frame = item.source_frame;
    row.map_epoch = item.map_epoch;
    const auto sample_stages = auditPhotometricSampleStages(
        item, set.gray, host, set.extrinsic, set.intrinsics,
        set.has_relative_motion ? &set.relative_motion : nullptr, exposure,
        options.min_depth, options.pixel_margin);
    const PhotometricPatchResult patch = linearizePhotometricPatch(
        item, set.gray, host, set.extrinsic, set.intrinsics,
        set.has_relative_motion ? &set.relative_motion : nullptr, exposure,
        options.min_depth, options.pixel_margin,
        std::numeric_limits<double>::infinity());
    auto& stage_records = after_evaluation ? row.after_samples
                                           : row.before_samples;
    stage_records.reserve(item.patch.offsets.size());
    for (std::size_t k = 0; k < item.patch.offsets.size(); ++k) {
      PhotometricSampleRecord record;
      record.observation_index = &item - set.photometric_observations.data();
      record.patch_index = 0;
      record.sample_index = k;
      record.anchor_id = item.anchor_id;
      record.source_frame = item.source_frame;
      record.map_epoch = item.map_epoch;
      record.p_w = item.p_w;
      record.offset = item.patch.offsets[k];
      record.reference = k < item.patch.intensities.size()
                             ? item.patch.intensities[k]
                             : std::numeric_limits<double>::quiet_NaN();
      if (!after_evaluation) {
        record.before_patch_valid = patch.valid;
        record.before_patch_rejection_reason = patch.rejection_reason;
      } else {
        record.after_patch_valid = patch.valid;
        record.after_patch_rejection_reason = patch.rejection_reason;
        record.after_state = after_state;
        record.after = sample_stages[k];
      }
      if (!after_evaluation) {
        record.before = sample_stages[k];
      }
      stage_records.push_back(std::move(record));
    }
    if (!patch.valid) {
      if (after_evaluation) {
        ++summary.after_invalid;
        row.after_reason = patch.rejection_reason;
      } else {
        ++summary.before_invalid;
        row.before_reason = patch.rejection_reason;
      }
      summary.patches.push_back(std::move(row));
      continue;
    }

    double sse = 0.0;
    double weighted = 0.0;
    for (const auto& sample : patch.samples) {
      sse += sample.r * sample.r;
      weighted += sample.r * sample.r / sample.variance;
    }
    row.sample_count = static_cast<int>(patch.samples.size());
    if (after_evaluation) {
      ++summary.after_valid;
      row.after_valid = true;
      row.after_sse = sse;
      row.after_weighted_cost = weighted;
      summary.after_valid_sse += sse;
    } else {
      ++summary.before_valid;
      row.before_valid = true;
      row.before_sse = sse;
      row.before_weighted_cost = weighted;
      summary.before_valid_sse += sse;
    }
    summary.patches.push_back(std::move(row));
  }
  std::sort(source_frames.begin(), source_frames.end());
  source_frames.erase(std::unique(source_frames.begin(), source_frames.end()),
                      source_frames.end());
  summary.source_frames = static_cast<int>(source_frames.size());
  return summary;
}

void pairPhotometricHoldout(PhotometricHoldoutFrame& before,
                            const PhotometricHoldoutFrame& after) {
  if (!before.enabled || before.patches.size() != after.patches.size()) return;
  std::vector<std::uint64_t> paired_sources;
  for (std::size_t i = 0; i < before.patches.size(); ++i) {
    auto& b = before.patches[i];
    const auto& a = after.patches[i];
    b.after_valid = a.after_valid;
    b.after_reason = a.after_reason;
    b.after_sse = a.after_sse;
    b.after_weighted_cost = a.after_weighted_cost;
    b.after_samples = a.after_samples;
    if (!b.before_valid || !a.after_valid) continue;
    b.paired = true;
    ++before.paired;
    if (a.after_sse + 1e-12 < b.before_sse) {
      ++before.improved;
    } else if (b.before_sse + 1e-12 < a.after_sse) {
      ++before.worsened;
    } else {
      ++before.unchanged;
    }
    before.before_sse += b.before_sse;
    before.after_sse += a.after_sse;
    before.before_weighted_cost += b.before_weighted_cost;
    before.after_weighted_cost += a.after_weighted_cost;
    paired_sources.push_back(b.source_frame);
  }
  std::sort(paired_sources.begin(), paired_sources.end());
  paired_sources.erase(
      std::unique(paired_sources.begin(), paired_sources.end()),
      paired_sources.end());
  before.paired_source_frames = static_cast<int>(paired_sources.size());
  before.after_valid = after.after_valid;
  before.after_invalid = after.after_invalid;
  before.after_valid_sse = after.after_valid_sse;
  before.after_evaluated = true;
}

bool jointNis(const IterationAccumulator& acc, const StateMatrix& P,
              double& nis) {
  const Eigen::MatrixXd S =
      acc.H * P * acc.H.transpose() + acc.R;
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success || !S.allFinite()) return false;
  nis = acc.r.dot(ldlt.solve(acc.r));
  return std::isfinite(nis) && nis >= 0.0;
}

}  // namespace

PoseInformationDecomposition6 computePoseInformation6(
    const std::vector<LinearizedObservation>& geometric,
    const std::vector<PhotometricInformationBlock>& photometric) {
  PoseInformationDecomposition6 out;
  for (const auto& obs : geometric) {
    const Eigen::Matrix<double, 2, 6> H6 = obs.H.block<2, 6>(0, 0);
    const Eigen::Matrix2d Rinv = obs.R.inverse();
    out.geometric.noalias() += H6.transpose() * Rinv * H6;
  }
  for (const auto& block : photometric) {
    const int d = block.dimensions;
    if (d <= 0) continue;
    const auto H6 = block.H.topRows(d).leftCols<6>();
    const auto Rinv = block.R.topLeftCorner(d, d).inverse();
    out.photometric.noalias() += H6.transpose() * Rinv * H6;
  }
  return out;
}

PreparedVisualFrame prepareVisualFrame(
    const ObservationSet& set, const BodyPose& host_pose,
    const StateMatrix& P_before, std::uint64_t current_map_epoch,
    const UpdateOptions& options) {
  PreparedVisualFrame prepared;
  if (set.map_epoch != current_map_epoch) {
    prepared.rejection_reason = "MAP_EPOCH_MISMATCH";
    return prepared;
  }
  if (set.photometric_split.enabled &&
      !set.photometric_split.isValid()) {
    prepared.rejection_reason = "INVALID_PHOTOMETRIC_HOLDOUT_SPLIT";
    return prepared;
  }

  ExposureParameters exposure = set.exposure;
  if (set.photometric_enabled && !exposure.frozen) {
    const RelativeMotion* rel =
        set.has_relative_motion ? &set.relative_motion : nullptr;
    exposure = fitFrozenExposure(
        set.gray, host_pose, set.extrinsic, set.intrinsics, rel,
        set.photometric_observations, options.min_depth, options.pixel_margin,
        &set.photometric_split);
  }
  prepared.holdout = evaluatePhotometricHoldout(
      set, host_pose, options, exposure, false);

  IterationAccumulator acc;
  if (!buildIteration(set, host_pose, options, exposure, &P_before, nullptr,
                      nullptr, acc, prepared.rejection_reason)) {
    prepared.valid_projection_observations = acc.valid_projection_observations;
    prepared.nis_rejected_observations = acc.nis_rejected_observations;
    prepared.photometric_candidate_patches = acc.photometric_candidate_patches;
    prepared.photometric_accepted_patches =
        static_cast<int>(acc.photometric_patches.size());
    prepared.photometric_rejected_patches = acc.photometric_rejected_patches;
    prepared.photometric_budget_skipped = acc.photometric_budget_skipped;
    prepared.exposure = acc.exposure;
    prepared.geometric_cost = acc.geometric_cost;
    prepared.geometric_weighted_cost = acc.geometric_weighted_cost;
    prepared.photometric_cost = acc.photometric_cost;
    prepared.photometric_weighted_cost = acc.photometric_weighted_cost;
    prepared.photometric_eskf_cost = acc.photometric_eskf_cost;
    prepared.total_cost = acc.cost();
    prepared.photometric_sample_audit =
        std::move(acc.photometric_sample_audit);
    return prepared;
  }

  prepared.observations = std::move(acc.observations);
  prepared.accepted_indices = acc.source_indices;
  prepared.valid_projection_observations = acc.valid_projection_observations;
  prepared.nis_rejected_observations = acc.nis_rejected_observations;
  prepared.photometric_candidate_patches = acc.photometric_candidate_patches;
  prepared.photometric_accepted_patches =
      static_cast<int>(acc.photometric_patches.size());
  prepared.photometric_rejected_patches = acc.photometric_rejected_patches;
  prepared.photometric_budget_skipped = acc.photometric_budget_skipped;
  prepared.photometric_samples = 0;
  for (const auto& patch : acc.photometric_patches) {
    prepared.photometric_samples += static_cast<int>(patch.samples.size());
  }
  prepared.geometric_cost = acc.geometric_cost;
  prepared.geometric_weighted_cost = acc.geometric_weighted_cost;
  prepared.photometric_cost = acc.photometric_cost;
  prepared.photometric_weighted_cost = acc.photometric_weighted_cost;
  prepared.photometric_eskf_cost = acc.photometric_eskf_cost;
  prepared.total_cost = acc.cost();
  prepared.initial_cost = acc.geometric_cost;
  prepared.exposure = acc.exposure;
  prepared.photometric_patches = acc.photometric_patches;
  prepared.photometric_audit = acc.photometric_audit;
  prepared.photometric_sample_audit = acc.photometric_sample_audit;

  prepared.information6 =
      computePoseInformation6(prepared.observations, acc.photometric_blocks);
  prepared.information6_computed =
      prepared.information6.geometric.allFinite() &&
      prepared.information6.photometric.allFinite();

  // Preserve the original accumulation order for the existing H_pose audit and
  // rank gate. The decomposition is additional and never enters the ESKF.
  Eigen::Matrix<double, 6, 6> HTRH = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 1> HTRr = Eigen::Matrix<double, 6, 1>::Zero();
  for (const auto& obs : prepared.observations) {
    const Eigen::Matrix<double, 2, 6> H6 = obs.H.block<2, 6>(0, 0);
    const Eigen::Matrix2d Rinv = obs.R.inverse();
    HTRH.noalias() += H6.transpose() * Rinv * H6;
    HTRr.noalias() += H6.transpose() * Rinv * obs.r;
  }
  for (const auto& block : acc.photometric_blocks) {
    for (int k = 0; k < block.dimensions; ++k) {
      const auto H6 = block.H.row(k).head<6>();
      HTRH.noalias() += H6.transpose() * H6;
      HTRr.noalias() += H6.transpose() * block.r(k);
    }
  }
  prepared.H_pose = HTRH;
  prepared.b_pose = HTRr;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(HTRH);
  if (eig.info() == Eigen::Success) {
    const double max_eig = std::max(1e-12, eig.eigenvalues().maxCoeff());
    prepared.pose_rank = static_cast<int>(std::count_if(
        eig.eigenvalues().data(), eig.eigenvalues().data() + 6,
        [&](double value) {
          return value > options.rank_relative_threshold * max_eig;
        }));
  }
  if (prepared.pose_rank < options.min_pose_rank) {
    prepared.rejection_reason = "INSUFFICIENT_POSE_INFORMATION_RANK";
    return prepared;
  }

  if (options.max_joint_nis > 0.0) {
    double nis = 0.0;
    if (!jointNis(acc, P_before, nis)) {
      prepared.rejection_reason = "INVALID_JOINT_INNOVATION_COVARIANCE";
      return prepared;
    }
    prepared.initial_joint_nis = nis;
    if (nis > options.max_joint_nis) {
      prepared.rejection_reason = "JOINT_NIS_ABOVE_THRESHOLD";
      return prepared;
    }
  }

  prepared.valid = true;
  return prepared;
}

VisualUpdateResult EskfVisualUpdater::apply(
    ESKF& eskf, const ObservationSet& set, std::uint64_t current_map_epoch,
    const UpdateOptions& options) {
  VisualUpdateResult result;
  result.image_id = set.image_id;
  result.lio_frame = set.lio_frame;
  result.total_observations = static_cast<int>(set.observations.size());
  result.photometric_map_items =
      static_cast<int>(set.photometric_observations.size());
  result.shadow = options.shadow;

  const std::string time_error = set.time.validate(
      options.max_host_age_s, options.max_future_s,
      options.max_source_query_error_s);
  if (!time_error.empty()) {
    result.reason = time_error;
    return result;
  }
  if (!set.extrinsic.allFinite() || !set.intrinsics.valid()) {
    result.reason = "INVALID_CAMERA_CALIBRATION";
    return result;
  }
  if (set.map_epoch != current_map_epoch) {
    result.reason = "MAP_EPOCH_MISMATCH";
    return result;
  }
  if (set.photometric_split.enabled &&
      !set.photometric_split.isValid()) {
    result.reason = "INVALID_PHOTOMETRIC_HOLDOUT_SPLIT";
    return result;
  }

  const LI2Sup::SysState state_before = eskf.GetSysState();
  const ESKF::COV P_before = eskf.GetCov();
  const StateMatrix P_before_double = P_before.cast<double>();
  const Eigen::Vector3d gravity_before = eskf.GetGravity().cast<double>();
  result.gravity_before = gravity_before.norm();
  if (!std::isfinite(set.time.host_stamp) ||
      std::abs(set.time.host_stamp - state_before.timestamp) >
          options.max_host_time_error_s) {
    result.reason = "HOST_STAMP_DOES_NOT_MATCH_ESKF_TIME";
    return result;
  }
  const BodyPose host_before = toBodyPose(state_before.GetSE3());
  result.covariance_trace_before = P_before.trace();
  snapshotState(eskf, state_before, result.state_before);
  result.P_before = P_before_double;
  if (!covarianceUsable(P_before, options.covariance_negative_tolerance)) {
    result.reason = "INVALID_PRIOR_COVARIANCE";
    return result;
  }

  PreparedVisualFrame prepared = prepareVisualFrame(
      set, host_before, P_before_double, current_map_epoch, options);
  result.H_pose = prepared.H_pose;
  result.information6 = prepared.information6;
  result.information6_computed = prepared.information6_computed;
  result.b_pose = prepared.b_pose;
  result.accepted_observations =
      static_cast<int>(prepared.accepted_indices.size());
  result.valid_projection_observations =
      prepared.valid_projection_observations;
  result.nis_rejected_observations = prepared.nis_rejected_observations;
  result.photometric_candidate_patches = prepared.photometric_candidate_patches;
  result.photometric_accepted_patches = prepared.photometric_accepted_patches;
  result.photometric_rejected_patches = prepared.photometric_rejected_patches;
  result.photometric_budget_skipped = prepared.photometric_budget_skipped;
  result.photometric_samples = prepared.photometric_samples;
  result.pose_rank = prepared.pose_rank;
  result.initial_cost = prepared.initial_cost;
  result.initial_geometric_cost = prepared.geometric_cost;
  result.initial_photometric_cost = prepared.photometric_cost;
  result.initial_photometric_eskf_cost = prepared.photometric_eskf_cost;
  result.initial_total_cost = prepared.total_cost;
  result.exposure = prepared.exposure;
  result.initial_photometric_patches = prepared.photometric_patches;
  result.photometric_audit = prepared.photometric_audit;
  result.photometric_sample_audit = prepared.photometric_sample_audit;
  result.holdout = prepared.holdout;
  result.initial_joint_nis = prepared.initial_joint_nis;
  result.initial_observations = prepared.observations;
  for (const auto& obs : result.initial_observations) {
    result.initial_innovation_nis += obs.innovation_nis;
  }
  if (!prepared.valid) {
    result.reason = prepared.rejection_reason;
    return result;
  }

  if (options.shadow) {
    result.accepted = true;
    result.reason = "SHADOW_OBSERVATION_ONLY";
    return result;
  }

  result.attempted = true;
  bool callback_ok = true;
  std::string callback_error;
  std::vector<std::size_t> fixed_indices;
  std::vector<std::size_t> fixed_photometric_indices;
  const ExposureParameters frozen_exposure = prepared.exposure;
  auto obs_callback = [&](const ESKF::KFState& kf_state, Eigen::MatrixXd& H,
                          Eigen::VectorXd& r, Eigen::MatrixXd& R) {
    const BodyPose host = toBodyPose(kf_state.pose);
    IterationAccumulator acc;
    const bool first_iteration = result.eskf_iterations == 0;
    const StateMatrix* prior = first_iteration ? &P_before_double : nullptr;
    const std::vector<std::size_t>* fixed =
        first_iteration ? nullptr : &fixed_indices;
    const std::vector<std::size_t>* fixed_photo =
        first_iteration ? nullptr : &fixed_photometric_indices;
    if (!buildIteration(set, host, options, frozen_exposure, prior, fixed,
                        fixed_photo, acc, callback_error)) {
      callback_ok = false;
      H.resize(0, kErrorStateDim);
      r.resize(0);
      R.resize(0, 0);
      return;
    }
    if (first_iteration) {
      fixed_indices = acc.source_indices;
      fixed_photometric_indices = acc.photometric_indices;
    }
    result.iteration_observation_counts.push_back(
        static_cast<int>(acc.source_indices.size()));
    result.iteration_exposure_gain.push_back(acc.exposure.gain);
    result.iteration_exposure_bias.push_back(acc.exposure.bias);
    H = std::move(acc.H);
    r = std::move(acc.r);
    R = std::move(acc.R);
    ++result.eskf_iterations;
  };

  const bool update_returned = eskf.UpdateObserveFull(obs_callback);
  result.applied = update_returned && callback_ok;

  const auto rollback = [&]() {
    eskf.RollbackToState(state_before, P_before, gravity_before.cast<float>());
    result.rolled_back = true;
    // Do not leave states_after/P_after describing the rejected candidate.
    const LI2Sup::SysState restored = eskf.GetSysState();
    result.covariance_trace_after = eskf.GetCov().trace();
    snapshotState(eskf, restored, result.state_after);
    result.P_after = eskf.GetCov().cast<double>();
    result.gravity_after = eskf.GetGravity().norm();
  };

  if (!result.applied) {
    if (result.eskf_iterations > 0) rollback();
    result.reason = callback_error.empty() ? "ESKF_UPDATE_REJECTED"
                                          : callback_error;
    if (result.rolled_back) {
      evaluateTrainingSampleAfter(set, host_before, options, frozen_exposure,
                                 "restored_host_before",
                                 result.photometric_sample_audit);
      if (result.holdout.enabled) {
        PhotometricHoldoutFrame restored_holdout = evaluatePhotometricHoldout(
            set, host_before, options, frozen_exposure, true,
            "restored_host_before");
        pairPhotometricHoldout(result.holdout, restored_holdout);
      }
    }
    return result;
  }

  const LI2Sup::SysState state_after = eskf.GetSysState();
  const ESKF::COV P_after = eskf.GetCov();
  const Eigen::Vector3d gravity_after = eskf.GetGravity().cast<double>();
  result.gravity_after = gravity_after.norm();
  result.covariance_trace_after = P_after.trace();
  snapshotState(eskf, state_after, result.state_after);
  result.P_after = P_after.cast<double>();

  const BodyPose host_after = toBodyPose(state_after.GetSE3());
  IterationAccumulator final_acc;
  std::string final_error;
  const bool final_cost_valid = buildIteration(
      set, host_after, options, frozen_exposure, nullptr, &fixed_indices,
      &fixed_photometric_indices, final_acc, final_error);
  result.final_geometric_cost = final_cost_valid
                                      ? final_acc.geometric_cost
                                      : std::numeric_limits<double>::quiet_NaN();
  result.final_photometric_cost =
      final_cost_valid ? final_acc.photometric_cost
                       : std::numeric_limits<double>::quiet_NaN();
  result.final_total_cost =
      final_cost_valid ? final_acc.cost()
                       : std::numeric_limits<double>::quiet_NaN();
  result.final_photometric_eskf_cost =
      final_cost_valid ? final_acc.photometric_eskf_cost
                       : std::numeric_limits<double>::quiet_NaN();
  result.final_cost = result.final_geometric_cost;
  evaluateTrainingSampleAfter(set, host_after, options, frozen_exposure,
                             "candidate_host_after",
                             result.photometric_sample_audit);
  if (result.holdout.enabled) {
    PhotometricHoldoutFrame after_holdout = evaluatePhotometricHoldout(
        set, host_after, options, frozen_exposure, true,
        "candidate_host_after");
    pairPhotometricHoldout(result.holdout, after_holdout);
  }
  result.candidate_total_cost = result.final_total_cost;
  result.candidate_geometric_cost = result.final_geometric_cost;
  result.candidate_photometric_cost = result.final_photometric_cost;

  const double cost_tolerance =
      1e-9 * std::max(1.0, std::abs(result.initial_total_cost));
  const bool cost_increased =
      options.require_nonincreasing_cost &&
      std::isfinite(result.final_total_cost) &&
      result.final_total_cost > result.initial_total_cost + cost_tolerance;
  const bool cost_above_ceiling =
      options.max_final_cost >= 0.0 &&
      (!std::isfinite(result.final_total_cost) ||
       result.final_total_cost > options.max_final_cost);

  result.rotation_delta_deg =
      rotationAngleDeg(host_before.R_wb, host_after.R_wb);
  result.position_delta_m = (host_after.p_wb - host_before.p_wb).norm();
  const bool pose_delta_exceeded =
      (options.max_pose_translation_delta_m >= 0.0 &&
       result.position_delta_m > options.max_pose_translation_delta_m) ||
      (options.max_pose_rotation_delta_deg >= 0.0 &&
       result.rotation_delta_deg > options.max_pose_rotation_delta_deg);

  if (!state_after.R.R_.allFinite() ||
      !state_after.p.allFinite() || !state_after.v.allFinite() ||
      !state_after.bg.allFinite() || !state_after.ba.allFinite() ||
      !gravity_after.allFinite() ||
      !covarianceUsable(P_after, options.covariance_negative_tolerance) ||
      !std::isfinite(result.final_cost) || pose_delta_exceeded ||
      cost_increased || cost_above_ceiling) {
    rollback();
    result.applied = false;
    result.reason = pose_delta_exceeded
                        ? "POSE_DELTA_GUARD_ROLLED_BACK"
                        : (cost_increased
                               ? "POST_UPDATE_COST_INCREASED_ROLLED_BACK"
                               : (cost_above_ceiling
                                      ? "FINAL_COST_CEILING_EXCEEDED_ROLLED_BACK"
                                      : "POST_UPDATE_VALIDATION_FAILED_ROLLED_BACK"));

    // Keep final_* and holdout after consistent with the restored state.
    // candidate_* above preserves the rejected candidate's cost for diagnosis.
    IterationAccumulator restored_acc;
    std::string restored_error;
    const bool restored_cost_valid = buildIteration(
        set, host_before, options, frozen_exposure, nullptr, &fixed_indices,
        &fixed_photometric_indices, restored_acc, restored_error);
    result.final_geometric_cost =
        restored_cost_valid ? restored_acc.geometric_cost
                            : std::numeric_limits<double>::quiet_NaN();
    result.final_photometric_cost =
        restored_cost_valid ? restored_acc.photometric_cost
                            : std::numeric_limits<double>::quiet_NaN();
    result.final_photometric_eskf_cost =
        restored_cost_valid ? restored_acc.photometric_eskf_cost
                            : std::numeric_limits<double>::quiet_NaN();
    result.final_total_cost =
        restored_cost_valid ? restored_acc.cost()
                            : std::numeric_limits<double>::quiet_NaN();
    result.final_cost_at_restored_state = true;
    result.final_cost = result.final_geometric_cost;
    evaluateTrainingSampleAfter(set, host_before, options, frozen_exposure,
                               "restored_host_before",
                               result.photometric_sample_audit);
    result.holdout = prepared.holdout;
    result.holdout.after_evaluated = false;
    if (result.holdout.enabled) {
      PhotometricHoldoutFrame restored_holdout = evaluatePhotometricHoldout(
          set, host_before, options, frozen_exposure, true,
          "restored_host_before");
      pairPhotometricHoldout(result.holdout, restored_holdout);
    }
    return result;
  }

  result.velocity_delta_mps =
      (state_after.v - state_before.v).cast<double>().norm();
  result.accepted = true;
  result.reason = "APPLIED";
  return result;
}

}  // namespace superlivo_b
