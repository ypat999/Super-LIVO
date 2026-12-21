#include "super_livo_visual_a/combo/fl2_pose_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace superlivo_a::combo {
namespace {

constexpr double kRotationOrthogonalityTolerance = 1e-4;

bool finite(double value) { return std::isfinite(value); }

bool validOptions(const Fl2BridgeOptions& options) {
  return finite(options.max_factor_age_s) && options.max_factor_age_s >= 0.0 &&
         finite(options.max_future_s) && options.max_future_s >= 0.0 &&
         finite(options.match_tolerance_s) && options.match_tolerance_s >= 0.0 &&
         finite(options.max_translation_m) && options.max_translation_m >= 0.0 &&
         finite(options.max_rotation_rad) && options.max_rotation_rad >= 0.0 &&
         options.max_rotation_rad <= 3.14159265358979323846 &&
         options.max_sequence_history > 0;
}

Fl2BridgeOutcome reject(Fl2BridgeResult result, double frame_stamp,
                        double factor_stamp, std::string detail = {}) {
  Fl2BridgeOutcome outcome;
  outcome.result = result;
  outcome.frame_stamp = frame_stamp;
  outcome.factor_stamp = factor_stamp;
  outcome.detail = std::move(detail);
  return outcome;
}

}  // namespace

const char* fl2BridgeResultName(Fl2BridgeResult result) {
  switch (result) {
    case Fl2BridgeResult::kApplied: return "applied";
    case Fl2BridgeResult::kDisabled: return "disabled";
    case Fl2BridgeResult::kNoMatchingFactor: return "no_matching_factor";
    case Fl2BridgeResult::kInvalidOptions: return "invalid_options";
    case Fl2BridgeResult::kBadFrameSchema: return "bad_frame_schema";
    case Fl2BridgeResult::kNonFiniteFrameStamp: return "non_finite_frame_stamp";
    case Fl2BridgeResult::kNonFiniteFramePose: return "non_finite_frame_pose";
    case Fl2BridgeResult::kInvalidExtrinsic: return "invalid_extrinsic_il";
    case Fl2BridgeResult::kBadFactorSchema: return "bad_factor_schema";
    case Fl2BridgeResult::kUnsupportedKind: return "unsupported_kind";
    case Fl2BridgeResult::kBodyFrameMismatch: return "body_frame_mismatch";
    case Fl2BridgeResult::kBadConvention: return "bad_factor_convention";
    case Fl2BridgeResult::kNonFiniteFactorStamp: return "non_finite_factor_stamp";
    case Fl2BridgeResult::kFutureFactor: return "future_factor";
    case Fl2BridgeResult::kStaleFactor: return "stale_factor";
    case Fl2BridgeResult::kInvalidFactorPose: return "invalid_factor_pose";
    case Fl2BridgeResult::kTranslationLimit: return "translation_limit_exceeded";
    case Fl2BridgeResult::kRotationLimit: return "rotation_limit_exceeded";
    case Fl2BridgeResult::kDuplicateSequence: return "duplicate_sequence";
    case Fl2BridgeResult::kAmbiguousMatch: return "ambiguous_match";
    case Fl2BridgeResult::kLateFactor: return "late_factor";
    case Fl2BridgeResult::kCacheOverflow: return "cache_overflow";
    case Fl2BridgeResult::kResultCount: break;
  }
  return "unknown";
}

bool selectFl2FrameStamp(const PoseFrame& frame,
                         Fl2FrameStampSource source,
                         double& stamp) {
  stamp = 0.0;
  if (source == Fl2FrameStampSource::kHeader ||
      source == Fl2FrameStampSource::kHeaderOrScanEnd) {
    if (finite(frame.header_stamp) && frame.header_stamp > 0.0) {
      stamp = frame.header_stamp;
      return true;
    }
    if (source == Fl2FrameStampSource::kHeader) return false;
    if (finite(frame.scan_end_time) && frame.scan_end_time > 0.0) {
      stamp = frame.scan_end_time;
      return true;
    }
    return false;
  }
  if (source == Fl2FrameStampSource::kImageTime) {
    // FL2 propagates the state to the image cut; image_time is the correct
    // association key for A's exposure-time factor. Legacy Super frames did
    // not populate it, but their header/scan end already uses the corrected
    // image/scan time domain and must remain usable.
    if (finite(frame.image_time) && frame.image_time > 0.0) {
      stamp = frame.image_time;
      return true;
    }
    if (frame.source == "super-lio") {
      if (finite(frame.header_stamp) && frame.header_stamp > 0.0) {
        stamp = frame.header_stamp;
        return true;
      }
      if (finite(frame.scan_end_time) && frame.scan_end_time > 0.0) {
        stamp = frame.scan_end_time;
        return true;
      }
    }
    return false;
  }

  if (finite(frame.scan_end_time) && frame.scan_end_time > 0.0) {
    stamp = frame.scan_end_time;
    return true;
  }
  if (frame.scan_end_time != 0.0) return false;

  if (source == Fl2FrameStampSource::kScanEnd) return false;
  if (!finite(frame.header_stamp)) return false;
  stamp = frame.header_stamp;
  return true;
}

bool isFiniteRigidTransform(const Eigen::Isometry3d& T) {
  if (!T.matrix().allFinite()) return false;
  const Eigen::Matrix3d R = T.linear();
  const Eigen::Matrix3d orthogonality_error =
      R.transpose() * R - Eigen::Matrix3d::Identity();
  if (!orthogonality_error.allFinite() ||
      orthogonality_error.norm() > kRotationOrthogonalityTolerance) {
    return false;
  }
  // Proper rotations only; reflections and badly scaled quaternions are not
  // valid pose corrections.
  if (R.determinant() <= 0.0) return false;
  return true;
}

double rotationAngleRad(const Eigen::Matrix3d& R) {
  if (!R.allFinite()) return std::numeric_limits<double>::quiet_NaN();
  const double cosine = std::clamp((R.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(cosine);
}

Fl2BridgeOutcome correctFl2Pose(const PoseFrame& input,
                                 const PoseFactor& factor,
                                 double host_time,
                                 const Fl2BridgeOptions& options,
                                 PoseFrame& output) {
  // Strong guarantee for every early return below: never fabricate a pose.
  output = input;
  double frame_stamp = host_time;
  double factor_stamp = factor.stamp;

  if (!validOptions(options)) {
    return reject(Fl2BridgeResult::kInvalidOptions, frame_stamp, factor_stamp);
  }

  double selected_stamp = 0.0;
  if (!selectFl2FrameStamp(input, options.frame_stamp_source, selected_stamp) ||
      !finite(host_time)) {
    return reject(Fl2BridgeResult::kNonFiniteFrameStamp, frame_stamp,
                  factor_stamp);
  }
  frame_stamp = selected_stamp;

  if (input.schema_version < kFl2MinFrameSchemaVersion ||
      input.schema_version > kFl2FrameSchemaVersion) {
    return reject(Fl2BridgeResult::kBadFrameSchema, frame_stamp, factor_stamp,
                  "unsupported LioFrame schema");
  }
  if (!isFiniteRigidTransform(input.T_wi) ||
      !isFiniteRigidTransform(input.T_wl) ||
      !isFiniteRigidTransform(input.T_wl_propagated)) {
    return reject(Fl2BridgeResult::kNonFiniteFramePose, frame_stamp,
                  factor_stamp);
  }

  if (!input.has_extrinsic_il && !options.extrinsic_override) {
    return reject(Fl2BridgeResult::kInvalidExtrinsic, frame_stamp, factor_stamp,
                  "frame has no extrinsic_il and no explicit fallback is available");
  }
  const Eigen::Isometry3d T_il =
      options.extrinsic_override ? *options.extrinsic_override : input.T_il;
  if (!isFiniteRigidTransform(T_il)) {
    return reject(Fl2BridgeResult::kInvalidExtrinsic, frame_stamp, factor_stamp);
  }

  if (factor.schema_version < kFl2MinFactorSchemaVersion ||
      factor.schema_version > kFl2FactorSchemaVersion) {
    return reject(Fl2BridgeResult::kBadFactorSchema, frame_stamp, factor_stamp,
                  "unsupported VisualFactor schema");
  }
  if (factor.kind != kFl2KindPose6D) {
    return reject(Fl2BridgeResult::kUnsupportedKind, frame_stamp, factor_stamp,
                  "only KIND_POSE_6D is accepted");
  }
  if (factor.body_frame != kFl2LidarBodyFrame) {
    return reject(Fl2BridgeResult::kBodyFrameMismatch, frame_stamp, factor_stamp,
                  "expected body_frame=lidar");
  }
  if (factor.factor_convention != kFl2LeftConvention) {
    return reject(Fl2BridgeResult::kBadConvention, frame_stamp, factor_stamp);
  }
  if (!finite(factor.stamp)) {
    return reject(Fl2BridgeResult::kNonFiniteFactorStamp, frame_stamp,
                  factor_stamp);
  }

  const double dt = factor.stamp - host_time;
  if (dt > options.max_future_s) {
    return reject(Fl2BridgeResult::kFutureFactor, frame_stamp, factor_stamp);
  }

  double max_age = options.max_factor_age_s;
  if (!finite(factor.max_age_s) || factor.max_age_s < 0.0) {
    return reject(Fl2BridgeResult::kStaleFactor, frame_stamp, factor_stamp,
                  "invalid factor.max_age_s");
  }
  // A positive factor-local max_age_s is an additional upper bound. Zero means
  // "not specified" for this standalone bridge; the node parameter still rules.
  if (factor.max_age_s > 0.0) max_age = std::min(max_age, factor.max_age_s);
  if (std::abs(dt) > max_age) {
    return reject(Fl2BridgeResult::kStaleFactor, frame_stamp, factor_stamp);
  }
  if (std::abs(dt) > options.match_tolerance_s) {
    return reject(Fl2BridgeResult::kNoMatchingFactor, frame_stamp, factor_stamp,
                  "nearest timestamp exceeds match tolerance");
  }

  if (!isFiniteRigidTransform(factor.T_delta)) {
    return reject(Fl2BridgeResult::kInvalidFactorPose, frame_stamp, factor_stamp);
  }

  const double translation = factor.T_delta.translation().norm();
  const double rotation = rotationAngleRad(factor.T_delta.linear());
  if (!finite(translation) || !finite(rotation)) {
    return reject(Fl2BridgeResult::kInvalidFactorPose, frame_stamp, factor_stamp);
  }

  Fl2BridgeOutcome outcome;
  outcome.frame_stamp = frame_stamp;
  outcome.factor_stamp = factor_stamp;
  outcome.translation_m = translation;
  outcome.rotation_rad = rotation;

  if (translation > options.max_translation_m) {
    outcome.result = Fl2BridgeResult::kTranslationLimit;
    return outcome;
  }
  if (rotation > options.max_rotation_rad) {
    outcome.result = Fl2BridgeResult::kRotationLimit;
    return outcome;
  }

  PoseFrame corrected = input;
  corrected.T_wl = factor.T_delta * input.T_wl;
  corrected.T_wi = corrected.T_wl * T_il.inverse();
  // propagated_pose is independently propagated to the image cut. Apply the
  // same world-left delta instead of overwriting it with the current pose.
  corrected.T_wl_propagated = factor.T_delta * input.T_wl_propagated;

  if (!isFiniteRigidTransform(corrected.T_wl) ||
      !isFiniteRigidTransform(corrected.T_wi) ||
      !isFiniteRigidTransform(corrected.T_wl_propagated)) {
    outcome.result = Fl2BridgeResult::kNonFiniteFramePose;
    return outcome;
  }

  output = std::move(corrected);
  outcome.result = Fl2BridgeResult::kApplied;
  return outcome;
}

std::uint64_t Fl2BridgeStats::count(Fl2BridgeResult result) const {
  const auto index = static_cast<std::size_t>(result);
  return index < results.size() ? results[index] : 0;
}

std::uint64_t Fl2BridgeStats::applied() const {
  return count(Fl2BridgeResult::kApplied);
}

std::uint64_t Fl2BridgeStats::rejected() const {
  std::uint64_t total = 0;
  for (std::size_t i = 0; i < results.size(); ++i) {
    const auto result = static_cast<Fl2BridgeResult>(i);
    if (result == Fl2BridgeResult::kApplied ||
        result == Fl2BridgeResult::kDisabled ||
        result == Fl2BridgeResult::kNoMatchingFactor) {
      continue;
    }
    total += results[i];
  }
  return total;
}

void Fl2BridgeStats::observe(Fl2BridgeResult result) {
  const auto index = static_cast<std::size_t>(result);
  if (index < results.size()) ++results[index];
}

Fl2PoseBridge::Fl2PoseBridge(Fl2BridgeOptions options) : options_(options) {}

Fl2BridgeOutcome Fl2PoseBridge::correct(const PoseFrame& input,
                                        const PoseFactor& factor,
                                        double host_time,
                                        PoseFrame& output) {
  ++stats_.frames_received;
  if (!options_.enabled) {
    output = input;
    Fl2BridgeOutcome outcome;
    outcome.result = Fl2BridgeResult::kDisabled;
    outcome.frame_stamp = host_time;
    outcome.factor_stamp = factor.stamp;
    stats_.observe(outcome.result);
    return outcome;
  }

  if (isDuplicate(factor)) {
    output = input;
    Fl2BridgeOutcome outcome;
    outcome.result = Fl2BridgeResult::kDuplicateSequence;
    outcome.frame_stamp = host_time;
    outcome.factor_stamp = factor.stamp;
    stats_.observe(outcome.result);
    return outcome;
  }

  Fl2BridgeOutcome outcome =
      correctFl2Pose(input, factor, host_time, options_, output);
  // A future factor remains retryable when a newer frame arrives. All other
  // terminal outcomes consume a nonzero sequence exactly once.
  if (outcome.result != Fl2BridgeResult::kFutureFactor) remember(factor);
  stats_.observe(outcome.result);
  return outcome;
}

Fl2BridgeOutcome Fl2PoseBridge::passthrough(const PoseFrame& input,
                                            PoseFrame& output,
                                            Fl2BridgeResult reason) {
  output = input;
  ++stats_.frames_received;
  Fl2BridgeOutcome outcome;
  outcome.result = reason;
  double stamp = 0.0;
  if (selectFl2FrameStamp(input, options_.frame_stamp_source, stamp)) {
    outcome.frame_stamp = stamp;
  }
  stats_.observe(reason);
  return outcome;
}

bool Fl2PoseBridge::isDuplicate(const PoseFactor& factor) {
  if (factor.sequence == 0) return false;
  return seen_sequences_.find({factor.source, factor.sequence}) !=
         seen_sequences_.end();
}

void Fl2PoseBridge::remember(const PoseFactor& factor) {
  if (factor.sequence == 0) return;
  const SequenceKey key{factor.source, factor.sequence};
  if (!seen_sequences_.insert(key).second) return;
  sequence_order_.push_back(key);
  while (sequence_order_.size() > options_.max_sequence_history) {
    seen_sequences_.erase(sequence_order_.front());
    sequence_order_.pop_front();
  }
}

std::size_t Fl2PoseBridge::SequenceKeyHash::operator()(
    const SequenceKey& key) const noexcept {
  const std::size_t source_hash = std::hash<std::string>{}(key.first);
  const std::size_t sequence_hash = std::hash<std::uint64_t>{}(key.second);
  return source_hash ^ (sequence_hash + 0x9e3779b97f4a7c15ULL +
                        (source_hash << 6) + (source_hash >> 2));
}

}  // namespace superlivo_a::combo
