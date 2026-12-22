#pragma once

#include "super_livo_visual_b/photometric.hpp"
#include "super_livo_visual_b/projection.hpp"
#include "super_livo_visual_b/types.hpp"

#include <opencv2/core.hpp>

#include <limits>
#include <vector>

namespace LI2Sup {
class ESKF;
}

namespace superlivo_b {

struct ObservationSet {
  std::uint64_t image_id{0};
  std::uint64_t lio_frame{0};
  std::uint64_t map_epoch{0};

  ImageTimeInfo time;
  BodyCameraExtrinsic extrinsic;
  CameraIntrinsics intrinsics;

  bool has_relative_motion{false};
  RelativeMotion relative_motion;
  std::vector<ReprojectionObservation> observations;

  // Historical fixed map patches. The image is shared by all patches and is
  // already undistorted with the same intrinsics as the projection.
  cv::Mat gray;
  std::vector<PhotometricObservation> photometric_observations;
  bool photometric_enabled{false};
  ExposureParameters exposure;
  double photometric_max_rms{30.0};
  PhotometricSplit photometric_split;
};

struct UpdateOptions {
  bool shadow{false};
  int min_observations{8};
  int min_pose_rank{0};  // B1 recovery test sets 6; online weak-direction policy is separate.
  double rank_relative_threshold{1e-9};
  double max_observation_nis{25.0};
  // 0 disables the optional full-block joint NIS gate.
  double max_joint_nis{0.0};
  bool require_nonincreasing_cost{true};
  // Negative disables the absolute final-cost ceiling. Mainly useful for
  // deterministic rollback tests and fixed-observation validation.
  double max_final_cost{-1.0};
  // 位姿变化量守卫：以更新前的 ESKF 状态为参考，更新后 host 位姿平移/旋转
  // 超过阈值则回滚。负值表示关闭（默认保持既有行为）。
  double max_pose_translation_delta_m{-1.0};
  double max_pose_rotation_delta_deg{-1.0};
  double max_host_age_s{0.20};
  double max_future_s{0.05};
  double max_source_query_error_s{0.02};
  double max_host_time_error_s{0.02};
  double min_depth{1e-3};
  int pixel_margin{1};
  // Minimum accepted units: geometric 2D blocks and photometric patches.
  // Individual photometric pixels do not count as independent patches here.
  int min_photometric_patches{4};
  double photometric_max_patch_nis{2500.0};
  // At most this many accepted patches are folded into one ESKF update.
  std::size_t max_photometric_patches_per_frame{48};
  double covariance_negative_tolerance{1e-8};
};

struct PhotometricHoldoutPatchResult {
  std::uint64_t anchor_id{0};
  std::uint64_t source_frame{0};
  std::uint64_t map_epoch{0};
  bool before_valid{false};
  bool after_valid{false};
  bool paired{false};
  std::string before_reason;
  std::string after_reason;
  int sample_count{0};
  double before_sse{0.0};
  double after_sse{0.0};
  double before_weighted_cost{0.0};
  double after_weighted_cost{0.0};
  // before_samples is populated by the first evaluation; after_samples is
  // populated by candidate/restored re-evaluation and paired by sample index.
  std::vector<PhotometricSampleRecord> before_samples;
  std::vector<PhotometricSampleRecord> after_samples;
};

struct PhotometricHoldoutFrame {
  bool enabled{false};
  bool after_evaluated{false};
  std::uint64_t modulus{0};
  std::uint64_t remainder{0};
  int candidates{0};
  int before_valid{0};
  int after_valid{0};
  int paired{0};
  int improved{0};
  int worsened{0};
  int unchanged{0};
  int before_invalid{0};
  int after_invalid{0};
  int source_frames{0};
  int paired_source_frames{0};
  // These sums include paired patches only, so before/after use identical
  // samples. Invalid/out-of-image patches are counted separately, never
  // silently dropped from coverage accounting.
  double before_sse{0.0};
  double after_sse{0.0};
  double before_weighted_cost{0.0};
  double after_weighted_cost{0.0};
  double before_valid_sse{0.0};
  double after_valid_sse{0.0};
  ExposureParameters exposure;
  std::vector<PhotometricHoldoutPatchResult> patches;
};

struct PoseInformationDecomposition6 {
  // First six ESKF columns: [right-body rotation 0-2, world translation 3-5].
  Eigen::Matrix<double, 6, 6> geometric{
      Eigen::Matrix<double, 6, 6>::Zero()};
  Eigen::Matrix<double, 6, 6> photometric{
      Eigen::Matrix<double, 6, 6>::Zero()};
};

// Direct H^T R^-1 H accumulation for diagnostics/tests. Photometric R is
// diagonal in the current whitened compressor. This does not build or alter
// the ESKF system.
PoseInformationDecomposition6 computePoseInformation6(
    const std::vector<LinearizedObservation>& geometric,
    const std::vector<PhotometricInformationBlock>& photometric);

struct PreparedVisualFrame {
  bool valid{false};
  std::string rejection_reason;
  std::vector<LinearizedObservation> observations;
  std::vector<std::size_t> accepted_indices;
  int valid_projection_observations{0};
  int nis_rejected_observations{0};
  int photometric_candidate_patches{0};
  int photometric_accepted_patches{0};
  int photometric_rejected_patches{0};
  int photometric_budget_skipped{0};
  int photometric_samples{0};
  double geometric_cost{0.0};
  double geometric_weighted_cost{0.0};
  double photometric_cost{0.0};
  double photometric_weighted_cost{0.0};
  double photometric_eskf_cost{0.0};
  double total_cost{0.0};
  ExposureParameters exposure;
  std::vector<PhotometricPatchResult> photometric_patches;
  std::vector<PhotometricPatchResult> photometric_audit;
  std::vector<PhotometricSampleRecord> photometric_sample_audit;
  Eigen::Matrix<double, 6, 6> H_pose{
      Eigen::Matrix<double, 6, 6>::Zero()};
  PoseInformationDecomposition6 information6;
  bool information6_computed{false};
  Eigen::Matrix<double, 6, 1> b_pose{Eigen::Matrix<double, 6, 1>::Zero()};
  double information_log_determinant{0.0};
  int pose_rank{0};
  double initial_cost{0.0};
  double initial_joint_nis{std::numeric_limits<double>::quiet_NaN()};
  PhotometricHoldoutFrame holdout;
};

struct VisualUpdateResult {
  bool attempted{false};
  bool applied{false};
  bool shadow{false};
  bool rolled_back{false};
  bool accepted{false};
  std::string reason;

  std::uint64_t image_id{0};
  std::uint64_t lio_frame{0};
  int total_observations{0};
  int photometric_map_items{0};
  int accepted_observations{0};
  int valid_projection_observations{0};
  int nis_rejected_observations{0};
  int photometric_candidate_patches{0};
  int photometric_accepted_patches{0};
  int photometric_rejected_patches{0};
  int photometric_budget_skipped{0};
  int photometric_samples{0};
  int pose_rank{0};
  int eskf_iterations{0};

  // initial_cost/final_cost retain the original geometric pixel-squared cost
  // when no photometry exists. total_cost additionally includes gray residuals.
  double initial_cost{0.0};
  double final_cost{0.0};
  double initial_geometric_cost{0.0};
  double initial_photometric_cost{0.0};
  double initial_photometric_eskf_cost{0.0};
  double final_photometric_eskf_cost{0.0};
  double final_geometric_cost{0.0};
  double final_photometric_cost{0.0};
  double initial_total_cost{0.0};
  double final_total_cost{0.0};
  // Cost at the rejected post-update candidate when rolled_back=true. The
  // final_* fields are then recomputed at the restored prior state.
  double candidate_total_cost{std::numeric_limits<double>::quiet_NaN()};
  double candidate_geometric_cost{std::numeric_limits<double>::quiet_NaN()};
  double candidate_photometric_cost{std::numeric_limits<double>::quiet_NaN()};
  bool final_cost_at_restored_state{false};
  ExposureParameters exposure;
  std::vector<double> iteration_exposure_gain;
  std::vector<double> iteration_exposure_bias;
  std::vector<PhotometricPatchResult> initial_photometric_patches;
  std::vector<PhotometricPatchResult> photometric_audit;
  std::vector<PhotometricSampleRecord> photometric_sample_audit;
  PhotometricHoldoutFrame holdout;
  // Sum of per-block innovation NIS using S_i=H_i P H_i^T+R_i. Shared prior P
  // induces cross-block correlation, so this is not a joint correlated NIS.
  double initial_innovation_nis{0.0};
  double initial_joint_nis{0.0};
  std::vector<int> iteration_observation_counts;
  double gravity_before{-9.81};
  double gravity_after{-9.81};
  double rotation_delta_deg{0.0};
  double position_delta_m{0.0};
  double velocity_delta_mps{0.0};
  double covariance_trace_before{0.0};
  double covariance_trace_after{0.0};

  Eigen::Matrix<double, 6, 6> H_pose{
      Eigen::Matrix<double, 6, 6>::Zero()};
  // Same accepted first linearization as H_pose. These remain zero until the
  // complete initial system has been built; information6_computed distinguishes
  // an unavailable decomposition from a valid zero block.
  PoseInformationDecomposition6 information6;
  bool information6_computed{false};
  Eigen::Matrix<double, 6, 1> b_pose{Eigen::Matrix<double, 6, 1>::Zero()};

  // Full 18-dimensional audit snapshots. Empty when no ESKF state was read.
  StateVector state_before{StateVector::Zero()};
  StateVector state_after{StateVector::Zero()};
  StateMatrix P_before{StateMatrix::Zero()};
  StateMatrix P_after{StateMatrix::Zero()};
  std::vector<LinearizedObservation> initial_observations;
};

PreparedVisualFrame prepareVisualFrame(
    const ObservationSet& set, const BodyPose& host_pose,
    const StateMatrix& P_before, std::uint64_t current_map_epoch,
    const UpdateOptions& options);

class EskfVisualUpdater {
 public:
  static VisualUpdateResult apply(LI2Sup::ESKF& eskf,
                                  const ObservationSet& set,
                                  std::uint64_t current_map_epoch,
                                  const UpdateOptions& options);
};

// Adapter for the current SuperLIO contract: ExternalObserve is called once
// before trust arbitration and once afterward for every trusted LIO frame.
class FrameUpdateController {
 public:
  FrameUpdateController(UpdateOptions options, std::size_t image_history = 4096)
      : options_(options), claimed_(image_history) {}

  VisualUpdateResult onExternalObserve(LI2Sup::ESKF& eskf,
                                       const ObservationSet& set,
                                       std::uint64_t current_map_epoch) {
    VisualUpdateResult result;
    result.image_id = set.image_id;
    result.lio_frame = set.lio_frame;
    switch (arbiter_.onCall(set.lio_frame)) {
      case ExternalCallArbiter::Action::kBeforeTrust:
        result.reason = "BEFORE_TRUST_CALL_SKIPPED";
        return result;
      case ExternalCallArbiter::Action::kDuplicateOrUnexpectedCall:
        result.reason = "DUPLICATE_OR_UNEXPECTED_EXTERNAL_CALL";
        return result;
      case ExternalCallArbiter::Action::kApply:
        break;
    }
    if (!claimed_.claim(set.image_id, set.lio_frame)) {
      result.reason = "IMAGE_ALREADY_CLAIMED_OR_FRAME_HAS_OTHER_IMAGE";
      return result;
    }
    return EskfVisualUpdater::apply(eskf, set, current_map_epoch, options_);
  }

 private:
  UpdateOptions options_;
  ExternalCallArbiter arbiter_;
  ImageClaimRegistry claimed_;
};

}  // namespace superlivo_b
