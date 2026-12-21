/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "IMU_Processing.h"
#include <rcpputils/asserts.hpp>

#include <algorithm>
#include <cmath>

const bool time_list(PointType &x, PointType &y) { return (x.curvature < y.curvature); }

ImuProcess::ImuProcess() : Eye3d(M3D::Identity()),
                           Zero3d(0, 0, 0), b_first_frame(true), imu_need_init(true)
{
  init_iter_num = 1;
  cov_acc = V3D(0.1, 0.1, 0.1);
  cov_gyr = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr = V3D(0.1, 0.1, 0.1);
  cov_bias_acc = V3D(0.1, 0.1, 0.1);
  cov_inv_expo = 0.2;
  mean_acc = V3D(0, 0, -1.0);
  mean_gyr = V3D(0, 0, 0);
  angvel_last = Zero3d;
  acc_s_last = Zero3d;
  Lid_offset_to_IMU = Zero3d;
  Lid_rot_to_IMU = Eye3d;
  last_imu.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
  last_prop_end_time = std::numeric_limits<double>::quiet_NaN();
  time_last_scan = std::numeric_limits<double>::quiet_NaN();
}

ImuProcess::~ImuProcess() {}

namespace {
constexpr double kAugmentedTimeEps = 1e-7;  // seconds

bool augmentedPoseFinite(const StatesGroup &state) {
  return state.rot_end.allFinite() && state.pos_end.allFinite() &&
         state.vel_end.allFinite() && state.cov.allFinite();
}
}  // namespace

void ImuProcess::configureAugmented(bool enable, int max_clones,
                                     double /*readout_sec*/) {
  augmented_configured_ = enable;
  augmented_max_clones_ = std::max(0, std::min(paper_ports::fl2::kHardMaxClones,
                                               max_clones));
  if (enable) {
    augmented_ = std::make_unique<paper_ports::fl2::RsAugmentedState>(
        DIM_STATE, augmented_max_clones_);
  } else {
    augmented_.reset();
  }
  augmented_frame_active_ = false;
  augmented_prepared_for_lio_ = false;
  augmented_ready_for_vio_ = false;
  augmented_clone_times_.clear();
  pending_knot_times_.clear();
  next_pending_knot_ = 0;
  augmented_created_frame_ = 0;
  augmented_propagation_steps_ = 0;
  augmented_block_reason_.clear();
}

bool ImuProcess::beginAugmentedFrame(const std::vector<double> &times,
                                     const StatesGroup &prior,
                                     bool prepare_for_lio) {
  if (times.size() < 2) {
    augmented_block_reason_ = "empty/short knot request";
    return false;
  }
  // Without a separate exposure window, the vector is K+1: first K clones and
  // the final exposure_end/base time.
  return beginAugmentedFrame(times, times.front(), times.back(), prior,
                             prepare_for_lio);
}

bool ImuProcess::beginAugmentedFrame(const std::vector<double> &times,
                                     double exposure_start_sec,
                                     double exposure_end_sec,
                                     const StatesGroup &prior,
                                     bool prepare_for_lio,
                                     int capacity_limit) {
  augmented_block_reason_.clear();
  if (!augmented_configured_ || !augmented_) {
    augmented_block_reason_ = "augmented not configured";
    return false;
  }

  // The VIO main may call begin again after the preparing LIO pass, possibly
  // with only [start,end] while LIO used the full adaptive knot vector.  Reuse
  // the completed/partially captured frame unless this is a genuinely new window.
  if (augmented_frame_active_ &&
      std::abs(exposure_end_sec - augmented_exposure_end_) <= kAugmentedTimeEps &&
      std::abs(exposure_start_sec - augmented_exposure_start_) <= kAugmentedTimeEps) {
    if (prepare_for_lio && !augmented_prepared_for_lio_ &&
        augmented_created_frame_ == 0 && augmented_propagation_steps_ == 0) {
      augmented_prepared_for_lio_ = true;
    }
    return true;
  }
  if (augmented_frame_active_) abortAugmentedFrame("replaced by a new knot request");

  augmented_created_frame_ = 0;
  augmented_propagation_steps_ = 0;
  augmented_lio_base_only_ = 0;
  augmented_final_base_cov_.resize(0, 0);
  augmented_clone_times_.clear();
  augmented_ready_for_vio_ = false;
  augmented_prepared_for_lio_ = prepare_for_lio;
  next_pending_knot_ = 0;

  // With an explicit exposure end, callers may supply either K clone times
  // (main mapper convention) or K+1 times whose last entry is that same end.
  std::vector<double> clone_times = times;
  if (!clone_times.empty() &&
      std::abs(clone_times.back() - exposure_end_sec) <= kAugmentedTimeEps) {
    clone_times.pop_back();
  }
  const int clone_count = static_cast<int>(clone_times.size());
  const int allowed_clones = capacity_limit > 0
      ? std::min(capacity_limit, paper_ports::fl2::kHardMaxClones)
      : augmented_max_clones_;
  if (clone_count < 1 || clone_count > allowed_clones ||
      clone_count > paper_ports::fl2::kHardMaxClones) {
    augmented_block_reason_ = "invalid knot count/capacity";
    augmented_prepared_for_lio_ = false;
    return false;
  }
  for (size_t i = 0; i < clone_times.size(); ++i) {
    if (!std::isfinite(clone_times[i]) ||
        (i > 0 && !(clone_times[i] > clone_times[i - 1]))) {
      augmented_block_reason_ = "non-monotonic/non-finite knot times";
      augmented_prepared_for_lio_ = false;
      return false;
    }
  }
  if (!std::isfinite(exposure_start_sec) || !std::isfinite(exposure_end_sec) ||
      exposure_end_sec < exposure_start_sec ||
      clone_times.front() > exposure_start_sec + kAugmentedTimeEps ||
      clone_times.back() >= exposure_end_sec) {
    augmented_block_reason_ = "knots do not cover the requested exposure window";
    augmented_prepared_for_lio_ = false;
    return false;
  }
  if (!augmentedPoseFinite(prior)) {
    augmented_block_reason_ = "non-finite prior state";
    augmented_prepared_for_lio_ = false;
    return false;
  }
  if (allowed_clones > augmented_->maxClones() &&
      !augmented_->raiseCloneCapacity(allowed_clones)) {
    augmented_block_reason_ = "could not raise clone capacity";
    augmented_prepared_for_lio_ = false;
    return false;
  }
  if (!augmented_->initialize(prior.cov)) {
    augmented_block_reason_ = augmented_->lastError();
    augmented_prepared_for_lio_ = false;
    return false;
  }

  pending_knot_times_ = clone_times;
  pending_knot_times_.push_back(exposure_end_sec);
  augmented_capture_begin_ = clone_times.front();
  bool has_exposure_anchor = false;
  for (double t : clone_times) {
    if (t >= exposure_start_sec - kAugmentedTimeEps) {
      has_exposure_anchor = true;
      break;
    }
  }
  if (!has_exposure_anchor) {
    augmented_block_reason_ = "no clone at/after exposure start";
    augmented_prepared_for_lio_ = false;
    augmented_frame_active_ = false;
    return false;
  }
  augmented_exposure_start_ = exposure_start_sec;
  augmented_exposure_end_ = exposure_end_sec;
  augmented_frame_active_ = true;
  return true;
}

bool ImuProcess::beginAugmentedFrame(double exposure_start_sec,
                                     double exposure_end_sec,
                                     const StatesGroup &prior,
                                     bool prepare_for_lio) {
  // The two-time convenience request has one clone at the first/start knot;
  // exposure_end is represented by the current 19D base.
  return beginAugmentedFrame(
      std::vector<double>{exposure_start_sec, exposure_end_sec}, prior,
      prepare_for_lio);
}

bool ImuProcess::prepareAugmentedForLio(const std::vector<double> &times,
                                        const StatesGroup &prior) {
  return beginAugmentedFrame(times, prior, true);
}

bool ImuProcess::prepareAugmentedForLio(double exposure_start_sec,
                                         double exposure_end_sec,
                                         const StatesGroup &prior) {
  return beginAugmentedFrame(exposure_start_sec, exposure_end_sec, prior, true);
}

bool ImuProcess::prepareAugmentedForVio(double exposure_start_sec,
                                         double exposure_end_sec,
                                         const StatesGroup &prior) {
  return beginAugmentedFrame(exposure_start_sec, exposure_end_sec, prior, false);
}

bool ImuProcess::augmentedTimeInWindow(double t_sec) const {
  return augmented_frame_active_ && std::isfinite(t_sec) &&
         t_sec >= augmented_capture_begin_ - kAugmentedTimeEps &&
         t_sec <= augmented_exposure_end_ + kAugmentedTimeEps;
}

bool ImuProcess::shouldCaptureAnchor(double head_sec, double tail_sec,
                                     double prop_beg_sec) const {
  if (!augmented_frame_active_ || next_pending_knot_ < 0 ||
      next_pending_knot_ + 1 >= static_cast<int>(pending_knot_times_.size())) {
    return false;
  }
  if (!std::isfinite(head_sec) || !std::isfinite(tail_sec) ||
      !std::isfinite(prop_beg_sec) || tail_sec <= head_sec) {
    return false;
  }
  const double left = std::max(head_sec, prop_beg_sec);
  const double t = pending_knot_times_[next_pending_knot_];
  return t >= left - kAugmentedTimeEps && t <= tail_sec + kAugmentedTimeEps;
}

bool ImuProcess::augmentKnotAtTime(double t_sec, int knot_index,
                                   const StatesGroup &current) {
  if (!augmented_frame_active_ || !augmented_) return false;
  const int expected = next_pending_knot_;
  const int clone_total = static_cast<int>(pending_knot_times_.size()) - 1;
  if (knot_index != expected || knot_index < 0 || knot_index >= clone_total ||
      !std::isfinite(t_sec) || !augmentedPoseFinite(current)) {
    abortAugmentedFrame("invalid or out-of-order knot capture");
    return false;
  }
  if (std::abs(t_sec - pending_knot_times_[knot_index]) > kAugmentedTimeEps) {
    abortAugmentedFrame("captured knot time differs from request");
    return false;
  }
  if (!augmentedTimeInWindow(t_sec) ||
      (knot_index > 0 && t_sec <= augmented_clone_times_.back())) {
    abortAugmentedFrame("clone outside ordered exposure window");
    return false;
  }

  paper_ports::fl2::PoseClone clone;
  clone.t_sec = t_sec;
  clone.knot_index = knot_index;
  clone.R_wi = current.rot_end;
  clone.p_wi = current.pos_end;
  clone.prior_R_wi = current.rot_end;
  clone.prior_p_wi = current.pos_end;
  clone.valid = true;
  if (!augmented_->appendClone(clone, current.cov)) {
    abortAugmentedFrame(augmented_->lastError());
    return false;
  }
  augmented_clone_times_.push_back(t_sec);
  ++next_pending_knot_;
  ++augmented_created_frame_;
  return true;
}

bool ImuProcess::finalizeAugmentedPropagation(double prop_end_sec) {
  if (!augmented_frame_active_ || !augmented_) {
    if (augmented_block_reason_.empty()) {
      augmented_block_reason_ = "no active augmented frame";
    }
    return false;
  }
  const int clone_total = static_cast<int>(pending_knot_times_.size()) - 1;
  bool valid = std::isfinite(prop_end_sec) &&
               std::abs(prop_end_sec - augmented_exposure_end_) <= kAugmentedTimeEps;
  if (!valid) augmented_block_reason_ = "propagation does not end at exposure_end";
  if (valid && next_pending_knot_ != clone_total) {
    augmented_block_reason_ = "missing IMU coverage for one or more knots";
    valid = false;
  }
  if (valid && augmented_->cloneCount() != clone_total) {
    augmented_block_reason_ = "clone count does not match requested knots";
    valid = false;
  }
  if (valid && static_cast<int>(augmented_clone_times_.size()) != clone_total) {
    augmented_block_reason_ = "actual clone time sequence is incomplete";
    valid = false;
  }
  if (valid && !augmented_->P().allFinite()) {
    augmented_block_reason_ = "non-finite augmented covariance";
    valid = false;
  }
  if (valid) {
    if (clone_total > 0 &&
        augmented_clone_times_.front() >
            augmented_exposure_start_ + kAugmentedTimeEps) {
      augmented_block_reason_ = "first clone is after exposure_start";
      valid = false;
    }
    for (int i = 0; i < clone_total; ++i) {
      const auto &c = augmented_->clone(i);
      if (!c.valid || c.knot_index != i ||
          !std::isfinite(c.t_sec) ||
          std::abs(c.t_sec - augmented_clone_times_[i]) > kAugmentedTimeEps ||
          (i > 0 && !(c.t_sec > augmented_clone_times_[i - 1])) ||
          !(c.t_sec < augmented_exposure_end_)) {
        augmented_block_reason_ = "invalid actual clone ordering/index/time";
        valid = false;
        break;
      }
    }
  }
  if (!valid) {
    abortAugmentedFrame(augmented_block_reason_);
    return false;
  }
  augmented_ready_for_vio_ = true;
  return true;
}

bool ImuProcess::applyBaseOnlyLioCovariance(const Eigen::MatrixXd &A) {
  if (!augmented_frame_active_ || !augmented_ || augmented_->cloneCount() == 0) {
    return false;
  }
  if (A.rows() != DIM_STATE || A.cols() != DIM_STATE || !A.allFinite()) {
    abortAugmentedFrame("invalid base-only LIO transition");
    return false;
  }
  const int n = augmented_->dim();
  const int c = n - DIM_STATE;
  const Eigen::MatrixXd old_P = augmented_->P();
  if (old_P.rows() != n || old_P.cols() != n || !old_P.allFinite()) {
    abortAugmentedFrame("invalid P before base-only LIO update");
    return false;
  }
  Eigen::MatrixXd P_new = old_P;
  P_new.topLeftCorner(DIM_STATE, DIM_STATE) =
      A * old_P.topLeftCorner(DIM_STATE, DIM_STATE) * A.transpose();
  if (c > 0) {
    P_new.topRightCorner(DIM_STATE, c) = A * old_P.topRightCorner(DIM_STATE, c);
    P_new.bottomLeftCorner(c, DIM_STATE) =
        P_new.topRightCorner(DIM_STATE, c).transpose();
  }
  if (!P_new.allFinite() ||
      (P_new - P_new.transpose()).norm() >
          1e-8 * std::max(1.0, P_new.norm())) {
    abortAugmentedFrame("non-finite/asymmetric base-only LIO covariance");
    return false;
  }
  augmented_->setP(0.5 * (P_new + P_new.transpose()));
  augmented_final_base_cov_ = P_new.topLeftCorner(DIM_STATE, DIM_STATE);
  ++augmented_lio_base_only_;
  augmented_block_reason_.clear();
  return true;
}

bool ImuProcess::setAugmentedJointCovariance(const Eigen::MatrixXd &P) {
  if ((!augmented_frame_active_ && !augmented_ready_for_vio_) || !augmented_)
    return false;
  if (P.rows() != augmented_->dim() || P.cols() != augmented_->dim() ||
      !P.allFinite()) {
    abortAugmentedFrame("invalid joint LIO covariance");
    return false;
  }
  augmented_->setP(P);
  augmented_final_base_cov_ = P.topLeftCorner(DIM_STATE, DIM_STATE);
  augmented_block_reason_.clear();
  return true;
}

std::vector<double> ImuProcess::augmentedTrajectoryTimes() const {
  std::vector<double> times = augmented_clone_times_;
  if (augmented_frame_active_ || augmented_ready_for_vio_) {
    times.push_back(augmented_exposure_end_);
  }
  return times;
}

void ImuProcess::finishAugmentedFrame(StatesGroup *state) {
  if (!augmented_ready_for_vio_) {
    if (augmented_frame_active_) {
      abortAugmentedFrame("finish called before augmented VIO was ready");
    }
    return;
  }
  if (state && augmented_ && augmented_->cloneCount() > 0) {
    const Eigen::MatrixXd base_P = augmented_->marginalizeAll();
    if (base_P.rows() == DIM_STATE && base_P.cols() == DIM_STATE &&
        base_P.allFinite()) {
      state->cov = base_P;
    } else {
      augmented_block_reason_ = "invalid covariance at marginalization";
    }
  }
  if (augmented_) augmented_->reset();
  pending_knot_times_.clear();
  augmented_clone_times_.clear();
  augmented_final_base_cov_.resize(0, 0);
  next_pending_knot_ = 0;
  augmented_frame_active_ = false;
  augmented_prepared_for_lio_ = false;
  augmented_ready_for_vio_ = false;
}

void ImuProcess::abortAugmentedFrame(const std::string &reason) {
  if (!reason.empty()) augmented_block_reason_ = reason;
  if (augmented_) augmented_->reset();
  pending_knot_times_.clear();
  augmented_clone_times_.clear();
  augmented_final_base_cov_.resize(0, 0);
  next_pending_knot_ = 0;
  augmented_frame_active_ = false;
  augmented_prepared_for_lio_ = false;
  augmented_ready_for_vio_ = false;
}

void ImuProcess::Reset()
{
  abortAugmentedFrame("IMU reset");
  RCLCPP_WARN(rclcpp::get_logger(""), "Reset ImuProcess");
  mean_acc = V3D(0, 0, -1.0);
  mean_gyr = V3D(0, 0, 0);
  angvel_last = Zero3d;
  imu_need_init = true;
  init_iter_num = 1;
  IMUpose.clear();
  last_imu.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
  last_prop_end_time = std::numeric_limits<double>::quiet_NaN();
  time_last_scan = std::numeric_limits<double>::quiet_NaN();
}

void ImuProcess::disable_imu()
{
  cout << "IMU Disabled !!!!!" << endl;
  imu_en = false;
  imu_need_init = false;
}

void ImuProcess::disable_gravity_est()
{
  cout << "Online Gravity Estimation Disabled !!!!!" << endl;
  gravity_est_en = false;
}

void ImuProcess::disable_bias_est()
{
  cout << "Bias Estimation Disabled !!!!!" << endl;
  ba_bg_est_en = false;
}

void ImuProcess::disable_exposure_est()
{
  cout << "Online Time Offset Estimation Disabled !!!!!" << endl;
  exposure_estimate_en = false;
}

void ImuProcess::set_extrinsic(const MD(4, 4) & T)
{
  Lid_offset_to_IMU = T.block<3, 1>(0, 3);
  Lid_rot_to_IMU = T.block<3, 3>(0, 0);
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lid_offset_to_IMU = transl;
  Lid_rot_to_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lid_offset_to_IMU = transl;
  Lid_rot_to_IMU = rot;
}

void ImuProcess::set_gyr_cov_scale(const V3D &scaler) { cov_gyr = scaler; }

void ImuProcess::set_acc_cov_scale(const V3D &scaler) { cov_acc = scaler; }

void ImuProcess::set_gyr_bias_cov(const V3D &b_g) { cov_bias_gyr = b_g; }

void ImuProcess::set_inv_expo_cov(const double &inv_expo) { cov_inv_expo = inv_expo; }

void ImuProcess::set_acc_bias_cov(const V3D &b_a) { cov_bias_acc = b_a; }

void ImuProcess::set_imu_init_frame_num(const int &num) { MAX_INI_COUNT = num; }

void ImuProcess::IMU_init(const MeasureGroup &meas, StatesGroup &state_inout, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  RCLCPP_INFO(rclcpp::get_logger(""),"IMU Initializing: %.1f %%", double(N) / MAX_INI_COUNT * 100);
  V3D cur_acc, cur_gyr;

  if (b_first_frame)
  {
    Reset();
    N = 1;
    b_first_frame = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    // first_lidar_time = meas.lidar_frame_beg_time;
    // cout<<"init acc norm: "<<mean_acc.norm()<<endl;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc += (cur_acc - mean_acc) / N;
    mean_gyr += (cur_gyr - mean_gyr) / N;

    // cov_acc = cov_acc * (N - 1.0) / N + (cur_acc -
    // mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N); cov_gyr
    // = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr -
    // mean_gyr) * (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N++;
  }
  IMU_mean_acc_norm = mean_acc.norm();
  state_inout.gravity = -mean_acc / mean_acc.norm() * G_m_s2;
  state_inout.rot_end = Eye3d; // Exp(mean_acc.cross(V3D(0, 0, -1 / scale_gravity)));
  state_inout.bias_g = Zero3d; // mean_gyr;

  last_imu = meas.imu.back();
}

bool ImuProcess::propagateAugmentedImu(
    const deque<sensor_msgs::msg::Imu::ConstSharedPtr> &imu_samples,
    double prop_beg_time, double prop_end_time, const StatesGroup &prior)
{
  if (!augmented_frame_active_ || !augmented_) {
    augmented_block_reason_ = "no active augmented frame";
    return false;
  }
  const int clone_total = static_cast<int>(pending_knot_times_.size()) - 1;
  if (clone_total <= 0 || next_pending_knot_ < 0 ||
      next_pending_knot_ > clone_total ||
      !std::isfinite(prop_beg_time) || !std::isfinite(prop_end_time) ||
      prop_beg_time > prop_end_time + kAugmentedTimeEps ||
      std::abs(prop_end_time - augmented_exposure_end_) > kAugmentedTimeEps) {
    abortAugmentedFrame("invalid augmented propagation interval");
    return false;
  }

  // A preparing LIO pass has already integrated to t_end.  The following VIO
  // pass is zero-length in the existing LIVO synchronization schedule.
  if (augmented_ready_for_vio_ && next_pending_knot_ == clone_total) {
    if (std::abs(prop_beg_time - augmented_exposure_end_) > kAugmentedTimeEps ||
        std::abs(prop_end_time - augmented_exposure_end_) > kAugmentedTimeEps) {
      abortAugmentedFrame("stale augmented frame at a later propagation time");
      return false;
    }
    return true;
  }

  StatesGroup work = prior;
  if (!augmentedPoseFinite(work)) {
    abortAugmentedFrame("non-finite augmented prior");
    return false;
  }

  auto fail = [this](const std::string &reason) {
    abortAugmentedFrame(reason);
    return false;
  };

  // Integrate one exact subinterval.  Existing clones are propagated once for
  // this substep; a newly appended clone starts with the current base P.
  auto advance = [&](double dt, const V3D &angvel_avr,
                     const V3D &acc_avr) -> bool {
    if (!std::isfinite(dt) || dt <= 0.0 || !augmentedPoseFinite(work)) {
      return fail("dt<=0 or non-finite state in augmented integration");
    }

    M3D acc_avr_skew;
    const M3D Exp_f = Exp(angvel_avr, dt);
    acc_avr_skew << SKEW_SYM_MATRX(acc_avr);

    MD(DIM_STATE, DIM_STATE) F_x;
    MD(DIM_STATE, DIM_STATE) cov_w;
    F_x.setIdentity();
    cov_w.setZero();
    F_x.block<3, 3>(0, 0) = Exp(angvel_avr, -dt);
    if (ba_bg_est_en) F_x.block<3, 3>(0, 10) = -Eye3d * dt;
    F_x.block<3, 3>(3, 7) = Eye3d * dt;
    F_x.block<3, 3>(7, 0) = -work.rot_end * acc_avr_skew * dt;
    if (ba_bg_est_en) F_x.block<3, 3>(7, 13) = -work.rot_end * dt;
    if (gravity_est_en) F_x.block<3, 3>(7, 16) = Eye3d * dt;
    if (exposure_estimate_en) cov_w(6, 6) = cov_inv_expo * dt * dt;
    cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr * dt * dt;
    cov_w.block<3, 3>(7, 7) =
        work.rot_end * cov_acc.asDiagonal() * work.rot_end.transpose() * dt * dt;
    cov_w.block<3, 3>(10, 10).diagonal() = cov_bias_gyr * dt * dt;
    cov_w.block<3, 3>(13, 13).diagonal() = cov_bias_acc * dt * dt;
    if (!F_x.allFinite() || !cov_w.allFinite()) {
      return fail("non-finite F/Q in augmented integration");
    }

    work.cov = F_x * work.cov * F_x.transpose() + cov_w;
    if (!work.cov.allFinite()) return fail("base covariance propagation failed");
    if (augmented_->cloneCount() > 0) {
      if (!augmented_->propagate(F_x, cov_w)) {
        return fail("augmented covariance propagation failed: " +
                    augmented_->lastError());
      }
      const Eigen::MatrixXd &P = augmented_->P();
      if (P.rows() != augmented_->dim() || P.cols() != augmented_->dim() ||
          !P.allFinite()) {
        return fail("invalid augmented P after propagation");
      }
      work.cov = P.topLeftCorner(DIM_STATE, DIM_STATE);
    } else if (!augmented_->setBaseCovariance(work.cov)) {
      return fail("could not initialize augmented base covariance");
    }

    work.rot_end = work.rot_end * Exp_f;
    const V3D acc_imu = work.rot_end * acc_avr + work.gravity;
    work.pos_end = work.pos_end + work.vel_end * dt + 0.5 * acc_imu * dt * dt;
    work.vel_end = work.vel_end + acc_imu * dt;
    if (!augmentedPoseFinite(work)) {
      return fail("non-finite nominal after augmented integration");
    }
    ++augmented_propagation_steps_;
    return true;
  };

  auto capture = [&](double actual_t, int knot_index) -> bool {
    // work.cov is exactly the current augmented base block after advance().
    if (!augmentKnotAtTime(actual_t, knot_index, work)) return false;
    return true;
  };

  double t = prop_beg_time;
  // An optional requested anchor slightly before the first available forward
  // state is snapped to prop_beg only if that state still covers exposure
  // start.  The actual timestamp is exposed through augmentedKnotTimes().
  if (next_pending_knot_ == 0 && clone_total > 0 &&
      pending_knot_times_[0] < t - kAugmentedTimeEps) {
    if (t > augmented_exposure_start_ + kAugmentedTimeEps) {
      return fail("first anchor is after exposure_start and IMU coverage is late");
    }
    pending_knot_times_[0] = t;
  }
  while (next_pending_knot_ < clone_total &&
         pending_knot_times_[next_pending_knot_] <= t + kAugmentedTimeEps) {
    const int index = next_pending_knot_;
    if (pending_knot_times_[index] < t - kAugmentedTimeEps) {
      return fail("knot predates available IMU propagation start");
    }
    if (!capture(t, index)) return false;
  }

  if (prop_end_time <= t + kAugmentedTimeEps) {
    if (next_pending_knot_ != clone_total) {
      return fail("missing IMU coverage for exposure knots");
    }
    return true;
  }

  bool reached_end = false;
  for (int i = 0; i + 1 < static_cast<int>(imu_samples.size()); ++i) {
    const auto &head = imu_samples[i];
    const auto &tail = imu_samples[i + 1];
    if (!head || !tail) return fail("null IMU sample in augmented propagation");
    const double head_t = stamp2Sec(head->header.stamp);
    const double tail_t = stamp2Sec(tail->header.stamp);
    if (!std::isfinite(head_t) || !std::isfinite(tail_t) ||
        tail_t <= prop_beg_time) {
      continue;
    }

    // Match the original integrator's interval selection and its special first
    // interval, while using exact knot subdivisions inside that same interval.
    const bool head_before_beg = head_t < prop_beg_time;
    const double t0 = head_before_beg ? prop_beg_time : head_t;
    // Through the last real IMU sample, use the same averaged interval as the
    // original ESKF.  A <=20 ms tail may use that last interval's average to
    // reach the image exposure end; no constant-velocity pose extrapolation.
    const bool last_real_interval = (i + 2 >= static_cast<int>(imu_samples.size()));
    const double end_limit = (last_real_interval && prop_end_time > tail_t &&
                              prop_end_time - tail_t <= 0.020)
        ? prop_end_time
        : tail_t;
    const double t1 = std::min(end_limit, prop_end_time);
    if (t0 > t + kAugmentedTimeEps) {
      return fail("gap before IMU coverage");
    }
    if (t0 < t - kAugmentedTimeEps) {
      return fail("non-contiguous IMU interval");
    }
    if (t1 <= t0 || !std::isfinite(t1)) {
      return fail("dt<=0 or non-finite IMU interval");
    }
    if (t1 > prop_end_time + kAugmentedTimeEps) {
      return fail("IMU propagation exceeds exposure_end");
    }

    V3D angvel_avr;
    V3D acc_avr;
    angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
        0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
        0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
    acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
        0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
        0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);
    angvel_avr -= work.bias_g;
    const double acc_norm = mean_acc.norm();
    if (!std::isfinite(acc_norm) || acc_norm <= 1e-12) {
      return fail("invalid initialized mean acceleration norm");
    }
    acc_avr = acc_avr * G_m_s2 / acc_norm - work.bias_a;
    if (!angvel_avr.allFinite() || !acc_avr.allFinite()) {
      return fail("non-finite IMU average");
    }

    // Knots strictly inside this original IMU interval split the integration.
    // A knot at the current cursor is captured without a zero-dt step.
    while (next_pending_knot_ < clone_total) {
      const int index = next_pending_knot_;
      const double requested_t = pending_knot_times_[index];
      if (requested_t > t1 + kAugmentedTimeEps) break;
      if (requested_t < t - kAugmentedTimeEps) {
        return fail("missed requested knot time");
      }
      if (requested_t <= t + kAugmentedTimeEps) {
        if (!capture(t, index)) return false;
        continue;
      }
      const double knot_t = std::min(requested_t, t1);
      const double dt = knot_t - t;
      if (dt <= 0.0) {
        if (!capture(t, index)) return false;
        continue;
      }
      if (!advance(dt, angvel_avr, acc_avr)) return false;
      t = knot_t;
      if (!capture(t, index)) return false;
    }

    if (t1 > t + kAugmentedTimeEps) {
      if (!advance(t1 - t, angvel_avr, acc_avr)) return false;
      t = t1;
    } else if (t1 < t - kAugmentedTimeEps) {
      return fail("knot subdivision overshot IMU interval");
    } else {
      t = t1;
    }

    if (std::abs(t - prop_end_time) <= kAugmentedTimeEps) {
      t = prop_end_time;
      reached_end = true;
      break;
    }
  }

  if (!reached_end && std::abs(t - prop_end_time) > kAugmentedTimeEps) {
    return fail("insufficient real IMU coverage to exposure_end");
  }
  if (next_pending_knot_ != clone_total) {
    return fail("missing IMU coverage for one or more knots");
  }
  return true;
}

bool ImuProcess::propagateAugmentedVio(const MeasureGroup &meas,
                                       double prop_beg_time,
                                       double prop_end_time,
                                       StatesGroup *state,
                                       std::string *error)
{
  if (error) error->clear();
  if (!state) {
    if (error) *error = "null state";
    return false;
  }
  if (!augmented_frame_active_) {
    if (error) *error = augmented_block_reason_.empty()
                             ? "no active augmented frame"
                             : augmented_block_reason_;
    return false;
  }

  // Explicit sidecar-only entry for callers that run the original 19D forward
  // propagation themselves.  The supplied state is the pre-propagation prior;
  // it is never modified here, so a failed replay cannot corrupt the 19D path.
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> samples = meas.imu;
  if (last_imu) samples.push_front(last_imu);
  const bool ok = propagateAugmentedImu(samples, prop_beg_time, prop_end_time,
                                        *state) &&
                  finalizeAugmentedPropagation(prop_end_time);
  if (!ok && error) *error = augmented_block_reason_;
  return ok;
}

void ImuProcess::Forward_without_imu(LidarMeasureGroup &meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out)
{
  pcl_out = *(meas.lidar);
  /*** sort point clouds by offset time ***/
  const double &pcl_beg_time = meas.lidar_frame_beg_time;
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  const double &pcl_end_time = pcl_beg_time + pcl_out.points.back().curvature / double(1000);
  meas.last_lio_update_time = pcl_end_time;
  const double &pcl_end_offset_time = pcl_out.points.back().curvature / double(1000);

  MD(DIM_STATE, DIM_STATE) F_x, cov_w;
  double dt = 0;

  if (b_first_frame)
  {
    dt = 0.1;
    b_first_frame = false;
  }
  else { dt = pcl_beg_time - time_last_scan; }

  time_last_scan = pcl_beg_time;
  // for (size_t i = 0; i < pcl_out->points.size(); i++) {
  //   if (dt < pcl_out->points[i].curvature) {
  //     dt = pcl_out->points[i].curvature;
  //   }
  // }
  // dt = dt / (double)1000;
  // std::cout << "dt:" << dt << std::endl;
  // double dt = pcl_out->points.back().curvature / double(1000);

  /* covariance propagation */
  // M3D acc_avr_skew;
  M3D Exp_f = Exp(state_inout.bias_g, dt);

  F_x.setIdentity();
  cov_w.setZero();

  F_x.block<3, 3>(0, 0) = Exp(state_inout.bias_g, -dt);
  F_x.block<3, 3>(0, 10) = Eye3d * dt;
  F_x.block<3, 3>(3, 7) = Eye3d * dt;
  // F_x.block<3, 3>(6, 0)  = - R_imu * acc_avr_skew * dt;
  // F_x.block<3, 3>(6, 12) = - R_imu * dt;
  // F_x.block<3, 3>(6, 15) = Eye3d * dt;

  cov_w.block<3, 3>(10, 10).diagonal() = cov_gyr * dt * dt; // for omega in constant model
  cov_w.block<3, 3>(7, 7).diagonal() = cov_acc * dt * dt; // for velocity in constant model
  // cov_w.block<3, 3>(6, 6) =
  //     R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
  // cov_w.block<3, 3>(9, 9).diagonal() =
  //     cov_bias_gyr * dt * dt; // bias gyro covariance
  // cov_w.block<3, 3>(12, 12).diagonal() =
  //     cov_bias_acc * dt * dt; // bias acc covariance

  // std::cout << "before propagete:" << state_inout.cov.diagonal().transpose()
  //           << std::endl;
  state_inout.cov = F_x * state_inout.cov * F_x.transpose() + cov_w;
  // std::cout << "cov_w:" << cov_w.diagonal().transpose() << std::endl;
  // std::cout << "after propagete:" << state_inout.cov.diagonal().transpose()
  //           << std::endl;
  state_inout.rot_end = state_inout.rot_end * Exp_f;
  state_inout.pos_end = state_inout.pos_end + state_inout.vel_end * dt;

  if (lidar_type != L515)
  {
    auto it_pcl = pcl_out.points.end() - 1;
    double dt_j = 0.0;
    for(; it_pcl != pcl_out.points.begin(); it_pcl--)
    {
        dt_j= pcl_end_offset_time - it_pcl->curvature/double(1000);
        M3D R_jk(Exp(state_inout.bias_g, - dt_j));
        V3D P_j(it_pcl->x, it_pcl->y, it_pcl->z);
        // Using rotation and translation to un-distort points
        V3D p_jk;
        p_jk = - state_inout.rot_end.transpose() * state_inout.vel_end * dt_j;
  
        V3D P_compensate =  R_jk * P_j + p_jk;
  
        /// save Undistorted points and their rotation
        it_pcl->x = P_compensate(0);
        it_pcl->y = P_compensate(1);
        it_pcl->z = P_compensate(2);
    }
  }
}


void ImuProcess::UndistortPcl(LidarMeasureGroup &lidar_meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out)
{
  double t0 = omp_get_wtime();
  pcl_out.clear();
  /*** add the imu of the last frame-tail to the of current frame-head ***/
  MeasureGroup &meas = lidar_meas.measures.back();
  // cout<<"meas.imu.size: "<<meas.imu.size()<<endl;
  auto v_imu = meas.imu;
  v_imu.push_front(last_imu);
  const double &imu_beg_time = stamp2Sec(v_imu.front()->header.stamp);
  const double &imu_end_time = stamp2Sec(v_imu.back()->header.stamp);
  if (!std::isfinite(last_prop_end_time)) {
    // IMU_init/Reset deliberately leave last_imu at the latest initialization
    // sample.  Start the first real propagation there instead of reading an
    // indeterminate/zero timestamp; subsequent frames use the previous end.
    last_prop_end_time = stamp2Sec(last_imu->header.stamp);
    time_last_scan = last_prop_end_time;
  }
  const double prop_beg_time = last_prop_end_time;
  // printf("[ IMU ] undistort input size: %zu \n", lidar_meas.pcl_proc_cur->points.size());
  // printf("[ IMU ] IMU data sequence size: %zu \n", meas.imu.size());
  // printf("[ IMU ] lidar_scan_index_now: %d \n", lidar_meas.lidar_scan_index_now);

  const bool lio_prepares_augmented =
      lidar_meas.lio_vio_flg == LIO && augmented_frame_active_ &&
      augmented_prepared_for_lio_ && !augmented_ready_for_vio_;
  double prop_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;
  if (lio_prepares_augmented) {
    // The image-synchronized LIO group may have lio_time at the LiDAR scan
    // tail, while RS clones extend to the image exposure end.
    prop_end_time = std::max(prop_end_time, augmented_exposure_end_);
  }

  /*** cut lidar point based on the propagation-start time and required
   * propagation-end time ***/
  // const double pcl_offset_time = (prop_end_time -
  // lidar_meas.lidar_frame_beg_time) * 1000.; // the offset time w.r.t scan
  // start time auto pcl_it = lidar_meas.pcl_proc_cur->points.begin() +
  // lidar_meas.lidar_scan_index_now; auto pcl_it_end =
  // lidar_meas.lidar->points.end(); printf("[ IMU ] pcl_it->curvature: %lf
  // pcl_offset_time: %lf \n", pcl_it->curvature, pcl_offset_time); while
  // (pcl_it != pcl_it_end && pcl_it->curvature <= pcl_offset_time)
  // {
  //   pcl_wait_proc.push_back(*pcl_it);
  //   pcl_it++;
  //   lidar_meas.lidar_scan_index_now++;
  // }

  // cout<<"pcl_out.size(): "<<pcl_out.size()<<endl;
  // cout<<"pcl_offset_time:  "<<pcl_offset_time<<"pcl_it->curvature:
  // "<<pcl_it->curvature<<endl;
  // cout<<"lidar_meas.lidar_scan_index_now:"<<lidar_meas.lidar_scan_index_now<<endl;

  // printf("[ IMU ] last propagation end time: %lf \n", lidar_meas.last_lio_update_time);
  lidar_acquisition_rows_.clear();
  if (lidar_meas.lio_vio_flg == LIO)
  {
    pcl_wait_proc.resize(lidar_meas.pcl_proc_cur->points.size());
    pcl_wait_proc = *(lidar_meas.pcl_proc_cur);
    if (augmented_configured_) {
      lidar_acquisition_rows_.resize(pcl_wait_proc.points.size());
      for (size_t i = 0; i < pcl_wait_proc.points.size(); ++i) {
        const auto &src = pcl_wait_proc.points[i];
        auto &meta = lidar_acquisition_rows_[i];
        meta.p_lidar = V3D(src.x, src.y, src.z);
        meta.p_imu = Lid_rot_to_IMU * meta.p_lidar + Lid_offset_to_IMU;
        meta.t_sec = prop_beg_time + static_cast<double>(src.curvature) / 1000.0;
        meta.row_coupled = false;
      }
      static int rs_time_range_log_count = 0;
      if ((rs_time_range_log_count++ % 100) == 0 &&
          !lidar_acquisition_rows_.empty()) {
        const auto minmax = std::minmax_element(
            lidar_acquisition_rows_.begin(), lidar_acquisition_rows_.end(),
            [](const auto &a, const auto &b) { return a.t_sec < b.t_sec; });
        RCLCPP_INFO(rclcpp::get_logger("rs_lidar_time"),
                    "acquisition span=[%.6f,%.6f] exposure=[%.6f,%.6f] "
                    "early=%.4fms late=%.4fms points=%zu",
                    minmax.first->t_sec, minmax.second->t_sec,
                    augmented_exposure_start_, augmented_exposure_end_,
                    (augmented_exposure_start_ - minmax.first->t_sec) * 1e3,
                    (minmax.second->t_sec - augmented_exposure_end_) * 1e3,
                    lidar_acquisition_rows_.size());
      }
    }
    lidar_meas.lidar_scan_index_now = 0;
    IMUpose.push_back(set_pose6d(0.0, acc_s_last, angvel_last, state_inout.vel_end, state_inout.pos_end, state_inout.rot_end));
  }

  // printf("[ IMU ] pcl_wait_proc size: %zu \n", pcl_wait_proc.points.size());

  // sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  // lidar_meas.debug_show();
  // cout<<"UndistortPcl [ IMU ]: Process lidar from "<<prop_beg_time<<" to
  // "<<prop_end_time<<", " \
  //          <<meas.imu.size()<<" imu msgs from "<<imu_beg_time<<" to
  //          "<<imu_end_time<<endl;
  // cout<<"[ IMU ]: point size: "<<lidar_meas.lidar->points.size()<<endl;

  /*** Initialize IMU pose ***/
  // IMUpose.clear();

  /*** forward propagation at each imu point ***/
  V3D acc_imu(acc_s_last), angvel_avr(angvel_last), acc_avr, vel_imu(state_inout.vel_end), pos_imu(state_inout.pos_end);
  // cout << "[ IMU ] input state: " << state_inout.vel_end.transpose() << " " << state_inout.pos_end.transpose() << endl;
  M3D R_imu(state_inout.rot_end);
  MD(DIM_STATE, DIM_STATE) F_x, cov_w;
  const bool vio_augmented =
      lidar_meas.lio_vio_flg == VIO && augmented_frame_active_ &&
      !augmented_ready_for_vio_;
  const bool run_augmented_integration =
      vio_augmented || lio_prepares_augmented;
  if (lidar_meas.lio_vio_flg == LIO && augmented_frame_active_ &&
      augmented_ready_for_vio_ &&
      std::abs(prop_end_time - augmented_exposure_end_) > kAugmentedTimeEps) {
    abortAugmentedFrame("stale augmented frame before a later LIO propagation");
  } else if (lidar_meas.lio_vio_flg == LIO && augmented_frame_active_ &&
             !augmented_ready_for_vio_ && !augmented_prepared_for_lio_) {
    abortAugmentedFrame("VIO augmented request requires prepareAugmentedForLio");
  }
  // Fixed-size state storage is copied only after an augmented request exists.
  std::unique_ptr<StatesGroup> augmented_propagation_prior;
  if (run_augmented_integration) {
    augmented_propagation_prior = std::make_unique<StatesGroup>(state_inout);
  }
  double dt, dt_all = 0.0;
  double offs_t;
  // double imu_time;
  double tau;
  if (!imu_time_init)
  {
    // imu_time = stamp2Sec(v_imu.front()->header.stamp) - first_lidar_time;
    // tau = 1.0 / (0.25 * sin(2 * CV_PI * 0.5 * imu_time) + 0.75);
    tau = 1.0;
    imu_time_init = true;
  }
  else
  {
    tau = state_inout.inv_expo_time;
    // RCLCPP_ERROR_STREAM(rclcpp::get_logger(""),"tau: %.6f !!!!!!", tau);
  }
  // state_inout.cov(6, 6) = 0.01;
  // RCLCPP_ERROR_STREAM(rclcpp::get_logger(""),"lidar_meas.lio_vio_flg");
  // cout<<"lidar_meas.lio_vio_flg: "<<lidar_meas.lio_vio_flg<<endl;
  switch (lidar_meas.lio_vio_flg)
  {
  case LIO:
  case VIO:
    dt = 0;
    for (int i = 0; i < v_imu.size() - 1; i++)
    {
      auto head = v_imu[i];
      auto tail = v_imu[i + 1];

      if (stamp2Sec(tail->header.stamp) < prop_beg_time) continue;

      angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x), 0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
          0.5 * (head->angular_velocity.z + tail->angular_velocity.z);

      // angvel_avr<<tail->angular_velocity.x, tail->angular_velocity.y,
      // tail->angular_velocity.z;

      acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x), 0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
          0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

      // cout<<"angvel_avr: "<<angvel_avr.transpose()<<endl;
      // cout<<"acc_avr: "<<acc_avr.transpose()<<endl;

      // #ifdef DEBUG_PRINT
      fout_imu << setw(10) << stamp2Sec(head->header.stamp) - first_lidar_time << " " << angvel_avr.transpose() << " " << acc_avr.transpose() << endl;
      // #endif

      // imu_time = stamp2Sec(head->header.stamp) - first_lidar_time;

      angvel_avr -= state_inout.bias_g;
      acc_avr = acc_avr * G_m_s2 / mean_acc.norm() - state_inout.bias_a;

      if (stamp2Sec(head->header.stamp) < prop_beg_time)
      {
        // printf("00 \n");
        dt = stamp2Sec(tail->header.stamp) - last_prop_end_time;
        offs_t = stamp2Sec(tail->header.stamp) - prop_beg_time;
      }
      else if (i != v_imu.size() - 2)
      {
        // printf("11 \n");
        dt = stamp2Sec(tail->header.stamp) - stamp2Sec(head->header.stamp);
        offs_t = stamp2Sec(tail->header.stamp) - prop_beg_time;
      }
      else
      {
        // printf("22 \n");
        dt = prop_end_time - stamp2Sec(head->header.stamp);
        offs_t = prop_end_time - prop_beg_time;
      }

      dt_all += dt;
      // printf("[ LIO Propagation ] dt: %lf \n", dt);

      /* covariance propagation */
      M3D acc_avr_skew;
      M3D Exp_f = Exp(angvel_avr, dt);
      acc_avr_skew << SKEW_SYM_MATRX(acc_avr);

      F_x.setIdentity();
      cov_w.setZero();

      F_x.block<3, 3>(0, 0) = Exp(angvel_avr, -dt);
      if (ba_bg_est_en) F_x.block<3, 3>(0, 10) = -Eye3d * dt;
      // F_x.block<3,3>(3,0)  = R_imu * off_vel_skew * dt;
      F_x.block<3, 3>(3, 7) = Eye3d * dt;
      F_x.block<3, 3>(7, 0) = -R_imu * acc_avr_skew * dt;
      if (ba_bg_est_en) F_x.block<3, 3>(7, 13) = -R_imu * dt;
      if (gravity_est_en) F_x.block<3, 3>(7, 16) = Eye3d * dt;

      // tau = 1.0 / (0.25 * sin(2 * CV_PI * 0.5 * imu_time) + 0.75);
      // F_x(6,6) = 0.25 * 2 * CV_PI * 0.5 * cos(2 * CV_PI * 0.5 * imu_time) * (-tau*tau); F_x(18,18) = 0.00001;
      if (exposure_estimate_en) cov_w(6, 6) = cov_inv_expo * dt * dt;
      cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr * dt * dt;
      cov_w.block<3, 3>(7, 7) = R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
      cov_w.block<3, 3>(10, 10).diagonal() = cov_bias_gyr * dt * dt; // bias gyro covariance
      cov_w.block<3, 3>(13, 13).diagonal() = cov_bias_acc * dt * dt; // bias acc covariance

      state_inout.cov = F_x * state_inout.cov * F_x.transpose() + cov_w;
      // state_inout.cov.block<18,18>(0,0) = F_x.block<18,18>(0,0) *
      // state_inout.cov.block<18,18>(0,0) * F_x.block<18,18>(0,0).transpose() +
      // cov_w.block<18,18>(0,0);

      // tau = tau + 0.25 * 2 * CV_PI * 0.5 * cos(2 * CV_PI * 0.5 * imu_time) *
      // (-tau*tau) * dt;

      // tau = 1.0 / (0.25 * sin(2 * CV_PI * 0.5 * imu_time) + 0.75);

      /* propogation of IMU attitude */
      R_imu = R_imu * Exp_f;

      /* Specific acceleration (global frame) of IMU */
      acc_imu = R_imu * acc_avr + state_inout.gravity;

      /* propogation of IMU */
      pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;

      /* velocity of IMU */
      vel_imu = vel_imu + acc_imu * dt;

      /* save the poses at each IMU measurements */
      angvel_last = angvel_avr;
      acc_s_last = acc_imu;

      // cout<<setw(20)<<"offset_t: "<<offs_t<<"stamp2Sec(tail->header.stamp):
      // "<<stamp2Sec(tail->header.stamp)<<endl; printf("[ LIO Propagation ]
      // offs_t: %lf \n", offs_t);
      IMUpose.push_back(set_pose6d(offs_t, acc_imu, angvel_avr, vel_imu, pos_imu, R_imu));
    }

    // unbiased_gyr = V3D(IMUpose.back().gyr[0], IMUpose.back().gyr[1], IMUpose.back().gyr[2]);
    // cout<<"prop end - start: "<<prop_end_time - prop_beg_time<<" dt_all: "<<dt_all<<endl;
    lidar_meas.last_lio_update_time = prop_end_time;
    // dt = prop_end_time - imu_end_time;
    // printf("[ LIO Propagation ] dt: %lf \n", dt);
    break;
  }

  state_inout.vel_end = vel_imu;
  state_inout.rot_end = R_imu;
  state_inout.pos_end = pos_imu;
  state_inout.inv_expo_time = tau;

  if (run_augmented_integration && augmented_propagation_prior) {
    const bool augmented_ok =
        propagateAugmentedImu(v_imu, prop_beg_time, prop_end_time,
                              *augmented_propagation_prior) &&
        finalizeAugmentedPropagation(prop_end_time);
    if (augmented_ok) {
      const Eigen::MatrixXd base_P =
          augmented_->P().topLeftCorner(DIM_STATE, DIM_STATE);
      if (base_P.allFinite()) {
        state_inout.cov = base_P;
      } else {
        abortAugmentedFrame("non-finite augmented base covariance");
      }
    } else {
      // The original 19D integration above is authoritative on failure.
      // propagateAugmentedImu only mutated its private work state/sidecar.
      augmented_propagation_prior.reset();
    }
  } else if (lidar_meas.lio_vio_flg == VIO && augmented_frame_active_ &&
             augmented_ready_for_vio_) {
    // The preparing LIO already propagated to this same t_end and may have
    // updated the 19D base covariance in its base-only/joint LIO update.
    if (std::abs(prop_beg_time - augmented_exposure_end_) > kAugmentedTimeEps ||
        std::abs(prop_end_time - augmented_exposure_end_) > kAugmentedTimeEps) {
      abortAugmentedFrame("VIO propagation is not the expected zero-length interval");
    } else if (augmented_ && augmented_->cloneCount() > 0) {
      if (augmented_final_base_cov_.rows() == DIM_STATE &&
          augmented_final_base_cov_.cols() == DIM_STATE &&
          augmented_final_base_cov_.allFinite()) {
        // A LIO bridge/joint-P call already propagated the observation through
        // the augmented covariance.  Use that exact base block.
        state_inout.cov = augmented_final_base_cov_;
      }
      // If an external joint LIO caller already updated P, it also owns the
      // current state.cov.  Otherwise preserve the original 19D post-LIO cov
      // and the IMU-propagated clones; no cross-block is synthesized here.
    }
  }

  /*** calculated the pos and attitude prediction at the frame-end ***/
  // if (imu_end_time>prop_beg_time)
  // {
  //   double note = prop_end_time > imu_end_time ? 1.0 : -1.0;
  //   dt = note * (prop_end_time - imu_end_time);
  //   state_inout.vel_end = vel_imu + note * acc_imu * dt;
  //   state_inout.rot_end = R_imu * Exp(V3D(note * angvel_avr), dt);
  //   state_inout.pos_end = pos_imu + note * vel_imu * dt + note * 0.5 *
  //   acc_imu * dt * dt;
  // }
  // else
  // {
  //   double note = prop_end_time > prop_beg_time ? 1.0 : -1.0;
  //   dt = note * (prop_end_time - prop_beg_time);
  //   state_inout.vel_end = vel_imu + note * acc_imu * dt;
  //   state_inout.rot_end = R_imu * Exp(V3D(note * angvel_avr), dt);
  //   state_inout.pos_end = pos_imu + note * vel_imu * dt + note * 0.5 *
  //   acc_imu * dt * dt;
  // }

  // cout<<"[ Propagation ] output state: "<<state_inout.vel_end.transpose() <<
  // state_inout.pos_end.transpose()<<endl;

  last_imu = v_imu.back();
  last_prop_end_time = prop_end_time;

  double t1 = omp_get_wtime();

  // auto pos_liD_e = state_inout.pos_end + state_inout.rot_end *
  // Lid_offset_to_IMU; auto R_liD_e   = state_inout.rot_end * Lidar_R_to_IMU;

  // cout<<"[ IMU ]: vel "<<state_inout.vel_end.transpose()<<" pos
  // "<<state_inout.pos_end.transpose()<<"
  // ba"<<state_inout.bias_a.transpose()<<" bg
  // "<<state_inout.bias_g.transpose()<<endl; cout<<"propagated cov:
  // "<<state_inout.cov.diagonal().transpose()<<endl;

  //   cout<<"UndistortPcl Time:";
  //   for (auto it = IMUpose.begin(); it != IMUpose.end(); ++it) {
  //     cout<<it->offset_time<<" ";
  //   }
  //   cout<<endl<<"UndistortPcl size:"<<IMUpose.size()<<endl;
  //   cout<<"Undistorted pcl_out.size: "<<pcl_out.size()
  //          <<"lidar_meas.size: "<<lidar_meas.lidar->points.size()<<endl;
  if (pcl_wait_proc.points.size() < 1) return;

  /*** undistort each lidar point (backward propagation), ONLY working for LIO
   * update ***/
  if (lidar_meas.lio_vio_flg == LIO)
  {
    auto it_pcl = pcl_wait_proc.points.end() - 1;
    M3D extR_Ri(Lid_rot_to_IMU.transpose() * state_inout.rot_end.transpose());
    V3D exrR_extT(Lid_rot_to_IMU.transpose() * Lid_offset_to_IMU);
    for (auto it_kp = IMUpose.end() - 1; it_kp != IMUpose.begin(); it_kp--)
    {
      auto head = it_kp - 1;
      auto tail = it_kp;
      R_imu << MAT_FROM_ARRAY(head->rot);
      acc_imu << VEC_FROM_ARRAY(head->acc);
      // cout<<"head imu acc: "<<acc_imu.transpose()<<endl;
      vel_imu << VEC_FROM_ARRAY(head->vel);
      pos_imu << VEC_FROM_ARRAY(head->pos);
      angvel_avr << VEC_FROM_ARRAY(head->gyr);

      // printf("head->offset_time: %lf \n", head->offset_time);
      // printf("it_pcl->curvature: %lf pt dt: %lf \n", it_pcl->curvature,
      // it_pcl->curvature / double(1000) - head->offset_time);

      for (; it_pcl->curvature / double(1000) > head->offset_time; it_pcl--)
      {
        dt = it_pcl->curvature / double(1000) - head->offset_time;

        /* Transform to the 'end' frame */
        M3D R_i(R_imu * Exp(angvel_avr, dt));
        V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - state_inout.pos_end);

        V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
        // V3D P_compensate = Lid_rot_to_IMU.transpose() *
        // (state_inout.rot_end.transpose() * (R_i * (Lid_rot_to_IMU * P_i +
        // Lid_offset_to_IMU) + T_ei) - Lid_offset_to_IMU);
        V3D P_compensate = (extR_Ri * (R_i * (Lid_rot_to_IMU * P_i + Lid_offset_to_IMU) + T_ei) - exrR_extT);

        /// save Undistorted points and their rotation
        it_pcl->x = P_compensate(0);
        it_pcl->y = P_compensate(1);
        it_pcl->z = P_compensate(2);

        if (it_pcl == pcl_wait_proc.points.begin()) break;
      }
    }
    pcl_out = pcl_wait_proc;
    pcl_wait_proc.clear();
    IMUpose.clear();
  }
  // printf("[ IMU ] time forward: %lf, backward: %lf.\n", t1 - t0, omp_get_wtime() - t1);
}

void ImuProcess::Process2(LidarMeasureGroup &lidar_meas, StatesGroup &stat, PointCloudXYZI::Ptr cur_pcl_un_)
{
  double t1, t2, t3;
  t1 = omp_get_wtime();
  rcpputils::assert_true(lidar_meas.lidar != nullptr);
  if (lidar_meas.lio_vio_flg == VIO && augmented_ready_for_vio_ &&
      augmented_ && augmented_->cloneCount() > 0) {
    if (cur_pcl_un_) cur_pcl_un_->clear();
    lidar_meas.last_lio_update_time = augmented_exposure_end_;
    return;
  }
  if (!imu_en)
  {
    if (augmented_frame_active_) abortAugmentedFrame("IMU disabled");
    Forward_without_imu(lidar_meas, stat, *cur_pcl_un_);
    return;
  }

  MeasureGroup meas = lidar_meas.measures.back();

  if (imu_need_init)
  {
    double pcl_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;
    // lidar_meas.last_lio_update_time = pcl_end_time;

    if (meas.imu.empty()) {
      if (augmented_frame_active_) abortAugmentedFrame("empty IMU frame during initialization");
      return;
    };
    if (augmented_frame_active_) abortAugmentedFrame("IMU initialization/restart");
    /// The very first lidar frame
    IMU_init(meas, stat, init_iter_num);

    imu_need_init = true;

    last_imu = meas.imu.back();

    if (init_iter_num > MAX_INI_COUNT)
    {
      // cov_acc *= pow(G_m_s2 / mean_acc.norm(), 2);
      imu_need_init = false;
      last_prop_end_time = stamp2Sec(last_imu->header.stamp);
      time_last_scan = last_prop_end_time;
      RCLCPP_INFO(rclcpp::get_logger(""), "IMU Initials: Gravity: %.4f %.4f %.4f %.4f; acc covarience: "
               "%.8f %.8f %.8f; gry covarience: %.8f %.8f %.8f \n",
               stat.gravity[0], stat.gravity[1], stat.gravity[2], mean_acc.norm(), cov_acc[0], cov_acc[1], cov_acc[2], cov_gyr[0], cov_gyr[1],
               cov_gyr[2]);
      RCLCPP_INFO(rclcpp::get_logger(""), "IMU Initials: ba covarience: %.8f %.8f %.8f; bg covarience: "
               "%.8f %.8f %.8f",
               cov_bias_acc[0], cov_bias_acc[1], cov_bias_acc[2], cov_bias_gyr[0], cov_bias_gyr[1], cov_bias_gyr[2]);
      fout_imu.open(DEBUG_FILE_DIR("imu.txt"), ios::out);
    }

    return;
  }

  if (meas.imu.empty() && lidar_meas.lio_vio_flg != VIO &&
      augmented_frame_active_) {
    abortAugmentedFrame("empty non-VIO IMU frame");
  }

  UndistortPcl(lidar_meas, stat, *cur_pcl_un_);
  // cout << "[ IMU ] undistorted point num: " << cur_pcl_un_->size() << endl;
}