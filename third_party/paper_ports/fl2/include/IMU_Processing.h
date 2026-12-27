/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef IMU_PROCESSING_H
#define IMU_PROCESSING_H

#include <Eigen/Eigen>
#include <fstream>
#include "common_lib.h"
#include "rs_augmented.h"
#include "rs_lidar.h"
#include <condition_variable>
#include <cmath>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <utils/so3_math.h>
#include <fstream>
extern const bool time_list(PointType &x, PointType &y);

/// *************IMU Process and undistortion
class ImuProcess
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();

  void Reset();
  void Reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void set_extrinsic(const V3D &transl, const M3D &rot);
  void set_extrinsic(const V3D &transl);
  void set_extrinsic(const MD(4, 4) & T);
  void set_gyr_cov_scale(const V3D &scaler);
  void set_acc_cov_scale(const V3D &scaler);
  void set_gyr_bias_cov(const V3D &b_g);
  void set_acc_bias_cov(const V3D &b_a);
  void set_inv_expo_cov(const double &inv_expo);
  void set_imu_init_frame_num(const int &num);
  void disable_imu();
  void disable_gravity_est();
  void disable_bias_est();
  void disable_exposure_est();
  void Process2(LidarMeasureGroup &lidar_meas, StatesGroup &stat, PointCloudXYZI::Ptr cur_pcl_un_);
  void UndistortPcl(LidarMeasureGroup &lidar_meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out);

  // Frame-local RS augmentation.  knot_times contains K+1 strictly increasing
  // absolute times: exposure/anchor start, interior knots, and exposure end.
  // Only the first K times become clones; the end is the current 19D base.
  // prepare_for_lio=true arms the preceding LIO propagation.  Those clones are
  // deliberately retained through LIO and the zero-length VIO propagation.
  void configureAugmented(bool enable, int max_clones, double readout_sec);
  bool beginAugmentedFrame(const std::vector<double> &knot_times,
                           const StatesGroup &prior,
                           bool prepare_for_lio = false);
  // Use this overload when knot_times.front() is an optional earlier anchor;
  // exposure_start_sec is the first actual image-exposure row time.
  bool beginAugmentedFrame(const std::vector<double> &knot_times,
                           double exposure_start_sec,
                           double exposure_end_sec,
                           const StatesGroup &prior,
                           bool prepare_for_lio = false,
                           int capacity_limit = -1);
  bool beginAugmentedFrame(double exposure_start_sec, double exposure_end_sec,
                           const StatesGroup &prior,
                           bool prepare_for_lio = false);
  bool prepareAugmentedForLio(const std::vector<double> &knot_times,
                              const StatesGroup &prior);
  bool prepareAugmentedForLio(double exposure_start_sec,
                              double exposure_end_sec,
                              const StatesGroup &prior);
  bool prepareAugmentedForVio(double exposure_start_sec,
                              double exposure_end_sec,
                              const StatesGroup &prior);

  bool augmentedTimeInWindow(double t_sec) const;
  bool shouldCaptureAnchor(double head_sec, double tail_sec,
                           double prop_beg_sec) const;
  bool finalizeAugmentedPropagation(double prop_end_sec);
  bool augmentKnotAtTime(double t_sec, int knot_index,
                         const StatesGroup &current);

  // Optional LIO update bridge.  For the original base-only ESKF pass A=I-G
  // (19x19).  This applies the same base observation transition to P_II/P_IC;
  // clone nominals and P_CC stay frozen.  Alternatively a joint LIO caller may
  // install its complete, finite augmented P directly.
  bool applyBaseOnlyLioCovariance(const Eigen::MatrixXd &A);
  bool setAugmentedJointCovariance(const Eigen::MatrixXd &P);

  // Optional explicit VIO propagation entry.  When the augmented propagation
  // fails, the ordinary 19D propagation is still run and false is returned.
  bool propagateAugmentedVio(const MeasureGroup &meas, double prop_beg_time,
                            double prop_end_time, StatesGroup *state,
                            std::string *error);
  void finishAugmentedFrame(StatesGroup *state);
  void abortAugmentedFrame(const std::string &reason);

  paper_ports::fl2::RsAugmentedState *augmented() { return augmented_.get(); }
  const paper_ports::fl2::RsAugmentedState *augmented() const { return augmented_.get(); }
  bool augmentedFrameActive() const { return augmented_frame_active_; }
  bool augmentedReadyForVio() const { return augmented_ready_for_vio_; }
  std::string augmentedBlockReason() const { return augmented_block_reason_; }
  int augmentedCreatedThisFrame() const { return augmented_created_frame_; }
  int augmentedPropagationSteps() const { return augmented_propagation_steps_; }
  int augmentedLioBaseOnly() const { return augmented_lio_base_only_; }
  double augmentedExposureStart() const { return augmented_exposure_start_; }
  double augmentedExposureEnd() const { return augmented_exposure_end_; }
  double lastPropagationEnd() const { return last_prop_end_time; }
  bool hasLastPropagationEnd() const {
    return std::isfinite(last_prop_end_time);
  }

  // Actual clone times in knot_index order.  VIO appends augmentedExposureEnd()
  // as its final/base knot; do not create another clone at that time.
  const std::vector<double> &augmentedKnotTimes() const { return augmented_clone_times_; }
  std::vector<double> augmentedTrajectoryTimes() const;
  // Parallel to the latest undistorted cloud.  Only populated while augmented
  // mode is configured; t_acquire uses the same absolute clock as IMU stamps.
  const std::vector<paper_ports::fl2::LidarRowObservation> &lidarAcquisitionRows() const {
    return lidar_acquisition_rows_;
  }

  ofstream fout_imu;
  double IMU_mean_acc_norm;
  V3D unbiased_gyr;

  V3D cov_acc;
  V3D cov_gyr;
  V3D cov_bias_gyr;
  V3D cov_bias_acc;
  double cov_inv_expo;
  double first_lidar_time;
  bool imu_time_init = false;
  bool imu_need_init = true;
  M3D Eye3d;
  V3D Zero3d;
  int lidar_type;

private:
  void IMU_init(const MeasureGroup &meas, StatesGroup &state, int &N);
  bool propagateAugmentedImu(
      const deque<sensor_msgs::msg::Imu::ConstSharedPtr> &imu_samples,
      double prop_beg_time, double prop_end_time, const StatesGroup &prior);
  void Forward_without_imu(LidarMeasureGroup &meas, StatesGroup &state_inout, PointCloudXYZI &pcl_out);
  PointCloudXYZI pcl_wait_proc;
  sensor_msgs::msg::Imu::ConstSharedPtr last_imu;
  PointCloudXYZI::Ptr cur_pcl_un_;
  vector<Pose6D> IMUpose;
  M3D Lid_rot_to_IMU;
  V3D Lid_offset_to_IMU;
  V3D mean_acc;
  V3D mean_gyr;
  V3D angvel_last;
  V3D acc_s_last;
  double last_prop_end_time = std::numeric_limits<double>::quiet_NaN();
  double time_last_scan = std::numeric_limits<double>::quiet_NaN();
  int init_iter_num = 1, MAX_INI_COUNT = 20;
  bool b_first_frame = true;
  bool imu_en = true;
  bool gravity_est_en = true;
  bool ba_bg_est_en = true;
  bool exposure_estimate_en = true;

  bool augmented_configured_ = false;
  bool augmented_frame_active_ = false;
  bool augmented_prepared_for_lio_ = false;
  bool augmented_ready_for_vio_ = false;
  int augmented_max_clones_ = paper_ports::fl2::kHardMaxClones;
  std::unique_ptr<paper_ports::fl2::RsAugmentedState> augmented_;
  // K+1 requested times: first K clones, last one is the 19D base at t_end.
  std::vector<double> pending_knot_times_;
  std::vector<double> augmented_clone_times_;
  std::vector<paper_ports::fl2::LidarRowObservation> lidar_acquisition_rows_;
  int next_pending_knot_ = 0;
  int augmented_created_frame_ = 0;
  int augmented_propagation_steps_ = 0;
  int augmented_lio_base_only_ = 0;
  double augmented_exposure_start_ = 0.0;
  double augmented_exposure_end_ = 0.0;
  double augmented_capture_begin_ = 0.0;
  Eigen::MatrixXd augmented_final_base_cov_;
  std::string augmented_block_reason_;
};
typedef std::shared_ptr<ImuProcess> ImuProcessPtr;
#endif