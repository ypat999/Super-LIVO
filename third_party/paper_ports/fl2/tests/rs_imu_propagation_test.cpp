// Synthetic IMU integration and frame-lifetime checks for RS pose clones.
#include "IMU_Processing.h"

#include <cmath>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void check(bool condition, const std::string &message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

sensor_msgs::msg::Imu::SharedPtr makeImu(double t_sec, double wz) {
  auto msg = std::make_shared<sensor_msgs::msg::Imu>();
  const auto sec = static_cast<int32_t>(std::floor(t_sec));
  msg->header.stamp.sec = sec;
  msg->header.stamp.nanosec =
      static_cast<uint32_t>(std::llround((t_sec - sec) * 1e9));
  msg->angular_velocity.z = wz;
  return msg;
}

Eigen::Matrix3d rotZ(double angle) {
  return Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

}  // namespace

int main() {
  check(!lidarImuCoverageGuardApplicable(true, true),
        "IMU initialization is outside coverage guard");
  check(!lidarImuCoverageGuardApplicable(false, false),
        "missing propagation origin is outside coverage guard");
  check(lidarImuCoverageGuardApplicable(false, true),
        "initialized propagation origin enables coverage guard");

  ImuProcess imu;
  imu.configureAugmented(true, 4, 0.1);

  StatesGroup prior;
  prior.rot_end = Eigen::Matrix3d::Identity();
  prior.pos_end = Eigen::Vector3d::Zero();
  prior.vel_end = Eigen::Vector3d::Zero();
  prior.bias_g = Eigen::Vector3d::Zero();
  prior.bias_a = Eigen::Vector3d::Zero();
  prior.gravity = Eigen::Vector3d::Zero();
  prior.cov = Eigen::Matrix<double, DIM_STATE, DIM_STATE>::Identity() * 1e-4;

  const double beg = 10.0;
  const double end = 10.1;
  std::vector<double> knots;
  for (int i = 0; i <= 4; ++i) knots.push_back(beg + 0.025 * i);
  check(imu.beginAugmentedFrame(knots, beg, end, prior, false),
        "begin synthetic frame");

  MeasureGroup meas;
  for (int i = 0; i <= 20; ++i) {
    meas.imu.push_back(makeImu(beg + 0.005 * i, 0.2));
  }

  StatesGroup propagated = prior;
  std::string error;
  check(imu.propagateAugmentedVio(meas, beg, end, &propagated, &error),
        "synthetic IMU propagation: " + error);
  check(imu.augmented() != nullptr, "augmented state exists");
  if (!imu.augmented()) return 1;

  check(imu.augmented()->cloneCount() == 4, "four interior clones");
  check(imu.augmentedPropagationSteps() >= 20,
        "knot subdivisions used by IMU integration");
  for (int i = 0; i < imu.augmented()->cloneCount(); ++i) {
    const auto &clone = imu.augmented()->clone(i);
    const double expected_t = beg + 0.025 * i;
    check(std::abs(clone.t_sec - expected_t) < 1e-8,
          "clone timestamp " + std::to_string(i));
    const Eigen::Matrix3d expected_R = rotZ(0.2 * (expected_t - beg));
    check(clone.R_wi.isApprox(expected_R, 2e-8),
          "constant-rate rotation " + std::to_string(i));
    check(clone.p_wi.norm() < 1e-10, "zero acceleration position " +
                                         std::to_string(i));
    check(clone.prior_R_wi.isApprox(clone.R_wi, 1e-12),
          "captured rotation prior " + std::to_string(i));
  }

  // The following zero-length VIO entry must reuse, not recreate or advance,
  // the already propagated clones.
  const int steps = imu.augmentedPropagationSteps();
  check(imu.propagateAugmentedVio(meas, end, end, &propagated, &error),
        "zero-length VIO reuse: " + error);
  check(imu.augmented()->cloneCount() == 4, "clones retained for VIO");
  check(imu.augmentedPropagationSteps() == steps,
        "zero-length propagation does not integrate twice");

  imu.finishAugmentedFrame(&propagated);
  check(imu.augmented()->cloneCount() == 0, "clones marginalized at frame end");
  check(imu.augmentedFrameActive() == false, "frame inactive after finish");
  check(propagated.cov.allFinite(), "base covariance remains finite");

  imu.abortAugmentedFrame("synthetic abort");
  check(!imu.augmentedReadyForVio(), "abort clears VIO-ready state");

  // A scan-wide LIO request may raise the ceiling to 16; an exposure-only
  // fallback immediately afterwards must still accept its smaller request.
  ImuProcess capacity_imu;
  capacity_imu.configureAugmented(true, 4, 0.01);
  std::vector<double> scan_wide;
  for (int i = 0; i < 16; ++i) scan_wide.push_back(beg + 0.00625 * i);
  check(capacity_imu.beginAugmentedFrame(scan_wide, beg + 0.09, end, prior,
                                         true, 16),
        "scan-wide 16-knot request");
  check(capacity_imu.augmented()->maxClones() == 16,
        "scan-wide ceiling raised to hard capacity");
  capacity_imu.abortAugmentedFrame("test fallback");
  const std::vector<double> exposure_only{
      beg + 0.09, beg + 0.0925, beg + 0.095, beg + 0.0975};
  check(capacity_imu.beginAugmentedFrame(exposure_only, beg + 0.09, end, prior,
                                         true, 16),
        "smaller exposure-only request after capacity expansion");
  capacity_imu.abortAugmentedFrame("test complete");

  ImuProcess disabled;
  disabled.configureAugmented(false, 4, 0.1);
  check(disabled.augmented() == nullptr,
        "default-off path allocates no augmented state");
  check(disabled.lidarAcquisitionRows().empty(),
        "default-off path starts without acquisition metadata");
  check(!disabled.beginAugmentedFrame({beg, end}, beg, end, prior, true),
        "disabled augmented frame is rejected");
  check(disabled.augmented() == nullptr,
        "rejected disabled request still allocates no state");

  std::cout << (failures == 0 ? "rs_imu_propagation_test PASS\n" : "FAIL\n");
  return failures == 0 ? 0 : 1;
}
