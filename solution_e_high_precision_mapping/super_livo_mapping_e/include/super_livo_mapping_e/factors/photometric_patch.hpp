#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <ceres/ceres.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "super_livo_mapping_e/calibration/calibration.hpp"
#include "super_livo_mapping_e/common/types.hpp"

namespace super_livo_mapping_e {

constexpr int kDefaultPatchWidth = 8;
constexpr int kDefaultPatchHeight = 8;
constexpr int PatchPixels = kDefaultPatchWidth * kDefaultPatchHeight;

struct PhotometricPatchSettings {
  // false: all patch rays use the reference-center camera z (fronto-parallel
  // depth assistance). true: intersect each ray with n_w . X + d_w = 0, where
  // the plane passes through the variable p_w and normal_w is fixed.
  bool plane_assisted = false;
  Vector3d normal_w{0.0, 0.0, -1.0};
  double min_depth_m = 1e-3;
  // Residual is (I_target - (a * I_reference + b)) / sigma_gray.
  double sigma_gray = 1.0;
  double fixed_gain = 1.0;
  double fixed_bias = 0.0;
  // Optional target-image occlusion/validity mask. CV_8UC1, same size as the
  // target image; zero rejects the nearest target pixel. The cost deep-copies it.
  cv::Mat target_mask;
  // Optional per-reference-pixel mask, row-major. Empty means all pixels valid.
  std::vector<std::uint8_t> pixel_mask;
};

template <int Width = kDefaultPatchWidth, int Height = kDefaultPatchHeight>
struct PhotometricPatchData {
  static_assert(Width > 0 && Height > 0, "patch dimensions must be positive");
  static constexpr int kWidth = Width;
  static constexpr int kHeight = Height;
  static constexpr int kPixels = Width * Height;

  Pose3d T_wi_ref{Pose3d::Identity()};
  Vector2d ref_center{0.0, 0.0};
  Pose3d T_ic{Pose3d::Identity()};
  CameraModel camera;
  // Row-major: offset x = col - Width/2, y = row - Height/2 by default.
  std::array<Vector2d, kPixels> ref_pixels{};
  std::array<double, kPixels> reference_gray{};
  std::array<std::uint8_t, kPixels> pixel_mask{};
  PhotometricPatchSettings settings;
  bool config_valid{true};

  PhotometricPatchData() { pixel_mask.fill(1); }
};

namespace photometric_detail {

inline double scalarValue(double value) { return value; }

template <typename T, int N>
inline double scalarValue(const ceres::Jet<T, N>& value) {
  return value.a;
}

inline bool imageToGrayDouble(const cv::Mat& image, cv::Mat* gray,
                              std::string* error = nullptr) {
  if (gray == nullptr) return false;
  gray->release();
  if (image.empty()) {
    if (error != nullptr) *error = "photometric image is empty";
    return false;
  }
  cv::Mat source = image;
  if (source.channels() == 3 && source.depth() == CV_8U) {
    cv::cvtColor(source, source, cv::COLOR_BGR2GRAY);
  } else if (source.channels() == 4 && source.depth() == CV_8U) {
    cv::cvtColor(source, source, cv::COLOR_BGRA2GRAY);
  } else if (source.channels() != 1) {
    if (error != nullptr) {
      *error = "photometric image must be gray, BGR8 or BGRA8; got " +
               std::to_string(source.channels()) + " channels";
    }
    return false;
  }
  if (source.depth() != CV_8U && source.depth() != CV_32F &&
      source.depth() != CV_64F) {
    if (error != nullptr) *error = "photometric image depth must be CV_8U/32F/64F";
    return false;
  }
  source.convertTo(*gray, CV_64F);
  if (gray->empty() || !gray->isContinuous()) {
    // convertTo normally allocates a new continuous matrix; clone also makes
    // the ownership independent from the caller's ROI.
    *gray = gray->clone();
  }
  return true;
}

inline double at(const cv::Mat& gray, int x, int y) {
  return gray.at<double>(y, x);
}

template <typename T>
inline bool sampleBilinear(const cv::Mat& gray, const T& u, const T& v,
                           T* value, T* du = nullptr, T* dv = nullptr) {
  if (value == nullptr) return false;
  *value = T(0);
  if (du != nullptr) *du = T(0);
  if (dv != nullptr) *dv = T(0);
  if (gray.empty() || gray.type() != CV_64F) return false;

  const double ud = scalarValue(u);
  const double vd = scalarValue(v);
  if (!std::isfinite(ud) || !std::isfinite(vd) || ud < 0.0 || vd < 0.0 ||
      ud >= static_cast<double>(gray.cols - 1) ||
      vd >= static_cast<double>(gray.rows - 1)) {
    return false;
  }
  const int x0 = static_cast<int>(std::floor(ud));
  const int y0 = static_cast<int>(std::floor(vd));
  if (x0 < 0 || y0 < 0 || x0 >= gray.cols - 1 || y0 >= gray.rows - 1) {
    return false;
  }
  const double wx_d = ud - static_cast<double>(x0);
  const double wy_d = vd - static_cast<double>(y0);
  const T wx = u - T(x0);
  const T wy = v - T(y0);
  const double i00 = at(gray, x0, y0);
  const double i10 = at(gray, x0 + 1, y0);
  const double i01 = at(gray, x0, y0 + 1);
  const double i11 = at(gray, x0 + 1, y0 + 1);
  const T one_minus_wx = T(1) - wx;
  const T one_minus_wy = T(1) - wy;
  *value = one_minus_wx * one_minus_wy * T(i00) +
           wx * one_minus_wy * T(i10) +
           one_minus_wx * wy * T(i01) + wx * wy * T(i11);
  if (du != nullptr) {
    *du = one_minus_wy * T(i10 - i00) + wy * T(i11 - i01);
  }
  if (dv != nullptr) {
    *dv = one_minus_wx * T(i01 - i00) + wx * T(i11 - i10);
  }
  (void)wx_d;
  (void)wy_d;
  return true;
}

template <typename T>
inline bool worldPointToTargetCamera(const T* const T_wi_target,
                                     const T* const p_w, const Pose3d& T_ic,
                                     T* p_c) {
  const T dx = p_w[0] - T(T_wi_target[4]);
  const T dy = p_w[1] - T(T_wi_target[5]);
  const T dz = p_w[2] - T(T_wi_target[6]);
  Eigen::Quaternion<T> q(T_wi_target[0], T_wi_target[1], T_wi_target[2], T_wi_target[3]);
  q.normalize();
  Eigen::Matrix<T, 3, 1> delta;
  delta << dx, dy, dz;
  const Eigen::Matrix<T, 3, 1> p_i = q.toRotationMatrix().transpose() * delta;
  const T vix = p_i.x(), viy = p_i.y(), viz = p_i.z();
  const Pose3d T_ci = T_ic.inverse();
  const Matrix3d& R = T_ci.linear();
  const Vector3d& t = T_ci.translation();
  p_c[0] = T(R(0, 0)) * vix + T(R(0, 1)) * viy + T(R(0, 2)) * viz + T(t.x());
  p_c[1] = T(R(1, 0)) * vix + T(R(1, 1)) * viy + T(R(1, 2)) * viz + T(t.y());
  p_c[2] = T(R(2, 0)) * vix + T(R(2, 1)) * viy + T(R(2, 2)) * viz + T(t.z());
  return true;
}

template <typename T>
inline bool warpReferencePixel(const Vector2d& reference_uv, const T* const p_w,
                               const Pose3d& T_wi_ref, const T* const T_wi_target,
                               const Pose3d& T_ic, const CameraModel& camera,
                               bool plane_assisted, const Vector3d& normal_w,
                               double min_depth, T* target_uv,
                               T* target_depth = nullptr) {
  if (target_uv == nullptr || !camera.valid() ||
      !reference_uv.allFinite() || !(min_depth > 1e-8)) {
    return false;
  }
  const Vector3d d_ref((reference_uv.x() - camera.cx) / camera.fx,
                       (reference_uv.y() - camera.cy) / camera.fy, 1.0);
  const Pose3d T_wr = T_wi_ref * T_ic;
  const Vector3d C_r = T_wr.translation();
  const Matrix3d R_wr = T_wr.linear();

  T pwx, pwy, pwz;
  if (plane_assisted) {
    const double denominator = normal_w.dot(R_wr * d_ref);
    if (std::abs(denominator) < 1e-10) return false;
    const T numerator = T(normal_w.x()) * (p_w[0] - T(C_r.x())) +
                        T(normal_w.y()) * (p_w[1] - T(C_r.y())) +
                        T(normal_w.z()) * (p_w[2] - T(C_r.z()));
    const T lambda = numerator / T(denominator);
    if (!(scalarValue(lambda) > min_depth) || !std::isfinite(scalarValue(lambda))) {
      return false;
    }
    const Vector3d ray_w = R_wr * d_ref;
    pwx = T(C_r.x()) + lambda * T(ray_w.x());
    pwy = T(C_r.y()) + lambda * T(ray_w.y());
    pwz = T(C_r.z()) + lambda * T(ray_w.z());
  } else {
    // Reference camera coordinates of the variable depth anchor. Only its z
    // is used for the other patch rays in constant-reference-z mode.
    const Vector3d& t = C_r;
    const T dx = p_w[0] - T(t.x());
    const T dy = p_w[1] - T(t.y());
    const T dz = p_w[2] - T(t.z());
    // R_wr^T is applied with compile-time doubles below.
    const Matrix3d R_cr = R_wr.transpose();
    const T z_ref = T(R_cr(2, 0)) * dx + T(R_cr(2, 1)) * dy +
                    T(R_cr(2, 2)) * dz;
    if (!(scalarValue(z_ref) > min_depth) || !std::isfinite(scalarValue(z_ref))) {
      return false;
    }
    pwx = T(C_r.x()) + z_ref * T(R_wr(0, 0) * d_ref.x() +
                                 R_wr(0, 1) * d_ref.y() + R_wr(0, 2));
    pwy = T(C_r.y()) + z_ref * T(R_wr(1, 0) * d_ref.x() +
                                 R_wr(1, 1) * d_ref.y() + R_wr(1, 2));
    pwz = T(C_r.z()) + z_ref * T(R_wr(2, 0) * d_ref.x() +
                                 R_wr(2, 1) * d_ref.y() + R_wr(2, 2));
  }

  T p_world[3] = {pwx, pwy, pwz};
  T p_c[3];
  worldPointToTargetCamera(T_wi_target, p_world, T_ic, p_c);
  if (!(scalarValue(p_c[2]) > min_depth) ||
      !std::isfinite(scalarValue(p_c[2]))) {
    return false;
  }
  target_uv[0] = T(camera.fx) * p_c[0] / p_c[2] + T(camera.cx);
  target_uv[1] = T(camera.fy) * p_c[1] / p_c[2] + T(camera.cy);
  if (!std::isfinite(scalarValue(target_uv[0])) ||
      !std::isfinite(scalarValue(target_uv[1]))) {
    return false;
  }
  if (target_depth != nullptr) *target_depth = p_c[2];
  return true;
}

inline bool targetMaskValid(const cv::Mat& mask, const double u, const double v) {
  if (mask.empty()) return true;
  if (mask.type() != CV_8UC1) return false;
  if (!std::isfinite(u) || !std::isfinite(v)) return false;
  const int x = cvRound(u);
  const int y = cvRound(v);
  if (x < 0 || y < 0 || x >= mask.cols || y >= mask.rows) return false;
  return mask.at<std::uint8_t>(y, x) != 0;
}

}  // namespace photometric_detail

// Double-precision warp helper for tests and fixed-geometry previews. p_w is
// the plane anchor in plane mode and the reference-depth anchor otherwise.
inline bool warpReferencePixel(
    const Vector2d& reference_uv, const Vector3d& p_w, const Vector3d& normal_w,
    const Pose3d& T_wi_ref, const Pose3d& T_wi_target, const Pose3d& T_ic,
    const CameraModel& camera, bool plane_assisted, Vector2d* target_uv,
    double* target_depth = nullptr, double min_depth_m = 1e-3) {
  if (target_uv == nullptr) return false;
  double pose[7];
  const Eigen::Quaterniond q(T_wi_target.linear());
  pose[0] = q.w(); pose[1] = q.x(); pose[2] = q.y(); pose[3] = q.z();
  pose[4] = T_wi_target.translation().x();
  pose[5] = T_wi_target.translation().y();
  pose[6] = T_wi_target.translation().z();
  double uv[2] = {kNaN, kNaN};
  double depth = kNaN;
  const bool valid = photometric_detail::warpReferencePixel(
      reference_uv, p_w.data(), T_wi_ref, pose, T_ic, camera, plane_assisted,
      normal_w, min_depth_m, uv, &depth);
  if (!valid) {
    target_uv->setConstant(kNaN);
    if (target_depth != nullptr) *target_depth = kNaN;
    return false;
  }
  *target_uv = Vector2d(uv[0], uv[1]);
  if (target_depth != nullptr) *target_depth = depth;
  return true;
}

// Bilinear sampler for CV_64F images. The valid domain is
// [0, cols-1) x [0, rows-1); out-of-range returns false and zeros outputs.
// The template parameter T may be double or a Ceres Jet.
template <typename T>
inline bool sampleBilinear(const cv::Mat& gray, const T& u, const T& v,
                           T* value, T* du = nullptr, T* dv = nullptr) {
  return photometric_detail::sampleBilinear(gray, u, v, value, du, dv);
}

template <int Width = kDefaultPatchWidth, int Height = kDefaultPatchHeight>
bool makePhotometricPatchData(const cv::Mat& reference_image,
                              const Pose3d& T_wi_ref, const Vector2d& ref_center,
                              const Pose3d& T_ic, const CameraModel& camera,
                              const PhotometricPatchSettings& settings,
                              PhotometricPatchData<Width, Height>* data,
                              std::string* error = nullptr) {
  if (data == nullptr) return false;
  data->config_valid = false;
  data->T_wi_ref = T_wi_ref;
  data->ref_center = ref_center;
  data->T_ic = T_ic;
  data->camera = camera;
  data->settings = settings;
  if (!camera.valid()) {
    if (error != nullptr) *error = "invalid camera intrinsics";
    return false;
  }
  if (!T_wi_ref.matrix().allFinite() || !T_ic.matrix().allFinite()) {
    if (error != nullptr) *error = "non-finite reference pose/extrinsic";
    return false;
  }
  if (!(settings.min_depth_m > 1e-8) ||
      !std::isfinite(settings.sigma_gray) || settings.sigma_gray <= 0.0) {
    if (error != nullptr) *error = "invalid photometric depth/sigma setting";
    return false;
  }
  if (settings.plane_assisted && settings.normal_w.norm() < 1e-12) {
    if (error != nullptr) *error = "plane normal must be nonzero";
    return false;
  }
  if (settings.plane_assisted) data->settings.normal_w.normalize();
  if (!settings.pixel_mask.empty() &&
      settings.pixel_mask.size() != static_cast<std::size_t>(Width * Height)) {
    if (error != nullptr) *error = "pixel_mask size does not match patch size";
    return false;
  }

  cv::Mat reference;
  std::string image_error;
  if (!photometric_detail::imageToGrayDouble(reference_image, &reference,
                                             &image_error)) {
    if (error != nullptr) *error = image_error;
    return false;
  }
  for (int row = 0; row < Height; ++row) {
    for (int col = 0; col < Width; ++col) {
      const int k = row * Width + col;
      const Vector2d uv(ref_center.x() + col - Width / 2,
                       ref_center.y() + row - Height / 2);
      data->ref_pixels[k] = uv;
      double intensity = 0.0;
      if (!photometric_detail::sampleBilinear(reference, uv.x(), uv.y(),
                                              &intensity)) {
        if (error != nullptr) {
          *error = "reference patch pixel outside bilinear image domain at k=" +
                   std::to_string(k);
        }
        return false;
      }
      data->reference_gray[k] = intensity;
      data->pixel_mask[k] = settings.pixel_mask.empty()
                                ? 1
                                : settings.pixel_mask[k];
    }
  }
  data->config_valid = true;
  return true;
}

// Header-only Ceres AutoDiff cost. Parameter blocks are pose_wi[7] (qw,qx,qy,
// qz, p_wi), p_w[3], and optionally gain[1], bias[1]. The reference pose,
// reference intensities, intrinsic/extrinsic calibration and normal are fixed.
//
// Invalid depth/projection/border/target-mask/pixel-mask entries produce a
// zero residual and zero derivative for that entry; operator() still returns
// true. This gives the observation zero information instead of a large fake
// cost. No independent occlusion geometry is inferred from image gradients.
template <int Width = kDefaultPatchWidth, int Height = kDefaultPatchHeight>
class PhotometricPatchFactorT {
 public:
  using Data = PhotometricPatchData<Width, Height>;
  static constexpr int kWidth = Width;
  static constexpr int kHeight = Height;
  static constexpr int kPixels = Width * Height;
  static constexpr int PatchPixels = kPixels;

  PhotometricPatchFactorT(const Data& data, cv::Mat target_image)
      : data_(data), inv_sigma_(1.0) {
    data_.settings.target_mask = data.settings.target_mask.clone();
    if (data_.settings.plane_assisted) {
      const double norm = data_.settings.normal_w.norm();
      if (norm > 1e-12) data_.settings.normal_w /= norm;
    }
    valid_config_ = data_.config_valid && data_.camera.valid() &&
                    data_.T_wi_ref.matrix().allFinite() &&
                    data_.T_ic.matrix().allFinite() &&
                    std::isfinite(data_.settings.fixed_gain) &&
                    std::isfinite(data_.settings.fixed_bias) &&
                    std::isfinite(data_.settings.sigma_gray) &&
                    data_.settings.sigma_gray > 0.0;
    if (valid_config_) inv_sigma_ = 1.0 / data_.settings.sigma_gray;

    std::string error;
    if (!photometric_detail::imageToGrayDouble(target_image, &target_, &error)) {
      target_.release();
      valid_config_ = false;
    }
    if (!data_.settings.target_mask.empty() &&
        (data_.settings.target_mask.type() != CV_8UC1 ||
         data_.settings.target_mask.size() != target_.size())) {
      valid_config_ = false;
    }
  }

  // Convenience constructor: extracts the reference patch from reference_image
  // and deep-owns a grayscale copy of target_image.
  PhotometricPatchFactorT(const cv::Mat& reference_image, cv::Mat target_image,
                          const Pose3d& T_wi_ref, const Vector2d& ref_center,
                          const Pose3d& T_ic, const CameraModel& camera,
                          const PhotometricPatchSettings& settings = {})
      : data_(), inv_sigma_(1.0) {
    std::string error;
    if (!makePhotometricPatchData<Width, Height>(reference_image, T_wi_ref,
                                                 ref_center, T_ic, camera,
                                                 settings, &data_, &error)) {
      data_.config_valid = false;
    }
    data_.settings.target_mask = settings.target_mask.clone();
    valid_config_ = data_.config_valid;
    if (valid_config_) inv_sigma_ = 1.0 / settings.sigma_gray;
    if (!photometric_detail::imageToGrayDouble(target_image, &target_, &error)) {
      target_.release();
      valid_config_ = false;
    }
    if (!data_.settings.target_mask.empty() &&
        (data_.settings.target_mask.type() != CV_8UC1 ||
         data_.settings.target_mask.size() != target_.size())) {
      valid_config_ = false;
    }
  }

  bool valid() const { return valid_config_; }
  const cv::Mat& targetGray() const { return target_; }
  const Data& data() const { return data_; }

  template <typename T>
  bool operator()(const T* const pose_wi, const T* const p_w,
                  T* residual) const {
    return evaluate(pose_wi, p_w, static_cast<const T*>(nullptr),
                     static_cast<const T*>(nullptr), residual);
  }

  template <typename T>
  bool operator()(const T* const pose_wi, const T* const p_w,
                  const T* const gain, const T* const bias,
                  T* residual) const {
    return evaluate(pose_wi, p_w, gain, bias, residual);
  }

  static ceres::CostFunction* Create(const Data& data, cv::Mat target_image) {
    using Self = PhotometricPatchFactorT<Width, Height>;
    return new ceres::AutoDiffCostFunction<Self, kPixels, 7, 3>(
        new Self(data, std::move(target_image)));
  }

  static ceres::CostFunction* CreateFixed(const Data& data, cv::Mat target_image) {
    return Create(data, std::move(target_image));
  }

  // Add parameter blocks [pose_wi(7), p_w(3), gain(1), bias(1)] and use this
  // cost with the same ordering.
  static ceres::CostFunction* CreateGainBias(const Data& data,
                                             cv::Mat target_image) {
    using Self = PhotometricPatchFactorT<Width, Height>;
    return new ceres::AutoDiffCostFunction<Self, kPixels, 7, 3, 1, 1>(
        new Self(data, std::move(target_image)));
  }

 private:
  template <typename T>
  bool evaluate(const T* const pose_wi, const T* const p_w, const T* const gain,
                const T* const bias, T* residual) const {
    const T a = gain != nullptr ? gain[0] : T(data_.settings.fixed_gain);
    const T b = bias != nullptr ? bias[0] : T(data_.settings.fixed_bias);
    for (int k = 0; k < kPixels; ++k) {
      residual[k] = T(0);
      if (!valid_config_ || data_.pixel_mask[k] == 0 || pose_wi == nullptr ||
          p_w == nullptr) {
        continue;
      }
      T uv[2];
      T depth;
      const bool warped = photometric_detail::warpReferencePixel(
          data_.ref_pixels[k], p_w, data_.T_wi_ref, pose_wi, data_.T_ic,
          data_.camera, data_.settings.plane_assisted,
          data_.settings.normal_w, data_.settings.min_depth_m, uv, &depth);
      if (!warped) continue;
      const double ud = photometric_detail::scalarValue(uv[0]);
      const double vd = photometric_detail::scalarValue(uv[1]);
      if (!photometric_detail::targetMaskValid(data_.settings.target_mask, ud, vd)) {
        continue;
      }
      T intensity;
      if (!photometric_detail::sampleBilinear(target_, uv[0], uv[1], &intensity)) {
        continue;
      }
      residual[k] = T(inv_sigma_) *
                     (intensity - (a * T(data_.reference_gray[k]) + b));
    }
    return true;
  }

  Data data_;
  cv::Mat target_;  // owned CV_64F conversion; independent of caller lifetime
  bool valid_config_{false};
  double inv_sigma_{1.0};
};

using PhotometricPatchFactor = PhotometricPatchFactorT<kDefaultPatchWidth,
                                                       kDefaultPatchHeight>;
using PhotometricPatchData8 = PhotometricPatchData<kDefaultPatchWidth,
                                                    kDefaultPatchHeight>;

}  // namespace super_livo_mapping_e
