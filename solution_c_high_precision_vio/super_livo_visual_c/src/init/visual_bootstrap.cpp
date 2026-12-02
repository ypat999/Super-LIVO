#include "super_livo_visual_c/init/visual_bootstrap.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <opencv2/calib3d.hpp>
#include <opencv2/video.hpp>

#include "super_livo_visual_c/geometry/se3.hpp"

namespace superlivo_c {

void VisualBootstrap::reanchor(const cv::Mat& gray) {
  anchor_gray_ = gray.clone();
  cv::goodFeaturesToTrack(anchor_gray_, anchor_pts_, opt_.max_features, 0.01, 12.0);
  prev_gray_ = anchor_gray_;
  prev_pts_ = anchor_pts_;
  frames_ = 0;
  stamp0_ = last_stamp_;
}

bool VisualBootstrap::processFrame(const cv::Mat& gray, double stamp,
                                   BootstrapResult& out) {
  out.ok = false;
  ++frames_;
  last_stamp_ = stamp;
  if (!anchored()) {
    if (gray.empty()) return false;
    reanchor(gray);
    return false;
  }

  // ---- KLT：anchor → 当前帧 ----
  std::vector<cv::Point2f> tracked;
  std::vector<uchar> status;
  std::vector<float> err;
  cv::calcOpticalFlowPyrLK(anchor_gray_, gray, anchor_pts_, tracked, status, err,
                           cv::Size(21, 21), 3,
                           cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS,
                                            30, 0.01));
  std::vector<cv::Point2f> pts0, pts1;
  for (size_t i = 0; i < status.size(); ++i) {
    if (status[i]) {
      pts0.push_back(anchor_pts_[i]);
      pts1.push_back(tracked[i]);
    }
  }
  if (static_cast<int>(pts0.size()) < opt_.min_track_inliers) {
    // 跟踪丢失：重锚定到当前帧
    reanchor(gray);
    return false;
  }
  prev_gray_ = gray.clone();
  prev_pts_ = tracked;

  // ---- 视差检测 ----
  std::vector<double> flows;
  for (size_t i = 0; i < pts0.size(); ++i) {
    flows.push_back(cv::norm(pts1[i] - pts0[i]));
  }
  std::nth_element(flows.begin(), flows.begin() + flows.size() / 2, flows.end());
  const double median_flow = flows[flows.size() / 2];
  if (median_flow < opt_.min_flow_px || static_cast<int>(pts0.size()) < opt_.min_inliers * 2) {
    return false;  // 运动不足
  }

  // ---- essential + recoverPose ----
  const Eigen::Matrix3d Keig = cam_.K();
  cv::Mat K(3, 3, CV_64F, const_cast<double*>(Keig.data()));
  std::vector<uchar> inlier_mask;
  const cv::Mat E = cv::findEssentialMat(pts0, pts1, K, cv::RANSAC, 0.999,
                                         opt_.reproj_thresh, 1000, inlier_mask);
  if (E.empty()) return false;
  int n_inliers = 0;
  for (uchar m : inlier_mask) n_inliers += m;
  if (n_inliers < opt_.min_inliers) return false;

  cv::Mat R_cv, t_cv;
  const int n_pose = cv::recoverPose(E, pts0, pts1, K, R_cv, t_cv, inlier_mask);
  if (n_pose < opt_.min_inliers) return false;

  // ---- 三角化（两射线中点法，归一化坐标）----
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  for (int r = 0; r < 3; ++r) {
    t(r) = t_cv.at<double>(r, 0);
    for (int c = 0; c < 3; ++c) {
      R(r, c) = R_cv.at<double>(r, c);
    }
  }
  const Eigen::Matrix3d R10 = R;  // T_1_0 旋转：p1 = R p0 + t
  const Eigen::Vector3d t10 = t.normalized();

  BootstrapResult res;
  std::vector<Eigen::Vector3d> pts_cam0;
  std::vector<Eigen::Vector2d> uv0v, uv1v;
  // 射线 0：o0 = 0, d0 = r0；射线 1：o1 = −R10ᵀ t10, d1 = R10ᵀ r1（frame0 系）
  for (size_t i = 0; i < pts0.size(); ++i) {
    if (!inlier_mask[i]) continue;
    const Eigen::Vector3d d0 = cam_.unproject(pts0[i].x, pts0[i].y).normalized();
    const Eigen::Vector3d r1 = cam_.unproject(pts1[i].x, pts1[i].y);
    const Eigen::Vector3d o1 = -R10.transpose() * t10;
    const Eigen::Vector3d d1 = (R10.transpose() * r1).normalized();
    Eigen::Matrix2d M;
    M << d0.dot(d0), -d0.dot(d1), -d1.dot(d0), d1.dot(d1);
    Eigen::Vector2d b;
    b << d0.dot(o1), -d1.dot(o1);
    const Eigen::Vector2d sv = M.ldlt().solve(b);
    if (!sv.allFinite() || sv(0) <= 1e-4 || sv(1) <= 1e-4) continue;
    const Eigen::Vector3d p0 = d0 * sv(0);
    const Eigen::Vector3d p1 = o1 + d1 * sv(1);
    // 重投影校验（frame1 系下）
    const double err0 =
        (cam_.project(p0) - Eigen::Vector2d(pts0[i].x, pts0[i].y)).norm();
    const Eigen::Vector3d p1_in1 = R10 * p1 + t10;
    const double err1 =
        (cam_.project(p1_in1) - Eigen::Vector2d(pts1[i].x, pts1[i].y)).norm();
    if (err0 > opt_.reproj_thresh || err1 > opt_.reproj_thresh) continue;
    pts_cam0.push_back(p0);
    uv0v.emplace_back(pts0[i].x, pts0[i].y);
    uv1v.emplace_back(pts1[i].x, pts1[i].y);
  }
  if (static_cast<int>(pts_cam0.size()) < opt_.min_inliers) {
    return false;
  }

  res.ok = true;
  res.stamp0 = stamp0_;
  res.median_flow_px = median_flow;
  res.T_w_c1 = makeSE3(R10.transpose(), -R10.transpose() * t10);  // T_w_c1 = T_1_0⁻¹
  res.points_cam0 = std::move(pts_cam0);
  res.uv0 = std::move(uv0v);
  res.uv1 = std::move(uv1v);
  res.gray0 = anchor_gray_.clone();
  out = std::move(res);
  return true;
}

}  // namespace superlivo_c
