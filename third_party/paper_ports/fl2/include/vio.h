/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef VIO_H_
#define VIO_H_

#include "voxel_map.h"
#include "feature.h"
#include "rs_diagnostics.h"
#include "rs_augmented.h"
#include <opencv2/imgproc/imgproc_c.h>
#include <pcl/filters/voxel_grid.h>
#include <set>
#include <vikit/math_utils.h>
#include <vikit/robust_cost.h>
#include <vikit/vision.h>
#include <vikit/pinhole_camera.h>

struct SubSparseMap
{
  vector<float> propa_errors;
  vector<float> errors;
  vector<vector<float>> warp_patch;
  vector<int> search_levels;
  vector<VisualPoint *> voxel_points;
  vector<double> inv_expo_list;
  vector<pointWithVar> add_from_voxel_map;
  vector<paper_ports::fl2::PoseSample> row_samples;

  SubSparseMap()
  {
    propa_errors.reserve(SIZE_LARGE);
    errors.reserve(SIZE_LARGE);
    warp_patch.reserve(SIZE_LARGE);
    search_levels.reserve(SIZE_LARGE);
    voxel_points.reserve(SIZE_LARGE);
    inv_expo_list.reserve(SIZE_LARGE);
    add_from_voxel_map.reserve(SIZE_SMALL);
  };

  void reset()
  {
    propa_errors.clear();
    errors.clear();
    warp_patch.clear();
    search_levels.clear();
    voxel_points.clear();
    inv_expo_list.clear();
    add_from_voxel_map.clear();
    row_samples.clear();
  }
};

class Warp
{
public:
  Matrix2d A_cur_ref;
  int search_level;
  Warp(int level, Matrix2d warp_matrix) : search_level(level), A_cur_ref(warp_matrix) {}
  ~Warp() {}
};

class VOXEL_POINTS
{
public:
  std::vector<VisualPoint *> voxel_points;
  int count;
  VOXEL_POINTS(int num) : count(num) {}
  ~VOXEL_POINTS() 
  { 
    for (VisualPoint* vp : voxel_points) 
    {
      if (vp != nullptr) { delete vp; vp = nullptr; }
    }
  }
};

class VIOManager
{
public:
  int grid_size;
  vk::AbstractCamera *cam;
  vk::PinholeCamera *pinhole_cam;
  StatesGroup *state;
  StatesGroup *state_propagat;
  M3D Rli, Rci, Rcl, Rcw, Jdphi_dR, Jdp_dt, Jdp_dR;
  V3D Pli, Pci, Pcl, Pcw;
  vector<int> grid_num;
  vector<int> map_index;
  vector<int> border_flag;
  vector<int> update_flag;
  vector<float> map_dist;
  vector<float> scan_value;
  vector<float> patch_buffer;
  bool normal_en, inverse_composition_en, exposure_estimate_en, raycast_en, has_ref_patch_cache;
  bool ncc_en = false, colmap_output_en = false;

  int width, height, grid_n_width, grid_n_height, length;
  double image_resize_factor;
  double fx, fy, cx, cy;
  int patch_pyrimid_level, patch_size, patch_size_total, patch_size_half, border, warp_len;
  int max_iterations, total_points;

  double img_point_cov, outlier_threshold, ncc_thre;

  // --- rolling-shutter compensation ---
  bool   rs_enable        = false;
  double rs_tr_readout    = 0.0;     // total top-to-bottom frame readout time, seconds
  double rs_anchor_factor = 0.5;     // 0.0=stamp at row 0, 0.5=middle row, 1.0=last row
  bool   rs_debug_print   = false;   // print per-iteration VIO mean residual for td tuning
  V3D    rs_omega_b       = V3D::Zero();   // body-frame angular velocity at frame time (bias-corrected)
  V3D    rs_accel_w       = V3D::Zero();   // world-frame linear accel at frame time (gravity already added)

  // --- paper-port adaptive row trajectory (independent of legacy rs_*) ---
  paper_ports::fl2::RsConfig rs_cfg;
  paper_ports::fl2::CameraIntrinsics rs_intrinsics;
  paper_ports::fl2::MotionSample rs_motion;
  double rs_omega_dot_norm = 0.0;
  paper_ports::fl2::RsFrameLogger rs_logger;
  paper_ports::fl2::FrameRsStats rs_query_stats;
  paper_ports::fl2::FrameRsStats rs_residual_stats;
  paper_ports::fl2::FrameRsStats rs_color_stats;
  double rs_last_query_ms = 0.0;
  double rs_last_update_ms = 0.0;
  double rs_last_map_ms = 0.0;
  double rs_last_color_ms = 0.0;
  double rs_last_photo_error = 0.0;
  double rs_last_pose_correction = 0.0;
  int rs_last_outer_iterations = 0;
  int rs_last_accepted_iterations = 0;
  int rs_last_map_created = 0;
  int rs_last_features_created = 0;
  int rs_last_color_projected = 0;
  int rs_last_color_rejected = 0;
  double rs_last_image_time = 0.0;
  double rs_last_exposure_start = 0.0;
  double rs_last_exposure_end = 0.0;
  bool rs_augmented_requested = false;
  bool rs_augmented_active = false;
  std::string rs_augmented_block_reason;
  paper_ports::fl2::RsAugmentedState *rs_aug = nullptr;
  uint64_t rs_joint_updates = 0;
  uint64_t rs_joint_rejections = 0;
  uint64_t rs_nonzero_knot_rows = 0;
  uint64_t rs_photometric_residuals = 0;
  uint64_t rs_reference_warp_rows = 0;
  int rs_last_clones = 0;
  bool rs_last_augmented_active = false;
  bool rs_last_lio_active = false;
  std::string rs_last_lio_coupling = "none";
  std::string rs_last_lio_error;
  uint64_t rs_last_lio_joint_updates = 0;
  uint64_t rs_last_lio_base_only_rows = 0;
  uint64_t rs_last_lio_row_coupled_rows = 0;
  uint64_t rs_last_lio_nonzero_knot_rows = 0;
  uint64_t rs_last_lio_out_of_window_rows = 0;
  double rs_last_lio_clone_dx_norm = 0.0;
  double rs_last_lio_cross_cov_delta = 0.0;
  double rs_last_lio_inverse_condition = 1.0;
  long rs_pending_frame_id = -1;
  bool rs_diagnostic_pending = false;
  paper_ports::fl2::Trajectory rs_pending_trajectory;
  int rs_aug_clone_offset_ = 0;

  // Opt-in iteration-level parity diagnostics. Empty when disabled.
  bool parity_ekf_trace_enabled_ = false;
  std::string parity_ekf_trace_;
  std::string parity_visual_selection_sha_;
  std::string parity_frame_input_sha_;
  int parity_visual_points_ = 0;
  uint64_t parity_sample_guard_rows_ = 0;
  double parity_sample_min_margin_ = 0.0;
  uint64_t parity_iter_guard_rows_ = 0;
  double parity_iter_min_margin_ = 0.0;

  // --- online td (img_time_offset) refinement: decoupled 1D Gauss-Newton ---
  bool   td_estimate_enable = false;
  double td_step_alpha      = 0.1;       // learning rate per frame
  double td_step_cap        = 0.0005;    // max absolute step per frame, seconds (0.5 ms)
  double td_lambda          = 100.0;     // Tikhonov damping
  double td_min_jac_sq      = 1.0;       // minimum accumulated jac^2 to trust the step
  double td_step_pending    = 0.0;       // step computed this frame, to be consumed by LIVMapper
  double td_last_computed_step = 0.0;    // diagnostic: not cleared by mapper consumption
  double td_last_grad_sum   = 0.0;       // diagnostic
  double td_last_jac_sq_sum = 0.0;       // diagnostic

  SubSparseMap *visual_submap;
  std::vector<std::vector<V3D>> rays_with_sample_points;

  double compute_jacobian_time, update_ekf_time;
  double ave_total = 0;
  // double ave_build_residual_time = 0;
  // double ave_ekf_time = 0;

  int frame_count = 0;
  bool plot_flag;

  Eigen::Matrix<double, DIM_STATE, DIM_STATE> G, H_T_H;
  Eigen::MatrixXd K, H_sub_inv;

  ofstream fout_camera, fout_colmap;
  unordered_map<VOXEL_LOCATION, VOXEL_POINTS *> feat_map;
  unordered_map<VOXEL_LOCATION, int> sub_feat_map; 
  unordered_map<int, Warp *> warp_map;
  vector<VisualPoint *> retrieve_voxel_points;
  vector<pointWithVar> append_voxel_points;
  FramePtr new_frame_;
  cv::Mat img_cp, img_rgb, img_test;
  double cur_img_time_ = 0.0;   //!< 当前帧图像时间，写入新建 VisualPoint 的 stamp_

  enum CellType
  {
    TYPE_MAP = 1,
    TYPE_POINTCLOUD,
    TYPE_UNKNOWN
  };

  VIOManager();
  ~VIOManager();
  void updateStateInverse(cv::Mat img, int level);
  void updateState(cv::Mat img, int level);
  void processFrame(cv::Mat &img, vector<pointWithVar> &pg,
                   const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &feat_map,
                   double img_time, double absolute_img_time = -1.0);
  void retrieveFromVisualSparseMap(cv::Mat img, vector<pointWithVar> &pg, const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map);
  void generateVisualMapPoints(cv::Mat img, vector<pointWithVar> &pg);
  void setImuToLidarExtrinsic(const V3D &transl, const M3D &rot);
  void setLidarToCameraExtrinsic(vector<double> &R, vector<double> &P);
  void initializeVIO();
  void getImagePatch(cv::Mat img, V2D pc, float *patch_tmp, int level);
  void computeProjectionJacobian(V3D p, MD(2, 3) & J);
  void computeJacobianAndUpdateEKF(cv::Mat img);
  void resetGrid();
  void updateVisualMapPoints(cv::Mat img);
  // 滚动淘汰：删除 stamp_ < cutoff_time 的视觉地图点（连带其 Feature 与所钉住的
  // 原始图像），并回收空体素与 warp 缓存。返回删掉的点数。
  size_t pruneVisualMap(double cutoff_time);
  void getWarpMatrixAffine(const vk::AbstractCamera &cam, const Vector2d &px_ref, const Vector3d &f_ref, const double depth_ref, const SE3<double> &T_cur_ref,
                           const int level_ref, 
                           const int pyramid_level, const int halfpatch_size, Matrix2d &A_cur_ref);
  void getWarpMatrixAffineHomography(const vk::AbstractCamera &cam, const V2D &px_ref,
                                     const V3D &xyz_ref, const V3D &normal_ref, const SE3<double> &T_cur_ref, const int level_ref, Matrix2d &A_cur_ref);
  void warpAffine(const Matrix2d &A_cur_ref, const cv::Mat &img_ref, const Vector2d &px_ref, const int level_ref, const int search_level,
                  const int pyramid_level, const int halfpatch_size, float *patch);
  void insertPointIntoVoxelMap(VisualPoint *pt_new);
  void plotTrackedPoints();
  void updateFrameState(StatesGroup state);
  void projectPatchFromRefToCur(const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map);
  void updateReferencePatch(const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map);
  void precomputeReferencePatches(int level);
  void dumpDataForColmap();
  double calculateNCC(float *ref_patch, float *cur_patch, int patch_size);
  int getBestSearchLevel(const Matrix2d &A_cur_ref, const int max_level);
  V3F getInterpolatedPixel(cv::Mat img, V2D pc);

  // New row path.  rs_cfg.row_enable is the master gate; each consumer also
  // has its own switch.  projectRow returns a hard failure for non-finite,
  // behind-camera, out-of-frame or non-converged projections.
  bool rsRowActive() const;
  void configureRowTrajectoryForFrame(double image_time);
  void refreshRowTrajectoryFromState();
  paper_ports::fl2::RowProjection projectRow(
      const V3D &p_world, int border, paper_ports::fl2::FrameRsStats *stats);
  paper_ports::fl2::RowProjection projectRowReadOnly(
      const V3D &p_world, int border) const;
  bool cameraFromRowPose(const paper_ports::fl2::PoseSample &pose,
                         M3D *Rcw, V3D *Pcw, M3D *Jdpdt) const;
  SE3<double> se3FromImuPose(const M3D &R_wi, const V3D &p_wi) const;
  void attachCreationGeometry(VisualPoint *pt, Feature *ftr,
                              const paper_ports::fl2::RowProjection &projection);
  void recordColorProjection(bool valid);
  void writeRsFrameDiagnostics();

  // void resetRvizDisplay();
  // deque<VisualPoint *> map_cur_frame;
  // deque<VisualPoint *> sub_map_ray;
  // deque<VisualPoint *> sub_map_ray_fov;
  // deque<VisualPoint *> visual_sub_map_cur;
  // deque<VisualPoint *> visual_converged_point;
  // std::vector<std::vector<V3D>> sample_points;

  // PointCloudXYZI::Ptr pg_down;
  // pcl::VoxelGrid<PointType> downSizeFilter;
};
typedef std::shared_ptr<VIOManager> VIOManagerPtr;

#endif // VIO_H_