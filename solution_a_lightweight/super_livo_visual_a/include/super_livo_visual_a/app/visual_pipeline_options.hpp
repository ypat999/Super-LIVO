#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_a/pipeline/visual_pipeline.hpp"

namespace superlivo_a::ros {

inline std::string visualParam(const std::string& name) {
  return "super_livo_visual." + name;
}

template <typename T>
T getOrDeclare(rclcpp::Node& node, const std::string& name, const T& def) {
  if (node.has_parameter(name)) {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, def);
}

/// 把 ROS 参数映射成普通配置结构体。
/// 参数名与默认值与已删除的旧 VisualANode 逐项一致，因此同一份 yaml 可以直接复用。
inline superlivo_a::VisualPipelineOptions loadPipelineOptions(rclcpp::Node& node) {
  superlivo_a::VisualPipelineOptions opt;

  // ---- 相机内参 / 畸变 / 外参 ----
  opt.intrinsics.width = getOrDeclare<int>(node, visualParam("cam_width"), 640);
  opt.intrinsics.height = getOrDeclare<int>(node, visualParam("cam_height"), 512);
  opt.intrinsics.fx = getOrDeclare<double>(node, visualParam("cam_fx"), 646.78);
  opt.intrinsics.fy = getOrDeclare<double>(node, visualParam("cam_fy"), 646.66);
  opt.intrinsics.cx = getOrDeclare<double>(node, visualParam("cam_cx"), 313.46);
  opt.intrinsics.cy = getOrDeclare<double>(node, visualParam("cam_cy"), 261.40);
  opt.distortion = getOrDeclare<std::vector<double>>(
      node, visualParam("cam_d"), std::vector<double>{-0.076160, 0.123001, -0.00113, 0.000251});
  opt.Rcl = getOrDeclare<std::vector<double>>(
      node, visualParam("Rcl"), std::vector<double>{1, 0, 0, 0, 1, 0, 0, 0, 1});
  opt.Pcl = getOrDeclare<std::vector<double>>(node, visualParam("Pcl"), std::vector<double>{0, 0, 0});
  opt.img_time_offset = getOrDeclare<double>(node, visualParam("img_time_offset"), 0.1);

  // ---- 在线时间偏差估计（实验项，默认关闭） ----
  auto& tb = opt.temporal_bias;
  tb.enabled = getOrDeclare<bool>(node, visualParam("temporal_bias.enabled"), false);
  tb.min_frames = std::max(
      4, getOrDeclare<int>(node, visualParam("temporal_bias.min_frames"), 20));
  tb.max_frames = std::max(
      tb.min_frames,
      getOrDeclare<int>(node, visualParam("temporal_bias.max_frames"), 40));
  tb.max_wait_frames = std::max(
      tb.max_frames,
      getOrDeclare<int>(node, visualParam("temporal_bias.max_wait_frames"), 200));
  tb.min_tracks = std::max(
      4, getOrDeclare<int>(node, visualParam("temporal_bias.min_tracks"), 25));
  tb.min_flow_px =
      getOrDeclare<double>(node, visualParam("temporal_bias.min_flow_px"), 0.8);
  tb.min_curve_range_px = getOrDeclare<double>(
      node, visualParam("temporal_bias.min_curve_range_px"), 0.10);
  tb.min_improvement_px = getOrDeclare<double>(
      node, visualParam("temporal_bias.min_improvement_px"), 0.05);
  tb.max_best_residual_px = std::max(
      0.5, getOrDeclare<double>(node, visualParam("temporal_bias.max_best_residual_px"),
                                3.0));
  tb.search_min_ms =
      getOrDeclare<double>(node, visualParam("temporal_bias.search_min_ms"), -15.0);
  tb.search_max_ms =
      getOrDeclare<double>(node, visualParam("temporal_bias.search_max_ms"), 25.0);
  tb.search_step_ms = std::max(
      0.25, getOrDeclare<double>(node, visualParam("temporal_bias.search_step_ms"), 1.0));
  tb.max_stability_ms = getOrDeclare<double>(
      node, visualParam("temporal_bias.max_stability_ms"), 2.5);
  tb.stability_window = std::max(
      4, getOrDeclare<int>(node, visualParam("temporal_bias.stability_window"), 5));
  tb.max_pose_extrapolation_s = std::max(
      0.0, getOrDeclare<double>(node,
                                visualParam("temporal_bias.max_pose_extrapolation_s"),
                                0.04));
  tb.extrapolate_pose = getOrDeclare<bool>(
      node, visualParam("temporal_bias.extrapolate_pose"), true);
  if (!tb.enabled) tb.extrapolate_pose = false;

  // ---- 运行档位 / 调试 / CPU 隔离 ----
  opt.runtime_mode = getOrDeclare<std::string>(node, visualParam("runtime.mode"), "production");
  if (opt.runtime_mode == "production" || opt.runtime_mode == "color-only") {
    opt.visual_localization_enabled = false;
  } else if (opt.runtime_mode == "visual-debug") {
    opt.visual_localization_enabled = true;
  } else {
    RCLCPP_ERROR(node.get_logger(),
                 "非法 runtime.mode=%s；可选 production/color-only/visual-debug",
                 opt.runtime_mode.c_str());
    throw std::invalid_argument("invalid runtime.mode");
  }
  opt.color_output_enabled = getOrDeclare<bool>(node, visualParam("color.enable_output"), true);
  opt.color_fault_mode = getOrDeclare<int>(node, visualParam("color.fault_mode"), 0);
  opt.color_fault_save_block_sec =
      getOrDeclare<double>(node, visualParam("color.fault_save_block_sec"), 2.0);
  opt.color_fault_color_block_sec =
      getOrDeclare<double>(node, visualParam("color.fault_color_block_sec"), 0.20);
  opt.color_undistort_enabled =
      getOrDeclare<bool>(node, visualParam("color.undistort"), true);
  opt.color_raw_distorted_sampling =
      getOrDeclare<bool>(node, visualParam("color.raw_distorted_sampling"), false);
  opt.debug_enable = getOrDeclare<bool>(node, visualParam("debug.enable"), false);
  opt.debug_visual = opt.debug_enable && getOrDeclare<bool>(node, visualParam("debug.visual"), false);
  opt.debug_pose = opt.debug_enable && getOrDeclare<bool>(node, visualParam("debug.pose"), false);
  opt.debug_pose_trace_csv =
      getOrDeclare<std::string>(node, visualParam("debug.pose_trace_csv"), "");
  opt.persistent_anchor_enabled =
      getOrDeclare<bool>(node, visualParam("anchor.enable"), false);
  auto& ao = opt.anchor;
  ao.keep_sec = getOrDeclare<double>(node, visualParam("anchor.keep_sec"), ao.keep_sec);
  ao.max_anchors = getOrDeclare<int>(node, visualParam("anchor.max_anchors"), ao.max_anchors);
  ao.mismatch_streak = getOrDeclare<int>(node, visualParam("anchor.mismatch_streak"), ao.mismatch_streak);
  ao.recovery_success_frames = getOrDeclare<int>(node, visualParam("anchor.recovery_success_frames"), ao.recovery_success_frames);
  ao.verification_frames = getOrDeclare<int>(node, visualParam("anchor.verification_frames"), ao.verification_frames);
  ao.warn_pixel_error = getOrDeclare<double>(node, visualParam("anchor.warn_pixel_error"), ao.warn_pixel_error);
  ao.recovery_pixel_error = getOrDeclare<double>(node, visualParam("anchor.recovery_pixel_error"), ao.recovery_pixel_error);
  ao.sigma_anchor_m = getOrDeclare<double>(node, visualParam("anchor.sigma_anchor_m"), ao.sigma_anchor_m);
  ao.age_sigma_rate = getOrDeclare<double>(node, visualParam("anchor.age_sigma_rate"), ao.age_sigma_rate);
  ao.degraded_variance_scale = getOrDeclare<double>(node, visualParam("anchor.degraded_variance_scale"), ao.degraded_variance_scale);
  ao.pending_variance_scale = getOrDeclare<double>(node, visualParam("anchor.pending_variance_scale"), ao.pending_variance_scale);
  ao.allow_candidate_constraints = getOrDeclare<bool>(node, visualParam("anchor.allow_candidate_constraints"), ao.allow_candidate_constraints);
  opt.anchor_trace_csv = getOrDeclare<std::string>(node, visualParam("anchor.trace_csv"), "");

  // ---- 导航降级 / 恢复 / 跳变防护（实验层，默认完全旁路） ----
  auto& ns = opt.navigation_safety;
  ns.enable = getOrDeclare<bool>(node, visualParam("navigation.enable"), false);
  ns.failure_frames = getOrDeclare<int>(node, visualParam("navigation.failure_frames"), ns.failure_frames);
  ns.visual_timeout_sec = getOrDeclare<double>(node, visualParam("navigation.visual_timeout_sec"), ns.visual_timeout_sec);
  ns.recovery_cooldown_sec = getOrDeclare<double>(node, visualParam("navigation.recovery_cooldown_sec"), ns.recovery_cooldown_sec);
  ns.recovery_frames = getOrDeclare<int>(node, visualParam("navigation.recovery_frames"), ns.recovery_frames);
  ns.recovery_ramp_frames = getOrDeclare<int>(node, visualParam("navigation.recovery_ramp_frames"), ns.recovery_ramp_frames);
  ns.holdout_min_blocks = getOrDeclare<int>(node, visualParam("navigation.holdout_min_blocks"), ns.holdout_min_blocks);
  ns.holdout_stride = getOrDeclare<int>(node, visualParam("navigation.holdout_stride"), ns.holdout_stride);
  ns.max_holdout_rmse_px = getOrDeclare<double>(node, visualParam("navigation.max_holdout_rmse_px"), ns.max_holdout_rmse_px);
  ns.holdout_max_worsen_ratio = getOrDeclare<double>(node, visualParam("navigation.holdout_max_worsen_ratio"), ns.holdout_max_worsen_ratio);
  ns.recovery_initial_scale = getOrDeclare<double>(node, visualParam("navigation.recovery_initial_scale"), ns.recovery_initial_scale);
  ns.max_rot_step_rad = getOrDeclare<double>(node, visualParam("navigation.max_rot_step_rad"), ns.max_rot_step_rad);
  ns.max_pos_step_m = getOrDeclare<double>(node, visualParam("navigation.max_pos_step_m"), ns.max_pos_step_m);
  ns.reject_rot_step_rad = getOrDeclare<double>(node, visualParam("navigation.reject_rot_step_rad"), ns.reject_rot_step_rad);
  ns.reject_pos_step_m = getOrDeclare<double>(node, visualParam("navigation.reject_pos_step_m"), ns.reject_pos_step_m);
  ns.max_rot_rate_rad_s = getOrDeclare<double>(node, visualParam("navigation.max_rot_rate_rad_s"), ns.max_rot_rate_rad_s);
  ns.max_pos_rate_m_s = getOrDeclare<double>(node, visualParam("navigation.max_pos_rate_m_s"), ns.max_pos_rate_m_s);
  ns.max_cum_rot_rad = getOrDeclare<double>(node, visualParam("navigation.max_cum_rot_rad"), ns.max_cum_rot_rad);
  ns.max_cum_pos_m = getOrDeclare<double>(node, visualParam("navigation.max_cum_pos_m"), ns.max_cum_pos_m);
  opt.navigation_trace_csv = getOrDeclare<std::string>(node, visualParam("navigation.trace_csv"), "");
  opt.host_timing_csv = getOrDeclare<std::string>(node, visualParam("debug.host_timing_csv"), "");
  opt.visual_timing_csv = getOrDeclare<std::string>(node, visualParam("debug.visual_timing_csv"), "");
  opt.color_submit_timing_csv = getOrDeclare<std::string>(node, visualParam("debug.color_submit_timing_csv"), "");

  opt.debug_texture_dump =
      opt.debug_enable && getOrDeclare<bool>(node, visualParam("debug.texture_dump"), false);
  opt.debug_timing = opt.debug_enable && getOrDeclare<bool>(node, visualParam("debug.timing"), false);
  opt.cpu_set = getOrDeclare<std::string>(node, visualParam("runtime.cpu_set"), "");
  const bool inject = getOrDeclare<bool>(node, visualParam("inject"), true);
  const bool reinject = getOrDeclare<bool>(node, visualParam("update.reinject"), false);
  RCLCPP_INFO(node.get_logger(), "[LoadOptions] inject=%d reinject=%d", inject ? 1 : 0,
              reinject ? 1 : 0);
  if (inject && reinject) {
    RCLCPP_ERROR(node.get_logger(),
                 "super_livo_visual.inject 与 update.reinject 不能同时为 true");
    throw std::invalid_argument("inject/reinject conflict");
  }

  // ---- 前端 ----
  opt.klt.backend = getOrDeclare<std::string>(node, visualParam("klt.backend"), "klt");
  opt.klt.dis_preset = getOrDeclare<std::string>(node, visualParam("klt.dis_preset"), "medium");
  opt.klt.patch_mode = getOrDeclare<std::string>(node, visualParam("klt.patch_mode"), "off");
  opt.klt.patch_half_size = getOrDeclare<int>(node, visualParam("klt.patch_half_size"), 5);
  opt.klt.patch_ncc_threshold = getOrDeclare<double>(node, visualParam("klt.patch_ncc_threshold"), 0.80);
  opt.klt.patch_search_radius = getOrDeclare<int>(node, visualParam("klt.patch_search_radius"), 12);
  opt.klt.patch_max_gap_frames = getOrDeclare<int>(node, visualParam("klt.patch_max_gap_frames"), 3);
  opt.klt.patch_peak_margin = getOrDeclare<double>(node, visualParam("klt.patch_peak_margin"), 0.03);
  opt.klt.long_term_fusion = getOrDeclare<bool>(node, visualParam("klt.long_term_fusion"), false);
  opt.klt.long_term_window = getOrDeclare<int>(node, visualParam("klt.long_term_window"), 10);
  opt.klt.long_term_fb_threshold = getOrDeclare<double>(node, visualParam("klt.long_term_fb_threshold"), 1.0);
  opt.klt.long_term_agreement_px = getOrDeclare<double>(node, visualParam("klt.long_term_agreement_px"), 2.0);
  opt.klt.long_term_weight = getOrDeclare<double>(node, visualParam("klt.long_term_weight"), 0.5);
  opt.klt.max_features = getOrDeclare<int>(node, visualParam("klt.max_features"), 150);
  opt.window_ba.enabled = getOrDeclare<bool>(node, visualParam("window_ba.enabled"), false);
  opt.window_ba_apply_correction =
      getOrDeclare<bool>(node, visualParam("window_ba.apply_correction"), false);
  opt.window_ba_max_apply_rot_deg =
      getOrDeclare<double>(node, visualParam("window_ba.max_apply_rot_deg"), 1.0);
  opt.window_ba_max_apply_trans_m =
      getOrDeclare<double>(node, visualParam("window_ba.max_apply_trans_m"), 0.05);
  opt.window_ba.history_frames = getOrDeclare<int>(node, visualParam("window_ba.history_frames"), 10);
  opt.window_ba.current_prior_sigma_trans_m = getOrDeclare<double>(node, visualParam("window_ba.current_sigma_trans_m"), 0.20);
  opt.window_ba.current_prior_sigma_rot_deg = getOrDeclare<double>(node, visualParam("window_ba.current_sigma_rot_deg"), 2.0);
  opt.window_ba.max_iterations = getOrDeclare<int>(node, visualParam("window_ba.max_iterations"), 20);
  opt.klt.pyramid_levels = getOrDeclare<int>(node, visualParam("klt.pyramid_levels"), 3);
  opt.klt.min_distance = getOrDeclare<double>(node, visualParam("klt.min_distance"), 10.0);
  opt.klt.fb_error_threshold = getOrDeclare<double>(node, visualParam("klt.fb_error_threshold"), 1.0);
  // 前后向一致性校验：开启时每帧多做一次反向 LK（约前端一半开销），
  // 仅用于剔除错匹配。默认关闭，需要校准时再打开。
  opt.klt.use_backward_check = getOrDeclare<bool>(node, visualParam("klt.use_backward_check"), false);
  opt.klt.min_track_length = getOrDeclare<int>(node, visualParam("klt.min_track_length"), 3);
  opt.klt.trace_window = getOrDeclare<int>(node, visualParam("klt.trace_window"), 5);
  opt.klt.use_fast = getOrDeclare<bool>(node, visualParam("klt.use_fast"), true);
  opt.klt.fast_threshold = getOrDeclare<int>(node, visualParam("klt.fast_threshold"), 20);
  opt.klt.quality_level = getOrDeclare<double>(node, visualParam("klt.quality_level"), 0.01);
  opt.klt.lk_window = getOrDeclare<int>(node, visualParam("klt.lk_window"), 21);
  opt.klt.fast_grid_enable =
      getOrDeclare<bool>(node, visualParam("klt.fast_grid_enable"), false);
  opt.klt.fast_grid_cols =
      getOrDeclare<int>(node, visualParam("klt.fast_grid_cols"), 4);
  opt.klt.fast_grid_rows =
      getOrDeclare<int>(node, visualParam("klt.fast_grid_rows"), 4);
  opt.klt.max_new_per_frame =
      getOrDeclare<int>(node, visualParam("klt.max_new_per_frame"), 0);
  // 实验项（默认关闭）：相邻帧 PyrLK 使用 RGB 三通道联合跟踪。
  opt.klt.joint_rgb_klt =
      getOrDeclare<bool>(node, visualParam("klt.joint_rgb_klt"), false);
  opt.klt.joint_lk_window =
      getOrDeclare<int>(node, visualParam("klt.joint_lk_window"), 31);
  opt.klt.joint_lk_max_level =
      getOrDeclare<int>(node, visualParam("klt.joint_lk_max_level"), 3);
  opt.klt.joint_b_channel =
      getOrDeclare<bool>(node, visualParam("klt.joint_b_channel"), false);
  opt.klt.max_lk_error =
      getOrDeclare<double>(node, visualParam("klt.max_lk_error"), 0.0);
  opt.klt.verify_enable =
      getOrDeclare<bool>(node, visualParam("klt.verify_enable"), false);
  opt.klt.verify_patch_radius =
      getOrDeclare<int>(node, visualParam("klt.verify_patch_radius"), 3);
  opt.klt.verify_lssd_threshold =
      getOrDeclare<double>(node, visualParam("klt.verify_lssd_threshold"), 0.55);
  // 跟踪 ROI：只检测/保留图像中心 crop_ratio×宽高窗口内的特征（1.0=全幅）。
  // 与着色 ROI（color.crop_ratio）独立，可"中心跟踪 + 全图染色"。
  opt.klt.crop_ratio = getOrDeclare<double>(node, visualParam("klt.crop_ratio"), 1.0);

  // ---- 稀疏体素 patch 特征地图（默认启用，非诊断模式）----
  opt.voxel_patch_enabled =
      getOrDeclare<bool>(node, visualParam("voxel_patch.enable"), true);
  opt.voxel_patch_diagnostic =
      getOrDeclare<bool>(node, visualParam("voxel_patch.diagnostic"), false);
  opt.voxel_patch_trace_csv =
      getOrDeclare<std::string>(node, visualParam("voxel_patch.trace_csv"), "");
  opt.voxel_patch_insert_use_refined_world = getOrDeclare<bool>(
      node, visualParam("voxel_patch.insert_use_refined_world"), false);
  opt.voxel_patch_pose_refine_enable = getOrDeclare<bool>(
      node, visualParam("voxel_patch.pose_refine.enable"), false);
  opt.voxel_patch_pose_refine_anchor_only = getOrDeclare<bool>(
      node, visualParam("voxel_patch.pose_refine.anchor_only"), false);
  opt.voxel_patch_pose_refine_smooth_tau_sec = getOrDeclare<double>(
      node, visualParam("voxel_patch.pose_refine.smooth_tau_sec"), 0.0);
  auto& vpr = opt.voxel_patch_pose_refine;
  vpr.min_matches = getOrDeclare<int>(
      node, visualParam("voxel_patch.pose_refine.min_matches"), vpr.min_matches);
  vpr.max_iterations = getOrDeclare<int>(
      node, visualParam("voxel_patch.pose_refine.max_iterations"), vpr.max_iterations);
  vpr.robust_px = getOrDeclare<double>(
      node, visualParam("voxel_patch.pose_refine.robust_px"), vpr.robust_px);
  vpr.max_rms_px = getOrDeclare<double>(
      node, visualParam("voxel_patch.pose_refine.max_rms_px"), vpr.max_rms_px);
  vpr.max_pos_m = getOrDeclare<double>(
      node, visualParam("voxel_patch.pose_refine.max_pos_m"), vpr.max_pos_m);
  vpr.max_rot_rad =
      getOrDeclare<double>(node,
                           visualParam("voxel_patch.pose_refine.max_rot_deg"),
                           vpr.max_rot_rad * 180.0 / M_PI) *
      M_PI / 180.0;
  vpr.prior_pos_sigma_m = getOrDeclare<double>(
      node, visualParam("voxel_patch.pose_refine.prior_pos_sigma_m"),
      vpr.prior_pos_sigma_m);
  vpr.prior_rot_sigma_rad =
      getOrDeclare<double>(
          node, visualParam("voxel_patch.pose_refine.prior_rot_sigma_deg"),
          vpr.prior_rot_sigma_rad * 180.0 / M_PI) *
      M_PI / 180.0;
  vpr.min_depth = getOrDeclare<double>(
      node, visualParam("voxel_patch.pose_refine.min_depth"), vpr.min_depth);
  auto& vp = opt.voxel_patch;
  vp.voxel_size = getOrDeclare<double>(node, visualParam("voxel_patch.voxel_size"), vp.voxel_size);
  vp.patch_half_size = getOrDeclare<int>(node, visualParam("voxel_patch.patch_half_size"), vp.patch_half_size);
  vp.search_radius = getOrDeclare<int>(node, visualParam("voxel_patch.search_radius"), vp.search_radius);
  vp.adaptive_search_m = getOrDeclare<double>(
      node, visualParam("voxel_patch.adaptive_search_m"), vp.adaptive_search_m);
  vp.adaptive_search_min_px = getOrDeclare<int>(
      node, visualParam("voxel_patch.adaptive_search_min_px"), vp.adaptive_search_min_px);
  vp.adaptive_search_max_px = getOrDeclare<int>(
      node, visualParam("voxel_patch.adaptive_search_max_px"), vp.adaptive_search_max_px);
  vp.normal_warp = getOrDeclare<bool>(
      node, visualParam("voxel_patch.normal_warp"), vp.normal_warp);
  vp.normal_gate_cos = getOrDeclare<double>(
      node, visualParam("voxel_patch.normal_gate_cos"), vp.normal_gate_cos);
  vp.normal_warp_min_change = getOrDeclare<double>(
      node, visualParam("voxel_patch.normal_warp_min_change"),
      vp.normal_warp_min_change);
  vp.ncc_threshold = getOrDeclare<double>(node, visualParam("voxel_patch.ncc_threshold"), vp.ncc_threshold);
  vp.peak_margin = getOrDeclare<double>(node, visualParam("voxel_patch.peak_margin"), vp.peak_margin);
  vp.min_peak_separation = getOrDeclare<double>(
      node, visualParam("voxel_patch.min_peak_separation"), vp.min_peak_separation);
  vp.max_residual_px = getOrDeclare<double>(
      node, visualParam("voxel_patch.max_residual_px"), vp.max_residual_px);
  vp.min_distance_px = getOrDeclare<double>(
      node, visualParam("voxel_patch.min_distance_px"), vp.min_distance_px);
  vp.min_texture_std = getOrDeclare<double>(
      node, visualParam("voxel_patch.min_texture_std"), vp.min_texture_std);
  vp.max_saturated_ratio = getOrDeclare<double>(
      node, visualParam("voxel_patch.max_saturated_ratio"), vp.max_saturated_ratio);
  vp.max_entries = getOrDeclare<int>(node, visualParam("voxel_patch.max_entries"), vp.max_entries);
  vp.min_depth = getOrDeclare<double>(node, visualParam("voxel_patch.min_depth"), vp.min_depth);
  vp.max_depth = getOrDeclare<double>(node, visualParam("voxel_patch.max_depth"), vp.max_depth);
  vp.min_track_age = getOrDeclare<int>(
      node, visualParam("voxel_patch.min_track_age"), vp.min_track_age);
  vp.enable_spatial_cull = getOrDeclare<bool>(
      node, visualParam("voxel_patch.enable_spatial_cull"), vp.enable_spatial_cull);
  vp.spatial_cell_size = getOrDeclare<double>(
      node, visualParam("voxel_patch.spatial_cell_size"), vp.spatial_cell_size);
  vp.pre_dedup_px = getOrDeclare<double>(
      node, visualParam("voxel_patch.pre_dedup_px"), vp.pre_dedup_px);
  vp.long_term_age_sec = getOrDeclare<double>(
      node, visualParam("voxel_patch.long_term_age_sec"), vp.long_term_age_sec);
  vp.long_term_only = getOrDeclare<bool>(
      node, visualParam("voxel_patch.long_term_only"), vp.long_term_only);
  vp.canonical_patch_enable = getOrDeclare<bool>(
      node, visualParam("voxel_patch.canonical_patch_enable"),
      vp.canonical_patch_enable);
  vp.canonical_patch_half_size = getOrDeclare<int>(
      node, visualParam("voxel_patch.canonical_patch_half_size"),
      vp.canonical_patch_half_size);
  vp.canonical_spacing_m = getOrDeclare<double>(
      node, visualParam("voxel_patch.canonical_spacing_m"),
      vp.canonical_spacing_m);
  vp.canonical_update_min_cos = getOrDeclare<double>(
      node, visualParam("voxel_patch.canonical_update_min_cos"),
      vp.canonical_update_min_cos);
  vp.canonical_update_cos_margin = getOrDeclare<double>(
      node, visualParam("voxel_patch.canonical_update_cos_margin"),
      vp.canonical_update_cos_margin);
  vp.canonical_update_max_anchor_dist = getOrDeclare<double>(
      node, visualParam("voxel_patch.canonical_update_max_anchor_dist"),
      vp.canonical_update_max_anchor_dist);
  vp.canonical_update_max_count = getOrDeclare<int>(
      node, visualParam("voxel_patch.canonical_update_max_count"),
      vp.canonical_update_max_count);
  vp.canonical_match_min_cos = getOrDeclare<double>(
      node, visualParam("voxel_patch.canonical_match_min_cos"),
      vp.canonical_match_min_cos);
  vp.canonical_match_fallback_raw = getOrDeclare<bool>(
      node, visualParam("voxel_patch.canonical_match_fallback_raw"),
      vp.canonical_match_fallback_raw);
  vp.canonical_match_prefer_raw = getOrDeclare<bool>(
      node, visualParam("voxel_patch.canonical_match_prefer_raw"),
      vp.canonical_match_prefer_raw);
  vp.canonical_match_pick_best = getOrDeclare<bool>(
      node, visualParam("voxel_patch.canonical_match_pick_best"),
      vp.canonical_match_pick_best);
  vp.multi_ref_enable = getOrDeclare<bool>(
      node, visualParam("voxel_patch.multi_ref_enable"), vp.multi_ref_enable);
  vp.multi_ref_max = getOrDeclare<int>(
      node, visualParam("voxel_patch.multi_ref_max"), vp.multi_ref_max);
  vp.ref_occlusion_enable = getOrDeclare<bool>(
      node, visualParam("voxel_patch.ref_occlusion_enable"), vp.ref_occlusion_enable);
  vp.ref_occlusion_max_depth_ratio = getOrDeclare<double>(
      node, visualParam("voxel_patch.ref_occlusion_max_depth_ratio"),
      vp.ref_occlusion_max_depth_ratio);
  vp.ref_occlusion_radius_m = getOrDeclare<double>(
      node, visualParam("voxel_patch.ref_occlusion_radius_m"),
      vp.ref_occlusion_radius_m);

  // ---- FL2 normal_en 对应：LiDAR 体素平面法向先验 ----
  opt.lidar_normal_prior = getOrDeclare<bool>(
      node, visualParam("depth.normal_prior"), opt.lidar_normal_prior);
  opt.lidar_normal_voxel_size = getOrDeclare<double>(
      node, visualParam("depth.normal_voxel_size"), opt.lidar_normal_voxel_size);
  opt.lidar_normal_min_points = getOrDeclare<int>(
      node, visualParam("depth.normal_min_points"), opt.lidar_normal_min_points);
  opt.lidar_normal_planarity = getOrDeclare<double>(
      node, visualParam("depth.normal_planarity"), opt.lidar_normal_planarity);

  // ---- 深度关联 ----
  opt.depth.pixel_radius = getOrDeclare<int>(node, visualParam("depth.pixel_radius"), 3);
  opt.depth.search_radius = getOrDeclare<double>(node, visualParam("depth.search_radius"), 0.3);
  opt.depth.min_depth = getOrDeclare<double>(node, visualParam("depth.min_depth"), 0.5);
  opt.depth.max_depth = getOrDeclare<double>(node, visualParam("depth.max_depth"), 80.0);
  opt.depth.max_neighbors = getOrDeclare<int>(node, visualParam("depth.max_neighbors"), 5);
  opt.depth.anchor_window = getOrDeclare<int>(node, visualParam("depth.anchor_window"), 5);
  opt.depth.single_point_anchor =
      getOrDeclare<bool>(node, visualParam("depth.single_point_anchor"), false);
  opt.dynamic_filter.enable =
      getOrDeclare<bool>(node, visualParam("dynamic.filter_enable"), false);
  opt.dynamic_filter.max_speed_mps =
      getOrDeclare<double>(node, visualParam("dynamic.max_speed_mps"), 1.5);
  opt.dynamic_filter.min_dt_sec =
      getOrDeclare<double>(node, visualParam("dynamic.min_dt_sec"), 0.05);
  opt.dynamic_filter.max_keep_sec =
      getOrDeclare<double>(node, visualParam("dynamic.max_keep_sec"), 2.0);
  opt.depth.ray_plane_enable =
      getOrDeclare<bool>(node, visualParam("depth.ray_plane_enable"), false);
  opt.depth.ray_plane_min_neighbors =
      getOrDeclare<int>(node, visualParam("depth.ray_plane_min_neighbors"), 3);
  opt.depth.ray_plane_max_rms_m =
      getOrDeclare<double>(node, visualParam("depth.ray_plane_max_rms_m"), 0.10);
  opt.depth.ray_plane_min_cos =
      getOrDeclare<double>(node, visualParam("depth.ray_plane_min_cos"), 0.15);
  opt.depth.ray_plane_max_depth_delta_ratio =
      getOrDeclare<double>(node, visualParam("depth.ray_plane_max_depth_delta_ratio"), 0.25);
  opt.depth.ray_plane_covariance_enable =
      getOrDeclare<bool>(node, visualParam("depth.ray_plane_covariance_enable"), false);
  opt.depth.ray_plane_sigma_m =
      getOrDeclare<double>(node, visualParam("depth.ray_plane_sigma_m"), 0.03);

  // ---- 重投影 ----
  opt.reproj.huber_delta = getOrDeclare<double>(node, visualParam("reproj.huber_delta"), 1.0);
  opt.reproj.min_constraints = getOrDeclare<int>(node, visualParam("reproj.min_constraints"), 8);
  opt.reproj.max_pixel_error = getOrDeclare<double>(node, visualParam("reproj.max_pixel_error"), 8.0);
  opt.reproj.min_track_age = getOrDeclare<int>(node, visualParam("reproj.min_track_age"), 0);
  opt.reproj.sigma_pix = getOrDeclare<double>(node, visualParam("reproj.sigma_pix"), 1.5);
  opt.reproj.sigma_anchor = getOrDeclare<double>(node, visualParam("reproj.sigma_anchor"), 0.05);
  opt.reproj.use_lidar_covariance =
      getOrDeclare<bool>(node, visualParam("reproj.use_lidar_covariance"), false);
  opt.reproj.use_lidar_normal =
      getOrDeclare<bool>(node, visualParam("reproj.use_lidar_normal"), false);
  opt.reproj.voxel_patch_variance_scale = getOrDeclare<double>(
      node, visualParam("reproj.voxel_patch_variance_scale"), 1.0);

  // ---- 门控 ----
  opt.gate.min_tracked_features = getOrDeclare<int>(node, visualParam("gate.min_tracked_features"), 30);
  opt.gate.max_reprojection_rmse = getOrDeclare<double>(node, visualParam("gate.max_reprojection_rmse"), 2.0);
  opt.gate.min_spread = getOrDeclare<double>(node, visualParam("gate.min_spread"), 0.15);
  opt.gate.max_condition = getOrDeclare<double>(node, visualParam("gate.max_condition"), 1.0e3);
  opt.gate.assist_weight = getOrDeclare<double>(node, visualParam("gate.assist_weight"), 0.3);
  opt.gate.high_weight = getOrDeclare<double>(node, visualParam("gate.high_weight"), 0.8);
  opt.gate.assist_degeneracy = getOrDeclare<double>(node, visualParam("gate.assist_degeneracy"), 0.3);
  opt.gate.high_degeneracy = getOrDeclare<double>(node, visualParam("gate.high_degeneracy"), 0.7);
  opt.gate_cond_lo = getOrDeclare<double>(node, visualParam("gate.cond_lo"),
                                          superlivo_common::DegeneracyScale{}.cond_lo);
  opt.gate_cond_hi = getOrDeclare<double>(node, visualParam("gate.cond_hi"),
                                          superlivo_common::DegeneracyScale{}.cond_hi);
  opt.degen_timeout = getOrDeclare<double>(node, visualParam("gate.degen_timeout"),
                                           superlivo_common::DegeneracyScale{}.timeout_sec);

  // ---- 视觉更新 ----
  opt.update.enable = getOrDeclare<bool>(node, visualParam("update.enable"), true);
  opt.update.max_dx_norm = getOrDeclare<double>(node, visualParam("update.max_dx_norm"), 0.5);
  opt.update.prior_rot_sigma = getOrDeclare<double>(node, visualParam("update.prior_rot_sigma"), 0.02);
  opt.update.prior_pos_sigma = getOrDeclare<double>(node, visualParam("update.prior_pos_sigma"), 0.05);
  opt.update.directional_prior_en =
      getOrDeclare<bool>(node, visualParam("update.directional_prior_en"), true);
  opt.update.prior_pos_sigma_healthy =
      getOrDeclare<double>(node, visualParam("update.prior_pos_sigma_healthy"), 0.005);
  opt.update.prior_pos_sigma_degen =
      getOrDeclare<double>(node, visualParam("update.prior_pos_sigma_degen"), 1.0);
  opt.offset_decay_en = getOrDeclare<bool>(node, visualParam("update.offset_decay_en"), true);
  opt.offset_decay_rate = getOrDeclare<double>(node, visualParam("update.offset_decay_rate"), 1.0);
  opt.reinject = reinject;
  opt.reinject_max_pos_m =
      getOrDeclare<double>(node, visualParam("update.reinject_max_pos_m"), 0.03);
  opt.reinject_max_rot_rad =
      getOrDeclare<double>(node, visualParam("update.reinject_max_rot_rad"), 0.0087266);
  opt.reinject_decay_tau_sec =
      getOrDeclare<double>(node, visualParam("update.reinject_decay_tau_sec"), 5.0);

  // ---- 实时性控制 ----
  // 视觉抽帧：1=每帧都算，2=隔帧（10 Hz -> 5 Hz）。图像仍全部用于彩色点云。
  opt.visual_decimate = getOrDeclare<int>(node, visualParam("visual.decimate"), 1);
  // 输入排队时延上限（秒）：超过则丢弃图像/点云事件，防止队列无限积压。
  opt.max_queue_latency = getOrDeclare<double>(node, visualParam("visual.max_queue_latency"), 0.5);
  // Offline/full-archive runs may retain stale body-cloud events instead of
  // dropping their geometry. Live operation keeps the bounded-queue default.
  opt.preserve_stale_cloud =
      getOrDeclare<bool>(node, visualParam("color.preserve_stale_cloud"), false);

  // ---- 彩色点云 ----
  opt.color_use_own_odom = getOrDeclare<bool>(node, visualParam("color.use_own_odom"), false);
  opt.color_geometry_use_own_odom = getOrDeclare<bool>(
      node, visualParam("color.geometry_use_own_odom"), false);
  opt.color_use_factor_pose =
      getOrDeclare<bool>(node, visualParam("color.use_factor_pose"), false);
  opt.color_tum_pose_source =
      getOrDeclare<bool>(node, visualParam("color.tum_pose_source"), false);
  opt.color_tum_pose_file =
      getOrDeclare<std::string>(node, visualParam("color.tum_pose_file"), "");
  // 着色位姿光度精修（帧间直接法，姿态 3 DoF），默认关，保持旧行为。
  opt.photo_refine = getOrDeclare<bool>(node, visualParam("color.photo_refine"), false);
  opt.photo_refine_geometry =
      getOrDeclare<bool>(node, visualParam("color.photo_refine_geometry"), false);
  opt.photo_pyr_levels = getOrDeclare<int>(node, visualParam("color.photo_pyr_levels"), 3);
  opt.photo_max_iter = getOrDeclare<int>(node, visualParam("color.photo_max_iter"), 6);
  opt.photo_ema_tau = getOrDeclare<double>(node, visualParam("color.photo_ema_tau"), 1.0);
  opt.photo_map_anchor = getOrDeclare<bool>(node, visualParam("color.photo_map_anchor"), false);
  opt.photo_map_geometry =
      getOrDeclare<bool>(node, visualParam("color.photo_map_geometry"), true);
  opt.photo_anchor_pcd = getOrDeclare<std::string>(node, visualParam("color.photo_anchor_pcd"), "");
  opt.texture_dump_dir = getOrDeclare<std::string>(node, visualParam("texture_dump.dir"), "");
  opt.texture_dump_stride = getOrDeclare<int>(node, visualParam("texture_dump.stride"), 0);
  opt.color_pose_diag_csv =
      getOrDeclare<std::string>(node, visualParam("color.feature_pose_diag_csv"), "");
  opt.color_pose_dump_dir =
      getOrDeclare<std::string>(node, visualParam("color.pose_dump_dir"), "");
  opt.color_feature_pose_refine =
      getOrDeclare<bool>(node, visualParam("color.feature_pose_refine"), false);
  opt.color_feature_backend =
      getOrDeclare<std::string>(node, visualParam("color.feature_backend"), "klt");
  opt.surf_hessian_threshold =
      getOrDeclare<double>(node, visualParam("color.surf_hessian_threshold"), 100.0);
  opt.surf_n_octaves = getOrDeclare<int>(node, visualParam("color.surf_n_octaves"), 4);
  opt.surf_match_ratio =
      getOrDeclare<double>(node, visualParam("color.surf_match_ratio"), 0.78);
  opt.surf_geometry_gate_px =
      getOrDeclare<double>(node, visualParam("color.surf_geometry_gate_px"), 15.0);
  opt.surf_max_features = getOrDeclare<int>(node, visualParam("color.surf_max_features"), 600);
  opt.surf_ransac_px = getOrDeclare<double>(node, visualParam("color.surf_ransac_px"), 4.0);
  opt.surf_min_matches = getOrDeclare<int>(node, visualParam("color.surf_min_matches"), 20);
  opt.surf_min_inliers = getOrDeclare<int>(node, visualParam("color.surf_min_inliers"), 15);
  opt.surf_min_holdout = getOrDeclare<int>(node, visualParam("color.surf_min_holdout"), 8);
  opt.color_anchor_window =
      getOrDeclare<int>(node, visualParam("color.feature_anchor_window"), 5);
  opt.color_anchor_max_reproj_px =
      getOrDeclare<double>(node, visualParam("color.feature_max_reproj_px"), 9.0);
  opt.color_anchor_min_ncc =
      getOrDeclare<double>(node, visualParam("color.feature_min_ncc"), 0.65);
  opt.color_anchor_rebind_distance =
      getOrDeclare<double>(node, visualParam("color.feature_rebind_distance"), 0.5);
  opt.texture_refine = getOrDeclare<bool>(node, visualParam("texture_refine.enable"), false);
  opt.texture_prior_rot_sigma =
      getOrDeclare<double>(node, visualParam("texture_refine.prior_rot_sigma"), 0.02);
  opt.texture_prior_pos_sigma =
      getOrDeclare<double>(node, visualParam("texture_refine.prior_pos_sigma"), 0.05);
  opt.texture_max_rot_rad =
      getOrDeclare<double>(node, visualParam("texture_refine.max_rot_rad"), 0.005);
  opt.texture_max_trans_m =
      getOrDeclare<double>(node, visualParam("texture_refine.max_trans_m"), 0.03);
  opt.texture_min_holdout =
      getOrDeclare<int>(node, visualParam("texture_refine.min_holdout"), 12);
  opt.texture_min_improve_ratio =
      getOrDeclare<double>(node, visualParam("texture_refine.min_improve_ratio"), 0.02);
  opt.texture_max_holdout_rmse_px =
      getOrDeclare<double>(node, visualParam("texture_refine.max_holdout_rmse_px"), 12.0);
  opt.texture_optimize_translation =
      getOrDeclare<bool>(node, visualParam("texture_refine.optimize_translation"), true);
  opt.color_pose_optimize_translation =
      getOrDeclare<bool>(node, visualParam("color.feature_optimize_translation"), false);
  opt.color_pose_min_holdout_improve_ratio =
      getOrDeclare<double>(node, visualParam("color.feature_min_holdout_improve_ratio"), 0.10);
  opt.color_pose_max_holdout_rmse_px =
      getOrDeclare<double>(node, visualParam("color.feature_max_holdout_rmse_px"), 9.0);
  opt.color_pose_min_holdout_gain_px =
      getOrDeclare<double>(node, visualParam("color.feature_min_holdout_gain_px"), 0.25);
  opt.use_exposure_pose = getOrDeclare<bool>(node, visualParam("visual.use_exposure_pose"), true);
  opt.require_exact_exposure_pose = getOrDeclare<bool>(
      node, visualParam("visual.require_exact_exposure_pose"), true);
  opt.fallback_lio_on_pose_timeout = getOrDeclare<bool>(
      node, visualParam("color.fallback_lio_on_pose_timeout"), false);
  opt.wait_future_pose_s = getOrDeclare<double>(
      node, visualParam("visual.wait_future_pose_s"), 0.25);
  opt.colorizer.sync.max_offset = getOrDeclare<double>(node, visualParam("color.sync_max_offset"), 0.02);
  opt.colorizer.sync.use_exposure_mid =
      getOrDeclare<bool>(node, visualParam("color.use_exposure_mid"), true);
  opt.colorizer.occlusion.depth_tolerance =
      getOrDeclare<double>(node, visualParam("color.depth_tolerance"), 0.1);
  opt.colorizer.occlusion.check_depth_edges =
      getOrDeclare<bool>(node, visualParam("color.check_depth_edges"), true);
  opt.colorizer.occlusion.edge_threshold =
      getOrDeclare<double>(node, visualParam("color.edge_threshold"), 0.5);
  opt.colorizer.occlusion.edge_reject_far_only =
      getOrDeclare<bool>(node, visualParam("color.edge_reject_far_only"), false);
  opt.colorizer.rgb.bilinear = getOrDeclare<bool>(node, visualParam("color.bilinear"), true);
  opt.colorizer.rgb.keep_best_quality =
      getOrDeclare<bool>(node, visualParam("color.keep_best_quality"), true);
  opt.colorizer.rgb.min_quality = getOrDeclare<float>(node, visualParam("color.min_quality"), 0.2F);
  opt.colorizer.rgb.patch_radius = getOrDeclare<int>(node, visualParam("color.patch_radius"), 0);
  opt.colorizer.rgb.patch_color_tol =
      getOrDeclare<float>(node, visualParam("color.patch_color_tol"), 20.0F);
  // FL2 兼容取色：官方只做视场判断 + 双线性采样，不做遮挡/深度边缘/高光过滤，
  // 也不做 A 的时间中位数与体素去重。仅用于单变量对照，默认 false。
  const bool fl2_color_compat =
      getOrDeclare<bool>(node, visualParam("color.fl2_compat"), false);
  if (fl2_color_compat) {
    opt.colorizer.occlusion.depth_tolerance = 1.0e9;
    opt.colorizer.occlusion.check_depth_edges = false;
    opt.colorizer.rgb.min_quality = 0.0F;
    opt.colorizer.rgb.overexposed_min = 0;
    opt.colorizer.rgb.highlight_merge = true;
    opt.median_voxel_size = 0.0F;
    opt.map_dedup_voxel = 0.0F;
  }
  // 亮背景过滤：min(R,G,B) > 该值的像素不染色（0=关）。天空点转投未染色地图。
  opt.colorizer.rgb.overexposed_min =
      fl2_color_compat ? 0 : getOrDeclare<int>(node, visualParam("color.overexposed_min"), 225);
  // 高光并入：过曝像素保留原色直接进主点云（默认开）；false = 分流到高光点云。
  opt.colorizer.rgb.highlight_merge =
      fl2_color_compat || getOrDeclare<bool>(node, visualParam("color.highlight_merge"), true);
  // 着色 ROI：只对图像中心 crop_ratio×宽高窗口内的点染色（1.0=全幅）。
  // 跟踪/建图不受影响，仅收窄取色视野，避开画面边缘像质差/畸变。
  opt.colorizer.projector.crop_ratio =
      getOrDeclare<double>(node, visualParam("color.crop_ratio"), 1.0);

  // ---- 落盘 ----
  opt.pcd_save_dir =
      getOrDeclare<std::string>(node, visualParam("pcd.save_dir"), "/home/ywj/slam_data/pcd");
  // 输出点云上限：0=无限（默认）。voxmap 上限由 Super-LIO 的 lio 参数控制。
  opt.max_colored_map_points = static_cast<std::size_t>(
      getOrDeclare<int>(node, visualParam("pcd.max_points"), 0));
  opt.median_voxel_size = fl2_color_compat
      ? 0.0F
      : static_cast<float>(getOrDeclare<double>(node, visualParam("pcd.median_voxel_size"), 0.01));
  opt.median_outlier_distance = fl2_color_compat
      ? 0.0
      : getOrDeclare<double>(node, visualParam("pcd.median_outlier_distance"), 0.0);
  opt.median_min_count =
      getOrDeclare<int>(node, visualParam("pcd.median_min_count"), 3);
  opt.online_map_reproject_max_points =
      getOrDeclare<int>(node, visualParam("pcd.online_map_reproject_max_points"), 0);
  opt.online_map_reproject_radius = static_cast<float>(getOrDeclare<double>(
      node, visualParam("pcd.online_map_reproject_radius"), 12.0));
  opt.online_map_reproject_voxel = static_cast<float>(getOrDeclare<double>(
      node, visualParam("pcd.online_map_reproject_voxel"), 0.05));
  opt.adaptive_color_fusion = !fl2_color_compat &&
      getOrDeclare<bool>(node, visualParam("pcd.adaptive_color_fusion"), false);
  opt.adaptive_high_grad =
      static_cast<float>(getOrDeclare<double>(node, visualParam("pcd.adaptive_high_grad"), 100.0));
  opt.adaptive_disagree =
      static_cast<float>(getOrDeclare<double>(node, visualParam("pcd.adaptive_disagree"), 20.0));
  // 已建图区域去重体素（米）：0=关闭。开启后同一 dVox 体素先到先得，
  // 静置期精确点不被走动段（帧内 ~1.3cm 去畸变残差散布）重复涂花。
  opt.map_dedup_voxel = fl2_color_compat
      ? 0.0F
      : static_cast<float>(getOrDeclare<double>(node, visualParam("pcd.map_dedup_voxel"), 0.0));
  // 分片落盘：每 N 个彩色帧异步写一个增量 PCD（0 = 只在退出时写整图）。
  opt.pcd_save_interval_frames = static_cast<std::size_t>(
      getOrDeclare<int>(node, visualParam("pcd.save_interval_frames"), 0));
  // 按时间分片（秒）：与帧数分片等价，只是触发条件是墙钟，便于照搬 Super-LIO
  // lio.map.save_interval 的 5 s 习惯。0 = 关闭。
  opt.pcd_shard_interval_sec =
      getOrDeclare<double>(node, visualParam("pcd.shard_interval_sec"), 0.0);
  // 未染色点云同节奏落盘（uncolored_%05zu.pcd + 退出时整图），默认开。
  opt.save_uncolored = getOrDeclare<bool>(node, visualParam("pcd.save_uncolored"), false);
  // 高光点云：因采样像素为高光而未着色的点单独落盘（highlight_%05zu.pcd +
  // 退出时整图 super_livo_visual_a_highlight.pcd），不再计入未染色，默认开。
  opt.save_highlight = getOrDeclare<bool>(node, visualParam("pcd.save_highlight"), false);
  // 高光点并入主彩色点云（默认 false；开启后高光不再单独成文件）。
  opt.merge_highlight_into_colored =
      getOrDeclare<bool>(node, visualParam("pcd.merge_highlight_into_colored"), false);
  // 每个彩色分片附带同编号的去畸变相机帧 frame_%05zu.jpg，默认开。
  opt.save_frame_jpg = getOrDeclare<bool>(node, visualParam("pcd.save_frame"), false);
  opt.save_source_sweep_index =
      getOrDeclare<bool>(node, visualParam("pcd.save_source_sweep_index"), true);
  // 未染色点云最近邻染色：退出时每个未染色点在彩色地图中找最近彩色点，
  // 半径内借其色、超界保留灰色，另存 super_livo_visual_a_nn_colored.pcd。
  opt.nn_color_transfer = getOrDeclare<bool>(node, visualParam("pcd.nn_color_transfer"), false);
  opt.nn_color_transfer_max_dist =
      getOrDeclare<double>(node, visualParam("pcd.nn_color_transfer_max_dist"), 0.10);
  // 体素邻域密度剪枝（落盘前，默认关）：压制稀疏悬浮杂点。
  opt.voxel_outlier_filter =
      getOrDeclare<bool>(node, visualParam("color.voxel_outlier_filter"), false);
  opt.voxel_outlier_min_nb =
      getOrDeclare<int>(node, visualParam("color.voxel_outlier_min_nb"), 6);

  // ---- 轨迹 / 图像落盘（与 FAST-LIVO2 的 evo / image_save 同口径） ----
  // 轨迹：<evo.save_dir>/<evo.seq_name>.txt，TUM 格式，每行
  //       timestamp tx ty tz qx qy qz qw（camera_init 系下 LiDAR 位姿）。
  // 图像：<image_save.dir>/<timestamp>.png，时间戳固定 6 位小数。
  // 目录留空时分别落到 pcd.save_dir 与 <pcd.save_dir>/image。
  opt.pose_output_en = getOrDeclare<bool>(node, visualParam("evo.pose_output_en"), false);
  opt.pose_save_dir = getOrDeclare<std::string>(node, visualParam("evo.save_dir"), "");
  opt.pose_seq_name = getOrDeclare<std::string>(node, visualParam("evo.seq_name"), "scene_move");
  opt.pose_save_interval = getOrDeclare<int>(node, visualParam("evo.interval"), 1);
  opt.img_save_en = getOrDeclare<bool>(node, visualParam("image_save.img_save_en"), false);
  opt.img_save_dir = getOrDeclare<std::string>(node, visualParam("image_save.dir"), "");
  opt.img_save_interval = getOrDeclare<int>(node, visualParam("image_save.interval"), 1);
  // 按时间抽帧（秒）：>0 时优先于 image_save.interval，用于稳定 1 张/秒。
  opt.img_save_interval_sec =
      getOrDeclare<double>(node, visualParam("image_save.interval_sec"), 0.0);
  // 延时计时（仿 lio.eva.timer 口径）：[Img->VisOdom] / [Img->VisCloud]
  opt.timing_en = opt.debug_timing ||
                  (opt.debug_enable && getOrDeclare<bool>(node, visualParam("timing"), false));

  // ---- 标定源覆盖（各取所长，最高优先级）----
  // camera_intrinsic.yaml 提供内参+畸变，FAST-Calib 结果提供外参 Rcl/Pcl；
  // 读取成功则覆盖上面数据集 yaml 的对应项，失败/路径为空则沿用 yaml（非标数据集兜底）。
  {
    const std::string intr_path =
        getOrDeclare<std::string>(node, visualParam("calib.camera_intrinsic_yaml"), "");
    const std::string fast_path =
        getOrDeclare<std::string>(node, visualParam("calib.fast_calib_result"), "");
    superlivo_common::CalibrationData intr_data;
    superlivo_common::CalibrationData fast_data;
    if (!intr_path.empty()) {
      std::string err;
      if (!superlivo_common::loadCameraIntrinsic(intr_path, intr_data, err)) {
        RCLCPP_WARN(node.get_logger(), "标定：读取 %s 失败（%s），内参回退数据集 yaml",
                    intr_path.c_str(), err.c_str());
      }
    }
    if (!fast_path.empty()) {
      std::string err;
      if (!superlivo_common::loadFastCalib(fast_path, fast_data, err)) {
        RCLCPP_WARN(node.get_logger(), "标定：读取 %s 失败（%s），外参回退数据集 yaml",
                    fast_path.c_str(), err.c_str());
      }
    }
    const auto calib = superlivo_common::mergeCalibration(intr_data, fast_data);
    if (calib.has_intrinsics) {
      if (calib.width > 0) opt.intrinsics.width = calib.width;
      if (calib.height > 0) opt.intrinsics.height = calib.height;
      opt.intrinsics.fx = calib.fx;
      opt.intrinsics.fy = calib.fy;
      opt.intrinsics.cx = calib.cx;
      opt.intrinsics.cy = calib.cy;
      opt.distortion = calib.distortion;
      RCLCPP_INFO(node.get_logger(),
                  "标定：内参生效于 %s（%dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f）",
                  intr_data.has_intrinsics ? intr_path.c_str() : fast_path.c_str(),
                  opt.intrinsics.width, opt.intrinsics.height, opt.intrinsics.fx,
                  opt.intrinsics.fy, opt.intrinsics.cx, opt.intrinsics.cy);
    }
    if (calib.has_extrinsics) {
      opt.Rcl = calib.Rcl;
      opt.Pcl = calib.Pcl;
      RCLCPP_INFO(node.get_logger(), "标定：外参 Rcl/Pcl 生效于 %s", fast_path.c_str());
    }
  }

  // 启动自检：分支式 YAML 一旦键名/层级写错会静默退回默认值，这里把关键项打出来。
  RCLCPP_INFO(node.get_logger(),
              "视觉参数：相机 %dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f "
              "img_time_offset=%.3f pcd=%s",
              opt.intrinsics.width, opt.intrinsics.height, opt.intrinsics.fx,
              opt.intrinsics.fy, opt.intrinsics.cx, opt.intrinsics.cy,
              opt.img_time_offset, opt.pcd_save_dir.c_str());
  if (opt.Rcl.size() == 9 && opt.Pcl.size() == 3) {
    RCLCPP_INFO(node.get_logger(),
                "最终相机<-LiDAR Rcl=[%.9f %.9f %.9f; %.9f %.9f %.9f; "
                "%.9f %.9f %.9f] Pcl=[%.9f %.9f %.9f]",
                opt.Rcl[0], opt.Rcl[1], opt.Rcl[2],
                opt.Rcl[3], opt.Rcl[4], opt.Rcl[5],
                opt.Rcl[6], opt.Rcl[7], opt.Rcl[8],
                opt.Pcl[0], opt.Pcl[1], opt.Pcl[2]);
  } else {
    RCLCPP_WARN(node.get_logger(),
                "最终 Rcl/Pcl 不完整（R=%zu P=%zu）；投影将使用单位外参",
                opt.Rcl.size(), opt.Pcl.size());
  }
  return opt;
}

}  // namespace superlivo_a::ros
