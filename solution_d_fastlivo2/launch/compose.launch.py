#!/usr/bin/env python3
"""Explicit composition entry.

lio_source=fl2       -> fl2_lio_node + optional fl2_vio_node
lio_source=ros       -> ros_lio_frame_adapter + fl2_vio_node (external LIO already running)
lio_source=superlio  -> super_lio_split_bridge + optional fl2_vio_node

visual=a_pipeline    -> D-hosted A VisualPipeline, direct correction export
visual=a             -> legacy external-A odom-delta exporter
visual=b|c           -> D-hosted B/C pipeline factor exporter
"""

import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


FACTOR_SOURCES = {
    "none": "",
    "a": "a-odom-delta",
    "a_pipeline": "a-pipeline-correction",
    "b": "b-world-points",
    "c": "c-host-rays",
}


def _perform(value, context):
    return value.perform(context) if hasattr(value, "perform") else str(value)


def validate_composition(context, source, visual, inject, enable_vio, fl2_b_inject,
                         rgb_pcd_path, rgb_camera_intrinsic):
    source = _perform(source, context)
    visual = _perform(visual, context)
    inject = _perform(inject, context).strip().lower() in ("1", "true", "yes", "on")
    enable_vio = _perform(enable_vio, context).strip().lower() in (
        "1", "true", "yes", "on")
    fl2_b_inject = _perform(fl2_b_inject, context).strip().lower() in (
        "1", "true", "yes", "on")
    rgb_pcd_path = _perform(rgb_pcd_path, context).strip()
    if rgb_pcd_path and source not in ("fl2", "superlio"):
        raise RuntimeError("rgb_pcd_path color-only mode requires lio_source=fl2 or superlio")
    if rgb_pcd_path and enable_vio:
        raise RuntimeError(
            "rgb_pcd_path is color-only; set enable_fl2_vio:=false to avoid "
            "mixing proxy VIO poses/photometric updates into the experiment")
    if rgb_pcd_path and not _perform(rgb_camera_intrinsic, context).strip():
        raise RuntimeError(
            "rgb_pcd_path requires rgb_camera_intrinsic_yaml (or "
            "camera_intrinsic_yaml) with full-resolution OpenCV K")
    if fl2_b_inject and (source != "fl2" or visual == "none"):
        raise RuntimeError(
            "fl2_b_inject=true requires lio_source=fl2 and a visual factor arm")
    if inject and source not in ("superlio", "fl2"):
        raise RuntimeError(
            "factor injection requires lio_source=superlio or lio_source=fl2")
    if visual not in FACTOR_SOURCES:
        raise RuntimeError("unsupported visual=" + visual)
    if source != "fl2" and enable_vio and visual != "none":
        # Valid, but runs an extra VIO consumer. Group tests disable it to avoid
        # CPU/memory contention; keep the explicit warning for manual runs.
        return [LogInfo(msg=(
            "注意：外部 LIO + visual 同时启动 FL2 VIO；若只测试 A/B/C 因子，"
            "可设置 enable_fl2_vio:=false。"))]
    return []


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    solution = os.path.dirname(here)
    root = os.path.dirname(solution)
    fl2 = os.path.join(root, "third_party", "FAST-LIVO2-ROS2")
    default_fl2_cfg = os.path.join(fl2, "config", "fastlivo2_mid360_hik.yaml")
    default_fl2_cam = os.path.join(fl2, "config", "camera_hik_pinhole.yaml")
    cfg = LaunchConfiguration("fl2_params_file")
    cam = LaunchConfiguration("fl2_camera_params_file")
    split_cfg = os.path.join(solution, "config", "split_example.yaml")
    empty_cfg = os.path.join(solution, "config", "empty_params.yaml")
    visual_a_cfg = os.path.join(
        root, "solution_a_lightweight", "super_livo_visual_a", "config",
        "visual_a_params.yaml")
    visual_b_cfg = os.path.join(
        root, "solution_b_tight_coupled", "super_livo_visual_b", "config",
        "visual_b_params.yaml")
    visual_c_cfg = os.path.join(
        root, "solution_c_high_precision_vio", "super_livo_visual_c", "config",
        "visual_c_params.yaml")
    visual_c_overlay = LaunchConfiguration("visual_c_overlay")
    c_overlay_param = PythonExpression([
        "'", visual_c_overlay, "' if '", visual_c_overlay,
        "' != '' else '", empty_cfg, "'"])
    default_super_cfg = os.path.join(
        root, "third_party", "Super-LIO", "src", "super_lio", "config",
        "livox_360.yaml")

    source = LaunchConfiguration("lio_source")
    super_cfg = LaunchConfiguration("super_lio_params_file")
    offset = LaunchConfiguration("img_time_offset")
    visual_offset_arg = LaunchConfiguration("visual_img_time_offset")
    visual_offset = PythonExpression([
        "'", visual_offset_arg, "' if '", visual_offset_arg,
        "' != '' else ('0.1' if '", source, "' == 'superlio' else '", offset, "')"])
    frame_topic = LaunchConfiguration("frame_topic")
    vio_frame_topic = LaunchConfiguration("vio_frame_topic")
    image_time_topic = LaunchConfiguration("image_time_topic")
    super_world_cloud = LaunchConfiguration("super_world_cloud")
    inject = LaunchConfiguration("inject")
    enable_fl2_vio = LaunchConfiguration("enable_fl2_vio")
    parity_native_image_input = LaunchConfiguration("parity_native_image_input")
    native_parity = LaunchConfiguration("native_parity")
    parity_native_output = LaunchConfiguration("parity_native_output")
    allow_b_vio = LaunchConfiguration("allow_b_vio")
    only_source_arg = LaunchConfiguration("only_source")
    factor_topic = LaunchConfiguration("factor_topic")
    factor_trace = LaunchConfiguration("factor_trace_csv")
    factor_debug = LaunchConfiguration("factor_debug_csv")
    extra_params_arg = LaunchConfiguration("extra_params_file")
    extra_overrides = PythonExpression([
        "'", extra_params_arg, "' if '", extra_params_arg,
        "' != '' else '", empty_cfg, "'"])
    max_factor_age = LaunchConfiguration("max_factor_age_s")
    factor_time_mode = LaunchConfiguration("factor_time_mode")
    max_pose_gap = LaunchConfiguration("max_pose_gap_s")
    factor_info_scale = LaunchConfiguration("factor_info_scale")
    max_dx_rot = LaunchConfiguration("max_dx_rot_rad")
    max_dx_pos = LaunchConfiguration("max_dx_pos_m")
    pcd_max_points = LaunchConfiguration("pcd_max_points")
    pcd_save_interval_frames = LaunchConfiguration("pcd_save_interval_frames")
    pcd_save_uncolored = LaunchConfiguration("pcd_save_uncolored")
    b_huber_delta_px = LaunchConfiguration("b_huber_delta_px")
    run_output = LaunchConfiguration("output_dir")
    rgb_pcd_path = LaunchConfiguration("rgb_pcd_path")
    rgb_pose_topic = LaunchConfiguration("rgb_pose_topic")
    rgb_camera_intrinsic = LaunchConfiguration("rgb_camera_intrinsic_yaml")
    rgb_intrinsic_effective = PythonExpression([
        "'", rgb_camera_intrinsic, "' if '", rgb_camera_intrinsic,
        "' != '' else '", LaunchConfiguration("camera_intrinsic_yaml"), "'"])
    rgb_camera_scale = LaunchConfiguration("rgb_camera_scale")
    rgb_pose_source_arg = LaunchConfiguration("rgb_pose_source")
    rgb_native_world = LaunchConfiguration("rgb_native_world")
    rgb_color_crop_ratio = LaunchConfiguration("rgb_color_crop_ratio")
    rgb_min_pixel_margin = LaunchConfiguration("rgb_min_pixel_margin")
    rgb_pose_source = PythonExpression([
        "'", rgb_pose_source_arg, "' if '", rgb_pose_source_arg,
        "' != 'auto' else ('frame' if '", source, "' == 'superlio' else 'odom')"])
    rgb_image_offset = PythonExpression([
        "'", visual_offset, "' if '", source, "' == 'superlio' else '", offset, "'"])
    rgb_undistort = LaunchConfiguration("rgb_undistort")
    rgb_dense_cloud_arg = LaunchConfiguration("rgb_dense_cloud_topic")
    rgb_dense_cloud_topic = PythonExpression([
        "'", rgb_dense_cloud_arg, "' if '", rgb_dense_cloud_arg,
        "' != 'auto' else ('/lio/cloud_body_dense' if '", source,
        "' == 'superlio' else '')"])
    rgb_voxel_size = LaunchConfiguration("rgb_voxel_size")
    rgb_max_depth_m = LaunchConfiguration("rgb_max_depth_m")
    visual = LaunchConfiguration("visual")
    c_depth_source = LaunchConfiguration("c_depth_source")
    c_allow_vio_depth = LaunchConfiguration("c_allow_vio_depth")
    fl2_b_inject_arg = LaunchConfiguration("fl2_b_inject")
    fl2_inject = PythonExpression([
        "'true' if '", inject, "' == 'true' or '", fl2_b_inject_arg,
        "' == 'true' else 'false'"])

    is_fl2 = PythonExpression(["'", source, "' == 'fl2'"])
    rgb_enabled = PythonExpression(["'", rgb_pcd_path, "' != ''"])
    is_ros = PythonExpression(["'", source, "' == 'ros'"])
    is_super = PythonExpression(["'", source, "' == 'superlio'"])
    run_fl2_vio = PythonExpression([
        "'", enable_fl2_vio, "' == 'true' and ('", native_parity,
        "' == 'true' or '", parity_native_image_input,
        "' != 'true') and ('", visual, "' != 'b' or '",
        allow_b_vio, "' == 'true')"])
    # Compare the raw source here: nesting the boolean PythonExpression above
    # yields Python's "True"/"False", which must not be compared to "true".
    run_image_time_relay = PythonExpression([
        "'", source, "' == 'fl2' and '", parity_native_image_input, "' != 'true'"])

    is_visual_a = PythonExpression(["'", visual, "' == 'a'"])
    is_visual_a_pipeline = PythonExpression(["'", visual, "' == 'a_pipeline'"])
    is_visual_b = PythonExpression(["'", visual, "' == 'b'"])
    is_visual_c = PythonExpression(["'", visual, "' == 'c'"])
    source_map = str(FACTOR_SOURCES)
    only_source = PythonExpression([
        source_map, ".get('", visual, "', '') if '", only_source_arg,
        "' == 'auto' else '", only_source_arg, "'"])

    common_visual = {
        "pcd.save_interval_sec": -1.0,
        "pcd.save_interval_frames": ParameterValue(
            pcd_save_interval_frames, value_type=int),
        "pcd.max_points": ParameterValue(pcd_max_points, value_type=int),
        "pcd.save_uncolored": ParameterValue(
            pcd_save_uncolored, value_type=bool),
        "pcd.save_highlight": False,
        "pcd.save_frame": False,
        "pcd.nn_color_transfer": False,
        "pcd.save_dir": run_output,
        "align.enable": False,
        "color.enable_output": False,
        "evo.pose_output_en": False,
        "image_save.img_save_en": False,
        "odom.tum_save_dir": run_output,
        "img_time_offset": visual_offset,
        "image.shm_enable": False,
        "image.max_age_sec": 0.0,
        "clock_calib_en": False,
    }
    common_export = {
        "super_livo_visual": common_visual,
        "time_offset": {"img_time_offset": offset},
        "split": {"frame_topic": frame_topic,
                  "vio_frame_topic": vio_frame_topic,
                  "image_topic": LaunchConfiguration("image_topic"),
                  "imu_topic": LaunchConfiguration("imu_topic"),
                  "factor_topic": factor_topic,
                  "export_trace_csv": LaunchConfiguration("export_trace_csv"),
                  "enable_body_color": LaunchConfiguration("enable_body_color"),
                  "cam_pose_topic": LaunchConfiguration("color_cam_pose_topic"),
                  "cam_pose_is_lidar": LaunchConfiguration("color_cam_pose_is_lidar"),
                  "only_source": only_source,
                  "b_image_max_lag_s": ParameterValue(LaunchConfiguration("b_image_max_lag_s"), value_type=float)},
        "c": {"depth_source": c_depth_source,
              "allow_vio_depth": c_allow_vio_depth},
        "calib": {
            "camera_intrinsic_yaml": LaunchConfiguration("camera_intrinsic_yaml"),
            "fast_calib_result": LaunchConfiguration("fast_calib_result")}}
    bridge_split = {
        "frame_topic": frame_topic,
        "factor_topic": factor_topic,
        "inject": inject,
        "only_source": only_source,
        "factor_trace_csv": factor_trace,
        "max_factor_age_s": max_factor_age,
        "max_pose_gap_s": ParameterValue(max_pose_gap, value_type=float),
        "factor_time_mode": factor_time_mode,
        "super_state_pose_is": LaunchConfiguration("super_state_pose_is"),
    }
    rgb_node = Node(
        package="fast_livo_split", executable="fl2_lio_rgb_node",
        condition=IfCondition(rgb_enabled),
        parameters=[cfg, cam, split_cfg, extra_overrides,
                    {"split": {"frame_topic": frame_topic,
                               "image_topic": LaunchConfiguration("image_topic"),
                               "rgb_pcd_path": rgb_pcd_path,
                               "rgb_pose_topic": rgb_pose_topic,
                               "rgb_pose_source": rgb_pose_source,
                               "rgb_dense_cloud_topic": rgb_dense_cloud_topic,
                               "rgb_camera_intrinsic_yaml": rgb_intrinsic_effective,
                               "rgb_camera_scale": rgb_camera_scale,
                               "rgb_undistort": rgb_undistort,
                               "rgb_voxel_size": rgb_voxel_size,
                               "rgb_max_depth_m": rgb_max_depth_m,
                               "rgb_native_world": rgb_native_world,
                               "rgb_color_crop_ratio": rgb_color_crop_ratio,
                               "rgb_min_pixel_margin": rgb_min_pixel_margin},
                     "time_offset": {"img_time_offset": rgb_image_offset}}],
        output="screen")
    vio = TimerAction(period=3.0, actions=[Node(
        package="fast_livo_split", executable="fl2_vio_node",
        condition=IfCondition(run_fl2_vio),
        parameters=[cfg, cam, split_cfg, extra_overrides,
                    {"split": {"frame_topic": frame_topic,
                               "vio_frame_topic": vio_frame_topic,
                               "vio_preserve_scan_geometry": ParameterValue(
                                   LaunchConfiguration("vio_preserve_scan_geometry"),
                                   value_type=bool),
                               "image_time_topic": image_time_topic,
                               "factor_topic": factor_topic,
                               "rgb_dense_cloud_topic": rgb_dense_cloud_topic,
                               "publish_image_time": is_fl2},
                     "time_offset": {"img_time_offset": offset}}],
        output="screen")])

    return LaunchDescription([
        DeclareLaunchArgument("lio_source", default_value="fl2"),
        DeclareLaunchArgument("img_time_offset", default_value="0.0",
                              description="FL2 LiDAR/image clock-domain offset"),
        DeclareLaunchArgument(
            "visual_img_time_offset", default_value="",
            description="A/B/C image capture offset; empty=0.1 for superlio, "
                        "same as img_time_offset for fl2/ros"),
        DeclareLaunchArgument("frame_topic", default_value="/lio/fl2/frame"),
        DeclareLaunchArgument("vio_frame_topic", default_value="",
                              description="Optional lightweight LioFrame topic "
                                          "for fl2_vio_node only; empty=frame_topic"),
        DeclareLaunchArgument("vio_preserve_scan_geometry", default_value="true",
                              description="Reuse old points at their original scan "
                                          "pose instead of moving them to image time"),
        DeclareLaunchArgument("point_record_dir", default_value="",
                              description="Optional in-process C++ LioFrame XYZ/body "
                                          "diagnostic capture directory"),
        DeclareLaunchArgument("lio_points_stride", default_value="2",
                              description="Record every Nth LioFrame when point_record_dir is set"),
        DeclareLaunchArgument("state_stage_csv", default_value="",
                              description="Optional fixed-ring LIO/visual state stage CSV"),
        DeclareLaunchArgument("image_topic", default_value="/left_camera/image"),
        DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument("camera_intrinsic_yaml", default_value=""),
        DeclareLaunchArgument("fast_calib_result", default_value=""),
        DeclareLaunchArgument("visual_a_params_file", default_value=visual_a_cfg),
        DeclareLaunchArgument("visual_b_params_file", default_value=visual_b_cfg),
        DeclareLaunchArgument("visual_c_params_file", default_value=visual_c_cfg),
        DeclareLaunchArgument("visual_c_overlay", default_value=""),
        DeclareLaunchArgument("image_time_topic",
                              default_value="/lio/fl2/image_time"),
        DeclareLaunchArgument("fl2_params_file", default_value=default_fl2_cfg),
        DeclareLaunchArgument("fl2_camera_params_file", default_value=default_fl2_cam),
        DeclareLaunchArgument("super_lio_params_file",
                              default_value=default_super_cfg,
                              description="Super-LIO lio.* parameter YAML"),
        DeclareLaunchArgument("super_state_pose_is", default_value="lidar",
                              description="Current Super NavState acts on LiDAR points; "
                                          "use imu only for a verified T_wi fork"),
        DeclareLaunchArgument("fl2_b_inject", default_value="false"),
        DeclareLaunchArgument("c_depth_source", default_value="lio_scan",
                              description="C metric depth: lio_scan|vio_unverified|none"),
        DeclareLaunchArgument("c_allow_vio_depth", default_value="false"),
        DeclareLaunchArgument("export_trace_csv", default_value=""),
        DeclareLaunchArgument("enable_body_color", default_value="false",
                              description="Feed LioFrame.body_cloud to B coloring"),
        DeclareLaunchArgument("color_cam_pose_topic", default_value="",
                              description="Optional odometry used only for B image sampling"),
        DeclareLaunchArgument("color_cam_pose_is_lidar", default_value="false",
                              description="Whether color_cam_pose_topic is T_wl rather than T_wi"),
        DeclareLaunchArgument("super_world_cloud", default_value="true",
                              description="Enable lio.output.map for visual world points"),
        DeclareLaunchArgument("visual", default_value="none",
                              choices=["none", "a", "a_pipeline", "b", "c"]),
        DeclareLaunchArgument("factor_topic", default_value="/lio/visual_factor"),
        DeclareLaunchArgument("inject", default_value="false"),
        DeclareLaunchArgument("enable_fl2_vio", default_value="true"),
        DeclareLaunchArgument("parity_native_image_input", default_value="false"),
        DeclareLaunchArgument("native_parity", default_value="false"),
        DeclareLaunchArgument("parity_native_output", default_value="false"),
        DeclareLaunchArgument("allow_b_vio", default_value="false",
                              description="Allow proxy VIO alongside B for color-pose diagnostics"),
        DeclareLaunchArgument("only_source", default_value="auto",
                              description="auto selects the visual arm's source; "
                                          "empty accepts all sources"),
        DeclareLaunchArgument("factor_trace_csv", default_value=""),
        DeclareLaunchArgument("factor_debug_csv", default_value="",
                              description="Optional FL2 factor H/b/covariance diagnostic CSV"),
        DeclareLaunchArgument("extra_params_file", default_value="",
                              description="Optional final YAML override file"),
        DeclareLaunchArgument("max_factor_age_s", default_value="0.20"),
        DeclareLaunchArgument("factor_time_mode", default_value="image",
                              description="image: linearize/transport at factor stamp; "
                                          "host: legacy current-host reprojection"),
        DeclareLaunchArgument("max_pose_gap_s", default_value="0.25",
                              description="Maximum adjacent-pose gap for image-time lookup"),
        DeclareLaunchArgument("factor_info_scale", default_value="1.0",
                              description="D-side visual H/b scale; not B's info cap"),
        DeclareLaunchArgument("max_dx_rot_rad", default_value="0.0",
                              description="Reject a factor above this rotation step; 0 disables"),
        DeclareLaunchArgument("max_dx_pos_m", default_value="0.0",
                              description="Reject a factor above this position step; 0 disables"),
        DeclareLaunchArgument("pcd_max_points", default_value="0",
                              description="B/A visual colored-map point cap; 0 keeps the compose default"),
        DeclareLaunchArgument("pcd_save_interval_frames", default_value="0",
                              description="Write colored shards every N colored frames; 0 only final map"),
        DeclareLaunchArgument("pcd_save_uncolored", default_value="false"),
        DeclareLaunchArgument("b_reuse_source_huber", default_value="false"),
        # true: apply one Huber from the host's current residual and do not
        #       multiply the exporter's stale per-track Huber a second time.
        # false + reuse=false: legacy double weighting remains the default until
        #       full-sequence trajectory evidence supports changing the baseline.
        DeclareLaunchArgument("b_recompute_huber", default_value="false"),
        DeclareLaunchArgument("b_huber_delta_px", default_value="3.0",
                              description="Host reprojection Huber delta in pixels; "
                                          "3.0 keeps 2-4 px inliers at full weight while "
                                          "still clipping 20-50 px outliers"),
        DeclareLaunchArgument("b_iterations", default_value="1"),
        DeclareLaunchArgument("b_anchor_age_inflation", default_value="false"),
        DeclareLaunchArgument("b_anchor_age_scale_s", default_value="20.0"),
        DeclareLaunchArgument("b_map_outlier_min_excess_px", default_value="0.0"),
        DeclareLaunchArgument("factor_queue_depth", default_value="1"),
        DeclareLaunchArgument("fl2_lio_launch_prefix", default_value=""),
        DeclareLaunchArgument("b_info_ratio", default_value="0.0"),
        DeclareLaunchArgument("b_prior_cov_inflation", default_value="1.0"),
        DeclareLaunchArgument("b_image_max_lag_s", default_value="0.0"),
        DeclareLaunchArgument("subscribe_imu_propagate", default_value="false"),
        DeclareLaunchArgument("full_state_cross_coupling", default_value="false"),
        DeclareLaunchArgument("output_dir",
                              default_value=os.environ.get(
                                  "OUT", "/tmp/fl2_compose_" + str(int(time.time()))),
                              description="D-side logs/trajectory output directory"),
        DeclareLaunchArgument("rgb_pcd_path", default_value="",
                              description="Enable FL2 color-only map output at this path; "
                                          "requires enable_fl2_vio:=false"),
        DeclareLaunchArgument("rgb_pose_topic",
                              default_value="/lio/fl2/post_visual_odom",
                              description="Odometry used when rgb_pose_source=odom"),
        DeclareLaunchArgument("rgb_pose_source", default_value="auto",
                              description="auto: frame for superlio, odom for fl2; "
                                          "frame uses each LioFrame's T_wi"),
        DeclareLaunchArgument("rgb_dense_cloud_topic", default_value="auto",
                              description="Dense body cloud for RGB projection; auto "
                                          "uses /lio/cloud_body_dense for superlio and "
                                          "disables it for fl2. Empty disables the dense "
                                          "subscription and keeps frame/world clouds; "
                                          "an explicit topic enables dense matching."),
        DeclareLaunchArgument("rgb_camera_intrinsic_yaml", default_value="",
                              description="Full-resolution OpenCV camera YAML; defaults "
                                          "to camera_intrinsic_yaml when empty"),
        DeclareLaunchArgument("rgb_camera_scale", default_value="0.5",
                              description="Scale applied once to the OpenCV K; bag images "
                                          "are 640x512 for Retail"),
        DeclareLaunchArgument("rgb_undistort", default_value="true",
                              description="Undistort images with the OpenCV K/D before "
                                          "pinhole projection; false reproduces raw FL2"),
        DeclareLaunchArgument("rgb_voxel_size", default_value="0.0",
                              description="World voxel size; 0 keeps every accepted "
                                          "projected observation without merging"),
        DeclareLaunchArgument("rgb_max_depth_m", default_value="80.0",
                              description="Maximum camera depth; 0 removes the far "
                                          "limit while retaining z>0 and image bounds"),
        DeclareLaunchArgument("rgb_native_world", default_value="false",
                              description="Project unchanged world XYZ with the "
                                          "image-time pose, matching native FL2"),
        DeclareLaunchArgument("rgb_color_crop_ratio", default_value="1.0"),
        DeclareLaunchArgument("rgb_min_pixel_margin", default_value="1"),
        OpaqueFunction(function=validate_composition,
                       args=[source, visual, inject, enable_fl2_vio,
                             fl2_b_inject_arg, rgb_pcd_path,
                             rgb_intrinsic_effective]),
        LogInfo(msg=["composition: lio=", source, " visual=", visual,
                     " inject=", inject, " fl2_vio=", enable_fl2_vio,
                     " visual_img_time_offset=", visual_offset,
                     " only_source=", only_source]),
        # vikit::camera_loader still reads this blackboard by absolute node
        # name. Keep it alive for fl2_vio_node; direct parameter loading is
        # not a substitute because loadFromRosNs() does not read node-local
        # ROS parameter files passed only to fl2_vio_node.
        Node(package="demo_nodes_cpp", executable="parameter_blackboard",
             name="parameter_blackboard",
             condition=IfCondition(run_fl2_vio),
             parameters=[cam], output="screen"),
        Node(package="fast_livo_split", executable="fl2_image_time_relay",
             condition=IfCondition(run_image_time_relay),
             parameters=[{"split": {"image_topic": "/left_camera/image",
                                    "image_time_topic": image_time_topic},
                          "time_offset": {"img_time_offset": offset}}],
             output="screen"),
        Node(package="fast_livo_split", executable="fl2_lio_node",
             condition=IfCondition(is_fl2),
             prefix=LaunchConfiguration("fl2_lio_launch_prefix"),
             parameters=[cfg, cam, split_cfg, extra_overrides,
                         {"parity": {"native_image_input": ParameterValue(
                                         parity_native_image_input, value_type=bool)},
                          "split": {"vio_update_en": False,
                                    "frame_topic": frame_topic,
                                    "vio_frame_topic": vio_frame_topic,
                                    "point_record_dir": LaunchConfiguration("point_record_dir"),
                                    "point_record_stride": ParameterValue(
                                        LaunchConfiguration("lio_points_stride"),
                                        value_type=int),
                                    "state_stage_csv": LaunchConfiguration("state_stage_csv"),
                                    "image_time_topic": image_time_topic,
                                    "fl2_b_inject": fl2_inject,
                                    "factor_topic": factor_topic,
                                    "only_source": only_source,
                                    "factor_debug_csv": factor_debug,
                                    "max_factor_age_s": ParameterValue(max_factor_age, value_type=float),
                                    "factor_time_mode": factor_time_mode,
                                    "max_pose_gap_s": ParameterValue(max_pose_gap, value_type=float),
                                    "factor_info_scale": ParameterValue(factor_info_scale, value_type=float),
                                    "max_dx_rot_rad": ParameterValue(max_dx_rot, value_type=float),
                                    "max_dx_pos_m": ParameterValue(max_dx_pos, value_type=float),
                                    "b_reuse_source_huber": LaunchConfiguration("b_reuse_source_huber"),
                                    "b_recompute_huber": LaunchConfiguration("b_recompute_huber"),
                                    "b_huber_delta_px": ParameterValue(
                                        b_huber_delta_px, value_type=float),
                                    "b_iterations": ParameterValue(LaunchConfiguration("b_iterations"), value_type=int),
                                    "b_anchor_age_inflation": LaunchConfiguration("b_anchor_age_inflation"),
                                    "b_anchor_age_scale_s": ParameterValue(LaunchConfiguration("b_anchor_age_scale_s"), value_type=float),
                                    "b_map_outlier_min_excess_px": ParameterValue(LaunchConfiguration("b_map_outlier_min_excess_px"), value_type=float),
                                    "factor_queue_depth": ParameterValue(LaunchConfiguration("factor_queue_depth"), value_type=int),
                                    "b_info_ratio": ParameterValue(LaunchConfiguration("b_info_ratio"), value_type=float),
                                    "b_prior_cov_inflation": ParameterValue(LaunchConfiguration("b_prior_cov_inflation"), value_type=float),
                                    "subscribe_imu_propagate": LaunchConfiguration("subscribe_imu_propagate"),
                                    "full_state_cross_coupling": LaunchConfiguration("full_state_cross_coupling"),
                                    "parity_native_output": ParameterValue(
                                        parity_native_output, value_type=bool),
                                    "factor_trace_csv": factor_trace},
                          "time_offset": {"img_time_offset": offset}}],
             output="screen"),
        Node(package="fast_livo_split", executable="ros_lio_frame_adapter",
             condition=IfCondition(is_ros),
             parameters=[split_cfg, {"output_topic": frame_topic}],
             output="screen"),
        Node(package="super_livo_split_bridge", executable="super_lio_split_bridge",
             condition=IfCondition(is_super),
             parameters=[super_cfg, split_cfg, extra_overrides,
                         {"split": bridge_split,
                          "lio.output.map": super_world_cloud}],
             output="screen"),
        Node(package="visual_factor_adapters", executable="a_odom_factor_exporter",
             condition=IfCondition(is_visual_a),
             parameters=[split_cfg, {"split": {"factor_topic": factor_topic}}],
             output="screen"),
        Node(package="visual_factor_adapters", executable="a_pipeline_factor_exporter",
             condition=IfCondition(is_visual_a_pipeline),
             parameters=[LaunchConfiguration("visual_a_params_file"),
                         split_cfg, common_export, extra_overrides],
             output="screen"),
        Node(package="visual_factor_adapters", executable="b_factor_exporter",
             condition=IfCondition(is_visual_b),
             parameters=[LaunchConfiguration("visual_b_params_file"),
                         split_cfg, common_export, extra_overrides],
             output="screen"),
        Node(package="visual_factor_adapters", executable="c_factor_exporter",
             condition=IfCondition(is_visual_c),
             parameters=[LaunchConfiguration("visual_c_params_file"),
                         c_overlay_param, split_cfg, super_cfg,
                         common_export, extra_overrides],
             output="screen"),
        rgb_node,
        vio,
    ])
