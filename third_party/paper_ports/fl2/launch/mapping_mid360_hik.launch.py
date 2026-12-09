#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""solution_d：FAST-LIVO2 对照臂启动文件。

改造自 third_party/FAST-LIVO2-ROS2/launch/mapping_mid360.launch.py：
  1. 相机是 raw bgr8，去掉 image_transport/republish 中转；
  2. 参数文件默认指向本 fork 的 config/ 下本机标定；
  3. img_time_offset 可由 launch 参数覆盖（启动脚本会先现场标定时钟偏移）；
  4. fastlivo_mapping 延迟启动，确保 parameter_blackboard 的参数服务先就绪
     （camera_loader 用 SyncParametersClient 只等 100ms，抢跑会直接抛异常）。
  5. rs_preset 只叠加 config/rs_trajectory_*.yaml，不复制/修改标定参数。
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
FORK_DIR = os.path.dirname(HERE)
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(FORK_DIR)))
SOLUTION_DIR = os.path.join(REPO_ROOT, "solution_d_fastlivo2")
DEFAULT_PARAMS = os.path.join(FORK_DIR, "config", "fastlivo2_mid360_hik.yaml")
DEFAULT_CAMERA = os.path.join(FORK_DIR, "config", "camera_hik_pinhole.yaml")
RS_PRESETS = {
    "none": None,
    "row": "rs_trajectory_row.yaml",
    "map": "rs_trajectory_map.yaml",
    "augmented": "rs_trajectory_augmented_blocked.yaml",
    "combo": "rs_trajectory_combo.yaml",
}

# vikit_common 可能是 plain CMake 装在 D/.deps/vikit，也可能来自
# fastlivo2_ws 等已 source 的工作区。仅在本地 .deps 存在时前置其库路径。
VIKIT_LIB = os.path.join(SOLUTION_DIR, ".deps", "vikit", "lib")
if not os.path.isdir(VIKIT_LIB):
    VIKIT_LIB = os.path.join(FORK_DIR, ".deps", "vikit", "lib")
_APP_ENV = dict(os.environ)
if os.path.isdir(VIKIT_LIB):
    _APP_ENV["LD_LIBRARY_PATH"] = VIKIT_LIB + ":" + _APP_ENV.get("LD_LIBRARY_PATH", "")


def _make_mapping_node(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    img_time_offset = LaunchConfiguration("img_time_offset").perform(context)
    use_respawn = LaunchConfiguration("use_respawn").perform(context)
    rs_preset = LaunchConfiguration("rs_preset").perform(context)
    rs_overlay = LaunchConfiguration("rs_params_file").perform(context)
    rs_readout = float(LaunchConfiguration("rs_readout_time_sec").perform(context))

    parameter_files = [params_file]
    if rs_overlay:
        parameter_files.append(rs_overlay)
    elif rs_preset != "none":
        if rs_preset not in RS_PRESETS or RS_PRESETS[rs_preset] is None:
            raise RuntimeError(
                "Unknown rs_preset '{}'; choose from {}".format(
                    rs_preset, ", ".join(sorted(RS_PRESETS))))
        parameter_files.append(os.path.join(FORK_DIR, "config", RS_PRESETS[rs_preset]))

    parameters = list(parameter_files)
    camera_params_file = LaunchConfiguration("camera_params_file").perform(context)
    # Also give mapping the camera overrides locally.  The installed vikit
    # version may rely on remote blackboard discovery, which is not reliable
    # under this WSL ROS domain; local overrides take precedence in its loader.
    parameters.append(camera_params_file)

    # ROS2 Humble launch can serialize a Python nested dict as a dotted key,
    # and a later --params-file can beat a direct -p override.  Write one
    # explicit nested YAML and put it last for deterministic final overrides.
    runtime_parameters = {"time_offset": {"img_time_offset": float(img_time_offset)}}
    if rs_readout >= 0.0:
        runtime_parameters["rs_trajectory"] = {"readout_time_sec": rs_readout}
    fd, runtime_file = tempfile.mkstemp(prefix="fl2_runtime_params_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        yaml.safe_dump({"/**": {"ros__parameters": runtime_parameters}}, stream,
                       default_flow_style=False)
    parameters.append(runtime_file)

    return [Node(
        package="fast_livo",
        executable="fastlivo_mapping",
        # 不设 name：LIVMapper 内部已建名为 laserMapping 的节点，
        # 设 name 会把同进程内所有节点都重映射成同名，触发 rosout 冲突告警。
        parameters=parameters,
        output="screen",
        respawn=use_respawn.lower() in ("1", "true", "yes"),
        additional_env=_APP_ENV,
    )]


def generate_launch_description():
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=DEFAULT_PARAMS,
                              description="FAST-LIVO2 主参数文件"),
        DeclareLaunchArgument("camera_params_file", default_value=DEFAULT_CAMERA,
                              description="vikit camera_loader 读取的相机参数文件"),
        DeclareLaunchArgument("img_time_offset",
                              default_value=os.environ.get("IMG_TIME_OFFSET", "0.0"),
                              description="雷达钟 - 相机钟（秒），脚本会先现场标定"),
        DeclareLaunchArgument("use_rviz", default_value="False"),
        DeclareLaunchArgument("use_respawn", default_value="False"),
        DeclareLaunchArgument(
            "rs_preset", default_value="none",
            description="none/row/map/augmented/combo; overlays rs_trajectory.* only"),
        DeclareLaunchArgument(
            "rs_params_file", default_value="",
            description="Optional explicit RS overlay YAML; overrides rs_preset"),
        DeclareLaunchArgument(
            "rs_readout_time_sec", default_value="-1.0",
            description=">=0 overrides readout_time_sec; -1 preserves YAML (0 disables row)"),

        # 相机参数走独立节点，供 vikit 的 getRemoteParam 跨节点读取
        Node(
            package="demo_nodes_cpp",
            executable="parameter_blackboard",
            name="parameter_blackboard",
            parameters=[LaunchConfiguration("camera_params_file")],
            output="screen",
        ),

        TimerAction(
            period=2.0,
            actions=[OpaqueFunction(function=_make_mapping_node)],
        ),

        Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", os.path.join(
                get_package_share_directory("fast_livo"), "rviz_cfg", "fast_livo2.rviz")],
            output="screen",
        ),
    ])
