#!/usr/bin/env python3
"""FL2 LIO/VIO split. map_mode is point-vars for FL2 LIO, cloud-proxy for external LIO."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _paths():
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        # D/launch wrapper -> D, or source package -> ws_src/fast_livo_split.
        os.path.dirname(here),
        os.path.dirname(os.path.dirname(os.path.dirname(here))),
    ]
    solution = None
    for candidate in candidates:
        if os.path.basename(candidate) == "solution_d_fastlivo2":
            solution = candidate
            break
        nested = os.path.join(candidate, "solution_d_fastlivo2")
        if os.path.isdir(nested):
            solution = nested
            break
    if solution is None:
        solution = os.getcwd()
    root = os.path.dirname(solution)
    fork = os.path.join(root, "third_party", "FAST-LIVO2-ROS2")
    params = os.path.join(fork, "config", "fastlivo2_mid360_hik.yaml")
    camera = os.path.join(fork, "config", "camera_hik_pinhole.yaml")
    vikit_lib = os.path.join(solution, ".deps", "vikit", "lib")
    return params, camera, vikit_lib


def generate_launch_description():
    default_params, default_camera, vikit_lib = _paths()
    params_file = LaunchConfiguration("params_file")
    camera_file = LaunchConfiguration("camera_params_file")
    image_offset = LaunchConfiguration("img_time_offset")
    lio_frame_topic = LaunchConfiguration("lio_frame_topic")
    image_time_topic = LaunchConfiguration("image_time_topic")

    env = dict(os.environ)
    if os.path.isdir(vikit_lib):
        env["LD_LIBRARY_PATH"] = vikit_lib + ":" + env.get("LD_LIBRARY_PATH", "")

    offset = {"time_offset": {"img_time_offset": ParameterValue(image_offset, value_type=float)}}
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("camera_params_file", default_value=default_camera),
        DeclareLaunchArgument("img_time_offset", default_value=os.environ.get("IMG_TIME_OFFSET", "0.0")),
        DeclareLaunchArgument("lio_frame_topic", default_value="/lio/fl2/frame"),
        DeclareLaunchArgument("image_time_topic", default_value="/lio/fl2/image_time"),
        Node(
            package="demo_nodes_cpp", executable="parameter_blackboard",
            name="parameter_blackboard", parameters=[camera_file], output="screen"),
        Node(
            package="fast_livo_split", executable="fl2_image_time_relay",
            parameters=[offset,
                        {"split": {"image_topic": "/left_camera/image",
                                   "image_time_topic": image_time_topic}}],
            output="screen"),
        TimerAction(period=2.0, actions=[Node(
            package="fast_livo_split", executable="fl2_lio_node",
            parameters=[params_file, offset,
                        {"split": {"vio_update_en": False,
                                   "frame_topic": lio_frame_topic,
                                   "image_time_topic": image_time_topic},
                         "time_offset": {"img_time_offset": image_offset}}],
            output="screen", additional_env=env)]),
        TimerAction(period=4.0, actions=[Node(
            package="fast_livo_split", executable="fl2_vio_node",
            parameters=[params_file, camera_file, offset,
                        {"split": {"frame_topic": lio_frame_topic,
                                   "image_time_topic": image_time_topic}}],
            output="screen", additional_env=env)]),
    ])
