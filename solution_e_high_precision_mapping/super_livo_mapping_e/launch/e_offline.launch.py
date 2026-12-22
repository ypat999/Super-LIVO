from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("command", default_value="audit"),
        DeclareLaunchArgument("bag", default_value=""),
        DeclareLaunchArgument("config", default_value=""),
        DeclareLaunchArgument("calibration", default_value=""),
        DeclareLaunchArgument("trajectory", default_value=""),
        DeclareLaunchArgument("output", default_value="/home/ywj/slam_data/output/e_20261214"),
        ExecuteProcess(
            cmd=[
                "ros2", "run", "super_livo_mapping_e", "e_mapping",
                LaunchConfiguration("command"),
                "--bag", LaunchConfiguration("bag"),
                "--config", LaunchConfiguration("config"),
                "--calibration", LaunchConfiguration("calibration"),
                "--trajectory", LaunchConfiguration("trajectory"),
                "--output", LaunchConfiguration("output"),
            ],
            output="screen",
        ),
    ])
