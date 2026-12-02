import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory("super_livo_visual_c"),
        "config",
        "visual_c_params.yaml",
    )

    visual_c_node = Node(
        package="super_livo_visual_c",
        executable="visual_c_app",
        name="visual_c_app",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([visual_c_node])
