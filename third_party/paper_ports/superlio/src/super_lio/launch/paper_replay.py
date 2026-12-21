import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('super_lio')
    base = LaunchConfiguration('base_config')
    paper = LaunchConfiguration('paper_config')
    debug_dir = LaunchConfiguration('debug_dir')
    extra = LaunchConfiguration('extra_config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'base_config',
            default_value=os.path.join(pkg, 'config', 'livox_360_drone.yaml')),
        DeclareLaunchArgument(
            'paper_config',
            default_value=os.path.join(pkg, 'config', 'paper_dalio.yaml')),
        DeclareLaunchArgument('debug_dir', default_value=''),
        DeclareLaunchArgument('extra_config', default_value=''),
        Node(
            package='super_lio',
            executable='super_lio_node',
            name='super_lio_node',
            output='screen',
            parameters=[base, paper, extra, {
                'use_sim_time': True,
                'paper.debug_dir': debug_dir,
            }],
            arguments=['--ros-args', '--log-level', 'info'],
        ),
    ])
