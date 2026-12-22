# ============================================================================
# 方案 B 统一包启动脚本（ROS2 launch）
# ----------------------------------------------------------------------------
# 启动单体可执行文件 visual_b_app：同一进程内运行 Super-LIO 主干与方案 B
# 视觉支路（持久锚点 / 光度 holdout ESKF 更新 / 在线着色 / 可选旋转细化）。
# ============================================================================
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    lio_params_file = LaunchConfiguration('lio_params_file')
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('super_livo_visual_b'), 'config',
             'visual_lite_ntu_eee03.yaml']
        ),
        description='方案 B 参数文件路径',
    )
    declare_lio_params = DeclareLaunchArgument(
        'lio_params_file',
        default_value='',
        description='可选 Super-LIO 主干参数文件路径（空则仅使用方案 B 配置）',
    )

    parameters = [params_file]
    visual_b_app = Node(
        package='super_livo_visual_b',
        executable='visual_b_app',
        name='super_lio',
        output='screen',
        parameters=parameters,
    )

    return LaunchDescription([
        declare_params,
        declare_lio_params,
        visual_b_app,
    ])
