#!/bin/bash
# Livox MID360 驱动独立启动器（开发板上由 livox_driver2/start.sh 收入仓库）
# 部署位置：/home/ztl/PointPanoramaTex/livox_driver2/start.sh
# 注意：visual_a_live.sh 不依赖本脚本，它内联 ros2 launch；本脚本仅用于手动单起雷达。
export ROS_DOMAIN_ID=13
# 强制点云/IMU 用宿主时钟打戳（GPS 无 fix 时设备戳为陈旧纪元）
export LIVOX_HOST_TS=1
source /opt/ros/humble/setup.bash
source install/setup.sh
taskset -c 1 ros2 launch livox_ros_driver2 msg_MID360_launch.py
