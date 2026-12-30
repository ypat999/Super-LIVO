#!/bin/bash
# 实时监看：bright 序列 + 方案 A（着色位姿光度精修）。
# 注意：不能让 ros2 bag play --loop 循环——传感器时间戳会跳回起点，
# LIO 会刷 "imu loop back, clear buffer" 并把状态打乱。这里改成每轮
# 重启节点 + 单次播放，时间戳始终单调。
set +u
REPO=/home/ywj/git/Super-LIVO
BAG=${BAG:-/home/ywj/slam_data/livo_bag/Bright_Screen_Wall}

source /opt/ros/humble/setup.bash
source "$REPO/third_party/Super-LIO/install/setup.bash"
source "$REPO/build/install/setup.bash"

export RMW_IMPLEMENTATION=${RMW_IMPL:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93}
export A_PUB_MIN_INTERVAL=${A_PUB_MIN_INTERVAL:-1.0}
unset ROS_LOCALHOST_ONLY

APP_ARGS=(--ros-args
  --params-file "$REPO/config/retail_lio.yaml"
  --params-file "$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml"
  -p lio.sc_pgo.enable:=false -p lio.map.save_map:=false
  -p super_livo_visual.cam_width:=1280
  -p super_livo_visual.cam_height:=1024
  -p super_livo_visual.cam_fx:=1293.56944
  -p super_livo_visual.cam_fy:=1293.3155
  -p super_livo_visual.cam_cx:=626.91359
  -p super_livo_visual.cam_cy:=522.799224
  -p super_livo_visual.image.max_age_sec:=0.0
  -p super_livo_visual.clock_calib_en:=false
  -p super_livo_visual.timing:=false
  -p super_livo_visual.pcd.save_dir:=/tmp/live_bright_a_pcd
  -p super_livo_visual.pcd.save_interval_sec:=30.0)

if [ "${PHOTO:-1}" = "1" ]; then
  APP_ARGS+=(-p super_livo_visual.color.photo_refine:=true)
fi

mkdir -p /tmp/live_bright_a_pcd
NODE_PID=""
cleanup() {
  trap - EXIT INT TERM
  [ -n "$NODE_PID" ] && kill -9 "$NODE_PID" 2>/dev/null
  pkill -9 -f 'visual_a_[a]pp' 2>/dev/null
  pkill -9 -f 'ros2 bag [p]lay' 2>/dev/null
  exit 0
}
trap cleanup EXIT INT TERM

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 彩色点云=/super_livo_visual_a/colored_cloud（约 ${A_PUB_MIN_INTERVAL}s 一帧）"
echo "轮次: 重启节点 + 单次播放；日志 /tmp/live_bright_a.log"

while true; do
  ros2 run super_livo_visual_a visual_a_app "${APP_ARGS[@]}" \
    > /tmp/live_bright_a.log 2>&1 &
  NODE_PID=$!
  sleep 6
  ros2 bag play "$BAG" --rate 1.0 --disable-keyboard-controls \
    --topics /livox/lidar /livox/imu /left_camera/image \
    < /dev/null > /tmp/live_bright_a_play.log 2>&1
  sleep 2
  kill -9 "$NODE_PID" 2>/dev/null
  wait "$NODE_PID" 2>/dev/null
  NODE_PID=""
  echo "[$(date +%H:%M:%S)] 一轮结束，重启节点"
  sleep 2
done
