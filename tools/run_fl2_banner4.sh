#!/usr/bin/env bash
# FAST-LIVO2 跑 banner4（新标定：棋盘内参 RMS 0.281px + FAST-Calib 外参 RMSE 7.9mm）
# 产出彩色点云。bag 内是 raw bgr8，无需 republish。
#
#   bash tools/run_fl2_banner4.sh                  # 整轮 164 s
#   PLAY_TIMEOUT=60 bash tools/run_fl2_banner4.sh  # 冒烟
BAG=${BAG:-/home/ywj/slam_data/livo_bag/banner4}
ROOT=/home/ywj/git/Super-LIVO
FL2=${FL2_ROOT:-$ROOT/third_party/FAST-LIVO2-ROS2}
CFG=${CFG:-$FL2/config/fastlivo2_mid360_hik.yaml}
CAM=${CAM:-$FL2/config/camera_hik_pinhole.yaml}
OUT=${OUT:-/home/ywj/slam_data/livo_bag/banner4_fl2}
TAG=${TAG:-banner4}
RATE=${RATE:-1.0}
PLAY_TIMEOUT=${PLAY_TIMEOUT:-0}
# banner4 实测钟差：median(hdr_imu - rec_ts)，设备钟 - 宿主钟（162s 内漂移 34ms）
IMG_TIME_OFFSET=${IMG_TIME_OFFSET:--205899321.184253}
# 二进制编译期 ROOT_DIR 指向 fork 源码树，Log 是真实目录
PCD_DIR=/home/ywj/git/Super-LIVO/third_party/FAST-LIVO2-ROS2/Log/pcd

LOCK=/tmp/ros_batch.lock
exec 9>"$LOCK"
flock -n 9 || { echo "拒绝启动：$LOCK 已被另一个 ROS 跑批持有（禁止并行）"; exit 1; }
source /home/ywj/git/Super-LIVO/tools/ros_batch_guard.sh

source /opt/ros/humble/setup.bash
# livox_ros_driver2 消息类型由 fastlivo2_ws/install 提供（3d_dog_navi 路径已失效）
source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

rm -rf "$OUT"; mkdir -p "$OUT"
mkdir -p "$PCD_DIR"; rm -f "$PCD_DIR"/*.pcd
rm -f "/tmp/fl2_${TAG}.done"

# 1) 相机内参 blackboard（vikit camera_loader 跨节点读取）
ros2 run demo_nodes_cpp parameter_blackboard --ros-args -r __node:=parameter_blackboard \
  --params-file "$CAM" > "/tmp/fl2_bb_${TAG}.log" 2>&1 &
BB=$!; batch_pid $BB
sleep 2

# 2) FAST-LIVO2 本体（钟差用命令行覆盖，不污染共享配置）
ros2 run fast_livo fastlivo_mapping --ros-args --params-file "$CFG" \
  -p time_offset.img_time_offset:="$IMG_TIME_OFFSET" \
  > "/tmp/fl2_${TAG}.log" 2>&1 &
NODE=$!; batch_pid $NODE
sleep 15

# 3) 播包（raw 图直接订阅，3 个话题全播）
TOPICS="/livox/lidar /livox/imu /left_camera/image"
if [ "$PLAY_TIMEOUT" = "0" ]; then
  ros2 bag play "$BAG" --rate "$RATE" --topics $TOPICS --disable-keyboard-controls < /dev/null \
    > "/tmp/fl2_play_${TAG}.log" 2>&1
else
  timeout "$PLAY_TIMEOUT" ros2 bag play "$BAG" --rate "$RATE" --topics $TOPICS --disable-keyboard-controls < /dev/null \
    > "/tmp/fl2_play_${TAG}.log" 2>&1
fi

sleep 3
# SIGINT 才触发退出时 savePCD；interval=-1 时整轮点云在内存，退出前先全局降采样，
# 宽限期要给足（参考 run_fl2_rtk 的 240s）
pkill -INT -P $NODE 2>/dev/null; kill -INT $NODE 2>/dev/null
for i in $(seq 1 150); do
  kill -0 $NODE 2>/dev/null || break
  sleep 2
done
batch_kill KILL

# 4) 收集产物
mkdir -p "$OUT/pcd" "$OUT/result"
mv "$PCD_DIR"/*.pcd "$OUT/pcd"/ 2>/dev/null
mv /home/ywj/git/Super-LIVO/third_party/FAST-LIVO2-ROS2/Log/result/* "$OUT/result"/ 2>/dev/null
cp "/tmp/fl2_${TAG}.log" "$OUT/log.txt" 2>/dev/null
ls -l "$OUT/pcd" 2>/dev/null
echo "pcd: $(ls "$OUT/pcd"/*.pcd 2>/dev/null | wc -l) 个，合计 $(du -sh "$OUT/pcd" 2>/dev/null | cut -f1)"
echo "建图帧数: $(grep -ac 'Get image' "/tmp/fl2_${TAG}.log" 2>/dev/null)"
echo "blackboard 读到内参: $(grep -c 'cam_fx\|Pinhole' "/tmp/fl2_${TAG}.log" 2>/dev/null)"
echo "失败/报错: $(grep -c -i 'fail\|error' "/tmp/fl2_${TAG}.log" 2>/dev/null)"
touch "/tmp/fl2_${TAG}.done"
