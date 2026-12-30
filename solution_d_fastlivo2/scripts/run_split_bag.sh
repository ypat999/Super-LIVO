#!/bin/bash
# FL2 LIO/VIO split bag smoke/run. No global pkill: only PIDs started here.
# Usage: BAG=/path/to/bag IMG_TIME_OFFSET=<seconds> ./run_split_bag.sh [play_seconds]
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SOL="$(cd "$HERE/.." && pwd)"
ROOT="$(cd "$SOL/.." && pwd)"
FL2="$ROOT/third_party/FAST-LIVO2-ROS2"
WS="$ROOT/build/solution_d_fastlivo2_ws"
BAG=${BAG:-/home/ywj/slam_data/livo_bag/banner4_one_ros2}
RATE=${RATE:-2.0}
PLAY_SECONDS=${1:-55}
IMG_TIME_OFFSET=${IMG_TIME_OFFSET:--205899321.184253}
OUT=${OUT:-/tmp/fl2_split_run_$(date +%m%d_%H%M%S)}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-112}
export ROS_DOMAIN_ID
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
unset CYCLONEDDS_URI
for _vikit_lib in "$SOL/.deps/vikit/lib" "$FL2/.deps/vikit/lib" \
                  "$HOME/git/Super-LIVO/build/fastlivo2_ws/install/vikit_common/lib"; do
  if [ -d "$_vikit_lib" ]; then
    export LD_LIBRARY_PATH="$_vikit_lib:${LD_LIBRARY_PATH:-}"
  fi
done

# ROS setup files may reference unset variables; do not use set -u around them.
set +u
source /opt/ros/humble/setup.bash
# Provide livox/vikit_ros before the D workspace overlays it.
if [ -f "$HOME/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash" ]; then
  source "$HOME/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash"
fi
source "$WS/install/setup.bash"
set -u
mkdir -p "$OUT"
CFG=${CFG:-"$FL2/config/fastlivo2_mid360_hik.yaml"}
CAM=${CAM:-"$FL2/config/camera_hik_pinhole.yaml"}
PIDS=""

cleanup() {
  trap - INT TERM EXIT
  for pid in $PIDS; do kill -INT "$pid" 2>/dev/null || true; done
  sleep 3
  for pid in $PIDS; do kill -KILL "$pid" 2>/dev/null || true; done
}
trap cleanup INT TERM EXIT

# Independent timestamp relay: VIO death must not stop LIO image-cut scheduling.
ros2 run fast_livo_split fl2_image_time_relay --ros-args \
  -p split.image_topic:=/left_camera/image \
  -p split.image_time_topic:=/lio/fl2/image_time \
  -p time_offset.img_time_offset:="$IMG_TIME_OFFSET" \
  >"$OUT/time_relay.log" 2>&1 & PIDS="$PIDS $!"
sleep 1
ros2 run fast_livo_split fl2_lio_node --ros-args \
  --params-file "$CFG" -p pcd_save.pcd_save_en:=false \
  -p time_offset.img_time_offset:="$IMG_TIME_OFFSET" \
  >"$OUT/lio.log" 2>&1 & PIDS="$PIDS $!"
sleep 2
ros2 run fast_livo_split fl2_vio_node --ros-args \
  --params-file "$CFG" --params-file "$CAM" \
  -p pcd_save.pcd_save_en:=false \
  -p time_offset.img_time_offset:="$IMG_TIME_OFFSET" \
  >"$OUT/vio.log" 2>&1 & PIDS="$PIDS $!"
sleep 3

# Optional bag-player QoS override. For this bag, keep LiDAR/IMU RELIABLE
# (their FL2 subscriptions request reliable); image may be best-effort.
if [ -z "${QOS+x}" ]; then QOS="$SOL/config/replay_qos.yaml"; fi
PLAY_QOS=()
if [ -f "$QOS" ]; then
  PLAY_QOS=(--qos-profile-overrides-path "$QOS")
fi
timeout "$PLAY_SECONDS" ros2 bag play "$BAG" --rate "$RATE" \
  --topics /livox/lidar /livox/imu /left_camera/image \
  "${PLAY_QOS[@]}" --disable-keyboard-controls >"$OUT/play.log" 2>&1 || true
sleep 3
{
  echo "bag=$BAG"
  echo "rate=$RATE"
  echo "img_time_offset=$IMG_TIME_OFFSET"
  echo "ros_domain_id=$ROS_DOMAIN_ID"
  echo "rmw=$RMW_IMPLEMENTATION"
  echo "map_mode=point-vars->cloud-proxy(no-octree-planes)"
  echo "interface=ros2-best-effort"
  echo "git_head=$(git -C "$FL2" rev-parse HEAD 2>/dev/null || echo unknown)"
  echo "params_sha256=$(sha256sum "$CFG" | cut -d' ' -f1)"
  echo "camera_sha256=$(sha256sum "$CAM" | cut -d' ' -f1)"
  if [ -f "$QOS" ]; then echo "qos_sha256=$(sha256sum "$QOS" | cut -d' ' -f1)"; fi
  echo "image_time_topic=/lio/fl2/image_time"
  # Stats logs are throttled and may share lines with FL2's colored timers.
  # Record the last actual sequence/count, not the number of log lines.
  lio_last=$(grep -a '\[split-lio\] frame=' "$OUT/lio.log" | \
             grep -aoE 'frame=[0-9]+' | tail -n 1 | cut -d= -f2 || true)
  vio_last=$(grep -a '\[proxy-vio\] processed=' "$OUT/vio.log" | \
             grep -aoE 'processed=[0-9]+' | tail -n 1 | cut -d= -f2 || true)
  echo "lio_last_frame=${lio_last:-0}"
  echo "vio_last_processed=${vio_last:-0}"
} >"$OUT/manifest.txt"
echo "output=$OUT"
cat "$OUT/manifest.txt"
