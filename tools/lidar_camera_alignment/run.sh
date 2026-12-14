#!/usr/bin/env bash
# Launch MID360 + Hik camera + alignment overlays + RViz (ROS 2 Humble).
#
# Usage:
#   ./run.sh                         # real sensors, free-run camera, RViz
#   ./run.sh --trigger               # camera Line2 hardware trigger
#   ./run.sh --binning 2             # 640x512; K is scaled automatically
#   ./run.sh --no-rviz               # sensors + ROS topics only
#   ./run.sh --no-sensors            # only alignment node + RViz for bags/live drivers
#   ./run.sh --no-livox / --no-camera
#   ./run.sh --image-topic /left_camera/image --cloud-topic /livox/lidar
#   CALIB_FILE=/path/to/calib_result.txt ./run.sh
#   HIK_CAMERA_BIN=/path/to/hik_camera_publisher ./run.sh
#
# Existing sensor processes are reused. Only processes started by this script
# are terminated on Ctrl-C. No SLAM/LIO node is launched or stopped.

set -eo pipefail
# Do not use `set -u`: ROS setup scripts may reference undefined variables.

TOOL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$TOOL_DIR/../.." && pwd)"
CALIB_FILE="${CALIB_FILE:-$ROOT/third_party/FAST-Calib-ROS2/output/calib_result.txt}"
LIVOX_CONFIG="${LIVOX_CONFIG:-$ROOT/tools/livox_mid360/MID360_config.json}"
LIVOX_PACKAGE="${LIVOX_PACKAGE:-livox_ros_driver2}"

START_LIVOX=true
START_CAMERA=true
START_RVIZ=true
CAM_TRIGGER=false
CAM_BINNING="${CAM_BINNING:-1}"
CAM_MAX_FPS="${CAM_MAX_FPS:-10.0}"
IMAGE_TOPIC="${IMAGE_TOPIC:-/left_camera/image}"
CLOUD_TOPIC="${CLOUD_TOPIC:-/livox/lidar}"
LIDAR_FRAME="${LIDAR_FRAME:-livox_frame}"
CAMERA_FRAME="${CAMERA_FRAME:-left_camera}"
MAX_RANGE="${MAX_RANGE:-30.0}"
POINT_SIZE="${POINT_SIZE:-2}"
INTRINSIC_SCALE="${INTRINSIC_SCALE:-1.0}"
PUBLISH_TF="${PUBLISH_TF:-true}"
LIVOX_HOST_TS="${LIVOX_HOST_TS:-1}"
export LIVOX_HOST_TS
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

usage() { sed -n '2,24p' "${BASH_SOURCE[0]}"; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-sensors) START_LIVOX=false; START_CAMERA=false; shift ;;
    --no-livox) START_LIVOX=false; shift ;;
    --no-camera) START_CAMERA=false; shift ;;
    --no-rviz) START_RVIZ=false; shift ;;
    --trigger) CAM_TRIGGER=true; shift ;;
    --free-run) CAM_TRIGGER=false; shift ;;
    --binning) CAM_BINNING="$2"; shift 2 ;;
    --max-fps) CAM_MAX_FPS="$2"; shift 2 ;;
    --calib-file) CALIB_FILE="$2"; shift 2 ;;
    --image-topic) IMAGE_TOPIC="$2"; shift 2 ;;
    --cloud-topic) CLOUD_TOPIC="$2"; shift 2 ;;
    --lidar-frame) LIDAR_FRAME="$2"; shift 2 ;;
    --camera-frame) CAMERA_FRAME="$2"; shift 2 ;;
    --max-range) MAX_RANGE="$2"; shift 2 ;;
    --point-size) POINT_SIZE="$2"; shift 2 ;;
    --intrinsic-scale) INTRINSIC_SCALE="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1（-h 查看帮助）"; exit 1 ;;
  esac
done

[[ "$CAM_BINNING" =~ ^(1|2|4)$ ]] || { echo "[FAIL] binning 仅支持 1/2/4"; exit 1; }
[[ -f "$CALIB_FILE" ]] || { echo "[FAIL] 找不到标定文件: $CALIB_FILE"; exit 1; }
[[ -f "$ROS_SETUP" ]] || { echo "[FAIL] 找不到 ROS setup: $ROS_SETUP"; exit 1; }
source "$ROS_SETUP"

# Source the workspace only when its livox package is present. On the robot,
# LIVOX_SETUP can point to the separate driver workspace.
LIVOX_SETUP="${LIVOX_SETUP:-}"
if [[ -z "$LIVOX_SETUP" && -f "$ROOT/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/install/setup.bash"
fi
if [[ -n "$LIVOX_SETUP" ]]; then
  [[ -f "$LIVOX_SETUP" ]] || { echo "[FAIL] LIVOX_SETUP 不存在: $LIVOX_SETUP"; exit 1; }
  # shellcheck disable=SC1090
  source "$LIVOX_SETUP"
fi

find_hik_bin() {
  local candidates=()
  [[ -n "${HIK_CAMERA_BIN:-}" ]] && candidates+=("$HIK_CAMERA_BIN")
  candidates+=(
    "$ROOT/install/hik_camera_cpp/lib/hik_camera_cpp/hik_camera_publisher"
    "$ROOT/install_hik/hik_camera_cpp/lib/hik_camera_cpp/hik_camera_publisher"
    "/home/ztl/git/sl_ws/install_hik/hik_camera_cpp/lib/hik_camera_cpp/hik_camera_publisher"
    "/home/ztl/git/sl_ws/install/hik_camera_cpp/lib/hik_camera_cpp/hik_camera_publisher"
  )
  local p
  for p in "${candidates[@]}"; do
    if [[ -x "$p" ]]; then printf '%s\n' "$p"; return 0; fi
  done
  return 1
}

command -v setsid >/dev/null || { echo "[FAIL] 缺少 setsid（util-linux）"; exit 1; }

CHILD_PIDS=()
cleanup() {
  trap - INT TERM EXIT
  local pid
  # Each child was started with setsid, so its PID is also its process-group ID.
  for pid in "${CHILD_PIDS[@]:-}"; do
    if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then
      kill -INT -- "-$pid" 2>/dev/null || true
    fi
  done
  sleep 2
  for pid in "${CHILD_PIDS[@]:-}"; do
    if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then
      kill -TERM -- "-$pid" 2>/dev/null || true
    fi
  done
  sleep 1
  for pid in "${CHILD_PIDS[@]:-}"; do
    if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then
      kill -KILL -- "-$pid" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

if $START_LIVOX; then
  if pgrep -f '[l]ivox_ros_driver2_node' >/dev/null; then
    echo "[skip] Livox 驱动已在运行，复用 /livox/lidar"
  else
    [[ -f "$LIVOX_CONFIG" ]] || { echo "[FAIL] LIVOX_CONFIG 不存在: $LIVOX_CONFIG"; exit 1; }
    echo "[start] MID360 PointCloud2，配置: $LIVOX_CONFIG"
    setsid ros2 run "$LIVOX_PACKAGE" livox_ros_driver2_node --ros-args \
      -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 \
      -p publish_freq:=10.0 -p output_data_type:=0 \
      -p frame_id:="$LIDAR_FRAME" \
      -p user_config_path:="$LIVOX_CONFIG" \
      > /tmp/alignment_livox.log 2>&1 &
    CHILD_PIDS+=("$!")
    echo "       日志 /tmp/alignment_livox.log"
  fi
fi

HIK_BIN=""
if $START_CAMERA; then
  if pgrep -f '[h]ik_camera_publisher' >/dev/null; then
    echo "[skip] 海康相机节点已在运行，复用 $IMAGE_TOPIC"
    echo "       若该节点未开 publish_image，请用 --no-camera 并先重启相机发布。"
  else
    HIK_BIN="$(find_hik_bin || true)"
    [[ -n "$HIK_BIN" ]] || {
      echo "[FAIL] 未找到 hik_camera_publisher。请先编译 tools/hik_camera_cpp，或设置:"
      echo "       HIK_CAMERA_BIN=/path/to/hik_camera_publisher $0"
      exit 1
    }
    echo "[start] 海康相机: binning=$CAM_BINNING trigger=$CAM_TRIGGER max_fps=$CAM_MAX_FPS"
    setsid "$HIK_BIN" --ros-args \
      -p topic:="$IMAGE_TOPIC" \
      -p frame_id:=left_camera \
      -p publish_image:=true \
      -p shm_enable:=false \
      -p trigger:="$CAM_TRIGGER" \
      -p binning:="$CAM_BINNING" \
      -p max_fps:="$CAM_MAX_FPS" \
      > /tmp/alignment_camera.log 2>&1 &
    CHILD_PIDS+=("$!")
    echo "       日志 /tmp/alignment_camera.log"
  fi
fi

echo "[start] 投影/着色节点，标定: $CALIB_FILE"
setsid python3 "$TOOL_DIR/alignment_check.py" --ros-args \
  -p calib_file:="$CALIB_FILE" \
  -p image_topic:="$IMAGE_TOPIC" \
  -p cloud_topic:="$CLOUD_TOPIC" \
  -p lidar_frame:="$LIDAR_FRAME" \
  -p camera_frame:="$CAMERA_FRAME" \
  -p intrinsic_scale:="$INTRINSIC_SCALE" \
  -p publish_tf:="$PUBLISH_TF" \
  -p max_range:="$MAX_RANGE" \
  -p point_size:="$POINT_SIZE" &
CHILD_PIDS+=("$!")

if $START_RVIZ; then
  sleep 1
  echo "[start] RViz；Fixed Frame=$LIDAR_FRAME，图像=/alignment/overlay"
  setsid rviz2 -d "$TOOL_DIR/rviz/alignment.rviz" &
  CHILD_PIDS+=("$!")
fi

echo
echo "Topics:"
echo "  $IMAGE_TOPIC                  原始相机图像"
echo "  $CLOUD_TOPIC                 原始 LiDAR PointCloud2"
echo "  /alignment/overlay            雷达点投影到原图"
echo "  /alignment/colored_cloud      相机系 XYZRGB 点云"
echo "  /alignment/camera_info        当前实际 K/D"
echo
echo "Ctrl-C 退出（只清理本脚本启动的进程）。"

wait
