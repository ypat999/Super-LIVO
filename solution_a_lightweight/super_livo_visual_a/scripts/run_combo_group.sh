#!/bin/bash
# Run one isolated LIO x A-image group. Only PIDs started by this script are
# signalled. This script never edits D sources or calls a global pkill.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "$HERE/.." && pwd)"
A_ROOT="$(cd "$PKG/.." && pwd)"
ROOT="$(cd "$A_ROOT/.." && pwd)"
D="$ROOT/solution_d_fastlivo2"
FL2="$ROOT/third_party/FAST-LIVO2-ROS2"
SUPER_CFG=${SUPER_CFG:-"$ROOT/config/retail_lio.yaml"}
FL2_CFG=${FL2_CFG:-"$ROOT/config/retail_fl2.yaml"}
FL2_CAM=${FL2_CAM:-"$PKG/config/combo_retail_camera_fl2.yaml"}
A_CFG=${A_CFG:-"$PKG/config/default.yaml"}
COMBO_CFG=${COMBO_CFG:-"$PKG/config/combo_retail.yaml"}
BAG=${BAG:-/home/ywj/slam_data/livo_bag/Retail_Street}
RATE=${RATE:-1.0}
PLAY_SECONDS=${PLAY_SECONDS:-40}
START_OFFSET=${START_OFFSET:-0}
DOMAIN=${DOMAIN:-${ROS_DOMAIN_ID:-183}}
if [ "$DOMAIN" -gt 232 ] || [ "$DOMAIN" -lt 0 ]; then
  echo "ROS_DOMAIN_ID must be <=232" >&2
  exit 2
fi
export ROS_DOMAIN_ID="$DOMAIN"
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
unset CYCLONEDDS_URI
OUT_ROOT=${OUT_ROOT:-/home/ywj/slam_data/output/a_lightweight_20261205/combo}
GROUP=${GROUP:-superlio}
IMAGE=${IMAGE:-a}
INJECT=${INJECT:-false}
POSE_BRIDGE=${POSE_BRIDGE:-false}
ENABLE_FL2_VIO=${ENABLE_FL2_VIO:-false}
SOURCE=${SOURCE:-}
FRAME_TOPIC=${FRAME_TOPIC:-/lio/a_combo/frame}
A_FRAME_TOPIC=${A_FRAME_TOPIC:-}
FACTOR_TOPIC=${FACTOR_TOPIC:-/lio/a_combo/visual_factor}
IMAGE_TOPIC=${IMAGE_TOPIC:-/left_camera/image}
VISUAL_OFFSET=${VISUAL_IMG_TIME_OFFSET:-0.1}
POSE_GAP=${POSE_HISTORY_MAX_GAP_S:-0.5}
POSE_STAMP=${POSE_STAMP_SOURCE:-image_time}
if [ "$GROUP" = "fl2" ] && [ -z "${POSE_HISTORY_MAX_GAP_S+x}" ]; then
  POSE_GAP=1.5
fi
# v3 Super frames populate image_cut_time; older Super frames fall back to
# their header/scan end inside selectFl2FrameStamp(), so image_time is safe
# for both sources and keeps one cross-scheme default.
# Retail's measured image capture offset is +0.1 s. FL2 scheduling and the A
# host must use the same value: both compare the raw image header + offset
# against the selected LIO pose time (FL2 image_time for FL2 frames).
FL2_OFFSET=${FL2_IMG_TIME_OFFSET:-0.1}
BRIDGE_WAIT_S=${BRIDGE_WAIT_S:-2.0}
# rclcpp rejects an integer override for a parameter declared as double.
case "$BRIDGE_WAIT_S" in
  *.*|*[eE]*) ;;
  *) BRIDGE_WAIT_S="${BRIDGE_WAIT_S}.0" ;;
esac
TAG=${TAG:-$(date +%m%d_%H%M%S)}
OUT=${OUT:-"$OUT_ROOT/${GROUP}_image-${IMAGE}_inject-${INJECT}_bridge-${POSE_BRIDGE}_${TAG}"}
OUT_PARENT=$(dirname "$OUT")
mkdir -p "$OUT_PARENT"
if ! mkdir "$OUT" 2>/dev/null; then
  echo "REFUSE: output path already exists: $OUT" >&2
  echo "Use a new TAG/OUT; existing evidence is never truncated." >&2
  exit 3
fi
PIDS=""
declare -A PID_ROLE=()
declare -A PID_STATUS=()
PLAY_RC="not_started"
LAUNCH_PID=""
PLAY_PID=""

log() { echo "[combo-$GROUP-$IMAGE] $*"; }

cleanup() {
  trap - INT TERM EXIT
  if [ -n "$PLAY_PID" ]; then kill -INT -- "-$PLAY_PID" 2>/dev/null || kill -INT "$PLAY_PID" 2>/dev/null || true; fi
  if [ -n "$LAUNCH_PID" ]; then kill -INT "$LAUNCH_PID" 2>/dev/null || true; fi
  signal_nodes_int
  sleep 4
  collect_exit_statuses
  kill_remaining_groups
  sleep 1
  collect_exit_statuses
  if [ -n "$LAUNCH_PID" ]; then kill -KILL "$LAUNCH_PID" 2>/dev/null || true; fi
}
set +u
source /opt/ros/humble/setup.bash
source "$ROOT/third_party/Super-LIO/install/setup.bash"
if [ -f "$ROOT/build/install/setup.bash" ]; then source "$ROOT/build/install/setup.bash"; fi
if [ -f "$ROOT/build/solution_d_fastlivo2_ws/install/setup.bash" ]; then source "$ROOT/build/solution_d_fastlivo2_ws/install/setup.bash"; fi
# Make the direct CMake build-tree executables available without requiring an
# install step. Their shared libraries are in the same directory.
A_IMAGE_BIN="ros2 run super_livo_visual_a a_lio_image_node"
A_FL2_BIN="ros2 run super_livo_visual_a a_fl2_pose_bridge"
if [ -x "$ROOT/build/super_livo_visual_a/a_lio_image_node" ]; then
  A_IMAGE_BIN="$ROOT/build/super_livo_visual_a/a_lio_image_node"
  export LD_LIBRARY_PATH="$ROOT/build/super_livo_visual_a:${LD_LIBRARY_PATH:-}"
fi
if [ -x "$ROOT/build/super_livo_visual_a/a_fl2_pose_bridge" ]; then
  A_FL2_BIN="$ROOT/build/super_livo_visual_a/a_fl2_pose_bridge"
fi
set -u
if [ -d "$D/.deps/vikit/lib" ]; then
  export LD_LIBRARY_PATH="$D/.deps/vikit/lib:${LD_LIBRARY_PATH:-}"
fi
if [ -d "$FL2/.deps/vikit/lib" ]; then
  export LD_LIBRARY_PATH="$FL2/.deps/vikit/lib:${LD_LIBRARY_PATH:-}"
fi

# Do not join a domain that already contains experiment nodes. ros2 daemon is
# isolated by domain; a timeout prevents a stale daemon from hanging setup.
if [ "${ALLOW_DIRTY_DOMAIN:-0}" != "1" ]; then
  existing=$(timeout 8 ros2 node list 2>/dev/null | grep -E 'fl2_|super_lio|a_lio|a_fl2|laserMapping|proxy' | head -n 5 || true)
  if [ -n "$existing" ]; then
    echo "REFUSE: ROS_DOMAIN_ID=$DOMAIN already has experiment nodes:" >&2
    echo "$existing" >&2
    echo "Set ROS_DOMAIN_ID to a free domain or ALLOW_DIRTY_DOMAIN=1." >&2
    exit 3
  fi
fi

# Resolve the actual A subscription before writing the manifest. In FL2 pose
# bridge mode A consumes raw frames; corrected frames are reserved for VIO.
if [ -z "$A_FRAME_TOPIC" ]; then
  if [ "$GROUP" = "fl2" ] && [ "$POSE_BRIDGE" = "true" ]; then
    A_FRAME_TOPIC=/lio/a_combo/frame_raw
  else
    A_FRAME_TOPIC="$FRAME_TOPIC"
  fi
fi

MANIFEST="$OUT/manifest.txt"
{
  echo "started=$(date --iso-8601=seconds)"
  echo "group=$GROUP image=$IMAGE inject=$INJECT pose_bridge=$POSE_BRIDGE"
  echo "bag=$BAG rate=$RATE play_seconds=$PLAY_SECONDS start_offset=$START_OFFSET"
  echo "ros_domain_id=$DOMAIN rmw=$RMW_IMPLEMENTATION"
  echo "frame_topic=$FRAME_TOPIC a_frame_topic=${A_FRAME_TOPIC:-$FRAME_TOPIC} factor_topic=$FACTOR_TOPIC"
  echo "image_topic=$IMAGE_TOPIC visual_img_time_offset=$VISUAL_OFFSET fl2_img_time_offset=$FL2_OFFSET pose_history_max_gap_s=$POSE_GAP pose_stamp_source=$POSE_STAMP"
  echo "super_cfg=$SUPER_CFG sha256=$(sha256sum "$SUPER_CFG" | cut -d' ' -f1)"
  echo "fl2_cfg=$FL2_CFG sha256=$(sha256sum "$FL2_CFG" | cut -d' ' -f1)"
  echo "fl2_cam=$FL2_CAM sha256=$(sha256sum "$FL2_CAM" | cut -d' ' -f1)"
  echo "a_cfg=$A_CFG sha256=$(sha256sum "$A_CFG" | cut -d' ' -f1)"
  echo "combo_cfg=$COMBO_CFG sha256=$(sha256sum "$COMBO_CFG" | cut -d' ' -f1)"
  echo "git_head=$(git -C "$ROOT" rev-parse HEAD 2>/dev/null || echo unknown)"
  echo "git_d_ws_src_status=$(git -C "$ROOT" status --porcelain -- solution_d_fastlivo2/ws_src 2>/dev/null | sha256sum | cut -d' ' -f1)"
} >"$MANIFEST"

start_setsid() {
  local role=$1
  shift
  setsid "$@" &
  local pid=$!
  PIDS="$PIDS $pid"
  PID_ROLE["$pid"]="$role"
  PID_STATUS["$pid"]="not_reaped"
}

# ros2 run is a wrapper: signal its direct node child, not the wrapper and the
# whole process group simultaneously. The fallback is for direct executables.
signal_nodes_int() {
  local pid child children
  for pid in $PIDS; do
    children=$(pgrep -P "$pid" 2>/dev/null || true)
    if [ -n "$children" ]; then
      for child in $children; do kill -INT "$child" 2>/dev/null || true; done
    else
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
}

collect_exit_statuses() {
  local pid stat rc
  for pid in $PIDS; do
    # bash may not retain a wait status after the PID was already reaped.
    if [[ "${PID_STATUS[$pid]}" == exit=* ]]; then continue; fi
    stat=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ' || true)
    if [ -z "$stat" ] || [[ "$stat" == Z* ]]; then
      wait "$pid" 2>/dev/null
      rc=$?
      if [ "${PID_STATUS[$pid]}" = "not_reaped" ]; then
        PID_STATUS["$pid"]="exit=$rc"
      else
        PID_STATUS["$pid"]="${PID_STATUS[$pid]};final_exit=$rc"
      fi
    elif [ "${PID_STATUS[$pid]}" = "not_reaped" ]; then
      PID_STATUS["$pid"]="running_after_SIGINT"
    fi
  done
}

kill_remaining_groups() {
  local pid stat
  for pid in $PIDS; do
    # The group ID remains valid while a node child survives even if the
    # ros2 run wrapper has already exited; never condition on wrapper state.
    kill -KILL -- "-$pid" 2>/dev/null || true
    stat=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ' || true)
    if [ -n "$stat" ] && [[ "$stat" != Z* ]]; then
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done
}

trap cleanup INT TERM EXIT

if [ "$GROUP" = superlio ]; then
  start_setsid super_lio ros2 run super_livo_split_bridge super_lio_split_bridge \
    --ros-args --params-file "$SUPER_CFG" --params-file "$COMBO_CFG" \
    -p split.frame_topic:="$FRAME_TOPIC" \
    -p split.factor_topic:="$FACTOR_TOPIC" \
    -p split.inject:="$INJECT" \
    -p split.only_source:=a-image \
    -p split.factor_trace_csv:="$OUT/bridge_factor_trace.csv" \
    -p split.max_factor_age_s:=0.20 \
    -p lio.output.map:=true \
    -p lio.map.save_map:=false \
    >"$OUT/lio.log" 2>&1
elif [ "$GROUP" = fl2 ]; then
  start_setsid time_relay ros2 run fast_livo_split fl2_image_time_relay --ros-args \
    -p split.image_topic:="$IMAGE_TOPIC" \
    -p split.image_time_topic:=/lio/a_combo/image_time \
    -p time_offset.img_time_offset:="$FL2_OFFSET" \
    >"$OUT/time_relay.log" 2>&1
  sleep 1
  OUT_FRAME_TOPIC="$FRAME_TOPIC"
  if [ "$POSE_BRIDGE" = "true" ]; then
    OUT_FRAME_TOPIC=/lio/a_combo/frame_raw
    # A must consume the raw state that produced its observations. Feeding it
    # the bridge's delayed output creates a dependency cycle: the frame closes
    # unmatched before A can return the correction for that same image cut.
    if [ -z "$A_FRAME_TOPIC" ]; then A_FRAME_TOPIC="$OUT_FRAME_TOPIC"; fi
  fi
  start_setsid camera_blackboard ros2 run demo_nodes_cpp parameter_blackboard --ros-args \
    --params-file "$FL2_CAM" >"$OUT/camera_blackboard.log" 2>&1
  sleep 1
  start_setsid fl2_lio ros2 run fast_livo_split fl2_lio_node --ros-args \
    --params-file "$FL2_CFG" --params-file "$COMBO_CFG" \
    -p pcd_save.pcd_save_en:=false \
    -p evo.pose_output_en:=false \
    -p time_offset.img_time_offset:="$FL2_OFFSET" \
    -p split.vio_update_en:=false \
    -p split.frame_topic:="$OUT_FRAME_TOPIC" \
    -p split.image_time_topic:=/lio/a_combo/image_time \
    >"$OUT/lio.log" 2>&1
  if [ "$POSE_BRIDGE" = "true" ]; then
    start_setsid fl2_pose_bridge "$A_FL2_BIN" --ros-args \
      --params-file "$COMBO_CFG" \
      -p input_frame_topic:="$OUT_FRAME_TOPIC" \
      -p output_frame_topic:="$FRAME_TOPIC" \
      -p factor_topic:="$FACTOR_TOPIC" \
      -p enabled:=true \
      -p frame_stamp_source:="$POSE_STAMP" \
      -p match_tolerance_s:=0.05 \
      -p max_factor_age_s:=0.20 \
      -p match_wait_s:="$BRIDGE_WAIT_S" \
      -p max_translation_m:=0.20 \
      -p max_rotation_rad:=0.10 \
      -p factor_trace_csv:="$OUT/fl2_bridge_trace.csv" \
      >"$OUT/pose_bridge.log" 2>&1
  fi
  if [ "$ENABLE_FL2_VIO" = "true" ]; then
    sleep 2
    start_setsid fl2_vio ros2 run fast_livo_split fl2_vio_node --ros-args \
      --params-file "$FL2_CFG" --params-file "$FL2_CAM" --params-file "$COMBO_CFG" \
      -p pcd_save.pcd_save_en:=false \
      -p evo.pose_output_en:=false \
      -p time_offset.img_time_offset:="$FL2_OFFSET" \
      -p split.frame_topic:="$FRAME_TOPIC" \
      -p split.image_time_topic:=/lio/a_combo/image_time \
      >"$OUT/vio.log" 2>&1
  fi
else
  echo "GROUP must be superlio or fl2" >&2
  exit 2
fi

if [ "$IMAGE" = "a" ]; then
  sleep 3
  if [ -z "$A_FRAME_TOPIC" ]; then A_FRAME_TOPIC="$FRAME_TOPIC"; fi
  start_setsid a_image $A_IMAGE_BIN --ros-args \
    --params-file "$A_CFG" --params-file "$COMBO_CFG" \
    -p combo.frame_topic:="$A_FRAME_TOPIC" \
    -p combo.image_topic:="$IMAGE_TOPIC" \
    -p combo.factor_topic:="$FACTOR_TOPIC" \
    ${SOURCE:+-p combo.only_source:="$SOURCE"} \
    -p combo.factor_trace_csv:="$OUT/image_factor_trace.csv" \
    -p combo.pose_trace_csv:="$OUT/pose_delta_trace.csv" \
    -p combo.publish_pose_delta:="$POSE_BRIDGE" \
    -p combo.pose_history_max_gap_s:="$POSE_GAP" \
    -p combo.pose_stamp_source:="$POSE_STAMP" \
    -p super_livo_visual.img_time_offset:="$VISUAL_OFFSET" \
    -p super_livo_visual.runtime.mode:=visual-debug \
    -p super_livo_visual.color.enable_output:=false \
    -p super_livo_visual.update.reinject:=false \
    -p super_livo_visual.inject:=false \
    >"$OUT/image.log" 2>&1
fi

sleep 3
# Record the actual LIO odometry without changing producer QoS or algorithms.
if [ "$GROUP" = "fl2" ]; then ODOM_TOPIC=${ODOM_TOPIC:-/aft_mapped_to_init}; else ODOM_TOPIC=${ODOM_TOPIC:-/lio/imu/odom}; fi
ODOM_RECORDER=${ODOM_RECORDER:-"$PKG/scripts/record_tum.py"}
if [ -f "$ODOM_RECORDER" ]; then
  start_setsid tum_recorder python3 "$ODOM_RECORDER" --topic "$ODOM_TOPIC" --output "$OUT/lio_tum.txt" \
    >"$OUT/tum_recorder.log" 2>&1
fi
sleep 2
QOS=${QOS:-"$D/config/replay_qos.yaml"}
PLAY_CMD=(ros2 bag play "$BAG" --rate "$RATE" --disable-keyboard-controls)
if [ "$START_OFFSET" -gt 0 ]; then PLAY_CMD+=(--start-offset "$START_OFFSET"); fi
PLAY_CMD+=(--topics /livox/lidar /livox/imu "$IMAGE_TOPIC")
if [ -f "$QOS" ]; then PLAY_CMD+=(--qos-profile-overrides-path "$QOS"); fi
setsid timeout "$PLAY_SECONDS" "${PLAY_CMD[@]}" >"$OUT/play.log" 2>&1 & PLAY_PID=$!
wait "$PLAY_PID"
PLAY_RC=$?
PLAY_PID=""
log "playback finished; draining 8 s"
sleep 8

# Signal the actual nodes once, then reap and record wrapper/node statuses.
signal_nodes_int
sleep 4
collect_exit_statuses
kill_remaining_groups
sleep 1
collect_exit_statuses
trap - INT TERM EXIT

{
  echo "end=$(date --iso-8601=seconds)"
  echo "playback_wrapper_exit=$PLAY_RC (124=timeout reached)"
  for pid in $PIDS; do
    echo "process role=${PID_ROLE[$pid]} wrapper_pid=$pid status=${PID_STATUS[$pid]}"
  done
  echo "--- image stats ---"
  grep -a 'a-lio-image-stats' "$OUT/image.log" | tail -n 2 || true
  echo "--- pipeline stats ---"
  grep -a '调用=' "$OUT/image.log" | tail -n 2 || true
  echo "--- bridge stats ---"
  grep -a '\[stats\]' "$OUT/lio.log" | tail -n 2 || true
  echo "--- fl2 bridge stats ---"
  if [ -f "$OUT/pose_bridge.log" ]; then grep -a 'a-fl2-bridge' "$OUT/pose_bridge.log" | tail -n 5 || true; fi
  echo "--- fl2 lio ---"
  grep -a '\[split-lio\] frame=' "$OUT/lio.log" | tail -n 2 || true
  if [ -f "$OUT/vio.log" ]; then grep -a '\[proxy-vio\] processed=' "$OUT/vio.log" | tail -n 2 || true; fi
} >>"$MANIFEST"
echo "output=$OUT"
tail -30 "$MANIFEST"
