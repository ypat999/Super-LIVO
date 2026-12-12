#!/usr/bin/env bash
# Run one C group: fl2_vio | fl2_c | super_vio | super_c
# Only PIDs started by this script are terminated. No global pkill.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "$HERE/.." && pwd)"
C_PARENT="$(cd "$PKG/.." && pwd)"
ROOT="$(cd "$C_PARENT/.." && pwd)"
C_ROOT="$C_PARENT"
D="$ROOT/solution_d_fastlivo2"
FL2="$ROOT/third_party/FAST-LIVO2-ROS2"
GROUP=${1:?group required: fl2_vio|fl2_c|super_vio|super_c}
PLAY_SECONDS=${PLAY_SECONDS:-45}
BAG=${BAG:-/home/ywj/slam_data/livo_bag/banner4_one_ros2}
RATE=${RATE:-2.0}
IMG_TIME_OFFSET=${IMG_TIME_OFFSET:--205899321.184253}
OUT=${OUT:-/tmp/c_split_${GROUP}_$(date +%m%d_%H%M%S)}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-121}
CPU_SET=${CPU_SET:-8,9}
INJECT=${INJECT:-true}
DRY_RUN=${DRY_RUN:-0}
if [ "$ROS_DOMAIN_ID" -gt 200 ]; then
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID is too high for this FastDDS setup; use <=200" >&2
  exit 2
fi
export ROS_DOMAIN_ID RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
# Local bag replay is the default experiment. Explicit caller values win;
# UDPv4 avoids the SHM/Cyclone discovery failures observed on this host.
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
if [ "$RMW_IMPLEMENTATION" = "rmw_fastrtps_cpp" ]; then
  export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}
fi
unset CYCLONEDDS_URI
mkdir -p "$OUT"

for libdir in "$D/.deps/vikit/lib" "$FL2/.deps/vikit/lib" \
              "$HOME/fastlivo2_ws/install/vikit_common/lib"; do
  [ -d "$libdir" ] && export LD_LIBRARY_PATH="$libdir:${LD_LIBRARY_PATH:-}"
done
set +u
source /opt/ros/humble/setup.bash
[ -f "$HOME/fastlivo2_ws/install/setup.bash" ] && source "$HOME/fastlivo2_ws/install/setup.bash"
source "$ROOT/install/setup.bash"
[ -f "$HOME/git/3d_dog_navi_ros2/install/setup.bash" ] && source "$HOME/git/3d_dog_navi_ros2/install/setup.bash"
source "$D/ws/install/setup.bash"
[ -f "$ROOT/third_party/Super-LIO/install/setup.bash" ] && source "$ROOT/third_party/Super-LIO/install/setup.bash"
source "$C_ROOT/install/setup.bash"
set -u

CFG=${CFG:-$FL2/config/fastlivo2_mid360_hik.yaml}
CAM=${CAM:-$FL2/config/camera_hik_pinhole.yaml}
SUPER_CFG=${SUPER_CFG:-$ROOT/config/retail_lio.yaml}
C_ALGO_CFG=${C_ALGO_CFG:-$C_ROOT/super_livo_visual_c/config/visual_c_params.yaml}
C_INTRINSIC_DISABLE=${C_INTRINSIC_DISABLE:-$ROOT/solution_c_high_precision_vio/super_livo_visual_c_bridge/config/disable_other_camera_intrinsic.yaml}
C_SPLIT_CFG=${C_SPLIT_CFG:-$PKG/config/c_split_retail.yaml}
QOS=${QOS-$D/config/replay_qos.yaml}
for required in "$BAG/metadata.yaml" "$CFG" "$C_ALGO_CFG" "$C_SPLIT_CFG" \
                "$ROOT/install/setup.bash" "$D/ws/install/setup.bash" \
                "$C_ROOT/install/setup.bash"; do
  if [ ! -f "$required" ]; then
    echo "missing required path: $required" >&2
    exit 2
  fi
done
PIDS=""
NODE_PIDS=""
declare -A CHILD_RC=()
cleanup() {
  trap - INT TERM EXIT
  for pid in $PIDS; do kill -INT "$pid" 2>/dev/null || true; done
  sleep 3
  for pid in $PIDS; do kill -KILL "$pid" 2>/dev/null || true; done
  # Reap direct children so record_node_status can distinguish SIGSEGV (139)
  # from an orderly shutdown; non-node helpers are included but not reported.
  local pid rc
  for pid in $PIDS; do
    wait "$pid" 2>/dev/null
    rc=$?
    CHILD_RC["$pid"]=$rc
  done
}
trap cleanup INT TERM EXIT

run_bg() {
  local name=$1; shift
  if [ "$DRY_RUN" = "1" ]; then
    printf 'DRY %s:' "$name"; printf ' %q' "$@"; printf '\n'
    return 0
  fi
  taskset -c "$CPU_SET" "$@" >"$OUT/$name.log" 2>&1 &
  local pid=$!
  PIDS="$PIDS $pid"
  case "$name" in lio|super_lio|vio) NODE_PIDS="$NODE_PIDS $name:$pid" ;; esac
}

record_node_status() {
  local status_file="$OUT/node_status.tsv"
  : >"$status_file"
  local item name pid rc
  for item in $NODE_PIDS; do
    name=${item%%:*}
    pid=${item#*:}
    rc=""
    if [ -n "${CHILD_RC[$pid]+x}" ]; then
      rc=${CHILD_RC[$pid]}
    elif kill -0 "$pid" 2>/dev/null; then
      rc="still_running_at_cleanup"
    else
      wait "$pid" 2>/dev/null
      rc=$?
    fi
    printf '%s\t%s\t%s\n' "$name" "$pid" "$rc" >>"$status_file"
  done
}

play_bag() {
  [ "$DRY_RUN" = "1" ] && { echo "DRY bag $BAG seconds=$PLAY_SECONDS rate=$RATE"; return 0; }
  local qos_args=()
  if [ -n "$QOS" ] && [ -f "$QOS" ]; then
    qos_args=(--qos-profile-overrides-path "$QOS")
  fi
  local offset_args=()
  if [ -n "${START_OFFSET:-}" ]; then
    offset_args=(--start-offset "$START_OFFSET")
  fi
  timeout "$PLAY_SECONDS" taskset -c "$CPU_SET" ros2 bag play "$BAG" \
    --rate "$RATE" --topics /livox/lidar /livox/imu /left_camera/image \
    "${offset_args[@]}" "${qos_args[@]}" --disable-keyboard-controls >"$OUT/play.log" 2>&1 || true
  sleep 3
}

write_overrides() {
  local path=$1
  shift
  python3 - "$path" "$@" <<'PY'
import sys

def scalar(text):
    # Preserve numeric/bool YAML types, quote everything else via JSON-style
    # double quoting (valid YAML), including caller-provided paths.
    lowered = text.lower()
    if lowered in ("true", "false", "null"):
        return lowered
    try:
        int(text)
        return text
    except ValueError:
        pass
    try:
        float(text)
        return text
    except ValueError:
        pass
    import json
    return json.dumps(text)

path, pairs = sys.argv[1], sys.argv[2:]
tree = {}
for i in range(0, len(pairs), 2):
    key, value = pairs[i], pairs[i + 1]
    if len(value) >= 2 and value[0] == '"' and value[-1] == '"':
        value = value[1:-1]
    parts = key.split(".")
    node = tree
    for part in parts[:-1]:
        node = node.setdefault(part, {})
    node[parts[-1]] = scalar(value)

def emit(lines, node, indent=4):
    for key, value in node.items():
        pad = " " * indent
        if isinstance(value, dict):
            lines.append(f"{pad}{key}:")
            emit(lines, value, indent + 2)
        else:
            lines.append(f"{pad}{key}: {value}")

lines = ["/**:", "  ros__parameters:"]
emit(lines, tree)
with open(path, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")
PY
}

start_c_exporter() {
  local frame_topic=$1 body_frame=$2 overrides
  overrides="$OUT/c_exporter_overrides.yaml"
  write_overrides "$overrides" \
    "super_livo_visual.img_time_offset" "$IMG_TIME_OFFSET" \
    "super_livo_visual.odom.tum_save_dir" "$OUT/visual_c" \
    "split.frame_topic" "$frame_topic" \
    "split.factor_topic" "$FACTOR_TOPIC" \
    "c_split.body_frame" "$body_frame" \
    "c_split.export_trace_csv" "$OUT/c_export_trace.csv"
  local args=(
    --params-file "$C_ALGO_CFG"
    --params-file "$C_SPLIT_CFG"
    --params-file "$overrides"
    --params-file "$C_INTRINSIC_DISABLE"
  )
  run_bg c_exporter ros2 run super_livo_visual_c_split_bridge c_factor_exporter \
    --ros-args "${args[@]}"
}

run_fl2_c() {
  FRAME_TOPIC=${FRAME_TOPIC:-/lio/c_fl2/frame}
  FACTOR_TOPIC=${FACTOR_TOPIC:-/lio/c/visual_factor}
  local lio_overrides="$OUT/fl2_lio_overrides.yaml"
  write_overrides "$lio_overrides" \
    "split.frame_topic" "$FRAME_TOPIC" \
    "split.factor_topic" "$FACTOR_TOPIC" \
    "split.inject" "$INJECT" \
    "c_split.host_enabled" "${HOST_ENABLED:-true}" \
    "c_split.frame_enabled" "${FRAME_ENABLED:-true}" \
    "c_split.host_trace_csv" "$OUT/fl2_host_trace.csv" \
    "c_split.corrected_tum_path" "$OUT/fl2_corrected.tum" \
    "pcd_save.pcd_save_en" "false" \
    "time_offset.img_time_offset" "$IMG_TIME_OFFSET"
  run_bg time_relay ros2 run fast_livo_split fl2_image_time_relay --ros-args \
    -p split.image_topic:=/left_camera/image \
    -p split.image_time_topic:=/lio/fl2/image_time \
    -p time_offset.img_time_offset:="$IMG_TIME_OFFSET"
  sleep 1
  run_bg lio ros2 run super_livo_visual_c_split_bridge fl2_c_lio_node --ros-args \
    --params-file "$CFG" \
    --params-file "$lio_overrides"
  sleep 2
  if [ "${START_C_EXPORTER:-1}" = "1" ]; then
    start_c_exporter "$FRAME_TOPIC" imu
  fi
  play_bag
}

run_super_c() {
  FRAME_TOPIC=${FRAME_TOPIC:-/lio/superlio/frame}
  FACTOR_TOPIC=${FACTOR_TOPIC:-/lio/c/visual_factor}
  local lio_overrides="$OUT/super_lio_overrides.yaml"
  write_overrides "$lio_overrides" \
    "split.frame_topic" "$FRAME_TOPIC" \
    "split.factor_topic" "$FACTOR_TOPIC" \
    "split.inject" "$INJECT" \
    "split.super_state_pose_is" "lidar" \
    "split.only_source" "c-host-rays" \
    "split.factor_trace_csv" "$OUT/super_host_trace.csv" \
    "lio.output.map" "true"
  run_bg super_lio ros2 run super_livo_visual_c_split_bridge super_c_lio_node --ros-args \
    --params-file "$SUPER_CFG" --params-file "$D/config/split_example.yaml" \
    --params-file "$C_SPLIT_CFG" --params-file "$lio_overrides"
  sleep 3
  if [ "${START_C_EXPORTER:-1}" = "1" ]; then
    start_c_exporter "$FRAME_TOPIC" lidar
  fi
  play_bag
}

run_super_vio() {
  FRAME_TOPIC=${FRAME_TOPIC:-/lio/supervio/frame}
  IMAGE_TIME_TOPIC=${IMAGE_TIME_TOPIC:-/lio/supervio/image_time}
  local lio_overrides="$OUT/super_vio_lio_overrides.yaml"
  local vio_overrides="$OUT/super_vio_vio_overrides.yaml"
  write_overrides "$lio_overrides" \
    "split.frame_topic" "$FRAME_TOPIC" \
    "split.super_state_pose_is" "lidar" \
    "lio.output.map" "true"
  write_overrides "$vio_overrides" \
    "split.frame_topic" "$FRAME_TOPIC" \
    "split.image_time_topic" "$IMAGE_TIME_TOPIC" \
    "pcd_save.pcd_save_en" "false" \
    "time_offset.img_time_offset" "$IMG_TIME_OFFSET"
  run_bg super_lio ros2 run super_livo_split_bridge super_lio_split_bridge --ros-args \
    --params-file "$SUPER_CFG" --params-file "$D/config/split_example.yaml" \
    --params-file "$C_SPLIT_CFG" --params-file "$lio_overrides"
  sleep 3
  run_bg time_relay ros2 run fast_livo_split fl2_image_time_relay --ros-args \
    -p split.image_topic:=/left_camera/image \
    -p split.image_time_topic:="$IMAGE_TIME_TOPIC" \
    -p time_offset.img_time_offset:="$IMG_TIME_OFFSET"
  run_bg vio ros2 run fast_livo_split fl2_vio_node --ros-args \
    --params-file "$CFG" --params-file "$CAM" --params-file "$D/config/split_example.yaml" \
    --params-file "$vio_overrides"
  play_bag
}

rc=0
case "$GROUP" in
  fl2_vio)
    if [ "$DRY_RUN" = "1" ]; then
      echo "DRY exec D/scripts/run_split_bag.sh $PLAY_SECONDS (OUT=$OUT DOMAIN=$ROS_DOMAIN_ID)"
      exit 0
    fi
    set +e
    OUT="$OUT" ROS_DOMAIN_ID="$ROS_DOMAIN_ID" CPU_SET="$CPU_SET" \
      BAG="$BAG" RATE="$RATE" IMG_TIME_OFFSET="$IMG_TIME_OFFSET" QOS="$QOS" \
      bash "$D/scripts/run_split_bag.sh" "$PLAY_SECONDS" >"$OUT/d_runner.log" 2>&1
    rc=$?
    set -e
    ;;
  fl2_c) run_fl2_c ;;
  super_c) run_super_c ;;
  super_vio) run_super_vio ;;
  *) echo "invalid GROUP=$GROUP" >&2; exit 2 ;;
esac

if [ "$DRY_RUN" = "1" ]; then exit 0; fi
cleanup
record_node_status
config_args=()
for path in "$CFG" "$CAM" "$SUPER_CFG" "$C_ALGO_CFG" "$C_INTRINSIC_DISABLE" \
            "$C_SPLIT_CFG" "$QOS" "$D/config/split_example.yaml"; do
  if [ -f "$path" ]; then config_args+=(--config "$path"); fi
done
python3 "$PKG/scripts/summarize_group.py" "$OUT" --group "$GROUP" --rc "$rc" \
  --bag "$BAG" --rate "$RATE" --offset "$IMG_TIME_OFFSET" --domain "$ROS_DOMAIN_ID" \
  --inject "$INJECT" "${config_args[@]}"
echo "output=$OUT"
exit "$rc"
