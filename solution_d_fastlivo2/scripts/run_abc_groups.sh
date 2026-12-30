#!/bin/bash
# Serial Super-LIO x A/B/C factor-export/injection smoke groups.
# Only PIDs started by this script are terminated. No global pkill/shm cleanup.
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SOL="$(cd "$HERE/.." && pwd)"
ROOT="$(cd "$SOL/.." && pwd)"
SEQ=${SEQ:-banner4}
case "$SEQ" in
  banner4|move)
    BAG=${BAG:-/home/ywj/slam_data/livo_bag/banner4_one_ros2}
    SUPER_CFG=${SUPER_CFG:-$ROOT/common/super_livo_common/config/lio_move.yaml}
    A_CFG=${A_CFG:-$ROOT/solution_a_lightweight/super_livo_visual_a/config/visual_a_move.yaml}
    B_CFG=${B_CFG:-$ROOT/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_move.yaml}
    C_CFG=${C_CFG:-$ROOT/solution_c_high_precision_vio/super_livo_visual_c/config/visual_c_params.yaml}
    C_OVERLAY=${C_OVERLAY:-$SOL/config/visual_c_move_overrides.yaml}
    VISUAL_OFFSET=${VISUAL_IMG_TIME_OFFSET:--205899321.3040}
    INTRINSIC_CFG=${INTRINSIC_CFG:-$ROOT/config/camera_intrinsic.yaml}
    FAST_CALIB_CFG=${FAST_CALIB_CFG:-$ROOT/config/move_calib_1280.txt}
    ;;
  retail)
    BAG=${BAG:-/home/ywj/slam_data/livo_bag/retail/retail Street_2022-03-10.bag}
    SUPER_CFG=${SUPER_CFG:-$ROOT/third_party/Super-LIO/src/super_lio/config/livox_360.yaml}
    A_CFG=${A_CFG:-$ROOT/solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml}
    B_CFG=${B_CFG:-$ROOT/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_params.yaml}
    C_CFG=${C_CFG:-$ROOT/solution_c_high_precision_vio/super_livo_visual_c/config/visual_c_params.yaml}
    C_OVERLAY=${C_OVERLAY:-}
    VISUAL_OFFSET=${VISUAL_IMG_TIME_OFFSET:-0.1}
    INTRINSIC_CFG=${INTRINSIC_CFG:-$ROOT/config/camera_intrinsic.yaml}
    FAST_CALIB_CFG=${FAST_CALIB_CFG:-$ROOT/third_party/FAST-Calib-ROS2/output/calib_result.txt}
    ;;
  *) echo "SEQ must be banner4|move|retail"; exit 2 ;;
esac
OUT=${OUT:-/home/ywj/slam_data/output/abc-combination/$(date +%m%d_%H%M%S)}
PLAY_SECONDS=${PLAY_SECONDS:-55}
START_OFFSET=${START_OFFSET:-0}
RATE=${RATE:-2.0}
CPUS=${CPUS:-4-7}
BASE_DOMAIN=${ROS_DOMAIN_ID:-171}
# GROUPS is a readonly Bash array of the user's group IDs; use GROUP_LIST here.
GROUP_LIST=${GROUP_LIST:-S0 SA SB SC}
INJECT=${INJECT:-true}
QOS=${QOS:-$SOL/config/replay_qos.yaml}
PYTHON=${PYTHON:-python3}

if [ ! -d "$BAG" ]; then
  echo "BAG not found or not a directory: $BAG" >&2
  echo "Set BAG=/path/to/ros2_bag (for SEQ=retail also choose the real path)." >&2
  exit 2
fi
for cfg in "$SUPER_CFG" "$A_CFG" "$B_CFG" "$C_CFG"; do
  if [ ! -f "$cfg" ]; then
    echo "config not found: $cfg" >&2
    exit 2
  fi
done
if [ -n "$C_OVERLAY" ] && [ ! -f "$C_OVERLAY" ]; then
  echo "C overlay not found: $C_OVERLAY" >&2
  exit 2
fi
group_count=0
for group in $GROUP_LIST; do
  group_count=$((group_count + 1))
done
if ! [[ "$BASE_DOMAIN" =~ ^[0-9]+$ ]] || [ "$BASE_DOMAIN" -gt 232 ] ||
   [ "$((BASE_DOMAIN + group_count))" -gt 232 ]; then
  echo "ROS_DOMAIN_ID base must keep all per-group domains in 0..232 for CycloneDDS: base=$BASE_DOMAIN groups=$group_count" >&2
  exit 2
fi

if [ -e "$OUT" ]; then
  echo "Refusing to overwrite existing OUT: $OUT" >&2
  exit 2
fi
mkdir -p "$OUT"
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-SHM}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
unset CYCLONEDDS_URI

set +u
source /opt/ros/humble/setup.bash
if [ -f "$HOME/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash" ]; then
  source "$HOME/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash"
fi
source "$ROOT/build/install/setup.bash"
if [ -f "$ROOT/solution_c_high_precision_vio/install/setup.bash" ]; then
  source "$ROOT/solution_c_high_precision_vio/install/setup.bash"
fi
source "$ROOT/third_party/Super-LIO/install/setup.bash"
source "$ROOT/build/solution_d_fastlivo2_ws/install/setup.bash"
# Optional final overlays (space-separated setup.bash paths), useful when
# validating an isolated colcon workspace without touching another agent's ws.
if [ -n "${EXTRA_SETUP:-}" ]; then
  for setup_file in $EXTRA_SETUP; do
    if [ ! -f "$setup_file" ]; then
      echo "EXTRA_SETUP file not found: $setup_file" >&2
      exit 2
    fi
    source "$setup_file"
  done
fi
set -u

cleanup_pids() {
  local pids="$1"
  local pid
  for pid in $pids; do kill -INT "$pid" 2>/dev/null || true; done
  sleep 3
  for pid in $pids; do kill -KILL "$pid" 2>/dev/null || true; done
}

manifest_common() {
  local dir="$1" group="$2" visual="$3" inject="$4" domain="$5"
  {
    echo "group=$group"
    echo "lio_source=superlio"
    echo "visual=$visual"
    echo "inject=$inject"
    echo "factor_source=$visual"
    echo "ros_domain_id=$domain"
    echo "rmw=$RMW_IMPLEMENTATION"
    echo "bag=$BAG"
    echo "rate=$RATE"
    echo "play_seconds=$PLAY_SECONDS"
    echo "start_offset_s=$START_OFFSET"
    echo "cpus=$CPUS"
    echo "sequence=$SEQ"
    echo "visual_img_time_offset=$VISUAL_OFFSET"
    echo "super_cfg=$SUPER_CFG"
    echo "a_cfg=$A_CFG"
    echo "b_cfg=$B_CFG"
    echo "c_cfg=$C_CFG"
    echo "c_overlay=${C_OVERLAY:-none}"
    echo "intrinsic_cfg=$INTRINSIC_CFG"
    echo "fast_calib_cfg=$FAST_CALIB_CFG"
    echo "super_cfg_sha256=$(sha256sum "$SUPER_CFG" 2>/dev/null | cut -d' ' -f1)"
    echo "super_lio_lidar_imu=$(grep -a 'lio.extrinsic.lidar_imu:' "$SUPER_CFG" 2>/dev/null | head -1 | sed 's/^[[:space:]]*//')"
    echo "split_cfg_sha256=$(sha256sum "$SOL/config/split_example.yaml" | cut -d' ' -f1)"
    echo "compose_sha256=$(sha256sum "$SOL/launch/compose.launch.py" | cut -d' ' -f1)"
    echo "git_head=$(git -C "$ROOT" rev-parse HEAD 2>/dev/null || echo unknown)"
    echo "git_dirty=$(git -C "$ROOT" status --porcelain -- solution_d_fastlivo2/ws_src 2>/dev/null | wc -l)"
    echo "map_mode=world-cloud-proxy"
    echo "body_input=frame-or-lio-cloud_body_dense-optional"
    echo "factor_injection_host=super-lio-external-observe"
    echo "super_state_pose_is=lidar"
    echo "c_depth_source=lio_scan"
    echo "c_allow_vio_depth=false"
    echo "update_level_policy=preserve-native-level; see factor.update_level"
  } >"$dir/manifest.txt"
}

overall_rc=0
index=0
for group in $GROUP_LIST; do
  index=$((index + 1))
  domain=$((BASE_DOMAIN + index))
  dir="$OUT/$group"
  if [ -e "$dir" ]; then
    echo "Refusing to overwrite existing group directory: $dir" >&2
    overall_rc=2
    continue
  fi
  mkdir -p "$dir"
  case "$group" in
    S0) visual=none; inject=false ;;
    SA) visual=a_pipeline; inject=$INJECT ;;
    SB) visual=b; inject=$INJECT ;;
    SC) visual=c; inject=$INJECT ;;
    *) echo "unknown group $group (expected S0/SA/SB/SC)"; overall_rc=2; continue ;;
  esac
  manifest_common "$dir" "$group" "$visual" "$inject" "$domain"
  echo "=== $group visual=$visual inject=$inject domain=$domain out=$dir ==="

  export ROS_DOMAIN_ID=$domain
  override_file="$dir/final_overrides.yaml"
  cat >"$override_file" <<YAML
/**:
  ros__parameters:
    split:
      frame_topic: /lio/superlio/frame
      factor_topic: /lio/visual_factor
      inject: $inject
      only_source: "$(case "$visual" in a) echo a-odom-delta;; a_pipeline) echo a-pipeline-correction;; b) echo b-world-points;; c) echo c-host-rays;; *) echo "";; esac)"
      factor_trace_csv: "$dir/factor_trace.csv"
      max_factor_age_s: 0.20
      factor_time_mode: "${FACTOR_TIME_MODE:-image}"
      max_pose_gap_s: 0.25
      super_state_pose_is: "lidar"
    c_split:
      export_trace_csv: "$dir/c_export_trace.csv"
    super_livo_visual:
      img_time_offset: $VISUAL_OFFSET
      odom:
        tum_save_dir: "$dir"
YAML
  launch_args=(
    ros2 launch "$SOL/launch/compose.launch.py"
    lio_source:=superlio
    frame_topic:=/lio/superlio/frame
    image_time_topic:=/lio/superlio/image_time
    enable_fl2_vio:=false
    visual:="$visual"
    inject:="$inject"
    only_source:=auto
    factor_trace_csv:="$dir/factor_trace.csv"
    export_trace_csv:="$dir/export_trace.csv"
    max_factor_age_s:=0.20
    factor_time_mode:="${FACTOR_TIME_MODE:-image}"
    max_pose_gap_s:=0.25
    super_state_pose_is:=lidar
    c_depth_source:=lio_scan
    c_allow_vio_depth:=false
    visual_img_time_offset:="$VISUAL_OFFSET"
    super_lio_params_file:="$SUPER_CFG"
    visual_a_params_file:="$A_CFG"
    visual_b_params_file:="$B_CFG"
    visual_c_params_file:="$C_CFG"
    visual_c_overlay:="$C_OVERLAY"
    camera_intrinsic_yaml:="$INTRINSIC_CFG"
    fast_calib_result:="$FAST_CALIB_CFG"
    output_dir:="$dir"
    extra_params_file:="$override_file"
  )
  if command -v setsid >/dev/null 2>&1 && command -v taskset >/dev/null 2>&1; then
    setsid taskset -c "$CPUS" "${launch_args[@]}" >"$dir/nodes.log" 2>&1 &
  elif command -v setsid >/dev/null 2>&1; then
    setsid "${launch_args[@]}" >"$dir/nodes.log" 2>&1 &
  elif command -v taskset >/dev/null 2>&1; then
    taskset -c "$CPUS" "${launch_args[@]}" >"$dir/nodes.log" 2>&1 &
  else
    "${launch_args[@]}" >"$dir/nodes.log" 2>&1 &
  fi
  launch_pid=$!
  sleep 8

  # Record raw and post-update trajectories separately. These recorders only
  # subscribe; they never alter the LIO or visual pipeline.
  recorder_pids=()
  "$PYTHON" "$SOL/scripts/record_trajectory.py" \
    --topic /lio/superlio/pre_visual_odom --output "$dir/pre_visual.tum" \
    >"$dir/pre_record.log" 2>&1 & recorder_pids+=("$!")
  "$PYTHON" "$SOL/scripts/record_trajectory.py" \
    --topic /lio/superlio/post_visual_odom --output "$dir/post_visual.tum" \
    >"$dir/post_record.log" 2>&1 & recorder_pids+=("$!")
  sleep 2

  play_cmd=(ros2 bag play "$BAG" --rate "$RATE"
             --topics /livox/lidar /livox/imu /left_camera/image
             --start-offset "$START_OFFSET" --disable-keyboard-controls)
  if [ -f "$QOS" ]; then
    play_cmd+=(--qos-profile-overrides-path "$QOS")
  fi
  if command -v taskset >/dev/null 2>&1; then
    timeout "$PLAY_SECONDS" taskset -c "$CPUS" "${play_cmd[@]}" >"$dir/play.log" 2>&1
  else
    timeout "$PLAY_SECONDS" "${play_cmd[@]}" >"$dir/play.log" 2>&1
  fi
  play_rc=$?
  echo "play_rc=$play_rc" >>"$dir/manifest.txt"
  sleep 5
  if kill -INT -- "-$launch_pid" 2>/dev/null; then
    :  # setsid launch: signal the complete process group only.
  else
    kill -INT "$launch_pid" 2>/dev/null || true
  fi
  sleep 5
  if kill -KILL -- "-$launch_pid" 2>/dev/null; then
    :
  elif kill -0 "$launch_pid" 2>/dev/null; then
    kill -KILL "$launch_pid" 2>/dev/null || true
  fi
  wait "$launch_pid" 2>/dev/null || true
  launch_rc=$?
  for recorder_pid in "${recorder_pids[@]}"; do
    kill -INT "$recorder_pid" 2>/dev/null || true
  done
  sleep 2
  for recorder_pid in "${recorder_pids[@]}"; do
    kill -KILL "$recorder_pid" 2>/dev/null || true
    wait "$recorder_pid" 2>/dev/null || true
  done
  {
    echo "launch_pid=$launch_pid"
    echo "launch_wait_rc=$launch_rc"
    echo "play_rc=$play_rc"
    echo "stopped_at=$(date -Is)"
    echo "update_level=post-update-pose6-or-iterative-reproj-6 (see factor.update_level)"
    echo "trajectory_pre=/lio/superlio/pre_visual_odom -> pre_visual.tum"
    echo "trajectory_post=/lio/superlio/post_visual_odom -> post_visual.tum"
  } >>"$dir/manifest.txt"
  {
    echo -e "scope\tpid\twait_rc\tnote"
    echo -e "launch\t$launch_pid\t$launch_rc\tros2 launch process group"
    echo -e "bag_play\t-\t$play_rc\t124 means bounded timeout"
  } >"$dir/node_status.tsv"
  cp -f "$SUPER_CFG" "$dir/effective_super.yaml" 2>/dev/null || true
  cp -f "$A_CFG" "$dir/effective_a.yaml" 2>/dev/null || true
  cp -f "$B_CFG" "$dir/effective_b.yaml" 2>/dev/null || true
  cp -f "$C_CFG" "$dir/effective_c.yaml" 2>/dev/null || true
  if [ -f "$C_OVERLAY" ]; then cp -f "$C_OVERLAY" "$dir/effective_c_overlay.yaml"; fi
  if [ -f "$dir/factor_trace.csv" ]; then
    trace_rows=$(wc -l <"$dir/factor_trace.csv")
    echo "factor_trace_rows=$((trace_rows > 0 ? trace_rows - 1 : 0))" >>"$dir/manifest.txt"
  else
    echo "factor_trace_rows=0" >>"$dir/manifest.txt"
  fi
  trajectory_args=()
  if [ -f "$dir/pre_visual.tum" ]; then
    trajectory_args+=(--trajectory "$dir/pre_visual.tum")
  fi
  if [ -f "$dir/post_visual.tum" ]; then
    trajectory_args+=(--trajectory "$dir/post_visual.tum")
  fi
  if [ ${#trajectory_args[@]} -eq 0 ] && [ -f "$dir/odom.tum" ]; then
    trajectory_args=(--trajectory "$dir/odom.tum")
  fi
  "$PYTHON" "$SOL/scripts/summarize_run.py" "$dir" \
    "${trajectory_args[@]}" --output-dir "$dir" \
    >>"$dir/summarize.log" 2>&1 || overall_rc=$?
  "$PYTHON" - "$dir" "$group" "$play_rc" <<'PY'
import json
import pathlib
import sys

run_dir = pathlib.Path(sys.argv[1])
group = sys.argv[2]
play_rc = int(sys.argv[3])
problems = []
if play_rc not in (0, 124):  # 124 is the expected bounded playback timeout.
    problems.append(f"bag playback rc={play_rc}")

summary_path = run_dir / "summary.json"
data = {}
if not summary_path.is_file():
    problems.append("summary.json missing")
else:
    try:
        data = json.loads(summary_path.read_text(errors="replace"))
    except (OSError, ValueError) as exc:
        problems.append(f"summary.json unreadable: {exc}")
    else:
        frames = data.get("super", {}).get("frames")
        if not isinstance(frames, int) or frames <= 0:
            problems.append(f"no Super-LIO frames (frames={frames})")
        if group != "S0":
            arm = {"SA": "a", "SB": "b", "SC": "c"}[group]
            published = data.get("factor", {}).get(arm, {}).get("published")
            if not isinstance(published, int):
                problems.append("visual exporter produced no final statistics")

nodes_log = (run_dir / "nodes.log").read_text(errors="replace") \
    if (run_dir / "nodes.log").is_file() else ""
for marker in ("process has died", "Failed to create unicast sockets",
               "failed to initialize rcl node", "Segmentation fault"):
    if marker in nodes_log:
        problems.append(f"node failure marker: {marker}")

if problems:
    print(f"GROUP_VALIDATION_FAILED {group}: " + "; ".join(problems))
    sys.exit(1)
print(f"GROUP_VALIDATION_PASSED {group}")
PY
  validation_rc=$?
  if [ "$validation_rc" -ne 0 ]; then
    overall_rc=1
  fi
  echo "group_validation_rc=$validation_rc" >>"$dir/manifest.txt"
done

"$PYTHON" - "$OUT" <<'PY'
import json, pathlib, sys
out = pathlib.Path(sys.argv[1])
rows = []
for group in ("S0", "SA", "SB", "SC"):
    path = out / group / "summary.json"
    if not path.is_file():
        continue
    data = json.loads(path.read_text(errors="replace"))
    rows.append((group, data))
lines = ["# A/B/C 分组冒烟汇总", "", f"输出：`{out}`", "",
         "| 组 | LIO frames | factor published | applied | rejected | stale | duplicate |",
         "|---|---:|---:|---:|---:|---:|---:|"]
for group, data in rows:
    sup = data.get("super", {})
    fac = data.get("factor", {})
    arm = {"S0": "a", "SA": "a", "SB": "b", "SC": "c"}[group]
    f = fac.get(arm, {})
    lines.append("| {} | {} | {} | {} | {} | {} | {} |".format(
        group, sup.get("frames"), f.get("published"), sup.get("applied"),
        sup.get("rejected"), sup.get("stale"), sup.get("duplicate")))
(out / "groups_summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
print("\n".join(lines))
PY

echo "output=$OUT"
exit "$overall_rc"
