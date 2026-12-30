#!/bin/bash
# Run one bag through the three LIVO arms (A / B / FL2) in parallel on one shared
# ROS domain (single ros2 bag play + optional compressed->raw republish), then
# post-process each arm into a colored-only PCD under /home/ywj/slam_data/pcd/<bag>/<algo>/.
#
# Usage: run_bag.sh <bag_key>
# Env overrides for partial reruns:
#   ARMS="a b fl2"  subset of arms to run (default all three)
#   PLAY_RATE=...   ros2 bag play rate; 不传时按场景用默认倍率
#                   （Bright 0.4 / r3live_degenerate_seq_00 0.4 / banner4 0.7 /
#                    r3live_hku_campus_seq_03 0.26 / rtk_construction_seq2 0.5 / 其余 1.0）
#   CORES_A / CORES_B / CORES_FL2 / CORES_PLAY  taskset masks
#
# FL2 彩点云默认配置（2026-12-30 定版，追平 fork 版本；configs/fl2/<key>.yaml 内也显式写了同组值）：
#   vio.visual_map_window_sec=0.0  不裁剪视觉地图窗口，由 fork vio_pv_accum_ 累积
#   publish.color_on_vio=true      publish.keep_uncolored_points=false（仅保留着色点）
#   pcd_save.filter_size_pcd=0.0   PCD 不做体素降采样/去重，保留跨帧重复投影点
#   pcd_save.pcd_save_en=true      pcd_save.interval=FL2_INTERVAL（manifest：rtk=50 分片合并，其余 -1）
#   common.img_en=1                preprocess.blind 取各场景 yaml
# 每轮调参实验请显式传环境变量覆盖（如 FL2_VMW=60.0），不要改这里的默认值。
# Exit codes: 0 = all requested arms produced valid colored PCD; 1 = locked/bad usage;
#             3 = FL2 failed to start; 4 = at least one arm failed.
set -o pipefail

REPO=/home/ywj/git/Super-LIVO
SCRIPTS=$REPO/experiments/scripts/pcd_baseline
PCD_ROOT=/home/ywj/slam_data/pcd
FL2_LOG_PCD=/home/ywj/git/Super-LIVO/build/fastlivo2_ws/src/fast_livo/Log/pcd
LOCK=/tmp/pcd_baseline.lock

ARMS=${ARMS:-"a b fl2"}
PLAY_RATE_OVERRIDE=${PLAY_RATE:-}
CORES_A=${CORES_A:-0-3}
CORES_B=${CORES_B:-4-7}
CORES_FL2=${CORES_FL2:-8-11}
CORES_PLAY=${CORES_PLAY:-12-13}
# Optional image throttle in front of FL2 (Hz). Only valid for fl2-only runs.
FL2_IMG_THROTTLE_HZ=${FL2_IMG_THROTTLE_HZ:-}
# FL2 的 vio.visual_map_window_sec：0.0 = 不裁剪，交由 vio_pv_accum_ 累积窗口（追平配置，默认）
FL2_VMW=${FL2_VMW:-0.0}
has_arm() { case " $ARMS " in *" $1 "*) return 0 ;; *) return 1 ;; esac; }

KEY=${1:-}
if [ -z "$KEY" ]; then echo "usage: $0 <bag_key>"; exit 1; fi
# 各场景默认播放倍率（FL2 追平配置）：1x 跟不上/发散的场景降速，显式 PLAY_RATE 优先。
if [ -n "$PLAY_RATE_OVERRIDE" ]; then
  PLAY_RATE=$PLAY_RATE_OVERRIDE
else
  case "$KEY" in
    Bright_Screen_Wall|r3live_degenerate_seq_00) PLAY_RATE=0.4 ;;
    banner4) PLAY_RATE=0.7 ;;
    r3live_hku_campus_seq_03) PLAY_RATE=0.26 ;;
    rtk_construction_seq2) PLAY_RATE=0.5 ;;
    touring_course) PLAY_RATE=0.5 ;;
    *) PLAY_RATE=1.0 ;;
  esac
fi
eval "$(python3 "$SCRIPTS/bag_info.py" --shell "$KEY")" || { echo "bag_info failed for $KEY"; exit 1; }
B_OFFLINE=${B_OFFLINE:-0}
for _a in $ARMS; do
  case "$_a" in a|b|fl2) ;; *) echo "unknown arm in ARMS: $_a"; exit 1 ;; esac
done
if [ -n "$FL2_IMG_THROTTLE_HZ" ]; then
  if ! has_arm fl2; then echo "FL2_IMG_THROTTLE_HZ requires fl2 arm"; exit 1; fi
  if has_arm a || has_arm b; then echo "FL2_IMG_THROTTLE_HZ is only supported for fl2-only runs"; exit 1; fi
fi

WORK=$PCD_ROOT/$KEY
mkdir -p "$WORK"

# serialize bags across concurrent invocations
exec 9>"$LOCK"
if ! flock -n 9; then echo "[$KEY] another bag run holds the lock, abort"; exit 1; fi

log() { echo "[$(date '+%F %T')] [$KEY] $*"; }

LEFTOVER_RE='/demo_nodes_cpp/parameter_[b]lackboard|super_livo_node|visual_a_app|visual_a_node|visual_b_app|visual_b_node|fastlivo_mapping|latency_probe|image_transport[/ ]republish|/lib/topic_tools/[t]hrottle|ros2 bag play|ros2 bag record|mcap_play.py'

BB_PID=""
FL2_PID=""
A_PID=""
B_PID=""
REPUB_PID=""
THROTTLE_PID=""
PLAY_PID=""

cleanup() {
  for p in "$PLAY_PID" "$REPUB_PID" "$THROTTLE_PID" "$A_PID" "$B_PID" "$FL2_PID" "$BB_PID"; do
    [ -n "$p" ] && kill -9 "$p" 2>/dev/null
  done
  pkill -9 -f "$LEFTOVER_RE" 2>/dev/null
  pkill -9 -x visual_a_app 2>/dev/null
  pkill -9 -x visual_b_app 2>/dev/null
}
trap cleanup EXIT

# ---------------------------------------------------------------- pre-clean
log "bag_dir=$BAG_DIR duration=${BAG_DURATION_SEC}s img=$IMG_TOPIC lidar=$LIDAR_TOPIC imu=$IMU_TOPIC compressed=${COMPRESSED_TOPIC:-none} deg=${DEGENERATE} b_offline=$B_OFFLINE arms=[$ARMS] rate=$PLAY_RATE fl2_vmw=$FL2_VMW cores a=$CORES_A b=$CORES_B fl2=$CORES_FL2 play=$CORES_PLAY"
pkill -f "$LEFTOVER_RE" 2>/dev/null
for _ in $(seq 1 15); do
  pgrep -f "$LEFTOVER_RE" >/dev/null 2>&1 || break
  sleep 1
done
pkill -9 -f "$LEFTOVER_RE" 2>/dev/null
pkill -9 -x visual_a_app 2>/dev/null
pkill -9 -x visual_b_app 2>/dev/null
sleep 1
rm -f /dev/shm/fastrtps_* /dev/shm/fast_datachannel_* /dev/shm/sem.fastrtps_* 2>/dev/null

for _a in $ARMS; do
  rm -rf "$WORK/$_a"; mkdir -p "$WORK/$_a"
  rm -f "$WORK/$_a/${KEY}_${_a}_colored.pcd" "$WORK/$_a/${KEY}_${_a}_stats.json"
done
rm -f "$WORK/play.log" "$WORK/republish.log"
if has_arm fl2; then rm -f "$FL2_LOG_PCD"/*.pcd 2>/dev/null; fi

# ---------------------------------------------------------------- FL2 image throttle
FL2_CFG_EFF="$FL2_CFG"
FL2_IMG_EFF="$IMG_TOPIC"
THROTTLE_IN=""
THROTTLE_OUT=""
REPUB_IN=""
REPUB_OUT=""
if [ -n "$FL2_IMG_THROTTLE_HZ" ]; then
  FL2_IMG_EFF="${IMG_TOPIC}_fl2"
  if [ -n "$COMPRESSED_TOPIC" ]; then
    THROTTLE_IN="$COMPRESSED_TOPIC"
    THROTTLE_OUT="${COMPRESSED_TOPIC}_fl2"
    REPUB_IN="$THROTTLE_OUT"
    REPUB_OUT="$FL2_IMG_EFF"
  else
    THROTTLE_IN="$IMG_TOPIC"
    THROTTLE_OUT="$FL2_IMG_EFF"
  fi
  FL2_CFG_EFF="$WORK/fl2/fl2_cfg_eff.yaml"
  sed "s|img_topic: .*|img_topic: ${FL2_IMG_EFF}|" "$FL2_CFG" > "$FL2_CFG_EFF"
  log "FL2 image throttle: $THROTTLE_IN -> $THROTTLE_OUT @ ${FL2_IMG_THROTTLE_HZ} Hz, fl2 img_topic=$FL2_IMG_EFF"
fi

# ---------------------------------------------------------------- launchers
start_blackboard() {
(
  set +e
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash
  source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
  export LD_LIBRARY_PATH=/home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/vikit_common/lib:${LD_LIBRARY_PATH:-}
  export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset ROS_LOCALHOST_ONLY
  exec taskset -c "$CORES_PLAY" /opt/ros/humble/lib/demo_nodes_cpp/parameter_blackboard \
    --ros-args --params-file "$FL2_CAM_CFG" > "$WORK/fl2/blackboard.log" 2>&1
) &
BB_PID=$!
}

start_fl2() {
(
  set +e
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash
  source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
  export LD_LIBRARY_PATH=/home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/vikit_common/lib:${LD_LIBRARY_PATH:-}
  export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset ROS_LOCALHOST_ONLY
  exec taskset -c "$CORES_FL2" /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args \
    --params-file "$FL2_CFG_EFF" --params-file "$FL2_CAM_CFG" \
    -p evo.seq_name:="${KEY}_fl2" \
    -p publish.keep_uncolored_points:=false \
    -p pcd_save.filter_size_pcd:=0.0 \
    -p pcd_save.pcd_save_en:=true \
    -p pcd_save.interval:="${FL2_INTERVAL}" \
    -p common.img_en:=1 \
    -p vio.visual_map_window_sec:=${FL2_VMW} \
    > "$WORK/fl2/node.log" 2>&1
) &
FL2_PID=$!
}

A_ARGS=(--ros-args --params-file "$LIO_BASE" --params-file "$A_CFG" -p lio.sc_pgo.enable:=false -p lio.map.save_map:=false)
B_ARGS=(--ros-args --params-file "$LIO_BASE" --params-file "$B_CFG" -p lio.sc_pgo.enable:=false -p lio.map.save_map:=false)
if [ "$DEGENERATE" = "1" ]; then
  A_ARGS+=(-p lio.observe.degeneracy_detect_en:=true -p lio.observe.degen_trans_only:=1)
  B_ARGS+=(-p lio.observe.degeneracy_detect_en:=true -p lio.observe.degen_trans_only:=1)
fi

start_a() {
(
  set +e
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash
  source /home/ywj/git/Super-LIVO/build/install/setup.bash
  source /home/ywj/git/Super-LIVO/build/a_improve_ws/install/setup.bash
  export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset ROS_LOCALHOST_ONLY
  exec taskset -c "$CORES_A" /home/ywj/git/Super-LIVO/build/a_improve_ws/build/super_livo_visual_a/visual_a_app \
    "${A_ARGS[@]}" > "$WORK/a/node.log" 2>&1
) &
A_PID=$!
}

start_b() {
(
  set +e
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash
  source /home/ywj/git/Super-LIVO/build/install/setup.bash
  export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset ROS_LOCALHOST_ONLY
  exec taskset -c "$CORES_B" /home/ywj/git/Super-LIVO/build/super_livo_visual_b/visual_b_app \
    "${B_ARGS[@]}" > "$WORK/b/node.log" 2>&1
) &
B_PID=$!
}

# ---------------------------------------------------------------- start FL2
T0=$(date +%s)
FL2_OK=1
if has_arm fl2; then
  FL2_OK=0
  start_blackboard
  sleep 3
  for attempt in 1 2 3; do
    start_fl2
    for _ in $(seq 1 25); do
      if grep -q '^scale:' "$WORK/fl2/node.log" 2>/dev/null; then FL2_OK=1; break; fi
      kill -0 "$FL2_PID" 2>/dev/null || break
      sleep 1
    done
    if [ "$FL2_OK" = "1" ]; then
      log "FL2 ready (attempt $attempt)"
      break
    fi
    log "FL2 not ready (attempt $attempt), restarting blackboard"
    kill -9 "$FL2_PID" 2>/dev/null
    wait "$FL2_PID" 2>/dev/null
    pkill -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
    sleep 1
    pkill -9 -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
    start_blackboard
    sleep 5
  done
  if [ "$FL2_OK" != "1" ]; then
    log "ERROR: FL2 failed to start after 3 attempts"
    echo '{"key":"'"$KEY"'","ok":false,"error":"fl2_start_failed"}' > "$WORK/run_summary.json"
    exit 3
  fi
fi

# ---------------------------------------------------------------- start A/B
A_ALIVE=-1; B_ALIVE=-1
if has_arm a; then start_a; else A_PID=""; fi
if has_arm b; then start_b; else B_PID=""; fi
sleep 8
[ -n "$A_PID" ] && { kill -0 "$A_PID" 2>/dev/null && A_ALIVE=1 || A_ALIVE=0; }
[ -n "$B_PID" ] && { kill -0 "$B_PID" 2>/dev/null && B_ALIVE=1 || B_ALIVE=0; }
FL2_ALIVE=-1
[ -n "$FL2_PID" ] && { kill -0 "$FL2_PID" 2>/dev/null && FL2_ALIVE=1 || FL2_ALIVE=0; }
log "A alive=$A_ALIVE B alive=$B_ALIVE FL2 alive=$FL2_ALIVE"
if [ "$A_ALIVE" = "0" ] || [ "$B_ALIVE" = "0" ]; then
  log "WARN: A or B died before playback; continuing to collect whatever is available"
  [ "$A_ALIVE" = "0" ] && tail -n 5 "$WORK/a/node.log"
  [ "$B_ALIVE" = "0" ] && tail -n 5 "$WORK/b/node.log"
fi

# ---------------------------------------------------------------- throttle + republish
if [ -n "$THROTTLE_IN" ]; then
  (
    set +e
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    unset ROS_LOCALHOST_ONLY
    exec taskset -c "$CORES_PLAY" /opt/ros/humble/lib/topic_tools/throttle messages \
      "$THROTTLE_IN" "$FL2_IMG_THROTTLE_HZ" "$THROTTLE_OUT" > "$WORK/fl2/throttle.log" 2>&1
  ) &
  THROTTLE_PID=$!
  sleep 2
fi
if [ -n "$COMPRESSED_TOPIC" ]; then
  REPUB_IN_TOPIC="${REPUB_IN:-$COMPRESSED_TOPIC}"
  REPUB_OUT_TOPIC="${REPUB_OUT:-$IMG_TOPIC}"
  (
    set +e
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    unset ROS_LOCALHOST_ONLY
    exec taskset -c "$CORES_PLAY" /opt/ros/humble/lib/image_transport/republish compressed raw --ros-args \
      -r in/compressed:="$REPUB_IN_TOPIC" -r out:="$REPUB_OUT_TOPIC" > "$WORK/republish.log" 2>&1
  ) &
  REPUB_PID=$!
  sleep 2
fi

# ---------------------------------------------------------------- playback
NEED_PLAY=1
if ! has_arm a && ! has_arm fl2 && has_arm b && [ "$B_OFFLINE" = "1" ]; then NEED_PLAY=0; fi
PLAY_RC=0
PLAY_ELAPSED=0
if [ "$NEED_PLAY" = "1" ]; then
PLAY_TOPICS="$LIDAR_TOPIC $IMU_TOPIC ${COMPRESSED_TOPIC:-$IMG_TOPIC}"
log "play topics: $PLAY_TOPICS"
# deep publisher history so a momentarily busy subscriber does not cause drops
QOS_FILE="$WORK/qos_override.yaml"
{
  printf '%s:\n  history: keep_last\n  depth: 4000\n  reliability: reliable\n  durability: volatile\n' "$IMU_TOPIC"
  printf '%s:\n  history: keep_last\n  depth: 100\n  reliability: reliable\n  durability: volatile\n' "$LIDAR_TOPIC"
  for _t in "$IMG_TOPIC" ${COMPRESSED_TOPIC:-}; do
    printf '%s:\n  history: keep_last\n  depth: 300\n  reliability: reliable\n  durability: volatile\n' "$_t"
  done
} > "$QOS_FILE"
log "qos override: $QOS_FILE"
(
  set +e
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash   # livox_ros_driver2 msgs
  source /home/ywj/git/Super-LIVO/build/install/setup.bash
  export ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset ROS_LOCALHOST_ONLY
  if [ -n "${MCAP_FILE:-}" ]; then
    MCAP_TIME_ARGS=()
    if [ -n "${MCAP_IMG_TIME_SCALE:-}" ] || [ -n "${MCAP_IMG_TIME_OFFSET:-}" ]; then
      MCAP_TIME_ARGS=(--img-time-scale "${MCAP_IMG_TIME_SCALE:-1.0}" --img-time-offset "${MCAP_IMG_TIME_OFFSET:-0.0}")
    fi
    exec taskset -c "$CORES_PLAY" python3 "$SCRIPTS/mcap_play.py" --mcap "$MCAP_FILE" --rate "$PLAY_RATE" \
      --topics $PLAY_TOPICS "${MCAP_TIME_ARGS[@]}" < /dev/null > "$WORK/play.log" 2>&1
  fi
  exec taskset -c "$CORES_PLAY" ros2 bag play "$BAG_DIR" --rate "$PLAY_RATE" --disable-keyboard-controls \
    --qos-profile-overrides-path "$QOS_FILE" \
    --topics $PLAY_TOPICS < /dev/null > "$WORK/play.log" 2>&1
) &
PLAY_PID=$!
PLAY_START=$(date +%s)
PLAY_MAX=$(python3 -c "print(int($BAG_DURATION_SEC / max($PLAY_RATE, 0.05) + 150))")
while kill -0 "$PLAY_PID" 2>/dev/null; do
  NOW=$(date +%s)
  if [ $((NOW - PLAY_START)) -gt "$PLAY_MAX" ]; then
    log "ERROR: playback timeout after ${PLAY_MAX}s, killing play"
    kill -INT "$PLAY_PID" 2>/dev/null
    sleep 2
    kill -9 "$PLAY_PID" 2>/dev/null
    break
  fi
  sleep 2
done
wait "$PLAY_PID" 2>/dev/null
PLAY_RC=$?
PLAY_ELAPSED=$(( $(date +%s) - PLAY_START ))
log "playback ended rc=$PLAY_RC elapsed=${PLAY_ELAPSED}s"
sleep 5
else
  log "offline B only: skip ros2 bag play"
fi

# let FL2 drain whatever it buffered before stopping it (stall = buffer empty)
if [ -n "$FL2_PID" ] && kill -0 "$FL2_PID" 2>/dev/null; then
  DRAIN_START=$(date +%s)
  DRAIN_LAST=""
  DRAIN_STALL=0
  while [ $(( $(date +%s) - DRAIN_START )) -lt 120 ]; do
    DRAIN_CUR=$(grep 'get imu at time' "$WORK/fl2/node.log" 2>/dev/null | tail -n 1 | sed 's/.*get imu at time: //')
    if [ "$DRAIN_CUR" = "$DRAIN_LAST" ]; then DRAIN_STALL=$((DRAIN_STALL + 1)); else DRAIN_STALL=0; fi
    DRAIN_LAST="$DRAIN_CUR"
    [ "$DRAIN_STALL" -ge 2 ] && break
    kill -0 "$FL2_PID" 2>/dev/null || break
    sleep 3
  done
  log "FL2 drain wait done in $(( $(date +%s) - DRAIN_START ))s (last_imu=${DRAIN_LAST:-none} stall=$DRAIN_STALL)"
fi

# ---------------------------------------------------------------- shutdown
log "sending SIGINT to arms: $ARMS (b_offline=$B_OFFLINE)"
has_arm a && pkill -INT -x visual_a_app 2>/dev/null
has_arm b && [ "$B_OFFLINE" != "1" ] && pkill -INT -x visual_b_app 2>/dev/null
[ -n "$FL2_PID" ] && kill -INT "$FL2_PID" 2>/dev/null

FL2_EXIT=-1
if [ -n "$FL2_PID" ]; then
  FL2_WAIT_START=$(date +%s)
  for _ in $(seq 1 180); do
    kill -0 "$FL2_PID" 2>/dev/null || break
    sleep 2
  done
  kill -9 "$FL2_PID" 2>/dev/null
  wait "$FL2_PID" 2>/dev/null
  FL2_EXIT=$?
  log "FL2 exited rc=$FL2_EXIT wait=$(( $(date +%s) - FL2_WAIT_START ))s"
fi

if has_arm a; then
  for _ in $(seq 1 40); do
    pgrep -x visual_a_app >/dev/null 2>&1 || break
    sleep 2
  done
  pkill -9 -x visual_a_app 2>/dev/null
  log "A stopped"
fi

if has_arm b; then
  if [ "$B_OFFLINE" = "1" ]; then
    # offline B feeds itself from the bag and exits after the last message;
    # never SIGINT it early, wait for natural completion.
    B_WAIT_START=$(date +%s)
    B_MAX=$(python3 -c "print(max(900, int($BAG_DURATION_SEC * 8 + 300)))")
    B_LAST_LOG=0
    while kill -0 "$B_PID" 2>/dev/null; do
      NOW=$(date +%s)
      if [ $((NOW - B_WAIT_START)) -gt "$B_MAX" ]; then
        log "ERROR: offline B timeout after ${B_MAX}s, killing"
        kill -9 "$B_PID" 2>/dev/null
        break
      fi
      if [ $((NOW - B_LAST_LOG)) -ge 60 ]; then
        log "B offline running $((NOW - B_WAIT_START))s: $(tail -n 1 "$WORK/b/node.log" 2>/dev/null | cut -c1-160)"
        B_LAST_LOG=$NOW
      fi
      sleep 3
    done
    wait "$B_PID" 2>/dev/null
    B_EXIT=$?
    log "B offline exited rc=$B_EXIT wait=$(( $(date +%s) - B_WAIT_START ))s"
  else
    for _ in $(seq 1 90); do
      pgrep -x visual_b_app >/dev/null 2>&1 || break
      sleep 2
    done
    pkill -9 -x visual_b_app 2>/dev/null
    log "B stopped"
  fi
fi

pkill -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
sleep 1
pkill -9 -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
[ -n "$REPUB_PID" ] && kill -9 "$REPUB_PID" 2>/dev/null
[ -n "$THROTTLE_PID" ] && kill -9 "$THROTTLE_PID" 2>/dev/null
BB_PID=""

# ---------------------------------------------------------------- collect
FILTER="python3 $SCRIPTS/filter_pcd.py"

A_RC=0
if has_arm a; then
A_RAW="$WORK/a/super_livo_visual_a_colored.pcd"
A_RC=10
if [ -f "$A_RAW" ]; then
  $FILTER --mode a --out "$WORK/a/${KEY}_a_colored.pcd" --stats "$WORK/a/${KEY}_a_stats.json" "$A_RAW" > "$WORK/a/filter.log" 2>&1
  A_RC=$?
  if [ $A_RC -eq 0 ]; then rm -f "$A_RAW"; else log "A filter failed rc=$A_RC"; fi
else
  log "ERROR: A raw pcd missing: $A_RAW"
fi
fi

B_RC=0
if has_arm b; then
B_RAW="$WORK/b/lio_dense_world.pcd"
B_RC=10
if [ -f "$B_RAW" ]; then
  $FILTER --mode b --out "$WORK/b/${KEY}_b_colored.pcd" --stats "$WORK/b/${KEY}_b_stats.json" "$B_RAW" > "$WORK/b/filter.log" 2>&1
  B_RC=$?
  if [ $B_RC -eq 0 ]; then rm -f "$B_RAW"; else log "B filter failed rc=$B_RC"; fi
else
  log "ERROR: B raw pcd missing: $B_RAW"
fi
fi

FL2_RC=0
if has_arm fl2; then
FL2_RC=10
shopt -s nullglob
fl2_src=( "$FL2_LOG_PCD"/*.pcd )
shopt -u nullglob
if [ ${#fl2_src[@]} -gt 0 ]; then
  mv "${fl2_src[@]}" "$WORK/fl2/" 2>/dev/null
  mapfile -t fl2_shards < <(ls "$WORK/fl2"/*.pcd 2>/dev/null | sort -n)
  if [ ${#fl2_shards[@]} -gt 0 ]; then
    log "FL2 shards: ${#fl2_shards[@]}"
    $FILTER --mode fl2 --merge --out "$WORK/fl2/${KEY}_fl2_colored.pcd" --stats "$WORK/fl2/${KEY}_fl2_stats.json" "${fl2_shards[@]}" > "$WORK/fl2/filter.log" 2>&1
    FL2_RC=$?
    if [ $FL2_RC -eq 0 ]; then rm -f "${fl2_shards[@]}"; else log "FL2 filter failed rc=$FL2_RC"; fi
  fi
else
  log "ERROR: FL2 produced no pcd under $FL2_LOG_PCD"
fi
fi

# ---------------------------------------------------------------- summary
python3 - "$KEY" "$WORK" "$PCD_ROOT" "$ARMS" "$A_RC" "$B_RC" "$FL2_RC" "$PLAY_RC" "$FL2_EXIT" "$T0" "$(( $(date +%s) - T0 ))" "$PLAY_RATE" <<'PY'
import json, os, sys
key, work, pcd_root, arms_s, a_rc, b_rc, fl2_rc, play_rc, fl2_exit, t0, total, rate = sys.argv[1:13]
selected = arms_s.split()
summary_path = os.path.join(work, "run_summary.json")
prev = {}
if os.path.isfile(summary_path):
    try:
        prev = json.load(open(summary_path))
    except Exception:
        prev = {}
arms = dict(prev.get("arms", {}))
for arm, rc in (("a", int(a_rc)), ("b", int(b_rc)), ("fl2", int(fl2_rc))):
    if arm not in selected:
        continue
    pcd = os.path.join(work, arm, f"{key}_{arm}_colored.pcd")
    st = os.path.join(work, arm, f"{key}_{arm}_stats.json")
    info = {"filter_rc": rc, "pcd": pcd, "pcd_exists": os.path.isfile(pcd), "stats": st, "stats_exists": os.path.isfile(st)}
    if os.path.isfile(st):
        with open(st) as f:
            s = json.load(f)
        info.update({"ok": s.get("ok"), "output_points": s.get("output_points"), "total_in": s.get("total_in"),
                     "dropped_uncolored": s.get("dropped_uncolored"), "output_alpha0": s.get("output_alpha0"),
                     "output_exact_black": s.get("output_exact_black"), "output_bytes": s.get("output_bytes")})
    info["ok"] = bool(info.get("ok") and info["pcd_exists"])
    arms[arm] = info
summary = {"key": key, "ok": all(v.get("ok") for v in arms.values()), "arms": arms,
           "play_rc": int(play_rc), "fl2_exit": int(fl2_exit), "total_sec": int(total),
           "play_rate": float(rate), "last_arms": selected}
with open(summary_path, "w") as f:
    json.dump(summary, f, indent=2)
print(json.dumps({k: (v.get("ok"), v.get("output_points")) for k, v in arms.items()}))
PY
SUMMARY_RC=$?

if [ $SUMMARY_RC -ne 0 ] || [ $A_RC -ne 0 ] || [ $B_RC -ne 0 ] || [ $FL2_RC -ne 0 ]; then
  log "DONE with failures: a=$A_RC b=$B_RC fl2=$FL2_RC"
  exit 4
fi
log "DONE ok total=$(( $(date +%s) - T0 ))s"
exit 0
