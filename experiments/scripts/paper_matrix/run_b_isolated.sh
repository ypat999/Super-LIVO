#!/usr/bin/env bash
# 并行实验安全的方案 B 单次验证入口（不包含 REPEAT 循环）。
#
# 用法：
#   bash experiments/scripts/paper_matrix/run_b_isolated.sh <retail|bright> <label>
#
# 常用环境变量：
#   CPUS=4-7                 taskset 列表，也支持 4,5,6,7
#   ROS_DOMAIN_ID=137        缺省按 label 稳定哈希到 100-199（避开端口过高区间）
#   OUTROOT=/home/ywj/slam_data/output/b_accuracy
#   RATE=1 SMOKE=0 INJECT=1 INJECT_MAX_DT=0.2 DEBUG=0 RECORD=1 PLAY=1 GDB=0
#   FASTDDS_BUILTIN_TRANSPORTS=SHM
#
# 每个任务只管理自己的 setsid 进程组和直接 PID；不使用全局互斥锁，不清理其他
# 同名进程，也不清理共享内存。不同 label 可并行，但 CPU 列表和 domain 应按需分配。
set -uo pipefail
# 关闭作业控制：后台任务与脚本同组，确保 setsid 直接成为新 session 的 PID，
# 不会因 setsid 检测到调用者已是组长而 fork 出未登记的真身。
set +m

usage() {
  echo "用法: bash run_b_isolated.sh <retail|bright> <label>" >&2
}

if [ "$#" -ne 2 ]; then
  usage
  exit 2
fi

SEQ="$1"
LABEL="$2"
case "$SEQ" in
  retail|bright) ;;
  *) echo "错误：序列必须是 retail 或 bright（收到 '$SEQ'）" >&2; usage; exit 2 ;;
esac
if [ -z "$LABEL" ] || [ "$LABEL" = "." ] || [ "$LABEL" = ".." ] || [[ "$LABEL" == */* ]]; then
  echo "错误：label 必须是非空的单级目录名，不能包含 '/'" >&2
  exit 2
fi

REPO=/home/ywj/git/Super-LIVO
B_DIR="$REPO/solution_b_tight_coupled/super_livo_visual_b"
B_WS=${B_WS:-/home/ywj/p2_tmp/b_accuracy_ws}
B_PREFIX=${B_PREFIX:-$B_WS/install_direct}
NODE_BIN="$B_PREFIX/lib/super_livo_visual_b/visual_b_app"
LIO_CFG="$REPO/config/retail_lio.yaml"
VIS_CFG="$B_DIR/config/visual_b_params.yaml"
TOPICS=(/livox/lidar /livox/imu /left_camera/image)
ODOM_TOPIC=/super_livo_visual_b/odom
LIO_ODOM_TOPIC=/lio/odom

# 在赋默认值前记录调用方真正显式传入的本脚本相关变量，避免泄露整份环境。
OVERRIDE_KEYS=(
  CPUS ROS_DOMAIN_ID OUTROOT RATE SMOKE INJECT INJECT_MAX_DT B_INJECT_MAX_DT
  PHOTO_ANCHOR COLOR_ROT_REFINE IMG_TIME_OFFSET REF_POSE_CSV CAM_MAP_POSE SAVE_SHARDS DEBUG RECORD PLAY GDB REPEAT FASTDDS_BUILTIN_TRANSPORTS ROS_LOCALHOST_ONLY
  RMW_IMPLEMENTATION RMW_IMPL
)
ENV_OVERRIDES=()
for key in "${OVERRIDE_KEYS[@]}"; do
  if printenv "$key" >/dev/null 2>&1; then
    ENV_OVERRIDES+=("${key}=$(printenv "$key")")
  fi
done

CPUS=${CPUS:-4-7}
OUTROOT=${OUTROOT:-/home/ywj/slam_data/output/b_accuracy}
RATE=${RATE:-1}
SMOKE=${SMOKE:-0}
INJECT=${INJECT:-1}
PHOTO_ANCHOR=${PHOTO_ANCHOR:-}
COLOR_ROT_REFINE=${COLOR_ROT_REFINE:-}
IMG_TIME_OFFSET=${IMG_TIME_OFFSET:-}
REF_POSE_CSV=${REF_POSE_CSV:-}
CAM_MAP_POSE=${CAM_MAP_POSE:-false}
SAVE_SHARDS=${SAVE_SHARDS:-0}
DEBUG=${DEBUG:-0}
GDB=${GDB:-0}
INJECT_MAX_DT=${INJECT_MAX_DT:-${B_INJECT_MAX_DT:-0.2}}
RECORD=${RECORD:-1}
PLAY=${PLAY:-1}
FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-SHM}
export CPUS RATE SMOKE INJECT PHOTO_ANCHOR COLOR_ROT_REFINE IMG_TIME_OFFSET REF_POSE_CSV CAM_MAP_POSE SAVE_SHARDS DEBUG INJECT_MAX_DT RECORD PLAY FASTDDS_BUILTIN_TRANSPORTS

if [[ ! "$SMOKE" =~ ^[0-9]+$ ]]; then
  echo "错误：SMOKE 必须是非负整数秒（0 表示完整播放）" >&2
  exit 2
fi
if [ -z "$CPUS" ]; then
  echo "错误：CPUS 不能为空" >&2
  exit 2
fi

# label -> 稳定 CRC，再映射到 100..199；已有 ROS_DOMAIN_ID 始终优先。
if [ -z "${ROS_DOMAIN_ID:-}" ]; then
  DOMAIN_CKSUM=$(printf '%s' "$LABEL" | cksum)
  DOMAIN_CRC=${DOMAIN_CKSUM%% *}
  ROS_DOMAIN_ID=$((100 + (10#$DOMAIN_CRC) % 100))
fi
if [ "$ROS_DOMAIN_ID" -gt 199 ]; then
  echo "错误：ROS_DOMAIN_ID=$ROS_DOMAIN_ID 可能触发 FastDDS 端口过高；请使用 0..199" >&2
  exit 2
fi
export ROS_DOMAIN_ID
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY || true

OUT="$OUTROOT/$SEQ/$LABEL"
DONE="$OUT/done"

# 唯一的完成状态检查；不获取全局互斥锁。
if [ -f "$DONE" ]; then
  echo "[skip] $SEQ/$LABEL 已有 done：$DONE"
  exit 0
fi

BAG=/home/ywj/slam_data/livo_bag/Retail_Street
[ "$SEQ" = "bright" ] && BAG=/home/ywj/slam_data/livo_bag/Bright_Screen_Wall
if [ ! -d "$BAG" ]; then
  echo "错误：bag 不存在：$BAG" >&2
  exit 1
fi
for f in \
  /opt/ros/humble/setup.bash \
  /home/ywj/git/3d_dog_navi_ros2/install/setup.bash \
  "$REPO/third_party/Super-LIO/install/setup.bash" \
  "$B_PREFIX/share/super_livo_visual_b/local_setup.bash" \
  "$LIO_CFG" "$VIS_CFG" "$NODE_BIN"; do
  if [ ! -e "$f" ]; then
    echo "错误：缺少必要路径：$f" >&2
    exit 1
  fi
done

mkdir -p "$OUT/pcd" || exit 1
: > "$OUT/play.log"
# 上次失败留下的录制目录不能让本次“非空 bag”检查误通过。仅删除本任务目录。
rm -rf -- "$OUT/odom_bag"
rm -f -- "$OUT/b_odom.tum" "$OUT/lio_odom.tum"

META="$OUT/meta.txt"
GIT_HEAD=$(git -C "$REPO" rev-parse HEAD 2>&1)
GIT_DIFF=$(git -C "$REPO" diff --stat 2>&1)
{
  echo "start=$(date -Is)"
  echo "seq=$SEQ"
  echo "label=$LABEL"
  echo "bag=$BAG"
  echo "topics=${TOPICS[*]}"
  echo "odom_topic=$ODOM_TOPIC"
  echo "lio_odom_topic=$LIO_ODOM_TOPIC"
  echo "out=$OUT"
  echo "cpus=$CPUS"
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
  echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
  echo "FASTDDS_BUILTIN_TRANSPORTS=$FASTDDS_BUILTIN_TRANSPORTS"
  echo "ROS_LOCALHOST_ONLY=<unset>"
  echo "RATE=$RATE SMOKE=$SMOKE INJECT=$INJECT INJECT_MAX_DT=$INJECT_MAX_DT DEBUG=$DEBUG RECORD=$RECORD PLAY=$PLAY"
  echo "REPEAT=${REPEAT:-<unset>} (this script does not loop)"
  echo "environment_overrides_count=${#ENV_OVERRIDES[@]}"
  for item in "${ENV_OVERRIDES[@]}"; do
    printf 'environment_override=%q\n' "$item"
  done
  echo "git_rev_parse_HEAD=$GIT_HEAD"
  echo "git_diff_stat_begin"
  printf '%s\n' "$GIT_DIFF"
  echo "git_diff_stat_end"
} > "$META"

# ROS 的 setup 脚本不一定兼容 nounset，只在 source 期间临时关闭它。
set +u
source /opt/ros/humble/setup.bash
source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash
# B 使用独立安装前缀；Super-LIO 独立 workspace 提供唯一 liblio.so。
source "$REPO/build/install/pointcloud_colorizer/share/pointcloud_colorizer/local_setup.bash"
source "$REPO/build/install/super_livo_common/share/super_livo_common/local_setup.bash"
source "$B_PREFIX/share/super_livo_visual_b/local_setup.bash"
source "$REPO/third_party/Super-LIO/install/setup.bash"
export LD_LIBRARY_PATH="$B_PREFIX/lib:${LD_LIBRARY_PATH:-}"
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID
export FASTDDS_BUILTIN_TRANSPORTS
export LD_LIBRARY_PATH="$REPO/third_party/Super-LIO/install/super_lio/lib:$REPO/third_party/Super-LIO/install/basic/lib:${LD_LIBRARY_PATH:-}"
unset ROS_LOCALHOST_ONLY || true

PIDS=()
TASK_GROUPS=()
declare -A TASK_ACTIVE=()
declare -A GROUP_ACTIVE=()
CLEANUP_DONE=0

pid_alive() {
  local pid=$1 state=""
  kill -0 "$pid" 2>/dev/null || return 1
  state=$(awk '{print $3}' "/proc/$pid/stat" 2>/dev/null)
  # 已退出但尚未 wait 的 zombie 不算存活，避免收尾固定等满 45 秒。
  [ "$state" = "Z" ] && return 1
  return 0
}

register_task() {
  local name=$1 pid=$2 sid=""
  PIDS+=("$pid")
  TASK_ACTIVE["$pid"]=1
  # taskset->setsid 的 exec 有极短竞态，轮询确认新 session，避免漏登记进程组。
  for _ in $(seq 1 20); do
    sid=$(ps -o sid= -p "$pid" 2>/dev/null | tr -d '[:space:]')
    [ "$sid" = "$pid" ] && break
    pid_alive "$pid" || break
    sleep 0.05
  done
  # setsid 成功时 SID==PID。只对这种已核实的本任务新 session 使用负 PGID。
  if [ -n "$sid" ] && [ "$sid" = "$pid" ]; then
    TASK_GROUPS+=("$pid")
    GROUP_ACTIVE["$pid"]=1
    echo "${name}_sid=$sid" >> "$META"
  fi
  echo "${name}_pid=$pid" >> "$META"
}

mark_task_reaped() {
  # 只清除直接 PID；session 可能还有 ros2/timeout 的子进程，仍由 GROUP_ACTIVE 管理。
  unset 'TASK_ACTIVE['"$1"']'
}

group_alive() {
  local pid=$1
  [ "${GROUP_ACTIVE[$pid]:-0}" = "1" ] || return 1
  kill -0 -- "-$pid" 2>/dev/null
}

task_alive() {
  local pid=$1
  pid_alive "$pid" && return 0
  group_alive "$pid"
}

signal_task() {
  local sig=$1 pid=$2 use_group=${3:-0}
  kill "-$sig" "$pid" 2>/dev/null || true
  if [ "$use_group" = "1" ]; then
    kill "-$sig" -- "-$pid" 2>/dev/null || true
  fi
}

cleanup() {
  local rc=$? pid group
  [ "$CLEANUP_DONE" = "1" ] && exit "$rc"
  CLEANUP_DONE=1
  trap - EXIT INT TERM HUP
  set +e

  # 只向本任务登记过的 PID 和已核实的新 session 发信号。
  for group in "${TASK_GROUPS[@]}"; do
    [ "${GROUP_ACTIVE[$group]:-0}" = "1" ] || continue
    kill -TERM -- "-$group" 2>/dev/null || true
  done
  for pid in "${PIDS[@]}"; do
    [ "${TASK_ACTIVE[$pid]:-0}" = "1" ] || continue
    pid_alive "$pid" && kill -TERM "$pid" 2>/dev/null || true
  done
  sleep 1
  for group in "${TASK_GROUPS[@]}"; do
    [ "${GROUP_ACTIVE[$group]:-0}" = "1" ] || continue
    kill -KILL -- "-$group" 2>/dev/null || true
  done
  for pid in "${PIDS[@]}"; do
    [ "${TASK_ACTIVE[$pid]:-0}" = "1" ] || continue
    pid_alive "$pid" && kill -KILL "$pid" 2>/dev/null || true
  done
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

# 这些回放时钟参数只在当前 B 代码/配置确实存在时覆盖，避免向未知节点塞旧 A 臂参数。
b_param_present() {
  grep -Rqs -- "$1" "$B_DIR/src" "$B_DIR/config" "$LIO_CFG" 2>/dev/null
}

DEBUG_BOOL=false
[ "$DEBUG" = "1" ] && DEBUG_BOOL=true
if [ "$DEBUG" = "1" ]; then TIMING_BOOL=true; else TIMING_BOOL=false; fi
INJECT_BOOL=true
case "$INJECT" in
  0|false|FALSE|no|NO) INJECT_BOOL=false ;;
esac

APP_ARGS=(
  --ros-args
  --params-file "$LIO_CFG"
  --params-file "$VIS_CFG"
  -p lio.sc_pgo.enable:=false
  -p lio.map.save_map:=false
  -p super_livo_visual.embed:=true
  -p "super_livo_visual.inject:=$INJECT_BOOL"
  -p "super_livo_visual.inject_max_dt:=$INJECT_MAX_DT"
  -p "super_livo_visual.pcd.save_dir:=$OUT/pcd"
  -p super_livo_visual.pcd.save_interval_sec:=0.0
  -p "super_livo_visual.pcd.save_interval_frames:=$SAVE_SHARDS"
  -p "super_livo_visual.debug.enable:=$DEBUG_BOOL"
  -p "super_livo_visual.timing:=$TIMING_BOOL"
)

# Retail 与 Bright 的设备图像时间戳都需要 run_one.sh 中的回放时钟保护；
# 若当前 B 版本没有这些参数，则只记录跳过，不伪造“已关闭”。
if b_param_present max_age_sec; then
  APP_ARGS+=(-p super_livo_visual.image.max_age_sec:=0.0)
  echo "param_override=image.max_age_sec:0.0" >> "$META"
else
  echo "param_override=image.max_age_sec:skipped_unsupported" >> "$META"
fi
if b_param_present clock_calib_en; then
  APP_ARGS+=(-p super_livo_visual.clock_calib_en:=false)
  echo "param_override=clock_calib_en:false" >> "$META"
else
  echo "param_override=clock_calib_en:skipped_unsupported" >> "$META"
fi

if [ "$SEQ" = "bright" ]; then
  APP_ARGS+=(
    -p super_livo_visual.cam_width:=1280
    -p super_livo_visual.cam_height:=1024
    -p super_livo_visual.cam_fx:=1293.56944
    -p super_livo_visual.cam_fy:=1293.3155
    -p super_livo_visual.cam_cx:=626.91359
    -p super_livo_visual.cam_cy:=522.799224
  )
  if [ -n "$PHOTO_ANCHOR" ]; then
    APP_ARGS+=(-p "super_livo_visual.color.photo_map_anchor:=$PHOTO_ANCHOR")
  else
    APP_ARGS+=(-p super_livo_visual.color.photo_map_anchor:=true)
  fi
elif [ -n "$PHOTO_ANCHOR" ]; then
  APP_ARGS+=(-p "super_livo_visual.color.photo_map_anchor:=$PHOTO_ANCHOR")
fi
if [ -n "$COLOR_ROT_REFINE" ]; then
  APP_ARGS+=(-p "super_livo_visual.color.rotation_refine_enable:=$COLOR_ROT_REFINE")
fi
if [ -n "$IMG_TIME_OFFSET" ]; then
  APP_ARGS+=(-p "super_livo_visual.img_time_offset:=$IMG_TIME_OFFSET")
fi
if [ -n "$REF_POSE_CSV" ]; then
  APP_ARGS+=(-p "super_livo_visual.color.reference_pose_csv:=$REF_POSE_CSV")
fi
APP_ARGS+=(-p "super_livo_visual.color.cam_pose_for_map:=$CAM_MAP_POSE")

NODE_CMD=("$NODE_BIN" "${APP_ARGS[@]}")
if [ "$GDB" = "1" ]; then
  NODE_CMD=(gdb -q -batch -ex 'run' -ex 'thread apply all bt 12' --args "${NODE_CMD[@]}")
fi
printf 'node_command=%q ' taskset -c "$CPUS" setsid "${NODE_CMD[@]}" >> "$META"
printf '\n' >> "$META"

taskset -c "$CPUS" setsid "${NODE_CMD[@]}" \
  > "$OUT/node.log" 2>&1 &
NODE_PID=$!
register_task node "$NODE_PID"

# 按要求等待 5 秒后记录实际 CPU affinity。
sleep 5
NODE_CPU_ALLOWED=$(sed -n 's/^Cpus_allowed_list:[[:space:]]*//p' \
  "/proc/$NODE_PID/status" 2>/dev/null | head -n 1 | tr -d '[:space:]')
echo "node_cpus_allowed_list=${NODE_CPU_ALLOWED:-unavailable}" >> "$META"
if [ -r "/proc/$NODE_PID/maps" ]; then
  echo "loaded_libo_paths:" >> "$META"
  grep 'liblio.so' "/proc/$NODE_PID/maps" | awk '{print $6}' | sort -u >> "$META"
fi

NODE_RC=""
if ! pid_alive "$NODE_PID"; then
  wait "$NODE_PID" 2>/dev/null
  NODE_RC=$?
  mark_task_reaped "$NODE_PID"
  echo "node_rc_early=$NODE_RC" >> "$META"
  echo "错误：节点启动后 5 秒内退出（rc=$NODE_RC），见 $OUT/node.log" >&2
  tail -n 25 "$OUT/node.log" 2>/dev/null >&2 || true
  exit 1
fi

REC_PID=""
REC_RC="not_started"
if [ "$RECORD" = "1" ]; then
  taskset -c "$CPUS" setsid ros2 bag record \
    -o "$OUT/odom_bag" "$ODOM_TOPIC" "$LIO_ODOM_TOPIC" \
    > "$OUT/record.log" 2>&1 &
  REC_PID=$!
  register_task recorder "$REC_PID"
  sleep 2
  REC_CPU_ALLOWED=$(sed -n 's/^Cpus_allowed_list:[[:space:]]*//p' \
    "/proc/$REC_PID/status" 2>/dev/null | head -n 1 | tr -d '[:space:]')
  echo "recorder_cpus_allowed_list=${REC_CPU_ALLOWED:-unavailable}" >> "$META"
  if ! pid_alive "$REC_PID"; then
    wait "$REC_PID" 2>/dev/null
    REC_RC=$?
    mark_task_reaped "$REC_PID"
    echo "record_rc_early=$REC_RC" >> "$META"
    echo "错误：ros2 bag record 启动失败，见 $OUT/record.log" >&2
    exit 1
  fi
else
  echo "recorder_pid=skipped" >> "$META"
fi

PLAY_PID=""
PLAY_RC="skipped"
PLAY_OK=0
if [ "$PLAY" = "1" ]; then
  PLAY_CMD=(taskset -c "$CPUS" setsid)
  if [ "$SMOKE" -gt 0 ]; then
    # Humble ros2 bag play 没有 --playback-duration；timeout 只包播放器。
    # --foreground 保持在本任务 session/进程组内，便于异常时只回收本任务。
    PLAY_CMD+=(timeout --foreground --signal=INT --kill-after=10s "${SMOKE}s")
  fi
  PLAY_CMD+=(ros2 bag play "$BAG" --rate "$RATE" --disable-keyboard-controls
             --topics "${TOPICS[@]}")
  "${PLAY_CMD[@]}" < /dev/null > "$OUT/play.log" 2>&1 &
  PLAY_PID=$!
  register_task player "$PLAY_PID"
  PLAY_CPU_ALLOWED=$(sed -n 's/^Cpus_allowed_list:[[:space:]]*//p' \
    "/proc/$PLAY_PID/status" 2>/dev/null | head -n 1 | tr -d '[:space:]')
  echo "player_cpus_allowed_list=${PLAY_CPU_ALLOWED:-unavailable}" >> "$META"

  wait "$PLAY_PID" 2>/dev/null
  PLAY_RC=$?
  mark_task_reaped "$PLAY_PID"
  echo "play_rc=$PLAY_RC" >> "$META"
  if [ "$SMOKE" -gt 0 ] && \
     { [ "$PLAY_RC" = "124" ] || [ "$PLAY_RC" = "130" ] || [ "$PLAY_RC" = "143" ]; }; then
    echo "smoke_timeout_expected=1" >> "$META"
    PLAY_OK=1
  elif [ "$PLAY_RC" = "0" ]; then
    PLAY_OK=1
  else
    echo "警告：播放器退出码 $PLAY_RC（SMOKE=$SMOKE），见 $OUT/play.log" >&2
    tail -n 15 "$OUT/play.log" 2>/dev/null >&2 || true
  fi
else
  echo "player_pid=skipped" >> "$META"
  echo "PLAY=0：不启动播放器；等待节点自行退出或本脚本被中断" >> "$META"
  if [ "$SMOKE" -gt 0 ]; then
    sleep "$SMOKE"
  else
    while pid_alive "$NODE_PID"; do sleep 1; done
  fi
  PLAY_OK=1
fi

# 给队列和末端 odom 一点处理时间；不会启动任何额外实验进程。
sleep 3

NODE_SIGINT_SENT=0
NODE_KILLED_AFTER_TIMEOUT=0
if pid_alive "$NODE_PID"; then
  kill -INT "$NODE_PID" 2>/dev/null || true
  NODE_SIGINT_SENT=1
  echo "node_sigint_sent=$(date -Is)" >> "$META"
fi
for ((i = 0; i < 45; i++)); do
  pid_alive "$NODE_PID" || break
  sleep 1
done
if pid_alive "$NODE_PID"; then
  NODE_KILLED_AFTER_TIMEOUT=1
  echo "node_sigint_wait_timeout=45s; sending KILL to this task only" >> "$META"
  signal_task KILL "$NODE_PID" 1
fi
wait "$NODE_PID" 2>/dev/null
NODE_RC=$?
mark_task_reaped "$NODE_PID"
echo "node_exited=1" >> "$META"
echo "node_rc=$NODE_RC" >> "$META"
echo "node_sigint_sent=$NODE_SIGINT_SENT node_killed_after_timeout=$NODE_KILLED_AFTER_TIMEOUT" >> "$META"
if [ "$NODE_RC" != "0" ] && [ "$NODE_RC" != "130" ]; then
  echo "警告：节点非正常退出（rc=$NODE_RC）；不会把 SIGINT 后的 segfault/abort 当作成功" >&2
fi

# 节点退出后再停录制，保留退出前最后一批 odom；同样只处理本任务录制进程。
REC_KILLED=0
if [ -n "$REC_PID" ]; then
  if pid_alive "$REC_PID"; then
    kill -INT "$REC_PID" 2>/dev/null || true
  fi
  for ((i = 0; i < 30; i++)); do
    pid_alive "$REC_PID" || break
    sleep 1
  done
  if pid_alive "$REC_PID"; then
    REC_KILLED=1
    signal_task KILL "$REC_PID" 1
  fi
  wait "$REC_PID" 2>/dev/null
  REC_RC=$?
  mark_task_reaped "$REC_PID"
  echo "record_rc=$REC_RC record_killed_after_timeout=$REC_KILLED" >> "$META"
fi

{
  echo "end=$(date -Is)"
} >> "$META"

# 轻量离线统计与 TUM 转换。rosbags 可用时直接反序列化；不可用时至少用 sqlite
# 统计消息数并保留原始 bag，不计算或伪造任何精度指标。
ODOM_PY='import glob
import os
import sqlite3
import sys

bag = sys.argv[1]
outdir = sys.argv[2]
topics = {"/super_livo_visual_b/odom": "b_odom", "/lio/odom": "lio_odom"}
raw_counts = {"b_odom": 0, "lio_odom": 0}
total = 0

try:
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore
except Exception as exc:
    print("tum_status=skipped_no_rosbags " + type(exc).__name__ + ": " + str(exc))
    dbfiles = sorted(glob.glob(os.path.join(bag, "*.db3")))
    if not dbfiles:
        print("odom_count_status=unknown_non_sqlite_bag")
        sys.exit(0)
    try:
        for dbfile in dbfiles:
            con = sqlite3.connect("file:" + dbfile + "?mode=ro", uri=True)
            total += con.execute("SELECT count(*) FROM messages").fetchone()[0]
            for topic, key in topics.items():
                value = con.execute(
                    "SELECT count(*) FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name=?",
                    (topic,),
                ).fetchone()[0]
                raw_counts[key] += value
            con.close()
        print("odom_count_status=sqlite_ok")
        print("bag_messages=" + str(total))
        for key in ("b_odom", "lio_odom"):
            print(key + "_messages=" + str(raw_counts[key]))
        sys.exit(0)
    except Exception as sqlexc:
        print("odom_count_status=sqlite_error " + type(sqlexc).__name__ + ": " + str(sqlexc))
        sys.exit(2)

try:
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    trajectories = {"b_odom": [], "lio_odom": []}
    with Reader(bag) as reader:
        total = reader.message_count
        for connection, _record_stamp, raw in reader.messages():
            topic = connection.topic
            if topic not in topics:
                continue
            key = topics[topic]
            msg = typestore.deserialize_cdr(raw, connection.msgtype)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            raw_counts[key] += 1
            trajectories[key].append((stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    for key, rows in trajectories.items():
        rows.sort(key=lambda row: row[0])
        deduped = []
        for row in rows:
            if deduped and abs(row[0] - deduped[-1][0]) < 1e-9:
                deduped[-1] = row
            else:
                deduped.append(row)
        tum_path = os.path.join(outdir, key + ".tum")
        with open(tum_path, "w", encoding="utf-8") as handle:
            handle.write("# timestamp tx ty tz qx qy qz qw\n")
            for row in deduped:
                handle.write(" ".join(("%.9f" % value) for value in row) + "\n")
        print(key + "_rows=" + str(len(deduped)) + " tum=" + tum_path)
    print("odom_count_status=rosbags_ok")
    print("tum_status=ok")
    print("bag_messages=" + str(total))
    for key in ("b_odom", "lio_odom"):
        print(key + "_messages=" + str(raw_counts[key]))
except Exception as exc:
    print("odom_count_status=error " + type(exc).__name__ + ": " + str(exc))
    print("tum_status=error; raw_bag_preserved=" + bag)
    sys.exit(2)
'

TUM_SUMMARY=$(python3 -c "$ODOM_PY" "$OUT/odom_bag" "$OUT" 2>&1)
TUM_RC=$?
printf '%s\n' "$TUM_SUMMARY" >> "$META"
echo "tum_convert_rc=$TUM_RC" >> "$META"

B_ODOM_MESSAGES=""
BAG_MESSAGES=""
while IFS= read -r line; do
  case "$line" in
    b_odom_messages=*) B_ODOM_MESSAGES=${line#b_odom_messages=} ;;
    bag_messages=*) BAG_MESSAGES=${line#bag_messages=} ;;
  esac
done <<< "$TUM_SUMMARY"

BAG_NONEMPTY=0
BAG_DATA_FILE=$(find "$OUT/odom_bag" -type f \
  \( -name '*.db3' -o -name '*.mcap' \) -size +0c -print -quit 2>/dev/null)
[ -n "$BAG_DATA_FILE" ] && BAG_NONEMPTY=1
# 若能读到总消息数，则以消息数为准；仅有 sqlite 文件头不算有效数据。
if [[ "$BAG_MESSAGES" =~ ^[0-9]+$ ]]; then
  [ "$BAG_MESSAGES" -gt 0 ] && BAG_NONEMPTY=1 || BAG_NONEMPTY=0
fi
echo "odom_bag_nonempty=$BAG_NONEMPTY bag_messages=${BAG_MESSAGES:-unknown} b_odom_messages=${B_ODOM_MESSAGES:-unknown}" >> "$META"

NODE_OK=0
if [ "$NODE_KILLED_AFTER_TIMEOUT" = "0" ] && { [ "$NODE_RC" = "0" ] || [ "$NODE_RC" = "130" ]; }; then
  NODE_OK=1
fi
RECORD_OK=0
if [ "$RECORD" = "1" ] && [ "$REC_KILLED" = "0" ] && \
   [ -s "$OUT/odom_bag/metadata.yaml" ]; then
  # 录制器退出码已原样记录；不同 ros2 启动路径对 SIGINT 的返回码并不统一，
  # 完整性最终由 metadata、实际数据文件和消息数共同判断。
  RECORD_OK=1
fi

COUNT_GATE_OK=1
if [[ "$B_ODOM_MESSAGES" =~ ^[0-9]+$ ]] && [ "$B_ODOM_MESSAGES" -eq 0 ]; then
  COUNT_GATE_OK=0
fi

DONE_CREATED=0
DONE_REASON=""
if [ "$SMOKE" -gt 0 ]; then
  : > "$OUT/smoke"
  DONE_REASON="smoke_run_not_marked_done"
elif [ "$PLAY" != "1" ]; then
  DONE_REASON="play_disabled"
elif [ "$NODE_OK" != "1" ]; then
  DONE_REASON="node_exit_invalid_rc_${NODE_RC}"
elif [ "$PLAY_OK" != "1" ]; then
  DONE_REASON="player_failed_rc_${PLAY_RC}"
elif [ "$RECORD_OK" != "1" ]; then
  DONE_REASON="recorder_invalid_rc_${REC_RC}"
elif [ "$BAG_NONEMPTY" != "1" ]; then
  DONE_REASON="odom_bag_empty_or_missing"
elif [ "$COUNT_GATE_OK" != "1" ]; then
  DONE_REASON="zero_b_odom_messages"
else
  : > "$DONE"
  DONE_CREATED=1
  DONE_REASON="node_exited_and_odom_bag_nonempty"
fi
echo "done_created=$DONE_CREATED done_reason=$DONE_REASON" >> "$META"

echo "[$SEQ/$LABEL] node_rc=$NODE_RC play_rc=$PLAY_RC record_rc=$REC_RC"
echo "[$SEQ/$LABEL] bag_messages=${BAG_MESSAGES:-unknown} b_odom_messages=${B_ODOM_MESSAGES:-unknown}"
echo "[$SEQ/$LABEL] meta=$META"
if [ "$DONE_CREATED" = "1" ]; then
  echo "[$SEQ/$LABEL] done=$DONE"
  exit 0
fi
echo "[$SEQ/$LABEL] 未写 done：$DONE_REASON" >&2
exit 1
