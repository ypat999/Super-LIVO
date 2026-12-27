#!/usr/bin/env bash
# 一键录制（ROS 2）：海康 C++ 相机节点推流 → Livox 雷达 → ros2 bag record
# 相机使用 hik_camera_cpp（C++ 节点）：
#   - 默认 stamp_from_device=true，图像时间戳取设备曝光时刻（非转换后 now()）
#   - publish_image=true（C++ 默认 false 只写 SHM，必须显式打开才会发布 image 话题）
#   - max_fps=0.0 不做软件限帧（硬件触发下由触发频率决定）
#   - trigger=true 走 LINE2 上升沿硬件触发
# 用法:
#   ./record_flow.sh test                        # 默认录 30s，目录 FAST-Calib/calib_data/test
#   ./record_flow.sh scene_move -d 60            # 录 60s
#   ./record_flow.sh test -t /left_camera/image /livox/lidar  # 只录指定话题
#   ./record_flow.sh test --free-run             # 相机 free-run 模式（默认硬件触发）
#   ./record_flow.sh test --no-camera            # 不启相机，只录雷达
#   ./record_flow.sh test --no-livox             # 不启雷达，只录相机
#   ./record_flow.sh test --trigger              # 相机用硬件触发（默认）
#   ./record_flow.sh test --host-ts              # 雷达改用宿主收包时间（默认保留GPS设备时间）
#   ./record_flow.sh test --exposure-us 9900     # ae=off 时写入设备的固定快门（us）
#   ./record_flow.sh test --ae-mode off          # 关闭软件AE（标定等需要固定亮度时）
#   ./record_flow.sh test --ae-target 128        # 软件AE目标灰度（默认 128）
#   ./record_flow.sh test --binning 1            # 临时恢复全幅；默认 2x2 -> 640x512
#   ./record_flow.sh test1 -d 0                  # 不限时，自己按 Ctrl+C 结束（会优雅收尾）
#   ./record_flow.sh test --imu-static 10        # 检测到运动后再连续静止 10s 自动停止录制
#
# 同步/帧内分析默认行为：
#   * 只录 /left_camera/image /livox/lidar /livox/imu（-a 恢复全部话题）
#   * LIVOX_HOST_TS=0，保留模拟 GPS 的 2020 纪元，保证 offset_time 是设备采样时间轴
#   * 相机默认软件 AE（目标灰度 95）自适应明暗；标定可用 --ae-mode off 固定曝光
#   * bag 目录只保留 metadata.yaml + .mcap/.db3；PCD/图片等附加产物自动迁到
#     FAST-Calib/output/<name>_extras/，标定结果由 calib_single/multi 写到 output/

set -eo pipefail

# ========== 路径 ==========
ROOT="$(cd "$(dirname "$0")" && pwd)"
CAM_BIN="${CAM_BIN:-/home/ztl/git/sl_ws/install_hik/hik_camera_cpp/lib/hik_camera_cpp/hik_camera_publisher}"
LIVOX_DIR="/home/ztl/PointPanoramaTex/livox_driver2"
BAG_DIR="$ROOT/FAST-Calib/calib_data"
LOG_DIR="$ROOT/FAST-Calib/output/logs"
mkdir -p "$LOG_DIR" "$BAG_DIR"

# ========== 默认参数 ==========
NAME=""
DURATION=30
IMU_STATIC_SEC=0
TOPICS=()
# 同步分析默认只录关键话题；-a/--all-topics 可恢复全量录制
RECORD_ALL=false
USE_TRIGGER=true
CAMERA=true
LIVOX=true
# 真实设备时间：默认 0 = 保留雷达 GPS/PPS 时间戳（模拟 GPS 的 2020 纪元）。
# 只有需要“雷达/相机统一到宿主墙钟”时才用 --host-ts（=1）。
LIVOX_HOST_TS=0
# 默认开软件 AE：户外/室内亮度差很大，固定曝光必爆或必黑。
# 标定需要色彩一致时显式传 --ae-mode off，此时 exposure_us 会真正写入设备。
CAM_EXPOSURE_US=9900.0
CAM_AE_MODE=software
CAM_AE_TARGET=128.0
CAM_BINNING=2
REC_PID=""
IMU_WATCH_PID=""
INTERRUPTED=false

# ========== 环境 ==========
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/ztl/cyclonedds.xml
source "$LIVOX_DIR/install/local_setup.bash"
export ROS_DOMAIN_ID=13
export LIVOX_HOST_TS

# ros2 CLI 可能自动孵化临时 daemon；记录启动前已有的实例，清理时只杀新增 PID，
# 避免把系统常驻 ros2-daemon.service 一起杀掉，也避免残留进程拖住 systemd stop。
ros2_daemon_pids() {
  pgrep -f '^/usr/bin/python3 -c from ros2cli[.]daemon[.]daemonize import main' || true
}
ROS2_DAEMONS_BEFORE="$(ros2_daemon_pids)"

# ========== 参数解析 ==========
while [[ $# -gt 0 ]]; do
  case "$1" in
    -d|--duration) DURATION="$2"; shift 2 ;;
    --imu-static) IMU_STATIC_SEC="$2"; shift 2 ;;
    -t|--topic)
      # 收集多个 -t 参数作为话题列表；一旦显式指定任何 -t，就不再用默认话题
      RECORD_ALL=false
      TOPICS+=("$2"); shift 2 ;;
    -a|--all-topics) RECORD_ALL=true; shift ;;
    --host-ts)    LIVOX_HOST_TS=1; export LIVOX_HOST_TS; shift ;;
    --device-ts)  LIVOX_HOST_TS=0; export LIVOX_HOST_TS; shift ;;
    --exposure-us) CAM_EXPOSURE_US="$2"; shift 2 ;;
    --ae-mode)   CAM_AE_MODE="$2"; shift 2 ;;
    --ae-target) CAM_AE_TARGET="$2"; shift 2 ;;
    --binning)   CAM_BINNING="$2"; shift 2 ;;
    --trigger)   USE_TRIGGER=true;  shift ;;
    --free-run)  USE_TRIGGER=false; shift ;;
    --no-camera) CAMERA=false;      shift ;;
    --no-livox)  LIVOX=false;       shift ;;
    -h|--help)
      sed -n '8,23p' "$0"
      exit 0 ;;
    -*) echo "未知参数: $1（-h 查看帮助）"; exit 1 ;;
    *)  NAME="$1"; shift ;;
  esac
done

# 未显式 -t 时的默认话题（同步/帧内分析所需最小集合）
if [[ "$RECORD_ALL" == "false" && ${#TOPICS[@]} -eq 0 ]]; then
  TOPICS=(/left_camera/image /livox/lidar /livox/imu)
fi

[[ -z "$NAME" ]] && { echo "缺少录制名，例如: ./record_flow.sh test"; exit 1; }
[[ "$IMU_STATIC_SEC" =~ ^[0-9]+$ ]] || { echo "错误: --imu-static 需为非负整数秒"; exit 1; }

OUT_BAG="$BAG_DIR/${NAME}"
[[ -e "$OUT_BAG" ]] && { echo "错误: $OUT_BAG 已存在，请先删除或换名"; exit 1; }

[[ -x "$CAM_BIN" ]] || { echo "错误: 找不到可执行文件 $CAM_BIN"; exit 1; }
[[ "$CAM_BINNING" =~ ^(1|2|4)$ ]] || { echo "错误: --binning 只支持 1/2/4"; exit 1; }
[[ -x "$LIVOX_DIR/start.sh" ]] || { echo "错误: 找不到 $LIVOX_DIR/start.sh"; exit 1; }



# ========== 退出清理 ==========
# ros2 bag record 只认 SIGINT 收尾（刷缓存 + 写 metadata.yaml），不能直接 pkill
cleanup() {
  if [[ -n "$IMU_WATCH_PID" ]] && kill -0 "$IMU_WATCH_PID" 2>/dev/null; then
    kill "$IMU_WATCH_PID" 2>/dev/null || true
    wait "$IMU_WATCH_PID" 2>/dev/null || true
  fi
  IMU_WATCH_PID=""
  if [[ -n "$REC_PID" ]] && kill -0 "$REC_PID" 2>/dev/null; then
    kill -INT "$REC_PID" 2>/dev/null || true
    # 必须等它把缓存刷完、写完 metadata.yaml；被信号打断就重试，不能改成 SIGTERM
    for _ in $(seq 1 240); do
      wait "$REC_PID" 2>/dev/null && break
      kill -0 "$REC_PID" 2>/dev/null || break
    done
  fi
  REC_PID=""
  pkill -f hik_camera_publisher 2>/dev/null || true
  pkill -f msg_MID360_launch     2>/dev/null || true
  pkill -f livox_ros_driver2     2>/dev/null || true
  pkill -f "ros2 bag record"     2>/dev/null || true
  local pid before_pid already_running
  for pid in $(ros2_daemon_pids); do
    already_running=false
    for before_pid in $ROS2_DAEMONS_BEFORE; do
      if [[ "$pid" == "$before_pid" ]]; then already_running=true; break; fi
    done
    if [[ "$already_running" != true ]]; then
      # ros2cli daemon 不处理 SIGTERM；只对本次新增的 PID 使用 SIGKILL。
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done
  # 删除本次生成的临时 launch（若已生成）
  [[ -n "${LAUNCH_TMP:-}" && -f "${LAUNCH_TMP:-}" ]] && rm -f "$LAUNCH_TMP" 2>/dev/null || true
}
trap cleanup EXIT

# Ctrl+C 只置标志，由主流程负责收尾。
# 注意：Ctrl+C 会同时送达同一进程组的 ros2 bag record，它自己会开始刷盘、写 metadata.yaml
on_int() {
  INTERRUPTED=true
}
trap on_int INT TERM

echo "=================================================="
echo "  录制：$NAME"
echo "=================================================="
if [[ "$DURATION" -gt 0 ]]; then
  echo "  时长     : ${DURATION}s（可随时 Ctrl+C 提前结束）"
else
  echo "  时长     : 不限时（Ctrl+C 结束）"
fi
if [[ "$IMU_STATIC_SEC" -gt 0 ]]; then
  echo "  静止停止 : IMU 先检测到运动，再连续静止 ${IMU_STATIC_SEC}s 自动停止"
fi
echo "  输出     : $OUT_BAG (ros2 bag 目录)"
echo "  相机     : $([[ $CAMERA == true ]] && echo 启 || echo 不启) $([[ $CAMERA == true ]] && [[ $USE_TRIGGER == true ]] && echo "(Line2硬件触发)" || echo "") binning=${CAM_BINNING} 曝光=${CAM_EXPOSURE_US}us AE=${CAM_AE_MODE}"
echo "  雷达     : $([[ $LIVOX == true ]] && echo 启 || echo 不启) LIVOX_HOST_TS=${LIVOX_HOST_TS} $([[ $LIVOX_HOST_TS == 0 ]] && echo "(保留GPS设备时间)" || echo "(宿主收包时间)")"
if [[ "$RECORD_ALL" == "true" ]]; then
  echo "  录制范围 : 全部话题 (-a)"
else
  echo "  录制范围 : ${TOPICS[*]}"
fi
echo "=================================================="

# ========== 0. 检查 ROS 2 图 ==========
echo "[0/3] 检查 ROS 2 环境 ..."
ros2 topic list >/dev/null 2>&1 || { echo "错误: ros2 命令不可用，请检查 Humble 环境"; exit 1; }

# ========== 1. 相机 + 雷达 ==========
echo "[1/3] 启动传感器 ..."
CAM_PID=""
LIVOX_PID=""

if [[ "$CAMERA" == "true" ]]; then
  TRIGGER_ARG="$USE_TRIGGER"
  CAM_RT=()
  if chrt -f 50 true >/dev/null 2>&1; then
    CAM_RT=(chrt -f 50)
  else
    echo "  [警告] 无 SCHED_FIFO 50 权限，相机以普通优先级启动"
  fi
  "${CAM_RT[@]}" "$CAM_BIN" \
    --ros-args \
    -p trigger:="$TRIGGER_ARG" \
    -p binning:="$CAM_BINNING" \
    -p max_fps:=0.0 \
    -p publish_image:=true \
    -p shm_enable:=false \
    -p stamp_from_device:=true \
    -p "ae_mode:='$CAM_AE_MODE'" \
    -p ae_target_mean:="$(printf '%.1f' "$CAM_AE_TARGET")" \
    -p exposure_us:="$CAM_EXPOSURE_US" \
    > "$LOG_DIR/camera_${NAME}.log" 2>&1 &
  CAM_PID=$!
fi

if [[ "$LIVOX" == "true" ]]; then
  # start.sh 里写死 export LIVOX_HOST_TS=1，且 install launch 的 additional_env
  # 会覆盖外部环境变量。这里基于 **install share** 里的 launch 生成临时副本：
  #   1) 删除 additional_env 覆盖，使 LIVOX_HOST_TS 生效；
  #   2) 显式把 user_config_path 指向 install share 的 config。
  # 不能用 src/ 下的 launch：它通过 __file__/../config 读到旧的 169.152 配置，
  # 而实机正确 IP 192.168.144.201 只在 install 副本中。
  LAUNCH_SRC="$LIVOX_DIR/install/livox_ros_driver2/share/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py"
  CONFIG_INSTALL="$LIVOX_DIR/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json"
  LAUNCH_TMP="$LOG_DIR/msg_MID360_launch_${NAME}_hostts${LIVOX_HOST_TS}.py"
  if [[ ! -f "$LAUNCH_SRC" || ! -f "$CONFIG_INSTALL" ]]; then
    echo "错误: 找不到 install 版雷达 launch/config"
    echo "  launch: $LAUNCH_SRC"
    echo "  config: $CONFIG_INSTALL"
    exit 1
  fi
  sed -e "/additional_env={'LIVOX_HOST_TS'/d" \
      -e "s#\"user_config_path\"[[:space:]]*:[[:space:]]*user_config_path#\"user_config_path\": \"$CONFIG_INSTALL\"#" \
      "$LAUNCH_SRC" > "$LAUNCH_TMP"
  if ! grep -q "$CONFIG_INSTALL" "$LAUNCH_TMP"; then
    echo "错误: 临时 launch 未能替换 user_config_path，请检查 launch 格式"
    tail -5 "$LAUNCH_TMP"
    exit 1
  fi
  # 完全复刻 start.sh 的运行环境：source install/setup.sh + taskset -c 1。
  # 只把 launch 换成去掉 additional_env 覆盖的临时副本，使 LIVOX_HOST_TS 生效。
  (
    cd "$LIVOX_DIR"
    export ROS_DOMAIN_ID=13
    export LIVOX_HOST_TS="$LIVOX_HOST_TS"
    source /opt/ros/humble/setup.bash
    source install/setup.sh
    ros2 launch "$LAUNCH_TMP"
  ) > "$LOG_DIR/livox_${NAME}.log" 2>&1 &
  LIVOX_PID=$!
fi

# 等话题出现（最多 60s）
# 为什么不能只用 --no-daemon --spin-time 1.5：
#   该模式每个 CLI 进程都新建临时 DDS participant，只发现 1.5s 就退出；
#   系统忙/participant 多时经常拿不到完整图，于是「话题明明已发布却判为未出现」。
# 这里：优先读 daemon 缓存（秒回，节点起来后很快更新），空结果再退回
# --no-daemon 直接发现；输出统一去掉 ANSI 颜色码、行尾 \r 和首尾空白后再精确匹配。
list_topics() {
  local out=""
  out="$(ros2 topic list 2>/dev/null)" || true
  if [[ -z "${out//[[:space:]]/}" ]]; then
    out="$(ros2 topic list --no-daemon --spin-time 3.0 2>/dev/null)" || true
  fi
  printf '%s\n' "$out" \
    | sed -e 's/\x1b\[[0-9;]*[a-zA-Z]//g' -e 's/\r$//' \
    | sed -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//'
}

# 整行精确匹配（$TL 已做过规范化）
topic_ready() {
  printf '%s\n' "$TL" | grep -qxF -- "$1"
}

echo "  等待话题就绪 ..."
START_FAIL=""
for _ in $(seq 1 30); do
  [[ "$INTERRUPTED" == true ]] && break

  # 快速失败：进程已退出，或日志已出现明确的初始化错误
  if [[ "$CAMERA" == "true" && -n "$CAM_PID" ]] && ! kill -0 "$CAM_PID" 2>/dev/null; then
    START_FAIL="相机进程已退出（参数错误/设备被占用？）"
    break
  fi
  if [[ "$LIVOX" == "true" ]] && grep -aqE "bind failed|Init lds lidar fail|Failed to init livox lidar" \
       "$LOG_DIR/livox_${NAME}.log" 2>/dev/null; then
    START_FAIL="雷达 SDK 初始化失败（Livox Viewer/其他驱动是否仍占用设备？）"
    break
  fi

  ok=true
  TL="$(list_topics)" || TL=""
  if [[ "$CAMERA" == "true" ]] && ! topic_ready "/left_camera/image"; then ok=false; fi
  if [[ "$LIVOX" == "true" ]] && ! topic_ready "/livox/lidar"; then ok=false; fi
  [[ "$ok" == "true" ]] && break
  sleep 1 || true
done
if [[ -n "$START_FAIL" ]]; then
  echo "错误: $START_FAIL"
  echo "----- camera 日志尾部 -----"
  tail -15 "$LOG_DIR/camera_${NAME}.log" 2>/dev/null || true
  echo "----- livox 日志尾部 -----"
  tail -15 "$LOG_DIR/livox_${NAME}.log" 2>/dev/null || true
  exit 1
fi
if [[ "$INTERRUPTED" == true ]]; then
  echo "  [Ctrl+C] 启动阶段取消录制"
  exit 130
fi

TL="$(list_topics)" || TL=""
if [[ "$CAMERA" == "true" ]] && ! topic_ready "/left_camera/image"; then
  echo "错误: 60s 内 /left_camera/image 未出现"
  echo "----- 当前可见话题 -----"
  printf '%s\n' "$TL"
  echo "----- 当前节点 -----"
  ros2 node list 2>/dev/null || true
  echo "----- camera 日志尾部 -----"
  tail -20 "$LOG_DIR/camera_${NAME}.log" 2>/dev/null || true
  exit 1
fi
if [[ "$LIVOX" == "true" ]] && ! topic_ready "/livox/lidar"; then
  echo "错误: 60s 内 /livox/lidar 未出现"
  echo "----- 当前可见话题 -----"
  printf '%s\n' "$TL"
  echo "----- 当前节点 -----"
  ros2 node list 2>/dev/null || true
  echo "----- livox 日志尾部 -----"
  tail -20 "$LOG_DIR/livox_${NAME}.log" 2>/dev/null || true
  exit 1
fi

if [[ "$LIVOX" == "true" ]]; then
  # 核验雷达时间戳纪元：LIVOX_HOST_TS=0 应为模拟 GPS 的 2020 纪元（~1.59e9），
  # =1 或补丁未生效则为当前宿主纪元（~1.79e9）。
  echo "  核验雷达 stamp ..."
  LIDAR_STAMP=$(timeout 12 ros2 topic echo --once /livox/lidar \
    --field header.stamp.sec 2>/dev/null | grep -E '^[0-9]+' | head -1 || true)
  if [[ -n "$LIDAR_STAMP" ]]; then
    echo "  雷达 header.stamp.sec = $LIDAR_STAMP"
    if [[ "$LIVOX_HOST_TS" == "0" && "$LIDAR_STAMP" -gt 1700000000 ]]; then
      echo "  [警告] 期望保留 GPS 设备时间，但 stamp 仍是宿主纪元！"
      echo "         请检查驱动是否应用 host_timestamp.patch、launch 是否仍覆盖 LIVOX_HOST_TS。"
      echo "         继续录制的话，帧内 offset 将不可用于真实采样相位分析。"
    elif [[ "$LIVOX_HOST_TS" == "0" && "$LIDAR_STAMP" -lt 1700000000 ]]; then
      echo "  [OK] 雷达使用 GPS 设备时间（模拟 GPS 纪元），offset_time 可用于帧内分析。"
    fi
  else
    echo "  [警告] 未能在 12s 内读到雷达 stamp，跳过纪元核验。"
  fi
  # 相机实际曝光值（启动日志里有“曝光 xxxxxus”）
  grep -a "相机已启动" "$LOG_DIR/camera_${NAME}.log" | tail -1 || true
fi

# ========== 2. 录制 ==========
echo "[2/3] 录制 -> $OUT_BAG（可随时 Ctrl+C 提前结束）"
REC_LOG="$LOG_DIR/record_${NAME}.log"

# Humble 的 ros2 bag record 没有按时长自动停止的参数，用 sleep + SIGINT 结束
# -s mcap：替代 sqlite3，顺序写入二进制文件，无事务/日志开销
# --max-cache-size 256MiB：与已验证的 120s bin2 录制一致，降低内存占用和收尾刷盘量
# --qos-profile-overrides-path：把 /left_camera/image 强制成 reliable，和发布端 QoS 对齐
QOS_OVERRIDES="$ROOT/FAST-Calib/config/bag_qos_overrides.yaml"
BAG_COMMON_ARGS=(
  -s mcap
  --max-cache-size 268435456
  --qos-profile-overrides-path "$QOS_OVERRIDES"
)
if [[ "$RECORD_ALL" == "true" ]]; then
  ros2 bag record -a -o "$OUT_BAG" "${BAG_COMMON_ARGS[@]}" > "$REC_LOG" 2>&1 &
else
  ros2 bag record -o "$OUT_BAG" "${TOPICS[@]}" "${BAG_COMMON_ARGS[@]}" > "$REC_LOG" 2>&1 &
fi
REC_PID=$!

# 等 recorder 真正进入 Recording（订阅发现约需 4~5s），否则这段启动时间会吃掉录制时长
REC_READY=false
for _ in $(seq 1 100); do
  if grep -q "Recording\.\.\." "$REC_LOG" 2>/dev/null; then
    REC_READY=true
    break
  fi
  if ! kill -0 "$REC_PID" 2>/dev/null; then
    break
  fi
  [[ "$INTERRUPTED" == true ]] && break
  sleep 0.1 || true
done
if [[ "$REC_READY" != true && "$INTERRUPTED" != true ]]; then
  echo "错误: ros2 bag record 未能在 10s 内进入 Recording"
  tail -30 "$REC_LOG" 2>/dev/null || true
  exit 1
fi

# IMU 静止检测：进入 Recording 后才开始计时，连续静止达到阈值则优雅停止
IMU_WATCH_LOG="$LOG_DIR/imu_watch_${NAME}.log"
if [[ "$IMU_STATIC_SEC" -gt 0 ]]; then
  python3 "$ROOT/imu_static_watch.py" \
    --topic /livox/imu \
    --static-sec "$IMU_STATIC_SEC" \
    > "$IMU_WATCH_LOG" 2>&1 &
  IMU_WATCH_PID=$!
  echo "  IMU 静止检测已启动：连续静止 ${IMU_STATIC_SEC}s 自动停止（日志 $IMU_WATCH_LOG）"
fi

# 录制计时：从进入 Recording 后开始；-d 0 表示不限时，只等静止停止 / Ctrl+C
STOP_REASON=""
ELAPSED=0
while [[ "$INTERRUPTED" != true ]]; do
  if [[ "$DURATION" -gt 0 ]] && (( ELAPSED >= DURATION )); then
    STOP_REASON="duration"
    break
  fi
  if [[ -n "$IMU_WATCH_PID" ]] && ! kill -0 "$IMU_WATCH_PID" 2>/dev/null; then
    set +e
    wait "$IMU_WATCH_PID"
    IMU_WATCH_RC=$?
    set -e
    IMU_WATCH_PID=""
    if [[ $IMU_WATCH_RC -eq 0 ]]; then
      STOP_REASON="imu_static"
      break
    fi
    echo "  [错误] IMU 静止检测异常退出 (rc=$IMU_WATCH_RC)，停止录制："
    tail -5 "$IMU_WATCH_LOG" 2>/dev/null | sed 's/^/    /' || true
    STOP_REASON="imu_watch_error"
    break
  fi
  sleep 1 || true
  ELAPSED=$((ELAPSED + 1))
done

if [[ "$INTERRUPTED" == true ]]; then
  # Ctrl+C 已同时送达 recorder，它正在自己刷缓存、写 metadata.yaml；
  # 这里绝不能再补发信号，否则可能打断收尾（再按 Ctrl+C 也一样）
  echo "  [Ctrl+C] 提前结束，等待 recorder 刷缓存并写 metadata.yaml（请等待优雅退出）..."
else
  if [[ "$STOP_REASON" == "imu_static" ]]; then
    echo "  [IMU] 检测到运动后连续静止 ${IMU_STATIC_SEC}s，停止录制并等待 recorder 优雅收尾..."
  elif [[ "$STOP_REASON" == "imu_watch_error" ]]; then
    echo "  [警告] IMU 静止检测异常，提前停止录制并等待 recorder 优雅收尾..."
  fi
  kill -INT "$REC_PID" 2>/dev/null || true
fi

# 阻塞等 recorder 真正退出；被信号打断则重试，直到子进程被回收
for _ in $(seq 1 240); do
  wait "$REC_PID" 2>/dev/null && break
  kill -0 "$REC_PID" 2>/dev/null || break
done

[[ -f "$OUT_BAG/metadata.yaml" ]] || { echo "错误: bag 录制失败，见 $REC_LOG"; tail -20 "$REC_LOG"; exit 1; }

SIZE=$(du -sh "$OUT_BAG" | cut -f1)
echo "  bag 大小: $SIZE"

# bag 目录只允许 metadata.yaml + 数据分片（.mcap/.db3）。
# 若其他节点误把 PCD/图片/结果写进 bag 目录，统一迁移到上层 output/<name>_extras。
OUT_EXTRAS="$ROOT/FAST-Calib/output/${NAME}_extras"
shopt -s nullglob
EXTRAS=()
for f in "$OUT_BAG"/*; do
  bn="$(basename "$f")"
  case "$bn" in
    metadata.yaml|*.mcap|*.db3) ;;
    *) EXTRAS+=("$f") ;;
  esac
done
shopt -u nullglob
if [[ ${#EXTRAS[@]} -gt 0 ]]; then
  mkdir -p "$OUT_EXTRAS"
  for f in "${EXTRAS[@]}"; do
    mv -f "$f" "$OUT_EXTRAS/"
    echo "  [迁移] $(basename "$f") -> $OUT_EXTRAS/"
  done
fi

echo "  话题统计:"
ros2 bag info "$OUT_BAG" 2>/dev/null || true

# ========== 3. 清理 ==========
echo "[3/3] 停止所有节点"
cleanup
# 让 trap 别再跑第二次
trap - EXIT

echo
echo "=================================================="
echo "  录制完成"
echo "=================================================="
echo "  目录   : $OUT_BAG（仅 bag 数据）"
echo "  大小   : $SIZE"
echo "  附加产物: $OUT_EXTRAS（如有）"
echo "  logs   : $LOG_DIR/{camera,livox,record}_${NAME}.log"
echo "=================================================="
