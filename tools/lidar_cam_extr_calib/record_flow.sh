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
#   ./record_flow.sh test1 -d 0                  # 不限时，自己按 Ctrl+C 结束（会优雅收尾）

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
TOPICS=()
RECORD_ALL=true
USE_TRIGGER=true
CAMERA=true
LIVOX=true
REC_PID=""
INTERRUPTED=false

# ========== 环境 ==========
source /opt/ros/humble/setup.bash
source "$LIVOX_DIR/install/local_setup.bash"
export ROS_DOMAIN_ID=13

# ========== 参数解析 ==========
while [[ $# -gt 0 ]]; do
  case "$1" in
    -d|--duration) DURATION="$2"; shift 2 ;;
    -t|--topic)
      # 收集多个 -t 参数作为话题列表；一旦显式指定任何 -t，就不再用 -a
      RECORD_ALL=false
      TOPICS+=("$2"); shift 2 ;;
    --trigger)   USE_TRIGGER=true;  shift ;;
    --free-run)  USE_TRIGGER=false; shift ;;
    --no-camera) CAMERA=false;      shift ;;
    --no-livox)  LIVOX=false;       shift ;;
    -h|--help)
      sed -n '8,16p' "$0"
      exit 0 ;;
    -*) echo "未知参数: $1（-h 查看帮助）"; exit 1 ;;
    *)  NAME="$1"; shift ;;
  esac
done

[[ -z "$NAME" ]] && { echo "缺少录制名，例如: ./record_flow.sh test"; exit 1; }

OUT_BAG="$BAG_DIR/${NAME}"
[[ -e "$OUT_BAG" ]] && { echo "错误: $OUT_BAG 已存在，请先删除或换名"; exit 1; }

[[ -x "$CAM_BIN" ]] || { echo "错误: 找不到可执行文件 $CAM_BIN"; exit 1; }
[[ -x "$LIVOX_DIR/start.sh" ]] || { echo "错误: 找不到 $LIVOX_DIR/start.sh"; exit 1; }



# ========== 退出清理 ==========
# ros2 bag record 只认 SIGINT 收尾（刷缓存 + 写 metadata.yaml），不能直接 pkill
cleanup() {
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
}
trap cleanup EXIT

# Ctrl+C 只置标志，由主流程负责收尾。
# 注意：Ctrl+C 会同时送达同一进程组的 ros2 bag record，它自己会开始刷盘、写 metadata.yaml
on_int() {
  INTERRUPTED=true
}
trap on_int INT

echo "=================================================="
echo "  录制：$NAME"
echo "=================================================="
if [[ "$DURATION" -gt 0 ]]; then
  echo "  时长     : ${DURATION}s（可随时 Ctrl+C 提前结束）"
else
  echo "  时长     : 不限时（Ctrl+C 结束）"
fi
echo "  输出     : $OUT_BAG (ros2 bag 目录)"
echo "  相机     : $([[ $CAMERA == true ]] && echo 启 || echo 不启) $([[ $CAMERA == true ]] && [[ $USE_TRIGGER == true ]] && echo "(硬件触发)" || echo "")"
echo "  雷达     : $([[ $LIVOX == true ]] && echo 启 || echo 不启)"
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
  "$CAM_BIN" \
    --ros-args -p trigger:="$TRIGGER_ARG" -p max_fps:=0.0 -p publish_image:=true \
    > "$LOG_DIR/camera_${NAME}.log" 2>&1 &
  CAM_PID=$!
fi

if [[ "$LIVOX" == "true" ]]; then
  ( cd "$LIVOX_DIR" && ./start.sh ) > "$LOG_DIR/livox_${NAME}.log" 2>&1 &
  LIVOX_PID=$!
fi

# 等话题出现（最多 60s）
# 注意：ros2 CLI 的 daemon 会缓存图，刚启停节点时偶发返回空列表/陈旧图，
# 这里用 --no-daemon 直接走 DDS 发现，避免误判「话题未出现」。
list_topics() {
  ros2 topic list --no-daemon --spin-time 1.5 2>/dev/null
}
echo "  等待话题就绪 ..."
for _ in $(seq 1 30); do
  [[ "$INTERRUPTED" == true ]] && break
  ok=true
  TL="$(list_topics)"
  if [[ "$CAMERA" == "true" ]]; then
    grep -qx "/left_camera/image" <<< "$TL" || ok=false
  fi
  if [[ "$LIVOX" == "true" ]]; then
    grep -qx "/livox/lidar" <<< "$TL" || ok=false
  fi
  [[ "$ok" == "true" ]] && break
  sleep 1 || true
done
if [[ "$INTERRUPTED" == true ]]; then
  echo "  [Ctrl+C] 启动阶段取消录制"
  exit 130
fi

TL="$(list_topics)"
if [[ "$CAMERA" == "true" ]]; then
  grep -qx "/left_camera/image" <<< "$TL" \
    || { echo "错误: 60s 内 /left_camera/image 未出现"; tail -20 "$LOG_DIR/camera_${NAME}.log"; exit 1; }
fi
if [[ "$LIVOX" == "true" ]]; then
  grep -qx "/livox/lidar" <<< "$TL" \
    || { echo "错误: 60s 内 /livox/lidar 未出现"; tail -20 "$LOG_DIR/livox_${NAME}.log"; exit 1; }
fi

# ========== 2. 录制 ==========
echo "[2/3] 录制 -> $OUT_BAG（可随时 Ctrl+C 提前结束）"
REC_LOG="$LOG_DIR/record_${NAME}.log"

# Humble 的 ros2 bag record 没有按时长自动停止的参数，用 sleep + SIGINT 结束
# -s mcap：替代 sqlite3，顺序写入二进制文件，无事务/日志开销
# --storage-preset-profile zstd_fast：MCAP 按 chunk 用 zstd 压缩
#   （Humble 的 MCAP 插件不支持 --compression-mode message）
# --max-cache-size 5GB：压缩前先缓存，绝不阻塞发布端
# --qos-profile-overrides-path：把 /left_camera/image 强制成 reliable，和发布端 QoS 对齐
QOS_OVERRIDES="$ROOT/FAST-Calib/config/bag_qos_overrides.yaml"
BAG_COMMON_ARGS=(
  -s mcap
  --storage-preset-profile zstd_fast
  --max-cache-size 5000000000
  --qos-profile-overrides-path "$QOS_OVERRIDES"
)
if [[ "$RECORD_ALL" == "true" ]]; then
  ros2 bag record -a -o "$OUT_BAG" "${BAG_COMMON_ARGS[@]}" > "$REC_LOG" 2>&1 &
else
  ros2 bag record -o "$OUT_BAG" "${TOPICS[@]}" "${BAG_COMMON_ARGS[@]}" > "$REC_LOG" 2>&1 &
fi
REC_PID=$!

# 等 recorder 真正进入 Recording（订阅发现约需 4~5s），否则这段启动时间会吃掉录制时长
for _ in $(seq 1 40); do
  [[ "$INTERRUPTED" == true ]] && break
  grep -q "Recording\.\.\." "$REC_LOG" 2>/dev/null && break
  sleep 0.5 || true
done

# 录制计时：-d 0 表示不限时，只等 Ctrl+C
ELAPSED=0
while [[ "$INTERRUPTED" != true ]]; do
  if [[ "$DURATION" -gt 0 ]] && (( ELAPSED >= DURATION )); then
    break
  fi
  sleep 1 || true
  ELAPSED=$((ELAPSED + 1))
done

if [[ "$INTERRUPTED" == true ]]; then
  # Ctrl+C 已同时送达 recorder，它正在自己刷缓存、写 metadata.yaml；
  # 这里绝不能再补发信号，否则可能打断收尾（再按 Ctrl+C 也一样）
  echo "  [Ctrl+C] 提前结束，等待 recorder 刷缓存并写 metadata.yaml（5GB 缓存可能需要几秒）..."
else
  # 到点正常结束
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
echo "  目录   : $OUT_BAG"
echo "  大小   : $SIZE"
echo "  logs   : $LOG_DIR/{camera,livox,record}_${NAME}.log"
echo "=================================================="
