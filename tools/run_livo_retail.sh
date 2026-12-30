#!/usr/bin/env bash
# ============================================================================
# Retail_Street LIVO：Super-LIO 主状态/几何 + 方案A 视觉着色（可选 ESKF 注入）
# ----------------------------------------------------------------------------
# 默认 inject=false：Retail 上纯 LIO APE≈0.02m，而视觉注入在无退化场景没有
# 收益（实测 B 注入 APE≈0.29m）。需要实验视觉修正时显式 INJECT=true。
#
# 用法：
#   bash tools/run_livo_retail.sh [TAG] [RATE] [INJECT]
#   bash tools/run_livo_retail.sh livo01 2.0 false
#
# 产物：
#   <OUT>/<TAG>/super_livo_visual_a_colored.pcd  世界系彩色点云
#   <OUT>/<TAG>/scene_move.txt                   轨迹
#   <OUT>/<TAG>/image/                           着色关键帧（默认关闭）
#   <OUT>/<TAG>/node.log
#
# 注意：bag 的图像 header 是 2020 年时钟，和运行节点 wall clock 相差约
# 8.5e8 s。必须关闭 image.max_age_sec 与 clock_calib_en，否则图像全部被判
# “过期”丢弃（i28 实测队列溢出、最近图像时间为哨兵）。
# ============================================================================
set -o pipefail

TAG="${1:-livo_retail}"
RATE="${2:-2.0}"
INJECT="${3:-false}"
# 纹理实验：光度精修只影响着色相机位姿；PHOTO_GEOM=true 才会同时改动几何
# 累积位姿（默认 false，保证 LIO 主轨迹与点云几何不被视觉修正污染）。
PHOTO_REFINE="${PHOTO_REFINE:-false}"
PHOTO_MAP="${PHOTO_MAP:-false}"
PHOTO_GEOM="${PHOTO_GEOM:-false}"
FL2_COLOR_COMPAT="${FL2_COLOR_COMPAT:-false}"
TEXTURE_REFINE="${TEXTURE_REFINE:-false}"
# 多帧颜色融合。Retail 默认启用 1cm 同帧去重 + 冲突门控的因果融合；
# 原始基线：MEDIAN_VOXEL_SIZE=0.0 ADAPTIVE_COLOR_FUSION=false。
# MAP_DEDUP_VOXEL>0 时先到先得；COLOR_PATCH_RADIUS>0 时邻域均值取色。
MEDIAN_VOXEL_SIZE="${MEDIAN_VOXEL_SIZE:-0.01}"
MAP_DEDUP_VOXEL="${MAP_DEDUP_VOXEL:-}"
COLOR_PATCH_RADIUS="${COLOR_PATCH_RADIUS:-}"
ADAPTIVE_COLOR_FUSION="${ADAPTIVE_COLOR_FUSION:-true}"
ADAPTIVE_HIGH_GRAD="${ADAPTIVE_HIGH_GRAD:-}"
ADAPTIVE_DISAGREE="${ADAPTIVE_DISAGREE:-}"
# 多实验并行时显式绑定逻辑 CPU（如 "12,13"）；空=不绑定。
# 节点与 bag 回放使用同一 cpuset，避免编译/其他实验导致频率与调度漂移。
# 并行实验还必须设置不同的 ROS_DOMAIN_ID，否则会收到彼此的图像/里程计话题。
CPU_SET="${CPU_SET:-}"
KILL_STALE="${KILL_STALE:-false}"

ROOT="${ROOT:-/home/ywj/git/Super-LIVO}"
BAG="${BAG:-/home/ywj/slam_data/livo_bag/Retail_Street}"
CFG_LIO="$ROOT/config/retail_lio.yaml"
CFG_A="$ROOT/solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml"
OUT="${OUT:-/home/ywj/slam_data/output/livo_retail}"
RUN_DIR="$OUT/$TAG"
mkdir -p "$RUN_DIR"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

source /opt/ros/humble/setup.bash
source "$ROOT/build/install/setup.bash"

# 默认不 pkill：多个实验可能共用同一台机器，无差别按进程名清理会杀掉别人的任务。
# 仅在确认本机没有其他实验、需要清理上次残留时显式 KILL_STALE=true。
if [ "$KILL_STALE" = "true" ]; then
  pkill -x visual_a_app 2>/dev/null || true
  pkill -x super_lio_node 2>/dev/null || true
  sleep 1
fi

# 直接执行节点二进制：ros2 run 会多一层 Python 包装，$! 不是节点 PID，
# 后面的 kill -INT 无法触发节点的 graceful shutdown（实测会一直挂住）。
APP_BIN="$ROOT/build/install/super_livo_visual_a/lib/super_livo_visual_a/visual_a_app"
TASKSET=()
if [ -n "$CPU_SET" ]; then
  TASKSET=(taskset -c "$CPU_SET")
  echo "[livo] CPU affinity: $CPU_SET"
fi
"${TASKSET[@]}" "$APP_BIN" --ros-args \
  --params-file "$CFG_LIO" \
  --params-file "$CFG_A" \
  -p super_livo_visual.embed:=true \
  -p super_livo_visual.inject:="$INJECT" \
  -p super_livo_visual.image.max_age_sec:=0.0 \
  -p super_livo_visual.clock_calib_en:=false \
  -p super_livo_visual.pcd.save_dir:="$RUN_DIR" \
  -p super_livo_visual.pcd.save_frame:=false \
  -p super_livo_visual.color.photo_refine:="$PHOTO_REFINE" \
  -p super_livo_visual.color.photo_map_anchor:="$PHOTO_MAP" \
  -p super_livo_visual.color.photo_refine_geometry:="$PHOTO_GEOM" \
  -p super_livo_visual.color.fl2_compat:="$FL2_COLOR_COMPAT" \
  -p super_livo_visual.texture_refine.enable:="$TEXTURE_REFINE" \
  ${MEDIAN_VOXEL_SIZE:+-p super_livo_visual.pcd.median_voxel_size:="$MEDIAN_VOXEL_SIZE"} \
  ${MAP_DEDUP_VOXEL:+-p super_livo_visual.pcd.map_dedup_voxel:="$MAP_DEDUP_VOXEL"} \
  ${COLOR_PATCH_RADIUS:+-p super_livo_visual.color.patch_radius:="$COLOR_PATCH_RADIUS"} \
  ${ADAPTIVE_COLOR_FUSION:+-p super_livo_visual.pcd.adaptive_color_fusion:="$ADAPTIVE_COLOR_FUSION"} \
  ${ADAPTIVE_HIGH_GRAD:+-p super_livo_visual.pcd.adaptive_high_grad:="$ADAPTIVE_HIGH_GRAD"} \
  ${ADAPTIVE_DISAGREE:+-p super_livo_visual.pcd.adaptive_disagree:="$ADAPTIVE_DISAGREE"} \
  ${TEXTURE_DUMP_DIR:+-p super_livo_visual.texture_dump.dir:="$TEXTURE_DUMP_DIR"} \
  -p super_livo_visual.texture_dump.stride:="${TEXTURE_DUMP_STRIDE:-0}" \
  > "$RUN_DIR/node.log" 2>&1 &
APP_PID=$!

cleanup() {
  kill -INT "$APP_PID" 2>/dev/null || true
  sleep 30
  kill "$APP_PID" 2>/dev/null || true
}
trap cleanup EXIT

# 等 LIO 初始化（最多 30s；即使没看到关键字也继续，bag 头段为静止 IMU）
for _ in $(seq 1 30); do
  if grep -aqE 'Map init done|init done|Super-LIO' "$RUN_DIR/node.log"; then break; fi
  sleep 1
done

if [ "${PLAY_TIMEOUT:-0}" -gt 0 ]; then
  timeout "${PLAY_TIMEOUT}" "${TASKSET[@]}" ros2 bag play "$BAG" --rate "$RATE" \
    --disable-keyboard-controls < /dev/null > "$RUN_DIR/bagplay.log" 2>&1
else
  "${TASKSET[@]}" ros2 bag play "$BAG" --rate "$RATE" --disable-keyboard-controls \
    < /dev/null > "$RUN_DIR/bagplay.log" 2>&1
fi
PLAY_RC=$?
echo "[livo] bag play rc=$PLAY_RC，等待彩色地图落盘..."
sleep 15
kill -INT "$APP_PID" 2>/dev/null || true
# 退出时全量保存彩色/未染色/NN 三张地图（~260MB），可能需要 30-60s。
for _ in $(seq 1 90); do
  if ! kill -0 "$APP_PID" 2>/dev/null; then break; fi
  sleep 1
done
if kill -0 "$APP_PID" 2>/dev/null; then
  echo "[livo] graceful shutdown 超时，SIGTERM"
  kill "$APP_PID" 2>/dev/null || true
fi
wait "$APP_PID" 2>/dev/null || true
trap - EXIT

echo "[livo] 完成：$RUN_DIR"
grep -E '彩色地图已保存|彩色统计' "$RUN_DIR/node.log" | tail -3 || true
ls -lh "$RUN_DIR"/*.pcd 2>/dev/null || true
