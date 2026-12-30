#!/usr/bin/env bash
# ============================================================================
# 方案 C 独立 VIO（不依赖 Super-LIO / 不消费 LiDAR）
# ----------------------------------------------------------------------------
# 用法：
#   bash tools/run_vio_c_retail.sh [TAG]
# 产物：
#   <LOGDIR>/odom_<TAG>.tum
#   /home/ywj/slam_data/output/c_high_precision_vio/visual_c/landmarks.pcd
#
# 该入口保留完整纯视觉 VIO 能力；与 LIVO 进程互不依赖。
# Retail 回放禁用 config/camera_intrinsic.yaml（那是另一台相机），使用
# visual_c_params.yaml 中与 bag camera_pinhole.yaml 对齐的 640x512 内参。
# ============================================================================
set -o pipefail

TAG="${1:-vio_c_retail}"
ROOT=/home/ywj/git/Super-LIVO
BAG="${BAG:-/home/ywj/slam_data/livo_bag/Retail_Street}"
OUT="${OUT:-/home/ywj/slam_data/output/c_high_precision_vio/visual_c}"
LOGDIR="${LOGDIR:-/home/ywj/slam_data/output/c_high_precision_vio/experiments/vio_logs}"
mkdir -p "$LOGDIR" "$OUT"

source /opt/ros/humble/setup.bash
source "$ROOT/build/install/setup.bash"

APP_BIN="$ROOT/build/install/super_livo_visual_c/lib/super_livo_visual_c/visual_c_app"
# 空字符串 -p 在 ROS2 Humble 会解析失败，用 YAML 覆盖（禁用另一台相机的标定）。
OVERRIDE="$LOGDIR/override_${TAG}.yaml"
cat > "$OVERRIDE" <<'YAML'
/**:
  ros__parameters:
    super_livo_visual:
      calib.camera_intrinsic_yaml: ""
YAML
"$APP_BIN" \
  --ros-args \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c/config/visual_c_params.yaml" \
  --params-file "$OVERRIDE" \
  -p super_livo_visual.offline_bag:="$BAG" \
  > "$LOGDIR/node_${TAG}.log" 2>&1
RC=$?
echo "[vio-c] APP_RC=$RC tag=$TAG"

cp -f "$OUT/track_fail_stats.csv" "$LOGDIR/track_fail_stats_${TAG}.csv" 2>/dev/null || true
cp -f "$OUT/odom.tum" "$LOGDIR/odom_${TAG}.tum" 2>/dev/null || true
echo "[vio-c] TUM: $LOGDIR/odom_${TAG}.tum"
echo "[vio-c] PCD: $OUT/landmarks.pcd"
grep -E 'frames=|track_ok' "$LOGDIR/node_${TAG}.log" | tail -3 || true
grep -m1 POINTS "$OUT/landmarks.pcd" 2>/dev/null || true
