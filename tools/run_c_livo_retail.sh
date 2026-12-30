#!/usr/bin/env bash
# Isolated C bridge / pure-LIO regression runner for Retail_Street.
# Usage: bash tools/run_c_livo_retail.sh TAG CPU_SET DOMAIN_ID INJECT [RATE] [PLAY_TIMEOUT]
set -o pipefail

TAG="${1:?tag required}"
CPU_SET="${2:-12,13}"
DOMAIN_ID="${3:-87}"
INJECT="${4:-false}"
RATE="${5:-2.0}"
PLAY_TIMEOUT="${6:-0}"
ENABLE_VISUAL="${ENABLE_VISUAL:-$INJECT}"

ROOT=/home/ywj/git/Super-LIVO
BAG="${BAG:-/home/ywj/slam_data/livo_bag/Retail_Street}"
OUT="${OUT:-/home/ywj/slam_data/output/c_high_precision_vio/experiments/lio_live}"
RUN_DIR="$OUT/$TAG"
mkdir -p "$RUN_DIR"

export ROS_DOMAIN_ID="$DOMAIN_ID"
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export OMP_NUM_THREADS=1
source /opt/ros/humble/setup.bash
source "$ROOT/build/install/setup.bash"

APP_BIN="$ROOT/build/install/super_livo_visual_c_bridge/lib/super_livo_visual_c_bridge/visual_c_lio_app"
if [ ! -x "$APP_BIN" ]; then
  echo "[c-lio] missing $APP_BIN; build super_livo_visual_c_bridge first" >&2
  exit 2
fi

# Do not use pkill or kill-all. Only the PID started by this script is managed.
taskset -c "$CPU_SET" "$APP_BIN" --ros-args \
  --params-file "$ROOT/config/retail_lio.yaml" \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c/config/visual_c_params.yaml" \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c_bridge/config/visual_c_bridge.yaml" \
  -p c.enable_visual:="$ENABLE_VISUAL" \
  -p c.inject:="$INJECT" \
  -p c.tum_path:="$RUN_DIR/scene_c.tum" \
  -p lio.map.save_map:=false \
  -p lio.output.dense:=false \
  -p lio.output.dense_body:=false \
  -p super_livo_visual.odom.tum_save_dir:="$RUN_DIR/visual_c" \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c_bridge/config/disable_other_camera_intrinsic.yaml" \
  > "$RUN_DIR/node.log" 2>&1 &
APP_PID=$!
echo "[c-lio] tag=$TAG pid=$APP_PID cpu=$CPU_SET domain=$DOMAIN_ID inject=$INJECT"

cleanup() {
  if kill -0 "$APP_PID" 2>/dev/null; then
    kill -INT "$APP_PID" 2>/dev/null || true
    sleep 20
  fi
  if kill -0 "$APP_PID" 2>/dev/null; then
    kill "$APP_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

for _ in $(seq 1 30); do
  if grep -aqE 'Map init done|init done|Super-LIO' "$RUN_DIR/node.log"; then break; fi
  sleep 1
done

if [ "$PLAY_TIMEOUT" -gt 0 ]; then
  timeout "$PLAY_TIMEOUT" taskset -c "$CPU_SET" ros2 bag play "$BAG" --rate "$RATE" \
    --disable-keyboard-controls < /dev/null > "$RUN_DIR/bagplay.log" 2>&1
else
  taskset -c "$CPU_SET" ros2 bag play "$BAG" --rate "$RATE" \
    --disable-keyboard-controls < /dev/null > "$RUN_DIR/bagplay.log" 2>&1
fi
PLAY_RC=$?
echo "[c-lio] bag rc=$PLAY_RC"
sleep 5
kill -INT "$APP_PID" 2>/dev/null || true
for _ in $(seq 1 45); do
  if ! kill -0 "$APP_PID" 2>/dev/null; then break; fi
  sleep 1
done
if kill -0 "$APP_PID" 2>/dev/null; then
  kill "$APP_PID" 2>/dev/null || true
fi
wait "$APP_PID" 2>/dev/null || true
trap - EXIT

echo "[c-lio] output=$RUN_DIR/scene_c.tum"
wc -l "$RUN_DIR/scene_c.tum" 2>/dev/null || true
grep -E '\[C-factor\]|\[C-bridge\]|LOST|lost|Segmentation|Check failed' "$RUN_DIR/node.log" | tail -20 || true
