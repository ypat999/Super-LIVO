#!/usr/bin/env bash
# Deterministic C bridge run: bag messages fed sequentially, no ROS playback.
# Usage: bash tools/run_c_livo_offline.sh TAG MODE [CPU_SET] [OUT_ROOT] [extra ros args...]
#   MODE=off | shadow | inject
# Example:
#   bash tools/run_c_livo_offline.sh repeat0 inject 8,9 \
#       ~/slam_data/output/c_high_precision_vio/experiments/lio_offline
set -o pipefail

TAG="${1:?tag required}"
MODE="${2:?mode required: off|shadow|inject}"
CPU_SET="${3:-8,9}"
OUT_ROOT="${4:-$HOME/slam_data/output/c_high_precision_vio/experiments/lio_offline}"
shift $(( $# >= 4 ? 4 : $# ))
EXTRA_ARGS=("$@")

case "$MODE" in
  off) ENABLE=false; INJECT=false ;;
  shadow) ENABLE=true; INJECT=false ;;
  inject) ENABLE=true; INJECT=true ;;
  *) echo "invalid MODE=$MODE" >&2; exit 2 ;;
esac

ROOT="${ROOT:-$HOME/git/Super-LIVO}"
BAG="${BAG:-$HOME/slam_data/livo_bag/Retail_Street}"
RUN_DIR="$OUT_ROOT/$TAG"
# Set CLOUD_DIR= (empty) to disable image coloring and PCD output for strict A/B.
CLOUD_DIR="${CLOUD_DIR-$HOME/slam_data/output/c_high_precision_vio/clouds/$TAG}"
mkdir -p "$RUN_DIR/visual_c"
CLOUD_ARGS=()
if [ -n "$CLOUD_DIR" ]; then
  mkdir -p "$CLOUD_DIR"
  CLOUD_ARGS=(-p "c.cloud_dir:=$CLOUD_DIR")
fi

source /opt/ros/humble/setup.bash
source "$ROOT/build/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-93}"
export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=SHM
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1

BIN="$ROOT/build/install/super_livo_visual_c_bridge/lib/super_livo_visual_c_bridge/visual_c_lio_app"
if [ ! -x "$BIN" ]; then
  echo "missing $BIN; build super_livo_visual_c_bridge first" >&2
  exit 2
fi

START=$(date +%s)
taskset -c "$CPU_SET" "$BIN" --ros-args \
  --params-file "$ROOT/config/retail_lio.yaml" \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c/config/visual_c_params.yaml" \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c_bridge/config/visual_c_bridge.yaml" \
  --params-file "$ROOT/solution_c_high_precision_vio/super_livo_visual_c_bridge/config/disable_other_camera_intrinsic.yaml" \
  -p c.offline_bag:="$BAG" \
  -p c.enable_visual:="$ENABLE" \
  -p c.inject:="$INJECT" \
  -p c.tum_path:="$OUT_ROOT/$TAG.tum" \
  -p lio.map.save_map:=false \
  -p lio.output.dense:=false \
  -p lio.output.dense_body:=false \
  "${CLOUD_ARGS[@]}" \
  -p super_livo_visual.odom.tum_save_dir:="$RUN_DIR/visual_c" \
  "${EXTRA_ARGS[@]}" > "$OUT_ROOT/$TAG.log" 2>&1
RC=$?
END=$(date +%s)

echo "CASE=$TAG mode=$MODE rc=$RC elapsed_s=$((END-START))"
echo "TUM=$OUT_ROOT/$TAG.tum lines=$(wc -l < "$OUT_ROOT/$TAG.tum" 2>/dev/null || echo NA)"
sha256sum "$OUT_ROOT/$TAG.tum" 2>/dev/null || true
grep -aE '\[C-factor\] mode=|\[C-bridge\] offline feed done|Check failed|Segmentation|terminate called' \
  "$OUT_ROOT/$TAG.log" | tail -n 4 || true
exit "$RC"
