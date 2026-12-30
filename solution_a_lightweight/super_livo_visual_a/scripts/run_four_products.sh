#!/usr/bin/env bash
# Serial four-product A runner. No B/C/D path and no estimator defaults changed.
set -o pipefail
ROOT=${ROOT:-/home/ywj/git/Super-LIVO}
A_DIR=$ROOT/solution_a_lightweight/super_livo_visual_a
SEQ=${SEQ:-retail}
MODE=${MODE:-eskf_inject}
TAG=${TAG:?TAG required}
DOMAIN=${DOMAIN:-230}
if [[ "$SEQ" == "bright" ]]; then
  O=${OUT_ROOT:-/home/ywj/slam_data/output/a_bright_20261216}
  START=${START:-0}
  DURATION=${DURATION:-67}
  RATE=${RATE:-0.5}
  BAG=${BAG:-/home/ywj/slam_data/livo_bag/Bright_Screen_Wall}
else
  O=${OUT_ROOT:-/home/ywj/slam_data/output/a_navigation_20261214}
  START=${START:-0}
  DURATION=${DURATION:-136}
  RATE=${RATE:-1}
  BAG=${BAG:-/home/ywj/slam_data/output/a_navigation_20261214/bags/Retail_Street_repaired435}
fi
mkdir -p "$O/runs"
BUILD_DIR=${BUILD_DIR:-$ROOT/build/super_livo_visual_a}
LIO_LIB_DIR=${LIO_LIB_DIR:-$ROOT/build/install/super_lio/lib}
COLORIZER_LIB_DIR=${COLORIZER_LIB_DIR:-$ROOT/build/install/pointcloud_colorizer/lib}
SETUP_FILE=${SETUP_FILE:-$ROOT/build/install/local_setup.bash}
OUT=$O/runs/$TAG
mkdir -p "$OUT"
if [[ -e "$OUT/node.log" ]]; then echo "REFUSE_EXISTING $OUT"; exit 2; fi
exec 9>/tmp/ros_batch.lock
if ! flock -n 9; then echo 'LOCK_BUSY /tmp/ros_batch.lock'; echo blocked > "$OUT/blocked.txt"; exit 3; fi
# Only reject another process in THIS ROS domain; other agents may replay in
# different domains and must never be killed or globally blocked.
for proc_dir in /proc/[0-9]*; do
  pid=${proc_dir#/proc/}
  cmd=$(tr '\0' ' ' < "$proc_dir/cmdline" 2>/dev/null || true)
  case "$cmd" in
    *visual_a_app*|*"ros2 bag play"*)
      proc_domain=$(tr '\0' '\n' < "$proc_dir/environ" 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p' | head -n1)
      if [[ "$proc_domain" == "$DOMAIN" ]]; then
        echo "REFUSE active domain $DOMAIN pid=$pid cmd=$cmd"
        echo blocked > "$OUT/blocked.txt"
        exit 3
      fi
      ;;
  esac
done
source /opt/ros/humble/setup.bash
if [[ -n "${UNDERLAY_SETUP_FILE:-}" ]]; then source "$UNDERLAY_SETUP_FILE"; fi
source "$SETUP_FILE"
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export LD_LIBRARY_PATH="$LIO_LIB_DIR:$COLORIZER_LIB_DIR:$BUILD_DIR:${LD_LIBRARY_PATH:-}"
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 CV_NUM_THREADS=1

if [[ -n "${REQUIRE_LIO_LIB:-}" ]]; then
  actual_lio=$(LD_LIBRARY_PATH="$LIO_LIB_DIR:${LD_LIBRARY_PATH:-}" ldd "$BUILD_DIR/visual_a_app" | awk '/liblio.so/{print $3; exit}')
  if [[ "$actual_lio" != "$REQUIRE_LIO_LIB" ]]; then
    echo "REFUSE_LIO_LINK expected=$REQUIRE_LIO_LIB actual=${actual_lio:-missing}" | tee "$OUT/invalid_lio_link.txt"
    exit 5
  fi
fi

COMMON=(--ros-args
  --params-file "$A_DIR/config/default.yaml")
if [[ -n "${EXTRA_PARAMS_FILE:-}" ]]; then
  COMMON+=(--params-file "$EXTRA_PARAMS_FILE")
fi
COMMON+=(
  -p super_livo_visual.clock_calib_en:=false
  -p super_livo_visual.image_topic:=/left_camera/image
  -p super_livo_visual.image.max_age_sec:=0.0
  -p super_livo_visual.color.enable_output:=true
  -p super_livo_visual.evo.pose_output_en:=true
  -p super_livo_visual.evo.save_dir:="$OUT"
  -p super_livo_visual.evo.seq_name:=$MODE
  -p super_livo_visual.evo.interval:=1
  -p super_livo_visual.pcd.save_dir:="$OUT"
  -p super_livo_visual.debug.enable:=true
  -p super_livo_visual.debug.visual:=true
  -p super_livo_visual.debug.pose:=true
  -p super_livo_visual.debug.pose_trace_csv:="$OUT/pose_trace.csv"
  -p super_livo_visual.inject.trace_csv:="$OUT/injection_trace.csv"
  -p super_livo_visual.voxel_patch.trace_csv:="$OUT/voxel_patch_trace.csv"
  -p super_livo_visual.inject.independent_holdout:=false
  -p lio.map.save_map:=false)

if [[ "$SEQ" == "bright" ]]; then
  COMMON+=(
    -p super_livo_visual.cam_width:=1280
    -p super_livo_visual.cam_height:=1024
    -p super_livo_visual.cam_fx:=1293.56944
    -p super_livo_visual.cam_fy:=1293.3155
    -p super_livo_visual.cam_cx:=626.91359
    -p super_livo_visual.cam_cy:=522.799224
    -p super_livo_visual.scale:=1.0)
else
  COMMON+=(
    -p super_livo_visual.cam_width:=640
    -p super_livo_visual.cam_height:=512
    -p super_livo_visual.cam_fx:=646.78472
    -p super_livo_visual.cam_fy:=646.65775
    -p super_livo_visual.cam_cx:=313.456795
    -p super_livo_visual.cam_cy:=261.399612
    -p super_livo_visual.scale:=0.5)
  # Retail 640x512 图像下白色招牌/文字多为饱和像素（min 通道>225），
  # 过曝邻点剔除会把文字边缘点染成深灰/黑形成伪重影；关闭该过滤，
  # 让双线性正常混合亮/暗邻点（实测灰点占比 19.2%->13.7%）。
  COMMON+=(-p super_livo_visual.color.overexposed_min:=0)
fi

case "$MODE" in
  lio)
    COMMON+=(-p super_livo_visual.runtime.mode:=production
      -p super_livo_visual.update.enable:=false
      -p super_livo_visual.update.reinject:=false
      -p super_livo_visual.inject:=false
      -p super_livo_visual.color.feature_pose_refine:=false
      -p super_livo_visual.color.use_own_odom:=false
      -p super_livo_visual.color.geometry_use_own_odom:=false
      -p super_livo_visual.color.use_factor_pose:=false
      -p lio.map.save_map:=true
      -p lio.map.if_filter:=false
      -p lio.map.save_interval:=1
      -p lio.map.save_map_dir:="$OUT/lio_dense"
      -p lio.map.map_name:="pure_lio_xyzi.pcd")
    ;;
  lio_color)
    COMMON+=(-p super_livo_visual.runtime.mode:=visual-debug
      -p super_livo_visual.update.enable:=true
      -p super_livo_visual.update.reinject:=true
      -p super_livo_visual.inject:=false
      -p super_livo_visual.color.feature_pose_refine:=false
      -p super_livo_visual.color.use_own_odom:=true
      -p super_livo_visual.color.geometry_use_own_odom:=true
      -p super_livo_visual.color.use_factor_pose:=false
      -p super_livo_visual.visual.require_exact_exposure_pose:=true
      -p super_livo_visual.visual.wait_future_pose_s:=0.25
      -p super_livo_visual.gate.assist_degeneracy:=0.0
      -p super_livo_visual.gate.high_degeneracy:=0.7
      -p lio.map.save_map:=true
      -p lio.map.if_filter:=false
      -p lio.map.save_interval:=1
      -p lio.map.save_map_dir:="$OUT/lio_dense"
      -p lio.map.map_name:="pure_lio_xyzi.pcd")
    ;;
  vio_color)
    COMMON+=(-p super_livo_visual.runtime.mode:=visual-debug
      -p super_livo_visual.update.enable:=true
      -p super_livo_visual.update.reinject:=true
      -p super_livo_visual.inject:=false
      -p super_livo_visual.color.feature_pose_refine:=false
      -p super_livo_visual.color.use_factor_pose:=true
      -p super_livo_visual.color.use_own_odom:=false
      -p super_livo_visual.color.geometry_use_own_odom:=true
      -p super_livo_visual.visual.require_exact_exposure_pose:=true
      -p super_livo_visual.visual.wait_future_pose_s:=0.25
      -p super_livo_visual.gate.assist_degeneracy:=0.0
      -p super_livo_visual.gate.high_degeneracy:=0.7
      -p super_livo_visual.update.reinject_max_pos_m:=0.03
      -p super_livo_visual.update.reinject_max_rot_rad:=0.0087266
      -p super_livo_visual.update.reinject_decay_tau_sec:=5.0)
    ;;
  eskf_inject)
    COMMON+=(-p super_livo_visual.runtime.mode:=visual-debug
      -p super_livo_visual.update.enable:=true
      -p super_livo_visual.update.reinject:=false
      -p super_livo_visual.inject:=true
      -p super_livo_visual.inject.mode:=staged
      -p super_livo_visual.inject.require_navigation_apply:=false
      -p super_livo_visual.inject.require_lidar_degraded:=false
      -p super_livo_visual.inject.require_holdout:=true
      -p super_livo_visual.inject.independent_holdout:=true
      -p super_livo_visual.inject.require_eskf_converged:=false
      -p super_livo_visual.gate.assist_degeneracy:=0.0
      -p super_livo_visual.gate.high_degeneracy:=0.7
      -p super_livo_visual.color.use_factor_pose:=false
      -p super_livo_visual.color.use_own_odom:=false
      -p super_livo_visual.color.geometry_use_own_odom:=false
      -p lio.map.save_map:=true
      -p lio.map.if_filter:=false
      -p lio.map.save_interval:=1
      -p lio.map.save_map_dir:="$OUT/lio_dense"
      -p lio.map.map_name:="eskf_inject_xyzi.pcd")
    ;;
  *) echo "unknown MODE=$MODE"; exit 2;;
esac

{
  echo "created=$(date -Is)"
  echo "SEQ=$SEQ MODE=$MODE START=$START DURATION=$DURATION RATE=$RATE DOMAIN=$DOMAIN BAG=$BAG"
  echo "BUILD_DIR=$BUILD_DIR LIO_LIB_DIR=$LIO_LIB_DIR COLORIZER_LIB_DIR=$COLORIZER_LIB_DIR"
  printf 'ROS_ARGS='; printf '%q ' "${COMMON[@]}"; echo
} > "$OUT/experiment_overrides.txt"

"$BUILD_DIR/visual_a_app" "${COMMON[@]}" > "$OUT/node.log" 2>&1 &
NODE=$!
echo "node_pid=$NODE" >> "$OUT/exit_status.txt"
sleep 8
ros2 bag play "$BAG" --start-offset "$START" --rate "$RATE" --disable-keyboard-controls \
  > "$OUT/play.log" 2>&1 &
PLAY=$!
echo "play_pid=$PLAY" >> "$OUT/exit_status.txt"
if [[ "$RATE" == "1" ]]; then
  WAIT_SEC=$((DURATION + 12))
else
  WAIT_SEC=$(awk -v d="$DURATION" -v r="$RATE" 'BEGIN { printf "%.3f", d/r+12 }')
fi
sleep "$WAIT_SEC"
kill -INT "$PLAY" 2>/dev/null || true
wait "$PLAY" 2>/dev/null || true
sleep 5
MAP_SAVE_DEFAULT=0
if [[ "$MODE" == "lio" || "$MODE" == "eskf_inject" ]]; then MAP_SAVE_DEFAULT=1; fi
if [[ "${MAP_SAVE:-$MAP_SAVE_DEFAULT}" == "1" ]]; then
  timeout 300 ros2 service call /map_save std_srvs/srv/Trigger '{}' \
    > "$OUT/map_save_service.log" 2>&1
  MAP_RC=$?
  echo "map_save_rc=$MAP_RC" >> "$OUT/exit_status.txt"
  if [[ "$MAP_RC" != "0" ]] || ! grep -q 'success=True' "$OUT/map_save_service.log"; then
    echo "MAP_SAVE_FAILED $OUT" | tee -a "$OUT/exit_status.txt"
    kill -INT "$NODE" 2>/dev/null || true
    wait "$NODE" || true
    exit 4
  fi
fi
kill -INT "$NODE" 2>/dev/null || true
for i in $(seq 1 40); do kill -0 "$NODE" 2>/dev/null || break; sleep 1; done
if kill -0 "$NODE" 2>/dev/null; then kill -TERM "$NODE"; fi
wait "$NODE"; RC=$?
echo "node_exit=$RC" > "$OUT/exit_status.txt"
sha256sum "$BUILD_DIR/visual_a_app" "$BUILD_DIR/libsuper_livo_visual_a_pipeline.so" \
  "$LIO_LIB_DIR/liblio.so" "$COLORIZER_LIB_DIR/libpointcloud_colorizer.so" \
  > "$OUT/binary_sha256.txt"
echo "DONE $OUT rc=$RC"
