#!/usr/bin/env bash
set -uo pipefail
ROOT=/home/ywj/git/Super-LIVO
LEGACY=/home/ywj/slam_data/output/b_lite_20261214
OUTROOT=${OUTROOT:-$LEGACY/full_validation_20261215/runs}
DATASET=${DATASET:?DATASET=bright|retail|ntu}
ARM=${ARM:?ARM=off|geometry|photo}
REPEAT=${REPEAT:-1}
DURATION=${DURATION:-0}
START=${START:-0}
RATE=${RATE:-1.0}
CPUS=${CPUS:-2-9}
DOMAIN=${DOMAIN:-auto}
COLOR_PCD=${COLOR_PCD:-true}
EXPORT_INFO=${EXPORT_INFO:-true}
RECORD_BODY_XYZ=${RECORD_BODY_XYZ:-false}
RECORDER_KIND=${RECORDER_KIND:-python}
RECORDER_BIN=${RECORDER_BIN:-/tmp/b_lite_body_recorder_build/build/b_lite_body_dense_recorder}
AUDIT_EVERY_N=${AUDIT_EVERY_N:-30}
TAG=${TAG:-${DATASET}_${ARM}}
OFFLINE=1

case "$DATASET" in
  bright)
    BAG=/home/ywj/slam_data/livo_bag/Bright_Screen_Wall
    LIO_CONFIG=$ROOT/config/retail_lio.yaml
    CAMERA_CONFIG=$ROOT/config/camera_bright.yaml
    CAM_SCALE=1.0; OBS_STRIDE=8; REPAIR=false
    ;;
  retail)
    BAG=/home/ywj/slam_data/livo_bag/Retail_Street
    LIO_CONFIG=$ROOT/config/retail_lio.yaml
    CAMERA_CONFIG=/home/ywj/slam_data/livo_bag/Retail_Street/camera_pinhole.yaml
    CAM_SCALE=0.5; OBS_STRIDE=1; REPAIR=true
    ;;
  ntu)
    BAG=/home/ywj/slam_data/livo_bag/ntu_viral/bags2/eee_03
    LIO_CONFIG=$ROOT/third_party/Super-LIO/src/super_lio/config/NTU.yaml
    CAMERA_CONFIG=$ROOT/solution_b_lite/super_livo_visual_b_lite/config/visual_lite_ntu_eee03.yaml
    CAM_SCALE=1.0; OBS_STRIDE=8; REPAIR=false
    ;;
  *) echo "invalid DATASET=$DATASET"; exit 2;;
esac
LIO_CONFIG=${LIO_CONFIG_OVERRIDE:-$LIO_CONFIG}
CAMERA_CONFIG=${CAMERA_CONFIG_OVERRIDE:-$CAMERA_CONFIG}

IMAGE_TOPIC=/left_camera/image
# Legacy final Bright/Retail runs used the C++ default +0.1 s. The first
# validation batch incorrectly forced 0.0 s and is superseded, not deleted.
IMG_TIME_OFFSET=0.1
RCL_ARGS=()
PCL_ARGS=()
LIDAR_TYPE=livox_custom
if [[ "$DATASET" == ntu ]]; then
  IMAGE_TOPIC=/left/image_raw
  IMG_TIME_OFFSET=0.0
  LIDAR_TYPE=pointcloud2
  RCL_ARGS=(-p 'visual_lite.Rcl:=[0.0218308,0.99976,-0.00201407,-0.0131205,0.00230088,0.999911,0.999676,-0.0218025,0.0131676]')
  PCL_ARGS=(-p 'visual_lite.Pcl:=[0.122993,0.0398643,-0.0577101]')
fi

MODE=on
PHOTO=true
case "$ARM" in
  off) MODE=off; PHOTO=false ;;
  geometry) MODE=on; PHOTO=false ;;
  photo) MODE=on; PHOTO=true ;;
  *) echo "invalid ARM=$ARM"; exit 2;;
esac

mkdir -p "$OUTROOT"
OUT=$OUTROOT/${TAG}_r${REPEAT}
if [[ -e "$OUT" ]]; then echo "REFUSE_EXISTING $OUT"; exit 2; fi
mkdir -p "$OUT"

exec 9>/tmp/b_lite_ros_batch.lock
echo "waiting_for=/tmp/b_lite_ros_batch.lock start_wait=$(date -Is)"
flock 9
echo "lock_acquired=$(date -Is)"
if [[ "$DOMAIN" == auto ]]; then
  for d in $(seq 217 230); do
    if ! ps e -eo env= 2>/dev/null | grep -q "ROS_DOMAIN_ID=$d"; then DOMAIN=$d; break; fi
  done
fi
if [[ "$DOMAIN" == auto ]]; then echo NO_FREE_DOMAIN; exit 3; fi
RUN_MODE=$MODE
case "$RUN_MODE" in
  on) ROS_MODE=enabled ;;
  off) ROS_MODE=disabled ;;
  *) ROS_MODE=$RUN_MODE ;;
esac
OFFLINE_DURATION=$(python3 -c "print(float('$DURATION'))")

{
  echo "schema=b-lite-full-validation-run-v1"
  echo "dataset=$DATASET arm=$ARM repeat=$REPEAT tag=$TAG"
  echo "domain=$DOMAIN out=$OUT mode=$RUN_MODE ros_mode=$ROS_MODE offline=$OFFLINE bag=$BAG"
  echo "start=$START duration=$DURATION rate=$RATE obs_stride=$OBS_STRIDE cam_scale=$CAM_SCALE repair_lidar_jumps=$REPAIR"
  echo "color_pcd=$COLOR_PCD export_information=$EXPORT_INFO record_body_xyz=$RECORD_BODY_XYZ audit_every_n=$AUDIT_EVERY_N"
  echo "lio_config=$LIO_CONFIG camera_config=$CAMERA_CONFIG cpus=$CPUS"
  echo "photometric_weights=final_unchanged holdout=source_frame_mod5_rem0 map_capacity=4000 candidates=300 max_patches=48"
  echo "start_wall=$(date -Is)"
} > "$OUT/run_info.txt"

set +u
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
source "$LEGACY/ws/install/setup.bash"
set -u
# ROS setup scripts use generic names; restore the runner's explicit mode.
case "$RUN_MODE" in
  on) ROS_MODE=enabled ;;
  off) ROS_MODE=disabled ;;
  *) ROS_MODE=$RUN_MODE ;;
esac
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS xmlns="https://cdds.io/config" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
FROZEN=$LEGACY/full_validation_20261215/version
LIO_LIB_DIR=${B_LITE_LIO_DIR:-$FROZEN/frozen_lio}
B_LITE_LIB_DIR=${B_LITE_LIB_DIR:-$FROZEN/formal_binaries}
export LD_LIBRARY_PATH=$LIO_LIB_DIR${B_LITE_LIB_DIR:+:$B_LITE_LIB_DIR}:$LEGACY/ws/build/super_livo_visual_b_lite:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 CV_NUM_THREADS=1

EXE=${B_LITE_EXE:-$FROZEN/formal_binaries/visual_b_lite_app}
if [[ ! -x "$EXE" ]]; then echo "MISSING_EXE $EXE"; exit 2; fi
sha256sum "$EXE" "$LIO_LIB_DIR/liblio.so" \
  "$ROOT/third_party/Super-LIO/src/super_lio/include/ros/ROSWrapper.h" \
  "$ROOT/third_party/Super-LIO/src/super_lio/include/lio/ESKF.h" \
  "$ROOT/third_party/Super-LIO/src/super_lio/src/lio/ESKF.cpp" \
  "$ROOT/third_party/Super-LIO/src/super_lio/include/lio/super_lio.h" \
  "$ROOT/third_party/Super-LIO/src/super_lio/src/lio/super_lio.cpp" \
  "$ROOT/solution_b_lite/super_livo_visual_b_lite/src/visual_update.cpp" \
  > "$OUT/binary_source_sha256.txt"
if [[ -f "$B_LITE_LIB_DIR/libsuper_livo_visual_b_lite_core.so" ]]; then
  sha256sum "$B_LITE_LIB_DIR/libsuper_livo_visual_b_lite_core.so" \
    >> "$OUT/binary_source_sha256.txt"
fi
(ldd "$EXE" || true) > "$OUT/ldd.txt"
cp "$LIO_CONFIG" "$OUT/super_lio.yaml"
cp "$CAMERA_CONFIG" "$OUT/camera.yaml"

mapfile -t CAM_VALUES < <(python3 - "$CAMERA_CONFIG" "$CAM_SCALE" <<'PY'
import re
import sys
text = open(sys.argv[1], encoding='utf-8').read()
scale = float(sys.argv[2])
for key in ('cam_width', 'cam_height', 'cam_fx', 'cam_fy', 'cam_cx', 'cam_cy',
            'cam_d0', 'cam_d1', 'cam_d2', 'cam_d3'):
    match = re.search(r'^\s*' + key + r'\s*:\s*([-+0-9.eE]+)', text, re.M)
    print(match.group(1) if match else '0.0')
print(scale)
PY
)
CAM_D=("${CAM_VALUES[@]:6:4}")
CAM_K_ARGS=(
  -p "cam_width:=${CAM_VALUES[0]}" -p "cam_height:=${CAM_VALUES[1]}"
  -p "cam_fx:=${CAM_VALUES[2]}" -p "cam_fy:=${CAM_VALUES[3]}"
  -p "cam_cx:=${CAM_VALUES[4]}" -p "cam_cy:=${CAM_VALUES[5]}"
  -p "cam_scale:=${CAM_VALUES[10]}"
  -p "visual_lite.fx:=$(python3 -c "print(${CAM_VALUES[2]}*${CAM_VALUES[10]})")"
  -p "visual_lite.fy:=$(python3 -c "print(${CAM_VALUES[3]}*${CAM_VALUES[10]})")"
  -p "visual_lite.cx:=$(python3 -c "print(${CAM_VALUES[4]}*${CAM_VALUES[10]})")"
  -p "visual_lite.cy:=$(python3 -c "print(${CAM_VALUES[5]}*${CAM_VALUES[10]})")"
  -p "visual_lite.width:=$(python3 -c "print(int(${CAM_VALUES[0]}*${CAM_VALUES[10]}))")"
  -p "visual_lite.height:=$(python3 -c "print(int(${CAM_VALUES[1]}*${CAM_VALUES[10]}))")"
)
CAM_D_ARGS=()
for i in 0 1 2 3; do CAM_D_ARGS+=(-p "cam_d$i:=${CAM_D[$i]}"); done

TASKSET=()
if command -v taskset >/dev/null; then TASKSET=(taskset -c "$CPUS"); fi
"${TASKSET[@]}" "$EXE" --ros-args \
  --params-file "$LIO_CONFIG" \
  --params-file "$CAMERA_CONFIG" \
  -p lio.map.save_map:=false \
  -p lio.output.map:=false \
  -p lio.output.map_body:=false \
  -p lio.output.dense:=true \
  -p lio.output.dense_body:=true \
  -p lio.publish.cloud_world:=false \
  -p lio.publish.cloud_body:=false \
  -p lio.publish.cloud_body_dense:=true \
  -p lio.publish.imu_odom_hz:=0 \
  -p lio.ros.max_lidar_backlog:=0 \
  -p visual_lite.mode:="$ROS_MODE" \
  -p visual_lite.image_topic:="$IMAGE_TOPIC" \
  -p visual_lite.img_time_offset:="$IMG_TIME_OFFSET" \
  -p visual_lite.offline_lidar_type:="$LIDAR_TYPE" \
  "${RCL_ARGS[@]}" "${PCL_ARGS[@]}" \
  -p visual_lite.output_dir:="$OUT" \
  -p visual_lite.map_sigma_m:=0.05 \
  -p visual_lite.min_observations:=12 \
  -p visual_lite.max_observation_nis:=25.0 \
  -p visual_lite.observation_point_stride:="$OBS_STRIDE" \
  -p visual_lite.undistort_images:=true \
  -p visual_lite.export_information:="$EXPORT_INFO" \
  -p visual_lite.record_body_xyz:="$RECORD_BODY_XYZ" \
  -p visual_lite.full_audit_every_n:="$AUDIT_EVERY_N" \
  -p visual_lite.color_pcd:="$COLOR_PCD" \
  -p visual_lite.color_bilinear:=true \
  -p visual_lite.color_occlusion:=true \
  -p visual_lite.color_depth_tolerance:=0.10 \
  -p visual_lite.color_depth_edge_threshold_m:=0.50 \
  -p visual_lite.photometric_enabled:="$PHOTO" \
  -p visual_lite.photometric_holdout_enabled:="$PHOTO" \
  -p visual_lite.photometric_holdout_modulus:=5 \
  -p visual_lite.photometric_holdout_remainder:=0 \
  -p visual_lite.photometric_map_capacity:=4000 \
  -p visual_lite.photometric_candidates_per_frame:=300 \
  -p visual_lite.photometric_patch_radius:=2 \
  -p visual_lite.photometric_max_rms:=30.0 \
  -p visual_lite.photometric_sigma_gray:=3.0 \
  -p visual_lite.min_photometric_patches:=8 \
  -p visual_lite.photometric_max_patches_per_frame:=48 \
  -p visual_lite.map_build_point_stride:=8 \
  -p visual_lite.map_build_max_added:=80 \
  -p visual_lite.map_min_mean_gradient:=8.0 \
  -p visual_lite.repair_lidar_offset_jumps:="$REPAIR" \
  "${CAM_K_ARGS[@]}" \
  "${CAM_D_ARGS[@]}" \
  -p visual_lite.offline_bag:="$BAG" \
  -p visual_lite.offline_duration_s:="$OFFLINE_DURATION" \
  > "$OUT/node.log" 2>&1 &
NODE=$!
echo "node_pid=$NODE" >> "$OUT/run_info.txt"
RECORDER_PID=
if [[ "${RECORD_DENSE_TOPIC:-0}" == "1" ]]; then
  # The external recorder inherits the already-sourced ROS environment.
  export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  if [[ "$RECORDER_KIND" == "cpp" ]]; then
    "$RECORDER_BIN" "$OUT" > "$OUT/body_recorder.log" 2>&1 &
  else
    python3 "${RECORDER_SCRIPT:?RECORDER_SCRIPT required}" --out "$OUT" \
      > "$OUT/body_recorder.log" 2>&1 &
  fi
  RECORDER_PID=$!
  echo "body_recorder_pid=$RECORDER_PID" >> "$OUT/run_info.txt"
fi
wait "$NODE"; RC=$?
if [[ -n "$RECORDER_PID" ]]; then
  # The offline app can exit as soon as its input queue is drained while DDS
  # delivery of the final dense clouds is still in flight. Allow the recorder
  # to drain before SIGTERM; this changes only evidence capture, not the run.
  RECORDER_DRAIN_S=${RECORDER_DRAIN_S:-30}
  echo "recorder_drain_start wall=$(date -Is) seconds=$RECORDER_DRAIN_S" >> "$OUT/run_info.txt"
  sleep "$RECORDER_DRAIN_S"
  kill -TERM "$RECORDER_PID" 2>/dev/null || true
  wait "$RECORDER_PID" || true
fi
echo "node_exit=$RC" > "$OUT/exit_status.txt"
echo "end_wall=$(date -Is)" >> "$OUT/run_info.txt"
if [[ "$RC" -eq 0 && "$DURATION" == "0" ]]; then
  COLOR_PCD="$COLOR_PCD" ARM="$ARM" python3 - "$OUT" "$DATASET" <<'PY'
import json
import os
import re
import sys
from pathlib import Path
out = Path(sys.argv[1])
dataset = sys.argv[2]
text = (out / 'node.log').read_text(errors='replace')
m = re.search(r'offline feed complete imu=(\d+) lidar=(\d+) image=(\d+)', text)
rec_path = out / 'recording_complete.json'
rec = json.loads(rec_path.read_text()) if rec_path.exists() else {}
problems = []
if not m:
    problems.append('missing offline feed completion')
else:
    if dataset == 'ntu' and os.environ.get('ARM', 'photo') != 'off' \
            and int(m.group(3)) == 0:
        problems.append('zero images')
    if int(m.group(2)) == 0:
        problems.append('zero lidar messages')
if rec.get('pose_rows', 0) <= 0:
    problems.append('zero pose rows')
if rec.get('dense_points', 0) <= 0:
    problems.append('zero dense points')
if os.environ.get('COLOR_PCD', 'true').lower() == 'true' \
        and os.environ.get('ARM', 'photo') != 'off' \
        and rec.get('colored_points', 0) <= 0:
    problems.append('zero colored points')
if problems:
    (out / 'validity.json').write_text(json.dumps({
        'valid': False, 'problems': problems,
        'offline_feed': m.groups() if m else None}, indent=2) + '\n')
    print('INVALID_RUN', ', '.join(problems))
    sys.exit(4)
(out / 'validity.json').write_text(json.dumps({
    'valid': True, 'problems': [],
    'offline_feed': m.groups() if m else None,
    'pose_rows': rec.get('pose_rows'),
    'dense_points': rec.get('dense_points')}, indent=2) + '\n')
PY
  RC=$?
fi
echo "DONE $OUT rc=$RC"
exit "$RC"
