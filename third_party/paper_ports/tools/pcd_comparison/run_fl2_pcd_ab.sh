#!/usr/bin/env bash
set -uo pipefail

BAG=${BAG:-/home/ywj/slam_data/livo_bag/Retail_Street}
BASE=${FL2_BASE_CONFIG:-/home/ywj/git/Super-LIVO/config/retail_fl2.yaml}
CAMERA=${CAMERA:-"$BAG/camera_pinhole.yaml"}
QOS=${QOS:-/tmp/paper_ports/retail_qos.yaml}
ORIGINAL_BIN=${ORIGINAL_FL2_BIN:-/tmp/paper_ports/original_fl2_build/fastlivo_mapping}
PORT_BIN=${PORT_FL2_BIN:-/tmp/paper_ports/completion_20261209/fl2_build/fastlivo_mapping}
ORIGINAL_ROOT=${ORIGINAL_FL2_ROOT:-/tmp/paper_ports/original_fl2_src}
PORT_ROOT=${PORT_FL2_ROOT:-/home/ywj/git/Super-LIVO/third_party/paper_ports/fl2}
OUT_ROOT=${OUT_ROOT:-/tmp/paper_ports/pcd_compare/fl2_ab_$(date +%Y%m%d_%H%M%S)}
PLAY_TIMEOUT=${PLAY_TIMEOUT:-55s}
PLAY_RATE=${PLAY_RATE:-1.0}
mkdir -p "$OUT_ROOT"
echo "$OUT_ROOT" > /tmp/paper_ports/latest_fl2_pcd_ab.txt
echo "OUT_ROOT=$OUT_ROOT"

run_one() {
  local variant=$1
  local bin root_dir
  case "$variant" in
    original)
      bin=$ORIGINAL_BIN
      root_dir=$ORIGINAL_ROOT
      ;;
    port_off|port_row19|port_aug)
      bin=$PORT_BIN
      root_dir=$PORT_ROOT
      ;;
    *) echo "unknown variant $variant"; return 2 ;;
  esac

  local run="$OUT_ROOT/$variant"
  mkdir -p "$run/roslog" "$root_dir/Log/pcd"
  # There must be no stale map from an earlier invocation.
  find "$root_dir/Log/pcd" -maxdepth 1 -type f -name 'all_*points.pcd' -delete

  cat > "$run/extra.yaml" <<EOF
/**:
  ros__parameters:
    use_sim_time: true
    common: {img_en: 1, lidar_en: 1}
    time_offset: {img_time_offset: 0.1, exposure_time_init: 0.0}
    rolling_shutter: {enable: false, td_estimate_enable: false}
    camera: {undistort_en: false}
    publish: {dense_map_en: false, pub_effect_point_en: false, pub_plane_en: false}
    pcd_save:
      pcd_save_en: true
      type: 0
      interval: -1
      filter_size_pcd: 0.15
      colmap_output_en: false
    image_save: {img_save_en: false}
    evo: {pose_output_en: true}
EOF
  if [ "$variant" != original ]; then
    local aug=false rs_enable=false query_enable=false residual_enable=false
    if [ "$variant" = port_row19 ] || [ "$variant" = port_aug ]; then
      rs_enable=true
      query_enable=true
      residual_enable=true
    fi
    if [ "$variant" = port_aug ]; then
      aug=true
    fi
    cat >> "$run/extra.yaml" <<EOF
    rs_trajectory:
      enable: $rs_enable
      query_enable: $query_enable
      residual_enable: $residual_enable
      map_create_enable: false
      reference_warp_enable: false
      color_enable: false
      augmented: $aug
      readout_time_sec: 0.01
      base_row_s: 0.5
      kmax: 4
      diagnostic_enable: true
      diagnostic_dir: "$run"
EOF
  fi

  {
    echo "variant=$variant"
    echo "bag=$BAG"
    echo "play_timeout=$PLAY_TIMEOUT rate=$PLAY_RATE"
    echo "binary=$bin"
    sha256sum "$bin"
    echo "root_dir=$root_dir"
    echo "base=$BASE"
    sha256sum "$BASE"
  } > "$run/provenance.txt"

  set +u
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
  set -u
  export ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export RCUTILS_LOGGING_BUFFERED=0 ROS_LOG_DIR="$run/roslog"
  export LD_LIBRARY_PATH="$(dirname "$bin"):${LD_LIBRARY_PATH:-}"
  if [ "${RS_DEBUG_LIDAR_GAP:-0}" = 1 ]; then export RS_DEBUG_LIDAR_GAP=1; fi
  if [ "${RS_DEBUG_COVERAGE:-0}" = 1 ]; then export RS_DEBUG_COVERAGE=1; fi

  ros2 run demo_nodes_cpp parameter_blackboard --ros-args -r __node:=parameter_blackboard --params-file "$CAMERA" >"$run/blackboard.log" 2>&1 </dev/null &
  local bpid=$!
  sleep 2
  "$bin" --ros-args --params-file "$BASE" --params-file "$CAMERA" --params-file "$run/extra.yaml" >"$run/node.log" 2>&1 </dev/null &
  local npid=$!
  sleep 8
  if ! kill -0 "$npid" 2>/dev/null; then
    echo "$variant NODE_STARTUP_FAILED"
    wait "$npid" || true
    kill -TERM "$bpid" 2>/dev/null || true
    return 3
  fi

  timeout --signal=INT "$PLAY_TIMEOUT" ros2 bag play "$BAG" --clock --rate "$PLAY_RATE" \
    --qos-profile-overrides-path "$QOS" --topics /livox/lidar /livox/imu /left_camera/image \
    --disable-keyboard-controls >"$run/play.log" 2>&1 </dev/null
  local brc=$?
  if [ -f "$root_dir/Log/pcd/lidar_poses.txt" ]; then
    cp "$root_dir/Log/pcd/lidar_poses.txt" "$run/lidar_poses.txt"
  fi
  if [ -f "$root_dir/Log/result/${SEQ_NAME:-Retail_Street}.txt" ]; then
    cp "$root_dir/Log/result/${SEQ_NAME:-Retail_Street}.txt" "$run/evo_poses.txt"
  fi
  # A finished rosbag play process only means messages were published.  Wait
  # until mapping diagnostics stop advancing so queued frames are not cut off.
  local last_progress=-1 stable_rounds=0 current_progress=0 i
  for i in $(seq 1 "${DRAIN_POLLS:-120}"); do
    if ! kill -0 "$npid" 2>/dev/null; then break; fi
    current_progress=$(cat "$run"/fl2_rs_frame_*.csv 2>/dev/null | wc -l)
    if [ "${current_progress:-0}" -gt 0 ]; then
      current_progress=$((current_progress - 1))
    fi
    if [ "$current_progress" = "$last_progress" ]; then
      stable_rounds=$((stable_rounds + 1))
    else
      stable_rounds=0
      last_progress=$current_progress
    fi
    if [ "$stable_rounds" -ge "${DRAIN_STABLE_ROUNDS:-3}" ]; then break; fi
    sleep "${DRAIN_INTERVAL:-5}"
  done
  echo "$variant drain_progress=${current_progress:-0} stable_rounds=$stable_rounds"
  kill -INT "$npid" 2>/dev/null || true
  local i
  for i in $(seq 1 45); do kill -0 "$npid" 2>/dev/null || break; sleep 1; done
  if kill -0 "$npid" 2>/dev/null; then kill -TERM "$npid" 2>/dev/null || true; sleep 5; fi
  if kill -0 "$npid" 2>/dev/null; then kill -KILL "$npid" 2>/dev/null || true; fi
  local nrc=0
  wait "$npid" 2>/dev/null; nrc=$?
  kill -TERM "$bpid" 2>/dev/null || true
  wait "$bpid" 2>/dev/null || true

  local pcd_count=0
  for f in "$root_dir"/Log/pcd/all_*points.pcd; do
    [ -f "$f" ] || continue
    mv "$f" "$run/"
    pcd_count=$((pcd_count + 1))
  done
  [ -f "$root_dir/Log/pcd/lidar_poses.txt" ] && \
    cp "$root_dir/Log/pcd/lidar_poses.txt" "$run/lidar_poses.txt"
  [ -f "$root_dir/Log/result/${SEQ_NAME:-Retail_Street}.txt" ] && \
    cp "$root_dir/Log/result/${SEQ_NAME:-Retail_Street}.txt" "$run/evo_poses.txt"
  {
    echo "play_rc=$brc"
    echo "node_rc=$nrc"
    echo "pcd_files=$pcd_count"
    echo "end_time=$(date -Is)"
  } > "$run/run_result.txt"

  # Never label a port map "augmented" just because the YAML requested it.
  # The original binary has no RS diagnostics stream.
  if [ "$variant" != original ]; then
    local activation_args=(--run "$run")
    if [ "$variant" = port_aug ]; then
      activation_args+=(--require-active)
    elif [ "$variant" = port_off ] || [ "$variant" = port_row19 ]; then
      activation_args+=(--require-inactive)
    fi
    if ! python3 "$(dirname "$0")/check_fl2_activation.py" "${activation_args[@]}" \
        > "$run/activation_check.json"; then
      echo "$variant ACTIVATION_CHECK_FAILED run=$run"
      return 4
    fi
  fi
  echo "$variant DONE play_rc=$brc node_rc=$nrc pcd=$pcd_count run=$run"
}

for variant in "$@"; do
  run_one "$variant" || exit $?
done
