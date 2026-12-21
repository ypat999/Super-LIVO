#!/usr/bin/env bash
set -uo pipefail

BAG=${BAG:-/home/ywj/slam_data/lio_bag/home/build_map_record_home_3}
BASE=${SUPERLIO_BASE_CONFIG:-/home/ywj/git/Super-LIVO/third_party/Super-LIO/src/super_lio/config/livox_360_drone.yaml}
RECORDER=${ODOM_RECORDER:-/home/ywj/git/Super-LIVO/third_party/Super-LIO/exp/odom_recorder.py}
ORIGINAL_PREFIX=${ORIGINAL_SUPERLIO_PREFIX:-/tmp/paper_ports/original_superlio}
PORT_PREFIX=${PORT_SUPERLIO_PREFIX:-/tmp/paper_ports/superlio}
OUT_ROOT=${OUT_ROOT:-/tmp/paper_ports/pcd_compare/superlio_ab_$(date +%Y%m%d_%H%M%S)}
PLAY_TIMEOUT=${PLAY_TIMEOUT:-50s}
PLAY_RATE=${PLAY_RATE:-1.0}
mkdir -p "$OUT_ROOT"
echo "$OUT_ROOT" > /tmp/paper_ports/latest_superlio_pcd_ab.txt
echo "OUT_ROOT=$OUT_ROOT"

run_one() {
  local variant=$1 prefix
  case "$variant" in
    original) prefix=$ORIGINAL_PREFIX ;;
    port) prefix=$PORT_PREFIX ;;
    *) echo "unknown variant $variant"; return 2 ;;
  esac
  local node="$prefix/install/super_lio/lib/super_lio/super_lio_node"
  local run="$OUT_ROOT/$variant"
  mkdir -p "$run/roslog"

  cat > "$run/extra.yaml" <<EOF
/**:
  ros__parameters:
    use_sim_time: true
    lio.map.save_map: true
    lio.map.save_map_dir: "$run"
    lio.map.map_name: "map.pcd"
    lio.map.ds_size: 0.25
    lio.map.save_interval: 50
    lio.map.pcd_prefix: ""
    lio.publish.imu_odom_hz: 0
    lio.publish.cloud_body: false
    lio.publish.cloud_world: false
    lio.publish.cloud_body_dense: false
    lio.debug.level: 1
EOF
  local params=( "$BASE" "$run/extra.yaml" )
  if [ "$variant" = port ]; then
    cat > "$run/paper.yaml" <<EOF
/**:
  ros__parameters:
    paper:
      debug_dir: "$run"
      dalio:
        batch_diagnostic_en: false
        shadow_en: false
        batch_en: false
        suppression_en: false
      map_diag_en: false
      multimap:
        en: false
EOF
    params+=( "$run/paper.yaml" )
  fi

  {
    echo "variant=$variant"
    echo "bag=$BAG"
    echo "play_timeout=$PLAY_TIMEOUT rate=$PLAY_RATE"
    echo "binary=$node"
    sha256sum "$node"
    echo "base=$BASE"
    sha256sum "$BASE"
  } > "$run/provenance.txt"

  set +u
  source /opt/ros/humble/setup.bash
  source /home/ywj/git/xtd2_ws/install/setup.bash
  source "$prefix/install/setup.bash"
  set -u
  export ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export RCUTILS_LOGGING_BUFFERED=0 ROS_LOG_DIR="$run/roslog"

  local ros_params=() pf
  for pf in "${params[@]}"; do ros_params+=(--params-file "$pf"); done
  "$node" --ros-args "${ros_params[@]}" > "$run/node.log" 2>&1 </dev/null &
  local npid=$!
  sleep 8
  if ! kill -0 "$npid" 2>/dev/null; then
    echo "$variant NODE_STARTUP_FAILED"
    wait "$npid" || true
    return 3
  fi
  python3 "$RECORDER" --topic /lio/odom --out "$run/odom.csv" \
    > "$run/recorder.log" 2>&1 </dev/null &
  local rpid=$!
  sleep 2

  timeout --signal=INT "$PLAY_TIMEOUT" ros2 bag play "$BAG" --clock --rate "$PLAY_RATE" \
    --topics /livox/lidar /livox/imu --disable-keyboard-controls \
    > "$run/play.log" 2>&1 </dev/null
  local brc=$?
  sleep 3

  # Pause processing, flush the final cache, merge fragments and voxel-filter map.pcd.
  timeout 240 ros2 service call /map_save std_srvs/srv/Trigger {} \
    > "$run/map_save_service.log" 2>&1 </dev/null
  local src=$?
  sleep 3
  kill -INT "$npid" 2>/dev/null || true
  local i
  for i in $(seq 1 40); do kill -0 "$npid" 2>/dev/null || break; sleep 1; done
  if kill -0 "$npid" 2>/dev/null; then kill -TERM "$npid" 2>/dev/null || true; sleep 5; fi
  if kill -0 "$npid" 2>/dev/null; then kill -KILL "$npid" 2>/dev/null || true; fi
  local nrc=0
  wait "$npid" 2>/dev/null; nrc=$?
  # The recorder is a ROS subscriber and does not reliably exit on SIGTERM
  # after the graph disappears.  Bound graceful shutdown, then kill only this
  # run's recorder PID so the orchestration cannot hang indefinitely.
  kill -TERM "$rpid" 2>/dev/null || true
  local ri
  for ri in $(seq 1 5); do kill -0 "$rpid" 2>/dev/null || break; sleep 1; done
  if kill -0 "$rpid" 2>/dev/null; then kill -KILL "$rpid" 2>/dev/null || true; fi
  wait "$rpid" 2>/dev/null || true

  local pcd_count=0
  [ -f "$run/map.pcd" ] && pcd_count=1
  {
    echo "play_rc=$brc"
    echo "map_save_service_rc=$src"
    echo "node_rc=$nrc"
    echo "final_map_exists=$pcd_count"
    echo "end_time=$(date -Is)"
  } > "$run/run_result.txt"
  echo "$variant DONE play_rc=$brc save_rc=$src node_rc=$nrc map=$pcd_count run=$run"
}

for variant in "$@"; do
  run_one "$variant" || exit $?
done
