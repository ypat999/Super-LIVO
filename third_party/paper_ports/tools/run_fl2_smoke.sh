#!/usr/bin/env bash
# Bounded FL2 paper-port smoke run. This is not an accuracy benchmark.
# The direct binary invocation requires camera_hik_pinhole.yaml explicitly;
# relying on a parameter blackboard alone is not sufficient.
set -o pipefail
MODE=${1:-base}
BAG=${BAG:-/home/ywj/slam_data/livo_bag/banner4_one_ros2}
PLAY_SECONDS=${PLAY_SECONDS:-35}
RATE=${RATE:-1.0}
READOUT=${READOUT:-0.01}
RUN=${RUN:-/tmp/paper_ports/runs/fl2_${MODE}_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$RUN"
PAPER_PORTS=/home/ywj/git/Super-LIVO/third_party/paper_ports
FL2="$PAPER_PORTS/fl2"
set +u
source /opt/ros/humble/setup.bash
source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-74}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="/home/ywj/git/Super-LIVO/build/paper_ports_fl2/port_build:/home/ywj/git/Super-LIVO/build/paper_ports_fl2/port_build/vikit_common:/home/ywj/git/Super-LIVO/build/paper_ports_fl2/port_build/vikit_ros:${LD_LIBRARY_PATH:-}"
PARAMS="$RUN/extra.yaml"
cat > "$PARAMS" <<EOF
/**:
  ros__parameters:
    time_offset.img_time_offset: ${IMG_TIME_OFFSET:--205899321.184253}
    pcd_save.pcd_save_en: false
    publish.dense_map_en: false
    evo.pose_output_en: false
    rs_trajectory.diagnostic_dir: "$RUN"
EOF
case "$MODE" in
  base) ;;
  row) cat >> "$PARAMS" <<EOF
    rs_trajectory.enable: true
    rs_trajectory.query_enable: true
    rs_trajectory.residual_enable: true
    rs_trajectory.map_create_enable: true
    rs_trajectory.reference_warp_enable: false
    rs_trajectory.color_enable: false
    rs_trajectory.augmented: false
    rs_trajectory.readout_time_sec: ${READOUT}
    rs_trajectory.diagnostic_enable: true
EOF
    ;;
  map) cat >> "$PARAMS" <<EOF
    rs_trajectory.enable: true
    rs_trajectory.query_enable: true
    rs_trajectory.residual_enable: false
    rs_trajectory.map_create_enable: true
    rs_trajectory.reference_warp_enable: true
    rs_trajectory.color_enable: false
    rs_trajectory.augmented: false
    rs_trajectory.readout_time_sec: ${READOUT}
    rs_trajectory.diagnostic_enable: true
EOF
    ;;
  augmented) cat >> "$PARAMS" <<EOF
    rs_trajectory.enable: true
    rs_trajectory.query_enable: true
    rs_trajectory.residual_enable: true
    rs_trajectory.map_create_enable: true
    rs_trajectory.reference_warp_enable: false
    rs_trajectory.color_enable: false
    rs_trajectory.augmented: true
    rs_trajectory.readout_time_sec: ${READOUT}
    rs_trajectory.diagnostic_enable: true
EOF
    ;;
  *) echo "Usage: $0 {base|row|map|augmented}"; exit 2 ;;
esac
{
  echo "project=fl2"
  echo "mode=$MODE"
  echo "bag=$BAG"
  echo "play_seconds=$PLAY_SECONDS rate=$RATE readout=$READOUT"
  echo "source_head=$(cat "$PAPER_PORTS/_meta/fl2_port_head.txt" 2>/dev/null || echo unknown)"
  echo "snapshot_head=$(git -C /home/ywj/git/Super-LIVO rev-parse HEAD 2>/dev/null || echo unknown)"
  sha256sum "/home/ywj/git/Super-LIVO/build/paper_ports_fl2/port_build/fastlivo_mapping" 2>/dev/null || true
} > "$RUN/provenance.txt"
ros2 run demo_nodes_cpp parameter_blackboard --ros-args -r __node:=parameter_blackboard --params-file "$FL2/config/camera_hik_pinhole.yaml" > "$RUN/blackboard.log" 2>&1 &
BB=$!
sleep 2
"/home/ywj/git/Super-LIVO/build/paper_ports_fl2/port_build/fastlivo_mapping" --ros-args \
  --params-file "$FL2/config/fastlivo2_mid360_hik.yaml" \
  --params-file "$FL2/config/camera_hik_pinhole.yaml" \
  --params-file "$PARAMS" > "$RUN/node.log" 2>&1 &
NPID=$!
sleep 8
timeout --signal=INT "${PLAY_SECONDS}s" ros2 bag play "$BAG" --clock --rate "$RATE" \
  --topics /livox/lidar /livox/imu /left_camera/image --disable-keyboard-controls \
  > "$RUN/play.log" 2>&1
BRC=$?
sleep 3
kill -INT "$NPID" 2>/dev/null || true
for _ in $(seq 1 20); do kill -0 "$NPID" 2>/dev/null || break; sleep 1; done
if kill -0 "$NPID" 2>/dev/null; then kill -TERM "$NPID" 2>/dev/null || true; fi
kill -TERM "$BB" 2>/dev/null || true
wait "$NPID"; NRC=$?
printf 'bag_rc=%s\nnode_rc=%s\n' "$BRC" "$NRC" > "$RUN/run_result.txt"
echo "RUN=$RUN BAG_RC=$BRC NODE_RC=$NRC"
wc -l "$RUN"/fl2_rs_frame_*.csv 2>/dev/null || true
if grep -q 'process has died\|Segmentation\|Assertion\|FATAL\|terminate called' "$RUN/node.log"; then
  echo "NODE_ERROR_SIGNATURE_PRESENT; inspect $RUN/node.log"
fi
grep -E '\[rs_trajectory\]|process has died|FATAL|Segmentation|terminate' "$RUN/node.log" | tail -12 || true
