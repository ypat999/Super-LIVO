#!/usr/bin/env bash
# Bounded, isolated Super-LIO bag smoke run. This is not an accuracy benchmark.
set -o pipefail
MODE=${1:-base}
BAG=${BAG:-/home/ywj/slam_data/lio_bag/livox_record_drone_1f}
PLAY_SECONDS=${PLAY_SECONDS:-25}
RATE=${RATE:-2.0}
EPS=${EPS:-20.0}
EPS_YAML=$EPS
if [[ "$EPS_YAML" != *.* ]]; then EPS_YAML="${EPS_YAML}.0"; fi
RUN=${RUN:-/tmp/paper_ports/runs/lio_${MODE}_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$RUN"
set +u
source /opt/ros/humble/setup.bash
source /home/ywj/git/xtd2_ws/install/setup.bash
source /tmp/paper_ports/superlio/install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-73}
export RCUTILS_LOGGING_BUFFERED=0
EXTRA="$RUN/extra.yaml"
cat > "$EXTRA" <<EOF
/**:
  ros__parameters:
    lio.map.save_map: false
    lio.publish.imu_odom_hz: 0
    lio.publish.cloud_body: false
    lio.publish.cloud_world: false
    lio.publish.cloud_body_dense: false
    paper.debug_dir: "$RUN"
    paper.dalio.batch_diagnostic_en: true
    paper.dalio.shadow_en: ${SHADOW:-true}
    paper.dalio.batch_en: false
    paper.dalio.suppression_en: false
    paper.dalio.epsilon_d: ${EPS_YAML}
    paper.map_diag_en: true
    paper.multimap.en: false
EOF
case "$MODE" in
  base) ;;
  batch) sed -i 's/paper.dalio.batch_en: false/paper.dalio.batch_en: true/' "$EXTRA" ;;
  suppress) sed -i 's/paper.dalio.suppression_en: false/paper.dalio.suppression_en: true/' "$EXTRA" ;;
  multimap) sed -i 's/paper.multimap.en: false/paper.multimap.en: true/' "$EXTRA" ;;
  *) echo "Usage: $0 {base|batch|suppress|multimap}"; exit 2 ;;
esac
{
  echo "project=superlio"
  echo "mode=$MODE"
  echo "bag=$BAG"
  echo "play_seconds=$PLAY_SECONDS rate=$RATE epsilon=$EPS"
  echo "source_head=$(cat /home/ywj/git/Super-LIVO/third_party/paper_ports/_meta/superlio_port_head.txt 2>/dev/null || echo unknown)"
  echo "snapshot_head=$(git -C /home/ywj/git/Super-LIVO rev-parse HEAD 2>/dev/null || echo unknown)"
  sha256sum /tmp/paper_ports/superlio/install/super_lio/lib/super_lio/super_lio_node 2>/dev/null || true
} > "$RUN/provenance.txt"
ros2 launch super_lio paper_replay.py debug_dir:="$RUN" extra_config:="$EXTRA" > "$RUN/node.log" 2>&1 &
NPID=$!
sleep 3
timeout --signal=INT "${PLAY_SECONDS}s" ros2 bag play "$BAG" --clock --rate "$RATE" > "$RUN/play.log" 2>&1 &
BPID=$!
wait "$BPID"; BRC=$?
sleep 3
kill -INT "$NPID" 2>/dev/null || true
for _ in $(seq 1 20); do kill -0 "$NPID" 2>/dev/null || break; sleep 1; done
if kill -0 "$NPID" 2>/dev/null; then kill -TERM "$NPID" 2>/dev/null || true; fi
wait "$NPID"; NRC=$?
printf 'bag_rc=%s\nnode_rc=%s\n' "$BRC" "$NRC" > "$RUN/run_result.txt"
echo "RUN=$RUN BAG_RC=$BRC NODE_RC=$NRC"
wc -l "$RUN"/*.csv 2>/dev/null || true
if grep -q 'process has died\|Segmentation\|Assertion\|FATAL' "$RUN/node.log"; then
  echo "NODE_ERROR_SIGNATURE_PRESENT; inspect $RUN/node.log"
fi
