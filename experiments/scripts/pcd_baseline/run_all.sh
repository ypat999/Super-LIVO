#!/bin/bash
# Run all (or selected) bags sequentially through run_bag.sh, skipping bags whose
# three final colored PCDs + stats already exist and are ok.
#
# Usage: run_all.sh [bag_key ...]        (FORCE=1 to rerun completed bags)
SCRIPTS=/home/ywj/git/Super-LIVO/experiments/scripts/pcd_baseline
PCD_ROOT=/home/ywj/slam_data/pcd
LOG=/home/ywj/slam_data/pcd_prep/run_all.log
mkdir -p "$PCD_ROOT"

if [ "$#" -gt 0 ]; then
  KEYS=("$@")
else
  mapfile -t KEYS < <(python3 - "$SCRIPTS/configs/manifest.json" <<'PY'
import json, sys
order = ["all_ros2", "4f_office", "banner4", "room", "car", "Bright_Screen_Wall",
         "Retail_Street", "4f_broad", "r3live_degenerate_seq_00", "ntu_eee_01",
         "ntu_eee_03", "r3live_hku_campus_seq_03", "rtk_construction_seq2"]
m = json.load(open(sys.argv[1]))
keys = [b["key"] for b in m]
for k in order:
    if k in keys:
        print(k)
for k in keys:
    if k not in order:
        print(k)
PY
)
fi

arm_done() {
  local key=$1 arm=$2
  [ -f "$PCD_ROOT/$key/$arm/${key}_${arm}_colored.pcd" ] || return 1
  [ -f "$PCD_ROOT/$key/$arm/${key}_${arm}_stats.json" ] || return 1
  python3 -c "import json,sys; sys.exit(0 if json.load(open(sys.argv[1])).get('ok') else 1)" "$PCD_ROOT/$key/$arm/${key}_${arm}_stats.json"
}

declare -A RESULT
for k in "${KEYS[@]}"; do
  if [ "${FORCE:-0}" != "1" ] && arm_done "$k" a && arm_done "$k" b && arm_done "$k" fl2; then
    echo "[$(date '+%F %T')] SKIP $k (all arms already ok)" | tee -a "$LOG"
    RESULT[$k]=SKIP
    continue
  fi
  echo "[$(date '+%F %T')] ===== START $k =====" | tee -a "$LOG"
  bash "$SCRIPTS/run_bag.sh" "$k" >> "$LOG" 2>&1
  rc=$?
  echo "[$(date '+%F %T')] ===== END $k rc=$rc =====" | tee -a "$LOG"
  RESULT[$k]=rc$rc
done

echo "================ SUMMARY ================" | tee -a "$LOG"
for k in "${KEYS[@]}"; do
  printf '%-32s %s\n' "$k" "${RESULT[$k]}" | tee -a "$LOG"
done
echo "run_all.log: $LOG"
exit 0
