#!/usr/bin/env bash
set -uo pipefail
RUNNER=/home/ywj/slam_data/output/b_lite_20261214/run_full_validation.sh
OUTROOT=/home/ywj/slam_data/output/b_lite_20261214/full_validation_20261215/runs
LOGROOT=/home/ywj/slam_data/output/b_lite_20261214/full_validation_20261215/logs
mkdir -p "$OUTROOT" "$LOGROOT"
SUMMARY=$LOGROOT/matrix_driver_status.tsv
echo -e "$(date -Is)\tQUEUE_RESUMED_EXCLUDING_EXISTING_VALID_RUNS" >> "$SUMMARY"
for dataset in bright retail ntu; do
  repeats=2
  [[ "$dataset" == ntu ]] && repeats=1
  for arm in off geometry photo; do
    for repeat in $(seq 1 "$repeats"); do
      tag="${dataset}_${arm}"
      out="$OUTROOT/${tag}_r${repeat}"
      if [[ -f "$out/validity.json" ]] && python3 -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1])).get("valid") else 1)' "$out/validity.json"; then
        echo -e "$(date -Is)\tSKIP_EXISTING_VALID\t$tag\t$repeat" >> "$SUMMARY"
        continue
      fi
      echo -e "$(date -Is)\tSTART\t$tag\t$repeat" >> "$SUMMARY"
      DATASET="$dataset" ARM="$arm" REPEAT="$repeat" TAG="$tag" \
        OUTROOT="$OUTROOT" DURATION=0 COLOR_PCD=true EXPORT_INFO=true \
        bash "$RUNNER" > "$LOGROOT/${tag}_r${repeat}.driver.log" 2>&1
      rc=$?
      echo -e "$(date -Is)\tEND\t$tag\t$repeat\trc=$rc" >> "$SUMMARY"
      if [[ $rc -ne 0 ]]; then
        echo -e "$(date -Is)\tQUEUE_STOPPED_AFTER_INVALID_OR_FAILED_RUN\t$tag\t$repeat" >> "$SUMMARY"
        exit "$rc"
      fi
    done
  done
done
echo -e "$(date -Is)\tALL_QUEUE_FINISHED" >> "$SUMMARY"
