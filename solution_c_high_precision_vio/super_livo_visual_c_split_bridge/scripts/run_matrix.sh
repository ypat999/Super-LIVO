#!/usr/bin/env bash
# Sequential four-group matrix with distinct ROS domains and output folders.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_ROOT=${OUT_ROOT:-/tmp/c_split_matrix_$(date +%m%d_%H%M%S)}
BASE_DOMAIN=${BASE_DOMAIN:-130}
export OUT_ROOT
mkdir -p "$OUT_ROOT"
# Do not use GROUPS: Bash maintains it as the numeric supplementary-group
# array and an environment value does not reliably override it.
groups=${MATRIX_GROUPS:-"fl2_vio fl2_c super_vio super_c"}
python3 - "$BASE_DOMAIN" "$groups" <<'PY'
import sys
base, groups = int(sys.argv[1]), sys.argv[2].split()
valid = {"fl2_vio", "fl2_c", "super_vio", "super_c"}
if not groups or any(g not in valid for g in groups):
    raise SystemExit(f"invalid MATRIX_GROUPS={groups}; choose from {sorted(valid)}")
domains = [base + i for i in range(1, len(groups) + 1)]
if len(set(domains)) != len(domains):
    raise SystemExit("duplicate ROS_DOMAIN_ID")
if domains[-1] > 200:
    raise SystemExit("BASE_DOMAIN is too high for FastDDS port calculation; use <=190")
print("matrix groups:", " ".join(groups))
print("matrix domains:", " ".join(map(str, domains)))
PY
if [ "${DRY_RUN:-0}" = "1" ]; then
  i=0
  for group in $groups; do
    i=$((i + 1))
    echo "=== DRY $group domain=$((BASE_DOMAIN + i)) ==="
    OUT="$OUT_ROOT/$group" ROS_DOMAIN_ID=$((BASE_DOMAIN + i)) \
      DRY_RUN=1 bash "$HERE/run_group.sh" "$group"
  done
  exit 0
fi

i=0
for group in $groups; do
  i=$((i + 1))
  echo "=== $group domain=$((BASE_DOMAIN + i)) out=$OUT_ROOT/$group ==="
  set +e
  OUT="$OUT_ROOT/$group" ROS_DOMAIN_ID=$((BASE_DOMAIN + i)) \
    bash "$HERE/run_group.sh" "$group"
  rc=$?
  set -e
  echo "$group rc=$rc" | tee -a "$OUT_ROOT/matrix_status.txt"
done
python3 "$HERE/summarize_matrix.py" "$OUT_ROOT"
