#!/usr/bin/env bash
# bag_record 服务包装脚本
# 1) flock 防止并发实例（手动跑 + service 跑会互相 pkill 对方的 recorder）
# 2) 启动时先复位 LED 为 heartbeat（清除上次被 SIGKILL 留下的常亮残留）
# 3) 后台 watchdog 等 ros2 bag 真正进入 Recording 才亮 work LED
# 4) 结束后恢复 heartbeat
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
RECORD_SCRIPT="${SCRIPT_DIR}/record_flow.sh"
LOG_DIR="${SCRIPT_DIR}/FAST-Calib/output/logs"
mkdir -p "$LOG_DIR"

NAME="$(date +%Y%m%d_%H%M%S)"
DURATION="${1:-120}"
REC_LOG="${LOG_DIR}/record_${NAME}.log"

# 防并发：同一时间只允许一个录制实例
exec 9>"${LOG_DIR}/.bag_record.lock"
if ! flock -n 9; then
  echo "[错误] 已有 bag_record 实例在运行（service 或手动），退出"
  exit 1
fi

# 清理：杀 watchdog + 恢复 LED
cleanup_led() {
  [[ -n "${WATCHDOG_PID:-}" ]] && kill "$WATCHDOG_PID" 2>/dev/null || true
  sudo /usr/local/bin/led-ctl work heartbeat 2>/dev/null || true
}
trap cleanup_led EXIT INT TERM

echo "=================================================="
echo "  bag_record 启动 $(date +%Y-%m-%d_%H-%M-%S)  dir=$NAME  ${DURATION}s"
echo "=================================================="

# ---- 复位 LED：清除上次异常退出残留的常亮 ----
sudo /usr/local/bin/led-ctl work heartbeat 2>/dev/null || true

# ---- watchdog：等 ros2 bag 真正进入 Recording 才亮灯 ----
(
  for _ in $(seq 1 120); do
    if grep -q "Recording\.\.\." "$REC_LOG" 2>/dev/null; then
      sudo /usr/local/bin/led-ctl work on 2>/dev/null || true
      echo "  [LED] work ON — bag 已开始 Recording"
      exit 0
    fi
    sleep 1
  done
  echo "  [LED] watchdog 超时（120s 内未进入 Recording），放弃亮灯"
) &
WATCHDOG_PID=$!

# ---- 执行录制 ----
set +e
"$RECORD_SCRIPT" "$NAME" -d "$DURATION"
REC_EXIT=$?
# 130 = Ctrl+C / systemctl stop 有意中断，不算失败
[[ "$REC_EXIT" == "130" || "$REC_EXIT" == "143" ]] && REC_EXIT=0
set -e

cleanup_led

if [[ $REC_EXIT -eq 0 ]]; then
  echo "  [LED] work → heartbeat（录制完成 exit=0）"
else
  echo "  [LED] work → heartbeat（失败 exit=$REC_EXIT）"
fi

exit $REC_EXIT
