#!/usr/bin/env bash
# bag_record 服务包装脚本
# 1) 后台 watch record log，等 ros2 bag 真正进入 Recording 才亮 work LED
# 2) 结束后恢复 heartbeat
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
RECORD_SCRIPT="${SCRIPT_DIR}/record_flow.sh"
LOG_DIR="${SCRIPT_DIR}/FAST-Calib/output/logs"
mkdir -p "$LOG_DIR"

NAME="$(date +%Y%m%d_%H%M%S)"
DURATION="${1:-120}"       # 可从命令行传入，默认 120s
REC_LOG="${LOG_DIR}/record_${NAME}.log"

# cleanup: 杀 watchdog + 恢复 LED
cleanup_led() {
  [[ -n "${WATCHDOG_PID:-}" ]] && kill "$WATCHDOG_PID" 2>/dev/null || true
  sudo /usr/local/bin/led-ctl work heartbeat 2>/dev/null || true
}
trap cleanup_led EXIT INT TERM

echo "=================================================="
echo "  bag_record 启动 $(date +%Y-%m-%d_%H-%M-%S)  dir=$NAME  ${DURATION}s"
echo "=================================================="

# ---- watchdog: 等 ros2 bag 真正进入 Recording 才亮灯 ----
# record_flow.sh 会把 ros2 bag record 的输出写到 $REC_LOG
# 一旦 grep 到 "Recording..." 说明 mcap 已经开始写文件了
(
  for _ in $(seq 1 120); do
    if grep -q "Recording\.\.\." "$REC_LOG" 2>/dev/null; then
      sudo /usr/local/bin/led-ctl work on 2>/dev/null || true
      echo "  [LED] work ON — bag 已开始 Recording"
      exit 0
    fi
    # record_flow.sh 在启动话题阶段就失败的话，REC_LOG 可能没生成
    # 此时主进程会提前退出，watchdog 被 trap 干掉
    sleep 1
  done
  echo "  [LED] watchdog 超时（120s 内未进入 Recording），放弃亮灯"
) &
WATCHDOG_PID=$!

# ---- 执行录制 ----
set +e
"$RECORD_SCRIPT" "$NAME" -d "$DURATION"
REC_EXIT=$?
set -e

cleanup_led

if [[ $REC_EXIT -eq 0 ]]; then
  echo "  [LED] work → heartbeat（录制完成 exit=0）"
else
  echo "  [LED] work → heartbeat（失败 exit=$REC_EXIT）"
fi

exit $REC_EXIT
