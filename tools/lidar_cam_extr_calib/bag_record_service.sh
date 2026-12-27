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
# 0 = 不限制录制时长，仅由 IMU 运动后连续静止停止（或手动停止）
DURATION="${1:-0}"
# IMU 运动后连续静止达到该秒数自动停止录制（0 = 关闭，只按最长时长停止）
IMU_STATIC_SEC="${2:-10}"
REC_LOG="${LOG_DIR}/record_${NAME}.log"

# LED 状态反馈：heartbeat=未录制/等待，常亮=正在录制
led_set() {
  if ! sudo -n /usr/local/bin/led-ctl work "$1" 2>/dev/null; then
    echo "  [LED] 警告: 设置 work $1 失败（检查 /etc/sudoers.d/ztl-led）"
  fi
}

# 防并发：同一时间只允许一个录制实例
exec 9>"${LOG_DIR}/.bag_record.lock"
if ! flock -n 9; then
  echo "[错误] 已有 bag_record 实例在运行（service 或手动），退出"
  exit 1
fi

# 清理：杀 watchdog + 恢复 LED
cleanup_led() {
  [[ -n "${WATCHDOG_PID:-}" ]] && kill "$WATCHDOG_PID" 2>/dev/null || true
  led_set heartbeat
}
trap cleanup_led EXIT INT TERM

if [[ "$DURATION" -gt 0 ]]; then
  DURATION_DESC="最长${DURATION}s"
else
  DURATION_DESC="不限时"
fi

echo "=================================================="
echo "  bag_record 启动 $(date +%Y-%m-%d_%H-%M-%S)  dir=$NAME  ${DURATION_DESC} / IMU运动后静止${IMU_STATIC_SEC}s停止"
echo "=================================================="

# ---- 复位 LED：清除上次异常退出残留的常亮 ----
led_set heartbeat

# ---- watchdog：等 ros2 bag 真正进入 Recording 才亮灯 ----
(
  for _ in $(seq 1 120); do
    if grep -q "Recording\.\.\." "$REC_LOG" 2>/dev/null; then
      led_set on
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
"$RECORD_SCRIPT" "$NAME" -d "$DURATION" --imu-static "$IMU_STATIC_SEC"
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
