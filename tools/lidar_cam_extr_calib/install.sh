#!/usr/bin/env bash
# bag_record 一键部署
# 用法: ./install.sh [最长录制时长秒，默认 0=不限时，仅 IMU 运动后静止停止]
# 需要 sudo 权限
set -eo pipefail

DURATION="${1:-0}"
IMU_STATIC_SEC="${2:-10}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SERVICE="/etc/systemd/system/bag_record.service"
DAEMON_SERVICE="/etc/systemd/system/ros2-daemon.service"
DAEMON_FG="/usr/local/bin/ros2-daemon-fg.py"
LED_CTL_SRC="$SCRIPT_DIR/led-ctl.sh"
LED_CTL_DST="/usr/local/bin/led-ctl"
SUDOERS="/etc/sudoers.d/ztl-led"
UNIT_NAME="bag_record.service"

# 当前用户
RUN_USER="$(whoami)"
HOME_DIR="$(eval echo ~$RUN_USER)"

echo "=== 部署 bag_record 服务 ==="
echo "  用户   : $RUN_USER"
echo "  HOME   : $HOME_DIR"
if [[ "$DURATION" -gt 0 ]]; then
  echo "  时长   : 最长 ${DURATION}s"
else
  echo "  时长   : 不限时"
fi
echo "  静止停止: IMU 运动后连续静止 ${IMU_STATIC_SEC}s"
echo "  脚本目录: $SCRIPT_DIR"
echo ""

# ---- 1. led-ctl ----
echo "[1/5] 安装 led-ctl"
sudo cp "$LED_CTL_SRC" "$LED_CTL_DST"
sudo chmod 755 "$LED_CTL_DST"

# ---- 2. sudoers 免密 ----
echo "[2/5] 配置 sudoers 免密（仅 led-ctl）"
sudo bash -c "cat > $SUDOERS << EOF
${RUN_USER} ALL=(root) NOPASSWD: ${LED_CTL_DST}
EOF
chmod 440 $SUDOERS"
sudo visudo -c >/dev/null 2>&1 || { echo "visudo 校验失败"; exit 1; }
echo "  OK: $SUDOERS"

# ---- 3. 常驻 ros2-daemon ----
# 调试用：ros2 topic list/echo 秒回；同时避免 daemon 孵化在 bag_record
# 的 cgroup 里导致 systemctl stop 卡满 TimeoutStopSec
echo "[3/5] 部署常驻 ros2-daemon 服务"
sudo cp "$SCRIPT_DIR/ros2-daemon-fg.py" "$DAEMON_FG"
sudo chmod 755 "$DAEMON_FG"
cat << EOF | sudo tee "$DAEMON_SERVICE" > /dev/null
[Unit]
Description=ROS2 CLI Daemon (resident, domain 13, cyclonedds)
After=multi-user.target

[Service]
Type=simple
User=${RUN_USER}
Environment=HOME=${HOME_DIR}
Environment=ROS_DOMAIN_ID=13
Environment=RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ExecStart=/bin/bash -c "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 ${DAEMON_FG}"
Restart=on-failure
RestartSec=3
# ros2 CLI daemon 不处理 SIGTERM：不改的话每次关机/重启多等 90s
TimeoutStopSec=1
KillSignal=SIGKILL
KillMode=mixed

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now ros2-daemon.service

# ---- 4. 生成 bag_record service ----
echo "[4/5] 生成 $SERVICE"
cat << EOF | sudo tee "$SERVICE" > /dev/null
[Unit]
Description=ROS2 Bag Record Service (IMU static stop, timestamped)
# 注意：不要依赖 network-online.target —— 若系统里 networkd-wait-online
# 与 NM 并存且 networkd 无接口，会把整条启动链卡死几分钟
[Service]
Type=simple
User=${RUN_USER}
WorkingDirectory=${SCRIPT_DIR}
Environment=HOME=${HOME_DIR}
Environment=ROS_DOMAIN_ID=13
# 与手动验证的录制流程一致，允许相机 SCHED_FIFO 50；无权限时脚本会自动降级。
LimitRTPRIO=50

ExecStart=${SCRIPT_DIR}/bag_record_service.sh ${DURATION} ${IMU_STATIC_SEC}

Restart=on-failure
RestartSec=5
# 预留 recorder 优雅刷盘时间；超时会被 SIGKILL，可能导致 metadata 不完整。
TimeoutStopSec=300

StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
echo "  OK: $SERVICE"

# ---- 5. daemon-reload + enable ----
echo "[5/5] 启用开机自启"
sudo systemctl daemon-reload
sudo systemctl enable "$UNIT_NAME"

echo ""
echo "=== 部署完成 ==="
echo "  启动: sudo systemctl start bag_record.service"
echo "  状态: sudo systemctl status bag_record.service"
echo "  日志: sudo journalctl -u bag_record.service -f"
echo "  停止: sudo systemctl stop bag_record.service"
echo "  调试: ros2 topic list （走常驻 ros2-daemon，秒回）"
echo ""
echo "LED 行为: bag 真正进入 Recording 时常亮，结束恢复 heartbeat"
echo "卸载: sudo systemctl disable bag_record.service ros2-daemon.service && \\"
echo "      sudo rm $SERVICE $DAEMON_SERVICE $DAEMON_FG $LED_CTL_DST $SUDOERS"
