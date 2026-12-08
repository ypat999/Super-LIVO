#!/usr/bin/env bash
# bag_record 一键部署
# 用法: ./install.sh [录制时长秒，默认 120]
# 需要 sudo 权限
set -eo pipefail

DURATION="${1:-120}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SERVICE="/etc/systemd/system/bag_record.service"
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
echo "  时长   : ${DURATION}s"
echo "  脚本目录: $SCRIPT_DIR"
echo ""

# ---- 1. led-ctl ----
echo "[1/4] 安装 led-ctl"
sudo cp "$LED_CTL_SRC" "$LED_CTL_DST"
sudo chmod 755 "$LED_CTL_DST"

# ---- 2. sudoers 免密 ----
echo "[2/4] 配置 sudoers 免密（仅 led-ctl）"
sudo bash -c "cat > $SUDOERS << EOF
${RUN_USER} ALL=(root) NOPASSWD: ${LED_CTL_DST}
EOF
chmod 440 $SUDOERS"
sudo visudo -c >/dev/null 2>&1 || { echo "visudo 校验失败"; exit 1; }
echo "  OK: $SUDOERS"

# ---- 3. 生成 service ----
echo "[3/4] 生成 $SERVICE"
cat << EOF | sudo tee "$SERVICE" > /dev/null
[Unit]
Description=ROS2 Bag Record Service (${DURATION}s, timestamped)
# 注意：不要依赖 network-online.target —— 若系统里 networkd-wait-online
# 与 NM 并存且 networkd 无接口，会把整条启动链卡死几分钟
[Service]
Type=simple
User=${RUN_USER}
WorkingDirectory=${SCRIPT_DIR}
Environment=HOME=${HOME_DIR}
Environment=ROS_DOMAIN_ID=13

ExecStart=${SCRIPT_DIR}/bag_record_service.sh ${DURATION}

Restart=on-failure
RestartSec=5
# record_flow 优雅收尾（刷5GB缓存）最长需240s，默认90s会被SIGKILL导致metadata丢失
TimeoutStopSec=300

StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
echo "  OK: $SERVICE"

# ---- 4. daemon-reload + enable ----
echo "[4/4] 启用开机自启"
sudo systemctl daemon-reload
sudo systemctl enable "$UNIT_NAME"

echo ""
echo "=== 部署完成 ==="
echo "  启动: sudo systemctl start bag_record.service"
echo "  状态: sudo systemctl status bag_record.service"
echo "  日志: sudo journalctl -u bag_record.service -f"
echo "  停止: sudo systemctl stop bag_record.service"
echo ""
echo "LED 行为: bag 真正进入 Recording 时常亮，结束恢复 heartbeat"
echo "卸载: sudo systemctl disable bag_record.service && sudo rm $SERVICE $LED_CTL_DST $SUDOERS"
