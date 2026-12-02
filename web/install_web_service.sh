#!/bin/bash
# 安装/卸载 Super-LIVO Web 系统服务（开机自启、崩溃自拉起）。
#   sudo bash install_web_service.sh            # 安装并立即启动
#   sudo bash install_web_service.sh uninstall  # 停止并卸载
# 服务同时拉起 rosbridge_websocket(9090) 与 serve_web.py(8084)，
# ego 页面的方案 A/B 启停按钮依赖后者，安装一次即可长期可用。
set -e

SERVICE_NAME="super_livo_web"
WEB_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(dirname "$WEB_DIR")"
UNIT_SRC="$WEB_DIR/${SERVICE_NAME}.service"
UNIT_TARGET="/etc/systemd/system/${SERVICE_NAME}.service"

if [ "$(id -u)" != "0" ]; then
  echo "请用 sudo 运行: sudo bash $0 ${1:-}"
  exit 1
fi

# sudo 下取真正的登录用户，避免服务跑成 root
RUN_USER="${SUDO_USER:-root}"
RUN_GROUP="$(id -gn "$RUN_USER")"
RUN_HOME="$(getent passwd "$RUN_USER" | cut -d: -f6)"

if [ "$1" = "uninstall" ]; then
  echo "停止并卸载 ${SERVICE_NAME}.service …"
  systemctl stop "${SERVICE_NAME}.service" 2>/dev/null || true
  systemctl disable "${SERVICE_NAME}.service" 2>/dev/null || true
  rm -f "$UNIT_TARGET"
  systemctl daemon-reload
  echo "已卸载。"
  exit 0
fi

if [ ! -f "$UNIT_SRC" ]; then
  echo "找不到 unit 模板: $UNIT_SRC"
  exit 1
fi

chmod +x "$WEB_DIR/start_web_service.sh" "$WEB_DIR/serve_web.py" "$WEB_DIR/run_web.sh" 2>/dev/null || true

echo "=========================================="
echo "安装 ${SERVICE_NAME}.service"
echo "仓库: $REPO_DIR"
echo "运行用户: $RUN_USER ($RUN_GROUP)"
echo "=========================================="

TMP_UNIT="$(mktemp)"
sed -e "s|__INSTALL_DIR__|$REPO_DIR|g" \
    -e "s|__USER__|$RUN_USER|g" \
    -e "s|__GROUP__|$RUN_GROUP|g" \
    "$UNIT_SRC" > "$TMP_UNIT"
install -m 644 "$TMP_UNIT" "$UNIT_TARGET"
rm -f "$TMP_UNIT"

systemctl daemon-reload
systemctl enable --now "${SERVICE_NAME}.service"
sleep 2
systemctl --no-pager -l status "${SERVICE_NAME}.service" | head -15

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo ""
echo "✔ 服务已安装。ego 页面: http://${IP:-localhost}:8084/ego.html"
echo "  服务日志: tail -f /tmp/super_livo_web_service.log"
echo "  节点日志: /tmp/super_livo_web/{a,b}_<数据集>_<时间>.log（页面「节点日志」按钮可直接看）"
echo "  重新加载: sudo systemctl restart ${SERVICE_NAME}"
