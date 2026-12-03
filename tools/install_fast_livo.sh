#!/bin/bash
# 把仓库里的 fast_livo 启动链部署到板上路径
# 用法：在开发板上以 ztl 用户运行
#   ./tools/install_fast_livo.sh
#
# 部署内容：
#   tools/fast_livo.service         -> /etc/systemd/system/fast_livo.service
#   tools/visual_a_live.sh          -> /home/ztl/visual_a_live.sh
#   tools/livox_mid360/start.sh     -> /home/ztl/PointPanoramaTex/livox_driver2/start.sh
#
# 前提：
#   - livox_driver2 已构建在 /home/ztl/PointPanoramaTex/livox_driver2/
#   - hik_camera_cpp 已构建在 /home/ztl/git/sl_ws/install_hik/
#   - Super-LIVO 已构建在 /home/ztl/git/sl_ws/Super-LIVO/install/

set -e

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TOOLS="$REPO_ROOT/tools"

echo "[install] 部署 fast_livo 启动链..."

# 1. service 文件
echo "  -> /etc/systemd/system/fast_livo.service"
sudo cp "$TOOLS/fast_livo.service" /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable fast_livo.service

# 2. visual_a_live.sh
echo "  -> /home/ztl/visual_a_live.sh"
cp "$TOOLS/visual_a_live.sh" /home/ztl/visual_a_live.sh
chmod +x /home/ztl/visual_a_live.sh

# 3. livox start.sh（带 LIVOX_HOST_TS=1）
LIVOX_DIR=/home/ztl/PointPanoramaTex/livox_driver2
if [ -d "$LIVOX_DIR" ]; then
  echo "  -> $LIVOX_DIR/start.sh"
  cp "$TOOLS/livox_mid360/start.sh" "$LIVOX_DIR/start.sh"
  chmod +x "$LIVOX_DIR/start.sh"
else
  echo "[warn] livox_driver2 目录不存在，跳过 start.sh 部署"
fi

echo "[done] 安装完成。可用 systemctl start fast_livo 启动服务。"
