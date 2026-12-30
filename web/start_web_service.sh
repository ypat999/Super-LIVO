#!/bin/bash
# 系统 HTTP 服务入口（systemd ExecStart 调用）：
#   rosbridge_websocket(9090) + serve_web.py(8084，静态页 + 方案 A/B 启停接口)
# 手动跑也可以：bash start_web_service.sh
REPO="${SUPERLIVO_REPO:-$(cd "$(dirname "$0")/.." && pwd)}"
WEB_DIR="$REPO/web"
HTTP_PORT="${PORT:-8084}"
ROSBRIDGE_PORT="${ROSBRIDGE_PORT:-9090}"
LOG_DIR="${SUPERLIVO_WEB_LOGDIR:-/tmp/super_livo_web}"

echo "=========================================="
echo "Super-LIVO Web 服务"
echo "仓库: $REPO"
echo "HTTP: $HTTP_PORT  |  rosbridge: $ROSBRIDGE_PORT"
echo "=========================================="

# 清掉终端/IDE 注入的库路径，避免 rclpy 链接到旧版 libstdc++
export LD_LIBRARY_PATH=
source /opt/ros/humble/setup.bash
[ -f "$REPO/third_party/Super-LIO/install/setup.bash" ] && source "$REPO/third_party/Super-LIO/install/setup.bash"
[ -f "$REPO/build/install/setup.bash" ] && source "$REPO/build/install/setup.bash"
[ -f /home/ywj/git/3d_dog_navi_ros2/install/setup.bash ] && source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash

# 与 run_one.sh 同口径：节点 / bag / 探针必须同一个 DOMAIN 同一个 RMW
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-93}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
unset ROS_LOCALHOST_ONLY
export ROSBRIDGE_PORT SUPERLIVO_WEB_LOGDIR="$LOG_DIR"
mkdir -p "$LOG_DIR"

port_in_use() {
  (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null && { exec 3>&-; return 0; } || return 1
}

if port_in_use "$ROSBRIDGE_PORT"; then
  echo "rosbridge 已在 $ROSBRIDGE_PORT 监听，沿用现有进程"
else
  echo "启动 rosbridge_websocket (端口 $ROSBRIDGE_PORT)…"
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
    address:=0.0.0.0 port:="$ROSBRIDGE_PORT" &
fi

# exec 后本脚本进程就是 serve_web.py：systemd 的 SIGTERM 直达它，由它先 SIGINT 停 A/B
# 等彩色地图落盘（unit 配 KillMode=mixed），残留的 rosbridge 再由 cgroup 清理。
echo "启动 serve_web.py (端口 $HTTP_PORT)…"
exec python3 "$WEB_DIR/serve_web.py" "$HTTP_PORT"
