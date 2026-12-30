#!/bin/bash
# 本地前台启动 Super-LIVO Web 服务：ego.html/pcd.html 静态页 + 方案 A/B 启停 API。
# 用法:
#   bash run_web.sh                # 只起 HTTP 服务（rosbridge 自己在别的终端起）
#   bash run_web.sh --rosbridge    # 顺带起 rosbridge_websocket(9090)
#   bash run_web.sh 8085 --rosbridge
WEB_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$WEB_DIR")"

HTTP_PORT=8084
ROSBRIDGE_PORT="${ROSBRIDGE_PORT:-9090}"
WITH_BRIDGE=0
for arg in "$@"; do
  case "$arg" in
    --rosbridge | -b) WITH_BRIDGE=1 ;;
    *) HTTP_PORT="$arg" ;;
  esac
done

port_in_use() {
  (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null && { exec 3>&-; return 0; } || return 1
}

BRIDGE_PID=""
cleanup() {
  if [ -n "$BRIDGE_PID" ]; then
    echo ""
    echo "正在关闭 rosbridge (PID $BRIDGE_PID)…"
    kill -INT "$BRIDGE_PID" 2>/dev/null
    wait "$BRIDGE_PID" 2>/dev/null
  fi
}
trap cleanup INT TERM EXIT

if [ "$WITH_BRIDGE" = "1" ]; then
  export LD_LIBRARY_PATH=   # 清掉终端注入的库路径，避免 rclpy 链到旧版 libstdc++
  source /opt/ros/humble/setup.bash
  [ -f "$REPO/third_party/Super-LIO/install/setup.bash" ] && source "$REPO/third_party/Super-LIO/install/setup.bash"
  [ -f "$REPO/build/install/setup.bash" ] && source "$REPO/build/install/setup.bash"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-93}"

  if port_in_use "$ROSBRIDGE_PORT"; then
    echo "rosbridge 已在端口 $ROSBRIDGE_PORT 监听，沿用现有进程"
  else
    echo "启动 rosbridge_websocket (端口 $ROSBRIDGE_PORT)…"
    ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
      address:=0.0.0.0 port:="$ROSBRIDGE_PORT" &
    BRIDGE_PID=$!
  fi
else
  if port_in_use "$ROSBRIDGE_PORT"; then
    echo "检测到 rosbridge 端口 $ROSBRIDGE_PORT 可用"
  else
    echo "提示: rosbridge(9090) 未启动，ego 页面连不上话题；加 --rosbridge 可一起拉起"
  fi
fi

echo "启动 Web 服务: http://<本机IP>:$HTTP_PORT/ego.html （含方案 A/B 启停接口）"
python3 "$WEB_DIR/serve_web.py" "$HTTP_PORT"
