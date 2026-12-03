#!/usr/bin/env bash
# 切换 Livox MID-360 工作模式：normal（正常采集）/ standby（待机休眠）
#
# 用法:
#   ./radar_workmode.sh normal      # 正常模式
#   ./radar_workmode.sh standby     # 待机（实测 MID-360 固件不支持，会明确报错）
#   ./radar_workmode.sh sleep       # 同上
#   ./radar_workmode.sh wakeup      # 唤醒
#
# 注意:
#   1. MID-360 固件不支持 software standby（work mode 0x03 返回 ret_code=3），
#      停止点云发送命令也无效；要省电/停激光只能物理断电。
#   2. 切换前必须停止 livox_ros_driver2（否则 UDP 端口/设备被占用，SDK 发现不到雷达）
#   3. host_ip 默认 192.168.144.100，可用环境变量 HOST_IP 覆盖（脚本会改写临时配置）
#   4. 首次运行会自动编译 radar_workmode.cpp，产物缓存在 /tmp

set -eo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
SDK_INC="${SDK_INC:-/home/ztl/PointPanoramaTex/Livox-SDK2/include}"
SDK_LIB="${SDK_LIB:-/usr/local/lib}"
CFG_SRC="$ROOT/sdk2_config.json"
BIN="${BIN:-/tmp/radar_workmode_bin}"
HOST_IP="${HOST_IP:-192.168.144.100}"

MODE="${1:-}"
case "$MODE" in
  normal|wakeup|wake|sleep|standby) ;;
  *)
    sed -n '2,14p' "$0"
    exit 2
    ;;
esac

# 驱动在跑会占用 56101 等端口，SDK 无法与雷达建立连接
if pgrep -f '[l]ivox_ros_driver2_node' >/dev/null 2>&1; then
  echo "[err] livox_ros_driver2 正在运行，会占用雷达连接。请先停止驱动再切换模式。"
  exit 3
fi

if [[ ! -x "$BIN" || "$ROOT/radar_workmode.cpp" -nt "$BIN" ]]; then
  echo "[build] 编译 radar_workmode ..."
  g++ -O2 -std=c++11 -I"$SDK_INC" "$ROOT/radar_workmode.cpp" \
      -L"$SDK_LIB" -llivox_lidar_sdk_shared -Wl,-rpath,"$SDK_LIB" -pthread \
      -o "$BIN"
fi

# 临时配置：允许覆盖 host_ip
CFG="$(mktemp /tmp/sdk2_config.XXXXXX.json)"
trap 'rm -f "$CFG"' EXIT
sed "s/192\.168\.144\.100/${HOST_IP//./\\.}/" "$CFG_SRC" > "$CFG"

echo "[run] mode=$MODE host_ip=$HOST_IP"
"$BIN" "$CFG" "$MODE"
