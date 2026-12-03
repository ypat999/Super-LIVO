#!/usr/bin/env bash
# 切换 Livox MID-360 工作模式：normal（正常采集）/ standby（待机休眠）
#
# 用法:
#   ./radar_workmode.sh normal      # 正常模式：扫描并发送点云
#   ./radar_workmode.sh standby     # 待机：停止扫描/不发点云（= work mode 0x02 WakeUp）
#   ./radar_workmode.sh sleep       # 同上
#   ./radar_workmode.sh wakeup      # 同上
#
# 注意:
#   1. MID-360 的 "Standby" 在 SDK 中对应 kLivoxLidarWakeUp(0x02)，不是 Sleep(0x03)；
#      Sleep 在固件上返回 ret_code=3 不被支持。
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
