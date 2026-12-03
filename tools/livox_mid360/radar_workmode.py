#!/usr/bin/env python3
"""切换 Livox MID-360 工作模式（ctypes 直调 Livox-SDK2，无需编译）

用法:
    python3 radar_workmode.py normal     # 正常：扫描并发送点云 (work mode 0x01)
    python3 radar_workmode.py standby    # 待机：停止扫描/不发点云 (work mode 0x02 WakeUp)
    python3 radar_workmode.py sleep      # 同 standby
    python3 radar_workmode.py wakeup     # 同 standby

环境变量:
    HOST_IP         默认 192.168.144.100
    LIVOX_SDK_LIB   默认 /usr/local/lib/liblivox_lidar_sdk_shared.so
    CONFIG          默认 同目录 sdk2_config.json

实测 (MID-360, SN 47MCNAH0036492):
    Normal(0x01)  -> 正常出点云
    WakeUp(0x02)  -> 即 Livox Viewer 的 Standby，点云/IMU 全停
    Sleep(0x03)   -> 固件返回 ret_code=3，不支持
"""

import ctypes
import os
import re
import sys
import tempfile
import time

MODE_NAMES = {1: "Normal", 2: "Standby(WakeUp)", 3: "Sleep"}
MODE_VALUES = {
    "normal": 1,
    "standby": 2,
    "sleep": 2,
    "wakeup": 2,
    "wake": 2,
}


class LivoxLidarInfo(ctypes.Structure):
    _fields_ = [
        ("dev_type", ctypes.c_uint8),
        ("sn", ctypes.c_char * 16),
        ("lidar_ip", ctypes.c_char * 16),
    ]


class AsyncControlResponse(ctypes.Structure):
    _fields_ = [
        ("ret_code", ctypes.c_uint8),
        ("error_key", ctypes.c_uint16),
    ]


# 注意: LivoxLidarInfoChangeCallback 是 3 参 (handle, info, client_data)，无 status
INFO_CB = ctypes.CFUNCTYPE(
    None, ctypes.c_uint32, ctypes.POINTER(LivoxLidarInfo), ctypes.c_void_p
)
WM_CB = ctypes.CFUNCTYPE(
    None, ctypes.c_int, ctypes.c_uint32, ctypes.POINTER(AsyncControlResponse), ctypes.c_void_p
)


def driver_running() -> bool:
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode(errors="ignore")
        except (OSError, IOError):
            continue
        if "livox_ros_driver2_node" in cmd:
            return True
    return False


def main() -> int:
    if len(sys.argv) < 2 or sys.argv[1] not in MODE_VALUES:
        print(__doc__)
        return 2

    mode_name = sys.argv[1]
    mode = MODE_VALUES[mode_name]

    if driver_running():
        print("[err] livox_ros_driver2 正在运行，会占用雷达连接。请先停止驱动。")
        return 3

    here = os.path.dirname(os.path.abspath(__file__))
    cfg_src = os.environ.get("CONFIG", os.path.join(here, "sdk2_config.json"))
    sdk_lib = os.environ.get("LIVOX_SDK_LIB", "/usr/local/lib/liblivox_lidar_sdk_shared.so")

    if not os.path.isfile(cfg_src):
        print(f"[err] 找不到配置: {cfg_src}")
        return 3
    if not os.path.isfile(sdk_lib):
        print(f"[err] 找不到 SDK 库: {sdk_lib}")
        return 3

    host_ip = os.environ.get("HOST_IP", "192.168.144.100")
    with open(cfg_src, "r", encoding="utf-8") as f:
        text = f.read()
    text = re.sub(r'"host_ip"\s*:\s*"[^"]*"', f'"host_ip" : "{host_ip}"', text)

    fd, cfg = tempfile.mkstemp(prefix="sdk2_config.", suffix=".json")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(text)

    sdk = ctypes.CDLL(sdk_lib)
    sdk.LivoxLidarSdkInit.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_void_p]
    sdk.LivoxLidarSdkInit.restype = ctypes.c_bool
    sdk.LivoxLidarSdkUninit.argtypes = []
    sdk.SetLivoxLidarInfoChangeCallback.argtypes = [INFO_CB, ctypes.c_void_p]
    sdk.SetLivoxLidarWorkMode.argtypes = [ctypes.c_uint32, ctypes.c_int, WM_CB, ctypes.c_void_p]
    sdk.SetLivoxLidarWorkMode.restype = ctypes.c_int

    state = {"done": False, "rc": 1}

    def on_work_mode(status, handle, resp, _user):
        ret = resp.contents.ret_code if resp else 0xFF
        print(
            f"[set] work mode={MODE_NAMES.get(mode, mode)} handle={handle} "
            f"status={status} ret_code={ret}"
        )
        if ret == 0:
            print(f"[ok] work mode -> {MODE_NAMES.get(mode, mode)}")
            state["rc"] = 0
        else:
            print(f"[err] lidar rejected work mode -> {MODE_NAMES.get(mode, mode)} (ret_code={ret})")
            state["rc"] = 1
        state["done"] = True

    wm_cb = WM_CB(on_work_mode)

    def on_info(handle, info, _user):
        if not info:
            return
        sn = bytes(info.contents.sn).split(b"\0", 1)[0].decode(errors="ignore")
        ip = bytes(info.contents.lidar_ip).split(b"\0", 1)[0].decode(errors="ignore")
        print(f"[dev] handle={handle} sn={sn} ip={ip}")
        sdk.SetLivoxLidarWorkMode(handle, mode, wm_cb, None)

    info_cb = INFO_CB(on_info)

    try:
        if not sdk.LivoxLidarSdkInit(cfg.encode(), b"", None):
            print("[err] LivoxLidarSdkInit failed")
            return 3
        sdk.SetLivoxLidarInfoChangeCallback(info_cb, None)

        deadline = time.time() + 15.0
        while time.time() < deadline and not state["done"]:
            time.sleep(0.1)

        if not state["done"]:
            print("[err] timeout: no lidar responded. 检查雷达上电/网线，或驱动是否占用端口")
            return 4
        return state["rc"]
    except KeyboardInterrupt:
        return 130
    finally:
        sdk.LivoxLidarSdkUninit()
        try:
            os.unlink(cfg)
        except OSError:
            pass


if __name__ == "__main__":
    sys.exit(main())
