// 切换 Livox MID-360 工作模式
// 用法: radar_workmode <config.json> <normal|wakeup|wake|sleep|standby>
//
// 实测（MID-360, SN 47MCNAH0036492, 2026-12-03）:
//   work mode 0x01(Normal) -> ret_code=0   成功
//   work mode 0x02(WakeUp) -> ret_code=0   成功
//   work mode 0x03(Sleep)  -> ret_code=3   固件不支持
//   DisableLivoxLidarPointSend 返回 32 且点云包数不变 -> 无效
// 结论: 该固件无法软件待机/停点云；省电/停激光只能物理断电。

#include "livox_lidar_def.h"
#include "livox_lidar_api.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

static std::atomic<bool> g_done(false);
static std::atomic<int> g_rc(1);
static LivoxLidarWorkMode g_mode = kLivoxLidarNormal;

static const char* ModeName(LivoxLidarWorkMode m) {
  switch (m) {
    case kLivoxLidarNormal: return "Normal";
    case kLivoxLidarWakeUp: return "WakeUp";
    case kLivoxLidarSleep:  return "Sleep(standby)";
    default:                return "Other";
  }
}

static void WorkModeCallback(livox_status status, uint32_t handle,
                             LivoxLidarAsyncControlResponse* resp, void*) {
  const uint8_t ret = resp ? resp->ret_code : 0xFF;
  printf("[set] work mode=%s handle=%u status=%d ret_code=%u error_key=%u\n",
         ModeName(g_mode), handle, static_cast<int>(status), ret,
         resp ? resp->error_key : 0);

  if (ret == 0) {
    printf("[ok] work mode -> %s\n", ModeName(g_mode));
    g_rc = 0;
  } else if (g_mode == kLivoxLidarSleep) {
    printf("[err] 该固件不支持 Sleep/待机（ret_code=%u）。\n"
           "      软件无法让 MID-360 进入待机或停止激光；要停止激光/省电请物理断电。\n", ret);
    g_rc = 1;
  } else {
    printf("[err] lidar rejected work mode -> %s\n", ModeName(g_mode));
    g_rc = 1;
  }
  g_done = true;
}

static void InfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info, void*) {
  if (info == nullptr) {
    printf("[dev] info is null\n");
    return;
  }
  printf("[dev] handle=%u sn=%s ip=%s\n", handle, info->sn, info->lidar_ip);
  SetLivoxLidarWorkMode(handle, g_mode, WorkModeCallback, nullptr);
}

int main(int argc, char** argv) {
  if (argc < 3) {
    printf("usage: %s <config.json> <normal|wakeup|wake|sleep|standby>\n", argv[0]);
    return 2;
  }
  const std::string cfg = argv[1];
  const std::string mode = argv[2];

  if (mode == "normal") {
    g_mode = kLivoxLidarNormal;
  } else if (mode == "wakeup" || mode == "wake") {
    g_mode = kLivoxLidarWakeUp;
  } else if (mode == "sleep" || mode == "standby") {
    g_mode = kLivoxLidarSleep;
  } else {
    printf("invalid mode: %s\n", mode.c_str());
    return 2;
  }

  if (!LivoxLidarSdkInit(cfg.c_str())) {
    printf("[err] LivoxLidarSdkInit failed (config=%s)\n", cfg.c_str());
    LivoxLidarSdkUninit();
    return 3;
  }
  SetLivoxLidarInfoChangeCallback(InfoChangeCallback, nullptr);

  for (int i = 0; i < 150 && !g_done.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  LivoxLidarSdkUninit();

  if (!g_done.load()) {
    printf("[err] timeout: no lidar responded. 检查雷达上电/网线，或驱动是否占用端口\n");
    return 4;
  }
  return g_rc.load();
}
