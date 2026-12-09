#!/bin/bash
# ============================================================================
# 方案 A 实时彩色建图一键启动（RK3588 + Livox MID360 + 海康 MV-CB013）
# ----------------------------------------------------------------------------
# 用法：
#   ./visual_a_live.sh                    # 输出到 ~/slam_data/output/live_MMDD_HHMMSS
#   ./visual_a_live.sh /path/to/out       # 指定输出目录
#   DECIMATE=2 ./visual_a_live.sh         # VIO 抽帧（1/2/4，默认 4）
#   SHARD_SEC=5 ./visual_a_live.sh        # 彩色分片间隔（秒，默认 5）
#
# 停止：Ctrl-C / systemctl stop（SIGINT 才会触发最终整图合并落盘），不要 kill -9。
#   停止顺序：先停雷达+相机腾出 CPU，再 SIGINT visual_a_app 跑合并整图。
# 产物：<out>/colored_00000.pcd ...（每 SHARD_SEC 秒一片增量）
#       <out>/super_livo_visual_a_colored.pcd（退出时合并全图）
#       <out>/super_livo_visual_a_uncolored.pcd（未染色全图）
#       <out>/super_livo_visual_a_nn_colored.pcd（未染色点最近邻借色，默认关：
#         退出时对全量点建 KD 树+逐点查询，实测 >2 min，需要时在 yaml 里打开）
#       <out>/app.log
# ============================================================================
# 注意：不要开 `set -u`，ROS 的 setup.bash 里有未定义变量引用，会直接退出。

ROOT=/home/ztl/git/sl_ws/Super-LIVO
LIVOX=/home/ztl/PointPanoramaTex/livox_driver2
HIK=/home/ztl/PointPanoramaTex/hik_camera
HIK_CPP=/home/ztl/git/sl_ws/install_hik/hik_camera_cpp/lib/hik_camera_cpp/hik_camera_publisher

# 相机大图通道：C++ 节点走共享内存；回退 python 节点只能走 DDS 话题。
if [ -x "$HIK_CPP" ]; then USE_SHM=true; else USE_SHM=false; fi

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/ztl/cyclonedds.xml
FPS=${FPS:-10}                   # 相机发布上限（C++ 节点抓取 ~250 fps，按需限速；0=不限）
DECIMATE=${DECIMATE:-10}         # VIO 抽帧：10 ≈ 1 Hz（前端 130ms/帧太重，降载防雷达积压丢帧）
FILTER_RATE=${FILTER_RATE:-5}    # LIO 配准抽点，3→5 可把 LIO 提到约 9.6 Hz
CAM_BIN=${CAM_BIN:-1}            # 1=1280x1024；2=640x512，内参同步缩放
case "$CAM_BIN" in 1|2|4) ;; *) echo "[FAIL] CAM_BIN 仅支持 1/2/4"; exit 1 ;; esac
if [ ! -x "$HIK_CPP" ] && [ "$CAM_BIN" != "1" ]; then
  echo "[FAIL] CAM_BIN=$CAM_BIN 需要支持 binning 的 C++ 相机节点；Python 回退仅支持 CAM_BIN=1"
  exit 1
fi
SHARD_SEC=${SHARD_SEC:-5.0}
OUT=${1:-/home/ztl/slam_data/output/live_$(date +%m%d_%H%M%S)}

if pgrep -x visual_a_app >/dev/null; then
  echo "[WARN] 已有 visual_a_app 在运行，先停止：pkill -INT -f visual_a_app"
  exit 1
fi
mkdir -p "$OUT"
LOG="$OUT/app.log"
: > "$LOG"   # 先建日志文件，FAIL 退出时目录里也有现场说明

source /opt/ros/humble/setup.bash
source "$ROOT/third_party/Super-LIO/install/setup.bash"
source "$LIVOX/install/setup.bash"
source "$ROOT/install/setup.bash"

# 相机节点跑 SCHED_FIFO 50：SDK 图像节点数提到 100 之后，120 s 录制丢帧
# 3.96% → 2.48%（残留丢失来自每帧 cvtColor/LUT/发布开销抢占 SDK 缓冲回收线程）。
# 前提是本用户有 RLIMIT_RTPRIO≥50：见 /etc/security/limits.d/90-hik-rt.conf
# 与 fast_livo.service 的 LimitRTPRIO=50。拿不到权限就自动降级为普通优先级，不影响启动。
CAM_RT="chrt -f 50"
if ! chrt -f 50 true >/dev/null 2>&1; then
  echo "[warn ] 无 RT 权限（ulimit -r=$(ulimit -r)），相机以普通优先级启动"
  CAM_RT=""
fi

# ---- 传感器（已在跑就复用；不在则后台拉起） ----
# 判活用节点级进程名：`pgrep -f livox_ros_driver2` 会命中 launch 脚本乃至外部 shell
# 命令行，实测把"驱动正在退出"误判成"已在运行"，结果算法空等话题、无任何数据。
start_livox() {
  echo "[start] Livox MID360 驱动 -> /tmp/livox_mid360.log"
  ( cd "$LIVOX" && nohup ros2 launch livox_ros_driver2 msg_MID360_launch.py \
      > /tmp/livox_mid360.log 2>&1 & )
}
start_hik() {
  if [ -x "$HIK_CPP" ]; then
    # 必须显式打开硬触发：节点默认 trigger=false（连续采集），此时相机不理外部
    # 10 Hz 触发线，按传感器满速自由跑（实测 27.7 fps），既白烧 CPU 也让
    # 「10 Hz 硬件同步」名存实亡。TriggerSource=Line2 / 上升沿由节点内部设定。
    # 触发模式下限速必须关（max_fps=0）：软件限速按"距上次发布"判断，触发时刻
    # 有毫秒级抖动，恰好卡在 100 ms 边界上会被误丢，实测把 10 Hz 压到 6.8 Hz。
    echo "[start] 海康相机（C++ 节点，硬触发 Line2 10 Hz，binning=$CAM_BIN） -> /tmp/hik_camera.log"
    ( nohup ${CAM_RT} "$HIK_CPP" --ros-args -p max_fps:=0.0 -p trigger:=true \
        -p binning:="$CAM_BIN" > /tmp/hik_camera.log 2>&1 & )
  else
    echo "[start] 海康相机（python 回退） -> /tmp/hik_camera.log"
    ( cd "$HIK" && nohup python3 src/hik_camera_publisher.py \
        > /tmp/hik_camera.log 2>&1 & )
  fi
}

if ! pgrep -f '[l]ivox_ros_driver2_node' >/dev/null; then
  start_livox; sleep 3
else
  echo "[skip ] Livox 驱动已在运行"
fi

camera_binning_matches() {
  local pid cmd expected
  for pid in $(pgrep -f '^/[^ ]*/hik_camera_publisher' 2>/dev/null); do
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)
    expected="binning:=$CAM_BIN"
    if [[ "$cmd" == *"$expected"* ]]; then
      return 0
    fi
    # 旧进程没有显式 binning 参数时，只有默认 1 才匹配。
    if [ "$CAM_BIN" = "1" ] && [[ "$cmd" != *"binning:="* ]]; then
      return 0
    fi
  done
  return 1
}

if ! pgrep -f '[h]ik_camera_publisher' >/dev/null; then
  # 清掉上一次遗留的共享内存段，确保「段存在」等价于「本次相机已就绪」。
  [ "$USE_SHM" = "true" ] && rm -f /dev/shm/superlivo_cam_image
  start_hik; sleep 3
elif camera_binning_matches; then
  echo "[skip ] 海康相机已在运行（binning=$CAM_BIN）"
else
  echo "[FAIL ] 已有海康相机运行，但 binning 与 CAM_BIN=$CAM_BIN 不一致；请先停止旧相机再启动"
  exit 1
fi

INTRINSIC_SCALE=$(awk -v b="$CAM_BIN" 'BEGIN { printf "%.9f", 1.0/b }')
echo "[run  ] ROS_DOMAIN_ID=$ROS_DOMAIN_ID decimate=$DECIMATE filter_rate=$FILTER_RATE binning=$CAM_BIN intrinsic_scale=$INTRINSIC_SCALE"
echo "[run  ] 彩色分片每 ${SHARD_SEC}s 一片，输出：$OUT"
echo "[stop ] Ctrl-C（勿 kill -9）"

# 开机自启时传感器可能还没发布完，等两个话题都出现再起算法。
# 单次探测加 timeout：ros2 CLI 冷启动本就 2~4 s，DDS 异常时可能直接挂住。
probe_topics() {
  timeout 10 ros2 topic list 2>/dev/null
}
wait_topics() {
  for _ in $(seq 1 "$1"); do
    topics=$(probe_topics)
    if echo "$topics" | grep -qx '/livox/lidar'; then
      if [ "$USE_SHM" = "true" ]; then
        # 共享内存模式下相机不发布大图话题，改判共享内存段是否已建立。
        [ -e /dev/shm/superlivo_cam_image ] && return 0
      elif echo "$topics" | grep -qx '/left_camera/image'; then
        return 0
      fi
    fi
    sleep 1
  done
  return 1
}

if ! wait_topics 30; then
  # 进程在 ≠ 驱动活着：实测残留的 livox 驱动收 SIGINT 后 10 s 不退出（launch 只能
  # 升级 SIGKILL），挂死后 pgrep 判活会误报"已在运行"，话题永远等不到。
  # 重试前先强杀再全新拉起。
  echo "[retry] 未等到话题，强杀疑似挂死的传感器进程后重启"
  pkill -9 -f '[l]ivox_ros_driver2_node'; pkill -9 -f '[m]sg_MID360_launch'
  pkill -9 -f '[h]ik_camera_publisher\.py'
  sleep 2
  start_livox; start_hik
  if ! wait_topics 30; then
    msg="[FAIL ] 缺少 /livox/lidar 或 /left_camera/image：$(probe_topics | grep -Ei 'lidar|camera' | tr '\n' ' ')"
    msg="$msg
        雷达日志 /tmp/livox_mid360.log，相机日志 /tmp/hik_camera.log"
    echo "$msg"
    echo "$msg" >> "$LOG"
    exit 1   # 交给 systemd Restart=on-failure 重试
  fi
fi

# 日志转发：应用直接写文件，tail -F 再把新增行喂给 stdout（systemd journal）。
# 不能写成 `app | tee log`：systemd 停止时给整个 cgroup 发 SIGINT，tee 先退出，
# 应用下一次写 stdout 就触发 SIGPIPE 被直接杀掉，来不及执行
# shutdownAndSave() 写合并图（实测合并图整个丢失，只剩分片）。
tail -n +1 -F "$LOG" 2>/dev/null &
TAIL_PID=$!

APP_PID=

# 停止顺序编排（配合 service 的 KillMode=process，systemd 只信号本脚本）：
# 先停雷达+相机腾出 CPU/网络，再 SIGINT visual_a_app 走 shutdownAndSave()
# （合并整图 + NN 染色），全程独占全核。若仍是默认 KillMode=control-group，
# systemd 会给整个 cgroup 同时发 SIGINT，这里的顺序就形同虚设。
stop_sensors() {
  pkill -INT -f '[l]ivox_ros_driver2_node' 2>/dev/null
  pkill -INT -f '[m]sg_MID360_launch' 2>/dev/null
  # 不带后缀匹配，C++ 节点 hik_camera_publisher 与 python 回退节点都能命中
  pkill -INT -f '[h]ik_camera_publisher' 2>/dev/null
  sleep 2
  # 实测 livox 驱动收 SIGINT 后 10 s 不退出，直接兜底强杀，别占着 CPU
  pkill -9 -f '[l]ivox_ros_driver2_node' 2>/dev/null
  pkill -9 -f '[m]sg_MID360_launch' 2>/dev/null
  pkill -9 -f '[h]ik_camera_publisher' 2>/dev/null
}
# 幂等：systemd 停止期间可能重复发信号，第二次若落到默认处理会直接杀掉正在
# 落盘的算法进程，合并图丢失。
STOPPING=0
on_stop() {
  [ "$STOPPING" = 1 ] && return
  STOPPING=1
  stop_sensors
  # 关键：APP_PID 是 `ros2 run` 的 python 包装进程，它不转发 SIGINT 给子进程
  # （实测 stop 后 visual_a_app 仍在正常出帧，systemd 永远停在 deactivating）。
  # 直接按进程名给算法进程发 SIGINT 才是真正触发 shutdownAndSave() 的那一下。
  pkill -INT -x visual_a_app 2>/dev/null
  [ -n "$APP_PID" ] && kill -INT "$APP_PID" 2>/dev/null
  return 0
}
trap on_stop INT TERM

ros2 run super_livo_visual_a visual_a_app --ros-args \
  --params-file "$ROOT/common/super_livo_common/config/lio_move.yaml" \
  --params-file "$ROOT/solution_a_lightweight/super_livo_visual_a/config/visual_a_move.yaml" \
  -p super_livo_visual.pcd.save_dir:="$OUT" \
  -p super_livo_visual.pcd.save_interval_sec:=0.0 \
  -p super_livo_visual.pcd.save_interval_frames:=0 \
  -p super_livo_visual.pcd.shard_interval_sec:="$SHARD_SEC" \
  -p super_livo_visual.visual.decimate:="$DECIMATE" \
  -p super_livo_visual.image.shm_enable:="$USE_SHM" \
  -p super_livo_visual.calib.intrinsic_scale:="$INTRINSIC_SCALE" \
  -p lio.sensor.filter_rate:="$FILTER_RATE" \
  -p lio.ros.max_lidar_backlog:=2 \
  -p lio.publish.imu_odom_hz:=50 \
  -p lio.publish.cloud_body:=false \
  -p lio.publish.cloud_world:=false \
  -p lio.publish.cloud_body_dense:=false \
  >> "$LOG" 2>&1 &
APP_PID=$!

# 收到 SIGINT 后 wait 会立刻返回，但应用还在收尾写合并图；必须继续等到它真正退出，
# 否则 bash 先走会让 systemd 把剩下的进程一并 SIGKILL，合并图照样丢。
while true; do
  wait "$APP_PID"
  RC=$?
  kill -0 "$APP_PID" 2>/dev/null || break
done
kill "$TAIL_PID" 2>/dev/null
wait "$TAIL_PID" 2>/dev/null

echo "[done ] rc=$RC 分片：$(ls "$OUT"/colored_*.pcd 2>/dev/null | wc -l) 个；合并图：$OUT/super_livo_visual_a_colored.pcd"
