#!/usr/bin/env bash
# 论文对比矩阵：单序列 × 单前端的一次完整 1x 实时跑批。
#
#   bash experiments/scripts/paper_matrix/run_one.sh <seq> <arm>
#   seq: ntu01 ntu03 rtk retail move test4 room bright test18 banner4 banner4_one
#   banner4_one = banner4 截断到去程（t_rel≤94s，无回程），其余配置同 banner4
#   arm: fl2 a b sl
#
# 四臂定义：
#   fl2  官方 FAST-LIVO2（话题 /aft_mapped_to_init）
#   a    方案A：单体 visual_a_app（LIO 主干 + 视觉支路同进程，/super_livo_visual_a/odom）
#   b    方案B：单体 visual_b_app（LIO 主干 + 视觉支路同进程，/super_livo_visual_b/odom）
#   sl   官方 Super-LIO（/lio/odom）；RTK/room 用其自带视觉配置，其余数据集为 LIO-only
#
# 统一条件：FastDDS、同一 ROS_DOMAIN_ID、1x 实时播放、同一话题过滤、
# 同一 tools/latency_probe_cpp 外部探针（C++ generic subscription，不反序列化）。
# 产物 <OUTROOT>/<seq>/<arm>/：
#   node.log  play.log  latency.csv  odom/  meta.txt  pcd/  done
#
# 环境变量：RATE(默认1.0) SMOKE(秒，>0 只播前 N 秒) FORCE=1 重跑已完成项
#           OUTROOT（默认 /home/ywj/slam_data/paper_20261117）
set -o pipefail

SEQ=${1:?用法: run_one.sh <seq> <arm>}
# b 臂序列级默认覆盖（bright 的染色锚定等）：必须在 case 之前初始化，
# case 内按序列赋值，case 后按 ARM 合并进 VOVER
BVOVER_EXTRA=()
ARM=${2:?用法: run_one.sh <seq> <arm>}
RATE=${RATE:-1.0}
SMOKE=${SMOKE:-0}
OUTROOT=${OUTROOT:-/home/ywj/slam_data/paper_20261117}
REPO=/home/ywj/git/Super-LIVO
SLCFG=$REPO/third_party/Super-LIO/src/super_lio/config
EXP=$REPO/experiments/config
OUT=$OUTROOT/$SEQ/$ARM
DONE=$OUT/done

if [ -f "$DONE" ] && [ "${FORCE:-0}" != "1" ]; then
  echo "[skip] $SEQ/$ARM 已完成（$DONE）；FORCE=1 可重跑"
  exit 0
fi

# ---------------- 序列配置 ----------------
# SL_CFG  : Super-LIO 单独跑（sl 臂）用的完整参数
# SLK_CFG : A/B 臂的 LIO 主干参数（关闭内置视觉，避免与 A/B 视觉重复）
# A_CFG/B_CFG : 视觉节点参数
# FL2_CFG/FL2_CAM/FL2_MODE : 官方 FAST-LIVO2
# LIDAR / LIDAR_TYPE / IMG : 探针与播放用话题
case "$SEQ" in
  ntu01|ntu03)
    BAG=/home/ywj/slam_data/ntu_viral/bags2/eee_${SEQ#ntu}
    LIDAR=/os1_cloud_node1/points; LIDAR_TYPE=pc2
    IMG=/left/image_raw
    PLAY_TOPICS="/os1_cloud_node1/points /imu/imu /left/image_raw"
    SL_CFG=$SLCFG/NTU.yaml; SLK_CFG=$SLCFG/NTU.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_ntu.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_ntu.yaml
    FL2_BAG=$BAG; FL2_MODE=blackboard
    FL2_CFG=$REPO/third_party/FAST-LIVO2-ROS2/config/NTU_VIRAL.yaml
    FL2_CAM=$REPO/third_party/FAST-LIVO2-ROS2/config/camera_NTU_VIRAL.yaml
    ;;
  rtk)
    BAG=/home/ywj/slam_data/rtk_slam/construction_seq2_r2
    LIDAR=/livox/lidar; LIDAR_TYPE=custom
    IMG=/camera/image_raw
    PLAY_TOPICS="/livox/lidar /livox/imu /camera/image_raw/compressed"
    SL_CFG=$EXP/livox_360_visa.yaml; SLK_CFG=$EXP/livox_360_visa_off.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_rtk.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_rtk.yaml
    # 相机参数走 parameter_blackboard：当前 vikit 的 getRemoteParam 没有环境变量
    # 回退分支（旧 fl2_env.sh 那套 FL2_<NODE>_<PARAM> 不生效），env 模式会直接抛
    # "Camera model not correctly specified."
    FL2_BAG=$BAG; FL2_MODE=blackboard; NEED_REPUB=1
    FL2_CFG=/home/ywj/slam_data/rtk_slam/fl2_cfg/rtk_construction_lvi.yaml
    FL2_CAM=/home/ywj/slam_data/rtk_slam/fl2_cfg/camera_rtk_pinhole.yaml
    ;;
  retail)
    BAG=/home/ywj/slam_data/Retail_Street
    [ -d "$BAG" ] || BAG=/home/ywj/slam_data/livo_bag/Retail_Street
    LIDAR=/livox/lidar; LIDAR_TYPE=custom
    IMG=/left_camera/image
    PLAY_TOPICS="/livox/lidar /livox/imu /left_camera/image"
    SL_CFG=$REPO/config/retail_lio.yaml; SLK_CFG=$REPO/config/retail_lio.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_params.yaml
    FL2_BAG=$BAG; FL2_MODE=blackboard
    FL2_CFG=$OUT/fl2_wrapped.yaml
    FL2_CAM=$BAG/camera_pinhole.yaml
    # bag 回放：图像 header 是 2000 年起的设备时钟（9.4e8 > 1e8 会进采集龄判断），
    # 按墙钟算出的 age 极大 → A 会丢掉每一帧，故关闭采集龄门限；
    # 在线时钟标定按 receive_time 估偏移，回放时会得到 -1.3e8 s 的伪值，必须关。
    VOVER_EXTRA=(-p super_livo_visual.image.max_age_sec:=0.0
                 -p super_livo_visual.clock_calib_en:=false)
    ;;
  move|test4)
    # 原 paper 轮用 move_livoxclk（图像 header 已改写为 Livox 时钟，A/B 的 yaml 里
    # img_time_offset 写 0.0），该副本已不在磁盘；现存的是 move_ros2 与 test4_move：
    # 图像 header 均保留主机时钟，需用 -p 覆盖 img_time_offset。
    #   move_ros2：偏移 -204262818.9974 s（与 FL2 config/move_fl2.yaml 同源）
    #   test4_move：偏移 -204701439.4937 s（实测图像帧戳与雷达帧戳常量差，
    #               全段漂移 < 5 ms，即硬件触发同步成立，只是时钟域不同）
    if [ "$SEQ" = "test4" ]; then
      # 源 bag 是 mcap，本机没装 mcap 存储插件（无 root 不能 apt），ros2 bag play 打不开，
      # 故用 rosbags 无损转成 sqlite3（仅三路传感器话题，消息字节原样搬运）。
      BAG=${MOVE_BAG:-/home/ywj/slam_data/livo_bag/test4_move_ros2}
      MOVE_IMG_OFF=${MOVE_IMG_OFF:--204701439.4937}
    else
      BAG=${MOVE_BAG:-/home/ywj/slam_data/livo_bag/move_ros2}
      MOVE_IMG_OFF=${MOVE_IMG_OFF:--204262818.9974}
    fi
    LIDAR=/livox/lidar; LIDAR_TYPE=custom
    IMG=/left_camera/image
    PLAY_TOPICS="/livox/lidar /livox/imu /left_camera/image"
    SL_CFG=$SLCFG/livox_360.yaml; SLK_CFG=$SLCFG/livox_360.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_move.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_move.yaml
    VOVER_EXTRA=(
      -p super_livo_visual.image.max_age_sec:=0.0
      -p super_livo_visual.clock_calib_en:=false
      -p super_livo_visual.visual.decimate:=1
      # bag 回放没人写 /superlivo_cam_image 共享内存，A 臂会饿死（着色帧=0），显式关闭
      -p super_livo_visual.image.shm_enable:=false
    )
    FL2_BAG=$BAG; FL2_MODE=blackboard
    FL2_CFG=$REPO/config/move_fl2.yaml
    FL2_CAM=$REPO/config/move_camera_1280.yaml
    ;;
  room)
    BAG=/home/ywj/slam_data/rosbag2_fastlivo2_2026_10_30-18_00_25
    LIDAR=/livox/lidar; LIDAR_TYPE=pc2
    IMG=/camera/color/image_raw
    PLAY_TOPICS="/livox/lidar /livox/imu /camera/color/image_raw"
    SL_CFG=$EXP/livox_360_visa_room.yaml; SLK_CFG=$EXP/livox_360_visa_room_off.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_room.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_room.yaml
    # 官方 FL2 只订阅 CustomMsg，本 bag 雷达为 PointCloud2 → 该臂不适用
    FL2_MODE=none
    ;;
  bright)
    # HKU FAST-LIVO2-Dataset 的 Bright_Screen_Wall（Avia + 1280x1024 相机）。
    # 图像保留原始分辨率（未按官方 scale=0.5 缩小），内参用 calibration.yaml 第 1 组
    # （注释里明确包含 Bright_Screen_Wall），不乘 0.5；外参与 Retail 同组，故 LIO 复用
    # config/retail_lio.yaml（Avia extrinsic lidar-imu 一致）。
    BAG=/home/ywj/slam_data/livo_bag/Bright_Screen_Wall
    LIDAR=/livox/lidar; LIDAR_TYPE=custom
    IMG=/left_camera/image
    PLAY_TOPICS="/livox/lidar /livox/imu /left_camera/image"
    SL_CFG=$REPO/config/retail_lio.yaml; SLK_CFG=$REPO/config/retail_lio.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_params.yaml
    VOVER_EXTRA=(
      -p super_livo_visual.cam_width:=1280
      -p super_livo_visual.cam_height:=1024
      -p super_livo_visual.cam_fx:=1293.56944
      -p super_livo_visual.cam_fy:=1293.3155
      -p super_livo_visual.cam_cx:=626.91359
      -p super_livo_visual.cam_cy:=522.799224
      # 图像 header 是 2022 年设备时钟（1.66e9），同样关闭采集龄门限与在线时钟标定
      -p super_livo_visual.image.max_age_sec:=0.0
      -p super_livo_visual.clock_calib_en:=false
    )
    # B 臂染色地图锚定（photo_map_anchor）为 bright 默认开（重影主改善路径，
    # 方案C 终止后的落地固化；显式 B_PHOTO_MAP=0 可关闭）
    BVOVER_EXTRA=(-p super_livo_visual.color.photo_map_anchor:=true)
    FL2_BAG=$BAG; FL2_MODE=blackboard
    FL2_CFG=$REPO/config/bright_fl2.yaml
    FL2_CAM=$REPO/config/camera_bright.yaml
    ;;
  test18)
    # 自采 2026-11-18 测试序列（MID360 + 1280x1024 相机，1280x1024 bgr8）。
    # 图像 header 是主机时钟（2026），雷达/IMU 是设备时钟（2020），常量差见下方
    # MOVE_IMG_OFF；实测两路最近邻 dt 中位 4.3 ms、最大 10.4 ms ⇒ 只是时钟域不同。
    BAG=/home/ywj/slam_data/livo_bag/test20261118_0
    LIDAR=/livox/lidar; LIDAR_TYPE=custom
    IMG=/left_camera/image
    PLAY_TOPICS="/livox/lidar /livox/imu /left_camera/image"
    SL_CFG=$REPO/common/super_livo_common/config/lio_move.yaml
    SLK_CFG=$REPO/common/super_livo_common/config/lio_move.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_move.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_move.yaml
    MOVE_IMG_OFF=-204777459.850
    VOVER_EXTRA=(
      -p super_livo_visual.image.max_age_sec:=0.0
      -p super_livo_visual.clock_calib_en:=false
      -p super_livo_visual.visual.decimate:=1
      # visual_a_move.yaml 的 shm_enable 自 fb03761（11-30，实时 C++ 相机）默认
      # true：大图走 /superlivo_cam_image 共享内存、不再订阅 DDS 话题。bag 回放
      # 没人写共享内存，A 臂会饿死（2026-12-01 banner4/a 0 odom 根因），显式关掉。
      -p super_livo_visual.image.shm_enable:=false
    )
    FL2_MODE=none
    ;;
  banner4|banner4_one)
    # 自采 2026-12-01 banner 序列（MID360 + 1280x1024，与 test18 同 rig 同标定）。
    # 源 bag 是 mcap（mcap-python 写的，header profile 为空串，rosbags 拒读），
    # 已原地补 profile='ros2' 并转成 banner4_ros2（sqlite3，仅三路传感器话题）；
    # 图像 header 是主机时钟（2026），雷达/IMU 是设备时钟（2020），
    # 实测 img_time_offset=-205899321.3040，修正域最近邻残差 P50 -11 ms。
    # banner4_one = banner4 截断副本（sqlite 删回程消息，t_rel≤94s），标定/话题全同。
    BAG=/home/ywj/slam_data/livo_bag/banner4_ros2
    [ "$SEQ" = "banner4_one" ] && BAG=/home/ywj/slam_data/livo_bag/banner4_one_ros2
    LIDAR=/livox/lidar; LIDAR_TYPE=custom
    IMG=/left_camera/image
    PLAY_TOPICS="/livox/lidar /livox/imu /left_camera/image"
    SL_CFG=$REPO/common/super_livo_common/config/lio_move.yaml
    SLK_CFG=$REPO/common/super_livo_common/config/lio_move.yaml
    A_CFG=$REPO/solution_a_lightweight/super_livo_visual_a/config/visual_a_move.yaml
    B_CFG=$REPO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_move.yaml
    MOVE_IMG_OFF=-205899321.3040
    VOVER_EXTRA=(
      -p super_livo_visual.image.max_age_sec:=0.0
      -p super_livo_visual.clock_calib_en:=false
      -p super_livo_visual.visual.decimate:=1
      # visual_a_move.yaml 的 shm_enable 自 fb03761（11-30，实时 C++ 相机）默认
      # true：大图走 /superlivo_cam_image 共享内存、不再订阅 DDS 话题。bag 回放
      # 没人写共享内存，A 臂会饿死（2026-12-01 banner4/a 0 odom 根因），显式关掉。
      -p super_livo_visual.image.shm_enable:=false
    )
    # B 臂染色地图锚定默认开（bright 模式迁移；B_PHOTO_MAP=0 显式关闭）
    BVOVER_EXTRA=(-p super_livo_visual.color.photo_map_anchor:=true)
    FL2_BAG=$BAG; FL2_MODE=blackboard
    # FL2 配置 = move_fl2.yaml（同 rig 同标定），仅换本序列实测 img_time_offset
    FL2_CFG=$OUT/fl2_banner4.yaml
    FL2_CAM=$REPO/config/move_camera_1280.yaml
    ;;
  *) echo "未知序列 $SEQ"; exit 2 ;;
esac

case "$ARM" in
  # a/b 臂均已单体化：LIO 主干与视觉支路同一进程，不再单独起 super_lio_node
  a) NODE_PKG=super_livo_visual_a; NODE_EXE=visual_a_app; VCFG=$A_CFG; OWN=/super_livo_visual_a/odom ;;
  b) NODE_PKG=super_livo_visual_b; NODE_EXE=visual_b_app; VCFG=$B_CFG; OWN=/super_livo_visual_b/odom ;;
  sl) OWN=/lio/odom ;;
  fl2) OWN=/aft_mapped_to_init ;;
  *) echo "未知臂 $ARM"; exit 2 ;;
esac
[ "$ARM" = "fl2" ] && [ "$FL2_MODE" = "none" ] && { echo "[skip] $SEQ 不支持官方 FL2（雷达为 PointCloud2）"; exit 0; }

# 图像时间补偿：move 用 move_ros2（图像 header 为主机时钟），A/B 的 yaml 是按
# move_livoxclk 写的 0.0，这里按实测差值覆盖，否则 t_img 会落到 2026 年。
VOVER=()
[ -n "${MOVE_IMG_OFF:-}" ] && [ "$ARM" != "sl" ] && [ "$ARM" != "fl2" ] && \
  VOVER=(-p super_livo_visual.img_time_offset:=$MOVE_IMG_OFF)
# 序列级覆盖（如 bright 的 1280x1024 内参）：只对 A/B 臂生效
if { [ "${ARM}" = "a" ] || [ "${ARM}" = "b" ]; } && [ "${#VOVER_EXTRA[@]}" -gt 0 ]; then
  VOVER+=("${VOVER_EXTRA[@]}")
fi
# b 臂专属序列级默认（如 bright 的染色锚定）：显式 B_PHOTO_MAP=0 时跳过
if [ "${ARM}" = "b" ] && [ "${#BVOVER_EXTRA[@]}" -gt 0 ] && \
   [ "${B_PHOTO_MAP:-1}" != "0" ]; then
  VOVER+=("${BVOVER_EXTRA[@]}")
fi
# VIS_OVER：临时实验用的透传参数串，如
#   VIS_OVER="-p super_livo_visual.runtime.mode:=visual-debug -p super_livo_visual.update.enable:=true"
if [ -n "${VIS_OVER:-}" ]; then
  # shellcheck disable=SC2206
  VOVER+=(${VIS_OVER})
fi

mkdir -p "$OUT"
# banner4 的 FL2 配置拷自 config/move_fl2.yaml（同 rig 同标定），仅换本序列实测 img_time_offset
if [[ "$SEQ" == banner4* ]] && [ "$ARM" = "fl2" ]; then
  sed "s/img_time_offset: .*/img_time_offset: -205899321.3040/" \
    "$REPO/config/move_fl2.yaml" > "$FL2_CFG"
fi
rm -rf "$OUT/odom" "$OUT/pcd" "$OUT/latency.csv" "$OUT/meta.txt" "$OUT/done"

# ---------------- 互斥锁 + 环境 ----------------
LOCK=/tmp/ros_batch.lock
exec 9>"$LOCK"
flock -n 9 || { echo "拒绝启动：$LOCK 被占用（禁止并行）"; exit 1; }

# ---------------- 上一臂残留清理 ----------------
# 必须在 ros_batch_guard 之前：guard 见到任何 ROS 节点就拒绝启动，而它拒绝的
# 往往正是上一臂泄漏的孤儿（rtk/a 的 republish 真身没被杀，rtk/b、rtk/fl2
# 四连拒就是这么来的）。此刻锁已在手上，别的跑批进不来，场上的都是孤儿，可安全清理。
#
# 为什么必须清干净：
#   1) 泄漏的参与者仍占着 FastDDS 共享内存端口，新参与者 init_port 失败
#      （rec.log 里 "open_and_lock_file failed"）→ 该臂主干 lidar_buf=0、
#      frame_num=0，整段 0 odom（retail/b 连续两轮 0 odom 就是这么来的）；
#   2) 黑板「看得见但不应答」→ FL2 构造期 SyncParametersClient 卡死/抛
#      "Camera model not correctly specified."。
# 注意 comm 被截断成 15 字符（parameter_black），pkill -x 匹配不到，只能按命令行匹配。
# republish 要匹配 ros2 run 的**真身** /opt/ros/humble/lib/image_transport/republish：
# ros2 run 只是个 wrapper，杀 wrapper 不会带走它 spawn 的子进程。
LEFTOVER_RE='/demo_nodes_cpp/parameter_[b]lackboard|super_lio_node|visual_a_app|visual_a_node|visual_b_app|visual_b_node|fastlivo_mapping|latency_probe|image_transport[/ ]republish|ros2 bag play|ros2 bag record'
pkill -f "$LEFTOVER_RE" 2>/dev/null
for _ in $(seq 1 15); do
  pgrep -f "$LEFTOVER_RE" > /dev/null || break
  sleep 1
done
pkill -9 -f "$LEFTOVER_RE" 2>/dev/null
sleep 1

rm -f /dev/shm/fastrtps_* /dev/shm/fast_datachannel_* /dev/shm/sem.fastrtps_* 2>/dev/null

source "$REPO/tools/ros_batch_guard.sh"

source /opt/ros/humble/setup.bash
source /home/ywj/git/3d_dog_navi_ros2/install/setup.bash      # livox_ros_driver2 / gazebo? 提供 msg
if [ "$ARM" = "fl2" ]; then
  source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
else
  source /home/ywj/git/Super-LIVO/third_party/Super-LIO/install/setup.bash
  source /home/ywj/git/Super-LIVO/build/install/setup.bash
fi
export RMW_IMPLEMENTATION=${RMW_IMPL:-rmw_fastrtps_cpp}
# RMW 选择：本机（WSL2、无 root、net.core.rmem_max 仅 208 KB）用 CycloneDDS 回放
# move 时整条流被压到 4.5 Hz（60 s 仅 270 帧雷达，1x 实时性不成立）；
# 同条件下 FastDDS 为 9.9 Hz（593 帧/60 s）。四臂统一 FastDDS 保证可比。
# 也不要用 CYCLONEDDS_URI=tools/cyclone_lo.xml：绑 lo 后本机发现失败（收图 0）。
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93}
unset ROS_LOCALHOST_ONLY

# （残留清理已上移到取锁之后、guard 之前，见上方 LEFTOVER_RE）
PIDS=()

# 任何路径退出都必须收掉子进程：ros2 run 的孤儿子进程会继承锁 fd（9），
# 让后续所有跑批都「锁被占用」而整段跳过（2026-11-17 rtk 四臂就是这么全丢的）。
cleanup_children() {
  trap - EXIT
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  # ros2 run 只是 wrapper：kill wrapper 带不走它 spawn 的真身
  # （super_lio_node / republish / fastlivo_mapping…），必须按 LEFTOVER_RE 再收一遍，
  # 否则孤儿会占着 FastDDS SHM 端口，并把下一臂的 guard 直接顶回去。
  pkill -9 -f "$LEFTOVER_RE" 2>/dev/null
}
trap cleanup_children EXIT

echo "[$(date +%H:%M:%S)] $SEQ/$ARM start  bag=$(basename "$BAG") rate=$RATE smoke=$SMOKE"

# RTK 的相机是 CompressedImage：A/B 与 FL2 都订阅 raw，统一在这里转一次
# （Super-LIO 自带视觉可直接吃压缩图，不需要 republish）
if [ "${NEED_REPUB:-0}" = "1" ] && [ "$ARM" != "sl" ]; then
  ros2 run image_transport republish compressed raw --ros-args \
    -r in/compressed:=/camera/image_raw/compressed -r out:=/camera/image_raw \
    > "$OUT/repub.log" 2>&1 &
  PIDS+=($!)
  sleep 2
fi

# ---------------- 起节点 ----------------
if [ "$ARM" = "fl2" ]; then
  # retail 的官方配置来自 bag 自带的 avia.yaml + camera_pinhole.yaml，需包装成 ROS2 参数文件
  if [ "$SEQ" = "retail" ]; then
    python3 "$REPO/experiments/octvox_ablation/07a_wrap_official_cfg.py" \
      "$BAG/avia.yaml" "$FL2_CFG" "$BAG/camera_pinhole.yaml" > /dev/null 2>&1
  fi
  if [ "$FL2_MODE" = "env" ]; then
    source /home/ywj/slam_data/rtk_slam/fl2_cfg/fl2_env.sh
    FL2_ARGS=(--ros-args --params-file "$FL2_CFG")
  else  # blackboard：FL2 的 camera_loader 只从 parameter_blackboard 取 cam_model
        # （LIVMapper.cpp:220），不起黑板会直接抛
        # "Camera model not correctly specified."（move/retail 曾因此 0 odom）
    ros2 run demo_nodes_cpp parameter_blackboard --ros-args \
      --params-file "$FL2_CAM" > "$OUT/blackboard.log" 2>&1 &
    BB=$!; PIDS+=("$BB")
    sleep 3
    # 就绪检查只作提示，不作门槛：ros2 param get --no-daemon 每次都要新起进程
    # 重新做一遍 DDS 发现，机器正在收上一臂的尾时 5 s 常常发现不完 → 连续 20 次
    # 判"不应答"，而 blackboard.log 里黑板其实一直 "serving '17' parameters"。
    # 之前 retail/fl2、ntu03/fl2 就是这么在起 FL2 之前被误杀的。
    # 真正的判据是下面 FL2 有没有打印 "^scale:"。
    if timeout 10 ros2 param get --no-daemon /parameter_blackboard cam_model 2>/dev/null | grep -q Pinhole; then
      echo "[$SEQ/$ARM] 黑板已就绪"
    else
      echo "[$SEQ/$ARM] ros2 param get 未读到黑板（仅提示，继续起 FL2）"
    fi
    # vikit 的 getRemoteParam 只 wait_for_service(100 ms)（params_helper.h:117），
    # 服务没在 100 ms 内被本进程发现就静默退化成默认值 → 立即抛
    # "Camera model not correctly specified."。实测这是进程级发现竞态（黑板本身正常），
    # 故多留几秒再起节点，并对这种"秒退"重试。
    sleep 5
    FL2_ARGS=(--ros-args --params-file "$FL2_CFG" --params-file "$FL2_CAM")
  fi
  FASTLIVO_BIN=/home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping
  # 清掉上一轮残留在 FL2 Log/pcd 的落盘文件，避免本轮的 pcd 与旧文件混在一起
  rm -f /home/ywj/git/Super-LIVO/build/fastlivo2_ws/src/fast_livo/Log/pcd/*.pcd
  FL2_TRIES=3
  FL2_OK=0
  for FL2_TRY in $(seq 1 $FL2_TRIES); do
    # interval<0：不在运行中按 N 帧切片，退出时 savePCD() 一次性写
    # all_raw_points.pcd(+all_downsampled_points.pcd)（LIVMapper.cpp:725）
    # vio.visual_map_window_sec=60：官方视觉地图点永不删除且每个点持有建点帧的
    # 整幅图像金字塔（实测 ≈50 MB/s 线性增长），rtk（599 s）峰值 22.9 GB 被 OOM
    # 杀掉 → 退出时 savePCD() 不执行、该臂 0 pcd。60 s 滚动窗口只为控内存，
    # 四臂统一口径都用这条参数。
    "$FASTLIVO_BIN" "${FL2_ARGS[@]}" \
      -p evo.seq_name:="${SEQ}_${ARM}" -p pcd_save.pcd_save_en:=true -p pcd_save.interval:=-1 \
      -p vio.visual_map_window_sec:=60.0 \
      > "$OUT/node.log" 2>&1 &
    NODE_PID=$!
    # 成功判定用相机参数是否真的取到：PinholeCamera 构造后立刻打印 "scale: ..."，
    # 失败是构造期抛异常秒退。只看进程活着会把"还在等黑板"误判成成功。
    for _ in $(seq 1 25); do
      if grep -q '^scale:' "$OUT/node.log" 2>/dev/null; then FL2_OK=1; break; fi
      kill -0 "$NODE_PID" 2>/dev/null || break
      sleep 1
    done
    [ "$FL2_OK" = "1" ] && break
    kill -9 "$NODE_PID" 2>/dev/null
    if [ "$FL2_MODE" = "env" ]; then break; fi
    echo "[$SEQ/$ARM] FL2 没取到相机内参（第 $FL2_TRY/$FL2_TRIES 次），重起黑板后重试"
    # 黑板可能已「可见但不应答」，连同 ros2 run 的子进程一起重起
    pkill -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
    sleep 1
    pkill -9 -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
    ros2 run demo_nodes_cpp parameter_blackboard --ros-args \
      --params-file "$FL2_CAM" > "$OUT/blackboard.log" 2>&1 &
    BB=$!; PIDS+=("$BB")
    # 重起后同样只等发现、不拿 ros2 param get 当门槛（原因见上）
    sleep 5
  done
  if [ "$FL2_OK" != "1" ]; then
    echo "[$SEQ/$ARM] FL2 三次都没取到相机内参，放弃本次（见 $OUT/node.log）"
    exit 1
  fi
else
  if [ "$ARM" = "sl" ]; then
    # save_interval<0：不做 500 帧切片（PCD/scans_*.pcd），改由 /map_save 服务
    # 调 saveMap() 一次性 voxel 降采样落成 map_name 单文件（livox_360.yaml 注释口径）
    # 服务名显式统一：各 SL 配置里是 /map_save_lio 或默认 /map_save（NTU.yaml），
    # 且机器上可能残留同名服务，用专属名字避免调错。
    SL_ARGS=(--ros-args --params-file "$SL_CFG"
             -p lio.map.save_map:=true -p lio.map.save_map_dir:="$OUT/pcd"
             -p lio.map.save_interval:=-1 -p lio.map.map_name:="${SEQ}_${ARM}_map.pcd"
             -p lio.ros.map_save_service_topic:=/map_save_paper)
    ros2 run super_lio super_lio_node "${SL_ARGS[@]}" > "$OUT/backbone.log" 2>&1 &
    NODE_PID=$!
  elif [ "$ARM" = "a" ] || [ "$ARM" = "b" ]; then
    # 方案 A/B 均已单体化（visual_a_app / visual_b_app）：LIO 主干与视觉支路
    # 同一进程，不再单独起 super_lio_node。两份 params-file 一起喂给同一节点；
    # SLK_CFG 与 A/B 配置的顶层都是 /** 通配块，节点名保持默认 super_lio 也能全部生效。
    APP_ARGS=(--ros-args --params-file "$SLK_CFG" --params-file "$VCFG"
              -p lio.sc_pgo.enable:=false -p lio.map.save_map:=false)
    # NTU 沿用 tools/run_ntu.sh 的退化检测设置，保证与既有 A/B 结果同口径
    if [ "$SEQ" = "ntu01" ] || [ "$SEQ" = "ntu03" ]; then
      APP_ARGS+=(-p lio.observe.degeneracy_detect_en:=true -p lio.observe.degen_trans_only:=1)
    fi
    # DEGEN=1：显式开启退化检测（bright 等 LiDAR 退化场景实验用）
    [ "${DEGEN:-0}" = "1" ] && \
      APP_ARGS+=(-p lio.observe.degeneracy_detect_en:=true -p lio.observe.degen_trans_only:=1)
    # PHOTO=1：方案 C 关键帧光度直接法（SuperLIO 内，残差进 ESKF）
    [ "${PHOTO:-0}" = "1" ] && \
      APP_ARGS+=(-p lio.observe.photo_en:=true)
    # PHOTO_IVAL：远参考最小间隔（s）；默认 0.3，屏幕曝光剧烈序列可调小
    [ -n "${PHOTO_IVAL:-}" ] && \
      APP_ARGS+=(-p lio.observe.photo_kf_interval:="$PHOTO_IVAL")
    # PHOTO_W / PHOTO_EMAX：残差总权重 / |e| 硬门控（灰度级）
    [ -n "${PHOTO_W:-}" ] && \
      APP_ARGS+=(-p lio.observe.photo_weight:="$PHOTO_W")
    [ -n "${PHOTO_EMAX:-}" ] && \
      APP_ARGS+=(-p lio.observe.photo_e_max:="$PHOTO_EMAX")
    # PHOTO_DEPTH=0：关闭 R1 深度可见性剔除（z-buffer + 深度一致/遮挡），
    # 用于纯光度对照；默认开（1）
    [ "${PHOTO_DEPTH:-1}" = "0" ] && \
      APP_ARGS+=(-p lio.observe.photo_depth_en:=false)
    # PHOTO_INFO_MIN：R3 弱方向门控阈值（默认 0 = 只统计不门控，P2 统计模式）
    [ -n "${PHOTO_INFO_MIN:-}" ] && \
      APP_ARGS+=(-p lio.observe.photo_info_min:="$PHOTO_INFO_MIN")
    # 端到端延时统计（[Img->VisCloud] / [Img->VisOdom]）：yaml 里默认关闭，
    # 跑批统一开启，与主干 [Lidar->Odom] 同口径写进 node.log 的 run time 报告。
    APP_ARGS+=("${VOVER[@]}" -p super_livo_visual.pcd.save_dir:="$OUT/pcd"
               -p super_livo_visual.timing:=true)
    # CAM_INTR=<yaml>：覆盖相机内参文件（如 2x2 binning 的 640x512 标定）
    [ -n "${CAM_INTR:-}" ] && \
      APP_ARGS+=(-p super_livo_visual.calib.camera_intrinsic_yaml:="$CAM_INTR")
    mkdir -p "$OUT/pcd"
    # B 单体进程收 SIGINT 后不一定能走到析构落盘（历史 §37），补一个周期落盘兜底
    [ "$ARM" = "b" ] && APP_ARGS+=(-p super_livo_visual.pcd.save_interval_sec:=20.0)
    # INJECT=1：B 视觉写回 ESKF 的对照组（b_own）。bright 的 LIO 配置里
    # super_livo_visual.inject 默认 false，不显式打开时 b 臂与 a 臂同口径、无自身修正。
    [ "$ARM" = "b" ] && [ "${INJECT:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.inject:=true)
    # B_INJECT_MAX_DT：放宽注入时差门（秒）。bright 实测视觉约束平均迟到 ~104ms，
    # 默认 0.1 会把 ~98% 约束按过期拒掉（生效仅 10/647）。
    [ "$ARM" = "b" ] && [ "${INJECT:-0}" = "1" ] && [ -n "${B_INJECT_MAX_DT:-}" ] && \
      APP_ARGS+=(-p super_livo_visual.inject_max_dt:=$B_INJECT_MAX_DT)
    # B_PHOTO_MAP=1：B 臂染色管线地图锚定（移植自 A 臂 color.photo_map_anchor，
    # 每帧先用当前图像与灰度锚点地图做直接法对齐，精修位姿同时用于取色与建图）
    [ "$ARM" = "b" ] && [ "${B_PHOTO_MAP:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.color.photo_map_anchor:=true)
    # B_ANCHOR_PCD=<path>：两遍法第二遍，冻结第一遍彩色地图作为锚点
    [ "$ARM" = "b" ] && [ -n "${B_ANCHOR_PCD:-}" ] && \
      APP_ARGS+=(-p "super_livo_visual.color.photo_anchor_pcd:=${B_ANCHOR_PCD}")
    # OWN_COLOR=1：着色改用统一估计器修正后的位姿（默认仍用 lio/odom，与旧行为一致）
    [ "${OWN_COLOR:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.color.use_own_odom:=true)
    # A_FORCE_VIS=1：A 臂强制让视觉参与更新（bright 墙面场景 LIO 判健康，
    # 默认门控恒为 TrackingOnly、视觉权重 0，等于没注入）。同时放宽两道质量门：
    #   * min_spread 0.15→0.10（实测特征散布 0.142~0.145，原阈值整帧误拒）
    #   * max_reprojection_rmse 3.0→5.0（实测 2.4~3.7 px）
    [ "$ARM" = "a" ] && [ "${A_FORCE_VIS:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.gate.assist_degeneracy:=0.0
                 -p super_livo_visual.gate.min_spread:=0.10
                 -p super_livo_visual.gate.max_reprojection_rmse:=5.0)
    # A_STRONG_VIS=1：在 A_FORCE_VIS 基础上加大视觉权重、放松 LiDAR 先验
    [ "$ARM" = "a" ] && [ "${A_STRONG_VIS:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.gate.assist_weight:=0.8
                 -p super_livo_visual.update.prior_rot_sigma:=0.01
                 -p super_livo_visual.update.prior_pos_sigma:=0.03)
    # A_OUTLIER=1：着色端体素邻域密度剪枝（落盘前，压制稀疏悬浮杂点，默认关）
    # A_OUTLIER_MIN_NB：3x3x3 邻域(2cm 体素)总点数阈值（默认 6）
    [ "$ARM" = "a" ] && [ "${A_OUTLIER:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.color.voxel_outlier_filter:=true)
    [ "$ARM" = "a" ] && [ -n "${A_OUTLIER_MIN_NB:-}" ] && \
      APP_ARGS+=(-p super_livo_visual.color.voxel_outlier_min_nb:=$A_OUTLIER_MIN_NB)
    # A_INJECT=1：把视觉修正实时写回 Super-LIO 的 ESKF（默认关）。
    # 同时关掉 pipeline 自身的 reinject，避免修正被 apply 两次。
    if [ "$ARM" = "a" ] && [ "${A_INJECT:-0}" = "1" ]; then
      APP_ARGS+=(-p super_livo_visual.inject:=true
                 -p super_livo_visual.inject_max_dt:=${A_INJECT_MAX_DT:-0.15}
                 -p super_livo_visual.inject_sigma_rot_deg:=${A_INJECT_SIG_ROT:-0.1}
                 -p super_livo_visual.inject_sigma_pos:=${A_INJECT_SIG_POS:-0.005}
                 -p super_livo_visual.update.reinject:=false)
    fi
    # A_PHOTO_REFINE=1：着色前用当前图像对位姿做帧间光度精修（姿态 3 DoF）。
    [ "$ARM" = "a" ] && [ "${A_PHOTO_REFINE:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.color.photo_refine:=true)
    # A_PHOTO_REFINE_GEO=1：精修位姿同时也用于建图（默认只用它取色）
    [ "$ARM" = "a" ] && [ "${A_PHOTO_REFINE_GEO:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.color.photo_refine_geometry:=true)
    # A_PCD_SHARD=10：彩色地图每 10 s 落一片，供按时间分段的互相关评估
    [ "$ARM" = "a" ] && [ -n "${A_PCD_SHARD:-}" ] && \
      APP_ARGS+=(-p "super_livo_visual.pcd.shard_interval_sec:=${A_PCD_SHARD}.0")
    # A_PHOTO_TAU=0.2：修正量 EMA 时间常数（秒），越小越接近用瞬时修正
    [ "$ARM" = "a" ] && [ -n "${A_PHOTO_TAU:-}" ] && \
      APP_ARGS+=(-p "super_livo_visual.color.photo_ema_tau:=${A_PHOTO_TAU}")
    # A_PHOTO_MAP=1：光度对齐参考改为已累积彩色地图（地图锚定）
    [ "$ARM" = "a" ] && [ "${A_PHOTO_MAP:-0}" = "1" ] && \
      APP_ARGS+=(-p super_livo_visual.color.photo_map_anchor:=true)
    # A_ANCHOR_PCD=<path>：两遍法第二遍，冻结第一遍彩色地图作为锚点
    [ "$ARM" = "a" ] && [ -n "${A_ANCHOR_PCD:-}" ] && \
      APP_ARGS+=(-p "super_livo_visual.color.photo_anchor_pcd:=${A_ANCHOR_PCD}")
    ros2 run "$NODE_PKG" "$NODE_EXE" "${APP_ARGS[@]}" > "$OUT/node.log" 2>&1 &
    NODE_PID=$!
  else
    echo "[$SEQ/$ARM] 未知臂"; exit 2
  fi
fi
PIDS+=("$NODE_PID")

# 等节点就绪（DDS 发现 + 首帧前初始化）
sleep 8
if ! kill -0 "$NODE_PID" 2>/dev/null; then
  echo "[$SEQ/$ARM] 节点启动失败，日志尾部："; tail -25 "$OUT/node.log" 2>/dev/null || tail -25 "$OUT/backbone.log"
  exit 1
fi

# ---------------- 探针 + 录 odom ----------------
# 用 C++ 探针（tools/latency_probe_cpp）：generic subscription 拿序列化字节，
# 只读 12 字节 header.stamp，单帧开销亚微秒级。Python 版探针在重负载序列上
# 自身会滞后（lidar recv−stamp 抖动 41 s、odom 90~110 s，algo 出现负值）。
PROBE_BIN=$REPO/build/install/latency_probe_cpp/lib/latency_probe_cpp/latency_probe
if [ ! -x "$PROBE_BIN" ]; then
  echo "缺少探针 $PROBE_BIN（先 colcon build --packages-select latency_probe_cpp）"; exit 1
fi
"$PROBE_BIN" --lidar-topic "$LIDAR" --lidar-type "$LIDAR_TYPE" \
  --odom-topic "$OWN" --out "$OUT/latency.csv" > "$OUT/probe.log" 2>&1 &
PROBE=$!; PIDS+=("$PROBE")

ros2 bag record -o "$OUT/odom" "$OWN" > "$OUT/rec.log" 2>&1 &
REC=$!; PIDS+=("$REC")
sleep 3

# ---------------- 播包 ----------------
PLAY_ARGS=(--rate "$RATE" --disable-keyboard-controls)
PLAY_BAG=$BAG
[ "$ARM" = "fl2" ] && PLAY_BAG=$FL2_BAG
if [ "$SMOKE" -gt 0 ]; then
  timeout "$SMOKE" ros2 bag play "$PLAY_BAG" "${PLAY_ARGS[@]}" --topics $PLAY_TOPICS < /dev/null > "$OUT/play.log" 2>&1
else
  ros2 bag play "$PLAY_BAG" "${PLAY_ARGS[@]}" --topics $PLAY_TOPICS < /dev/null > "$OUT/play.log" 2>&1
fi
echo "[$(date +%H:%M:%S)] 播完，收尾"

# ---------------- 收尾 ----------------
sleep 3
kill -INT "$REC" 2>/dev/null; sleep 4; kill -9 "$REC" 2>/dev/null
kill -INT "$PROBE" 2>/dev/null; sleep 2; kill -9 "$PROBE" 2>/dev/null

if [ "$ARM" = "fl2" ]; then
  kill -INT "$NODE_PID" 2>/dev/null
  # FL2 退出时才 savePCD（千万点级要几分钟）
  for _ in $(seq 1 180); do kill -0 "$NODE_PID" 2>/dev/null || break; sleep 2; done
  kill -9 "$NODE_PID" 2>/dev/null
  mkdir -p "$OUT/pcd"
  mv /home/ywj/git/Super-LIVO/build/fastlivo2_ws/src/fast_livo/Log/pcd/*.pcd "$OUT/pcd"/ 2>/dev/null
  # 只留最终一个 pcd：interval<0 时 FL2 写 all_raw_points.pcd（img_en 时是彩色全量）
  # 与 all_downsampled_points.pcd（体素降采样）。保留全量并统一命名，其余删除。
  if [ -f "$OUT/pcd/all_raw_points.pcd" ]; then
    mv -f "$OUT/pcd/all_raw_points.pcd" "$OUT/pcd/${SEQ}_${ARM}_map.pcd"
  elif [ -f "$OUT/pcd/all_downsampled_points.pcd" ]; then
    mv -f "$OUT/pcd/all_downsampled_points.pcd" "$OUT/pcd/${SEQ}_${ARM}_map.pcd"
  fi
  for f in "$OUT/pcd"/*.pcd; do
    [ -e "$f" ] || continue
    [ "$(basename "$f")" = "${SEQ}_${ARM}_map.pcd" ] || rm -f "$f"
  done
  # 位姿文件（FL2 自带）
  find /home/ywj/git/Super-LIVO/build/fastlivo2_ws/src/fast_livo/Log -name "*${SEQ}_${ARM}*.txt" -newermt "-2 hours" \
    -exec mv {} "$OUT"/ \; 2>/dev/null
  # 黑板是 ros2 run 起的，父进程 kill 后子进程会活着并占用 /parameter_blackboard，
  # 下一轮同名服务就会「可见但不应答」→ 按可执行路径连子进程一起收掉。
  pkill -f '/demo_nodes_cpp/parameter_[b]lackboard' 2>/dev/null
else
  # SL 臂：save_interval<0 时地图只在 /map_save 服务里一次性 voxel 降采样落盘
  # （SuperLIO::saveMap()，super_lio.cpp:1223-1245），必须在节点还活着时调用，
  # 否则本臂没有任何 pcd 产物。
  if [ "$ARM" = "sl" ]; then
    echo "[$(date +%H:%M:%S)] /map_save_paper 合并落盘（全量地图 voxel 降采样，可能数十秒）"
    timeout 600 ros2 service call /map_save_paper std_srvs/srv/Trigger "{}" > "$OUT/map_save.log" 2>&1 \
      || echo "[$SEQ/$ARM] /map_save_paper 调用失败，见 $OUT/map_save.log"
  fi
  # ros2 run 的 wrapper 与真正的节点是父子两个进程：只 kill wrapper 会留下孤儿节点
  # （实测方案A节点在下一轮启动时被 guard 拦下）。按可执行名精确收尾。
  if [ "$ARM" = "sl" ]; then EXE=super_lio_node; else EXE=$NODE_EXE; fi
  pkill -INT -x "$EXE" 2>/dev/null
  for _ in $(seq 1 40); do pgrep -x "$EXE" >/dev/null || break; sleep 2; done
  pkill -9 -x "$EXE" 2>/dev/null
  [ "$ARM" != "sl" ] && pkill -9 -x super_lio_node 2>/dev/null
fi
for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
sleep 2

# SL 的 SC-PGO 还会按帧写 Scans/（每帧一个 pcd）与 PCD/ 分片、odom_poses.txt。
# 产物只保留一次性合并的 map 单文件，逐帧分片全部删掉，轨迹挪到臂目录。
if [ "$ARM" = "sl" ]; then
  rm -rf "$OUT/pcd/Scans" "$OUT/pcd/PCD"
  [ -f "$OUT/pcd/odom_poses.txt" ] && mv -f "$OUT/pcd/odom_poses.txt" "$OUT/odom_poses.txt"
fi

# 产物校验：每个臂必须只留一个最终 PCD（A/B 为节点自带的 *_colored.pcd）
PCD_N=$(find "$OUT/pcd" -name '*.pcd' 2>/dev/null | wc -l)
if [ "$PCD_N" != "1" ]; then
  echo "[$SEQ/$ARM] 警告：$OUT/pcd 下有 $PCD_N 个 pcd（预期 1）"
  find "$OUT/pcd" -name '*.pcd' 2>/dev/null | head
fi

{
  echo "seq=$SEQ arm=$ARM"
  echo "bag=$PLAY_BAG"
  echo "topics=$PLAY_TOPICS"
  echo "rmw=$RMW_IMPLEMENTATION domain=$ROS_DOMAIN_ID rate=$RATE smoke=$SMOKE"
  echo "start_out=$OUT"
  echo "odom_topic=$OWN"
  echo "odom_rows=$(ros2 bag info "$OUT/odom" 2>/dev/null | grep -i 'Messages:' | grep -o '[0-9]\+' | head -1)"
  echo "latency_lines=$(wc -l < "$OUT/latency.csv" 2>/dev/null)"
  echo "pcd=$(du -sh "$OUT/pcd" 2>/dev/null | cut -f1) files=$(ls "$OUT/pcd"/*.pcd 2>/dev/null | wc -l)"
  echo "end=$(date -Is)"
} > "$OUT/meta.txt"
cat "$OUT/meta.txt"
# 失败门控：0 条 odom 说明该臂没跑起来（如 FL2 缺相机内参直接 abort），
# 不写 done，断点续跑时会自动重试；否则会被误判为已完成而永久跳过。
ODOM_N=$(sed -n 's/^odom_rows=\([0-9]*\).*/\1/p' "$OUT/meta.txt")
if [ "${ODOM_N:-0}" = "0" ]; then
  echo "[$SEQ/$ARM] 0 条 odom，未写 done；修复后 FORCE=1 重跑"
  exit 1
fi
# B 臂硬校验：一条 IMU 都没收到时，B 节点只能退化成"跟随 lio/odom"（不是紧耦合结果）。
# 批量跑批实测出现过 IMU 投递偶发失效，该次 path 1.33 m（单独重跑 9.77 m）。
# 判据用初始化日志行，它只在 imu_buffer_ 非空时打印；不写 done，断点续跑会自动重跑。
if [ "$ARM" = "b" ] && ! grep -q 'IMU 加计归一化' "$OUT/node.log" 2>/dev/null; then
  echo "[$SEQ/$ARM] 未收到 IMU（node.log 无「IMU 加计归一化」），该次不是有效 B 结果，未写 done"
  exit 1
fi
[ "$SMOKE" -gt 0 ] && touch "$OUT/smoke"
[ "$SMOKE" -gt 0 ] || touch "$DONE"
echo "[$(date +%H:%M:%S)] $SEQ/$ARM done"
