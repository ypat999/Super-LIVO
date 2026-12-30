#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
用法:
  run_fl2_offline.sh livo_map --bag BAG --out DIR [--config YAML] [--camera YAML] [--rate R] [--duration S] [-- ARGS...]
  run_fl2_offline.sh recolor  --bag BAG --map-dir DIR --out DIR [--config YAML] [--camera YAML] [--rate R] [--duration S] [-- ARGS...]
  run_fl2_offline.sh full     --bag BAG --out DIR [--config YAML] [--camera YAML] [--rate R] [-- ARGS...]

说明:
  livo_map  完整 LIVO 建图并记录 VIO 位姿、逆曝光和逐任务世界点。
  recolor   不运行 LIO/VIO，仅播放图像并复用 --map-dir/log/offline/color_tasks.bin。
  full      顺序执行 livo_map 和 recolor，第二遍输出到 DIR/recolor。
  --duration 仅用于短窗口验证；正式完整 bag 不要设置。
  ARGS 为额外 ROS 参数，例如 -p publish.photometric_compensation:=true。
EOF
}

if [ $# -lt 1 ]; then usage; exit 2; fi
STAGE=$1; shift
case "$STAGE" in livo_map|recolor|full) ;; *) usage; exit 2;; esac

BAG=/home/ywj/slam_data/livo_bag/20261210_165159
CONFIG=/home/ywj/git/Super-LIVO/solution_d_fastlivo2/config/fastlivo2_mid360_hik_bin2_dense_expcorr.yaml
CAMERA=/home/ywj/slam_data/livo_bag/config/livo_cam_bin2.yaml
OUT=
MAP_DIR=
RATE=1.0
RATE_SET=0
DURATION=
ROS_ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --bag) BAG=$2; shift 2;;
    --config) CONFIG=$2; shift 2;;
    --camera) CAMERA=$2; shift 2;;
    --out) OUT=$2; shift 2;;
    --map-dir) MAP_DIR=$2; shift 2;;
    --rate) RATE=$2; RATE_SET=1; shift 2;;
    --duration) DURATION=$2; shift 2;;
    --help|-h) usage; exit 0;;
    --) shift; ROS_ARGS=("$@"); break;;
    *) echo "未知参数: $1" >&2; usage; exit 2;;
  esac
done
if [ -z "$OUT" ] || [ ! -d "$BAG" ]; then usage; exit 2; fi
if [ "$STAGE" = recolor ] && [ -z "$MAP_DIR" ]; then
  echo "recolor 需要 --map-dir（包含 color_tasks.bin 的 offline 目录）" >&2; exit 2
fi

ROOT=/home/ywj/git/Super-LIVO/third_party/FAST-LIVO2-ROS2
APP=/home/ywj/git/Super-LIVO/build/solution_d_fastlivo2_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping
set +u
source /opt/ros/humble/setup.bash
source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
source /home/ywj/git/Super-LIVO/build/solution_d_fastlivo2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-96}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}

run_stage() {
  local mode=$1 stage_out=$2 map_arg=$3 topics=$4
  shift 4
  if [ -e "$stage_out/app.log" ] || [ -e "$stage_out/run.status" ]; then
    echo "拒绝覆盖已有运行目录: $stage_out" >&2
    exit 2
  fi
  mkdir -p "$stage_out/log/pcd" "$stage_out/log/result" "$stage_out/log/offline"
  cp -n "$CONFIG" "$stage_out/config.yaml"
  cp -n "$CAMERA" "$stage_out/camera.yaml"
  ln -sfn "$stage_out/log" "$ROOT/Log"
  : > "$stage_out/run.status"

  /opt/ros/humble/lib/demo_nodes_cpp/parameter_blackboard \
    --ros-args -r __node:=parameter_blackboard --params-file "$CAMERA" \
    > "$stage_out/pb.log" 2>&1 &
  local pb=$!
  sleep 2

  "$APP" --ros-args --params-file "$CONFIG" \
    -p "offline.mode:=$mode" $map_arg \
    -p "offline.play_done_file:=$stage_out/play.done" "${ROS_ARGS[@]}" \
    > "$stage_out/app.log" 2>&1 &
  local app=$!
  echo "$stage_out APP_PID=$app" >> "$stage_out/run.status"
  sleep 8

  local stage_rate=$RATE
  if [ "$mode" = "recolor" ] && [ "$RATE_SET" -eq 0 ]; then stage_rate=0.2; fi
  local play_cmd=(ros2 bag play "$BAG" --rate "$stage_rate" --disable-keyboard-controls --topics $topics)
  "${play_cmd[@]}" > "$stage_out/play.log" 2>&1 &
  local play=$!
  local play_rc=0
  if [ -n "$DURATION" ]; then
    sleep "$DURATION"
    kill -INT "$play" 2>/dev/null || true
    for _ in $(seq 1 20); do kill -0 "$play" 2>/dev/null || break; sleep 1; done
    kill -9 "$play" 2>/dev/null || true
    wait "$play" || play_rc=$?
  else
    wait "$play" || play_rc=$?
  fi
  : > "$stage_out/play.done"
  echo "play done $(date +%T) rc=$play_rc duration=${DURATION:-full}" >> "$stage_out/run.status"

  if [ "$mode" != "recolor" ] && [ -z "$DURATION" ]; then
    # The bag has a real ~354 s recording gap. Wait for the main loop to drain
    # queued measurements instead of treating a quiet log as a stall.
    for _ in $(seq 1 240); do
      local s1 s2
      s1=$(stat -c%s "$stage_out/app.log" 2>/dev/null || echo 0)
      sleep 5
      s2=$(stat -c%s "$stage_out/app.log" 2>/dev/null || echo 0)
      [ "$s1" = "$s2" ] && break
    done
  elif [ "$mode" = "recolor" ]; then
    while kill -0 "$app" 2>/dev/null; do
      grep -aq '\[Offline\] recolor done' "$stage_out/app.log" && break
      sleep 5
    done
  fi

  local signalled_app=0
  if kill -0 "$app" 2>/dev/null; then
    kill -INT "$app" 2>/dev/null || true
    signalled_app=1
  fi
  for _ in $(seq 1 300); do kill -0 "$app" 2>/dev/null || break; sleep 1; done
  if kill -0 "$app" 2>/dev/null; then kill -9 "$app" 2>/dev/null || true; fi
  kill -9 "$pb" 2>/dev/null || true
  local app_rc=0
  wait "$app" || app_rc=$?
  wait "$pb" 2>/dev/null || true

  local complete_marker=0
  if [ "$mode" = "recolor" ]; then
    grep -aq '\[Offline\] recolor done' "$stage_out/app.log" && complete_marker=1
  else
    grep -aq '\[Offline\] map saved' "$stage_out/app.log" && complete_marker=1
  fi
  local ok=1
  [ "$app_rc" -eq 0 ] || ok=0
  [ "$complete_marker" -eq 1 ] || ok=0
  if [ -z "$DURATION" ] && [ "$play_rc" -ne 0 ]; then ok=0; fi
  local missing_images=NA
  if [ "$mode" = "recolor" ] && [ -f "$stage_out/log/offline_recolor_summary.txt" ]; then
    missing_images=$(awk '$1 == "missing_images" {print $2}' "$stage_out/log/offline_recolor_summary.txt")
  fi
  if [ "$ok" -eq 1 ] && [ "$missing_images" != "NA" ] && [ "$missing_images" != "0" ]; then
    ok=2
  fi
  if [ "$ok" -eq 1 ]; then
    echo "status=success scope=${DURATION:+duration_test}${DURATION:-full} app_rc=$app_rc play_rc=$play_rc signalled_app=$signalled_app missing_images=$missing_images" >> "$stage_out/run.status"
  elif [ "$ok" -eq 2 ]; then
    echo "status=completed_with_missing_images app_rc=$app_rc play_rc=$play_rc missing_images=$missing_images" >> "$stage_out/run.status"
  else
    echo "status=failed app_rc=$app_rc play_rc=$play_rc complete_marker=$complete_marker signalled_app=$signalled_app" >> "$stage_out/run.status"
  fi
  echo "done $(date +%T)" >> "$stage_out/run.status"
  grep -aE 'Raw point cloud data saved|\[Offline\] map saved|\[Offline\] recolor done|\[FATAL\]' \
    "$stage_out/app.log" | tail -5 | sed 's/\x1b\[[0-9;]*m//g' >> "$stage_out/run.status"
  if [ "$ok" -eq 0 ]; then
    echo "阶段失败: $stage_out (app_rc=$app_rc, play_rc=$play_rc)" >&2
    return 1
  fi
  if [ "$ok" -eq 2 ]; then
    echo "阶段完成但有缺图: $stage_out (missing_images=$missing_images)" >&2
  fi
  echo "$stage_out"
}

case "$STAGE" in
  livo_map)
    run_stage livo_map "$OUT" "" "/livox/lidar /livox/imu /left_camera/image"
    ;;
  recolor)
    run_stage recolor "$OUT" "-p offline.map_dir:=$MAP_DIR" "/left_camera/image"
    ;;
  full)
    if [ -n "$DURATION" ]; then
      echo "full 不支持 --duration；短窗测试请分别运行 livo_map 和 recolor" >&2
      exit 2
    fi
    map_out="$OUT/livo_map"
    run_stage livo_map "$map_out" "" "/livox/lidar /livox/imu /left_camera/image" || exit 1
    run_stage recolor "$OUT/recolor" "-p offline.map_dir:=$map_out/log/offline" "/left_camera/image" || exit 1
    ;;
esac
