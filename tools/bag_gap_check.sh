#!/usr/bin/env bash
# bag 内容缺失检查（快速版）：直接读 CDR 字节里的 header.stamp（偏移 8/12），
# 不反序列化整条消息 —— 1.3GB/120s 的 bag 约半分钟跑完。
# 适用话题类型：sensor_msgs/Image、sensor_msgs/Imu、livox_ros_driver2/CustomMsg
# （三者 header 都在消息最前，ROS2 CDR 布局一致：encap(4)+sec i32(4)+nsec u32(4)+...）。
# 其他消息类型自动回退到 rclpy 反序列化（慢但通用）。
# 在板上执行:
#   ./bag_gap_check.sh <bag目录> [gap阈值ms]
#   ./bag_gap_check.sh FAST-Calib/calib_data/xxx
#   ./bag_gap_check.sh /path/to/bag 200      # 显式阈值（默认 2.5×中位间隔）
# 输出（每话题）: count / span / median_dt / p95 / max_dt / est_missing / 缺口位置列表
set -e
BAG="${1:?用法: bag_gap_check.sh <bag目录> [gap阈值ms]}"
THRESH_MS="${2:-0}"
source /opt/ros/humble/setup.bash
for s in /home/ztl/PointPanoramaTex/livox_driver2/install/setup.bash; do
  [[ -f "$s" ]] && source "$s" && break
done
BAG_PATH="$BAG" GAP_THRESH="$THRESH_MS" python3 - <<'PYEOF'
import os, struct, statistics, rosbag2_py

bag = os.environ["BAG_PATH"]
user_thresh = float(os.environ.get("GAP_THRESH", "0") or 0)
sid = "mcap" if any(f.endswith(".mcap") for _, _, fs in os.walk(bag) for f in fs) else "sqlite3"
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=sid),
       rosbag2_py.ConverterOptions("", ""))
meta = r.get_metadata()
tmap = {t.topic_metadata.name: t.topic_metadata.type for t in meta.topics_with_message_count}
st0 = meta.starting_time
start = st0.nanoseconds * 1e-9 if st0 is not None else None
FAST = ("sensor_msgs/msg/Image", "sensor_msgs/msg/Imu",
        "livox_ros_driver2/msg/CustomMsg")

slow_types = set()
stamps = {}
while r.has_next():
    topic, data, _ = r.read_next()
    t = tmap.get(topic)
    if t is None or len(data) < 16:
        continue
    if t in FAST:
        sec, nsec = struct.unpack_from("<iI", data, 4)
        stamps.setdefault(topic, []).append(sec + nsec * 1e-9)
    else:
        slow_types.add(t)
        stamps.setdefault(topic, [])

if slow_types:  # 回退：非标准类型反序列化补读
    from rclpy.serialization import deserialize_message
    from importlib import import_module
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=sid),
           rosbag2_py.ConverterOptions("", ""))
    while r.has_next():
        topic, data, _ = r.read_next()
        t = tmap.get(topic)
        if t in slow_types:
            pkg, name = t.split("/")[0], t.split("/")[-1]
            cls = getattr(import_module(f"{pkg}.msg"), name)
            st = deserialize_message(data, cls).header.stamp
            stamps[topic].append(st.sec + st.nanosec * 1e-9)

if start is None and stamps:
    start = min(v[0] for v in stamps.values() if v)

dur0 = meta.duration
dur_s = dur0.nanoseconds * 1e-9 if hasattr(dur0, "nanoseconds") else dur0.total_seconds()
print(f"bag={bag} storage={sid} duration={dur_s:.2f}s")
for topic, ts in sorted(stamps.items()):
    if len(ts) < 3:
        print(f"\n== {topic}: 仅 {len(ts)} 条，无法分析"); continue
    ts.sort()
    dts = [b - a for a, b in zip(ts, ts[1:])]
    med = statistics.median(dts)
    thresh = user_thresh / 1000 if user_thresh > 0 else max(med * 2.5, med + 0.005)
    dur = ts[-1] - ts[0]
    est_missing = max(0, round(dur / med) - (len(ts) - 1))
    p95 = sorted(dts)[int(len(dts) * 0.95)]
    print(f"\n== {topic} ({tmap[topic].split('/')[-1]})")
    print(f"  count={len(ts)} span={dur:.2f}s median_dt={med*1000:.1f}ms "
          f"p95_dt={p95*1000:.1f}ms max_dt={max(dts)*1000:.1f}ms")
    print(f"  est_missing={est_missing} ({est_missing/(len(ts)+est_missing)*100:.2f}%) 阈值={thresh*1000:.0f}ms")
    gaps = [(t - ts[0], b - a) for t, a, b in zip(ts[1:], ts, ts[1:]) if b - a > thresh]
    print(f"  gaps>{thresh*1000:.0f}ms: {len(gaps)}")
    for trel, dt in gaps[:25]:
        print(f"    @{trel:6.1f}s dt={dt*1000:7.1f}ms ≈丢{round(dt/med)-1}帧")
PYEOF
