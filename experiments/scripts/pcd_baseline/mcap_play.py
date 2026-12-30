#!/usr/bin/env python3
"""Publish LiDAR/IMU/image topics from a metadata-less MCAP bag as raw CDR.

Some livo_bag datasets only ship a raw .mcap (no rosbag2 metadata.yaml), so
`ros2 bag play <dir>` cannot be used. This player reads the MCAP summary index,
paces messages by log_time, and publishes the original CDR payloads directly
through rclpy (Publisher.publish accepts serialized bytes), avoiding Python
message decoding/construction overhead on 20k-point Livox frames.
"""
import argparse
import signal
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from mcap.reader import make_reader

from sensor_msgs.msg import Image, Imu
from livox_ros_driver2.msg import CustomMsg


TOPIC_TYPES = {
    "/livox/imu": Imu,
    "/livox/lidar": CustomMsg,
    "/left_camera/image": Image,
}


def qos(depth):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mcap", required=True)
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--topics", nargs="+", required=True)
    # 可选：把图像 header 时间戳按 t_device = scale * t_img + offset 重写到设备钟，
    # 用于只支持常量时间偏移的在线节点（如方案 B）。
    ap.add_argument("--img-time-scale", type=float, default=1.0)
    ap.add_argument("--img-time-offset", type=float, default=0.0)
    args = ap.parse_args()
    rewrite_img = (args.img_time_scale != 1.0) or (args.img_time_offset != 0.0)
    img_topics = [t for t in args.topics if "image" in t]

    rclpy.init()
    node = Node("mcap_raw_player")
    pubs = {}
    for t in args.topics:
        cls = TOPIC_TYPES.get(t, Image)
        depth = 4000 if t.endswith("imu") else (100 if t.endswith("lidar") else 300)
        pubs[t] = node.create_publisher(cls, t, qos(depth))

    stop = {"flag": False}

    def _sig(_signum, _frame):
        stop["flag"] = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    counts = {t: 0 for t in args.topics}
    t0_ns = None
    start_mono = None
    last_log = 0.0
    with open(args.mcap, "rb") as fh:
        reader = make_reader(fh)
        for _sch, ch, msg in reader.iter_messages(topics=args.topics, log_time_order=True):
            if stop["flag"]:
                break
            if t0_ns is None:
                t0_ns = msg.log_time
                start_mono = time.monotonic()
            target = start_mono + (msg.log_time - t0_ns) / 1e9 / args.rate
            now = time.monotonic()
            if target > now:
                time.sleep(target - now)
            pub_bytes = msg.data
            if rewrite_img and ch.topic in img_topics:
                buf = bytearray(pub_bytes)
                sec, nsec = struct.unpack_from("<iI", buf, 4)
                t_dev = args.img_time_scale * (sec + nsec * 1e-9) + args.img_time_offset
                total_ns = int(round(t_dev * 1e9))
                new_sec, new_nsec = divmod(total_ns, 1_000_000_000)
                struct.pack_into("<iI", buf, 4, new_sec, new_nsec)
                pub_bytes = bytes(buf)
            pubs[ch.topic].publish(bytes(pub_bytes))
            counts[ch.topic] = counts.get(ch.topic, 0) + 1
            now = time.monotonic()
            if now - last_log >= 5.0:
                last_log = now
                bag_t = (msg.log_time - t0_ns) / 1e9
                print(
                    f"[mcap_player] bag_t={bag_t:.1f}s wall={now - start_mono:.1f}s "
                    + " ".join(f"{k.split('/')[-1]}={v}" for k, v in counts.items()),
                    flush=True,
                )
    print(f"[mcap_player] DONE counts={counts}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
