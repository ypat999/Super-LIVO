#!/usr/bin/env python3
"""Record compact per-frame LioPoint arrays for offline color reprojection.

The original images are read directly from the source bag. This recorder never
subscribes to images and stores no map/point-cloud ROS messages: each LioPoint
is reduced to float64 world/body XYZ. A JSONL index preserves sequence, pose
times, T_il and map metadata.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from fast_livo_split_msgs.msg import LioFrame


class PointRecorder(Node):
    def __init__(self, topic, out_dir, stride, max_frames):
        super().__init__("fl2_color_point_recorder")
        self.out_dir = out_dir
        self.frames_dir = out_dir / "points"
        self.frames_dir.mkdir(parents=True, exist_ok=False)
        self.stride = max(1, stride)
        self.max_frames = max_frames
        self.index_path = (out_dir / "frames.jsonl").open("w", buffering=1)
        self.count = 0
        self.saved = 0
        qos = QoSProfile(depth=20)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.history = HistoryPolicy.KEEP_LAST
        self.sub = self.create_subscription(LioFrame, topic, self.on_frame, qos)
        self.get_logger().info(f"recording {topic} -> {out_dir}")

    def on_frame(self, msg):
        self.count += 1
        if self.count % self.stride != 0:
            return
        if self.max_frames and self.saved >= self.max_frames:
            return
        n = len(msg.points)
        world = np.empty((n, 3), np.float32)
        body = np.empty((n, 3), np.float32)
        for i, p in enumerate(msg.points):
            world[i] = (p.point_w.x, p.point_w.y, p.point_w.z)
            body[i] = (p.point_b.x, p.point_b.y, p.point_b.z)
        sequence = int(msg.sequence)
        np.savez_compressed(self.frames_dir / f"{sequence:08d}.npz",
                            world=world, body=body)
        state = msg.state
        odom = state.odom
        entry = {
            "sequence": sequence,
            "source": msg.source,
            "pose_time": msg.pose_time,
            "image_cut_time": msg.image_cut_time,
            "pose_time_source": msg.pose_time_source,
            "header_stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "scan_beg_time": msg.scan_beg_time,
            "scan_end_time": msg.scan_end_time,
            "image_time": msg.image_time,
            "img_time_offset": msg.img_time_offset,
            "point_count": n,
            "map_mode": msg.map_mode,
            "state_kind": state.state_kind,
            "T_wi": {
                "p": [odom.pose.pose.position.x, odom.pose.pose.position.y,
                      odom.pose.pose.position.z],
                "q": [odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
                      odom.pose.pose.orientation.z, odom.pose.pose.orientation.w],
            },
            "has_extrinsic_il": state.has_extrinsic_il,
            "extrinsic_il": list(state.extrinsic_il),
            "file": f"points/{sequence:08d}.npz",
        }
        self.index_path.write(json.dumps(entry) + "\n")
        self.saved += 1
        if self.saved % 20 == 0:
            self.get_logger().info(f"saved={self.saved} last_seq={sequence} points={n}")

    def close(self):
        self.index_path.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/lio/fl2/frame")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=0)
    args, ros_args = ap.parse_known_args()
    if args.out.exists():
        raise SystemExit(f"refusing to overwrite existing {args.out}")
    args.out.mkdir(parents=True)
    rclpy.init(args=ros_args)
    node = PointRecorder(args.topic, args.out, args.stride, args.max_frames)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.get_logger().info(f"received={node.count} saved={node.saved}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
