#!/usr/bin/env python3
"""Record native FL2 body clouds with exact scan timestamps.

Subscribes to /cloud_registered_body (LiDAR-frame deskewed cloud) and stores
compact XYZ NPZ plus a JSONL index. No images or global map are copied.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class ScanRecorder(Node):
    def __init__(self, topic, out, il_translation):
        super().__init__("fl2_native_scan_recorder")
        self.out = out
        self.t_il = np.asarray(il_translation, dtype=np.float64).reshape(3)
        self.points_dir = out / "points"
        self.points_dir.mkdir(parents=True, exist_ok=False)
        self.index_path = (out / "frames.jsonl").open("w", buffering=1)
        self.count = 0
        qos = QoSProfile(depth=20)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.history = HistoryPolicy.KEEP_LAST
        self.sub = self.create_subscription(PointCloud2, topic, self.on_cloud, qos)
        self.get_logger().info(f"recording {topic} -> {out}")

    def on_cloud(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        cloud = point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True)
        points = np.column_stack([
            np.asarray(cloud["x"], dtype=np.float64),
            np.asarray(cloud["y"], dtype=np.float64),
            np.asarray(cloud["z"], dtype=np.float64)])
        if not len(points):
            return
        sequence = self.count
        # Native body cloud is in LiDAR frame; FL2 T_il is identity rotation
        # with the configured translation. Store IMU-frame body points so the
        # common evaluator can apply T_wi and T_ic exactly as for LioFrame.
        points = points + self.t_il[None, :]
        np.savez_compressed(self.points_dir / f"{sequence:08d}.npz", body=points)
        T_il = np.eye(4)
        T_il[:3, 3] = self.t_il
        entry = {"sequence": sequence, "pose_time": stamp,
                 "image_cut_time": stamp, "point_count": len(points),
                 "frame_id": msg.header.frame_id,
                 "has_extrinsic_il": True,
                 "extrinsic_il": T_il.reshape(-1).tolist(),
                 "file": f"points/{sequence:08d}.npz"}
        self.index_path.write(json.dumps(entry) + "\n")
        self.count += 1
        if self.count % 20 == 0:
            self.get_logger().info(f"saved={self.count} stamp={stamp:.6f}")

    def close(self):
        self.index_path.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/cloud_registered_body")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--t-il", type=float, nargs=3, default=[0.04165, 0.02326, -0.0284])
    args, ros_args = ap.parse_known_args()
    if args.out.exists():
        raise SystemExit(f"refusing to overwrite {args.out}")
    args.out.mkdir(parents=True)
    rclpy.init(args=ros_args)
    node = ScanRecorder(args.topic, args.out, args.t_il)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.get_logger().info(f"saved={node.count}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
