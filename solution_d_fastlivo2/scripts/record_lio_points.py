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
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs_py import point_cloud2
from fast_livo_split_msgs.msg import LioFrame


class PointRecorder(Node):
    def __init__(self, topic, out_dir, stride, max_frames, include_body_cloud=False):
        super().__init__("fl2_color_point_recorder")
        self.out_dir = out_dir
        self.frames_dir = out_dir / "points"
        self.frames_dir.mkdir(parents=True, exist_ok=False)
        self.stride = max(1, stride)
        self.max_frames = max_frames
        self.include_body_cloud = include_body_cloud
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
        body_cloud_count = 0
        body_cloud = np.empty((0, 3), np.float32)
        if self.include_body_cloud and msg.body_cloud.width * msg.body_cloud.height:
            cloud = point_cloud2.read_points(
                msg.body_cloud, field_names=("x", "y", "z"), skip_nans=True)
            body_cloud = np.column_stack([
                np.asarray(cloud["x"], dtype=np.float32),
                np.asarray(cloud["y"], dtype=np.float32),
                np.asarray(cloud["z"], dtype=np.float32)])
            body_cloud_count = len(body_cloud)
        sequence = int(msg.sequence)
        arrays = {"world": world, "body": body}
        if self.include_body_cloud:
            arrays["body_cloud"] = body_cloud
        np.savez_compressed(self.frames_dir / f"{sequence:08d}.npz", **arrays)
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
            "body_cloud_count": body_cloud_count,
            "body_cloud_frame": msg.body_cloud.header.frame_id,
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

    def close(self, exit_kind='normal', error=None):
        if self.index_path.closed:
            return
        self.index_record = {
            'received_frames': self.count, 'saved_frames': self.saved,
            'stride': self.stride, 'include_body_cloud': self.include_body_cloud,
            'exit_kind': exit_kind, 'error': error,
            'closed_cleanly': error is None,
        }
        self.index_path.write(json.dumps({'recording_summary': self.index_record}) + '\n')
        self.index_path.flush()
        self.index_path.close()
        (self.out / 'recording_complete.json').write_text(json.dumps(
            self.index_record, indent=2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/lio/fl2/frame")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--include-body-cloud", action="store_true",
                    help="also save full deskewed frame.body_cloud XYZ; "
                         "without it only the smaller map-point array is saved")
    args, ros_args = ap.parse_known_args()
    if args.out.exists():
        raise SystemExit(f"refusing to overwrite existing {args.out}")
    args.out.mkdir(parents=True)
    rclpy.init(args=ros_args)
    node = PointRecorder(args.topic, args.out, args.stride, args.max_frames,
                         include_body_cloud=args.include_body_cloud)
    exit_code = 0
    exit_kind = 'normal'
    error = None
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        exit_kind = 'signal_or_external_shutdown'
    except Exception as exc:
        exit_code = 1
        exit_kind = 'callback_or_runtime_error'
        error = f'{type(exc).__name__}: {exc}'
        try:
            node.get_logger().error(error)
        except Exception:
            pass
    finally:
        node.close(exit_kind, error)
        try:
            node.get_logger().info(f"received={node.count} saved={node.saved}")
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
