#!/usr/bin/env python3
"""Wait for a real LioFrame and publish a bounded synthetic host factor.

The virtual camera is aligned with the host body frame (pose_bc=I). This
proves the real ROS subscription and state-update path, but is not a physical
camera-extrinsic validation.
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from fast_livo_split_msgs.msg import LioFrame, VisualFactor, VisualObservation


def quat_matrix(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([
        [1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1 - 2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x+y*y)]])


class Probe(Node):
    def __init__(self, args):
        super().__init__("c_split_live_probe")
        self.args = args
        self.latest = None
        frame_qos = QoSProfile(depth=10)
        # Both FL2 and the Super split bridge publish best-effort LioFrame.
        frame_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.sub = self.create_subscription(LioFrame, args.frame_topic, self.on_frame, frame_qos)
        self.pub = self.create_publisher(VisualFactor, args.factor_topic, 10)

    def on_frame(self, msg):
        if self.latest is None:
            self.get_logger().info("first frame received")
        self.latest = msg


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--frame-topic", default="/lio/c_fl2/frame")
    p.add_argument("--factor-topic", default="/lio/c/visual_factor")
    p.add_argument("--body-frame", default="imu", choices=["imu", "lidar"])
    p.add_argument("--timeout", type=float, default=120.0)
    p.add_argument("--sequence", type=int, default=9100)
    p.add_argument("--stamp", type=float, default=0.0,
                   help="fixed host stamp; requires --translation and --no-frame")
    p.add_argument("--no-frame", action="store_true")
    p.add_argument("--translation", type=float, nargs=3, default=[0.0, 0.0, 0.0])
    p.add_argument("--shift-px", type=float, default=20.0)
    p.add_argument("--repeat-publish", type=int, default=5)
    p.add_argument("--override-stamp", type=float, default=None,
                   help="diagnostic only: replace factor/observation stamps after "
                        "building points from the latest real LioFrame")
    args = p.parse_args()
    rclpy.init()
    node = Probe(args)
    start = time.time()
    while (not args.no_frame and rclpy.ok() and node.latest is None and
           time.time() - start < args.timeout):
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.latest is None and not args.no_frame:
        raise SystemExit("no LioFrame before timeout")

    if args.no_frame:
        if args.stamp <= 0:
            raise SystemExit("--stamp is required with --no-frame")
        R_wb = np.eye(3)
        t_wb = np.asarray(args.translation, dtype=float)
        stamp = args.stamp
    else:
        msg = node.latest
        state = msg.state
        pose = state.odom.pose.pose
        R_wb = quat_matrix(pose.orientation)
        t_wb = np.array([pose.position.x, pose.position.y, pose.position.z])
        if args.body_frame == "lidar":
            if not state.has_extrinsic_il or len(state.extrinsic_il) != 16:
                raise SystemExit("lidar probe requires valid T_il")
            T_il = np.asarray(state.extrinsic_il).reshape(4, 4)
            R_wi = R_wb.copy()
            t_wi = t_wb.copy()
            R_wb = R_wi @ T_il[:3, :3]
            t_wb = t_wi + R_wi @ T_il[:3, 3]
        stamp = state.odom.header.stamp.sec + state.odom.header.stamp.nanosec * 1e-9
    factor = VisualFactor()
    factor.schema_version = VisualFactor.SCHEMA_VERSION
    factor.sequence = args.sequence
    factor.source = "c-host-rays"
    factor.stamp = stamp
    factor.kind = VisualFactor.KIND_REPROJECTION_M
    factor.body_frame = args.body_frame
    factor.pose_bc.orientation.w = 1.0
    factor.fx = factor.fy = 500.0
    factor.cx, factor.cy = 320.0, 256.0
    factor.quality = 1.0
    factor.max_age_s = 10.0
    factor.min_observations = 4
    for i in range(8):
        x = 0.10 * (i % 4) - 0.15
        y = 0.06 * (i // 4) - 0.03
        z = 5.0 + 0.2 * (i % 3)
        p_w = R_wb @ np.array([x, y, z]) + t_wb
        obs = VisualObservation()
        obs.point_id = i + 1
        obs.stamp = stamp
        obs.host_stamp = stamp
        obs.point_w.x, obs.point_w.y, obs.point_w.z = p_w
        obs.u = 500.0 * x / z + 320.0 + args.shift_px
        obs.v = 500.0 * y / z + 256.0
        obs.variance = 0.25
        obs.weight = 1.0
        obs.valid = True
        factor.observations.append(obs)
    if args.override_stamp is not None:
        stamp = args.override_stamp
        factor.stamp = stamp
        factor.header.stamp.sec = int(stamp)
        factor.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
        for obs in factor.observations:
            obs.stamp = stamp
            obs.host_stamp = stamp
    for _ in range(max(1, args.repeat_publish)):
        node.pub.publish(factor)
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.2)
    print(f"published live probe seq={args.sequence} stamp={stamp:.9f} body={args.body_frame}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
