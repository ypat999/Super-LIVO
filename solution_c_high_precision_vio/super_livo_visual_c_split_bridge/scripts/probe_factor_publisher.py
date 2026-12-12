#!/usr/bin/env python3
"""Publish one deterministic C-style reprojection factor for host probes.

The caller supplies the host image-cut stamp and T_wi. Points are generated
at that pose with pixels exactly matching it, so the first factor has zero
residual and must be reported as zero_residual, not applied. A second factor
uses the same fixed points but pixels shifted 20 px to produce a bounded,
nonzero correction. This proves the real ROS subscription/update path without
requiring C VIO to produce a valid snapshot.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from fast_livo_split_msgs.msg import VisualFactor, VisualObservation


def pose_msg(x, y, z):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    p.orientation.w = 1.0
    return p


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/lio/c/visual_factor")
    parser.add_argument("--stamp", type=float, required=True)
    parser.add_argument("--frame", default="imu", choices=["imu", "lidar"])
    parser.add_argument("--shift-px", type=float, default=20.0)
    parser.add_argument("--sequence", type=int, default=9001)
    parser.add_argument("--repeat", type=int, default=1)
    args = parser.parse_args()
    rclpy.init()
    node = Node("c_split_factor_probe")
    pub = node.create_publisher(VisualFactor, args.topic, 10)
    time.sleep(1.0)

    for repeat in range(args.repeat):
        msg = VisualFactor()
        msg.schema_version = VisualFactor.SCHEMA_VERSION
        msg.sequence = args.sequence + repeat
        msg.source = "c-host-rays"
        msg.stamp = args.stamp
        msg.kind = VisualFactor.KIND_REPROJECTION_M
        msg.body_frame = args.frame
        msg.pose_wb = pose_msg(0, 0, 0)
        msg.pose_bc = pose_msg(0, 0, 0)
        msg.fx = msg.fy = 500.0
        msg.cx, msg.cy = 320.0, 256.0
        msg.quality = 1.0
        msg.max_age_s = 10.0
        msg.min_observations = 4
        for i in range(8):
            x = 0.15 * (i % 4) - 0.25
            y = 0.08 * (i // 4) - 0.04
            z = 5.0 + 0.2 * (i % 3)
            obs = VisualObservation()
            obs.point_id = i + 1
            obs.stamp = args.stamp
            obs.host_stamp = args.stamp
            obs.point_w.x, obs.point_w.y, obs.point_w.z = x, y, z
            obs.u = 500.0 * x / z + 320.0 + (args.shift_px if repeat == 0 else 0.0)
            obs.v = 500.0 * y / z + 256.0
            obs.variance = 0.25
            obs.weight = 1.0
            obs.valid = True
            msg.observations.append(obs)
        pub.publish(msg)
        print(f"published seq={msg.sequence} stamp={msg.stamp} rows={len(msg.observations)}")
        time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
