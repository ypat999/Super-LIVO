#!/usr/bin/env python3
"""Publish synthetic ordered LioFrames for VIO outage/recovery tests.

Test-only D utility; these frames are not a precision LIO simulation.
"""

import argparse
import time

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import Image

from fast_livo_split_msgs.msg import LioFrame, LioPoint, LioState


def identity_pose():
    p = Pose()
    p.orientation.w = 1.0
    return p


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/test/lio/frame")
    parser.add_argument("--image-time", type=float, default=1000.0)
    parser.add_argument("--count", type=int, default=100000)
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--with-images", action="store_true",
                        help="Publish a tiny synthetic image at each frame time")
    parser.add_argument("--image-topic", default="/left_camera/image")
    parser.add_argument("--normal-points", action="store_true",
                        help="Attach a small grid of front-facing proxy points")
    parser.add_argument("--images-before-frames", type=int, default=0,
                        help="Publish this many older images before synchronized ones")
    parser.add_argument("--old-images-at-seq", type=int, default=0,
                        help="At this frame sequence, insert 20 images 2 s old")
    args = parser.parse_args()

    rclpy.init()
    node = Node("synthetic_lio_frames")
    qos = QoSProfile(depth=20)
    qos.reliability = ReliabilityPolicy.BEST_EFFORT
    pub = node.create_publisher(LioFrame, args.topic, qos)
    image_pub = None
    if args.with_images:
        image_pub = node.create_publisher(Image, args.image_topic, qos)
    seq = 0
    stamp = args.image_time
    period = 1.0 / args.rate
    image = Image()
    image.width = 64
    image.height = 64
    image.encoding = "bgr8"
    image.step = image.width * 3
    image.data = bytes([40, 80, 120]) * (image.width * image.height)
    if args.with_images and args.images_before_frames > 0:
        for index in range(args.images_before_frames):
            old = image
            old.header.stamp.sec = int(args.image_time - 2.0 + index * 0.05)
            old.header.stamp.nanosec = 0
            image_pub.publish(old)
            time.sleep(0.01)
    try:
        while rclpy.ok() and seq < args.count:
            stamp += 0.05
            seq += 1
            msg = LioFrame()
            msg.schema_version = msg.SCHEMA_VERSION
            msg.sequence = seq
            msg.source = "fl2"
            msg.header.stamp.sec = int(stamp)
            msg.header.stamp.nanosec = int((stamp % 1.0) * 1e9)
            msg.image_time = stamp
            msg.scan_end_time = stamp
            msg.state.schema_version = LioState.SCHEMA_VERSION
            msg.state.state_kind = "fl2-19"
            msg.state.has_full_state = False
            msg.state.odom.pose.pose = identity_pose()
            msg.state.lidar_pose = identity_pose()
            msg.state.has_extrinsic_il = True
            msg.state.extrinsic_il = [1.0, 0.0, 0.0, 0.0,
                                      0.0, 1.0, 0.0, 0.0,
                                      0.0, 0.0, 1.0, 0.0,
                                      0.0, 0.0, 0.0, 1.0]
            if args.normal_points:
                # Camera looks along +z in the FL2 extrinsics; use identity T_il
                # and a plane at z=2 m so the proxy has finite normals/depth.
                for iy in range(-3, 4):
                    for ix in range(-3, 4):
                        point = LioPoint()
                        point.point_w.x = ix * 0.1
                        point.point_w.y = iy * 0.1
                        point.point_w.z = 2.0
                        point.point_b = point.point_w
                        point.normal.z = -1.0
                        point.has_normal = True
                        msg.points.append(point)
                msg.map_mode = LioFrame.MAP_POINT_VARS
            else:
                msg.map_mode = LioFrame.MAP_NONE
            pub.publish(msg)
            if image_pub is not None:
                if args.old_images_at_seq > 0 and seq == args.old_images_at_seq:
                    for old_index in range(20):
                        old = image
                        old.header = msg.header
                        old_time = stamp - 2.0 + old_index * 0.01
                        old.header.stamp.sec = int(old_time)
                        old.header.stamp.nanosec = int((old_time % 1.0) * 1e9)
                        image_pub.publish(old)
                image.header = msg.header
                image_pub.publish(image)
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
