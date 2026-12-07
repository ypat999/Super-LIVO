#!/usr/bin/env python3
"""Record nav_msgs/Odometry poses as TUM without modifying the producer."""

import argparse
import math
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class TumRecorder(Node):
    def __init__(self, topic, output):
        super().__init__("split_tum_recorder")
        self.output = Path(output)
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.file_handle = self.output.open("w", buffering=1)
        self.file_handle.write("# timestamp tx ty tz qx qy qz qw\n")
        self.count = 0
        qos = QoSProfile(depth=20)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.history = HistoryPolicy.KEEP_LAST
        self.sub = self.create_subscription(
            Odometry, topic, self.callback, qos)
        self.get_logger().info(f"recording {topic} -> {self.output}")

    def callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = [stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(v) for v in values):
            return
        self.file_handle.write("{:.17g} {:.17g} {:.17g} {:.17g} "
                               "{:.17g} {:.17g} {:.17g} {:.17g}\n".format(*values))
        self.count += 1

    def close(self):
        self.file_handle.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/aft_mapped_to_init")
    parser.add_argument("--output", required=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = TumRecorder(args.topic, args.output)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.get_logger().info(f"wrote {node.count} poses")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
