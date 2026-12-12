#!/usr/bin/env python3
"""Record nav_msgs/Odometry as TUM without touching the producer."""

import argparse
import math
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class TumRecorder(Node):
    def __init__(self, topic, output):
        super().__init__("a_combo_tum_recorder")
        self._output = Path(output)
        self._output.parent.mkdir(parents=True, exist_ok=True)
        self._file = self._output.open("w", buffering=1)
        self._file.write("# timestamp tx ty tz qx qy qz qw\n")
        self.count = 0
        qos = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._sub = self.create_subscription(
            Odometry, topic, self.callback, qos
        )
        self.get_logger().info(f"recording {topic} -> {self._output}")

    def callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = [stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(v) for v in values):
            return
        self._file.write(
            "{:.17g} {:.17g} {:.17g} {:.17g} "
            "{:.17g} {:.17g} {:.17g} {:.17g}\n".format(*values)
        )
        self.count += 1

    def close(self):
        self._file.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/aft_mapped_to_init")
    parser.add_argument("--output", required=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = TumRecorder(args.topic, args.output)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.get_logger().info(f"wrote {node.count} poses")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
