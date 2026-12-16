#!/usr/bin/env python3
"""Record /lio/imu/odom to CSV for offline pose-basis diagnostics."""
import argparse
import signal
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Recorder(Node):
    def __init__(self, path):
        super().__init__('b_lite_imu_pose_diagnostic_recorder')
        self.path = Path(path)
        if self.path.exists():
            raise FileExistsError(self.path)
        self.fh = self.path.open('w')
        self.fh.write('# timestamp tx ty tz qx qy qz qw\n')
        self.count = 0
        self.create_subscription(Odometry, '/lio/imu/odom', self.cb, 20)

    def cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.fh.write(f'{stamp:.17g} {p.x:.17g} {p.y:.17g} {p.z:.17g} '
                      f'{q.x:.17g} {q.y:.17g} {q.z:.17g} {q.w:.17g}\n')
        self.count += 1
        if self.count % 500 == 0:
            self.fh.flush()
            print(f'imu_odom_rows={self.count}', flush=True)

    def close(self):
        self.fh.flush()
        self.fh.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args.out)

    def stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        count = node.count
        node.close()
        node.destroy_node()
        rclpy.shutdown()
    print(f'WROTE_IMU_ODOM_ROWS={count} PATH={args.out}', flush=True)


if __name__ == '__main__':
    main()
