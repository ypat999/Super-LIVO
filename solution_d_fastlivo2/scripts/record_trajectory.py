#!/usr/bin/env python3
"""Record nav_msgs/Odometry poses as TUM with real-time flush and metadata."""

import argparse
import json
import math
import re
import signal
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class TumRecorder(Node):
    def __init__(self, topic, output, heartbeat_s=5.0):
        safe = re.sub(r'[^a-zA-Z0-9_]', '_', topic)[-48:]
        super().__init__("tum_recorder" + safe)
        self.topic = topic
        self.output = Path(output)
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.file_handle = self.output.open("w", buffering=1)
        self.file_handle.write("# timestamp tx ty tz qx qy qz qw\n")
        self.count = 0
        self.last_stamp = None
        self.last_row_wall = None
        self.frame_id = None
        self.child_frame_id = None
        self.first_wall = time.time()
        self.last_heartbeat = time.time()
        self.closed = False
        self.qos = QoSProfile(depth=20)
        # BEST_EFFORT subscription is compatible with both BEST_EFFORT and
        # RELIABLE publishers. A RELIABLE subscriber cannot connect to D's
        # BEST_EFFORT odometry publishers; native FL2's RELIABLE topics still
        # work through this subscriber (offered reliability >= requested).
        self.qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.qos.history = HistoryPolicy.KEEP_LAST
        self.sub = self.create_subscription(Odometry, topic, self.callback, self.qos)
        self.timer = self.create_timer(heartbeat_s, self.heartbeat)
        self.get_logger().info(
            f"recording topic={topic} type=nav_msgs/msg/Odometry "
            f"qos=best_effort,keep_last(20) -> {self.output}")

    def callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = [stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(v) for v in values):
            return
        self.file_handle.write("{:.17g} {:.17g} {:.17g} {:.17g} "
                               "{:.17g} {:.17g} {:.17g} {:.17g}\n".format(*values))
        self.file_handle.flush()
        self.count += 1
        self.last_stamp = stamp
        self.last_row_wall = time.time()
        self.frame_id = msg.header.frame_id
        self.child_frame_id = msg.child_frame_id
        if self.count == 1:
            endpoints = []
            for info in self.get_publishers_info_by_topic(self.topic):
                endpoints.append({
                    'node': info.node_name,
                    'namespace': info.node_namespace,
                    'gid': info.endpoint_gid,
                    'reliability': int(info.qos_profile.reliability),
                    'durability': int(info.qos_profile.durability),
                })
            print(f'[record-diag] topic={self.topic} count={self.count} '
                  f'publishers={self.count_publishers(self.topic)} '
                  f'endpoints={endpoints} child={msg.child_frame_id!r}', flush=True)
        if time.time() - self.last_heartbeat >= 5.0:
            self.heartbeat()

    def heartbeat(self):
        self.last_heartbeat = time.time()
        row_age = (time.time() - self.last_row_wall
                   if self.last_row_wall is not None else None)
        self.get_logger().info(
            f"heartbeat count={self.count} last_stamp={self.last_stamp} "
            f"last_row_wall_age={row_age if row_age is not None else 'none'}")

    def close(self, exit_kind='normal'):
        if self.closed:
            return
        self.closed = True
        complete = False
        error = None
        try:
            self.file_handle.flush()
            self.file_handle.close()
            complete = True
        except Exception as exc:
            error = f'{type(exc).__name__}: {exc}'
            complete = False
        finally:
            size = self.output.stat().st_size if self.output.is_file() else None
            metadata = {
                'topic': self.topic,
                'type': 'nav_msgs/msg/Odometry',
                'qos': {'reliability': 'best_effort', 'history': 'keep_last', 'depth': 20},
                'frame_id': self.frame_id,
                'child_frame_id': self.child_frame_id,
                'rows': self.count,
                'last_stamp': self.last_stamp,
                'output': str(self.output),
                'bytes': size,
                'complete': complete,
                'close_error': error,
                'exit_kind': exit_kind,
            }
            self.output.with_suffix('.metadata.json').write_text(
                json.dumps(metadata, indent=2))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/aft_mapped_to_init")
    parser.add_argument("--output", required=True)
    args, ros_args = parser.parse_known_args()

    def raise_keyboard_interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, raise_keyboard_interrupt)
    rclpy.init(args=ros_args)
    node = TumRecorder(args.topic, args.output)
    exit_code = 0
    exit_kind = 'normal'
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # The runner sends SIGINT to the whole process group. rclpy may already
        # have shut the context down before Python handles KeyboardInterrupt;
        # that is expected termination, not a recording conversion failure.
        exit_kind = 'signal_or_external_shutdown'
    except Exception as exc:
        exit_kind = 'callback_or_runtime_error'
        node.get_logger().error(f"recorder failed: {type(exc).__name__}: {exc}")
        exit_code = 1
    finally:
        node.close(exit_kind)
        try:
            node.get_logger().info(f"wrote {node.count} poses")
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
