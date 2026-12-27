#!/usr/bin/env python3
"""Read-only IMU input audit: bag order, header time, actual dt and receive dt."""
import argparse
import csv
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--csv', required=True)
    ap.add_argument('--json-out', required=True)
    ap.add_argument('--topic', default='/livox/imu')
    args = ap.parse_args()

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr',
                                    output_serialization_format='cdr'))
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if args.topic not in topics:
        raise SystemExit(f'missing topic {args.topic}; found {sorted(topics)}')
    msg_type = get_message(topics[args.topic])
    rows = []
    prev_header_ns = None
    prev_recv_ns = None
    while reader.has_next():
        topic, data, recv_ns = reader.read_next()
        if topic != args.topic:
            continue
        msg = deserialize_message(data, msg_type)
        stamp = msg.header.stamp
        header_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        dt_ns = None if prev_header_ns is None else header_ns - prev_header_ns
        recv_dt_ns = None if prev_recv_ns is None else recv_ns - prev_recv_ns
        rows.append({
            'sequence': len(rows),
            'header_ns': header_ns,
            'header_s': header_ns * 1e-9,
            'header_dt_ms': None if dt_ns is None else dt_ns * 1e-6,
            'bag_recv_ns': recv_ns,
            'bag_recv_dt_ms': None if recv_dt_ns is None else recv_dt_ns * 1e-6,
            'angular_x': msg.angular_velocity.x,
            'angular_y': msg.angular_velocity.y,
            'angular_z': msg.angular_velocity.z,
            'acc_x': msg.linear_acceleration.x,
            'acc_y': msg.linear_acceleration.y,
            'acc_z': msg.linear_acceleration.z,
        })
        prev_header_ns = header_ns
        prev_recv_ns = recv_ns

    csv_path = Path(args.csv)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else [
            'sequence', 'header_ns', 'header_s', 'header_dt_ms',
            'bag_recv_ns', 'bag_recv_dt_ms'])
        writer.writeheader()
        writer.writerows(rows)

    def largest(key, n=12):
        vals = [r for r in rows if r[key] is not None]
        return sorted(vals, key=lambda r: r[key], reverse=True)[:n]

    summary = {
        'bag': str(args.bag), 'topic': args.topic, 'messages': len(rows),
        'first_header_s': rows[0]['header_s'] if rows else None,
        'last_header_s': rows[-1]['header_s'] if rows else None,
        'nonpositive_header_dt_count': sum(
            r['header_dt_ms'] is not None and r['header_dt_ms'] <= 0 for r in rows),
        'header_dt_over_100ms': sum(
            r['header_dt_ms'] is not None and r['header_dt_ms'] > 100 for r in rows),
        'largest_header_dt': [
            {'sequence': r['sequence'], 'header_s': r['header_s'],
             'header_dt_ms': r['header_dt_ms'],
             'bag_recv_dt_ms': r['bag_recv_dt_ms']}
            for r in largest('header_dt_ms')],
        'largest_bag_recv_dt': [
            {'sequence': r['sequence'], 'header_s': r['header_s'],
             'header_dt_ms': r['header_dt_ms'],
             'bag_recv_dt_ms': r['bag_recv_dt_ms']}
            for r in largest('bag_recv_dt_ms')],
        'semantics': (
            'Bag order and header dt are raw input evidence. bag_recv_ns is '
            'rosbag2 recorded receive timestamp when available; neither is '
            'the exact internal processImu propagation interval.'),
    }
    Path(args.json_out).write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items()
                      if k not in ('largest_header_dt', 'largest_bag_recv_dt')},
                     indent=2))
    print('largest_header_dt', json.dumps(summary['largest_header_dt'][:5], indent=2))


if __name__ == '__main__':
    main()
