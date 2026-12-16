#!/usr/bin/env python3
"""Audit Livox CustomMsg point-time order without changing any dataset.

The CDR layout is fixed for livox_ros_driver2/msg/CustomMsg.  Each CustomPoint
is 20 bytes on the wire: u32 offset_ns + 3 floats + 3 uint8 + 1 alignment byte.
"""
import argparse
import json
import sqlite3
from pathlib import Path

import numpy as np

POINT_DTYPE = np.dtype({
    'names': ['off_ns', 'x', 'y', 'z', 'reflectivity', 'tag', 'line', 'pad'],
    'formats': ['<u4', '<f4', '<f4', '<f4', 'u1', 'u1', 'u1', 'u1'],
    'offsets': [0, 4, 8, 12, 16, 17, 18, 19],
    'itemsize': 20,
})


def align(o, n):
    return 4 + ((o - 4 + n - 1) // n) * n


def parse_custom_msg(raw):
    if raw[:2] != b'\x00\x01':
        raise ValueError(f'unexpected CDR encapsulation {raw[:4]!r}')
    sec, nanosec = np.frombuffer(raw, '<i4,u4', count=1, offset=4)[0]
    o = 12
    frame_len = int(np.frombuffer(raw, '<u4', count=1, offset=o)[0])
    o += 4 + frame_len
    o = align(o, 8)
    timebase = int(np.frombuffer(raw, '<u8', count=1, offset=o)[0])
    o += 8
    point_num = int(np.frombuffer(raw, '<u4', count=1, offset=o)[0])
    o += 4 + 4  # point_num, lidar_id, rsvd[3]
    count = int(np.frombuffer(raw, '<u4', count=1, offset=o)[0])
    o += 4
    expected = o + count * POINT_DTYPE.itemsize
    # CDR omits the final trailing struct padding byte at end of message.
    if count != point_num or len(raw) not in (expected, expected - 1):
        raise ValueError(
            f'layout mismatch point_num={point_num} count={count} '
            f'expected={expected} raw={len(raw)}')
    padded = raw + b'\x00' if len(raw) == expected - 1 else raw
    points = np.frombuffer(padded, dtype=POINT_DTYPE, count=count, offset=o)
    return float(sec) + float(nanosec) * 1e-9, timebase, points


def pct(values, qs=(0, 50, 90, 95, 99, 100)):
    if not values:
        return None
    return np.percentile(np.asarray(values, dtype=np.float64), qs).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--topic', default='/livox/lidar')
    ap.add_argument('--out', required=True)
    ap.add_argument('--limit', type=int, default=0)
    args = ap.parse_args()

    negative_drops_ns = []
    positive_steps_ns = []
    max_offsets_ns = []
    durations_ms = []
    bad_messages = []
    nonmonotonic_messages = []
    first_messages = []
    total_points = 0
    total_negative_steps = 0
    total_zero_steps = 0
    total_positive_steps = 0
    min_step_ns = None
    header_timebase_errors_s = []

    bag = Path(args.bag)
    db3s = sorted(bag.glob('*.db3')) if bag.is_dir() else [bag]
    if len(db3s) != 1:
        raise RuntimeError(f'expected one sqlite db3, got {db3s}')
    con = sqlite3.connect(f'file:{db3s[0]}?mode=ro', uri=True)
    topic_rows = con.execute(
        'select id, name, type from topics where name=?', (args.topic,)).fetchall()
    if len(topic_rows) != 1:
        raise RuntimeError(f'expected one {args.topic}, got {topic_rows}')
    topic_id, _, topic_type = topic_rows[0]
    rows = con.execute(
        'select data from messages where topic_id=? order by timestamp',
        (topic_id,))
    for msg_index, (raw,) in enumerate(rows):
            if args.limit and msg_index >= args.limit:
                break
            header_stamp, timebase, points = parse_custom_msg(raw)
            off = points['off_ns'].astype(np.int64)
            if msg_index < 3:
                first_messages.append({
                    'index': msg_index,
                    'header_stamp': header_stamp,
                    'timebase_ns': timebase,
                    'header_minus_timebase_s': header_stamp - timebase * 1e-9,
                    'n': int(len(off)),
                    'first_offset_ns': int(off[0]),
                    'last_offset_ns': int(off[-1]),
                    'min_offset_ns': int(off.min()),
                    'max_offset_ns': int(off.max()),
                })
            header_timebase_errors_s.append(header_stamp - timebase * 1e-9)
            total_points += len(off)
            max_offsets_ns.append(int(off.max()))
            durations_ms.append(float(off.max() - off.min()) * 1e-6)
            d = np.diff(off)
            neg = d[d < 0]
            zero = int(np.count_nonzero(d == 0))
            pos = d[d > 0]
            total_negative_steps += len(neg)
            total_zero_steps += zero
            total_positive_steps += len(pos)
            if len(d):
                local_min = int(d.min())
                min_step_ns = local_min if min_step_ns is None else min(min_step_ns, local_min)
            if len(neg):
                negative_drops_ns.extend((-neg).tolist())
                nonmonotonic_messages.append({
                    'index': msg_index,
                    'header_stamp': header_stamp,
                    'n': int(len(off)),
                    'negative_steps': int(len(neg)),
                    'max_drop_ns': int(-neg.min()),
                    'negative_fraction': float(len(neg) / len(d)),
                    'first_bad_index': int(1 + np.flatnonzero(d < 0)[0]),
                })
                if len(nonmonotonic_messages) <= 10:
                    k = int(1 + np.flatnonzero(d < 0)[0])
                    bad_messages.append({
                        'message': msg_index,
                        'point_index': k,
                        'previous_offset_ns': int(off[k - 1]),
                        'current_offset_ns': int(off[k]),
                        'next_offsets_ns': off[k:k + 5].tolist(),
                    })
            if msg_index and msg_index % 200 == 0:
                print(f'audited {msg_index} messages, {total_points} points', flush=True)

    result = {
        'schema': 'livox_point_time_order_audit_v1',
        'bag': str(args.bag),
        'topic': args.topic,
        'messages': len(max_offsets_ns),
        'points': total_points,
        'negative_steps': total_negative_steps,
        'zero_steps': total_zero_steps,
        'positive_steps': total_positive_steps,
        'messages_with_negative_steps': len(nonmonotonic_messages),
        'nonmonotonic_message_fraction': (
            len(nonmonotonic_messages) / len(max_offsets_ns)
            if max_offsets_ns else None),
        'most_negative_step_ns': min_step_ns,
        'negative_drop_magnitude_ns_percentiles': pct(negative_drops_ns),
        'negative_drop_magnitude_ms_percentiles': (
            (np.asarray(pct(negative_drops_ns), dtype=float) / 1e6).tolist()
            if negative_drops_ns else None),
        'max_offset_ns_percentiles': pct(max_offsets_ns),
        'scan_span_ms_percentiles': pct(durations_ms),
        'header_minus_timebase_s_percentiles': pct(header_timebase_errors_s),
        'first_messages': first_messages,
        'first_bad_examples': bad_messages,
        'nonmonotonic_messages_first100': nonmonotonic_messages[:100],
        'interpretation': (
            'If negative_steps=0, the forward-only interval cursor cannot be '
            'invalidated by point-time reordering in this bag.'),
    }
    # Do not retain all positive steps: they are not needed for the decision.
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        raise FileExistsError(f'refusing to overwrite {out}')
    out.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: result[k] for k in (
        'messages', 'points', 'negative_steps', 'messages_with_negative_steps',
        'most_negative_step_ns', 'scan_span_ms_percentiles',
        'header_minus_timebase_s_percentiles')}, indent=2))
    print('wrote', out)


if __name__ == '__main__':
    main()
