#!/usr/bin/env python3
"""Isolated, auditable single-run entry for FL2 split experiments.

This is the minimal P0 runner: process-group cleanup, verified ROS domain,
unique D topics, manifests, live TUM recording, watchdog and run validity.
Native FL2 launch profiles are intentionally explicit until their exact
commands are verified; D proxy VIO is not labelled native VIO.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import re
import shlex
import signal
import sqlite3
import statistics
import subprocess
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path('/home/ywj/git/Super-LIVO')
DEFAULT_BAG = Path('/home/ywj/slam_data/livo_bag/Retail_Street')
DEFAULT_OUT_ROOT = Path('/home/ywj/slam_data/output/d_unified_abc_20261208/runs')
DEFAULT_WS = '/home/ywj/slam_data/output/d_unified_abc_20261208/rebuild_ws'
QOS = ROOT / 'solution_d_fastlivo2/config/replay_qos.yaml'
MODES = {
    'd_lio_only': dict(source='fl2', visual='none', inject='false', vio='false'),
    'd_fl2_vio': dict(source='fl2', visual='none', inject='false', vio='true'),
    'd_native_parity': dict(source='fl2', visual='none', inject='false', vio='true'),
    'd_fl2_vio_pose6': dict(source='fl2', visual='none', inject='true', vio='true'),
    'd_a': dict(source='fl2', visual='a_pipeline', inject='true', vio='false'),
    'd_b': dict(source='fl2', visual='b', inject='true', vio='false'),
    'd_c': dict(source='fl2', visual='c', inject='true', vio='false'),
    'd_proxy_vio': dict(source='superlio', visual='none', inject='false', vio='true'),
    'native_lio': dict(native=True, source='native', visual='none', inject='false', vio='false'),
    'native_vio': dict(native=True, source='native', visual='none', inject='false', vio='true'),
}


def sha256(path):
    p = Path(path)
    if not p.is_file():
        return None
    h = hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def read_proc_env(pid):
    try:
        data = Path(f'/proc/{pid}/environ').read_bytes()
    except (OSError, PermissionError):
        return {}
    env = {}
    for item in data.split(b'\0'):
        if item.startswith((b'ROS_DOMAIN_ID=', b'RMW_IMPLEMENTATION=',
                            b'ROS_LOCALHOST_ONLY=')):
            k, v = item.decode(errors='replace').split('=', 1)
            env[k] = v
    return env


def ros_processes():
    result = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            argv = [x.decode(errors='replace') for x in
                    (entry / 'cmdline').read_bytes().split(b'\0') if x]
            cmd = ' '.join(argv)
            proc_env = read_proc_env(pid)
            if not proc_env.get('ROS_DOMAIN_ID') and not any(
                    k in cmd for k in ('ros2', 'fast_livo', 'super_livo',
                                       'factor_exporter', 'record_trajectory',
                                       'rosbag')):
                continue
            stat = (entry / 'stat').read_text().split()
            result.append({'pid': pid, 'ppid': int(stat[3]), 'cmd': cmd,
                           'env': proc_env})
        except (OSError, IndexError):
            continue
    return result


def domain_processes(domain):
    return [p for p in ros_processes()
            if p['env'].get('ROS_DOMAIN_ID') == str(domain)]


def is_ros2_cli_daemon(proc, domain):
    # The daemon is spawned lazily by our own `ros2 topic/node` queries. It is
    # infrastructure, not a factor/frame publisher. Pre-existing daemons are
    # captured in external_before and therefore never reach this predicate.
    return ('ros2cli.daemon.daemonize' in proc['cmd'] and
            f'--ros-domain-id {domain}' in proc['cmd'])


def choose_domain(requested):
    occupied = {p['env'].get('ROS_DOMAIN_ID') for p in ros_processes()}
    if requested != 'auto':
        domain = int(requested)
        if not 1 <= domain <= 230:
            raise RuntimeError(f'domain {domain} outside verified <=230 range')
        if str(domain) in occupied:
            pids = [p['pid'] for p in domain_processes(domain)]
            raise RuntimeError(f'domain {domain} occupied by PIDs {pids}')
        return domain
    for domain in range(201, 217):
        if str(domain) not in occupied:
            return domain
    raise RuntimeError('no free domain in 201-216 according to /proc audit')


def explicit_overlay_env(d_workspace, msg_workspace, adapter_workspace):
    """Return prefixes that must win over stale sourced underlay workspaces.

    Some diagnostic workspaces were populated by direct CMake installs and
    lack complete colcon prefix-chain hooks. Sourcing their setup.bash then
    leaves an older fast_livo_split first in AMENT_PREFIX_PATH, so ros2 launch
    starts a different executable even though LD_LIBRARY_PATH was overridden.
    """
    prefixes = []
    executables = []
    libraries = []
    for ws in dict.fromkeys([adapter_workspace, d_workspace, msg_workspace]):
        root = Path(ws) / 'install'
        for package in ('visual_factor_adapters', 'fast_livo_split',
                        'fast_livo_split_msgs', 'fast_livo'):
            prefix = root / package
            if prefix.is_dir():
                prefixes.append(str(prefix))
                executables.append(str(prefix / 'lib' / package))
                libraries.append(str(prefix / 'lib'))
    return {
        'ament_prefix_path': prefixes,
        'path': executables,
        'ld_library_path': libraries,
    }


def cyclonedds_participant_uri(max_auto_participants):
    """Return an explicit local discovery cap, or empty for runner default.

    CycloneDDS's default MaxAutoParticipantIndex is 9 on this machine. Extra
    managed TUM/point recorders plus ros2 CLI queries can exhaust that even on
    an otherwise unused domain. This changes only participant-index/discovery
    capacity, not SLAM parameters.
    """
    if max_auto_participants in (None, 0):
        return ''
    if not isinstance(max_auto_participants, int) or not 10 <= max_auto_participants <= 120:
        raise ValueError('CycloneDDS max auto participants must be 0 or in [10, 120]')
    return (
        '<CycloneDDS xmlns="https://cdds.io/config" '
        'xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">'
        '<Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>'
        f'<MaxAutoParticipantIndex>{max_auto_participants}</MaxAutoParticipantIndex>'
        '</Discovery></Domain></CycloneDDS>'
    )


def ros_env(domain, d_workspace, msg_workspace, adapter_workspace,
            extra_library_paths=(), cyclonedds_max_auto_participants=0):
    # Source in underlay-to-overlay order. Each explicit workspace must exist;
    # silently dropping a requested overlay would run a different binary.
    overlays = []
    for ws in dict.fromkeys([d_workspace, msg_workspace, adapter_workspace]):
        setup = Path(ws) / 'install/setup.bash'
        if not setup.is_file():
            raise RuntimeError(f'workspace setup missing: {setup}')
        overlays.append(f'source {setup}')
    explicit = explicit_overlay_env(d_workspace, msg_workspace, adapter_workspace)
    prefix_path = ':'.join(explicit['ament_prefix_path'])
    executable_path = ':'.join(explicit['path'])
    colorizer_lib = Path(adapter_workspace) / 'install/pointcloud_colorizer/lib'
    if colorizer_lib.is_dir():
        extra_library_paths = (*extra_library_paths, str(colorizer_lib))
    library_path = ':'.join([*explicit['ld_library_path'], *extra_library_paths])
    cyclonedds_uri = cyclonedds_participant_uri(cyclonedds_max_auto_participants)
    cyclonedds_export = (
        f'export CYCLONEDDS_URI={shlex.quote(cyclonedds_uri)}'
        if cyclonedds_uri else 'unset CYCLONEDDS_URI')
    script = f'''
set +u
source /opt/ros/humble/setup.bash
source /home/ywj/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash
source {ROOT}/build/install/setup.bash
source {ROOT}/solution_c_high_precision_vio/install/setup.bash
source {ROOT}/third_party/Super-LIO/install/setup.bash
source {ROOT}/build/solution_d_fastlivo2_ws/install/setup.bash
{chr(10).join(overlays)}
# Explicit overlays must win over the legacy workspace sourced above. Put
# their library directories first even when colcon's DSV ordering differs.
export AMENT_PREFIX_PATH={prefix_path}:${{AMENT_PREFIX_PATH:-}}
export CMAKE_PREFIX_PATH={prefix_path}:${{CMAKE_PREFIX_PATH:-}}
export PATH={executable_path}:${{PATH:-}}
export LD_LIBRARY_PATH={library_path}:${{LD_LIBRARY_PATH:-}}
export ROS_DOMAIN_ID={domain}
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
{cyclonedds_export}
export LD_LIBRARY_PATH={ROOT}/third_party/Super-LIO/install/super_lio/lib:{ROOT}/third_party/FAST-LIVO2-ROS2/.deps/vikit/lib:${{LD_LIBRARY_PATH:-}}
export LD_LIBRARY_PATH={':'.join(str(Path(ws) / 'install' / name / 'lib') for ws in dict.fromkeys([d_workspace, msg_workspace, adapter_workspace]) for name in ('visual_factor_adapters', 'fast_livo_split', 'fast_livo_split_msgs'))}:${{LD_LIBRARY_PATH:-}}
/usr/bin/env -0
'''
    raw = subprocess.check_output(['bash', '-c', script])
    env = {}
    for item in raw.split(b'\0'):
        if b'=' in item:
            k, v = item.decode(errors='replace').split('=', 1)
            env[k] = v
    return env


def bag_duration_s(bag):
    """Duration only; metadata start is wall-clock, not sensor header time."""
    metadata = Path(bag) / 'metadata.yaml'
    try:
        import yaml
        data = yaml.safe_load(metadata.read_text())
        return float(data['rosbag2_bagfile_information']['duration']['nanoseconds']) * 1e-9
    except Exception:
        return None


BAG_TOPICS = ('/livox/lidar', '/livox/imu', '/left_camera/image')


def bag_topic_message_count(bag, topic):
    """Count input messages without opening a ROS graph or replaying the bag."""
    dbs = sorted(Path(bag).glob('*.db3'))
    if len(dbs) != 1:
        return None
    try:
        con = sqlite3.connect(f'file:{dbs[0]}?mode=ro', uri=True)
        try:
            row = con.execute(
                'select count(*) from messages where topic_id in '
                '(select id from topics where name=?)', (topic,)).fetchone()
            return int(row[0]) if row else None
        finally:
            con.close()
    except (OSError, sqlite3.Error):
        return None


def trajectory_coverage_audit(health, input_lidar_frames, min_ratio,
                              required_streams=None):
    """Detect severe missing trajectory streams, not algorithm accuracy.

    FL2 normally emits one odom row per processed LiDAR frame. A ratio below
    0.5 indicates stalled/skipped replay even when a late final pose exists.
    This deliberately does not treat rejected visual factors as missing input.
    """
    audit = {
        'input_lidar_frames': input_lidar_frames,
        'minimum_ratio': float(min_ratio),
        'enabled': min_ratio > 0,
        'streams': {},
        'failed_streams': [],
    }
    if min_ratio <= 0:
        audit['status'] = 'disabled'
        return audit
    if not input_lidar_frames or input_lidar_frames <= 0:
        audit['status'] = 'unavailable'
        return audit
    threshold = input_lidar_frames * min_ratio
    required = set(required_streams) if required_streams is not None else set(health)
    audit['required_streams'] = sorted(required)
    audit['optional_streams'] = sorted(set(health) - required)
    for name, h in health.items():
        rows = int(h.get('rows') or 0)
        ratio = rows / input_lidar_frames
        is_required = name in required
        failed = is_required and rows < threshold
        audit['streams'][name] = {
            'rows': rows, 'ratio': ratio, 'required': is_required,
            'required_rows': math.ceil(threshold) if is_required else None,
            'max_gap_s': h.get('max_gap_s'), 'failed': failed,
            'available': rows > 0,
        }
        if failed:
            audit['failed_streams'].append(name)
    audit['status'] = ('fail' if audit['failed_streams'] else
                       'pass' if audit['streams'] else 'unavailable')
    return audit


def bag_message_window(bag, start_s, window_s):
    """Return the ordered-message time origin and hard end for start/window.

    This intentionally uses the first selected message timestamp, matching the
    direct parity replay and bag_input_manifest.py, rather than the metadata
    wall-clock starting_time or a rounded SQLite interval.
    """
    dbs = sorted(Path(bag).glob('*.db3'))
    if len(dbs) != 1:
        raise ValueError(f'window slicing requires exactly one .db3, found {len(dbs)}')
    con = sqlite3.connect(f'file:{dbs[0]}?mode=ro', uri=True)
    try:
        row = con.execute(
            'select min(timestamp),max(timestamp) from messages where topic_id in '
            '(select id from topics where name in (?,?,?))', BAG_TOPICS).fetchone()
        if not row or row[0] is None:
            raise ValueError('bag has no messages on the experiment topics')
        origin = int(row[0])
        begin = origin + int(round(start_s * 1e9))
        end = begin + int(round(window_s * 1e9)) if window_s > 0 else None
        return {'origin_ns': origin, 'begin_ns': begin, 'end_ns': end,
                'last_ns': int(row[1]), 'db_path': str(dbs[0])}
    finally:
        con.close()


def create_window_bag(source_bag, dest, start_s, window_s):
    """Losslessly copy a hard, ordered-CDR window from a single-file bag.

    The original bag is opened read-only. Message IDs, timestamps, topic IDs
    and serialized bytes are preserved; only rows outside [begin,end) and
    unselected topics are omitted. This is not a sensor-header-time filter.
    """
    import yaml
    source = Path(source_bag).resolve()
    source_metadata = yaml.safe_load(
        (source / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    source_topics = {
        item['topic_metadata']['name']: item['topic_metadata']
        for item in source_metadata.get('topics_with_message_count', [])
        if item.get('topic_metadata', {}).get('name')}
    dest = Path(dest).resolve()
    if dest.exists():
        raise ValueError(f'window bag already exists: {dest}')
    window = bag_message_window(source, start_s, window_s)
    src = sqlite3.connect(f"file:{window['db_path']}?mode=ro", uri=True)
    dest.mkdir(parents=True)
    db_name = Path(window['db_path']).name
    dst = sqlite3.connect(str(dest / db_name))
    h = hashlib.sha256()
    counts = {name: 0 for name in BAG_TOPICS}
    first_ns, last_ns = {}, {}
    selected = 0
    try:
        src.row_factory = sqlite3.Row
        schema_rows = src.execute(
            "select type,name,tbl_name,sql from sqlite_master "
            "where name not like 'sqlite_%' and sql is not null "
            "and name <> 'metadata' order by rowid").fetchall()
        for row in schema_rows:
            dst.execute(row['sql'])
        topic_rows = src.execute('select * from topics order by id').fetchall()
        placeholders = ','.join('?' * len(topic_rows[0].keys()))
        for row in topic_rows:
            dst.execute(f"insert into topics values ({placeholders})", tuple(row))
        source_tables = {
            row[0] for row in src.execute(
                "select name from sqlite_master where type='table'")}
        if 'message_definitions' in source_tables:
            definition_cursor = src.execute(
                'select * from message_definitions order by id')
            columns = [item[0] for item in definition_cursor.description]
            for row in definition_cursor:
                dst.execute(
                    f"insert into message_definitions ({','.join(columns)}) "
                    f"values ({','.join('?' * len(columns))})", tuple(row))
        if 'schema' in source_tables:
            schema_cursor = src.execute('select * from schema')
            columns = [item[0] for item in schema_cursor.description]
            for row in schema_cursor:
                dst.execute(
                    f"insert into schema ({','.join(columns)}) "
                    f"values ({','.join('?' * len(columns))})", tuple(row))
        selected_topic_ids = [row['id'] for row in topic_rows
                              if row['name'] in BAG_TOPICS]
        marks = ','.join('?' * len(selected_topic_ids))
        query = (
            f'select id,topic_id,timestamp,data from messages '
            f'where timestamp >= ? '
            + ('and timestamp < ? ' if window['end_ns'] is not None else '')
            + f'and topic_id in ({marks}) order by timestamp,id')
        params = [window['begin_ns']]
        if window['end_ns'] is not None:
            params.append(window['end_ns'])
        params.extend(selected_topic_ids)
        insert_sql = 'insert into messages (id,topic_id,timestamp,data) values (?,?,?,?)'
        for row in src.execute(query, params):
            dst.execute(insert_sql, tuple(row))
            topic = next(t['name'] for t in topic_rows if t['id'] == row['topic_id'])
            stamp = int(row['timestamp'])
            data = bytes(row['data'])
            selected += 1
            counts[topic] += 1
            first_ns.setdefault(topic, stamp)
            last_ns[topic] = stamp
            h.update(topic.encode() + b'\0')
            h.update(stamp.to_bytes(8, 'little', signed=False))
            h.update(len(data).to_bytes(8, 'little', signed=False))
            h.update(data)
        if selected == 0:
            raise ValueError('hard window contains no selected messages')
        dst.commit()
        start_ns = min(first_ns.values())
        end_ns = max(last_ns.values())
        topic_counts = []
        for topic in topic_rows:
            count = counts.get(topic['name'], 0) if topic['name'] in BAG_TOPICS else 0
            if topic['name'] not in BAG_TOPICS:
                continue
            # rosbag2's player discovers types from metadata.yaml, while this
            # bag's SQLite topics table can carry an older package alias. The
            # original metadata is the playback contract (and may differ only
            # in type package, not CDR payload); preserve it verbatim.
            original = source_topics.get(topic['name'], {})
            metadata = {
                'name': topic['name'],
                'type': original.get('type', topic['type']),
                'serialization_format': original.get(
                    'serialization_format', topic['serialization_format']),
                'offered_qos_profiles': original.get(
                    'offered_qos_profiles', topic['offered_qos_profiles']),
            }
            type_hash = original.get(
                'type_description_hash',
                topic['type_description_hash'] if 'type_description_hash' in topic.keys() else None)
            if type_hash:
                metadata['type_description_hash'] = type_hash
            topic_counts.append({
                'message_count': count,
                'topic_metadata': metadata,
            })
        duration_ns = max(0, end_ns - start_ns)
        metadata = {
            'rosbag2_bagfile_information': {
                'compression_format': '', 'compression_mode': '',
                'custom_data': None,
                'duration': {'nanoseconds': duration_ns},
                'files': [{
                    'duration': {'nanoseconds': duration_ns},
                    'message_count': selected, 'path': db_name,
                    'starting_time': {'nanoseconds_since_epoch': start_ns},
                }],
                'message_count': selected,
                'relative_file_paths': [db_name],
                'ros_distro': 'rosbags',
                'starting_time': {'nanoseconds_since_epoch': start_ns},
                'storage_identifier': 'sqlite3',
                'topics_with_message_count': topic_counts,
                'version': 9,
            }
        }
        (dest / 'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
        source_camera = source / 'camera_pinhole.yaml'
        if source_camera.is_file():
            (dest / 'camera_pinhole.yaml').write_bytes(source_camera.read_bytes())
        report = {
            'schema': 'fl2-hard-window-bag-v1',
            'source_bag': str(source), 'window_bag': str(dest),
            'source_db_sha256': sha256(window['db_path']),
            'origin_bag_timestamp_ns': window['origin_ns'],
            'begin_bag_timestamp_ns': window['begin_ns'],
            'end_bag_timestamp_ns': window['end_ns'],
            'start_offset_s': start_s, 'window_s': window_s,
            'selected_count': selected, 'counts': counts,
            'first_bag_timestamp_ns': first_ns,
            'last_bag_timestamp_ns': last_ns,
            'ordered_cdr_sha256': h.hexdigest(),
            'id_preservation': 'original SQLite message and topic IDs preserved',
            'timestamp_basis': 'bag recording timestamp, not sensor header stamp',
        }
        (dest / 'window_manifest.json').write_text(json.dumps(report, indent=2) + '\n')
        return report
    finally:
        dst.close()
        src.close()


def deep_merge(base, overlay):
    result = dict(base)
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = deep_merge(result[key], value)
        else:
            result[key] = value
    return result


def substitute_out(value, out):
    if isinstance(value, str):
        return value.replace('{out}', str(out))
    if isinstance(value, dict):
        return {k: substitute_out(v, out) for k, v in value.items()}
    if isinstance(value, list):
        return [substitute_out(v, out) for v in value]
    return value


def load_extra_overrides(path, reserved):
    if not path:
        return {}, None
    import yaml
    source = Path(path)
    data = yaml.safe_load(source.read_text()) or {}
    if not isinstance(data, dict):
        raise ValueError('extra params root must be a YAML mapping')
    root = data.get('/**', data)
    ros_params = root.get('ros__parameters', root)
    split = ros_params.get('split', {}) if isinstance(ros_params, dict) else {}
    if not isinstance(split, dict):
        raise ValueError('extra params split must be a mapping')
    for key, value in split.items():
        if key in reserved and value != reserved[key]:
            raise ValueError(
                f'extra params may not override runner-owned split.{key}: '
                f'{value!r} != {reserved[key]!r}; use the matching CLI argument')
    return data, sha256(source)


def count_rows(path):
    try:
        with Path(path).open(errors='replace') as f:
            return sum(1 for line in f if line.strip() and not line.startswith('#'))
    except OSError:
        return 0


def file_audit(path, row_count=False, digest=True):
    """Existing artifact metadata; missing artifacts stay explicitly null."""
    record = {
        'path': str(path) if path is not None else None,
        'exists': False, 'bytes': None, 'rows': None, 'sha256': None,
        'mtime': None, 'mtime_ns': None,
    }
    if path is None:
        return record
    path = Path(path)
    if not path.is_file():
        return record
    record['exists'] = True
    stat = path.stat()
    record.update({
        'bytes': stat.st_size,
        'mtime': datetime.fromtimestamp(stat.st_mtime, timezone.utc).isoformat(),
        'mtime_ns': stat.st_mtime_ns,
        'sha256': sha256(path) if digest else None,
    })
    if row_count:
        with path.open(newline='', errors='replace') as f:
            reader = csv.reader(line for line in f if not line.startswith('#'))
            try:
                next(reader)  # header, not a data row
                record['rows'] = sum(1 for row in reader if row)
            except StopIteration:
                record['rows'] = 0
    return record


def parse_pcd_header(path, max_header_bytes=1 << 20):
    """Parse textual PCD header without loading the point payload."""
    path = Path(path)
    header = {
        'version': None, 'fields': None, 'size': None, 'type': None,
        'count': None, 'width': None, 'height': None, 'viewpoint': None,
        'points': None, 'data': None, 'header_bytes': None,
        'has_xyz_rgb': False, 'complete': False,
    }
    with path.open('rb') as f:
        raw = f.read(max_header_bytes)
    if b'\nDATA ' not in raw and not raw.startswith(b'DATA '):
        raise ValueError('PCD DATA line not found within header limit')
    header_end = None
    text_lines = []
    offset = 0
    for line in raw.splitlines(keepends=True):
        stripped = line.strip()
        text_lines.append(stripped.decode('ascii', errors='replace'))
        offset += len(line)
        if stripped.startswith(b'DATA '):
            header_end = offset
            break
    if header_end is None:
        raise ValueError('PCD DATA line not found')
    header['header_bytes'] = header_end
    for line in text_lines:
        parts = line.split()
        if not parts or parts[0].startswith('#'):
            continue
        key, values = parts[0].upper(), parts[1:]
        if key == 'VERSION':
            header['version'] = values[0] if values else None
        elif key == 'FIELDS':
            header['fields'] = values
        elif key == 'SIZE':
            header['size'] = [int(x) for x in values]
        elif key == 'TYPE':
            header['type'] = values
        elif key == 'COUNT':
            header['count'] = [int(x) for x in values]
        elif key == 'WIDTH':
            header['width'] = int(values[0])
        elif key == 'HEIGHT':
            header['height'] = int(values[0])
        elif key == 'VIEWPOINT':
            header['viewpoint'] = [float(x) for x in values]
        elif key == 'POINTS':
            header['points'] = int(values[0])
        elif key == 'DATA':
            header['data'] = values[0].lower() if values else None
    if header['points'] is None and header['width'] is not None and header['height'] is not None:
        header['points'] = header['width'] * header['height']
    fields = [x.lower() for x in header['fields'] or []]
    has_xyz = all(x in fields for x in ('x', 'y', 'z'))
    has_rgb = 'rgb' in fields or 'rgba' in fields
    header['has_xyz_rgb'] = has_xyz and has_rgb
    header['has_points'] = bool(header['points'] and header['points'] > 0)
    expected_payload = None
    if (header['points'] is not None and header['size'] and header['count'] and
            len(header['size']) == len(header['count'])):
        point_bytes = sum(s * c for s, c in zip(header['size'], header['count']))
        expected_payload = point_bytes * header['points']
    if header['data'] in ('ascii', 'binary_compressed'):
        # ASCII and compressed payload sizes are not point_stride*POINTS.
        payload_ok = path.stat().st_size > header_end
    elif header['data'] == 'binary' and expected_payload is not None:
        payload_ok = path.stat().st_size >= header_end + expected_payload
    else:
        payload_ok = False
    header['expected_binary_payload_bytes'] = expected_payload
    header['complete'] = bool(
        header['fields'] and header['points'] is not None and
        header['data'] and payload_ok)
    header['valid_nonempty_xyz_rgb'] = bool(
        header['complete'] and header['has_xyz_rgb'] and header['has_points'])
    return header


def discover_b_pcd(out, run_started_ns, include_uncolored=False):
    """Find only current-run colored maps/shards in the run directory.

    Old files with mtime before this invocation are never accepted. A file is
    stable only when two observations have unchanged size/mtime and its header
    advertises a complete payload. No recursive search is needed: compose sets
    pcd.save_dir to out for both B and A pipeline exporters.
    """
    out = Path(out)
    candidates = []
    for pattern in ('super_livo_visual_b_colored.pcd', 'colored_*.pcd'):
        candidates.extend(out.glob(pattern))
    if include_uncolored:
        candidates.extend(out.glob('*uncolored*.pcd'))
    unique = sorted({p.resolve(): p for p in candidates}.values(),
                     key=lambda p: p.name)
    files = []
    for path in unique:
        try:
            st = path.stat()
            item = file_audit(path, digest=False)
            item['mtime_in_run'] = st.st_mtime_ns >= int(run_started_ns)
            try:
                item['header'] = parse_pcd_header(path)
                item['parse_error'] = None
            except (OSError, ValueError) as exc:
                item['header'] = None
                item['parse_error'] = f'{type(exc).__name__}: {exc}'
            files.append(item)
        except OSError as exc:
            files.append({'path': str(path), 'exists': False,
                          'error': str(exc), 'mtime_in_run': False})
    current = [x for x in files if x.get('mtime_in_run')]
    return {
        'directory': str(out),
        'selection': 'mtime_ns >= runner start; super_livo_visual_b_colored.pcd or colored_*.pcd',
        'files': files,
        'current_run_files': current,
        'found_current_run': bool(current),
        'valid_xyz_rgb': any(
            (x.get('header') or {}).get('valid_nonempty_xyz_rgb')
            for x in current),
    }


def apply_pcd_validity_gate(reasons, enabled, audit):
    """Append explicit PCD failure reasons and return whether any gate failed."""
    if not enabled:
        return False
    failed = False
    if not audit.get('found_current_run'):
        reasons.append('PCD_MISSING')
        failed = True
    elif not audit.get('valid_xyz_rgb'):
        reasons.append('PCD_INVALID_OR_INCOMPLETE')
        failed = True
    if (audit.get('wait') or {}).get('timed_out'):
        reasons.append('PCD_SAVE_TIMEOUT')
        failed = True
    return failed


def wait_for_pcd(out, run_started_ns, enabled, timeout=180.0,
                 poll=2.0, stable_samples=2, sleep=time.sleep):
    """Bounded wait for current-run PCD(s), including final huge map writes.

    Returns an evidence dict. `timeout` is measured after SIGINT has been sent
    and must not be allowed to block process cleanup indefinitely.
    """
    started = time.monotonic()
    deadline = started + max(0.0, float(timeout))
    history = {}
    stable = set()
    last = discover_b_pcd(out, run_started_ns)
    deadline_exceeded = False
    while True:
        last = discover_b_pcd(out, run_started_ns)
        for item in last['current_run_files']:
            path = item['path']
            signature = (item.get('bytes'), item.get('mtime_ns'),
                         bool((item.get('header') or {}).get('complete')))
            if path in history and history[path]['signature'] == signature:
                history[path]['unchanged'] += 1
            else:
                history[path] = {'signature': signature, 'unchanged': 1}
            if (signature[2] and item.get('bytes', 0) > 0 and
                    history[path]['unchanged'] >= max(1, int(stable_samples))):
                stable.add(path)
            elif not signature[2]:
                stable.discard(path)
        last['stable_paths'] = sorted(stable)
        last['quiescent'] = bool(last['current_run_files']) and len(stable) == len(
            last['current_run_files'])
        if not enabled:
            last.update({'required': False, 'timed_out': False,
                         'wait_s': round(time.monotonic() - started, 3)})
            return last
        if last['quiescent']:
            last.update({'required': True, 'timed_out': False,
                         'wait_s': round(time.monotonic() - started, 3)})
            return last
        if time.monotonic() >= deadline:
            deadline_exceeded = True
            break
        sleep(min(max(0.01, float(poll)), max(0.0, deadline - time.monotonic())))
    missing = not last['found_current_run']
    last.update({'required': True, 'timed_out': deadline_exceeded and not missing,
                 'deadline_exceeded': deadline_exceeded,
                 'missing': missing,
                 'wait_s': round(time.monotonic() - started, 3),
                 'reason': ('no PCD with mtime >= run start found' if missing else
                            'current-run PCD(s) did not all become complete/stable '
                            'before deadline')})
    return last


def read_csv_rows(path):
    path = Path(path)
    if not path.is_file():
        return [], None
    with path.open(newline='', errors='replace') as f:
        reader = csv.DictReader(line for line in f if not line.startswith('#'))
        return list(reader), reader.fieldnames or []


def native_abnormal_exit_pids(nodes_text):
    """Return post-stop native crash pids; launch-reported -2 is normal SIGINT."""
    segv = re.findall(
        r'process has died \[pid (\d+), exit code -11[^\]]*\]', nodes_text)
    abort = re.findall(
        r'process has died \[pid (\d+), exit code -6[^\]]*\]', nodes_text)
    return segv, abort


def audit_point_recording(capture):
    """Validate the in-process C++ point recorder and its closed artifacts."""
    capture = Path(capture)
    result = {'directory': str(capture), 'required': True}
    try:
        completion = json.loads((capture / 'recording_complete.json').read_text())
        result.update(completion)
        npz_count = len(list((capture / 'points').glob('*.npz')))
        index_rows = count_rows(capture / 'frames.jsonl')
        result.update({'npz_count': npz_count, 'index_rows': index_rows})
        if (completion.get('complete') is not True or
                completion.get('write_errors', 0) != 0 or
                completion.get('dropped_queue_frames', 0) != 0 or
                completion.get('accepted_frames') != npz_count or
                index_rows != npz_count):
            raise ValueError('incomplete or inconsistent C++ point recording')
        result['ok'] = True
    except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
        result['ok'] = False
        result['error'] = f'{type(exc).__name__}: {exc}'
    return result


def finite_float(value):
    if value is None or value == '':
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def parse_launch_assignments(items):
    values = {}
    for item in items or []:
        if ':=' not in item:
            raise ValueError(f'--launch-arg must be KEY:=VALUE, got {item!r}')
        key, value = item.split(':=', 1)
        if not key:
            raise ValueError(f'empty launch argument key: {item!r}')
        values[key] = value
    return values


def launch_assignment(key, value):
    """Return a safe ros2 launch token, or None for an optional empty value."""
    if value is None or str(value) == '':
        return None
    return f'{key}:={value}'


def launch_bool(value, default=False):
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in ('1', 'true', 'yes', 'on'):
        return True
    if text in ('0', 'false', 'no', 'off'):
        return False
    raise ValueError(f'invalid launch boolean {value!r}')


def vio_record_requested(mode, launch_overrides):
    """Whether this composition publishes the split VIO odom worth recording.

    The dedicated VIO modes already record it by default. B requires both the
    VIO consumer and the explicit ``allow_b_vio`` opt-in. This is recording
    policy only; it never enables VIO by itself.
    """
    if mode in ('d_fl2_vio', 'd_fl2_vio_pose6', 'd_proxy_vio'):
        return True
    if mode not in MODES or MODES[mode].get('native'):
        return False
    if not launch_bool(launch_overrides.get('enable_fl2_vio'), False):
        return False
    if mode == 'd_b' and not launch_bool(
            launch_overrides.get('allow_b_vio'), False):
        return False
    return True


def resolve_huber_settings(mode, reuse, recompute, delta_px, launch_overrides):
    """Resolve explicit Huber mode without letting legacy flags override it.

    No CLI/launch selection means the legacy ``double`` baseline. ``current``
    and ``source`` remain explicit single-Huber experiments. An explicit
    ``mode`` always wins over legacy aliases; this keeps old CSV/run
    reproduction and avoids silently changing the baseline after inconclusive
    full-sequence accuracy evidence.
    """
    overrides = dict(launch_overrides or {})
    for key, attr, converter in (
            ('b_reuse_source_huber', 'reuse', launch_bool),
            ('b_recompute_huber', 'recompute', launch_bool),
            ('b_huber_delta_px', 'delta_px', float)):
        if key in overrides:
            try:
                value = converter(overrides[key])
            except (ValueError, TypeError) as exc:
                raise ValueError(f'invalid {key}: {overrides[key]!r}') from exc
            if attr == 'reuse':
                reuse = value
            elif attr == 'recompute':
                recompute = value
            else:
                delta_px = value
    if mode is None:
        if recompute:
            # Must match accumulateReprojection: recompute wins over reuse.
            mode = 'current'
        elif reuse:
            mode = 'source'
        else:
            # Both legacy flags absent (or explicitly false): reproduce the
            # historical B source-Huber * host-Huber baseline.
            mode = 'double'
    if mode not in ('current', 'source', 'double'):
        raise ValueError(f'invalid b_huber_mode {mode!r}')
    return {
        'mode': mode,
        'reuse_source': mode == 'source',
        'recompute': mode == 'current',
        'delta_px': float(delta_px),
    }


def median_or_none(values):
    values = [x for x in values if x is not None and math.isfinite(x)]
    return float(statistics.median(values)) if values else None


def _factor_identity(row, fallback_index):
    sequence = (row.get('sequence') or '').strip()
    stamp = (row.get('factor_stamp') or row.get('host_stamp') or '').strip()
    if sequence:
        return 'seq:' + sequence
    if stamp:
        return 'stamp:' + stamp
    return f'row:{fallback_index}'


def summarize_factor_debug(path):
    """Independently summarize host factor debug CSV (never infer absent data).

    Denominator: unique factor identities with obs_in > 0; when obs_in is absent
    (older CSV), unique identities with used > 0. Numerator: those identities'
    last row whose result is accepted/evaluated_only? Only result=accepted is
    accepted; evaluated_only is not an injected accepted factor.
    """
    rows, fields = read_csv_rows(path)
    if not fields:
        return {
            'available': False, 'rows': len(rows), 'columns': fields,
            'residual_frames': None, 'accepted_factors': None,
            'coverage_ratio': None, 'r_mean_abs_px': None,
            'residual_px_median': None, 'huber_median': None,
            'obs_weight_median': None, 'huber_source': None,
            'coverage_definition': None,
        }
    by_factor = {}
    for index, row in enumerate(rows):
        by_factor[_factor_identity(row, index)] = row
    if 'obs_in' in fields:
        eligible = [row for row in by_factor.values()
                    if (finite_float(row.get('obs_in')) or 0.0) > 0]
        denominator_field = 'obs_in>0'
    else:
        eligible = [row for row in by_factor.values()
                    if (finite_float(row.get('used')) or 0.0) > 0]
        denominator_field = 'used>0 (obs_in column absent)'
    accepted = [row for row in eligible
                if (row.get('result') or '').strip() == 'accepted']
    residual_values = [finite_float(row.get('r_mean_abs_px')) for row in accepted]
    huber_values = [finite_float(row.get('huber_median')) for row in accepted]
    obs_weight_values = [finite_float(row.get('obs_weight_median'))
                         for row in accepted]
    # Newer debug CSV records the actual per-factor source. Prefer it over
    # launch-value inference; legacy CSVs leave this null and the caller may
    # supply the effective launch configuration as an explicit fallback.
    source_counts = {}
    for row in by_factor.values():
        source = (row.get('huber_source') or '').strip()
        if source:
            source_counts[source] = source_counts.get(source, 0) + 1
    observed_sources = sorted(source_counts)
    if len(observed_sources) == 1:
        observed_huber_source = observed_sources[0]
    elif observed_sources:
        observed_huber_source = 'mixed:' + ','.join(observed_sources)
    else:
        observed_huber_source = None
    return {
        'available': True,
        'rows': len(rows),
        'columns': fields,
        'unique_factors': len(by_factor),
        'residual_frames': len(eligible),
        'accepted_factors': len(accepted),
        'coverage_ratio': (len(accepted) / len(eligible)) if eligible else None,
        'coverage_definition': (
            f'unique sequence/factor_stamp rows with {denominator_field}; '
            'numerator=same identities whose last row result=accepted'),
        'r_mean_abs_px': (
            sum(x for x in residual_values if x is not None) /
            len([x for x in residual_values if x is not None])
            if any(x is not None for x in residual_values) else None),
        'r_mean_abs_px_median': median_or_none(residual_values),
        'residual_px_median': median_or_none(residual_values),
        'huber_median': median_or_none(huber_values),
        'obs_weight_median': median_or_none(obs_weight_values),
        'huber_source': observed_huber_source,
        'huber_source_counts': source_counts,
        'missing_metric_columns': [
            name for name in ('r_mean_abs_px', 'huber_median', 'obs_weight_median')
            if name not in fields],
    }


def summarize_residual_csv(path):
    rows, fields = read_csv_rows(path)
    if not fields:
        return {'available': False, 'rows': len(rows), 'columns': fields,
                'residual_rows': None, 'residual_frames': None,
                'residual_px_median': None, 'huber_median': None}
    residual = [finite_float(row.get('pixel_error_px')) for row in rows]
    huber = [finite_float(row.get('huber_weight')) for row in rows]
    stamps = {(row.get('stamp') or '').strip() for row in rows
              if (row.get('stamp') or '').strip()}
    return {
        'available': True, 'rows': len(rows), 'columns': fields,
        'residual_rows': len(rows), 'residual_frames': len(stamps) or None,
        'residual_px_median': median_or_none(residual),
        'huber_median': median_or_none(huber),
        'missing_metric_columns': [
            name for name in ('pixel_error_px', 'huber_weight')
            if name not in fields],
    }


def audit_b_diagnostics(out, debug_path=None, residual_path=None,
                        factor_trace_path=None, export_trace_path=None,
                        huber_settings=None, min_coverage=0.0):
    """Collect B artifacts and calculate explicit, reproducible metrics."""
    out = Path(out)
    debug_path = Path(debug_path or out / 'factor_information_debug.csv')
    factor_trace_path = Path(factor_trace_path or out / 'factor_trace.csv')
    export_trace_path = Path(export_trace_path or out / 'export_trace.csv')
    residual_candidates = []
    if residual_path:
        residual_candidates.append(Path(residual_path))
    else:
        for pattern in ('*_residuals.csv', '*residual*.csv', 'lv_residuals.csv'):
            residual_candidates.extend(out.glob(pattern))
    # Exclude derived summaries and duplicate paths; newest file is the one
    # produced by this runner when a caller uses a nonstandard residual name.
    residual_candidates = sorted({p.resolve(): p for p in residual_candidates
                                  if p.is_file() and not any(
                                      suffix in p.name for suffix in
                                      ('.time_fit.', '.poses.', '.pnp.', '.frame_summary.', '.tri.'))
                                  }.values(),
                                 key=lambda p: (p.stat().st_mtime_ns, p.name),
                                 reverse=True)
    residual_path = residual_candidates[0] if residual_candidates else None
    artifacts = {
        'residual_csv': file_audit(residual_path, row_count=True),
        'factor_information_debug_csv': file_audit(debug_path, row_count=True),
        'factor_trace_csv': file_audit(factor_trace_path, row_count=True),
        'export_trace_csv': file_audit(export_trace_path, row_count=True),
    }
    debug_summary = summarize_factor_debug(debug_path)
    residual_summary = summarize_residual_csv(residual_path) if residual_path else {
        'available': False, 'residual_rows': None, 'residual_frames': None,
        'residual_px_median': None, 'huber_median': None,
    }
    settings = dict(huber_settings or {})
    # factor_adapter: recompute wins; otherwise reuse_source selects obs.weight;
    # both false retains legacy source-Huber * host-current-Huber weighting.
    configured_mode = settings.get('mode')
    if configured_mode == 'double':
        configured_huber_source = 'legacy_quality_x_obs'
    elif configured_mode == 'source':
        configured_huber_source = 'b_source'
    elif configured_mode == 'current':
        configured_huber_source = 'host_recomputed'
    else:
        configured_huber_source = (
            'b_source' if settings.get('reuse_source') and
            not settings.get('recompute') else
            'host_recomputed' if settings.get('recompute') else
            'legacy_quality_x_obs')
    huber_source = debug_summary.get('huber_source') or configured_huber_source
    debug_summary['configured_huber_source'] = configured_huber_source
    return {
        'artifacts': artifacts,
        'factor_debug': debug_summary,
        'residual_csv': residual_summary,
        'residual_frames': debug_summary['residual_frames'],
        'accepted_factors': debug_summary['accepted_factors'],
        'coverage_ratio': debug_summary['coverage_ratio'],
        'r_mean_abs_px': debug_summary['r_mean_abs_px'],
        'residual_px_median': debug_summary['residual_px_median'],
        'raw_residual_px_median': residual_summary.get('residual_px_median'),
        'huber_median': debug_summary['huber_median'],
        'obs_weight_median': debug_summary['obs_weight_median'],
        'huber_source': huber_source,
        'huber_source_counts': debug_summary.get('huber_source_counts'),
        'configured_huber_source': configured_huber_source,
        'huber_settings': settings,
        'coverage_definition': debug_summary['coverage_definition'],
        'min_coverage': float(min_coverage),
        'low_coverage': bool(
            min_coverage > 0 and debug_summary['coverage_ratio'] is not None and
            debug_summary['coverage_ratio'] < min_coverage),
        'coverage_unavailable': bool(
            min_coverage > 0 and debug_summary['coverage_ratio'] is None),
        'coverage_gate_applied': bool(min_coverage > 0),
        'note': ('Top-level residual/coverage metrics come from accepted rows '
                 'of factor_information_debug.csv. Raw per-observation residual '
                 'statistics are under residual_csv and are never substituted '
                 'for missing host columns.'),
    }


PROFILE_PATH_KEYS = (
    'bag', 'camera_intrinsic_yaml', 'visual_b_params_file',
    'fl2_params_file', 'fl2_camera_params_file', 'fast_calib_result',
)
PROFILE_REQUIRED = (
    'bag', 'img_time_offset', 'camera_intrinsic_yaml',
    'visual_b_params_file', 'fl2_params_file',
)


def load_experiment_profile(path, sequence=None):
    """Load and fail-fast validate a per-sequence profile.

    A profile may be a flat mapping or contain `sequences: {name: mapping}`.
    Relative paths resolve against the profile directory. Required calibration
    and launch files must exist. visual_b/fast-calib extrinsics are parsed so a
    missing Rcl/Pcl cannot silently fall back to Retail values.
    """
    import yaml
    source = Path(path).expanduser().resolve()
    if not source.is_file():
        raise ValueError(f'profile does not exist: {source}')
    data = yaml.safe_load(source.read_text()) or {}
    if not isinstance(data, dict):
        raise ValueError('profile root must be a mapping')
    selected_name = None
    if 'sequences' in data:
        sequences = data['sequences']
        if not isinstance(sequences, dict) or not sequences:
            raise ValueError('profile sequences must be a non-empty mapping')
        selected_name = sequence or data.get('default_sequence')
        if not selected_name:
            raise ValueError('--sequence is required for a profile with sequences')
        if selected_name not in sequences:
            raise ValueError(f'unknown profile sequence {selected_name!r}; '
                             f'choices: {sorted(sequences)}')
        selected = sequences[selected_name]
        defaults = {k: v for k, v in data.items()
                    if k not in ('sequences', 'default_sequence')}
        merged = deep_merge(defaults, selected or {})
    else:
        if sequence:
            raise ValueError('--sequence requires a profile containing sequences')
        merged = data
    if not isinstance(merged, dict):
        raise ValueError('selected profile must be a mapping')
    missing = [key for key in PROFILE_REQUIRED
               if merged.get(key) is None or merged.get(key) == '']
    if missing:
        raise ValueError('profile missing required keys: ' + ', '.join(missing))
    resolved = dict(merged)
    for key in PROFILE_PATH_KEYS:
        value = merged.get(key)
        if value in (None, ''):
            resolved[key] = ''
            continue
        p = Path(str(value)).expanduser()
        if not p.is_absolute():
            p = source.parent / p
        p = p.resolve()
        if key == 'bag':
            if not p.is_dir() or not (p / 'metadata.yaml').is_file():
                raise ValueError(f'profile bag directory/metadata.yaml missing: {p}')
        elif not p.is_file():
            raise ValueError(f'profile {key} file missing: {p}')
        resolved[key] = str(p)
    offset = finite_float(resolved.get('img_time_offset'))
    if offset is None:
        raise ValueError('profile img_time_offset must be a finite number')
    resolved['img_time_offset'] = offset
    visual_b_path = Path(resolved['visual_b_params_file'])
    visual_text = visual_b_path.read_text(errors='replace')
    # The B exporter can take T_cl from fast_calib_result, but when it is not
    # supplied the sequence-specific visual_b YAML itself must carry Rcl/Pcl.
    if not resolved.get('fast_calib_result'):
        for key in ('Rcl', 'Pcl'):
            match = re.search(r'^\s*' + key + r'\s*:\s*\[([^\]]*)\]',
                              visual_text, re.MULTILINE)
            expected = 9 if key == 'Rcl' else 3
            if not match:
                raise ValueError(
                    f'profile visual_b_params_file lacks {key}; refusing implicit '
                    f'Retail extrinsic fallback: {visual_b_path}')
            numbers = [x for x in re.split(r'[\s,]+', match.group(1).strip()) if x]
            if len(numbers) != expected:
                raise ValueError(
                    f'{key} in {visual_b_path} must contain {expected} numbers')
            try:
                values = [float(x) for x in numbers]
            except ValueError as exc:
                raise ValueError(f'{key} contains a non-number') from exc
            if not all(math.isfinite(x) for x in values):
                raise ValueError(f'{key} contains non-finite values')
    if resolved.get('fast_calib_result'):
        calib_text = Path(resolved['fast_calib_result']).read_text(errors='replace')
        for key, expected in (('Rcl', 9), ('Pcl', 3)):
            match = re.search(r'^\s*' + key + r'\s*:\s*\[([^\]]*)\]',
                              calib_text, re.MULTILINE)
            if not match:
                raise ValueError(f'fast_calib_result lacks {key}: '
                                 f'{resolved["fast_calib_result"]}')
            nums = [x for x in re.split(r'[\s,]+', match.group(1).strip()) if x]
            if len(nums) != expected:
                raise ValueError(f'{key} in fast_calib_result needs {expected} values')
    camera_text = Path(resolved['camera_intrinsic_yaml']).read_text(errors='replace')
    if not re.search(r'^\s*(fx|cam_fx|camera_matrix)\s*:', camera_text, re.MULTILINE):
        raise ValueError(
            'camera_intrinsic_yaml has neither fx/cam_fx nor camera_matrix')
    file_hashes = {}
    for key in PROFILE_PATH_KEYS:
        if not resolved.get(key):
            continue
        target = Path(resolved[key])
        if key == 'bag':
            target = target / 'metadata.yaml'
        file_hashes[key] = {'path': str(target), 'sha256': sha256(target)}
    return {
        'path': str(source), 'sha256': sha256(source),
        'sequence': selected_name, 'resolved': resolved,
        'file_sha256': file_hashes,
        'required_keys': list(PROFILE_REQUIRED),
        'extrinsic_source': (resolved.get('fast_calib_result') or
                             str(visual_b_path)),
        'semantics': ('Explicit per-sequence files were validated; no implicit '
                      'Retail visual-B/calibration fallback is used.'),
    }


def capture_topology(env, out, topics):
    """Best-effort graph evidence; absence is recorded, not treated as proof."""
    evidence = {'captured_utc': datetime.now(timezone.utc).isoformat(),
                'topics': {}, 'errors': []}
    commands = {
        'node_list': ['ros2', 'node', 'list'],
        'topic_list_verbose': ['ros2', 'topic', 'list', '-v'],
    }
    for name, argv in commands.items():
        try:
            cp = subprocess.run(argv, env=env, text=True, capture_output=True,
                               timeout=25)
            evidence[name] = {'rc': cp.returncode, 'stdout': cp.stdout,
                              'stderr': cp.stderr}
        except (subprocess.TimeoutExpired, OSError) as exc:
            evidence['errors'].append(f'{name}: {exc}')
    for topic in sorted(set(topics)):
        try:
            cp = subprocess.run(['ros2', 'topic', 'info', topic, '--verbose'],
                                env=env, text=True, capture_output=True,
                                timeout=15)
            evidence['topics'][topic] = {'rc': cp.returncode,
                                         'stdout': cp.stdout,
                                         'stderr': cp.stderr}
        except (subprocess.TimeoutExpired, OSError) as exc:
            evidence['topics'][topic] = {'error': str(exc)}
    (out / 'topology.json').write_text(json.dumps(evidence, indent=2))
    return evidence


def trajectory_health(path):
    rows = []
    try:
        with Path(path).open(errors='replace') as f:
            for line in f:
                if not line.strip() or line.startswith('#'):
                    continue
                p = line.split()
                if len(p) >= 8:
                    values = [float(x) for x in p[:8]]
                    if all(map(math_isfinite, values)):
                        rows.append(values)
    except (OSError, ValueError):
        pass
    if len(rows) < 2:
        return {'rows': len(rows)}
    import numpy as np
    by_stamp = {float(row[0]): row for row in rows}
    a = np.asarray([by_stamp[t] for t in sorted(by_stamp)])
    dt = np.diff(a[:, 0])
    steps = np.linalg.norm(np.diff(a[:, 1:4], axis=0), axis=1)
    max_step_index = int(np.argmax(steps)) if len(steps) else None
    return {
        'rows': len(a), 'raw_rows': len(rows),
        'duplicate_or_reversed_dt': int(len(rows) - len(a)),
        'first_s': float(a[0, 0]), 'last_s': float(a[-1, 0]),
        'duration_s': float(a[-1, 0] - a[0, 0]),
        'max_gap_s': float(dt.max()) if len(dt) else 0.0,
        'path_m': float(steps.sum()), 'max_step_m': float(steps.max()),
        'max_step_dt_s': (float(dt[max_step_index])
                          if max_step_index is not None else None),
        'max_step_from_s': (float(a[max_step_index, 0])
                            if max_step_index is not None else None),
        'max_step_to_s': (float(a[max_step_index + 1, 0])
                          if max_step_index is not None else None),
        'end_xyz': a[-1, 1:4].tolist(),
        'end_distance_from_start_m': float(np.linalg.norm(a[-1, 1:4] - a[0, 1:4])),
        'duplicate_or_reversed_dt': 0,
    }


def trajectory_motion_audit(health, max_step_m=2.0, max_speed_mps=10.0,
                            min_speed_duration_s=20.0,
                            max_step_gap_s=0.5, max_path_m=0.0,
                            max_end_distance_m=0.0):
    """Flag physically implausible/diverged trajectories, not ATE error.

    A large displacement across a long recording gap is left to the coverage
    gate instead of being called a jump. Average path speed is gated only for
    sufficiently long streams so short windows are not dominated by startup
    transients. Absolute path/end-distance limits are opt-in because legal
    sequence scales vary widely. Zero disables the corresponding limit.
    """
    result = {
        'status': 'pass',
        'semantics': 'Motion-plausibility/divergence guard only; not ATE, '
                     'accuracy ranking or a ground-truth endpoint test.',
        'thresholds': {
            'max_step_m': float(max_step_m),
            'max_speed_mps': float(max_speed_mps),
            'min_speed_duration_s': float(min_speed_duration_s),
            'max_step_gap_s': float(max_step_gap_s),
            'max_path_m': float(max_path_m),
            'max_end_distance_m': float(max_end_distance_m),
        },
        'failed_streams': [],
        'skipped_large_steps_over_gap_s': float(max_step_gap_s),
        'streams': {},
    }
    for name, h in health.items():
        reasons = []
        duration = float(h.get('duration_s', 0.0) or 0.0)
        path = h.get('path_m')
        speed = (float(path) / duration
                 if path is not None and duration > 0 else None)
        step_dt = h.get('max_step_dt_s')
        step = h.get('max_step_m')
        step_gap_exempt = False
        if (max_step_m > 0 and step is not None and
                float(step) > max_step_m):
            if step_dt is not None and float(step_dt) > max_step_gap_s:
                step_gap_exempt = True
            else:
                reasons.append('MAX_STEP')
        if (max_speed_mps > 0 and speed is not None and
                duration >= min_speed_duration_s and speed > max_speed_mps):
            reasons.append('PATH_SPEED')
        if max_path_m > 0 and path is not None and float(path) > max_path_m:
            reasons.append('MAX_PATH')
        end_distance = h.get('end_distance_from_start_m')
        if (max_end_distance_m > 0 and end_distance is not None and
                float(end_distance) > max_end_distance_m):
            reasons.append('MAX_END_DISTANCE')
        failed = bool(reasons)
        if failed:
            result['failed_streams'].append(name)
        result['streams'][name] = {
            'path_m': path, 'duration_s': duration,
            'average_path_speed_mps': speed,
            'max_step_m': step, 'max_step_dt_s': step_dt,
            'max_step_gap_exempt': step_gap_exempt,
            'end_distance_from_start_m': end_distance,
            'reasons': reasons, 'failed': failed,
        }
    if result['failed_streams']:
        result['status'] = 'fail'
    elif not result['streams']:
        result['status'] = 'unavailable'
    return result


def latest_stamp(path):
    """Return the last finite TUM stamp without parsing the whole file."""
    try:
        with Path(path).open('rb') as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - 8192))
            lines = f.read().decode(errors='replace').splitlines()
        for line in reversed(lines):
            if not line.strip() or line.startswith('#'):
                continue
            return float(line.split()[0])
    except (OSError, ValueError, IndexError):
        return None
    return None


def math_isfinite(x):
    import math
    return math.isfinite(x)


class Run:
    def __init__(self, args, env, out):
        self.args, self.env, self.out = args, env, out
        self.children = []
        self.logs = {}
        self.start = time.time()
        self.started_ns = time.time_ns()

    def spawn(self, name, argv, log_name, cwd=None):
        log_path = self.out / log_name
        log = log_path.open('wb')
        p = subprocess.Popen(argv, cwd=cwd, env=self.env, stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append((name, p))
        self.logs[name] = str(log_path)
        return p

    def signal_group(self, p, sig):
        try:
            os.killpg(p.pid, sig)
        except ProcessLookupError:
            pass

    def interrupt(self):
        # Signal every recorded PGID even when its leader already exited;
        # launch workers can outlive the launch front-end. SIGCONT first makes
        # a SIGSTOPped fault-injection node able to process SIGINT/SIGTERM.
        pgids = {p.pid for _, p in self.children}
        for pgid in pgids:
            try:
                os.killpg(pgid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        for pgid in pgids:
            try:
                os.killpg(pgid, signal.SIGINT)
            except ProcessLookupError:
                pass
        return pgids

    def stop(self, grace=20, after_interrupt=None):
        pgids = self.interrupt()
        deadline = time.time() + grace
        while time.time() < deadline:
            if all(p.poll() is not None for _, p in self.children):
                break
            time.sleep(0.5)
        if after_interrupt is not None:
            # Runs before SIGTERM so a long but productive final PCD write is
            # not killed at the ordinary node-exit grace deadline. The callback
            # itself must be bounded; wait_for_pcd is.
            after_interrupt()
        for pgid in pgids:
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        time.sleep(3)
        for pgid in pgids:
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        results = {name: p.wait() for name, p in self.children}
        return results

    def descendant_exes(self):
        roots = {p.pid for _, p in self.children}
        parent_by_pid = {}
        pgid_by_pid = {}
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                stat = (entry / 'stat').read_text().split()
                pid = int(entry.name)
                parent_by_pid[pid] = int(stat[3])
                pgid_by_pid[pid] = int(stat[4])
            except (OSError, IndexError, ValueError):
                pass
        pids = set(roots)
        frontier = set(roots)
        while frontier:
            children = {pid for pid, ppid in parent_by_pid.items()
                        if ppid in frontier and pid not in pids}
            pids |= children
            frontier = children
        pids |= {pid for pid, pgid in pgid_by_pid.items() if pgid in roots}
        hashes = {}
        for pid in sorted(pids):
            try:
                exe = os.readlink(f'/proc/{pid}/exe')
                hashes[str(pid)] = {'exe': exe, 'sha256': sha256(exe)}
            except OSError:
                continue
        return hashes


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--profile', default=None)
    pre.add_argument('--sequence', default=None)
    pre_args, _ = pre.parse_known_args()
    if pre_args.sequence and not pre_args.profile:
        raise SystemExit('--sequence requires --profile')
    profile = (load_experiment_profile(pre_args.profile, pre_args.sequence)
               if pre_args.profile else None)
    profile_values = dict(profile['resolved']) if profile else {}
    if profile:
        for alias, canonical in (
                ('start_offset_s', 'start'), ('window_bag_s', 'window'),
                ('camera_intrinsic', 'camera_intrinsic_yaml')):
            if alias in profile_values and canonical not in profile_values:
                profile_values[canonical] = profile_values[alias]
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=sorted(MODES), required=True)
    ap.add_argument('--profile', default=None,
                    help='per-sequence YAML profile (flat or sequences mapping)')
    ap.add_argument('--sequence', default=None,
                    help='sequence key when --profile contains a sequences mapping')
    ap.add_argument('--bag', default=str(DEFAULT_BAG))
    ap.add_argument('--start', type=float, default=0.0)
    ap.add_argument('--window', type=float, default=0.0,
                    help='bag seconds; 0 means to metadata end')
    ap.add_argument('--rate', type=float, default=0.25)
    ap.add_argument('--input-mode', choices=['rosbag', 'direct'], default='rosbag',
                    help='direct: deterministic original-CDR replay inside LIVMapper')
    ap.add_argument('--direct-stall-timeout', type=float, default=120.0)
    ap.add_argument('--direct-preload-all', action='store_true')
    ap.add_argument('--cpus', default='4-7')
    ap.add_argument('--domain', default='auto')
    ap.add_argument('--cyclonedds-max-auto-participants', type=int, default=0,
                    help='0 keeps unset CYCLONEDDS_URI; 10-120 sets an explicit '
                         'CycloneDDS discovery participant-index cap for runs '
                         'with extra managed recorders/CLI clients')
    ap.add_argument('--out', required=True)
    ap.add_argument('--d-workspace', default=DEFAULT_WS)
    ap.add_argument('--msg-workspace', default=DEFAULT_WS)
    ap.add_argument('--adapter-workspace', default=DEFAULT_WS)
    ap.add_argument('--native-fl2-prefix',
                    default='/home/ywj/slam_data/output/d_unified_abc_20261208/native_ws')
    ap.add_argument('--record-topic', action='append', default=[],
                    help='topic:filename.tum; defaults depend on mode')
    ap.add_argument('--record-lio-points', action='store_true',
                    help='record compact frame map points as a managed child; '
                         'includes full body_cloud XYZ for offline recoloring')
    ap.add_argument('--lio-points-stride', type=int, default=1,
                    help='save every Nth frame when --record-lio-points is set')
    ap.add_argument('--expected-node-sha256', action='append', default=[])
    ap.add_argument('--timeout', type=float, default=1800,
                    help='maximum total playback wall seconds')
    ap.add_argument('--grace', type=float, default=25)
    ap.add_argument('--drain-timeout', type=float, default=120)
    ap.add_argument('--first-odom-timeout', type=float, default=150)
    ap.add_argument('--odom-stall-timeout', type=float, default=45)
    ap.add_argument('--extra-params-file', default='')
    ap.add_argument('--img-time-offset', type=float, default=0.1,
                    help='FL2 LiDAR/image clock-domain offset; profile can override')
    ap.add_argument('--visual-img-time-offset', default=None,
                    help='A/B/C image offset; default follows profile offset, else 0.1')
    ap.add_argument('--camera-intrinsic-yaml', default='',
                    help='OpenCV/camera YAML passed to B/A/C calibration')
    ap.add_argument('--fast-calib-result', default='',
                    help='sequence-specific FAST-Calib text containing Rcl/Pcl')
    ap.add_argument('--visual-b-params-file', default='',
                    help='sequence-specific B YAML (including its extrinsics)')
    ap.add_argument('--fl2-params-file', default='',
                    help='sequence-specific FL2 LIO YAML')
    ap.add_argument('--fl2-camera-params-file', default='',
                    help='FL2 camera/blackboard YAML; default: <bag>/camera_pinhole.yaml')
    ap.add_argument('--pcd-max-points', type=int, default=0)
    ap.add_argument('--pcd-save-interval-frames', type=int, default=0)
    ap.add_argument('--pcd-save-uncolored', action='store_true')
    ap.add_argument('--pcd-save-timeout', type=float, default=180.0,
                    help='bounded seconds to wait for stable PCD after SIGINT')
    ap.add_argument('--b-huber-mode', choices=('current', 'source', 'double'),
                    default=None,
                    help='current: one host residual Huber; source: reuse B '
                         'Huber once; double: legacy B*host weighting (default)')
    ap.add_argument('--b-reuse-source-huber', action='store_true',
                    help='legacy alias for --b-huber-mode source')
    ap.add_argument('--b-recompute-huber', action='store_true',
                    help='legacy alias for --b-huber-mode current')
    # Inlier residuals on Retail/Bright sit at 2.2-3.6 px; legacy delta=1.0
    # suppresses them to huber 0.28-0.45 while delta=3.0 keeps inliers at full
    # weight and still clips the 20-50 px outliers (2 sequences, 0/173 worse
    # same-point frames). Overridable per run.
    ap.add_argument('--b-huber-delta-px', type=float, default=3.0)
    ap.add_argument('--min-coverage', type=float, default=0.0,
                    help='explicit LOW_COVERAGE threshold; 0 disables the gate')
    ap.add_argument('--min-traj-coverage-ratio', type=float, default=0.5,
                    help='INCOMPLETE when a recorded trajectory has fewer rows '
                         'than this fraction of input LiDAR frames; 0 disables')
    ap.add_argument('--max-traj-step-m', type=float, default=2.0,
                    help='divergence guard for one adjacent TUM step; 0 disables')
    ap.add_argument('--max-traj-speed-mps', type=float, default=10.0,
                    help='average path-speed guard for windows >=20 s; 0 disables')
    ap.add_argument('--max-traj-path-m', type=float, default=0.0,
                    help='optional absolute path-length divergence limit; 0 disables')
    ap.add_argument('--max-traj-end-distance-m', type=float, default=0.0,
                    help='optional start/end distance limit, not loop closure ATE; 0 disables')
    ap.add_argument('--residual-csv', default='',
                    help='optional B per-observation residual CSV; otherwise auto-discover')
    ap.add_argument('--launch-arg', action='append', default=[], metavar='KEY=VALUE',
                    help='additional ros2 launch argument for parity experiments; repeatable')
    ap.add_argument('--qos-profile', type=Path, default=None,
                    help='override bag playback QoS profile (parity experiments only)')
    ap.add_argument('--play-wall-timeout', type=float, default=0.0,
                    help='override rosbag wall-clock guard seconds; 0 derives from window/rate')
    ap.add_argument('--evaluate-only', action='store_true')
    ap.add_argument('--only-source', default='auto',
                    help='factor source accepted by host; auto follows mode/'
                         'A factor_mode, empty accepts all sources')
    ap.add_argument('--factor-debug', action='store_true',
                    help='write per-factor H/b/proposed/applied diagnostic CSV')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()
    if profile:
        # Explicit command-line values win; defaults are distinguishable via
        # the parser and are replaced by profile values otherwise.
        cli_tokens = {token.split('=', 1)[0] for token in sys.argv[1:]
                      if token.startswith('--')}
        explicit = {action.dest for action in ap._actions
                    if any(option in cli_tokens for option in action.option_strings)}
        aliases = {'start_offset_s', 'window_bag_s', 'camera_intrinsic'}
        unknown = sorted(key for key in profile_values
                         if key not in aliases and not hasattr(args, key) and
                         key not in ('name', 'description'))
        if unknown:
            raise SystemExit('profile keys do not map to runner arguments: ' +
                             ', '.join(unknown))
        for key, value in profile_values.items():
            if hasattr(args, key) and key not in explicit:
                setattr(args, key, value)
        args.profile = pre_args.profile
        args.sequence = pre_args.sequence
    if args.visual_img_time_offset is None:
        args.visual_img_time_offset = (str(args.img_time_offset) if profile
                                       else '0.1')
    native_mode = bool(MODES[args.mode].get('native'))
    if args.rate <= 0 or args.window < 0:
        raise SystemExit('rate must be >0 and window >=0')
    if args.min_coverage < 0 or args.min_coverage > 1:
        raise SystemExit('--min-coverage must be in [0,1] (0 disables the gate)')
    if (not math.isfinite(args.min_traj_coverage_ratio) or
            args.min_traj_coverage_ratio < 0 or args.min_traj_coverage_ratio > 1):
        raise SystemExit('--min-traj-coverage-ratio must be finite in [0,1]')
    if args.pcd_save_timeout < 0:
        raise SystemExit('--pcd-save-timeout must be >=0')
    if (args.pcd_max_points < 0 or args.pcd_save_interval_frames < 0 or
            not math.isfinite(args.b_huber_delta_px) or
            args.b_huber_delta_px <= 0):
        raise SystemExit('PCD counts must be >=0 and b-huber-delta-px finite >0')
    out = Path(args.out).expanduser().resolve()
    args.out = str(out)
    if out.exists():
        raise SystemExit(f'--out must not exist: {out}')
    parent = out.parent
    if not parent.is_dir():
        raise SystemExit(f'--out parent is not a directory: {parent}')
    expected_node_hashes = list(args.expected_node_sha256)
    if args.mode == 'd_native_parity':
        # Both sides execute core FL2 code. Checking only the LIO launcher can
        # silently pair a patched LIO process with a stale VIO process.
        vio_exe = (Path(args.d_workspace) / 'install/fast_livo_split/lib/'
                   'fast_livo_split/fl2_vio_node')
        if not vio_exe.is_file():
            raise SystemExit(f'parity VIO executable missing: {vio_exe}')
        expected_node_hashes.append(f'{vio_exe}={sha256(vio_exe)}')
    args.expected_node_sha256 = list(dict.fromkeys(expected_node_hashes))
    for expected in args.expected_node_sha256:
        path, want = expected.split('=', 1) if '=' in expected else ('', '')
        actual = sha256(path)
        if actual != want.lower():
            raise SystemExit(f'node SHA256 mismatch for {path}: actual={actual} expected={want}')
    domain = choose_domain(args.domain)
    tag = re.sub(r'[^A-Za-z0-9_]', '_', out.name)
    frame = f'/lio/du_{tag}/frame'
    image_time = f'/lio/du_{tag}/image_time'
    factor = f'/lio/du_{tag}/visual_factor'
    super_prefix = f'/lio/du_{tag}'
    launch_overrides = parse_launch_assignments(args.launch_arg)
    vio_topic = (f'{super_prefix}/vio_odom' if MODES[args.mode]['source'] == 'superlio'
                 else '/lio/fl2/visual_post_odom')
    if native_mode:
        records = args.record_topic or [
            '/aft_mapped_to_init:pre.tum',
            '/aft_mapped_lidar_to_init:post.tum',
        ]
        if args.mode == 'native_vio':
            records.append('/vio/odom_lidar:vio.tum')
    else:
        records = args.record_topic or [
            f'{super_prefix if MODES[args.mode]["source"] == "superlio" else "/lio/fl2"}/pre_visual_odom:pre.tum',
            f'{super_prefix if MODES[args.mode]["source"] == "superlio" else "/lio/fl2"}/post_visual_odom:post.tum',
        ]
        if args.mode in ('d_lio_only', 'd_native_parity') and args.input_mode == 'direct' and not args.record_topic:
            # Native post.tum is the LiDAR-frame pose T_wl=T_wi*T_il, not the
            # split's legacy IMU-frame post_visual_odom stream.
            records[1] = '/aft_mapped_lidar_to_init:post.tum'
    if (vio_record_requested(args.mode, launch_overrides) and
            not any(spec.endswith(':vio.tum') for spec in records)):
        records.append(f'{vio_topic}:vio.tum')
    if args.mode == 'd_native_parity' and not args.record_topic:
        # Task 2's parity node republishes the native post-VIO LiDAR-origin
        # state on this exact topic. Append rather than replace pre/post.
        records.append('/vio/odom_lidar:vio.tum')
    record_targets = []
    seen_record_paths = set()
    seen_record_names = set()
    for spec in records:
        topic, filename = spec.rsplit(':', 1)
        if not filename.endswith('.tum'):
            raise SystemExit(f'invalid record spec {spec}')
        path = Path(filename)
        if not path.is_absolute():
            path = out / filename
        resolved = str(path)
        if resolved in seen_record_paths:
            raise SystemExit(f'duplicate recording output path: {resolved}')
        if path.name in seen_record_names:
            raise SystemExit(f'duplicate recording filename for metadata: {path.name}')
        seen_record_paths.add(resolved)
        seen_record_names.add(path.name)
        record_targets.append({'topic': topic, 'filename': path.name,
                                'path': resolved})
    bag_duration = bag_duration_s(args.bag)
    available_duration = max(0.0, bag_duration - args.start) if bag_duration else 0.0
    playback_duration = (min(args.window, available_duration)
                         if args.window > 0 else available_duration)
    # Humble's rosbag2 player has no playback-duration option. For a partial
    # rosbag window, materialize a hard-window bag with unchanged CDR rows.
    # Direct replay already filters in-process and must not pre-slice.
    bag_playback = {
        'requested_bag': str(Path(args.bag).resolve()),
        'playback_bag': str(Path(args.bag).resolve()),
        'window_enforcement': ('in_process_direct' if args.input_mode == 'direct'
                               else 'entire_bag_no_hard_window'),
        'start_offset_s': float(args.start),
        'requested_window_bag_s': float(args.window),
        'manifest_duration_s': bag_duration,
        'playback_duration_s': playback_duration,
        'window_manifest': None,
    }
    if args.input_mode == 'rosbag' and (args.window > 0 or args.start > 0):
        message_window = bag_message_window(args.bag, args.start, args.window)
        # Equality still requires slicing: the hard interval is [begin,end),
        # while playing the source to EOF would include the last-timestamp
        # message at exactly end. Only end > last proves no row is excluded.
        reaches_eof = (message_window['end_ns'] is None or
                       message_window['end_ns'] > message_window['last_ns'])
        if not reaches_eof or args.start > 0:
            # Created after the run directory exists; dry-run still reports
            # that slicing is required without writing a bag. A nonzero start
            # is also materialized so both direct and rosbag use the first
            # selected message timestamp as their common origin.
            bag_playback.update({
                'window_enforcement': 'materialized_hard_window_bag',
                'start_offset_s': 0.0,
                'source_start_offset_s': float(args.start),
                'pending_window_bag': True,
            })
        else:
            bag_playback['window_enforcement'] = 'requested_window_reaches_eof'
    params = {
        'frame_topic': frame, 'image_time_topic': image_time,
        'factor_topic': factor, 'visual_odom_topic': vio_topic,
        'trajectory_prefix': super_prefix, 'rgb_pcd_path': '',
        'rgb_dense_cloud_topic': '', 'use_external_covariance': True,
        'native_parity': args.mode == 'd_native_parity',
    }
    if args.evaluate_only:
        if native_mode:
            raise SystemExit('--evaluate-only is only supported by the D LIO node')
        params['evaluate_only'] = True
    # compose.launch.py applies these after extra_overrides. Reject them here
    # instead of silently accepting a value that the node will never see.
    launch_owned = {
        'vio_update_en', 'fl2_b_inject', 'only_source', 'factor_debug_csv',
        'max_factor_age_s', 'factor_time_mode', 'max_pose_gap_s',
        'factor_info_scale', 'max_dx_rot_rad', 'max_dx_pos_m',
        'b_reuse_source_huber', 'b_recompute_huber', 'b_huber_delta_px',
        'b_iterations',
        'b_anchor_age_inflation', 'b_anchor_age_scale_s',
        'b_map_outlier_min_excess_px', 'factor_queue_depth', 'b_info_ratio',
        'b_prior_cov_inflation', 'subscribe_imu_propagate',
        'full_state_cross_coupling', 'factor_trace_csv',
        'point_record_dir', 'point_record_stride', 'state_stage_csv',
    }
    extra_data, extra_hash = load_extra_overrides(
        args.extra_params_file, params)
    direct_done = out / 'parity_direct_done.json'
    runtime_elf_record = out / 'runtime_elf_self.json'
    if args.input_mode == 'direct':
        if extra_data is None:
            extra_data = {}
        root_params = extra_data.setdefault('/**', {}).setdefault('ros__parameters', {})
        parity_params = root_params.setdefault('parity', {})
        parity_params.update({
            'direct_bag': str(Path(args.bag).resolve()),
            'direct_start': float(args.start),
            'direct_window': float(args.window),
            'direct_stall_timeout': float(args.direct_stall_timeout),
            'direct_preload_all': bool(args.direct_preload_all),
            'direct_done_path': str(direct_done),
            'runtime_elf_path': str(runtime_elf_record),
            'native_image_input': True,
        })
    if extra_data:
        extra_data = substitute_out(extra_data, out)
    extra_ros = {}
    if extra_data:
        extra_root = extra_data.get('/**', {})
        extra_ros = extra_root.get('ros__parameters', {})
        extra_split = extra_ros.get('split', {}) if isinstance(extra_ros, dict) else {}
        blocked = sorted(set(extra_split) & launch_owned)
        if blocked:
            raise ValueError(
                'extra params contain launch-owned split keys: ' +
                ', '.join(blocked) + '; add/use an explicit runner argument')
    launch_overrides = parse_launch_assignments(args.launch_arg)
    huber_settings = resolve_huber_settings(
        mode=args.b_huber_mode,
        reuse=args.b_reuse_source_huber,
        recompute=args.b_recompute_huber,
        delta_px=args.b_huber_delta_px,
        launch_overrides=launch_overrides)
    if not math.isfinite(huber_settings['delta_px']) or huber_settings['delta_px'] <= 0:
        raise ValueError('effective b_huber_delta_px must be finite >0')
    pcd_settings = {
        'max_points': args.pcd_max_points,
        'save_interval_frames': args.pcd_save_interval_frames,
        'save_uncolored': args.pcd_save_uncolored,
    }
    for key, attr, converter in (
            ('pcd_max_points', 'max_points', int),
            ('pcd_save_interval_frames', 'save_interval_frames', int),
            ('pcd_save_uncolored', 'save_uncolored', launch_bool)):
        if key in launch_overrides:
            try:
                pcd_settings[attr] = converter(launch_overrides[key])
            except (ValueError, TypeError) as exc:
                raise ValueError(f'invalid {key}: {launch_overrides[key]!r}') from exc
    if pcd_settings['max_points'] < 0 or pcd_settings['save_interval_frames'] < 0:
        raise ValueError('effective PCD point/frame counts must be >=0')
    pcd_extra = {}
    if isinstance(extra_ros, dict):
        visual_extra = extra_ros.get('super_livo_visual', {})
        if isinstance(visual_extra, dict):
            pcd_extra = {key: value for key, value in visual_extra.items()
                         if key.startswith('pcd.')}
    if 'pcd.max_points' in pcd_extra:
        pcd_settings['max_points'] = int(pcd_extra['pcd.max_points'])
    if 'pcd.save_interval_frames' in pcd_extra:
        pcd_settings['save_interval_frames'] = int(
            pcd_extra['pcd.save_interval_frames'])
    if 'pcd.save_uncolored' in pcd_extra:
        pcd_settings['save_uncolored'] = launch_bool(
            pcd_extra['pcd.save_uncolored'])
    if isinstance(extra_ros, dict):
        visual_extra = extra_ros.get('super_livo_visual', {})
        if isinstance(visual_extra, dict) and isinstance(visual_extra.get('pcd'), dict):
            for key, value in visual_extra['pcd'].items():
                pcd_extra[f'pcd.{key}'] = value
    effective_visual = launch_overrides.get(
        'visual', MODES[args.mode]['visual'])
    pcd_enabled = (effective_visual == 'b' and pcd_settings['max_points'] != 0)
    factor_debug_enabled = args.factor_debug or args.mode == 'd_b'
    pcd_settings['enabled_for_run'] = pcd_enabled
    pcd_settings['enable_basis'] = (
        'd_b and effective pcd.max_points != 0; 0 disables B accumulation')
    only_source = args.only_source
    if only_source == 'auto':
        only_source = {
            'd_a': 'a-pipeline-correction', 'd_b': 'b-world-points',
            'd_c': 'c-host-rays',
            'd_fl2_vio_pose6': 'fl2-vio-pose',
        }.get(args.mode, '')
        if args.mode == 'd_a':
            a_export = extra_ros.get('a_export', {}) if isinstance(extra_ros, dict) else {}
            if a_export.get('factor_mode') == 'reprojection':
                only_source = 'a-world-points'
    source_paths = [
        'solution_d_fastlivo2/scripts/fl2_experiment.py',
        'solution_d_fastlivo2/scripts/record_trajectory.py',
        'solution_d_fastlivo2/scripts/trajectory_accuracy.py',
        'solution_d_fastlivo2/launch/compose.launch.py',
        'solution_d_fastlivo2/config/replay_qos.yaml',
        'solution_d_fastlivo2/ws_src/fast_livo_split/include/fast_livo_split/factor_adapter.hpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/fl2_lio_node.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/fl2_vio_node.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/include/fast_livo_split/vio_parity_codec.hpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/tests/test_vio_parity_codec.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/CMakeLists.txt',
        'solution_d_fastlivo2/ws_src/fast_livo_split_msgs/srv/ProcessVioFrame.srv',
        'solution_d_fastlivo2/ws_src/fast_livo_split_msgs/msg/VioParityVoxel.msg',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/image_time_relay.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/tests/test_split_types.cpp',
        'solution_d_fastlivo2/ws_src/visual_factor_adapters/src/snapshot_retry.cpp',
        'solution_d_fastlivo2/ws_src/visual_factor_adapters/include/visual_factor_adapters/snapshot_retry.hpp',
        'solution_d_fastlivo2/ws_src/visual_factor_adapters/src/c_factor_exporter.cpp',
        'solution_d_fastlivo2/ws_src/visual_factor_adapters/tests/test_snapshot_retry.cpp',
    ]
    manifest = {
        'schema': 'd-fl2-experiment-v1', 'created_utc': datetime.now(timezone.utc).isoformat(),
        'mode': args.mode, 'domain': domain, 'bag': args.bag,
        'bag_playback': bag_playback,
        'start_offset_s': args.start, 'window_bag_s': args.window,
        'rate': args.rate, 'cpus': args.cpus, 'out': str(out),
        'bag_duration_s': bag_duration, 'playback_duration_s': playback_duration,
        'expected_header_end_s': None,
        'end_time_basis': 'first valid odom stamp + playback_duration; bag metadata start is wall-clock',
        'topics': params, 'only_source': only_source,
        'trajectory_semantics': ({
            'pre.tum': '/aft_mapped_to_init: native FL2 IMU-origin state',
            'post.tum': '/aft_mapped_lidar_to_init: native FL2 LiDAR-origin state',
            'vio.tum': '/vio/odom_lidar: native post-VIO LiDAR-origin state',
        } if native_mode else {
            'pre.tum': 'D pre-visual IMU-origin LIO state',
            'post.tum': ('/aft_mapped_lidar_to_init: native FL2 LiDAR-origin state (parity direct)'
                         if args.mode == 'd_lio_only' and args.input_mode == 'direct'
                         and not args.record_topic else
                         'D post-update IMU-origin LIO state; accepts only fl2-vio-pose in pose6 mode'
                         if args.mode == 'd_fl2_vio_pose6' else
                         'D post-update IMU-origin LIO state; no external factors in d_lio_only/d_fl2_vio'
                         if args.mode in ('d_lio_only', 'd_fl2_vio') else
                         'D post-external-factor-update IMU-origin LIO state'),
            **({'vio.tum': 'D fl2_vio_node IMU-origin visual state on visual image-time stamp'}
               if vio_record_requested(args.mode, launch_overrides) else {}),
            **({'vio.tum': '/vio/odom_lidar: native post-VIO LiDAR-origin state republished by parity output'}
               if args.mode == 'd_native_parity' else {}),
        }),
        'recorders': records, 'record_targets': record_targets,
        'args': {k: (str(v) if isinstance(v, Path) else v)
                 for k, v in vars(args).items()},
        'profile': profile,
        'sequence_profile': profile,
        'huber_params': {
            'mode': huber_settings['mode'],
            'b_reuse_source_huber': huber_settings['reuse_source'],
            'b_recompute_huber': huber_settings['recompute'],
            'b_huber_delta_px': huber_settings['delta_px'],
            'manifest_basis': ('runner value, with last matching --launch-arg '
                               'KEY:=VALUE override applied'),
        },
        'pcd_params': pcd_settings,
        'coverage_semantics': {
            'minimum': args.min_coverage,
            'gate_enabled': args.min_coverage > 0,
            'definition': ('unique factor identities with obs_in>0; numerator '
                           'accepted result; legacy CSV falls back to used>0'),
        },
        'qos_sha256': sha256(QOS),
        'extra_params_sha256': extra_hash,
        'launch_sha256': sha256(ROOT / 'solution_d_fastlivo2/launch/compose.launch.py'),
        'key_source_sha256': {
            rel: sha256(ROOT / rel) for rel in source_paths
        },
        'source_head': subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],
                                      text=True, capture_output=True).stdout.strip(),
        'source_diff_sha256': hashlib.sha256(subprocess.run(
            ['git', '-C', str(ROOT), 'diff', '--', 'solution_d_fastlivo2'],
            capture_output=True).stdout).hexdigest(),
    }
    if args.dry_run:
        print(json.dumps({'dry_run': True, **manifest}, indent=2))
        return
    out.mkdir(parents=True, exist_ok=False)
    if bag_playback.pop('pending_window_bag', False):
        window_dir = out / 'window_bag'
        window_report = create_window_bag(
            args.bag, window_dir, args.start, args.window)
        bag_playback['playback_bag'] = str(window_dir.resolve())
        bag_playback['window_manifest'] = str(
            window_dir / 'window_manifest.json')
        bag_playback['window_sha256'] = window_report['ordered_cdr_sha256']
        (out / 'window_bag_manifest.json').write_text(
            json.dumps(window_report, indent=2) + '\n')
    import yaml
    override = out / 'final_overrides.yaml'
    generated = {'/**': {'ros__parameters': {'split': params}}}
    final_params = deep_merge(extra_data, generated) if extra_data else generated
    override.write_text(yaml.safe_dump(final_params, sort_keys=False))
    manifest['final_effective_params'] = final_params
    # Native FL2's VIO image subscription uses the default RELIABLE QoS. The
    # shared replay profile deliberately offers BEST_EFFORT for D's image
    # consumers; only native_vio needs a reliable publisher. A reliable offer
    # remains compatible with best-effort relay/exporter subscriptions.
    qos_path = args.qos_profile or QOS
    if args.qos_profile:
        manifest['qos_profile'] = str(qos_path)
        manifest['qos_sha256'] = sha256(qos_path)
    elif args.mode == 'native_vio':
        qos_data = yaml.safe_load(QOS.read_text())
        qos_data['/left_camera/image']['reliability'] = 'reliable'
        qos_path = out / 'replay_qos_native_vio.yaml'
        qos_path.write_text(yaml.safe_dump(qos_data, sort_keys=False))
        manifest['qos_profile'] = str(qos_path)
        manifest['qos_sha256'] = sha256(qos_path)
    else:
        manifest['qos_profile'] = str(QOS)
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    env = ros_env(domain, args.d_workspace, args.msg_workspace,
                  args.adapter_workspace,
                  cyclonedds_max_auto_participants=args.cyclonedds_max_auto_participants)
    if native_mode:
        native_setup = Path(args.native_fl2_prefix) / 'install/setup.bash'
        if not native_setup.is_file():
            raise RuntimeError(f'native FL2 setup missing: {native_setup}')
        native_env = subprocess.check_output([
            'bash', '-c', f'set +u; source {native_setup}; /usr/bin/env -0'], env=env)
        env.update(dict(item.decode(errors='replace').split('=', 1)
                        for item in native_env.split(b'\0') if b'=' in item))
        # The same environment retains D's image-time relay; native fast_livo
        # is the final overlay and therefore supplies fastlivo_mapping.
        env.update({'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                    'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'})
    run = Run(args, env, out)
    parity_native_image = (args.input_mode == 'direct' or
                           'parity_native_image_input:=true' in args.launch_arg)
    parity_relay_condition = 'false' if parity_native_image else 'true'
    if native_mode:
        native_camera = out / 'native_camera.yaml'
        camera_source = (Path(args.fl2_camera_params_file)
                         if args.fl2_camera_params_file
                         else Path(args.bag, 'camera_pinhole.yaml'))
        native_camera.write_text(camera_source.read_text())
        native_pcd_enabled = launch_bool(
            launch_overrides.get('pcd_save.pcd_save_en', False))
        native_pcd_filter = float(
            launch_overrides.get('pcd_save.filter_size_pcd', 0.15))
        native_params = deep_merge(extra_data or {}, {
            'laserMapping': {'ros__parameters': {
                'split': {'vio_update_en': MODES[args.mode]['vio'] == 'true',
                          'image_time_topic': image_time},
                'parity': {'native_image_input': parity_native_image},
                'time_offset': {'img_time_offset': 0.1},
                'pcd_save': {'pcd_save_en': native_pcd_enabled,
                             'filter_size_pcd': native_pcd_filter},
                'image_save': {'img_save_en': False},
                'evo': {'pose_output_en': False},
            }}})
        native_params_path = out / 'native_overrides.yaml'
        native_params_path.write_text(yaml.safe_dump(native_params, sort_keys=False))
        native_launch = out / 'native_launch.py'
        native_launch.write_text(f'''from launch import LaunchDescription
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="demo_nodes_cpp", executable="parameter_blackboard",
             name="parameter_blackboard",
             parameters=[{str(native_camera)!r}], output="screen"),
        Node(package="fast_livo_split", executable="fl2_image_time_relay",
             condition=IfCondition("{parity_relay_condition}"),
             parameters=[{{"split": {{"image_topic": "/left_camera/image",
                                      "image_time_topic": {image_time!r}}},
                           "time_offset": {{"img_time_offset": 0.1}}}}],
             output="screen"),
        TimerAction(period={0.0 if args.input_mode == 'direct' else 2.0!r}, actions=[Node(
            package="fast_livo", executable="fastlivo_mapping",
            parameters=[{str(Path(args.fl2_params_file or ROOT / 'config/retail_fl2.yaml'))!r},
                        {str(native_camera)!r},
                        {str(native_params_path)!r},
                        {{"time_offset": {{"img_time_offset": 0.1}}}}],
            output="screen")]),
    ])
''')
        launch_args = ['ros2', 'launch', str(native_launch)]
        manifest['native_params_note'] = (
            'Generated native wrapper loads --fl2-params-file (default '
            'retail_fl2.yaml), native_overrides.yaml and the selected camera '
            'file. Only the shared image-time relay is D; fastlivo_mapping is native.')
    else:
        fl2_params = args.fl2_params_file or str(ROOT / 'config/retail_fl2.yaml')
        bag_camera = Path(args.bag) / 'camera_pinhole.yaml'
        fl2_camera = args.fl2_camera_params_file or str(bag_camera)
        if not Path(fl2_params).is_file():
            raise ValueError(f'fl2_params_file missing: {fl2_params}')
        if args.fl2_camera_params_file and not Path(fl2_camera).is_file():
            raise ValueError(f'fl2_camera_params_file missing: {fl2_camera}')
        if profile and not args.fl2_camera_params_file and not bag_camera.is_file():
            raise ValueError(
                'profile bag has no camera_pinhole.yaml; define '
                'fl2_camera_params_file explicitly (do not inherit FL2 defaults)')
        launch_args = [
        'ros2', 'launch', str(ROOT / 'solution_d_fastlivo2/launch/compose.launch.py'),
        f'lio_source:={MODES[args.mode]["source"]}',
        f'visual:={MODES[args.mode]["visual"]}',
        f'inject:={MODES[args.mode]["inject"]}',
        f'enable_fl2_vio:={MODES[args.mode]["vio"]}',
        f'native_parity:={"true" if args.mode == "d_native_parity" else "false"}',
        f'frame_topic:={frame}', f'image_time_topic:={image_time}',
        f'factor_topic:={factor}', f'output_dir:={out}',
        f'img_time_offset:={args.img_time_offset}',
        f'visual_img_time_offset:={args.visual_img_time_offset}',
        f'visual_b_params_file:={args.visual_b_params_file or ROOT / "solution_b_tight_coupled/super_livo_visual_b/config/visual_b_params.yaml"}',
        f'pcd_max_points:={pcd_settings["max_points"]}',
        f'pcd_save_interval_frames:={pcd_settings["save_interval_frames"]}',
        f'pcd_save_uncolored:={"true" if pcd_settings["save_uncolored"] else "false"}',
        f'b_reuse_source_huber:={"true" if huber_settings["reuse_source"] else "false"}',
        f'b_recompute_huber:={"true" if huber_settings["recompute"] else "false"}',
        f'b_huber_delta_px:={huber_settings["delta_px"]}',
        f'extra_params_file:={override}',
        'factor_trace_csv:=' + str(out / 'factor_trace.csv'),
        'export_trace_csv:=' + str(out / 'export_trace.csv'),
        f'fl2_params_file:={fl2_params}',
    ]
        # ros2 launch rejects `key:=` as a malformed argument. Optional empty
        # values must be omitted so compose's own empty-string default applies.
        for key, value in (
                ('camera_intrinsic_yaml', args.camera_intrinsic_yaml),
                ('fast_calib_result', args.fast_calib_result),
                ('fl2_camera_params_file', fl2_camera)):
            assignment = launch_assignment(key, value)
            if assignment is not None:
                launch_args.append(assignment)
    launch_args.extend(args.launch_arg)
    if args.input_mode == 'direct' and not native_mode:
        launch_args.append('parity_native_image_input:=true')
    if factor_debug_enabled:
        launch_args.append('factor_debug_csv:=' + str(out / 'factor_information_debug.csv'))
    if args.record_lio_points and not native_mode:
        if args.lio_points_stride < 1:
            raise ValueError('--lio-points-stride must be >= 1')
        # C++ records inside fl2_lio_node, avoiding Python conversion of the
        # full LioFrame and a second best-effort subscription.
        launch_args.extend([
            'point_record_dir:=' + str(out / 'lio_points'),
            'lio_points_stride:=' + str(args.lio_points_stride)])
        manifest['lio_points_recording'] = {
            'topic': frame, 'directory': str(out / 'lio_points'),
            'stride': args.lio_points_stride, 'include_body_cloud': True,
            'backend': 'in_process_cpp_async_npz',
            'managed_child': False}
    if only_source:
        # ros2 launch rejects a literal empty assignment (`key:=`).
        launch_args.append(f'only_source:={only_source}')
    if MODES[args.mode]['source'] == 'superlio' or args.mode == 'd_c':
        # C also reads lio.extrinsic.lidar_imu from this file. The compose
        # default is livox_360 and must not silently supply a different lever
        # arm to a Retail FL2 run.
        launch_args += [f'super_lio_params_file:={ROOT}/config/retail_lio.yaml']
    external_before = {p['pid'] for p in domain_processes(domain)}
    validity = {'status': 'RUNNING', 'reasons': [], 'contaminated': False,
                'stalled': False, 'recording_failed': False,
                'last_odom_s': None, 'input_wall_clock': {}}
    results = {}
    exe_hashes = {}
    startup_exe_hashes = {}
    spawned_daemons = set()
    pcd_wait = None
    recorder_children = [(name, p) for name, p in run.children
                         if name.startswith('recorder_')]
    monitor_topics = ({'/aft_mapped_to_init', '/aft_mapped_lidar_to_init',
                       '/vio/odom_lidar'} if native_mode else
                      {frame, image_time, factor, vio_topic})
    monitor_topics = sorted(set(monitor_topics) |
                            {target['topic'] for target in record_targets})
    stream_watch = {
        target['path']: {'rows': 0, 'last_change': time.time(),
                         'topic': target['topic'], 'name': target['filename']}
        for target in record_targets
    }
    topology_captured = False
    runner_failed = False
    try:
        run.spawn('launch', launch_args, 'nodes.log')
        for target in record_targets:
            record_path = Path(target['path'])
            log_name = record_path.name + '.record.log'
            run.spawn('recorder_' + record_path.name,
                      [sys.executable, str(ROOT / 'solution_d_fastlivo2/scripts/record_trajectory.py'),
                       '--topic', target['topic'], '--output', str(record_path)],
                      log_name)
        recorder_children = [(name, p) for name, p in run.children
                             if name.startswith('recorder_')]
        time.sleep(10)
        launch_proc = next((p for name, p in run.children if name == 'launch'), None)
        if launch_proc is not None and launch_proc.poll() is not None:
            validity['launch_rc'] = launch_proc.returncode
            validity['reasons'].append('LAUNCH_EXITED_DURING_STARTUP')
            validity['status'] = 'PLAYBACK_ERROR'
            raise RuntimeError('launch exited before playback; see nodes.log')
        startup_death = re.search(
            r'process has died \[pid \d+, exit code (-?\d+)',
            (out / 'nodes.log').read_text(errors='replace'))
        if startup_death:
            validity['early_crash'] = True
            validity['reasons'].append(
                f'NODE_DIED_DURING_STARTUP_EXIT_{startup_death.group(1)}')
            validity['status'] = 'EARLY_CRASH'
            raise RuntimeError('node died before playback; see nodes.log')
        if not topology_captured and any(p.poll() is None for _, p in recorder_children):
            capture_topology(env, out, monitor_topics)
            topology_captured = True
        for name, proc in recorder_children:
            rc = proc.poll()
            if rc is not None and rc != 0:
                validity['recording_failed'] = True
                validity['reasons'].append(f'{name}_EXIT_{rc}')
                validity['status'] = 'RECORDING_FAILED'
                break
        if validity['status'] == 'RECORDING_FAILED':
            raise RuntimeError('recorder exited during startup; refusing to play bag')
        if count_rows(out / 'nodes.log') == 0:
            validity['reasons'].append('empty_nodes_log')
        node_pids = []
        nodes_path = out / 'nodes.log'
        if nodes_path.exists():
            node_pids = [int(x) for x in re.findall(
                r'process started with pid \[(\d+)\]', nodes_path.read_text(errors='replace'))]
        affinity = {}
        for pid in node_pids:
            try:
                cpus = [int(x) for part in args.cpus.split(',')
                        for x in (range(int(part.split('-')[0]), int(part.split('-')[1]) + 1)
                                  if '-' in part else [int(part)])]
                os.sched_setaffinity(pid, cpus)
                affinity[str(pid)] = cpus
            except (OSError, ValueError):
                pass
        validity['node_cpu_affinity'] = affinity
        startup_exe_hashes = run.descendant_exes()
        (out / 'startup_runtime_elf_hashes.json').write_text(
            json.dumps(startup_exe_hashes, indent=2))
        play_wall_timeout = (args.play_wall_timeout if args.play_wall_timeout > 0 else
                             args.window / args.rate + 5.0
                             if args.window > 0 else args.timeout)
        if args.input_mode == 'direct':
            # The mapper reads the original CDR stream itself. A completed
            # direct run exits the launch cleanly; there is no bag process.
            play = None
            (out / 'play.log').write_text(
                'direct parity replay: no rosbag player; see parity_direct_done.json\n')
        else:
            play_argv = ['timeout', '--foreground', '--signal=INT', '--kill-after=10s',
                         str(max(30, play_wall_timeout)), 'taskset', '-c', args.cpus,
                         'ros2', 'bag', 'play', bag_playback['playback_bag'],
                         '--rate', str(args.rate),
                         '--topics', '/livox/lidar', '/livox/imu', '/left_camera/image',
                         '--start-offset', str(bag_playback['start_offset_s']),
                         '--qos-profile-overrides-path', str(qos_path),
                         '--disable-keyboard-controls']
            play = run.spawn('bag', play_argv, 'play.log')
        # Start watchdog budgets after blocking topology discovery and bag
        # spawn, not before the potentially slow ROS graph queries.
        first_odom_deadline = time.time() + args.first_odom_timeout
        playback_deadline = time.time() + args.timeout
        for watch in stream_watch.values():
            watch['last_change'] = time.time()
        while True:
            time.sleep(0.25 if args.input_mode == 'direct' else 3)
            if args.input_mode == 'direct':
                observed_now = run.descendant_exes()
                if observed_now:
                    exe_hashes.update(observed_now)
            nodes_text = (out / 'nodes.log').read_text(errors='replace') if (out / 'nodes.log').exists() else ''
            launch_proc = next((p for name, p in run.children if name == 'launch'), None)
            if args.input_mode == 'direct' and direct_done.is_file():
                break
            if launch_proc is not None and launch_proc.poll() is not None:
                validity['launch_rc'] = launch_proc.returncode
                validity['reasons'].append('LAUNCH_EXITED_EARLY')
                validity['status'] = 'PLAYBACK_ERROR'
                break
            early_death = re.search(
                r'process has died \[pid \d+, exit code (-?\d+)', nodes_text)
            if early_death and not (args.input_mode == 'direct' and direct_done.is_file()):
                exit_code = early_death.group(1)
                validity['early_crash'] = True
                validity['reasons'].append(f'NODE_DIED_EARLY_EXIT_{exit_code}_SEE_LOG')
                validity['status'] = 'EARLY_CRASH'
                break
            play_text = (out / 'play.log').read_text(errors='replace')
            if 'Failed to find a free participant index' in nodes_text or \
               'Failed to find a free participant index' in play_text:
                validity['reasons'].append('DDS_PARTICIPANT_EXHAUSTED')
                validity['status'] = 'PLAYBACK_ERROR'
                break
            if 'incompatible QoS' in nodes_text or 'incompatible QoS' in play_text:
                validity['reasons'].append('INCOMPATIBLE_QOS_SEE_LOG')
                validity['status'] = 'PLAYBACK_ERROR'
                break
            own_parents = {p.pid for _, p in run.children}
            # Build the whole parent map once, then close descendants
            # transitively. ros2 launch/bag may detach workers by one or more
            # levels; checking only direct children misclassifies them.
            parent_by_pid = {}
            for entry in Path('/proc').iterdir():
                if not entry.name.isdigit():
                    continue
                try:
                    stat = (entry / 'stat').read_text().split()
                    parent_by_pid[int(entry.name)] = int(stat[3])
                except (OSError, IndexError, ValueError):
                    continue
            own_descendants = set()
            frontier = set(own_parents)
            while frontier:
                children = {pid for pid, ppid in parent_by_pid.items()
                            if ppid in frontier and pid not in own_parents
                            and pid not in own_descendants}
                if not children:
                    break
                own_descendants |= children
                frontier = children
            current_domain = domain_processes(domain)
            if args.input_mode == 'direct':
                for proc in current_domain:
                    if proc['pid'] in external_before:
                        continue
                    try:
                        exe = Path(f"/proc/{proc['pid']}/exe").resolve()
                        if exe.is_file():
                            digest = hashlib.sha256(exe.read_bytes()).hexdigest()
                            exe_hashes[str(proc['pid'])] = {
                                'exe': str(exe), 'sha256': digest}
                    except (OSError, RuntimeError):
                        pass
            for proc in current_domain:
                if (proc['pid'] not in external_before and
                        is_ros2_cli_daemon(proc, domain)):
                    spawned_daemons.add(proc['pid'])
            external = [p for p in current_domain
                        if p['pid'] not in external_before and
                        p['pid'] not in own_parents and
                        p['pid'] not in own_descendants and
                        p['pid'] not in spawned_daemons]
            if external:
                validity['contaminated'] = True
                validity['status'] = 'CONTAMINATED'
                validity['external_processes'] = external
                break
            now = time.time()
            stamps = {}
            stalled_streams = []
            for path_str, watch in stream_watch.items():
                path = Path(path_str)
                rows = count_rows(path)
                stamp = latest_stamp(path)
                if stamp is not None:
                    stamps[watch['name']] = stamp
                if rows != watch['rows']:
                    watch['rows'] = rows
                    watch['last_change'] = now
                # Require every requested stream independently. Before first
                # data use the global first-odom deadline; after that apply
                # the stagnation timeout even if another stream is growing.
                if rows == 0:
                    if now > first_odom_deadline:
                        stalled_streams.append(f"NO_FIRST:{watch['name']}")
                elif ((play is None or play.poll() is None) and
                      now - watch['last_change'] > args.odom_stall_timeout):
                    stalled_streams.append(
                        f"STALL:{watch['name']}:{now-watch['last_change']:.0f}s")
            if stamps:
                validity['last_odom_s'] = max(stamps.values())
                validity['last_odom_by_file_s'] = stamps
            for name, proc in recorder_children:
                rc = proc.poll()
                if rc is not None and rc != 0:
                    validity['recording_failed'] = True
                    validity['reasons'].append(f'{name}_EXIT_{rc}')
                    validity['status'] = 'RECORDING_FAILED'
                    break
            if validity['status'] == 'RECORDING_FAILED':
                break
            if stalled_streams:
                validity['stalled'] = True
                validity['watchdog_abort'] = True
                validity['reasons'].extend(stalled_streams)
                validity['status'] = 'STALLED'
                break
            if play is None:
                if direct_done.is_file():
                    break
                if launch_proc is not None and launch_proc.poll() is not None:
                    validity['reasons'].append('DIRECT_LAUNCH_EXITED_WITHOUT_DONE')
                    validity['status'] = 'PLAYBACK_ERROR'
                    break
            elif play.poll() is not None:
                validity['play_rc'] = play.returncode
                if play.returncode != 0:
                    validity['bag_playback_nonzero'] = True
                    validity['reasons'].append(f'BAG_PLAY_EXIT_{play.returncode}')
                    # `timeout` returns 124 when its wall-clock guard fires.
                    # A slow partial-window run may already have emitted the
                    # requested data, so defer to per-stream coverage below.
                    # A full-window timeout or any other bag failure is an
                    # explicit playback error and can never become VALID.
                    if play.returncode != 124 or args.window == 0:
                        validity['status'] = 'PLAYBACK_ERROR'
                break
            if args.input_mode != 'direct' and now > playback_deadline:
                validity['playback_aborted'] = True
                validity['reasons'].append('PLAYBACK_WALL_TIMEOUT')
                break
        # Drain after playback so a slow node can finish queued frames.
        drain_deadline = time.time() + args.drain_timeout
        stable_since = time.time()
        previous = -1
        while time.time() < drain_deadline:
            rows = sum(count_rows(target['path']) for target in record_targets)
            if rows != previous:
                previous, stable_since = rows, time.time()
            if rows == 0 or (rows > 0 and time.time() - stable_since > 12):
                break
            time.sleep(2)
        if not topology_captured:
            capture_topology(env, out, monitor_topics)
            topology_captured = True
        exe_hashes = run.descendant_exes()
        (out / 'runtime_elf_hashes.json').write_text(json.dumps(exe_hashes, indent=2))
        pcd_wait = None

        def wait_for_final_pcd():
            nonlocal pcd_wait
            if not pcd_enabled:
                return
            pcd_wait = wait_for_pcd(
                out, run.started_ns, True, timeout=args.pcd_save_timeout)
            validity['pcd_save_wait'] = pcd_wait

        results = run.stop(args.grace, after_interrupt=wait_for_final_pcd)
        for name, proc in recorder_children:
            if proc.returncode not in (0, -signal.SIGINT, -signal.SIGTERM):
                validity['recording_failed'] = True
                validity['reasons'].append(f'{name}_STOP_RC_{proc.returncode}')
                if validity['status'] in ('RUNNING', 'VALID'):
                    validity['status'] = 'RECORDING_FAILED'
        validity['exit_codes'] = results
    except Exception as exc:
        runner_failed = True
        if validity.get('status') in ('RUNNING',):
            validity['status'] = 'RUNNER_ERROR'
            validity['reasons'].append(f'RUNNER_EXCEPTION:{type(exc).__name__}')
        else:
            validity['reasons'].append(f'RUNNER_STOPPED_AFTER:{type(exc).__name__}')
        validity['exception'] = str(exc)
        validity['traceback'] = traceback.format_exc()
        validity['logs'] = run.logs
    finally:
        if not results:
            def wait_for_pcd_on_error():
                nonlocal pcd_wait
                if pcd_enabled and pcd_wait is None:
                    pcd_wait = wait_for_pcd(
                        out, run.started_ns, True,
                        timeout=args.pcd_save_timeout)
                    validity['pcd_save_wait'] = pcd_wait

            results = run.stop(args.grace,
                               after_interrupt=wait_for_pcd_on_error)
            validity['exit_codes'] = results
        # Remove only daemons observed to be created by this invocation. Do
        # not use `ros2 daemon stop`; it could affect another task on a domain.
        for pid in sorted(spawned_daemons):
            try:
                cmd = Path(f'/proc/{pid}/cmdline').read_bytes().decode(errors='replace')
                if 'ros2cli.daemon.daemonize' not in cmd:
                    continue
                os.kill(pid, signal.SIGTERM)
            except (OSError, ProcessLookupError):
                pass
        if spawned_daemons:
            validity['cli_daemon_pids_terminated'] = sorted(spawned_daemons)
    # Classify only after stop(): launch-reported -2 is normal SIGINT, while
    # -11/-6 and other abnormal exits remain distinguishable.
    nodes_text = (out / 'nodes.log').read_text(errors='replace') \
        if (out / 'nodes.log').is_file() else ''
    segv_events, abort_events = native_abnormal_exit_pids(nodes_text)
    if segv_events or abort_events:
        validity['abnormal_native_exit'] = True
        if segv_events:
            validity['segv_pids'] = segv_events
        if abort_events:
            validity['abort_pids'] = abort_events
        if validity.get('early_crash') or validity['status'] == 'EARLY_CRASH':
            validity['reasons'].append('EARLY_NATIVE_ABNORMAL_EXIT_SEE_LOG')
        else:
            validity['post_sigint_native_abnormal_exit'] = True
            if segv_events:
                validity['post_sigint_segv'] = True
                validity['reasons'].append('POST_SIGINT_SEGV_SEE_LOG')
            if abort_events:
                validity['post_sigint_abort'] = True
                validity['reasons'].append('POST_SIGINT_ABORT_SEE_LOG')
            # A flushed diagnostic file does not make an abnormal node exit a
            # valid experiment. Keep coverage details, but force non-VALID.
            validity['status'] = 'INVALID_EXIT'
    health = {}
    for target in record_targets:
        path = Path(target['path'])
        name = target['filename']
        h = trajectory_health(path)
        h['path'] = str(path)
        h['topic'] = target['topic']
        sorted_path = path.with_name(name.replace('.tum', '.sorted_dedup.tum'))
        lines = [x for x in path.read_text(errors='replace').splitlines()
                 if x.strip() and not x.startswith('#')] if path.is_file() else []
        unique = {}
        for line in lines:
            try:
                stamp = float(line.split()[0])
                if math_isfinite(stamp):
                    unique[stamp] = line
            except (ValueError, IndexError):
                continue
        sorted_path.parent.mkdir(parents=True, exist_ok=True)
        sorted_path.write_text('# sorted by stamp; duplicate stamps keep last value\n' +
                               '\n'.join(unique[t] for t in sorted(unique)) + '\n')
        h['sorted_dedup_path'] = str(sorted_path)
        health[name] = h
    validity['trajectories'] = health
    # Final artifact audit after all writers have stopped. The polling pass
    # intentionally omitted SHA256 to avoid repeatedly hashing huge maps.
    pcd_audit = discover_b_pcd(out, run.started_ns,
                               include_uncolored=pcd_settings['save_uncolored'])
    if pcd_wait is not None:
        pcd_audit['wait'] = pcd_wait
    else:
        pcd_audit['wait'] = {
            'required': pcd_enabled, 'timed_out': False,
            'wait_s': 0.0, 'note': 'no wait callback ran; final audit only'}
    pcd_audit['required'] = pcd_enabled
    pcd_audit['params'] = pcd_settings
    for item in pcd_audit['files']:
        if item.get('exists') and item.get('path'):
            item['sha256'] = sha256(item['path'])
    pcd_audit['valid_xyz_rgb'] = any(
        (x.get('header') or {}).get('valid_nonempty_xyz_rgb')
        for x in pcd_audit['current_run_files'])
    manifest['pcd'] = pcd_audit
    validity['pcd'] = {
        'required': pcd_enabled,
        'found_current_run': pcd_audit['found_current_run'],
        'valid_xyz_rgb': pcd_audit['valid_xyz_rgb'],
        'wait_timed_out': bool(pcd_audit['wait'].get('timed_out')),
        'stable_paths': pcd_wait.get('stable_paths', []) if pcd_wait else [],
    }
    pcd_gate_failed = apply_pcd_validity_gate(
        validity['reasons'], pcd_enabled, pcd_audit)
    diagnostics = audit_b_diagnostics(
        out,
        debug_path=out / 'factor_information_debug.csv',
        residual_path=args.residual_csv or None,
        factor_trace_path=out / 'factor_trace.csv',
        export_trace_path=out / 'export_trace.csv',
        huber_settings=huber_settings,
        min_coverage=args.min_coverage)
    manifest['b_diagnostics'] = diagnostics
    manifest['coverage'] = {
        key: diagnostics.get(key) for key in (
            'residual_frames', 'accepted_factors', 'coverage_ratio',
            'r_mean_abs_px', 'residual_px_median', 'huber_median',
            'obs_weight_median', 'huber_source', 'huber_source_counts',
            'configured_huber_source', 'coverage_definition',
            'min_coverage', 'low_coverage', 'coverage_unavailable',
            'coverage_gate_applied')}
    validity['coverage'] = manifest['coverage']
    coverage_gate_failed = False
    if diagnostics['low_coverage']:
        validity['reasons'].append(
            f'LOW_COVERAGE:{diagnostics["coverage_ratio"]:.6f}<'
            f'{args.min_coverage:.6f}')
        coverage_gate_failed = True
    elif diagnostics['coverage_unavailable']:
        validity['reasons'].append('COVERAGE_UNAVAILABLE_WITH_GATE')
        coverage_gate_failed = True
    last = max((h.get('last_s', 0) for h in health.values()), default=0)
    first_stamps = [h['first_s'] for h in health.values() if 'first_s' in h]
    earliest_first = min(first_stamps) if first_stamps else None
    expected_end = (earliest_first + playback_duration
                    if earliest_first is not None and playback_duration > 0 else None)
    validity['expected_header_end_s'] = expected_end
    validity['end_missing_s'] = max(0.0, expected_end - last) if expected_end is not None else None
    for h in health.values():
        first = h.get('first_s')
        h['late_start_s'] = (max(0.0, first - earliest_first)
                             if first is not None and earliest_first is not None else None)
        h['expected_header_end_s'] = expected_end
        h['end_missing_s'] = (max(0.0, expected_end - h['last_s'])
                              if expected_end is not None and 'last_s' in h else None)
    input_lidar_frames = None
    if args.input_mode == 'rosbag':
        input_lidar_frames = bag_topic_message_count(
            bag_playback['playback_bag'], '/livox/lidar')
    required_traj_streams = {'pre.tum', 'post.tum'}
    if any(t['filename'] == 'vio.tum' for t in record_targets):
        required_traj_streams.add('vio.tum')
    traj_coverage = trajectory_coverage_audit(
        health, input_lidar_frames, args.min_traj_coverage_ratio,
        required_streams=required_traj_streams)
    validity['trajectory_coverage'] = traj_coverage
    motion_audit = trajectory_motion_audit(
        health, max_step_m=args.max_traj_step_m,
        max_speed_mps=args.max_traj_speed_mps,
        max_path_m=args.max_traj_path_m,
        max_end_distance_m=args.max_traj_end_distance_m)
    validity['trajectory_motion'] = motion_audit
    max_gap = max((h.get('max_gap_s', 0) for h in health.values()), default=0)
    validity['max_odom_gap_s'] = max_gap
    missing_end_streams, gap_streams, late_streams = [], [], []
    if args.record_lio_points and not native_mode:
        point_audit = audit_point_recording(out / 'lio_points')
        if not point_audit['ok']:
            validity['recording_failed'] = True
            validity['reasons'].append('LIO_POINT_RECORDING_INCOMPLETE')
            if validity['status'] in ('RUNNING', 'VALID'):
                validity['status'] = 'RECORDING_FAILED'
        validity['lio_points_recording'] = point_audit
        manifest['lio_points_recording_audit'] = point_audit
    for name, h in health.items():
        metadata_path = Path(h['path']).with_suffix('.metadata.json')
        h['metadata_path'] = str(metadata_path)
        if not metadata_path.is_file():
            validity['recording_failed'] = True
            validity['reasons'].append(f'{name}_METADATA_MISSING')
            if validity['status'] == 'RUNNING':
                validity['status'] = 'RECORDING_FAILED'
        else:
            try:
                metadata = json.loads(metadata_path.read_text())
                if (metadata.get('complete') is not True or
                        metadata.get('rows') != h.get('rows') or
                        metadata.get('bytes') != Path(h['path']).stat().st_size):
                    raise ValueError('TUM metadata does not match closed output')
            except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
                validity['recording_failed'] = True
                validity['reasons'].append(f'{name}_METADATA_INCOMPLETE')
                h['metadata_error'] = f'{type(exc).__name__}: {exc}'
                if validity['status'] == 'RUNNING':
                    validity['status'] = 'RECORDING_FAILED'
        if h.get('rows', 0) == 0:
            h['coverage_role'] = ('required' if name in required_traj_streams
                                  else 'optional_diagnostic_unavailable')
            continue
        if name not in required_traj_streams:
            h['coverage_role'] = 'optional_diagnostic'
            continue
        h['coverage_role'] = 'required_trajectory'
        if (h.get('late_start_s') or 0.0) > 2.0:
            late_streams.append(name)
        if h.get('end_missing_s') is None or h['end_missing_s'] > 2.0:
            missing_end_streams.append(name)
        if h.get('max_gap_s', 0.0) > 3.0:
            gap_streams.append(name)
    if runner_failed and validity['status'] == 'RUNNING':
        validity['status'] = 'RUNNER_ERROR'
    if args.input_mode == 'direct':
        if runtime_elf_record.is_file():
            try:
                self_record = json.loads(runtime_elf_record.read_text())
                exe = Path(self_record['exe'])
                digest = hashlib.sha256(exe.read_bytes()).hexdigest()
                exe_hashes[str(self_record.get('pid', 'self'))] = {
                    'exe': str(exe), 'sha256': digest}
                validity['runtime_elf_self'] = {**self_record, 'sha256': digest}
            except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
                validity['reasons'].append(f'RUNTIME_ELF_SELF_INVALID:{type(exc).__name__}')
        else:
            validity['reasons'].append('RUNTIME_ELF_SELF_MISSING')
    direct_status = None
    if args.input_mode == 'direct' and direct_done.is_file():
        try:
            direct_status = json.loads(direct_done.read_text())
        except (OSError, json.JSONDecodeError) as exc:
            validity['reasons'].append(f'DIRECT_DONE_INVALID:{type(exc).__name__}')
    validity['direct_replay'] = direct_status
    validity['bag_playback'] = {
        key: value for key, value in bag_playback.items()
        if key != 'pending_window_bag'}
    if args.input_mode == 'direct':
        if direct_status is None or direct_status.get('status') != 'COMPLETE':
            validity['status'] = 'INCOMPLETE'
            validity['reasons'].append('DIRECT_REPLAY_NOT_COMPLETE')
        elif direct_status.get('next_index') is None:
            validity['status'] = 'PLAYBACK_ERROR'
            validity['reasons'].append('DIRECT_REPLAY_MISSING_INDEX')
    if validity['status'] == 'RUNNING':
        if (args.input_mode != 'direct' and args.window > 0 and
                playback_duration + args.start + 1.0 < (bag_duration or 0)):
            validity['status'] = 'DEGRADED'
            validity['reasons'].append('PARTIAL_WINDOW_NOT_FOR_ACCURACY_TABLE')
        if validity.get('bag_playback_nonzero'):
            validity['status'] = 'DEGRADED'
            validity['reasons'].append('BAG_PLAYBACK_NONZERO_REVIEW_REQUIRED')
        if not health or all(h.get('rows', 0) == 0 for h in health.values()):
            validity['status'] = 'INCOMPLETE'
            validity['reasons'].append('NO_TRAJECTORY')
        elif any(health.get(name, {}).get('rows', 0) == 0
                 for name in required_traj_streams):
            validity['status'] = 'INCOMPLETE'
            validity['reasons'].append('MISSING_REQUIRED_STREAM')
        elif missing_end_streams:
            validity['status'] = 'INCOMPLETE'
            validity['reasons'].extend(
                f'MISSING_WINDOW_END:{name}' for name in missing_end_streams)
        elif late_streams:
            validity['status'] = 'INCOMPLETE'
            validity['reasons'].extend(
                f'LATE_START_OVER_2S:{name}' for name in late_streams)
        if validity.get('playback_aborted'):
            validity['status'] = 'DEGRADED'
            validity['reasons'].append('PLAYBACK_WALL_TIMEOUT_COVERAGE_REVIEW')
        if gap_streams and validity['status'] != 'INCOMPLETE':
            validity['status'] = 'DEGRADED'
            validity['reasons'].extend(f'ODOM_GAP_OVER_3S:{name}'
                                        for name in gap_streams)
        if validity['status'] == 'RUNNING':
            validity['status'] = 'VALID'
    # Apply artifact gates only after trajectory/direct classification so a
    # missing PCD cannot hide a more fundamental NO_TRAJECTORY diagnosis.
    traj_coverage_failed = bool(traj_coverage['failed_streams'])
    motion_failed = bool(motion_audit['failed_streams'])
    if traj_coverage_failed:
        validity['reasons'].append(
            'TRAJECTORY_COVERAGE_BELOW_'
            f'{args.min_traj_coverage_ratio:.2f}:' +
            ','.join(traj_coverage['failed_streams']))
    if motion_failed:
        motion_reasons = sorted({reason
                                 for stream in motion_audit['streams'].values()
                                 for reason in stream['reasons']})
        validity['reasons'].append(
            'TRAJECTORY_MOTION_IMPLAUSIBLE:' + ','.join(motion_reasons) +
            ':' + ','.join(motion_audit['failed_streams']))
    if ((pcd_gate_failed or coverage_gate_failed or traj_coverage_failed or
         motion_failed) and
            validity['status'] in ('RUNNING', 'VALID', 'DEGRADED')):
        validity['status'] = 'INCOMPLETE'
    # Compare expected install paths with the actual /proc/<pid>/exe samples.
    # This verifies what ran, not merely what existed before launch.
    elf_checks = []
    for expected in args.expected_node_sha256:
        path, want = expected.split('=', 1) if '=' in expected else ('', '')
        expected_resolved = str(Path(path).resolve())
        observed = dict(startup_exe_hashes)
        observed.update(exe_hashes)
        same_path = []
        for v in observed.values():
            exe_path = v['exe']
            if exe_path.endswith(' (deleted)'):
                exe_path = exe_path[:-len(' (deleted)')]
            if str(Path(exe_path).resolve()) == expected_resolved:
                same_path.append(v)
        self_exe = validity.get('runtime_elf_self', {})
        self_matches = (self_exe.get('exe') and
                        str(Path(self_exe['exe']).resolve()) == expected_resolved)
        if same_path and not all(v.get('sha256') == want.lower() for v in same_path):
            state = 'MISMATCH'
        elif self_matches and self_exe.get('sha256') == want.lower():
            if not any(v.get('exe') == self_exe.get('exe') and
                       v.get('sha256') == want.lower() for v in same_path):
                same_path.append({'exe': self_exe['exe'],
                                  'sha256': self_exe['sha256'],
                                  'source': 'proc_self_exe'})
            state = 'VERIFIED'
        elif self_matches:
            state = 'MISMATCH'
        elif same_path:
            state = 'VERIFIED'
        else:
            state = 'NOT_OBSERVED_BEFORE_STOP'
        elf_checks.append({'path': path, 'expected_sha256': want.lower(),
                           'state': state, 'actual': same_path})
        if state == 'MISMATCH':
            validity['reasons'].append('RUNTIME_ELF_MISMATCH:' + Path(path).name)
            if validity['status'] in ('RUNNING', 'VALID', 'DEGRADED'):
                validity['status'] = 'PLAYBACK_ERROR'
        elif state == 'NOT_OBSERVED_BEFORE_STOP':
            validity['reasons'].append('RUNTIME_ELF_NOT_OBSERVED:' + Path(path).name)
            if validity['status'] == 'RUNNING':
                validity['status'] = 'DEGRADED'
    manifest['runtime_elf_verification'] = elf_checks
    manifest['source_binary_provenance_note'] = (
        'Expected and actual runtime ELF hashes are checked. Key source hashes '
        'are archived, but build-to-source provenance is not independently '
        'reconstructed unless a separate build manifest maps them.')
    validity['runtime_elf_verification'] = elf_checks
    # Final exit classification after metadata/coverage/ELF status updates.
    if validity.get('watchdog_abort'):
        validity['exit_class'] = 'WATCHDOG_ABORT'
    elif validity.get('early_crash') or validity['status'] == 'EARLY_CRASH':
        validity['exit_class'] = 'EARLY_CRASH'
    elif validity.get('post_sigint_abort'):
        validity['exit_class'] = 'POST_SIGINT_ABORT'
    elif validity.get('post_sigint_segv') or validity['status'] == 'INVALID_EXIT':
        validity['exit_class'] = 'POST_SIGINT_SEGV'
    elif validity['status'] == 'RECORDING_FAILED':
        validity['exit_class'] = 'RECORDING_FAILED'
    elif validity['status'] == 'CONTAMINATED':
        validity['exit_class'] = 'CONTAMINATED'
    elif validity['status'] in ('RUNNER_ERROR', 'RUNNER_STOPPED'):
        validity['exit_class'] = validity['status']
    elif args.input_mode == 'direct' and validity['status'] == 'INCOMPLETE':
        validity['exit_class'] = 'DIRECT_REPLAY_INCOMPLETE'
    elif (validity['status'] == 'PLAYBACK_ERROR' or
          any(r.startswith('RUNTIME_ELF_MISMATCH:') for r in validity['reasons'])):
        validity['exit_class'] = 'PLAYBACK_ERROR'
    elif validity.get('bag_playback_nonzero') or validity.get('playback_aborted'):
        validity['exit_class'] = 'BAG_PLAYBACK_NONZERO'
    elif validity['status'] == 'INCOMPLETE':
        validity['exit_class'] = 'INCOMPLETE'
    elif any(rc not in (0, -signal.SIGINT, -signal.SIGTERM)
             for name, rc in results.items() if name != 'bag'):
        validity['exit_class'] = 'NONZERO_EXIT'
        validity['reasons'].append('NONZERO_NODE_EXIT')
    else:
        validity['exit_class'] = 'CLEAN_EXIT'
    validity['logs'] = run.logs
    (out / 'validity.json').write_text(json.dumps(validity, indent=2))
    manifest['actual_runtime_elf_count'] = len(exe_hashes)
    manifest['exit_codes'] = results
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    print(json.dumps({'out': str(out), 'status': validity['status'],
                      'reasons': validity['reasons'], 'domain': domain,
                      'trajectories': health}, indent=2))
    return 0 if validity['status'] == 'VALID' else 2


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(2)
