#!/usr/bin/env python3
"""Isolated, auditable single-run entry for FL2 split experiments.

This is the minimal P0 runner: process-group cleanup, verified ROS domain,
unique D topics, manifests, live TUM recording, watchdog and run validity.
Native FL2 launch profiles are intentionally explicit until their exact
commands are verified; D proxy VIO is not labelled native VIO.
"""
import argparse
import hashlib
import json
import os
import re
import shlex
import signal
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


def ros_env(domain, d_workspace, msg_workspace, adapter_workspace):
    # Source in underlay-to-overlay order. Each explicit workspace must exist;
    # silently dropping a requested overlay would run a different binary.
    overlays = []
    for ws in dict.fromkeys([d_workspace, msg_workspace, adapter_workspace]):
        setup = Path(ws) / 'install/setup.bash'
        if not setup.is_file():
            raise RuntimeError(f'workspace setup missing: {setup}')
        overlays.append(f'source {setup}')
    script = f'''
set +u
source /opt/ros/humble/setup.bash
source /home/ywj/fastlivo2_ws/install/setup.bash
source {ROOT}/install/setup.bash
source {ROOT}/solution_c_high_precision_vio/install/setup.bash
source {ROOT}/third_party/Super-LIO/install/setup.bash
source {ROOT}/solution_d_fastlivo2/ws/install/setup.bash
{chr(10).join(overlays)}
export ROS_DOMAIN_ID={domain}
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
export LD_LIBRARY_PATH={ROOT}/third_party/Super-LIO/install/super_lio/lib:{ROOT}/third_party/FAST-LIVO2-ROS2/.deps/vikit/lib:${{LD_LIBRARY_PATH:-}}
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
    dp = np.linalg.norm(np.diff(a[:, 1:4], axis=0), axis=1)
    return {
        'rows': len(a), 'raw_rows': len(rows),
        'duplicate_or_reversed_dt': int(len(rows) - len(a)),
        'first_s': float(a[0, 0]), 'last_s': float(a[-1, 0]),
        'duration_s': float(a[-1, 0] - a[0, 0]),
        'max_gap_s': float(dt.max()) if len(dt) else 0.0,
        'path_m': float(dp.sum()), 'max_step_m': float(dp.max()),
        'end_xyz': a[-1, 1:4].tolist(),
        'duplicate_or_reversed_dt': 0,
    }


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

    def stop(self, grace=20):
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
        deadline = time.time() + grace
        while time.time() < deadline:
            if all(p.poll() is not None for _, p in self.children):
                break
            time.sleep(0.5)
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
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=sorted(MODES), required=True)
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
    ap.add_argument('--out', required=True)
    ap.add_argument('--d-workspace', default=DEFAULT_WS)
    ap.add_argument('--msg-workspace', default=DEFAULT_WS)
    ap.add_argument('--adapter-workspace', default=DEFAULT_WS)
    ap.add_argument('--native-fl2-prefix',
                    default='/home/ywj/slam_data/output/d_unified_abc_20261208/native_ws')
    ap.add_argument('--record-topic', action='append', default=[],
                    help='topic:filename.tum; defaults depend on mode')
    ap.add_argument('--expected-node-sha256', action='append', default=[])
    ap.add_argument('--timeout', type=float, default=1800,
                    help='maximum total playback wall seconds')
    ap.add_argument('--grace', type=float, default=25)
    ap.add_argument('--drain-timeout', type=float, default=120)
    ap.add_argument('--first-odom-timeout', type=float, default=150)
    ap.add_argument('--odom-stall-timeout', type=float, default=45)
    ap.add_argument('--extra-params-file', default='')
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
    native_mode = bool(MODES[args.mode].get('native'))
    if args.rate <= 0 or args.window < 0:
        raise SystemExit('rate must be >0 and window >=0')
    out = Path(args.out).expanduser().resolve()
    args.out = str(out)
    if out.exists():
        raise SystemExit(f'--out must not exist: {out}')
    parent = out.parent
    if not parent.is_dir():
        raise SystemExit(f'--out parent is not a directory: {parent}')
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
    if args.mode in ('d_fl2_vio', 'd_fl2_vio_pose6', 'd_proxy_vio'):
        records.append(f'{vio_topic}:vio.tum')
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
        'b_reuse_source_huber', 'b_recompute_huber', 'b_iterations',
        'b_anchor_age_inflation', 'b_anchor_age_scale_s',
        'b_map_outlier_min_excess_px', 'factor_queue_depth', 'b_info_ratio',
        'b_prior_cov_inflation', 'subscribe_imu_propagate',
        'full_state_cross_coupling', 'factor_trace_csv',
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
               if args.mode in ('d_fl2_vio', 'd_fl2_vio_pose6', 'd_proxy_vio') else {}),
        }),
        'recorders': records, 'record_targets': record_targets,
        'args': {k: (str(v) if isinstance(v, Path) else v)
                 for k, v in vars(args).items()},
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
                  args.adapter_workspace)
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
        native_camera.write_text(Path(args.bag, 'camera_pinhole.yaml').read_text())
        native_params = deep_merge(extra_data or {}, {
            '/**': {'ros__parameters': {
                'split': {'vio_update_en': MODES[args.mode]['vio'] == 'true',
                          'image_time_topic': image_time},
                'parity': {'native_image_input': parity_native_image},
                'time_offset': {'img_time_offset': 0.1},
                'pcd_save': {'pcd_save_en': False},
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
            parameters=[{str(ROOT / 'config/retail_fl2.yaml')!r},
                        {str(native_camera)!r},
                        {str(native_params_path)!r},
                        {{"time_offset": {{"img_time_offset": 0.1}}}}],
            output="screen")]),
    ])
''')
        launch_args = ['ros2', 'launch', str(native_launch)]
        manifest['native_params_note'] = (
            'Generated native wrapper loads retail_fl2.yaml, '
            'native_overrides.yaml and camera blackboard. Only the shared '
            'image-time relay is D; fastlivo_mapping is native.')
    else:
        launch_args = [
        'ros2', 'launch', str(ROOT / 'solution_d_fastlivo2/launch/compose.launch.py'),
        f'lio_source:={MODES[args.mode]["source"]}',
        f'visual:={MODES[args.mode]["visual"]}',
        f'inject:={MODES[args.mode]["inject"]}',
        f'enable_fl2_vio:={MODES[args.mode]["vio"]}',
        f'native_parity:={"true" if args.mode == "d_native_parity" else "false"}',
        f'frame_topic:={frame}', f'image_time_topic:={image_time}',
        f'factor_topic:={factor}', f'output_dir:={out}',
        'img_time_offset:=0.1', 'visual_img_time_offset:=0.1',
        f'extra_params_file:={override}',
        'factor_trace_csv:=' + str(out / 'factor_trace.csv'),
        'export_trace_csv:=' + str(out / 'export_trace.csv'),
    ]
    launch_args.extend(args.launch_arg)
    if args.input_mode == 'direct' and not native_mode:
        launch_args.append('parity_native_image_input:=true')
    if args.factor_debug:
        launch_args.append('factor_debug_csv:=' + str(out / 'factor_information_debug.csv'))
    if only_source:
        # ros2 launch rejects a literal empty assignment (`key:=`).
        launch_args.append(f'only_source:={only_source}')
    if MODES[args.mode]['source'] == 'superlio' or args.mode == 'd_c':
        # C also reads lio.extrinsic.lidar_imu from this file. The compose
        # default is livox_360 and must not silently supply a different lever
        # arm to a Retail FL2 run.
        launch_args += [f'super_lio_params_file:={ROOT}/config/retail_lio.yaml']
    launch_args += [f'fl2_params_file:={ROOT}/config/retail_fl2.yaml',
                    f'fl2_camera_params_file:={args.bag}/camera_pinhole.yaml']
    external_before = {p['pid'] for p in domain_processes(domain)}
    validity = {'status': 'RUNNING', 'reasons': [], 'contaminated': False,
                'stalled': False, 'recording_failed': False,
                'last_odom_s': None, 'input_wall_clock': {}}
    results = {}
    exe_hashes = {}
    startup_exe_hashes = {}
    spawned_daemons = set()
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
                         'ros2', 'bag', 'play', args.bag, '--rate', str(args.rate),
                         '--topics', '/livox/lidar', '/livox/imu', '/left_camera/image',
                         '--start-offset', str(args.start),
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
        results = run.stop(args.grace)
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
            results = run.stop(args.grace)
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
    segv_events = re.findall(
        r'process has died \[pid (\d+), exit code -11[^\]]*\]', nodes_text)
    if segv_events:
        validity['segv_pids'] = segv_events
        if validity.get('early_crash') or validity['status'] == 'EARLY_CRASH':
            validity['reasons'].append('EARLY_SEGV_SEE_LOG')
        else:
            validity['post_sigint_segv'] = True
            validity['reasons'].append('POST_SIGINT_SEGV_SEE_LOG')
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
    max_gap = max((h.get('max_gap_s', 0) for h in health.values()), default=0)
    validity['max_odom_gap_s'] = max_gap
    missing_end_streams, gap_streams, late_streams = [], [], []
    for name, h in health.items():
        metadata_path = Path(h['path']).with_suffix('.metadata.json')
        h['metadata_path'] = str(metadata_path)
        if not metadata_path.is_file():
            validity['recording_failed'] = True
            validity['reasons'].append(f'{name}_METADATA_MISSING')
            if validity['status'] == 'RUNNING':
                validity['status'] = 'RECORDING_FAILED'
        if h.get('rows', 0) == 0:
            continue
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
        elif any(h.get('rows', 0) == 0 for h in health.values()):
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
    elif validity.get('post_sigint_segv'):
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
