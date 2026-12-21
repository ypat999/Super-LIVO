#!/usr/bin/env python3
"""Recompute mechanism metrics for this task without treating them as ATE."""
import csv
import json
import math
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

DEFAULT_RUNS = Path(
    '/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/runs')
DEFAULT_OUT = Path(
    '/home/ywj/slam_data/output/d_unified_abc_20261208/c_health')


def read_csv(path):
    if not path.exists():
        return []
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def fnum(row, key):
    value = row.get(key, '')
    try:
        out = float(value)
        return out if math.isfinite(out) else None
    except (TypeError, ValueError):
        return None


def traj_health(path):
    if not path.exists():
        return {'rows': None, 'duration_s': None, 'max_speed_mps': None,
                'jumps_over_1m': None}
    rows = []
    with path.open() as f:
        for line in f:
            if not line.strip() or line.startswith('#'):
                continue
            p = line.split()
            if len(p) < 8:
                continue
            t = float(p[0])
            xyz = np.array([float(p[1]), float(p[2]), float(p[3])])
            rows.append((t, xyz))
    if len(rows) < 2:
        return {'rows': len(rows), 'duration_s': None,
                'max_speed_mps': None, 'jumps_over_1m': None}
    speeds = []
    jumps = 0
    for (t0, p0), (t1, p1) in zip(rows, rows[1:]):
        dt = t1 - t0
        if dt <= 0:
            continue
        dp = float(np.linalg.norm(p1 - p0))
        speeds.append(dp / dt)
        if dp > 1.0:
            jumps += 1
    return {
        'rows': len(rows),
        'duration_s': rows[-1][0] - rows[0][0],
        'max_speed_mps': max(speeds) if speeds else None,
        'p95_speed_mps': float(np.percentile(speeds, 95)) if speeds else None,
        'jumps_over_1m': jumps,
        'host_trajectory_implausible': bool(speeds and max(speeds) > 5.0),
    }


def summarize_run(run):
    out = {'run': run.name}
    export = read_csv(run / 'c_export_trace.csv')
    if export:
        out['export_results'] = dict(Counter(r['result'] for r in export))
        out['snapshot_seq_unique'] = len({(r['stamp'], r['sequence']) for r in export})
        pub = [r for r in export if 'published' in r['result']]
        out['published_rows'] = len(pub)
        out['published_seq_unique'] = len({r['sequence'] for r in pub})
    retry = read_csv(run / 'c_export_trace.csv.retry.csv')
    if retry:
        out['retry_events'] = dict(Counter(r['event'] for r in retry))
        out['retry_unique_keys'] = len({(r['stamp'], r['sequence']) for r in retry})
    depth = read_csv(run / 'c_export_trace.csv.external_depth.csv')
    if depth:
        valid = [r for r in depth if r['valid'] == '1']
        out['external_depth_queries'] = len(depth)
        out['external_depth_valid'] = len(valid)
        out['external_depth_reasons'] = dict(Counter(r['reason'] for r in depth))
        z = [fnum(r, 'z') for r in valid]
        z = [v for v in z if v is not None]
        if z:
            out['external_depth_z_median_m'] = float(np.median(z))
    landmarks = read_csv(run / 'c_export_trace.csv.landmarks.csv')
    if landmarks:
        unique = {}
        for r in landmarks:
            unique[(r['sequence'], r['landmark_id'])] = r
        rows = sorted(unique.values(),
                      key=lambda r: (fnum(r, 'snapshot_stamp') or 0.0,
                                     int(r['sequence']), r['landmark_id']))
        out['landmark_observation_rows'] = len(rows)
        ages = [fnum(r, 'host_age_s') for r in rows]
        ages = [v for v in ages if v is not None]
        obs = Counter(r['landmark_id'] for r in rows)
        if ages:
            out['landmark_host_age_s'] = {
                'median': float(np.median(ages)),
                'p90': float(np.percentile(ages, 90)),
                'max': max(ages),
            }
        out['landmark_obs_per_id'] = {
            'median': float(np.median(list(obs.values()))),
            'max': max(obs.values()),
            'ids': len(obs),
        }
        out['landmark_depth_valid'] = dict(Counter(r['depth_valid'] for r in rows))
        out['landmark_scale_valid'] = dict(Counter(r['scale_valid'] for r in rows))
        bins = Counter()
        for r in rows:
            age = fnum(r, 'host_age_s')
            n = obs[r['landmark_id']]
            if age is not None:
                age_bin = '<0.05' if age < .05 else '.05-.15' if age < .15 else '.15-.3' if age < .3 else '>=.3'
                bins['age:' + age_bin] += 1
            obs_bin = '1' if n == 1 else '2-3' if n <= 3 else '4+'
            bins['obs:' + obs_bin] += 1
        out['landmark_strata'] = dict(bins)
        cross = Counter()
        rho_by_id = defaultdict(list)
        host_rho_by_id = defaultdict(list)
        for r in rows:
            age = fnum(r, 'host_age_s')
            if age is None:
                continue
            age_bin = ('<.15' if age < .15 else '.15-.3' if age < .3
                       else '>=.3')
            cross[f'age={age_bin},scale={r["scale_valid"]},depth={r["depth_valid"]}'] += 1
            rho = fnum(r, 'rho')
            if rho is not None and rho > 0:
                rho_by_id[r['landmark_id']].append(rho)
                host_rho_by_id[(r['landmark_id'], r['host_stamp'])].append(rho)
        out['landmark_age_scale_depth'] = dict(cross)
        rho_spread = []
        for values in rho_by_id.values():
            if len(values) >= 2 and values[0] > 0:
                rho_spread.append(max(values) / min(values) - 1.0)
        if rho_spread:
            out['landmark_with_repeat_rho'] = len(rho_spread)
            out['landmark_rho_relative_range'] = {
                'median': float(np.median(rho_spread)),
                'p90': float(np.percentile(rho_spread, 90)),
                'max': max(rho_spread),
            }
        same_host_spread = []
        for values in host_rho_by_id.values():
            if len(values) >= 2:
                same_host_spread.append(max(values) / min(values) - 1.0)
        if same_host_spread:
            out['landmark_same_host_rho_range'] = {
                'n': len(same_host_spread),
                'median': float(np.median(same_host_spread)),
                'p90': float(np.percentile(same_host_spread, 90)),
                'max': max(same_host_spread),
            }
        track = run / 'track_fail_stats.csv'
        if track.exists():
            section = None
            reasons = {}
            summary = {}
            with track.open() as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    if line.startswith('# '):
                        section = line[2:]
                        continue
                    parts = line.split(',')
                    if section == 'summary' and len(parts) == 2:
                        try:
                            summary[parts[0]] = int(parts[1])
                        except ValueError:
                            pass
                    elif section == 'reason_histogram' and len(parts) == 3 and parts[0] != 'reason':
                        reasons[parts[0]] = {'point': int(parts[1]),
                                             'frame': int(parts[2])}
            out['track_summary'] = summary
            out['track_fail_reasons'] = reasons
        depth_kf = read_csv(run / 'depth_kf.csv')
        if depth_kf:
            sums = Counter()
            for r in depth_kf:
                for key in ['committed', 'selected', 'external_query',
                            'external_valid', 'external_used',
                            'external_rejected_photo', 'metric_rejected',
                            'callback_miss', 'fallback_photo_success',
                            'ref0_created', 'ref1_mapping', 'n_new',
                            'n_new_vio']:
                    try:
                        sums[key] += int(r[key])
                    except (KeyError, ValueError):
                        pass
            out['depth_kf_rows'] = len(depth_kf)
            out['depth_kf_totals'] = dict(sums)
    factors = read_csv(run / 'factor_debug.csv')
    if factors:
        results = Counter(r['result'] for r in factors)
        reasons = Counter(r['reason'] for r in factors if r['reason'])
        sequences = defaultdict(int)
        for r in factors:
            sequences[r['sequence']] += 1
        out['host_factor_rows'] = len(factors)
        out['host_factor_results'] = dict(results)
        out['host_factor_reasons'] = dict(reasons)
        out['host_duplicate_sequence_rows'] = sum(v - 1 for v in sequences.values() if v > 1)
        for field in ['used', 'rejected', 'outliers']:
            vals = [int(r[field]) for r in factors if r.get(field, '').isdigit()]
            if vals:
                out[f'host_factor_{field}_sum'] = sum(vals)
        applied_dp = [fnum(r, 'applied_dp') for r in factors
                      if r['result'] == 'accepted']
        applied_dp = [v for v in applied_dp if v is not None]
        if applied_dp:
            out['host_accepted_applied_dp_m'] = {
                'median': float(np.median(applied_dp)),
                'p90': float(np.percentile(applied_dp, 90)),
                'max': max(applied_dp)}
    retry = read_csv(run / 'c_export_trace.csv.retry.csv')
    if retry:
        events = Counter(r['event'] for r in retry)
        by_seq = defaultdict(list)
        for r in retry:
            by_seq[r['sequence']].append(r['event'])
        out['retry_events'] = dict(events)
        out['retry_sequences'] = len(by_seq)
        out['retry_publish_seq_unique'] = sum(
            'retry_published' in v for v in by_seq.values())
        out['retry_duplicate_publish_seq'] = sum(
            v.count('retry_published') > 1 for v in by_seq.values())
        out['retry_terminal_seq_without_publish'] = sum(
            any(e in ('completed', 'expired', 'evicted', 'reset') for e in v)
            and 'retry_published' not in v for v in by_seq.values())
    match = read_csv(run / 'vio_match_trace.csv')
    if match:
        out['vio_trace_rows'] = len(match)
        unique_match = {}
        for r in match:
            # Waiting images can be traced on several retries. Keep the last
            # state per image stamp for frame-level counts.
            unique_match[r['image_stamp']] = r
        out['vio_unique_image_stamps'] = len(unique_match)
        match = list(unique_match.values())
        out['vio_match_modes'] = dict(Counter(r['mode'] for r in match))
        out['vio_match_reasons'] = dict(Counter(r['reason'] for r in match))
        dt = [fnum(r, 'image_dt') for r in match if r['mode'] == 'reused_scan']
        dt = [v for v in dt if v is not None]
        if dt:
            out['vio_reuse_age_s_median'] = float(np.median(dt))
            out['vio_reuse_age_s_max'] = max(dt)
        for mode in sorted(set(r['mode'] for r in match)):
            values = [fnum(r, 'image_dt') for r in match if r['mode'] == mode]
            values = [abs(v) for v in values if v is not None]
            if values:
                out[f'vio_image_dt_abs_{mode}'] = {
                    'median': float(np.median(values)),
                    'p90': float(np.percentile(values, 90)),
                    'max': max(values)}
        for field in ['left_gap', 'right_gap', 'dp', 'dr']:
            values = [fnum(r, field) for r in match]
            values = [v for v in values if v is not None]
            if values:
                out[f'vio_{field}'] = {
                    'median': float(np.median(values)),
                    'p90': float(np.percentile(values, 90)),
                    'max': max(values)}
        out['vio_unique_scan_sequences'] = len(set(
            r['scan_sequence'] for r in match
            if r['mode'] == 'reused_scan' and r['scan_sequence']))
    log = run / 'nodes.log'
    if log.exists():
        text = log.read_text(errors='replace')
        processed = re.findall(r'\[proxy-vio\] processed=(\d+) no_pose=(\d+) gap=(\d+) '
                               r'no_points=(\d+) bad_image=(\d+) dropped=(\d+)', text)
        if processed:
            vals = list(map(int, processed[-1]))
            out['vio_counters_last'] = dict(zip(
                ['processed', 'no_pose', 'gap', 'no_points', 'bad_image', 'dropped'], vals))
        kfs = re.findall(r'\[c-kf\].*?frame=(\d+).*?selected=(\d+).*?external_query=(\d+)'
                         r'.*?external_valid=(\d+).*?external_rejected_photo=(\d+)'
                         r'.*?fallback_photo_success=(\d+).*?ref0_created=(\d+)', text)
        if kfs:
            totals = np.array([list(map(int, row)) for row in kfs]).sum(axis=0)
            out['c_kf_totals'] = dict(zip(
                ['frames', 'selected', 'external_query', 'external_valid',
                 'external_rejected_photo', 'fallback_photo_success', 'ref0_created'],
                map(int, totals)))
        for key, pattern in {
            'c_track_ok': r'\[c-track\].*?ok=(\d+)',
            'c_track_imu': r'imu_dominant=(\d+)',
            'c_track_fail': r'fail=(\d+)',
            'c_map_rebuild': r'map rebuild',
            'c_pose_jump': r'pose jump',
        }.items():
            values = re.findall(pattern, text)
            if values and values[0].isdigit():
                out[key + '_last_or_sum'] = int(values[-1])
            elif values:
                out[key] = len(values)
    for name in ['pre_visual.tum', 'post_visual.tum', 'vio_post.tum']:
        path = run / name
        # Missing trajectories stay None. They are not healthy zero-row runs.
        out[name.replace('.tum', '')] = (
            traj_health(path) if path.is_file() else None)
    manifest = run / 'manifest.txt'
    if manifest.exists():
        out['manifest_present'] = True
    summary = run / 'run_summary.json'
    if summary.exists():
        try:
            old = json.loads(summary.read_text())
            for key in ['c', 'host', 'runtime', 'validity']:
                if key in old:
                    out['old_' + key] = old[key]
        except json.JSONDecodeError:
            pass
    return out


def main():
    args = sys.argv[1:]
    out_dir = DEFAULT_OUT
    if args and args[0] == '--out':
        if len(args) < 2:
            raise SystemExit('--out requires a directory')
        out_dir = Path(args[1])
        args = args[2:]
    runs = ([Path(p) for p in args] if args else
            sorted(p for p in DEFAULT_RUNS.iterdir() if p.is_dir()))
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = [summarize_run(p) for p in runs]
    (out_dir / 'comparison_improvements.json').write_text(
        json.dumps(rows, indent=2, ensure_ascii=False) + '\n')
    flat = []
    for row in rows:
        item = {'run': row['run']}
        for key, value in row.items():
            if isinstance(value, (str, int, float, bool)) or value is None:
                item[key] = value
        flat.append(item)
    keys = sorted({k for row in flat for k in row})
    with (out_dir / 'comparison_improvements_flat.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(flat)
    print(json.dumps(rows, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
