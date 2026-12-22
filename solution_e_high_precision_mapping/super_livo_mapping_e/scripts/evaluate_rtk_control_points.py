#!/usr/bin/env python3
"""Evaluate E IMU trajectories at official RTK-SLAM surveyed control points.

No SE3 alignment, scale fitting, time shift, or per-point extraction is
introduced. The world->ENU rigid transform and origin are recovered from the
same Super-LIO IMU trajectory and its already published official ENU trajectory;
this is initialization/provenance metadata, not an E-specific fit.

Positions are converted from IMU to base center with the official lever arm,
then evaluated with the official nearest-pose (<=2 s), UTM and geoid rules.
The 16 surveyed points are discrete checkpoints, not dense trajectory GT.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read_tum(path: Path):
    rows = []
    for line in path.read_text().splitlines():
        if not line or line.startswith('#'):
            continue
        v = [float(x) for x in line.split()]
        if len(v) == 8 and np.isfinite(v).all():
            rows.append(v)
    a = np.asarray(rows, dtype=float)
    # Some Super-LIO TUM exports contain blocked frames appended slightly out
    # of timestamp order. Trajectory evaluation is time-indexed, never row-order
    # indexed; stable sorting preserves equal-time provenance deterministically.
    order = np.argsort(a[:, 0], kind='stable')
    a = a[order]
    if len(a) > 1 and np.any(np.diff(a[:, 0]) == 0):
        raise ValueError('duplicate trajectory timestamps require explicit policy')
    return a[:, 0], a[:, 1:4], a[:, 4:8]


def read_gt(path: Path):
    with path.open(newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    return {r['point_id']: {
        'position': np.array([float(r['easting']), float(r['northing']), float(r['height'])]),
        'timestamp': float(r['timestamp']), 'env': r.get('env', '')} for r in rows}


def kabsch_rigid(src: np.ndarray, dst: np.ndarray):
    """Full 3D rigid transform with scale fixed to one."""
    sc, dc = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((src - sc).T @ (dst - dc))
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = vt.T @ u.T
    t = dc - r @ sc
    return r, t


def load_official_coords(eval_root: Path, sequence: str, raw_tum: Path,
                         reference_enu: Path):
    ts, p_imu, q = read_tum(raw_tum)
    te, p_base_enu, _ = read_tum(reference_enu)
    if len(ts) != len(te) or not np.allclose(ts, te, atol=1e-6, rtol=0):
        raise ValueError('raw and official ENU trajectories do not have identical sorted timestamps')
    lever = np.array([-0.073, -0.023, -0.172])
    p_base = p_imu + Rotation.from_quat(q).as_matrix() @ lever
    # Recover the fixed world->ENU transform from the initial 20 s only (the
    # official tool uses the first 30 s GNSS heading). Never fit on E output,
    # surveyed points, or the full trajectory.
    fit_count = min(len(p_base), max(3, int(np.searchsorted(ts, ts[0] + 20.0))))
    r, t = kabsch_rigid(p_base[:fit_count], p_base_enu[:fit_count])
    residual = np.linalg.norm((p_base @ r.T + t) - p_base_enu, axis=1)
    if np.percentile(residual, 99) > 0.03:
        raise ValueError(f'cannot recover official ENU transform; P99 residual {np.percentile(residual,99)} m')
    origin = json.loads((reference_enu.parent / 'enu_origin.json').read_text())
    return {'R': r.tolist(), 't': t.tolist(), 'origin': origin,
            'recovery_p99_m': float(np.percentile(residual, 99)),
            'recovery_max_m': float(residual.max()),
            'scale_fitted': False, 'time_shift_fitted': False,
            'fit_data': 'first 20 s of same-run Super-LIO IMU/base and existing official ENU only; never E or control points',
            'fit_pose_count':fit_count, 'full_sequence_recovery_p99_m':float(np.percentile(residual,99))}


def enu_to_utm(points_enu: np.ndarray, origin):
    """Same WGS84/UTM and geoid path as official eval_ref/eval/coords.py."""
    lat0, lon0, h0 = map(float, origin)
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    lr, nr = math.radians(lat0), math.radians(lon0)
    n0 = a / math.sqrt(1 - e2 * math.sin(lr) ** 2)
    x0 = (n0 + h0) * math.cos(lr) * math.cos(nr)
    y0 = (n0 + h0) * math.cos(lr) * math.sin(nr)
    z0 = (n0 * (1 - e2) + h0) * math.sin(lr)
    out = []
    for east, north, up in points_enu:
        up = up - 48.22
        x = x0 - math.sin(nr) * east - math.cos(nr) * math.sin(lr) * north + math.cos(nr) * math.cos(lr) * up
        y = y0 + math.cos(nr) * east - math.sin(nr) * math.sin(lr) * north + math.sin(nr) * math.cos(lr) * up
        z = z0 + math.cos(lr) * north + math.sin(lr) * up
        lon = math.atan2(y, x)
        p = math.hypot(x, y)
        lat = math.atan2(z, p * (1 - e2))
        for _ in range(10):
            n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
            h = p / math.cos(lat) - n
            lat_new = math.atan2(z, p * (1 - e2 * n / (n + h)))
            if abs(lat_new - lat) < 1e-12:
                lat = lat_new
                break
            lat = lat_new
        # UTM WGS84/GRS80 form used by the official evaluator.
        f2 = 1 / 298.257222101
        e2u = f2 * (2 - f2)
        ep2 = e2u / (1 - e2u)
        latr = lat
        cm = math.radians(9.0)
        n = a / math.sqrt(1 - e2u * math.sin(latr) ** 2)
        tt = math.tan(latr) ** 2
        c = ep2 * math.cos(latr) ** 2
        av = math.cos(latr) * (lon - cm)
        m = a * ((1 - e2u/4 - 3*e2u**2/64 - 5*e2u**3/256) * latr
                 - (3*e2u/8 + 3*e2u**2/32 + 45*e2u**3/1024) * math.sin(2*latr)
                 + (15*e2u**2/256 + 45*e2u**3/1024) * math.sin(4*latr)
                 - (35*e2u**3/3072) * math.sin(6*latr))
        easting = 500000 + 0.9996*n*(av + (1-tt+c)*av**3/6
                   + (5-18*tt+tt*tt+72*c-58*ep2)*av**5/120)
        northing = 0.9996*(m + n*math.tan(latr)*(av*av/2
                    + (5-tt+9*c+4*c*c)*av**4/24
                    + (61-58*tt+tt*tt+600*c-330*ep2)*av**6/720))
        if lat < 0:
            northing += 10000000
        out.append([easting, northing, h])
    return np.asarray(out)


def evaluate(tum: Path, gt, coords, max_dt=2.0):
    ts, p_imu, q = read_tum(tum)
    lever = np.array([-0.073, -0.023, -0.172])
    p_base = p_imu + Rotation.from_quat(q).as_matrix() @ lever
    r_world_enu = np.asarray(coords['R'])
    t_world_enu = np.asarray(coords['t'])
    p_enu = p_base @ r_world_enu.T + t_world_enu
    p_utm = enu_to_utm(p_enu, coords['origin'])
    associations = []
    for pid, g in gt.items():
        i = int(np.argmin(np.abs(ts - g['timestamp'])))
        dt = float(ts[i] - g['timestamp'])
        if abs(dt) > max_dt:
            continue
        error = float(np.linalg.norm(p_utm[i] - g['position']))
        associations.append({'point_id':pid, 'env':g['env'], 'timestamp':g['timestamp'],
                             'matched_pose_stamp':float(ts[i]), 'time_error_s':dt,
                             'error_3d_m':error, 'estimated_utm':p_utm[i].tolist(),
                             'gt_utm':g['position'].tolist()})
    errors = np.array([a['error_3d_m'] for a in associations])
    return {'associated_count':len(associations),
            'rmse_3d_m':float(np.sqrt(np.mean(errors**2))) if len(errors) else None,
            'mean_3d_m':float(errors.mean()) if len(errors) else None,
            'max_3d_m':float(errors.max()) if len(errors) else None,
            'median_time_abs_s':float(np.median(np.abs([a['time_error_s'] for a in associations]))) if associations else None,
            'associations':associations}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--initial', type=Path, required=True)
    ap.add_argument('--optimized', type=Path)
    ap.add_argument('--raw-reference', type=Path,
                    default=Path('/home/ywj/slam_data/livo_bag/rtk_slam/super_lio_seq2_imu.txt'))
    ap.add_argument('--official-enu', type=Path,
                    default=Path('/home/ywj/slam_data/livo_bag/rtk_slam/eval_ref/trajectories/super_lio/construction_seq2/traj_offline.txt'))
    ap.add_argument('--gt', type=Path,
                    default=Path('/home/ywj/slam_data/livo_bag/rtk_slam/eval_ref/ground_truth/construction_seq2.csv'))
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--label', default='E RTK control-point check')
    args = ap.parse_args()
    coords = load_official_coords(args.official_enu.parent.parent.parent,
                                  'construction_seq2', args.raw_reference, args.official_enu)
    gt = read_gt(args.gt)
    result = {'schema':'e_rtk_surveyed_control_points/v1', 'label':args.label,
              'evaluation':'official nearest pose <=2 s; IMU->base lever; ENU->UTM; no SE3/Sim3 alignment',
              'not_dense_ate':True, 'control_point_count_total':len(gt),
              'coordinate_provenance':coords,
              'initial':evaluate(args.initial, gt, coords)}
    if args.optimized:
        result['optimized'] = evaluate(args.optimized, gt, coords)
        a = {x['point_id']:x for x in result['initial']['associations']}
        b = {x['point_id']:x for x in result['optimized']['associations']}
        common = sorted(set(a) & set(b))
        result['paired_common_points'] = len(common)
        result['paired'] = []
        for pid in common:
            result['paired'].append({'point_id':pid,
                'initial_error_3d_m':a[pid]['error_3d_m'],
                'optimized_error_3d_m':b[pid]['error_3d_m'],
                'delta_m':b[pid]['error_3d_m']-a[pid]['error_3d_m'],
                'estimated_position_change_3d_m':float(np.linalg.norm(
                    np.asarray(b[pid]['estimated_utm'])-np.asarray(a[pid]['estimated_utm']))),
                'initial_time_error_s':a[pid]['time_error_s'],
                'optimized_time_error_s':b[pid]['time_error_s']})
        d = [x['delta_m'] for x in result['paired']]
        result['paired_delta_rmse_not_meaningful_for_n_lt_3'] = None
        result['paired_mean_delta_m'] = float(np.mean(d)) if d else None
        result['improved_point_ids'] = [x['point_id'] for x in result['paired'] if x['delta_m'] < -1e-9]
        result['worsened_point_ids'] = [x['point_id'] for x in result['paired'] if x['delta_m'] > 1e-9]
        result['unchanged_point_ids'] = [x['point_id'] for x in result['paired'] if abs(x['delta_m']) <= 1e-9]
        affected = [x for x in result['paired'] if x['estimated_position_change_3d_m'] > 1e-6]
        result['affected_common_points'] = len(affected)
        result['error_unchanged_but_position_changed_ids'] = [
            x['point_id'] for x in result['paired']
            if abs(x['delta_m']) <= 1e-9 and x['estimated_position_change_3d_m'] > 1e-6]
        if affected:
            initial_errors = np.array([x['initial_error_3d_m'] for x in affected])
            optimized_errors = np.array([x['optimized_error_3d_m'] for x in affected])
            result['affected_subset'] = {
                'point_ids':[x['point_id'] for x in affected],
                'initial_rmse_3d_m':float(np.sqrt(np.mean(initial_errors**2))),
                'optimized_rmse_3d_m':float(np.sqrt(np.mean(optimized_errors**2))),
                'mean_delta_m':float(np.mean([x['delta_m'] for x in affected])),
                'note':'Only these checkpoints observed a trajectory correction; unchanged outside-window points are not independent evidence of BA improvement.'}
    result['accuracy_acceptance_passed'] = False
    result['acceptance_note'] = ('Discrete control-point sanity only; n may be tiny and different '
                                 'trajectory coverage matters. No global ATE or SE3-aligned precision claim.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    summary = {k:v for k,v in result.items() if k not in ('initial','optimized')}
    summary['initial_summary'] = {k:v for k,v in result['initial'].items() if k != 'associations'}
    if 'optimized' in result:
        summary['optimized_summary'] = {k:v for k,v in result['optimized'].items() if k != 'associations'}
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
