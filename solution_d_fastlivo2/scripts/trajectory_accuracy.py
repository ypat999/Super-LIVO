#!/usr/bin/env python3
"""Reproducible trajectory consistency metrics, not ground-truth claims.

Supports TUM trajectories whose poses are IMU or LiDAR origin. The official
Retail FL2 reference and vio_post use IMU; Super pre/post use LiDAR. Callers
must identify the reference source and should use an independent ground truth
before calling the result absolute ATE.
"""
import argparse
import hashlib
import json
import math
import shlex
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

# T_il maps LiDAR-origin coordinates into IMU coordinates:
# T_wi = T_wl T_il^-1, T_wl = T_wi T_il.
T_IL = np.array([0.04165, 0.02326, -0.0284])
R_IL = np.eye(3)


def load_tum(path):
    rows = []
    with Path(path).open() as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            p = line.split()
            if len(p) < 8:
                continue
            values = np.array([float(x) for x in p[:8]])
            if np.isfinite(values).all():
                rows.append(values)
    if not rows:
        raise ValueError(f'empty or invalid TUM: {path}')
    # ROS logs can arrive slightly out of order and may contain repeated
    # stamps. nearest()/RPE index slicing require a strictly increasing time
    # axis. Stable sorting plus last-value-wins makes that normalization
    # deterministic without discarding valid zero/negative timestamps.
    by_stamp = {}
    for row in rows:
        by_stamp[row[0]] = row
    a = np.asarray([by_stamp[t] for t in sorted(by_stamp)])
    if len(a) < 10:
        raise ValueError(f'need at least 10 unique finite poses: {path}')
    return a


def parse_extrinsic(values):
    """Return R_il, t_il from 3 translation + 9 row-major rotation values."""
    if values is None:
        return R_IL, T_IL.copy()
    if len(values) != 12:
        raise ValueError('--t-il requires tx ty tz followed by 9 R_il values')
    t = np.asarray(values[:3], dtype=float)
    r = np.asarray(values[3:], dtype=float).reshape(3, 3)
    if not np.isfinite(t).all() or not np.isfinite(r).all():
        raise ValueError('non-finite T_il')
    if not np.allclose(r @ r.T, np.eye(3), atol=1e-6) or \
            not np.isclose(np.linalg.det(r), 1.0, atol=1e-6):
        raise ValueError('R_il must be a proper rotation matrix')
    return r, t


def change_origin(a, source, target, r_il=R_IL, t_il=T_IL):
    if source == target:
        return a.copy()
    if {source, target} != {'imu', 'lidar'}:
        raise ValueError(f'unsupported origin conversion {source}->{target}')
    out = a.copy()
    for k in range(len(a)):
        q_wl = Rotation.from_quat(a[k, 4:8])
        if source == 'lidar' and target == 'imu':
            # T_wi=T_wl*T_il^-1: R_wi=R_wl*R_il^T,
            # t_wi=t_wl-R_wl*R_il^T*t_il.
            out[k, 1:4] = a[k, 1:4] - q_wl.apply(r_il.T @ t_il)
            out[k, 4:8] = (q_wl * Rotation.from_matrix(r_il.T)).as_quat()
        else:
            # T_wl=T_wi*T_il: R_wl=R_wi*R_il, t_wl=t_wi+R_wi*t_il.
            # t_il is already expressed in IMU coordinates; do not rotate it
            # into the LiDAR frame for this product.
            q_wi = q_wl
            out[k, 1:4] = a[k, 1:4] + q_wi.apply(t_il)
            out[k, 4:8] = (q_wi * Rotation.from_matrix(r_il)).as_quat()
    return out


def nearest(ref_t, cur, max_dt):
    pos = np.clip(np.searchsorted(cur[:, 0], ref_t), 1, len(cur) - 1)
    left, right = pos - 1, pos
    choose_left = np.abs(cur[left, 0] - ref_t) < np.abs(cur[right, 0] - ref_t)
    idx = np.where(choose_left, left, right)
    dt = np.abs(cur[idx, 0] - ref_t)
    keep = dt <= max_dt
    return idx[keep], keep


def rigid_fit(x, y, with_scale=False):
    mx, my = x.mean(axis=0), y.mean(axis=0)
    xc, yc = x - mx, y - my
    u, s, vt = np.linalg.svd(yc.T @ xc)
    d = np.eye(3)
    d[2, 2] = np.sign(np.linalg.det(u @ vt))
    r = u @ d @ vt
    scale = 1.0
    if with_scale:
        denominator = float(np.sum(xc * xc))
        if denominator <= 0:
            raise ValueError('degenerate trajectory for Sim(3)')
        scale = float(np.sum(s * np.array([1.0, 1.0, d[2, 2]])) / denominator)
    t = my - scale * r @ mx
    return r, t, scale


def evaluate(reference, current, origin='imu', ref_origin='imu',
             max_dt=0.03, align='se3', t_max=None, t_min=None,
             r_il=R_IL, t_il=T_IL, min_overlap_fraction=0.8,
             max_gap_s=3.0, allow_partial=False, allow_large_gap=False,
             reference_kind='relative_reference_not_ground_truth'):
    if t_min is not None:
        reference = reference[reference[:, 0] >= t_min]
        current = current[current[:, 0] >= t_min]
    if t_max is not None:
        reference = reference[reference[:, 0] <= t_max]
        current = current[current[:, 0] <= t_max]
    if len(reference) < 10 or len(current) < 10:
        raise ValueError('insufficient samples in requested evaluation window')
    overlap_start = max(float(reference[0, 0]), float(current[0, 0]))
    overlap_end = min(float(reference[-1, 0]), float(current[-1, 0]))
    overlap_s = max(0.0, overlap_end - overlap_start)
    reference_span = float(reference[-1, 0] - reference[0, 0])
    current_span = float(current[-1, 0] - current[0, 0])
    coverage = {
        'common_first_s': overlap_start,
        'common_last_s': overlap_end,
        'common_duration_s': overlap_s,
        'reference_span_s': reference_span,
        'current_span_s': current_span,
        'reference_overlap_fraction': overlap_s / reference_span if reference_span > 0 else 0.0,
        'current_overlap_fraction': overlap_s / current_span if current_span > 0 else 0.0,
        'min_overlap_fraction_required': min_overlap_fraction,
    }
    if overlap_s <= 0.0:
        raise ValueError(f'trajectory time ranges do not overlap: {coverage}')
    short = [name for name in ('reference', 'current')
             if coverage[f'{name}_overlap_fraction'] < min_overlap_fraction]
    coverage['partial_allowed'] = allow_partial
    coverage['large_gap_allowed'] = allow_large_gap
    if short and not allow_partial:
        raise ValueError(
            'insufficient temporal overlap for full-trajectory ATE: '
            + ', '.join(short) + f'; coverage={coverage}. '
            'For an explicitly partial diagnostic use --allow-partial')
    current = change_origin(current, origin, 'imu', r_il, t_il)
    reference = change_origin(reference, ref_origin, 'imu', r_il, t_il)
    reference_candidates = len(reference)
    idx, keep = nearest(reference[:, 0], current, max_dt)
    ref = reference[keep]
    cur = current[idx]
    if len(ref) < 20:
        raise ValueError(f'only {len(ref)} matched samples')
    matched_gaps = np.diff(cur[:, 0])
    max_matched_gap = float(matched_gaps.max()) if len(matched_gaps) else 0.0
    coverage['max_matched_current_gap_s'] = max_matched_gap
    gap_exceeded = max_gap_s is not None and max_matched_gap > max_gap_s
    if gap_exceeded and not allow_large_gap:
        raise ValueError(f'current trajectory has a {max_matched_gap:.3f}s gap '
                         f'> {max_gap_s:.3f}s in the matched window; '
                         'use --allow-large-gap only for a diagnostic')
    exclusion_reasons = []
    if short:
        exclusion_reasons.append('PARTIAL_OVERLAP')
    if gap_exceeded:
        exclusion_reasons.append('GAP_OVER_3S')
    with_scale = align == 'sim3'
    r, t, scale = rigid_fit(ref[:, 1:4], cur[:, 1:4], with_scale)
    aligned = scale * (ref[:, 1:4] @ r.T) + t
    pos_err = np.linalg.norm(aligned - cur[:, 1:4], axis=1)
    q_ref = Rotation.from_quat(ref[:, 4:8])
    q_cur = Rotation.from_quat(cur[:, 4:8])
    q_ref_aligned = Rotation.from_matrix(r) * q_ref
    rot_err = np.degrees((q_ref_aligned.inv() * q_cur).magnitude())
    return {
        'samples': int(len(ref)),
        'reference_candidates': int(reference_candidates),
        'reference_match_fraction': float(len(ref) / reference_candidates)
            if reference_candidates else 0.0,
        'reference_first_s': float(ref[0, 0]),
        'reference_last_s': float(ref[-1, 0]),
        'match_dt_p95_s': float(np.percentile(np.abs(cur[:, 0] - ref[:, 0]), 95)),
        'coverage': coverage,
        'accuracy_table_eligible': not exclusion_reasons,
        'exclusion_reasons': exclusion_reasons,
        'reference_kind': reference_kind,
        'alignment': align,
        'scale': scale,
        'R': r.tolist(),
        't': t.tolist(),
        'ate_translation_m': dict(zip(
            ['median', 'rmse', 'p95', 'max'],
            [float(np.median(pos_err)), float(np.sqrt(np.mean(pos_err ** 2))),
             float(np.percentile(pos_err, 95)), float(pos_err.max())])),
        'ate_rotation_deg': dict(zip(
            ['median', 'rmse', 'p95', 'max'],
            [float(np.median(rot_err)), float(np.sqrt(np.mean(rot_err ** 2))),
             float(np.percentile(rot_err, 95)), float(rot_err.max())])),
        'positions_reference': ref[:, 1:4].tolist(),
        'positions_current': cur[:, 1:4].tolist(),
        'timestamps': ref[:, 0].tolist(),
    }


def nearest_full(query_t, trajectory, max_dt):
    pos = np.clip(np.searchsorted(trajectory[:, 0], query_t), 1,
                  len(trajectory) - 1)
    left, right = pos - 1, pos
    choose_left = (np.abs(trajectory[left, 0] - query_t) <
                   np.abs(trajectory[right, 0] - query_t))
    idx = np.where(choose_left, left, right)
    dt = np.abs(trajectory[idx, 0] - query_t)
    return idx, dt <= max_dt


def relative_errors(reference, current, r, max_dt=0.03,
                    lags=(1.0, 10.0), max_gap=0.25, reference_scale=1.0):
    """RPE on local segments; segments crossing odom gaps are excluded."""
    output = {}
    for lag in lags:
        t0 = reference[reference[:, 0] < reference[-1, 0] - lag, 0]
        i0, ok0 = nearest_full(t0, current, max_dt)
        i1, ok1 = nearest_full(t0 + lag, current, max_dt)
        r0, rok0 = nearest_full(t0, reference, max_dt)
        r1, rok1 = nearest_full(t0 + lag, reference, max_dt)
        valid = ok0 & ok1 & rok0 & rok1 & (i1 > i0)
        for k in np.flatnonzero(valid):
            a, b = i0[k], i1[k]
            if np.any(np.diff(current[a:b + 1, 0]) > max_gap):
                valid[k] = False
        n = int(valid.sum())
        if n < 10:
            output[f'{lag:g}s'] = {'samples': n, 'status': 'insufficient'}
            continue
        dp_err, dr_err = [], []
        for k in np.flatnonzero(valid):
            a, b, ra, rb = i0[k], i1[k], r0[k], r1[k]
            qc0 = Rotation.from_quat(current[a, 4:8])
            qc1 = Rotation.from_quat(current[b, 4:8])
            qr0 = Rotation.from_quat(reference[ra, 4:8])
            qr1 = Rotation.from_quat(reference[rb, 4:8])
            cd = qc0.inv().apply(current[b, 1:4] - current[a, 1:4])
            # ATE maps reference into current with scale; RPE compares the
            # same scaled reference displacement in the reference-body frame.
            rd = reference_scale * qr0.inv().apply(
                reference[rb, 1:4] - reference[ra, 1:4])
            dp_err.append(np.linalg.norm(cd - rd))
            dr = (qc0.inv() * qc1).as_matrix().T @ (qr0.inv() * qr1).as_matrix()
            dr_err.append(np.degrees(Rotation.from_matrix(dr).magnitude()))
        dp_err, dr_err = np.asarray(dp_err), np.asarray(dr_err)
        output[f'{lag:g}s'] = {
            'samples': n,
            'translation_m': dict(zip(
                ['median', 'rmse', 'p95', 'max'],
                [float(np.median(dp_err)), float(np.sqrt(np.mean(dp_err ** 2))),
                 float(np.percentile(dp_err, 95)), float(dp_err.max())])),
            'rotation_deg': dict(zip(
                ['median', 'rmse', 'p95', 'max'],
                [float(np.median(dr_err)), float(np.sqrt(np.mean(dr_err ** 2))),
                 float(np.percentile(dr_err, 95)), float(dr_err.max())])),
        }
    return output


def self_test():
    rng = np.random.default_rng(7)
    t = np.arange(0, 30, 0.1)
    xyz = np.column_stack([np.sin(t * 0.15) * 3, np.cos(t * 0.12) * 2,
                           0.5 + 0.02 * t])
    q = Rotation.from_euler('xyz', np.column_stack(
        [0.02 * t, 0.01 * np.sin(t), 0.03 * t])).as_quat()
    ref = np.column_stack([t + 946000000.0, xyz, q])
    r = Rotation.from_euler('xyz', [15, -25, 40], degrees=True).as_matrix()
    translation = np.array([4.0, -2.0, 1.5])
    cur = ref.copy()
    cur[:, 1:4] = xyz @ r.T + translation
    cur[:, 4:8] = (Rotation.from_matrix(r) * Rotation.from_quat(q)).as_quat()
    result = evaluate(ref, cur, align='se3')
    summary = {k: result[k] for k in ('ate_translation_m', 'ate_rotation_deg', 'R', 't')}
    assert result['ate_translation_m']['rmse'] < 1e-9, summary
    assert result['ate_rotation_deg']['rmse'] < 1e-7, summary
    scale = 1.37
    scaled = cur.copy()
    scaled[:, 1:4] = scale * cur[:, 1:4]
    sim3 = evaluate(ref, scaled, align='sim3')
    assert abs(sim3['scale'] - scale) < 1e-8, sim3['scale']
    assert sim3['ate_translation_m']['rmse'] < 1e-8, sim3['ate_translation_m']
    lidar = change_origin(ref, 'imu', 'lidar')
    back = change_origin(lidar, 'lidar', 'imu')
    assert np.max(np.abs(back[:, 1:4] - ref[:, 1:4])) < 1e-10
    assert np.max(np.abs(back[:, 4:8] - ref[:, 4:8])) < 1e-10
    r_nonunit = Rotation.from_euler('xyz', [11, -17, 29], degrees=True).as_matrix()
    t_nonunit = np.array([0.13, -0.07, 0.09])
    lidar = change_origin(ref, 'imu', 'lidar', r_nonunit, t_nonunit)
    back = change_origin(lidar, 'lidar', 'imu', r_nonunit, t_nonunit)
    assert np.max(np.abs(back[:, 1:4] - ref[:, 1:4])) < 1e-10
    assert np.max(np.abs(back[:, 4:8] - ref[:, 4:8])) < 1e-10
    expected_wl = (Rotation.from_quat(ref[20, 4:8]) *
                   Rotation.from_matrix(r_nonunit))
    actual_wl = Rotation.from_quat(lidar[20, 4:8])
    assert (expected_wl.inv() * actual_wl).magnitude() < 1e-10
    try:
        evaluate(ref[:50], cur, min_overlap_fraction=0.8)
        raise AssertionError('short overlap was not rejected')
    except ValueError as exc:
        assert 'insufficient temporal overlap' in str(exc)
    rpe = relative_errors(ref, cur, r)
    assert rpe['1s']['translation_m']['rmse'] < 1e-8, rpe['1s']
    sim3_rpe = relative_errors(ref, scaled, r, reference_scale=scale)
    assert sim3_rpe['1s']['translation_m']['rmse'] < 1e-7, sim3_rpe['1s']
    assert rpe['1s']['rotation_deg']['rmse'] < 1e-6, rpe['1s']
    print('trajectory_accuracy self-test PASS (ATE, SE3/Sim3 scale, '
          'non-unit origin, overlap rejection, RPE)')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--reference')
    parser.add_argument('--current')
    parser.add_argument('--origin', choices=['imu', 'lidar'], default='imu')
    parser.add_argument('--reference-origin', choices=['imu', 'lidar'], default='imu')
    parser.add_argument('--max-dt', type=float, default=0.03)
    parser.add_argument('--align', choices=['se3', 'sim3'], default='se3')
    parser.add_argument('--t-min', type=float)
    parser.add_argument('--t-max', type=float)
    parser.add_argument('--t-il', type=float, nargs=12, metavar='VALUE')
    parser.add_argument('--min-overlap-fraction', type=float, default=0.8)
    parser.add_argument('--max-gap-s', type=float, default=3.0)
    parser.add_argument('--allow-partial', action='store_true')
    parser.add_argument('--allow-large-gap', action='store_true')
    parser.add_argument('--reference-label', default='official_fl2_relative_reference')
    parser.add_argument('--ground-truth-source', default='',
                        help='Provenance of independent ground truth; requires '
                             '--independent-ground-truth')
    parser.add_argument('--independent-ground-truth', action='store_true')
    parser.add_argument('--save-aligned')
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.reference or not args.current:
        parser.error('--reference and --current are required unless --self-test')
    if args.independent_ground_truth and not args.ground_truth_source:
        parser.error('--independent-ground-truth requires --ground-truth-source')
    if args.ground_truth_source and not args.independent_ground_truth:
        parser.error('--ground-truth-source requires --independent-ground-truth')
    try:
        r_il, t_il = parse_extrinsic(args.t_il)
        reference_raw = load_tum(args.reference)
        current_raw = load_tum(args.current)
        # evaluate() performs origin conversion before fitting. Keep the raw
        # input arrays for that call; convert both to IMU for RPE below.
        reference = change_origin(reference_raw, args.reference_origin, 'imu', r_il, t_il)
        current = change_origin(current_raw, args.origin, 'imu', r_il, t_il)
        result = evaluate(reference_raw, current_raw, args.origin,
                          args.reference_origin, args.max_dt, args.align,
                          args.t_max, args.t_min, r_il, t_il,
                          args.min_overlap_fraction, args.max_gap_s,
                          args.allow_partial, args.allow_large_gap,
                          args.reference_label or (
                              'independent_ground_truth'
                              if args.independent_ground_truth
                              else 'relative_reference_not_ground_truth'))
    except (OSError, ValueError) as exc:
        print(f'REJECTED: {exc}', file=sys.stderr)
        return 2
    window = [x for x in (args.t_min, args.t_max) if x is not None]
    if args.t_min is not None:
        reference = reference[reference[:, 0] >= args.t_min]
        current = current[current[:, 0] >= args.t_min]
    if args.t_max is not None:
        reference = reference[reference[:, 0] <= args.t_max]
        current = current[current[:, 0] <= args.t_max]
    result['rpe'] = relative_errors(reference, current, np.asarray(result['R']),
                                    args.max_dt,
                                    reference_scale=float(result['scale']))
    result['provenance'] = {
        'command': shlex.join(sys.argv),
        'reference_path': str(Path(args.reference).resolve()),
        'current_path': str(Path(args.current).resolve()),
        'reference_sha256': hashlib.sha256(Path(args.reference).read_bytes()).hexdigest(),
        'current_sha256': hashlib.sha256(Path(args.current).read_bytes()).hexdigest(),
        'reference_label': args.reference_label,
        'reference_is_independent_ground_truth': args.independent_ground_truth,
        'ground_truth_source': args.ground_truth_source or None,
        'origin_current': args.origin,
        'origin_reference': args.reference_origin,
        'T_il_translation': t_il.tolist(),
        'R_il_row_major': r_il.reshape(-1).tolist(),
        'time_window_s': {'min': args.t_min, 'max': args.t_max},
        'max_match_dt_s': args.max_dt,
        'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    }
    if args.save_aligned:
        out = Path(args.save_aligned)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2))
        summary = {k: v for k, v in result.items()
                   if k not in ('positions_reference', 'positions_current', 'timestamps')}
        print(json.dumps(summary, indent=2))
    else:
        print(json.dumps(result, indent=2))


if __name__ == '__main__':
    raise SystemExit(main())
