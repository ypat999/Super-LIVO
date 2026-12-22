#!/usr/bin/env python3
"""Move dense world scans from pre-visual to post-visual host convention.

DenseThread receives T_corrected after PostDeltaExternalObserve, but recomputes
the LIO delta from data.T_pred/data.T_corrected.  Its world points therefore
cancel the LIO correction and retain the pre-visual body frame.  This diagnostic
applies X_post = T_after T_before^-1 X_pre per scan using recorded ESKF audits.

No voxelization, spatial merging, deduplication, color replacement or point
deletion is performed.  Unselected scans are omitted only to make a windowed
diagnostic PCD; the selected point sequence is unchanged.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from apply_pose_corrections import read_pcd, write_pcd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--start-scan', type=int, default=500)
    ap.add_argument('--end-scan', type=int, default=1050)
    ap.add_argument('--identity', action='store_true')
    ap.add_argument('--max-translation', type=float, default=0.05)
    ap.add_argument('--max-rotation-deg', type=float, default=1.0)
    args = ap.parse_args()

    run = Path(args.run)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    frames = {float(r['stamp']): r
              for r in csv.DictReader((run / 'runtime_frames.csv').open())}
    scans = list(csv.DictReader((run / 'body_scans.csv').open()))
    offsets = np.cumsum([0] + [int(s['n_points']) for s in scans])
    _, original = read_pcd(run / 'lio_dense_world.pcd')

    xyz_chunks = []
    rgba_chunks = []
    scan_rows = []
    counts = {'before_after': 0, 'identity_missing_audit': 0,
              'identity_restored': 0, 'applied_frames': 0}
    max_dp = 0.0
    max_dr = 0.0

    for i, s in enumerate(scans):
        if not (args.start_scan <= i < args.end_scan):
            continue
        a, b = offsets[i], offsets[i + 1]
        xyz = np.stack([original['x'][a:b], original['y'][a:b],
                        original['z'][a:b]], axis=1).astype(np.float64)
        rgba = original['rgba'][a:b].copy()
        stamp = float(s['stamp'])
        row = frames.get(stamp)
        R0 = t0 = R1 = t1 = None
        frame = None
        applied = 0
        if row is not None:
            frame = int(row['frame'])
            applied = int(row['applied'])
            f = run / 'visual_audit' / f'f{frame}_states.csv'
            states = {}
            if f.exists():
                with f.open() as fh:
                    for rr in csv.reader(fh):
                        if len(rr) >= 2 and rr[0] in ('before', 'after'):
                            x = np.array([float(v) for v in rr[1].split(';')])
                            states[rr[0]] = x
            if 'before' in states and 'after' in states:
                x0, x1 = states['before'], states['after']
                R0 = Rotation.from_rotvec(x0[:3]).as_matrix()
                t0 = x0[3:6]
                R1 = Rotation.from_rotvec(x1[:3]).as_matrix()
                t1 = x1[3:6]
                dp = float(np.linalg.norm(t1 - t0))
                dr = float(Rotation.from_matrix(R1 @ R0.T).magnitude() * 180 / np.pi)
                max_dp = max(max_dp, dp)
                max_dr = max(max_dr, dr)
                if not args.identity:
                    if dp > args.max_translation or dr > args.max_rotation_deg:
                        raise RuntimeError(
                            f'visual correction cap exceeded scan={i} '
                            f'dp={dp} dr={dr}')
                    xyz = (xyz - t0) @ (R1 @ R0.T).T + t1
                if applied:
                    counts['applied_frames'] += 1
                if np.allclose(x0, x1, rtol=0, atol=1e-12):
                    counts['identity_restored'] += 1
                else:
                    counts['before_after'] += 1
            else:
                counts['identity_missing_audit'] += 1
                if applied:
                    raise RuntimeError(f'applied frame lacks audit: scan={i} frame={frame}')
        if not np.isfinite(xyz).all():
            raise RuntimeError(f'nonfinite xyz after scan={i}')
        xyz_chunks.append(xyz.astype(np.float32))
        rgba_chunks.append(rgba)
        scan_rows.append({
            'scan': i, 'frame': frame, 'stamp': stamp, 'points': int(b-a),
            'applied': applied, 'transform': 'identity' if R0 is None or args.identity
            else 'T_after * T_before^-1',
        })

    xyz = np.concatenate(xyz_chunks)
    rgba = np.concatenate(rgba_chunks)
    data = np.empty(len(xyz), dtype=original.dtype)
    for name in original.dtype.names:
        data[name] = 0
    data['x'], data['y'], data['z'] = xyz.T
    data['rgba'] = rgba

    with (run / 'lio_dense_world.pcd').open('rb') as f:
        lines = []
        while True:
            line = f.readline()
            lines.append(line)
            if line.startswith(b'DATA'):
                break
    header = b'\n'.join(
        (f'POINTS {len(data)}' if line.startswith(b'POINTS ') else
         f'WIDTH {len(data)}' if line.startswith(b'WIDTH ') else
         line.decode('ascii').rstrip('\n')).encode('ascii')
        for line in b''.join(lines).splitlines()) + b'\n'
    write_pcd(out / 'corrected_original_color.pcd', header, data)
    (out / 'scan_corrections.json').write_text(json.dumps(scan_rows, indent=2) + '\n')
    summary = {
        'schema': 'dense_visual_forward_pose_diagnostic_v1',
        'run': str(run), 'out': str(out),
        'scan_range_exclusive': [args.start_scan, args.end_scan],
        'scans': len(scan_rows), 'points': len(data),
        'identity': bool(args.identity),
        'rgba_preserved_byte_for_byte': True,
        'point_order_preserved': True,
        'voxel_downsample': False, 'spatial_dedup': False,
        'counts': counts,
        'max_visual_before_after_translation_m': max_dp,
        'max_visual_before_after_rotation_deg': max_dr,
        'formula': 'X_after = R_after R_before^T (X_before_world - t_before) + t_after',
        'scope': 'Offline diagnostic only; not an estimator change or ATE proof.',
    }
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
