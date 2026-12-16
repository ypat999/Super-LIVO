#!/usr/bin/env python3
"""Compare ordered XYZ across off/geometry/photo runs without modifying PCD."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from apply_pose_corrections import read_pcd


def xyz(d):
    return np.stack([d['x'], d['y'], d['z']], 1).astype(np.float64)


def pct(x):
    return np.percentile(x, [0, 50, 90, 95, 99, 100]).tolist()


def tum(path):
    rows = []
    for line in Path(path).read_text().splitlines():
        if not line or line.startswith('#'):
            continue
        rows.append([float(v) for v in line.split()])
    a = np.asarray(rows)
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', required=True)
    ap.add_argument('--dataset', choices=['bright', 'retail'], required=True)
    ap.add_argument('--body-run', required=True)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    root = Path(args.root)
    base_name = {'bright': 'bright', 'retail': 'retail'}[args.dataset]
    _, off = read_pcd(root / f'{base_name}_off_r1/lio_dense_world.pcd')
    _, photo = read_pcd(root / f'{base_name}_photo_r1/lio_dense_world.pcd')
    _, geom = read_pcd(root / f'{base_name}_geometry_r1/lio_dense_world.pcd')
    xo, xp, xg = xyz(off), xyz(photo), xyz(geom)
    if not (len(xo) == len(xp) == len(xg)):
        raise RuntimeError(f'counts differ {len(xo)} {len(xp)} {len(xg)}')
    do = np.linalg.norm(xp-xo, axis=1)
    dg = np.linalg.norm(xp-xg, axis=1)
    exact = float(np.mean(do == 0))
    scans = list(csv.DictReader((Path(args.body_run)/'body_scans.csv').open()))
    offsets = np.cumsum([0]+[int(s['n_points']) for s in scans])
    per_scan = []
    if offsets[-1] == len(do):
        for i, (a, b) in enumerate(zip(offsets[:-1], offsets[1:])):
            per_scan.append({
                'scan': i,
                'photo_off_p50_m': float(np.median(do[a:b])),
                'photo_off_p90_m': float(np.percentile(do[a:b], 90)),
                'photo_off_max_m': float(np.max(do[a:b])),
            })
    to, tp, tg = (tum(root/f'{base_name}_{arm}_r1/lio.tum')
                  for arm in ('off', 'photo', 'geometry'))
    pose = {}
    if len(to) == len(tp):
        dp = np.linalg.norm(tp[:, 1:4]-to[:, 1:4], axis=1)
        # quaternion angular difference via dot; sufficient bounded diagnostic.
        qo = to[:, 4:8] / np.linalg.norm(to[:, 4:8], axis=1, keepdims=True)
        qp = tp[:, 4:8] / np.linalg.norm(tp[:, 4:8], axis=1, keepdims=True)
        dot = np.clip(np.abs(np.sum(qo*qp, axis=1)), -1, 1)
        dr = np.degrees(2*np.arccos(dot))
        pose['photo_vs_off_translation_m_p50_p90_max'] = pct(dp)[1:]
        pose['photo_vs_off_rotation_deg_p50_p90_max'] = pct(dr)[1:]
    result = {
        'schema': 'arm_ordered_xyz_comparison_v1',
        'dataset': args.dataset, 'points': len(do),
        'photo_off_exact_fraction': exact,
        'photo_off_point_displacement_m_percentiles': pct(do),
        'photo_geometry_point_displacement_m_percentiles': pct(dg),
        'pose': pose,
        'per_scan_count': len(per_scan),
        'scope': ('Same ordered point stream; direct displacement includes both '
                  'pose and associative trajectory changes. Not ATE.'),
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        raise FileExistsError(out)
    out.write_text(json.dumps(result, indent=2)+'\n')
    if per_scan:
        with out.with_name(out.stem+'_scan.csv').open('w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(per_scan[0]))
            w.writeheader(); w.writerows(per_scan)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
