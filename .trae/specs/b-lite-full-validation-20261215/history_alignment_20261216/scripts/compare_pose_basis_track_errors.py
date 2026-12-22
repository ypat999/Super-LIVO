#!/usr/bin/env python3
"""Compare initial KLT reprojection errors under two pose trajectories."""
import argparse
import json
from pathlib import Path

import numpy as np

from optimize_history import project
from track_history import PoseLookup


def pct(x):
    return np.percentile(x, [50, 75, 90, 95, 99]).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tracks', required=True)
    ap.add_argument('--tum', required=True)
    ap.add_argument('--imu', required=True)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    data = json.loads(Path(args.tracks).read_text())
    K = np.asarray(data['camera_K'])
    image_stamp = {int(r['image']): float(r['stamp']) for r in data['images']}
    poses = {'tum': PoseLookup(args.tum), 'imu': PoseLookup(args.imu)}
    errors = {k: [] for k in poses}
    per_image = {k: {} for k in poses}
    compared_obs = 0
    for tr in data['tracks']:
        if not np.isfinite(tr['p_w']).all():
            continue
        p_w = np.asarray(tr['p_w'])
        for im, u, v in tr['obs']:
            st = image_stamp[int(im)]
            if st < poses['imu'].ts[0] or st > poses['imu'].ts[-1]:
                continue
            compared_obs += 1
            for name, pose in poses.items():
                R, t = pose.at(st)
                uv, _ = project(R, t, p_w, K)
                if uv is None:
                    continue
                e = float(np.linalg.norm(uv-[u, v]))
                errors[name].append(e)
                per_image[name].setdefault(int(im), []).append(e)
    result = {
        'schema': 'pose_basis_track_error_comparison_v1',
        'tracks': len(data['tracks']), 'observations_in_imu_window': compared_obs,
        'errors_px_percentiles_p50_p75_p90_p95_p99': {
            k: pct(v) if v else None for k, v in errors.items()},
        'error_median_ratio_imu_over_tum': (
            float(np.median(errors['imu'])/np.median(errors['tum']))
            if errors['imu'] and errors['tum'] else None),
        'per_image_median_error_ratio_imu_over_tum': {},
        'note': 'No optimization. Fixed recorded landmarks and KLT observations. '
                'IMU high-rate odom is a candidate predicted basis, not proven '
                'identical to the scan propagation snapshot.'
    }
    ratios = []
    for im, ee in per_image['imu'].items():
        et = per_image['tum'].get(im, [])
        if len(ee) >= 10 and len(et) >= 10 and np.median(et) > 0:
            ratio = float(np.median(ee)/np.median(et))
            result['per_image_median_error_ratio_imu_over_tum'][str(im)] = ratio
            ratios.append(ratio)
    result['per_image_ratio_percentiles'] = pct(ratios) if ratios else None
    out = Path(args.out)
    if out.exists():
        raise FileExistsError(out)
    out.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
