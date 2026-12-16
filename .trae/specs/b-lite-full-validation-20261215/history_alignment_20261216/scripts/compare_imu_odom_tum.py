#!/usr/bin/env python3
"""Compare recorded high-rate IMU odom with same-stamp TUM (read-only)."""
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from track_history import PoseLookup


def pct(x):
    return np.percentile(x, [0, 50, 90, 95, 99, 100]).tolist()


def main():
    root = Path(sys.argv[1])
    run = Path(sys.argv[2]) if len(sys.argv) > 2 else root / 'retail_photo_imu_record_r1'
    imu_path = root / 'imu_odom.tum'
    pose = PoseLookup(run / 'lio.tum')
    imu = PoseLookup(imu_path)
    scans = list(csv.DictReader((run / 'body_scans.csv').open())) \
        if (run / 'body_scans.csv').exists() else []
    rows = list(csv.DictReader((run / 'runtime_frames.csv').open()))
    stamps = [float(r['stamp']) for r in rows]
    scan_stamps = [float(s['stamp']) for s in scans] if scans else stamps
    dp, dr, nearest_dt = [], [], []
    for st in scan_stamps:
        if st < imu.ts[0] or st > imu.ts[-1]:
            continue
        i = int(np.argmin(np.abs(imu.ts-st)))
        nearest_dt.append(float(imu.ts[i]-st))
        Ri, ti = imu.at(st)
        Rt, tt = pose.at(st)
        dp.append(float(np.linalg.norm(ti-tt)))
        dr.append(float(Rotation.from_matrix(Rt @ Ri.T).magnitude()*180/np.pi))
    result = {
        'imu_rows': len(imu.ts), 'tum_rows': len(pose.ts),
        'compared_stamps': len(dp),
        'imu_time_min_max': [float(imu.ts[0]), float(imu.ts[-1])] if len(imu.ts) else None,
        'nearest_dt_s_percentiles': pct(nearest_dt) if nearest_dt else None,
        'imu_minus_tum_translation_m_percentiles': pct(dp) if dp else None,
        'imu_minus_tum_rotation_deg_percentiles': pct(dr) if dr else None,
        'note': ('High-rate callback prediction need not equal the scan propagation '
                 'snapshot. Use only after validating timestamp and pose semantics.')
    }
    out = root / 'imu_tum_comparison.json'
    if out.exists():
        raise FileExistsError(out)
    out.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
