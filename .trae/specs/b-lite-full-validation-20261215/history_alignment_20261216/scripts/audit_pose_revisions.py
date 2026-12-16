#!/usr/bin/env python3
"""Audit recorded LIO/visual pose revisions for one run (read-only)."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from track_history import PoseLookup


def pct(values):
    if not values:
        return None
    return np.percentile(np.asarray(values, float), [0, 50, 90, 95, 99, 100]).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    run = Path(args.run)
    pose = PoseLookup(run / 'lio.tum')
    scans = list(csv.DictReader((run / 'body_scans.csv').open()))
    frames = {int(r['frame']): r for r in csv.DictReader((run / 'runtime_frames.csv').open())}
    by_stamp = {float(r['stamp']): r for r in frames.values()}

    tum_dp, tum_dr = [], []
    visual_dp, visual_dr = [], []
    lio_corr_dp, lio_corr_dr = [], []
    matched_visual = 0
    missing_visual = 0
    applied = 0
    accepted = 0
    rows_out = []
    for i, s in enumerate(scans):
        stamp = float(s['stamp'])
        R = np.asarray([float(x) for x in s['old_host_R_colmajor'].split(';')]).reshape(3, 3, order='F')
        t = np.asarray([float(x) for x in s['old_host_p'].split(';')])
        Rt, tt = pose.at(stamp)
        tum_dp.append(float(np.linalg.norm(tt - t)))
        tum_dr.append(float(Rotation.from_matrix(Rt @ R.T).magnitude() * 180 / np.pi))
        fr = by_stamp.get(stamp)
        rec = {'scan': i, 'stamp': stamp}
        if fr is not None:
            frame = int(fr['frame'])
            applied += int(fr['applied'] == '1')
            accepted += int(fr['accepted'] == '1')
            rec.update(frame=frame, applied=int(fr['applied']), accepted=int(fr['accepted']),
                       reason=fr['reason'], source_stamp=float(fr['source_stamp'] or 0))
            f = run / 'visual_audit' / f'f{frame}_states.csv'
            states = {}
            if f.exists():
                with f.open() as fh:
                    for row in csv.reader(fh):
                        if len(row) >= 2 and row[0] in ('before', 'after', 'pred', 'predicted'):
                            states[row[0]] = np.array([float(x) for x in row[1].split(';')])
            if 'before' in states and 'after' in states:
                x0, x1 = states['before'], states['after']
                R0 = Rotation.from_rotvec(x0[:3]).as_matrix()
                R1 = Rotation.from_rotvec(x1[:3]).as_matrix()
                dp = float(np.linalg.norm(x1[3:6] - x0[3:6]))
                dr = float(Rotation.from_matrix(R1 @ R0.T).magnitude() * 180 / np.pi)
                visual_dp.append(dp)
                visual_dr.append(dr)
                rec.update(visual_dp=dp, visual_dr_deg=dr)
                matched_visual += 1
            elif fr['applied'] == '1':
                missing_visual += 1
            for key in ('pred', 'predicted'):
                if key in states and 'before' in states:
                    xp, x0 = states[key], states['before']
                    Rp = Rotation.from_rotvec(xp[:3]).as_matrix()
                    R0 = Rotation.from_rotvec(x0[:3]).as_matrix()
                    lio_corr_dp.append(float(np.linalg.norm(x0[3:6] - xp[3:6])))
                    lio_corr_dr.append(float(Rotation.from_matrix(R0 @ Rp.T).magnitude() * 180 / np.pi))
        rows_out.append(rec)

    result = {
        'schema': 'pose_revision_audit_v1',
        'run': str(run),
        'scans': len(scans),
        'runtime_applied': applied,
        'runtime_accepted': accepted,
        'visual_before_after_matched': matched_visual,
        'applied_missing_visual_audit': missing_visual,
        'old_host_vs_same_stamp_tum_translation_m': pct(tum_dp),
        'old_host_vs_same_stamp_tum_rotation_deg': pct(tum_dr),
        'visual_before_after_translation_m': pct(visual_dp),
        'visual_before_after_rotation_deg': pct(visual_dr),
        'lio_pred_to_before_translation_m': pct(lio_corr_dp),
        'lio_pred_to_before_rotation_deg': pct(lio_corr_dr),
        'note': ('old_host is the T_corrected passed to dense output. If it equals '
                 'same-stamp TUM, TUM is post-visual; PCD world must be interpreted '
                 'through the dense delta formula, not assumed to equal TUM pose.'),
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        raise FileExistsError(out)
    out.write_text(json.dumps(result, indent=2) + '\n')
    detail = out.with_name(out.stem + '_frames.csv')
    with detail.open('w', newline='') as fh:
        keys = sorted({k for r in rows_out for k in r})
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows_out)
    print(json.dumps(result, indent=2))
    print('wrote', out, 'and', detail)


if __name__ == '__main__':
    main()
