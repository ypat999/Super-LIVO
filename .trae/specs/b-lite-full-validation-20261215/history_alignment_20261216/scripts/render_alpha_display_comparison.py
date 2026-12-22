#!/usr/bin/env python3
"""Display-only all-points vs alpha255 comparison for a planar ROI.

The source PCD is not modified. No filtered PCD is written. Evaluation and
display subsets never change the delivered full cloud.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from apply_pose_corrections import read_pcd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pcd', required=True)
    ap.add_argument('--metrics', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--title', required=True)
    ap.add_argument('--half-u', type=float, default=4.1)
    ap.add_argument('--half-v', type=float, default=1.05)
    ap.add_argument('--half-dn', type=float, default=0.15)
    ap.add_argument('--width', type=int, default=2200)
    ap.add_argument('--height', type=int, default=700)
    ap.add_argument('--max-points', type=int, default=6000000)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    m = json.loads(Path(args.metrics).read_text())
    c = np.asarray(m['plane_center'])
    n = np.asarray(m['plane_normal'])
    u = np.asarray(m['u'])
    v = np.asarray(m['v'])
    _, d = read_pcd(args.pcd)
    xyz = np.stack([d['x'], d['y'], d['z']], 1).astype(np.float64)
    raw = np.ascontiguousarray(d['rgba'], '<u4').view(np.uint8).reshape(-1, 4)
    # PCL rgba memory order is B,G,R,A.
    bgr = raw[:, :3]
    alpha = raw[:, 3]
    du = (xyz-c) @ u
    dv = (xyz-c) @ v
    dn = (xyz-c) @ n
    mask = (np.abs(du) < args.half_u) & (np.abs(dv) < args.half_v) & \
           (np.abs(dn) < args.half_dn)
    ids = np.flatnonzero(mask)
    if len(ids) > args.max_points:
        ids = ids[np.linspace(0, len(ids)-1, args.max_points).astype(int)]
    du, dv = du[ids], dv[ids]
    lo_u, hi_u = -args.half_u, args.half_u
    lo_v, hi_v = -args.half_v, args.half_v
    px = np.clip((du-lo_u)/(hi_u-lo_u)*(args.width-80)+40, 0, args.width-1).astype(int)
    py = np.clip(args.height-50-(dv-lo_v)/(hi_v-lo_v)*(args.height-90), 0, args.height-1).astype(int)

    panels = []
    for mode in ('all_points_black_alpha0', 'alpha255_display_only'):
        # White background makes alpha0 visible as black in the first panel and
        # absent in the second. Alpha0 source RGB is zero by construction.
        canvas = np.full((args.height, args.width, 3), 255, np.uint8)
        keep = np.ones(len(ids), bool) if mode.startswith('all') else alpha[ids] == 255
        # Stable order: colored points over black uncolored background.
        order = np.argsort(alpha[ids][keep])
        xx, yy, cc = px[keep][order], py[keep][order], bgr[ids][keep][order]
        canvas[yy, xx] = cc
        cv2.putText(canvas, f'{args.title} | {mode} | display-only subset',
                    (30, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (20, 20, 20), 2,
                    cv2.LINE_AA)
        panels.append(canvas)
        cv2.imwrite(str(out/f'{mode}.png'), canvas)
    sheet = np.vstack(panels)
    cv2.imwrite(str(out/'comparison.png'), sheet)
    summary = {
        'source_pcd': args.pcd,
        'roi_points': int(mask.sum()), 'display_points': len(ids),
        'alpha0_in_display': int(np.sum(alpha[ids] == 0)),
        'alpha255_in_display': int(np.sum(alpha[ids] == 255)),
        'pcd_modified': False, 'filtered_pcd_written': False,
        'note': ('In all-points view alpha0 retains stored RGB=0 and appears black. '
                 'Second view only omits alpha0 from the drawing; no points are '
                 'removed from the delivered PCD.')
    }
    (out/'display_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
