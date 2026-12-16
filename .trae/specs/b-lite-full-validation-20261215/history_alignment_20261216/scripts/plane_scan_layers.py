#!/usr/bin/env python3
"""Per-scan and cross-scan plane-layer attribution for a cached dense cloud.

All statistics are computed on the full input points inside the ROI.  Grid
cells are evaluation bins only; the PCD is never filtered, voxelized or rewritten.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from apply_pose_corrections import read_pcd


def pct(x, qs=(0, 10, 50, 90, 95, 99, 100)):
    if len(x) == 0:
        return None
    return np.percentile(np.asarray(x, float), qs).tolist()


def fit_plane_iterative(q, center_hint, normal_hint, iterations=8):
    c = np.asarray(center_hint, float)
    n = np.asarray(normal_hint, float)
    n /= np.linalg.norm(n)
    mask = np.all(np.abs(q - c) < np.asarray([0.6, 5.5, 1.7]), axis=1)
    for _ in range(iterations):
        qq = q[mask]
        if len(qq) < 100:
            raise RuntimeError('too few plane candidates')
        c = np.median(qq, axis=0)
        _, _, vt = np.linalg.svd(qq - c, full_matrices=False)
        n = vt[2]
        n /= np.linalg.norm(n)
        # Keep the hint orientation.
        if n @ np.asarray(normal_hint) < 0:
            n = -n
        dn = (q - c) @ n
        du = q @ np.array([n[1], -n[0], 0.0])
        mask = (np.abs(dn) < 0.05) & (q[:, 0] > 4.2) & (q[:, 0] < 6.0) & \
               (q[:, 1] > -10.0) & (q[:, 1] < 2.0) & \
               (q[:, 2] > -0.3) & (q[:, 2] < 3.0)
    return c, n, mask


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--pcd', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--cell-size', type=float, default=0.10)
    args = ap.parse_args()
    run, out = Path(args.run), Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    scans = list(csv.DictReader((run / 'body_scans.csv').open()))
    _, d = read_pcd(args.pcd)
    xyz = np.stack([d['x'], d['y'], d['z']], axis=1).astype(np.float64)
    rgba = np.ascontiguousarray(d['rgba'], '<u4').view(np.uint8).reshape(-1, 4)
    alpha = rgba[:, 3]
    offsets = np.cumsum([0] + [int(s['n_points']) for s in scans])
    if offsets[-1] != len(xyz):
        raise RuntimeError(f'offset/pcd mismatch {offsets[-1]} vs {len(xyz)}')

    # Broad Bright screen/wall region from the existing full-map preview.
    initial = np.array([5.05, -3.8, 1.35])
    normal_hint = np.array([1.0, 0.15, 0.0])
    q0 = xyz[(np.abs(xyz - initial) < np.array([0.6, 5.5, 1.7])).all(axis=1)]
    c, n, fit_mask = fit_plane_iterative(q0, initial, normal_hint)
    u = np.array([n[1], -n[0], 0.0])
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    if v[2] < 0:
        v = -v
    du_all = (xyz - c) @ u
    dv_all = (xyz - c) @ v
    dn_all = (xyz - c) @ n

    # Evaluate only the large screen slab, excluding borders by in-plane range.
    # These bounds are deliberately broad; cell-level stats avoid interpreting
    # sign letters or nearby objects as a single physical plane.
    area = (np.abs(du_all) < 4.1) & (np.abs(dv_all) < 1.05) & (alpha == 255)
    # Do not hide secondary layers by applying a tight depth cutoff to the
    # global distribution.  The central ROI is used only for cell statistics.
    dn_area = dn_all[area]
    depth_hist, depth_edges = np.histogram(
        dn_area, bins=np.arange(-1.0, 1.0001, 0.01))
    top_bins = np.argsort(depth_hist)[-20:][::-1]
    depth_distribution = {
        'area_points_all_depths': int(area.sum()),
        'dn_percentiles_m': pct(dn_area, (0, 1, 5, 10, 25, 50, 75, 90, 95, 99, 100)),
        'outside_abs_dn_15cm_fraction': float(np.mean(np.abs(dn_area) > 0.15)),
        'outside_abs_dn_30cm_fraction': float(np.mean(np.abs(dn_area) > 0.30)),
        'outside_abs_dn_50cm_fraction': float(np.mean(np.abs(dn_area) > 0.50)),
        'top_1cm_bins': [
            {'dn_center_m': float((depth_edges[k] + depth_edges[k+1]) / 2),
             'count': int(depth_hist[k])}
            for k in top_bins],
        'histogram_range_m': [-1.0, 1.0],
        'histogram_bin_m': 0.01,
        'histogram_counts': depth_hist.tolist(),
    }
    roi = area & (np.abs(dn_all) < 0.15)
    rows = []
    # cell -> list of (scan, median dn, n points)
    cell_obs = {}
    within_scan_cell_stds = []
    for i, s in enumerate(scans):
        a, b = offsets[i], offsets[i + 1]
        ids = np.flatnonzero(roi[a:b]) + a
        if len(ids) < 50:
            continue
        dn = dn_all[ids]
        du = du_all[ids]
        dv = dv_all[ids]
        row = {
            'scan': i, 'stamp': float(s['stamp']), 'points': int(len(ids)),
            'dn_median': float(np.median(dn)), 'dn_mean': float(np.mean(dn)),
            'dn_std': float(np.std(dn)),
            'dn_p10_p90': [float(x) for x in np.percentile(dn, [10, 90])],
        }
        rows.append(row)
        iu = np.floor((du + 4.1) / args.cell_size).astype(int)
        iv = np.floor((dv + 1.05) / args.cell_size).astype(int)
        keys = iu * 10000 + iv
        for key in np.unique(keys):
            sel = keys == key
            if sel.sum() < 3:
                continue
            vals = dn[sel]
            within_scan_cell_stds.append(float(np.std(vals)))
            cell_obs.setdefault(int(key), []).append(
                (i, float(np.median(vals)), int(len(vals))))

    cross_scan_cell_stds = []
    cross_scan_cell_ranges = []
    cross_scan_cell_counts = []
    for obs in cell_obs.values():
        med = np.asarray([x[1] for x in obs])
        if len(obs) >= 5:
            cross_scan_cell_stds.append(float(np.std(med)))
            cross_scan_cell_ranges.append(float(np.percentile(med, 90) -
                                                 np.percentile(med, 10)))
            cross_scan_cell_counts.append(len(obs))

    medians = np.asarray([r['dn_median'] for r in rows])
    stamps = np.asarray([r['stamp'] for r in rows])
    result = {
        'schema': 'plane_scan_layers_v1',
        'run': str(run), 'pcd': str(args.pcd),
        'pcd_points': len(xyz), 'scans': len(scans),
        'plane_center': c.tolist(), 'plane_normal': n.tolist(),
        'u': u.tolist(), 'v': v.tolist(),
        'roi_colored_points': int(roi.sum()),
        'full_area_depth_distribution': depth_distribution,
        'frames_with_50_roi_points': len(rows),
        'frame_dn_std_p50_p90': pct([r['dn_std'] for r in rows], (50, 90)),
        'frame_dn_median_std_over_time_m': float(np.std(medians)) if len(medians) else None,
        'frame_dn_median_range_m': [float(medians.min()), float(medians.max())] if len(medians) else None,
        'within_scan_10cm_cell_std_m_p50_p90': pct(within_scan_cell_stds, (50, 90)),
        'cross_scan_cell_std_m_p50_p90': pct(cross_scan_cell_stds, (50, 90)),
        'cross_scan_cell_p10_p90_range_m_p50_p90': pct(cross_scan_cell_ranges, (50, 90)),
        'cross_scan_cells': len(cross_scan_cell_stds),
        'cross_scan_observations_per_cell_p50_p90': pct(cross_scan_cell_counts, (50, 90)),
        'cell_size_m_for_evaluation_only': args.cell_size,
        'no_pcd_voxelization_or_filter_output': True,
        'note': ('Within-scan cell spread includes raw LiDAR ranging/deskew/local '
                 'surface shape; cross-scan median variation adds pose/history error. '
                 'Neither alone is absolute ATE or ground-truth wall accuracy.'),
    }
    (out / 'metrics.json').write_text(json.dumps(result, indent=2) + '\n')
    with (out / 'frame_stats.csv').open('w', newline='') as fh:
        if rows:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
