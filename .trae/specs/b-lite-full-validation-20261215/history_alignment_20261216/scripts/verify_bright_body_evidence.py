#!/usr/bin/env python3
"""Verify Bright body-evidence replay against the full-color PCD (read-only)."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from apply_pose_corrections import read_pcd


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(8 << 20), b''):
            h.update(block)
    return h.hexdigest()


def main():
    base = Path('/mnt/c/Users/ypat/bma_workspaces/b_lite_full_validation_20261215')
    body = base / 'history_patch_20261216/bright_body_evidence_v1/bright_photo_body_r1'
    color = base / 'color_full_20261216/bright_photo_color_full_r1'
    out = base / 'history_patch_20261216/bright_body_evidence_v1/equivalence.json'
    if out.exists():
        raise FileExistsError(out)

    tum_equal = (body / 'lio.tum').read_bytes() == (color / 'lio.tum').read_bytes()
    _, a = read_pcd(body / 'lio_dense_world.pcd')
    _, b = read_pcd(color / 'lio_dense_world.pcd')
    count_equal = len(a) == len(b)
    xyz_equal = count_equal and all(np.array_equal(a[k], b[k]) for k in ('x', 'y', 'z'))
    rgba_equal = count_equal and np.array_equal(a['rgba'], b['rgba'])
    scans = list(csv.DictReader((body / 'body_scans.csv').open()))
    offsets = np.cumsum([0] + [int(s['n_points']) for s in scans])
    cache_ok = offsets[-1] == len(a)
    cache_samples = {}
    for i in sorted({0, 1, len(scans)//2, 650, len(scans)-1}):
        if i < 0 or i >= len(scans):
            continue
        s = scans[i]
        cached = np.fromfile(body / s['file'], '<f4').reshape(-1, 3)
        lo, hi = offsets[i], offsets[i+1]
        pcd = np.stack([a['x'][lo:hi], a['y'][lo:hi], a['z'][lo:hi]], 1)
        cache_samples[str(i)] = {
            'points': len(cached),
            'exact_equal': bool(np.array_equal(cached, pcd)),
            'max_abs_diff': float(np.max(np.abs(cached-pcd))) if len(cached) else None,
        }
    rec = json.loads((body / 'recording_complete.json').read_text())
    result = {
        'schema': 'bright_body_evidence_equivalence_v1',
        'body_run': str(body), 'reference_color_run': str(color),
        'tum_byte_equal': tum_equal,
        'pcd_counts': [len(a), len(b)], 'pcd_count_equal': count_equal,
        'xyz_exact_equal': xyz_equal, 'rgba_exact_equal': rgba_equal,
        'body_scans': len(scans), 'body_offsets_match_pcd': bool(cache_ok),
        'cache_samples': cache_samples,
        'recording_complete': rec.get('complete'),
        'dense_points': rec.get('dense_points'),
        'colored_points': rec.get('colored_points'),
        'body_points': rec.get('body_points'),
        'body_xyz_sha256_sample_only': 'not a full dataset hash; samples above',
        'valid_for_scan_level_attribution': bool(
            tum_equal and xyz_equal and rgba_equal and cache_ok and rec.get('complete')),
    }
    out.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
