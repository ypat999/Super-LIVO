#!/usr/bin/env python3
"""Read-only full-payload audit of the B XYZRGB binary PCD."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd')
    ap.add_argument('--json-out', required=True)
    ap.add_argument('--label', default='')
    args = ap.parse_args()
    p = Path(args.pcd)
    with p.open('rb') as f:
        header_bytes = b''
        while True:
            line = f.readline()
            if not line:
                raise SystemExit('PCD lacks DATA header')
            header_bytes += line
            if line.startswith(b'DATA '):
                break
        payload_offset = f.tell()
    fields = {}
    for line in header_bytes.decode('ascii').splitlines():
        parts = line.split()
        if len(parts) > 1:
            fields[parts[0]] = parts[1:]
    n = int(fields['POINTS'][0])
    if fields.get('FIELDS') != ['x', 'y', 'z', 'rgb']:
        raise SystemExit(f'unexpected fields {fields.get("FIELDS")}')
    if fields.get('DATA') != ['binary']:
        raise SystemExit(f'unexpected data type {fields.get("DATA")}')
    dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    expected_payload = n * dtype.itemsize
    actual_payload = p.stat().st_size - payload_offset
    with p.open('rb') as f:
        f.seek(payload_offset)
        a = np.fromfile(f, dtype=dtype, count=n)
    xyz = np.column_stack([a['x'], a['y'], a['z']])
    packed = a['rgb']
    rgb = np.column_stack([(packed >> 16) & 255, (packed >> 8) & 255, packed & 255])
    finite = np.isfinite(xyz).all(axis=1)
    nonblack = rgb.sum(axis=1) > 0
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b''):
            h.update(chunk)
    result = {
        'label': args.label,
        'path': str(p),
        'bytes': p.stat().st_size,
        'sha256': h.hexdigest(),
        'points_header': n,
        'rows_read': int(len(a)),
        'payload_offset': payload_offset,
        'expected_payload_bytes': expected_payload,
        'actual_payload_bytes': actual_payload,
        'payload_size_match': expected_payload == actual_payload == len(a) * dtype.itemsize,
        'fields': fields.get('FIELDS'),
        'data': fields.get('DATA'),
        'xyz_finite_rows': int(finite.sum()),
        'xyz_nonfinite_rows': int((~finite).sum()),
        'nonblack_rgb_rows': int(nonblack.sum()),
        'nonblack_rgb_fraction': float(nonblack.mean()) if n else None,
        'xyz_min_finite': xyz[finite].min(axis=0).tolist() if finite.any() else None,
        'xyz_max_finite': xyz[finite].max(axis=0).tolist() if finite.any() else None,
        'output_voxel_downsample_or_spatial_dedup_applied_by_audit': False,
        'filter_note': 'Full binary payload read only; no filtering, merging, recoloring or re-export.',
        'accuracy_semantics': 'Integrity/coverage evidence only, not ATE, completeness against GT, color correctness or accuracy ranking.',
    }
    Path(args.json_out).write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
