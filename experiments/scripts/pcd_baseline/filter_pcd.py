#!/usr/bin/env python3
"""PCD color filter / shard merger / stats for the baseline runs.

No voxel downsampling, no spatial dedup, no reordering: points are kept in the
exact input order. Only uncolored placeholders (alpha byte == 0) and non-finite
points are dropped.

Modes:
  a   : pass-through (A already emits colored-only points; alpha byte is forced
        to 255 on output, no point is dropped for color reasons)
  b   : drop alpha == 0 points (B PointXYZRGBA: alpha 255 colored / 0 uncolored)
  fl2 : drop alpha == 0 points (FL2 PointXYZRGB with keep_uncolored_points=false)

Usage:
  filter_pcd.py --mode b --out OUT.pcd --stats STATS.json [--merge] IN1 [IN2 ...]
"""
import argparse
import json
import os
import sys

import numpy as np

TYPE_MAP = {"F": "f", "U": "u", "I": "i"}


def read_header(path):
    with open(path, "rb") as f:
        raw = f.read(4096)
    idx = raw.find(b"DATA ")
    if idx < 0:
        raise RuntimeError("no DATA line in %s" % path)
    end = raw.find(b"\n", idx)
    if end < 0:
        end = len(raw)
    header_bytes = raw[: end + 1]
    data_offset = len(header_bytes)
    lines = header_bytes.decode("ascii", errors="replace").splitlines()
    hdr = {"FIELDS": [], "TYPE": [], "SIZE": [], "COUNT": []}
    data_kind = None
    for line in lines:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        key = parts[0].upper()
        if key == "DATA":
            data_kind = parts[1].lower() if len(parts) > 1 else None
        elif key in ("FIELDS", "TYPE", "SIZE", "COUNT"):
            hdr[key] = parts[1:]
        elif key in ("VERSION", "WIDTH", "HEIGHT", "VIEWPOINT", "POINTS"):
            hdr[key] = parts[1] if len(parts) > 1 else None
    if data_kind not in ("binary", "ascii"):
        raise RuntimeError("unsupported DATA kind %r in %s" % (data_kind, path))
    if not hdr["FIELDS"]:
        raise RuntimeError("no FIELDS in %s" % path)
    n = len(hdr["FIELDS"])
    if not hdr["TYPE"]:
        hdr["TYPE"] = ["F"] * n
    if not hdr["SIZE"]:
        hdr["SIZE"] = ["4"] * n
    if not hdr["COUNT"]:
        hdr["COUNT"] = ["1"] * n
    return hdr, data_kind, data_offset


def build_dtype(hdr):
    fields = []
    for name, t, s, c in zip(hdr["FIELDS"], hdr["TYPE"], hdr["SIZE"], hdr["COUNT"]):
        c = int(c)
        dt = np.dtype("<%s%s" % (TYPE_MAP[t.upper()], s))
        fields.append((name, dt) if c == 1 else (name, dt, (c,)))
    return np.dtype(fields)


def load_cloud(path):
    hdr, data_kind, offset = read_header(path)
    dtype = build_dtype(hdr)
    if data_kind == "binary":
        with open(path, "rb") as f:
            f.seek(offset)
            arr = np.frombuffer(f.read(), dtype=dtype)
        npoints = int(hdr["POINTS"]) if hdr.get("POINTS") else len(arr)
        arr = arr[:npoints]
    else:
        arr = np.loadtxt(path, dtype=dtype, skiprows=11, ndmin=1)
    return hdr, arr


def extract_xyz_rgb(hdr, arr):
    names = list(hdr["FIELDS"])
    if not all(k in names for k in ("x", "y", "z")):
        raise RuntimeError("missing x/y/z fields: %s" % names)
    xyz = np.empty((len(arr), 3), dtype=np.float32)
    xyz[:, 0] = arr["x"].astype(np.float32)
    xyz[:, 1] = arr["y"].astype(np.float32)
    xyz[:, 2] = arr["z"].astype(np.float32)
    if "rgba" in names:
        col = arr["rgba"].astype(np.uint32, copy=False)
    elif "rgb" in names:
        c = arr["rgb"]
        if c.dtype.kind == "f":
            col = np.ascontiguousarray(c).view(np.uint32).astype(np.uint32, copy=False)
        else:
            col = c.astype(np.uint32, copy=False)
    elif all(k in names for k in ("r", "g", "b")):
        r = arr["r"].astype(np.uint32)
        g = arr["g"].astype(np.uint32)
        b = arr["b"].astype(np.uint32)
        a = arr["a"].astype(np.uint32) if "a" in names else np.full(len(arr), 255, dtype=np.uint32)
        col = ((a & 0xFF) << 24) | ((r & 0xFF) << 16) | ((g & 0xFF) << 8) | (b & 0xFF)
    else:
        raise RuntimeError("no rgb/rgba/rgb fields in %s" % names)
    return xyz, col


def write_pcd(path, parts):
    """parts: list of (xyz[N,3] float32, col[N] uint32). Streamed, no concat copy."""
    n = int(sum(len(p[0]) for p in parts))
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z rgb\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        "WIDTH %d\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS %d\n"
        "DATA binary\n" % (n, n)
    ).encode("ascii")
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(header)
        for xyz, col in parts:
            m = len(xyz)
            if m == 0:
                continue
            out = np.empty(m, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
            out["x"] = xyz[:, 0]
            out["y"] = xyz[:, 1]
            out["z"] = xyz[:, 2]
            # force alpha byte to 255 on output (PCL colored convention)
            out["rgb"] = (col & 0x00FFFFFF) | np.uint32(0xFF000000)
            f.write(out.tobytes())
    os.replace(tmp, path)
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=["a", "b", "fl2"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--stats", required=True)
    ap.add_argument("--merge", action="store_true")
    ap.add_argument("inputs", nargs="+")
    args = ap.parse_args()

    inputs = sorted(args.inputs) if args.merge else args.inputs
    stats = {
        "mode": args.mode,
        "merged": bool(args.merge),
        "inputs": [],
        "total_in": 0,
        "kept": 0,
        "dropped_uncolored": 0,
        "dropped_nonfinite": 0,
        "alpha0_in": 0,
        "alpha255_in": 0,
        "alpha_other_in": 0,
        "output": args.out,
    }

    xyz_parts = []
    col_parts = []
    for path in inputs:
        hdr, arr = load_cloud(path)
        xyz, col = extract_xyz_rgb(hdr, arr)
        alpha = (col >> 24) & 0xFF
        n = len(arr)
        finite = np.isfinite(xyz).all(axis=1)
        # All three arms mark colored points with alpha==255:
        #   A  : PointXYZRGB, a=255 for sampled points
        #   B  : PointXYZRGBA, 255 valid / 0 no valid color
        #   FL2: PointXYZRGB, 255 sampled / 254 uncolored placeholder
        # Keep only genuinely colored points; no other filtering at all.
        keep = finite & (alpha == 255)
        kept = int(keep.sum())
        stats["inputs"].append({
            "path": path,
            "bytes": os.path.getsize(path),
            "fields": hdr["FIELDS"],
            "points": n,
            "kept": kept,
            "alpha0": int((alpha == 0).sum()),
            "alpha254": int((alpha == 254).sum()),
            "alpha255": int((alpha == 255).sum()),
        })
        stats["total_in"] += n
        stats["kept"] += kept
        stats["dropped_uncolored"] += int((alpha != 255).sum())
        stats["dropped_nonfinite"] += int((~finite).sum())
        stats["alpha0_in"] += int((alpha == 0).sum())
        stats["alpha255_in"] += int((alpha == 255).sum())
        stats["alpha_other_in"] += int(((alpha != 0) & (alpha != 255)).sum())
        if kept > 0:
            xyz_parts.append(xyz[keep])
            col_parts.append(col[keep])

    write_pcd(args.out, list(zip(xyz_parts, col_parts)))
    del xyz_parts, col_parts

    # verify written file
    hdr_o, arr_o = load_cloud(args.out)
    xyz_o, col_o = extract_xyz_rgb(hdr_o, arr_o)
    a_o = (col_o >> 24) & 0xFF
    r_o = (col_o >> 16) & 0xFF
    g_o = (col_o >> 8) & 0xFF
    b_o = col_o & 0xFF
    stats["output_points"] = int(len(arr_o))
    stats["output_fields"] = hdr_o["FIELDS"]
    stats["output_alpha0"] = int((a_o == 0).sum())
    stats["output_alpha255"] = int((a_o == 255).sum())
    stats["output_near_black_rgb_le2"] = int(((r_o <= 2) & (g_o <= 2) & (b_o <= 2)).sum())
    stats["output_exact_black"] = int(((r_o == 0) & (g_o == 0) & (b_o == 0)).sum())
    stats["output_bytes"] = os.path.getsize(args.out)
    if len(xyz_o) > 0:
        stats["bbox_min"] = [float(v) for v in xyz_o.min(axis=0)]
        stats["bbox_max"] = [float(v) for v in xyz_o.max(axis=0)]
    else:
        stats["bbox_min"] = None
        stats["bbox_max"] = None
    stats["output_nonfinite"] = int((~np.isfinite(xyz_o)).sum())
    stats["ok"] = bool(
        stats["output_points"] == stats["kept"]
        and stats["output_points"] > 0
        and stats["output_nonfinite"] == 0
        and stats["output_alpha255"] == stats["output_points"]
    )

    os.makedirs(os.path.dirname(args.stats) or ".", exist_ok=True)
    with open(args.stats, "w") as f:
        json.dump(stats, f, indent=2)

    print(json.dumps({k: stats[k] for k in (
        "mode", "merged", "total_in", "kept", "dropped_uncolored", "dropped_nonfinite",
        "alpha0_in", "alpha_other_in", "output_points", "output_alpha0",
        "output_exact_black", "output_near_black_rgb_le2", "output_bytes", "ok")}, indent=2))
    return 0 if stats["ok"] else 2


if __name__ == "__main__":
    sys.exit(main())
