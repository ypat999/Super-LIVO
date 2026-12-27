#!/usr/bin/env python3
"""Merge already-world XYZRGB PCD shards/files without sampling or dedup."""
import argparse
import json
import struct
from pathlib import Path
import numpy as np


def read_pcd(path):
    with open(path, "rb") as f:
        header = {}
        lines = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError("short header " + str(path))
            text = line.decode("ascii", errors="strict").strip()
            lines.append(text)
            if text.startswith("DATA"):
                header["DATA"] = text.split()[1]
                break
            if text and not text.startswith("#"):
                parts = text.split()
                header[parts[0]] = parts[1:]
        if header["DATA"] != "binary":
            raise ValueError("only binary PCD supported: %s %s" % (path, header["DATA"]))
        fields = header["FIELDS"]
        sizes = [int(x) for x in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(x) for x in header["COUNT"]]
        n = int(header["POINTS"][0])
        if fields[:4] != ["x", "y", "z", "rgb"] or sizes[:4] != [4] * 4:
            raise ValueError("unexpected fields %s sizes %s" % (fields, sizes))
        stride = sum(s * c for s, c in zip(sizes, counts))
        payload = f.read(stride * n)
        if len(payload) != stride * n:
            raise ValueError("short payload %s" % path)
        dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        if stride != 16:
            raise ValueError("unexpected stride %d" % stride)
        a = np.frombuffer(payload, dtype=dt, count=n)
        xyz = np.stack([a["x"], a["y"], a["z"]], axis=1)
        packed = a["rgb"]
        # PCL stores RGB float bits; interpreting those bits as uint32 gives 0x00RRGGBB.
        r = (packed >> 16) & 255
        g = (packed >> 8) & 255
        b = packed & 255
        return xyz, np.stack([r, g, b], axis=1), header


def write_pcd(path, xyz, rgb):
    n = len(xyz)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z rgb\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F U\n"
        "COUNT 1 1 1 1\n"
        "WIDTH %d\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS %d\n"
        "DATA binary\n" % (n, n)
    ).encode("ascii")
    packed = (rgb[:, 0].astype(np.uint32) << 16) | (rgb[:, 1].astype(np.uint32) << 8) | rgb[:, 2].astype(np.uint32)
    dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    out = np.empty(n, dtype=dt)
    out["x"] = xyz[:, 0]
    out["y"] = xyz[:, 1]
    out["z"] = xyz[:, 2]
    out["rgb"] = packed
    with open(path, "wb") as f:
        f.write(header)
        f.write(out.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("inputs", nargs="+")
    args = ap.parse_args()
    xyzs, rgbs, report = [], [], []
    for name in args.inputs:
        p = Path(name)
        files = sorted(p.glob("*.pcd")) if p.is_dir() else [p]
        for f in files:
            xyz, rgb, _ = read_pcd(f)
            finite = np.isfinite(xyz).all(axis=1)
            if not finite.all():
                raise ValueError("nonfinite XYZ in %s: %d" % (f, (~finite).sum()))
            xyzs.append(xyz)
            rgbs.append(rgb)
            report.append({"file": str(f), "points": len(xyz),
                           "gray_128": int(np.all(rgb == 128, axis=1).sum()),
                           "black": int(np.all(rgb == 0, axis=1).sum())})
    xyz = np.concatenate(xyzs)
    rgb = np.concatenate(rgbs)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    write_pcd(args.out, xyz, rgb)
    summary = {"out": args.out, "points": len(xyz),
               "gray_128": int(np.all(rgb == 128, axis=1).sum()),
               "black": int(np.all(rgb == 0, axis=1).sum()),
               "non_gray": int((~np.all(rgb == 128, axis=1)).sum()),
               "files": report, "sampling": "none", "dedup": "none"}
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
