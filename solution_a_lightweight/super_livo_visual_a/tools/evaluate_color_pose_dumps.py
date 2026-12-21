#!/usr/bin/env python3
"""Evaluate A per-frame color-pose dumps against a later calibrated image.

The dump contains T_wc_lio and T_wc_used for each colored shard. Source RGB is
the color assigned by A. We project the same source world points into the next
available rectified image using either pose and compare green/RGB error.
"""
import argparse
import json
import re
from pathlib import Path

import cv2
import numpy as np

from color_quality_eval import load_pcd

FX, FY, CX, CY = 1293.56944, 1293.3155, 626.91359, 522.799224


def read_dump(path):
    lines = path.read_text().splitlines()
    fields = lines[0].split()
    stamps = [float(fields[1]), float(fields[3])]
    mats = []
    for start in (1, 5):
        mats.append(np.asarray([[float(v) for v in line.split()]
                                for line in lines[start:start + 4]]))
    return stamps, mats[0], mats[1]


def project(xyz, T_wc):
    T = np.linalg.inv(T_wc)
    pc = xyz @ T[:3, :3].T + T[:3, 3]
    ok = pc[:, 2] > 0.2
    uv = np.zeros((len(xyz), 2))
    uv[ok, 0] = FX * pc[ok, 0] / pc[ok, 2] + CX
    uv[ok, 1] = FY * pc[ok, 1] / pc[ok, 2] + CY
    return uv, ok


def sample(image, uv):
    h, w = image.shape[:2]
    u, v = uv[:, 0], uv[:, 1]
    u0, v0 = np.floor(u).astype(int), np.floor(v).astype(int)
    ok = (u0 >= 0) & (u0 < w - 1) & (v0 >= 0) & (v0 < h - 1)
    ub, vb = np.clip(u0, 0, w - 2), np.clip(v0, 0, h - 2)
    a, b = (u - ub)[:, None], (v - vb)[:, None]
    c00 = image[vb, ub].astype(np.float64)
    c10 = image[vb, ub + 1].astype(np.float64)
    c01 = image[vb + 1, ub].astype(np.float64)
    c11 = image[vb + 1, ub + 1].astype(np.float64)
    bgr = (1-a)*(1-b)*c00 + a*(1-b)*c10 + (1-a)*b*c01 + a*b*c11
    return bgr[:, ::-1], ok


def summarize(values):
    a = np.asarray(values)
    if a.size == 0:
        return None
    return {"n": int(len(a)), "median": float(np.median(a)),
            "p90": float(np.percentile(a, 90)), "mean": float(a.mean())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--image-dir", required=True)
    ap.add_argument("--image-index", help="index.json from bag image export; enables timestamp matching")
    ap.add_argument("--forward-frames", type=int, default=1,
                    help="use the N-th later image from timestamp index; 0=same image")
    ap.add_argument("--output", required=True)
    ap.add_argument("--limit", type=int, default=450)
    ap.add_argument("--roi", default="3.5,6.5,-4.25,-3.35,1.8,2.2",
                    help="xmin,xmax,ymin,ymax,zmin,zmax; Bright text ROI by default")
    args = ap.parse_args()
    roi_values = None
    if args.roi.strip().lower() not in ("all", "none"):
        roi_values = [float(v) for v in args.roi.split(",")]
        if len(roi_values) != 6:
            raise ValueError("--roi needs six numbers or all")
        xmin, xmax, ymin, ymax, zmin, zmax = roi_values
    root = Path(args.run_dir)
    image_times = None
    if args.image_index:
        image_times = json.loads(Path(args.image_index).read_text())
        image_times = sorted(image_times, key=lambda item: item["t_img"])
    rows = []
    for dump in sorted((root / "color_poses").glob("color_pose_*.txt"),
                       key=lambda p: int(re.search(r"(\d+)", p.stem).group(1))):
        idx = int(re.search(r"(\d+)", dump.stem).group(1))
        if idx >= args.limit:
            break
        shard = root / "pcd" / f"colored_{idx:05d}.pcd"
        # Existing debug image names correspond to the old B run frame index,
        # not necessarily A shard index. Match by nearest t_img from a manifest
        # only when explicitly provided via image mapping; here evaluate only
        # pairs whose numbered rectified image exists for the same index.
        image_path = Path(args.image_dir) / f"frame_{idx}_image.png"
        if not shard.exists():
            continue
        (t_cloud, t_img), T_lio, T_used = read_dump(dump)
        if image_times is not None:
            import bisect
            times = [item["t_img"] for item in image_times]
            pos = bisect.bisect_left(times, t_img - 0.025)
            target_pos = pos + args.forward_frames
            if pos >= len(image_times) or target_pos >= len(image_times):
                continue
            if abs(times[pos] - t_img) > 0.05:
                continue
            image_path = Path(args.image_dir) / image_times[target_pos]["file"]
        if not image_path.exists():
            continue
        if np.allclose(T_lio, T_used, atol=1e-10, rtol=0):
            continue
        xyz, packed = load_pcd(shard)
        rgb = np.stack([(packed >> 16) & 255, (packed >> 8) & 255, packed & 255], 1)
        x, y, z = xyz.T
        if args.roi.strip().lower() in ("all", "none"):
            roi = np.isfinite(xyz).all(axis=1) & np.any(rgb != 0, axis=1)
        else:
            roi = ((x > xmin) & (x < xmax) & (y >= ymin) & (y <= ymax) &
                   (z >= zmin) & (z <= zmax) & np.any(rgb != 0, axis=1))
        if roi.sum() < 10:
            continue
        if roi.sum() > 4000:
            # Deterministic subsample keeps projection cost bounded.
            step = int(np.ceil(roi.sum() / 4000))
            indices = np.flatnonzero(roi)[::step]
            roi = np.zeros_like(roi)
            roi[indices] = True
        xyz, rgb = xyz[roi], rgb[roi].astype(float)
        image = cv2.imread(str(image_path))
        result = {"index": idx, "t_cloud": t_cloud, "t_img": t_img,
                  "roi_points": int(len(xyz))}
        for name, T in (("lio", T_lio), ("used", T_used)):
            uv, geometric = project(xyz, T)
            target, valid = sample(image, uv)
            valid &= geometric
            if valid.sum() < 5:
                result[name] = {"n": int(valid.sum())}
                continue
            green = np.abs(rgb[valid, 1] - target[valid, 1])
            result[name] = {"n": int(valid.sum()), "green": summarize(green),
                            "rgb_mae": float(np.abs(rgb[valid] - target[valid]).mean()),
                            "uv_median": [float(np.median(uv[valid, 0])),
                                          float(np.median(uv[valid, 1]))]}
        rows.append(result)
    aggregate = {}
    for name in ("lio", "used"):
        aggregate[name] = {
            "green_median_of_frame_medians": summarize(
                [r[name]["green"]["median"] for r in rows if r.get(name, {}).get("green")]),
            "rgb_mae_mean": summarize([r[name]["rgb_mae"] for r in rows
                                       if "rgb_mae" in r.get(name, {})]),
        }
    report = {"run": str(root), "image_dir": str(args.image_dir),
              "matching": "same numeric shard/frame index; only corrected poses",
              "frames": rows, "aggregate": aggregate,
              "warning": "index matching is valid only for a synchronized diagnostic run; otherwise null/no rows"}
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"evaluated_frames": len(rows), "aggregate": aggregate}, indent=2))


if __name__ == "__main__":
    main()
