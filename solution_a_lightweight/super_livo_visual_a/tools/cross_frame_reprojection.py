#!/usr/bin/env python3
"""Fixed-world-point cross-frame reprojection diagnostics.

This is a read-only evaluation tool. It compares observed source-frame RGB
with the target image sampled at projections of the same world points. It can
also apply a fitted/known camera-right rotation to validate pose corrections.
"""

import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

FX, FY, CX, CY = 1293.56944, 1293.3155, 626.91359, 522.799224
TEXT_ROI = (3.5, 6.5, -4.25, -3.35, 1.80, 2.20)


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def load_pcd_xyzrgb(path):
    """Load the x y z rgb float/binary layout used by A/B/FL2."""
    header = {}
    with Path(path).open("rb") as stream:
        for raw in stream:
            line = raw.decode("ascii", "ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if parts[0].upper() == "DATA":
                mode = parts[1].lower()
                break
            header[parts[0].upper()] = parts[1:]
        n = int(header["POINTS"][0])
        if mode != "binary":
            raise ValueError(f"only binary PCD supported here: {path}")
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        data = np.fromfile(stream, dtype=dtype, count=n)
    xyz = np.stack([data["x"], data["y"], data["z"]], 1).astype(np.float64)
    packed = data["rgb"]
    rgb = np.stack([(packed >> 16) & 255, (packed >> 8) & 255, packed & 255], 1)
    return xyz, rgb.astype(np.float64)


def load_pose(path):
    values = [float(v) for v in Path(path).read_text().split()]
    if len(values) != 16 or not np.isfinite(values).all():
        raise ValueError(f"invalid 4x4 pose: {path}")
    return np.asarray(values).reshape(4, 4)


def rotation_rv(rv):
    """Rodrigues vector to matrix without requiring scipy."""
    theta = float(np.linalg.norm(rv))
    if theta < 1e-12:
        return np.eye(3)
    axis = np.asarray(rv) / theta
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(theta) * k + (1 - np.cos(theta)) * (k @ k)


def project(xyz, T_wc, rot_right=None):
    T = T_wc.copy()
    if rot_right is not None:
        T[:3, :3] = T[:3, :3] @ rotation_rv(rot_right)
    T_cw = np.linalg.inv(T)
    pc = xyz @ T_cw[:3, :3].T + T_cw[:3, 3]
    valid = pc[:, 2] > 0.2
    uv = np.full((len(xyz), 2), np.nan)
    uv[valid, 0] = FX * pc[valid, 0] / pc[valid, 2] + CX
    uv[valid, 1] = FY * pc[valid, 1] / pc[valid, 2] + CY
    return uv, valid, pc


def sample_bgr(image, uv):
    h, w = image.shape[:2]
    u, v = uv[:, 0], uv[:, 1]
    u0 = np.floor(u).astype(int)
    v0 = np.floor(v).astype(int)
    valid = ((u0 >= 0) & (u0 < w - 1) & (v0 >= 0) & (v0 < h - 1) &
             np.isfinite(u) & np.isfinite(v))
    ub = np.clip(u0, 0, w - 2)
    vb = np.clip(v0, 0, h - 2)
    a = (u - ub)[:, None]
    b = (v - vb)[:, None]
    c00 = image[vb, ub].astype(np.float64)
    c10 = image[vb, ub + 1].astype(np.float64)
    c01 = image[vb + 1, ub].astype(np.float64)
    c11 = image[vb + 1, ub + 1].astype(np.float64)
    bgr = ((1 - a) * (1 - b) * c00 + a * (1 - b) * c10 +
           (1 - a) * b * c01 + a * b * c11)
    return bgr[:, ::-1], valid


def stats(values):
    values = np.asarray(values)
    if not len(values):
        return {"n": 0, "median": None, "p90": None, "mean": None}
    return {"n": int(len(values)), "median": float(np.median(values)),
            "p90": float(np.percentile(values, 90)), "mean": float(values.mean())}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", default="218,224", help="inclusive source frame range")
    parser.add_argument("--pcd-dir", required=True)
    parser.add_argument("--image-dir", required=True)
    parser.add_argument("--pose-dir", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--rotations-json", help="optional fit_rotation_errors.json for ideal per-pair rotations")
    args = parser.parse_args()

    lo, hi = [int(v) for v in args.frames.split(",")]
    rotations = {}
    if args.rotations_json:
        raw = json.loads(Path(args.rotations_json).read_text())
        rotations = {key: np.asarray(value["rot_camera_right_rad"], dtype=float)
                     for key, value in raw.items() if "rot_camera_right_rad" in value}
    report = {"schema_version": 1, "parameters": {"fx": FX, "fy": FY, "cx": CX, "cy": CY,
                                                   "roi": TEXT_ROI, "frames": [lo, hi]},
              "pairs": {}, "inputs": []}
    aggregate = {"same": [], "next_base": [], "next_ideal_rot": []}
    for src in range(lo, hi + 1):
        pcd = Path(args.pcd_dir) / f"colored_{src:05d}.pcd"
        if not pcd.exists():
            continue
        xyz, src_rgb = load_pcd_xyzrgb(pcd)
        x, y, z = xyz.T
        roi = ((x > TEXT_ROI[0]) & (x < TEXT_ROI[1]) &
               (y >= TEXT_ROI[2]) & (y <= TEXT_ROI[3]) &
               (z >= TEXT_ROI[4]) & (z <= TEXT_ROI[5]))
        xyz, src_rgb = xyz[roi], src_rgb[roi]
        report["inputs"].append({"frame": src, "pcd": str(pcd.resolve()), "sha256": sha256(pcd),
                                 "roi_points": int(roi.sum())})
        for dst in (src, src + 1):
            pose_path = Path(args.pose_dir) / f"frame_{dst}_T_wc.txt"
            image_path = Path(args.image_dir) / f"frame_{dst}_image.png"
            if not pose_path.exists() or not image_path.exists():
                continue
            T_wc = load_pose(pose_path)
            image = cv2.imread(str(image_path))
            for mode, rv in (("base", None), ("ideal_rot", rotations.get(f"{src}->{dst}"))):
                if dst == src and mode == "ideal_rot":
                    continue
                uv, geometric_valid, _ = project(xyz, T_wc, rv)
                dst_rgb, image_valid = sample_bgr(image, uv)
                valid = geometric_valid & image_valid
                if not valid.any():
                    continue
                green_diff = np.abs(src_rgb[valid, 1] - dst_rgb[valid, 1])
                rgb_mae = np.abs(src_rgb[valid] - dst_rgb[valid]).mean()
                result = {"correspondences": int(valid.sum()), "source_roi_points": int(len(xyz)),
                          "green_abs_error": stats(green_diff), "rgb_mae": float(rgb_mae),
                          "rotation_applied": rv.tolist() if rv is not None else None,
                          "pose_sha256": sha256(pose_path), "image_sha256": sha256(image_path)}
                report["pairs"][f"{src}->{dst}:{mode}"] = result
                if dst == src:
                    aggregate["same"].extend(green_diff.tolist())
                elif mode == "base":
                    aggregate["next_base"].extend(green_diff.tolist())
                else:
                    aggregate["next_ideal_rot"].extend(green_diff.tolist())
    report["aggregate_green_abs_error"] = {key: stats(values) for key, values in aggregate.items()}
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps(report["aggregate_green_abs_error"], indent=2))


if __name__ == "__main__":
    main()
