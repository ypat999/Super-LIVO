#!/usr/bin/env python3
"""Bidirectional nearest-neighbor comparison of paired PCD maps.

No registration, alignment, ground-truth association, or accuracy ranking.
"""
import argparse
import json
import math
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def load_xyz(path):
    cloud = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(cloud.points, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise RuntimeError(f"invalid XYZ cloud: {path} {xyz.shape}")
    finite = np.isfinite(xyz).all(axis=1)
    if not finite.all():
        print(f"warning: removing {int((~finite).sum())} non-finite points from {path}")
        xyz = xyz[finite]
    if len(xyz) == 0:
        raise RuntimeError(f"empty cloud: {path}")
    return cloud, xyz


def stats(values):
    values = np.asarray(values, dtype=np.float64)
    q = np.percentile(values, [50, 90, 95, 99])
    thresholds = [0.02, 0.05, 0.10, 0.25, 0.50, 1.00]
    return {
        "n": int(values.size),
        "mean_m": float(values.mean()),
        "median_m": float(q[0]),
        "p90_m": float(q[1]),
        "p95_m": float(q[2]),
        "p99_m": float(q[3]),
        "max_m": float(values.max()),
        "rms_m": float(np.sqrt(np.mean(values * values))),
        "fraction_above": {
            str(t): float(np.mean(values > t)) for t in thresholds
        },
    }


def colorize(xyz, distance, vmax):
    # Clamp only display colors; saved numerical statistics use raw distances.
    normalized = np.clip(distance / vmax, 0.0, 1.0)
    colors = plt.get_cmap("turbo")(normalized)[:, :3]
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(xyz)
    cloud.colors = o3d.utility.Vector3dVector(colors)
    return cloud


def save_pcd(path, cloud):
    ok = o3d.io.write_point_cloud(str(path), cloud, write_ascii=False, compressed=False)
    if not ok:
        raise RuntimeError(f"failed to write {path}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-root", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--reference", default="original")
    parser.add_argument("--variants", nargs="+", default=["port_off"])
    parser.add_argument("--voxel-size", type=float, default=0.0,
                        help="optional common voxel downsampling before comparison; 0 disables")
    args = parser.parse_args()

    root = Path(args.run_root)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    ref_path = root / args.reference / "all_downsampled_points.pcd"
    ref_cloud, ref_xyz = load_xyz(ref_path)
    if args.voxel_size > 0:
        ref_cloud = ref_cloud.voxel_down_sample(args.voxel_size)
        ref_xyz = np.asarray(ref_cloud.points, dtype=np.float64)
    shutil.copy2(ref_path, out / "original_map.pcd")

    ref_tree = cKDTree(ref_xyz)
    result = {
        "method": "bidirectional nearest-neighbor Euclidean distance in original world frame; no alignment; not ATE",
        "reference": str(ref_path),
        "voxel_size_before_comparison_m": args.voxel_size,
        "reference_points": int(len(ref_xyz)),
        "reference_bbox_min_m": ref_xyz.min(axis=0).tolist(),
        "reference_bbox_max_m": ref_xyz.max(axis=0).tolist(),
        "pairs": {},
    }

    all_pair_distances = []
    loaded = {}
    for variant in args.variants:
        path = root / variant / "all_downsampled_points.pcd"
        cloud, xyz = load_xyz(path)
        if args.voxel_size > 0:
            cloud = cloud.voxel_down_sample(args.voxel_size)
            xyz = np.asarray(cloud.points, dtype=np.float64)
        loaded[variant] = xyz
        tree = cKDTree(xyz)
        d_v2r, _ = ref_tree.query(xyz, workers=-1)
        d_r2v, _ = tree.query(ref_xyz, workers=-1)
        all_pair_distances.extend([d_v2r, d_r2v])
        result["pairs"][variant] = {
            "variant_source": str(path),
            "variant_points": int(len(xyz)),
            "variant_bbox_min_m": xyz.min(axis=0).tolist(),
            "variant_bbox_max_m": xyz.max(axis=0).tolist(),
            "variant_to_original": stats(d_v2r),
            "original_to_variant": stats(d_r2v),
        }

        shutil.copy2(path, out / f"{variant}_map.pcd")

    # Common display scale across variants, at least 10 cm and at most 1 m.
    p95 = max(float(np.percentile(d, 95)) for d in all_pair_distances)
    vmax = min(1.0, max(0.10, math.ceil(p95 / 0.05) * 0.05))
    result["display_color_scale_m"] = [0.0, vmax]

    for variant, xyz in loaded.items():
        d_v2r, _ = ref_tree.query(xyz, workers=-1)
        d_r2v, _ = cKDTree(xyz).query(ref_xyz, workers=-1)
        save_pcd(out / f"{variant}_to_original_distance.pcd",
                 colorize(xyz, d_v2r, vmax))
        save_pcd(out / f"original_to_{variant}_distance.pcd",
                 colorize(ref_xyz, d_r2v, vmax))

        overlay = o3d.geometry.PointCloud()
        overlay.points = o3d.utility.Vector3dVector(np.vstack([ref_xyz, xyz]))
        red = np.tile(np.array([[0.85, 0.15, 0.15]]), (len(ref_xyz), 1))
        cyan = np.tile(np.array([[0.10, 0.75, 0.85]]), (len(xyz), 1))
        overlay.colors = o3d.utility.Vector3dVector(np.vstack([red, cyan]))
        save_pcd(out / f"{variant}_overlay_original_red_variant_cyan.pcd", overlay)

    (out / "distance_metrics.json").write_text(
        json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")

    variants = args.variants
    fig, axes = plt.subplots(len(variants), 2, figsize=(16, 7.2 * len(variants)),
                             constrained_layout=True)
    if len(variants) == 1:
        axes = np.asarray([axes])
    cmap = plt.get_cmap("turbo")
    for row, variant in enumerate(variants):
        xyz = loaded[variant]
        distance, _ = ref_tree.query(xyz, workers=-1)
        for col, (a, b, xlabel, ylabel, title) in enumerate([
            (0, 1, "x [m]", "y [m]", "top view XY"),
            (0, 2, "x [m]", "z [m]", "side view XZ"),
        ]):
            ax = axes[row, col]
            order = np.argsort(distance)
            sc = ax.scatter(xyz[order, a], xyz[order, b], c=distance[order],
                            s=0.35, cmap=cmap, vmin=0, vmax=vmax,
                            linewidths=0, rasterized=True)
            ax.set_aspect("equal", adjustable="datalim")
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            ax.set_title(f"{variant} -> original, {title}")
            ax.grid(True, alpha=0.2)
            cbar = fig.colorbar(sc, ax=ax, shrink=0.82, pad=0.02)
            cbar.set_label("nearest-neighbor distance [m] (clamped)")
    fig.suptitle("Paired FL2 maps: raw world-frame nearest-neighbor difference; no alignment",
                 fontsize=15)
    fig.savefig(out / "distance_overview.png", dpi=180)
    plt.close(fig)

    print(json.dumps(result, indent=2, allow_nan=False))
    print(f"OUT={out}")


if __name__ == "__main__":
    main()
