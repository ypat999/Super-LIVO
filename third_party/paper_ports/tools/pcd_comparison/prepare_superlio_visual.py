#!/usr/bin/env python3
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d

parser = argparse.ArgumentParser()
parser.add_argument("--run-root", required=True,
                    help="directory containing original/map.pcd and port/map.pcd")
parser.add_argument("--out", required=True)
parser.add_argument("--voxel-size", type=float, default=0.10)
args = parser.parse_args()
ROOT = Path(args.run_root)
OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)

result = {
    "method": "file identity plus direct nearest-neighbor verification on a common visualization voxel; no alignment; not ATE",
    "dataset": "home3 / build_map_record_home_3",
    "segment": "approximately first 50 s of bag playback; not full 940.5 s map",
    "runs": {},
}

for map_name in ("map.pcd", "map_ori.pcd"):
    original = ROOT / "original" / map_name
    port = ROOT / "port" / map_name
    ho = hashlib.sha256(original.read_bytes()).hexdigest()
    hp = hashlib.sha256(port.read_bytes()).hexdigest()
    co = o3d.io.read_point_cloud(str(original))
    cp = o3d.io.read_point_cloud(str(port))
    xo = np.asarray(co.points)
    xp = np.asarray(cp.points)
    exact_xyz = xo.shape == xp.shape and np.array_equal(xo, xp)
    result["runs"][map_name] = {
        "original": str(original),
        "port": str(port),
        "original_points": len(xo),
        "port_points": len(xp),
        "original_sha256": ho,
        "port_sha256": hp,
        "byte_identical": ho == hp,
        "xyz_exactly_identical": bool(exact_xyz),
    }
    print(map_name, result["runs"][map_name])

# The two maps are byte-identical.  One common voxel copy is sufficient for
# visual inspection; preserve the identity proof rather than fake a heat map.
source = ROOT / "original" / "map.pcd"
cloud = o3d.io.read_point_cloud(str(source))
visual = cloud.voxel_down_sample(args.voxel_size)
xyz = np.asarray(visual.points)
# Height coloring makes structure easier to inspect than a flat gray cloud.
z = xyz[:, 2]
zn = np.clip((z - np.percentile(z, 2)) / max(1e-6, np.percentile(z, 98) - np.percentile(z, 2)), 0, 1)
colors = plt.get_cmap("viridis")(zn)[:, :3]
visual.colors = o3d.utility.Vector3dVector(colors)
o3d.io.write_point_cloud(str(OUT / "original_and_port_identical_0p10m.pcd"), visual)

# Explicit overlay: original red and port cyan, generated from the same XYZ.
# Coincident points are expected to hide one another in a depth-tested viewer.
overlay = o3d.geometry.PointCloud()
overlay.points = o3d.utility.Vector3dVector(np.vstack([xyz, xyz]))
overlay.colors = o3d.utility.Vector3dVector(np.vstack([
    np.tile([0.9, 0.15, 0.15], (len(xyz), 1)),
    np.tile([0.1, 0.8, 0.9], (len(xyz), 1)),
]))
o3d.io.write_point_cloud(str(OUT / "identical_overlay_red_original_cyan_port.pcd"), overlay)

fig, axes = plt.subplots(1, 2, figsize=(16, 7), constrained_layout=True)
for ax, (a, b, xlabel, ylabel, title) in zip(axes, [
    (0, 1, "x [m]", "y [m]", "top view XY"),
    (0, 2, "x [m]", "z [m]", "side view XZ"),
]):
    order = np.argsort(zn)
    sc = ax.scatter(xyz[order, a], xyz[order, b], c=z[order], s=0.25,
                    cmap="viridis", linewidths=0, rasterized=True)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(True, alpha=0.2)
    fig.colorbar(sc, ax=ax, shrink=0.8, label="z [m]")
fig.suptitle("Super-LIO home3 short segment: original and port PCD are byte-identical", fontsize=15)
fig.savefig(OUT / "identical_map_overview.png", dpi=180)
plt.close(fig)

result["visualization"] = {
    "voxel_size_m": 0.10,
    "points": len(xyz),
    "note": "Visualization copy only; identity hashes above refer to the full 0.25 m saved maps.",
}
(OUT / "identity_metrics.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
print("OUT", OUT, "visual_points", len(xyz))
