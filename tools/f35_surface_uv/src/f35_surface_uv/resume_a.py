"""Recover stage A reporting from already generated MLS/Poisson artifacts.

This does not rerun MLS or Poisson. It audits existing files, completes missing
non-destructive density crops where possible, and computes candidate metrics.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .metrics import distance_percentiles, evaluate_mesh
from .mesh_audit import audit_mesh


def recover_stage_a(config: dict, run_dir: Path, raw_xyz: np.ndarray) -> dict:
    out = run_dir / "01_stageA"
    a1, a2, a3, a4 = [out / x for x in ["A1", "A2_mls", "A3_normals", "A4_poisson"]]
    translation = np.array([4.01736056804657, 0.1688086986541748, -0.4665210247039795])
    raw_centered = raw_xyz - translation
    tree = cKDTree(raw_centered)
    sor = o3d.io.read_point_cloud(str(a1 / "cloud_sor.ply"))
    lo = np.array(config["stage_a"]["a1"]["roi_min_m"])
    hi = np.array(config["stage_a"]["a1"]["roi_max_m"])
    roi_keep = np.all((raw_xyz >= lo) & (raw_xyz <= hi), axis=1)
    record = {
        "status": "RECOVERED_FROM_ARTIFACTS",
        "recovery_note": "Original full A process stopped during d11 crop with manifest RUNNING; MLS and d10/d11 raw artifacts reused.",
        "roi": {"input_points": int(len(raw_xyz)), "kept": int(roi_keep.sum()),
                "removed": int((~roi_keep).sum())},
        "sor": {"points": len(sor.points)},
        "mls_input": {"voxel_m": 0.010, "points": 582690},
        "mls": {}, "poisson": {},
    }
    for radius_dir in sorted(a2.glob("r*")):
        label = radius_dir.name
        candidates = list(radius_dir.glob("cloud_mls_*_color.ply"))
        if not candidates:
            record["mls"][label] = {
                "status": "TIMEOUT_OR_NO_OUTPUT",
                "note": "No cloud_mls_*_color.ply after the bounded MLS attempt; input.ply retained.",
            }
            continue
        cloud = o3d.io.read_point_cloud(str(candidates[0]))
        points = np.asarray(cloud.points)
        dist, _ = tree.query(points - translation, k=1, workers=4)
        record["mls"][label] = {
            "status": "COMPLETED", "points": len(points),
            "mls_to_raw_nearest": distance_percentiles(dist),
            "output": str(candidates[0]),
        }

    for depth in config["stage_a"]["a4"]["depths"]:
        label = f"d{depth}"
        work = a4 / label
        raw_path = work / f"mesh_poisson_{label}_raw.ply"
        density_path = work / "poisson_density.npz"
        if not raw_path.is_file() or not density_path.is_file():
            record["poisson"][label] = {"status": "NOT_RUN_OR_INTERRUPTED_BEFORE_RAW_OUTPUT"}
            continue
        density = np.load(density_path)["density"]
        qs = np.quantile(density, [.01, .02, .03])
        raw_audit = audit_mesh(raw_path, include_components=False)
        mesh = None
        crop_records = {}
        for q, threshold in zip([.01, .02, .03], qs):
            cp = work / f"mesh_poisson_{label}_crop{int(q*100)}pct.ply"
            if not cp.is_file():
                if mesh is None:
                    mesh = o3d.io.read_triangle_mesh(str(raw_path))
                cropped = o3d.geometry.TriangleMesh(mesh)
                before_v = len(cropped.vertices)
                # density belongs to the raw mesh vertex order; only use before any cleanup.
                cropped.remove_vertices_by_mask(density < threshold)
                cropped.remove_degenerate_triangles()
                cropped.remove_duplicated_triangles()
                cropped.remove_unreferenced_vertices()
                o3d.io.write_triangle_mesh(str(cp), cropped)
            audit = audit_mesh(cp, include_components=False)
            crop_records[f"{q:.2f}"] = {
                "threshold": float(threshold), "vertices": audit["vertices"],
                "triangles": audit["triangles"], "area_m2": audit["surface_area_m2"],
                "bbox_extent_m": audit["bbox_extent_m"],
                "boundary_edges": audit["boundary_edges"],
                "nonmanifold_edges_gt2_faces": audit["nonmanifold_edges_gt2_faces"],
            }
            if q == .01:
                crop_records[f"{q:.2f}"]["vertices_removed"] = raw_audit["vertices"] - audit["vertices"]
        candidate_path = work / f"mesh_poisson_{label}_crop1pct.ply"
        candidate = o3d.io.read_triangle_mesh(str(candidate_path))
        # A4 was reconstructed in original map coordinates; B uses the previous
        # centred PLY frame. Apply the documented translation before comparison.
        candidate.translate(-translation)
        metrics = evaluate_mesh(candidate, raw_centered, tree)
        record["poisson"][label] = {
            "status": "COMPLETED_RECOVERED", "raw": raw_audit,
            "density_quantiles": {str(q): float(v) for q, v in zip([.01, .02, .03], qs)},
            "crops": crop_records, "candidate_metrics_crop1pct": metrics,
        }
        (out / "stage_a_metrics.json").write_text(json.dumps(record, ensure_ascii=False, indent=2))
    record["status"] = "COMPLETED_WITH_MISSING_DEPTHS" if any(
        not v["status"].startswith("COMPLETED") for v in record["poisson"].values()) else "COMPLETED_RECOVERED"
    (out / "stage_a_metrics.json").write_text(json.dumps(record, ensure_ascii=False, indent=2))
    return record
