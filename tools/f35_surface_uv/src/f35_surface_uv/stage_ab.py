"""Stages A and B: traceable point-cloud reconstruction and mesh smoothing."""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path
from typing import Any

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .io_pcd import read_pcd
from .mesh_audit import audit_mesh
from .metrics import evaluate_mesh, geometry_change


def save_cloud(path: Path, xyz: np.ndarray, rgb: np.ndarray | None = None) -> None:
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(xyz)
    if rgb is not None and len(rgb) == len(xyz):
        cloud.colors = o3d.utility.Vector3dVector(np.asarray(rgb, float) / 255.0)
    path.parent.mkdir(parents=True, exist_ok=True)
    o3d.io.write_point_cloud(str(path), cloud, write_ascii=False, compressed=False)


def load_cloud(path: Path) -> tuple[np.ndarray, np.ndarray | None]:
    cloud = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(cloud.points)
    rgb = np.asarray(cloud.colors)
    rgb8 = np.rint(np.clip(rgb, 0, 1) * 255).astype(np.uint8) if len(rgb) else None
    return xyz, rgb8


def _summary(cloud: o3d.geometry.PointCloud) -> dict[str, Any]:
    points = np.asarray(cloud.points)
    return {
        "points": int(len(points)),
        "bbox_min_m": points.min(0).tolist() if len(points) else None,
        "bbox_max_m": points.max(0).tolist() if len(points) else None,
        "bbox_extent_m": np.ptp(points, axis=0).tolist() if len(points) else None,
    }


def run_stage_a(config: dict, run_dir: Path, raw_xyz: np.ndarray, raw_rgb: np.ndarray | None) -> dict:
    out = run_dir / "01_stageA"
    a1 = out / "A1"
    a2 = out / "A2_mls"
    a3 = out / "A3_normals"
    a4 = out / "A4_poisson"
    for path in [a1, a2, a3, a4]:
        path.mkdir(parents=True, exist_ok=True)

    # Existing mesh was centred by this translation. Use it for comparable metrics.
    translation = np.array([4.01736056804657, 0.1688086986541748, -0.4665210247039795])
    raw_centered = raw_xyz - translation
    raw_tree = cKDTree(raw_centered)
    record: dict[str, Any] = {"status": "RUNNING", "translation_to_mesh_frame": translation.tolist()}

    # A1: broad ROI, SOR and three voxel resolutions.
    lo = np.array(config["stage_a"]["a1"]["roi_min_m"])
    hi = np.array(config["stage_a"]["a1"]["roi_max_m"])
    keep = np.all((raw_xyz >= lo) & (raw_xyz <= hi), axis=1)
    roi_xyz = raw_xyz[keep]
    roi_rgb = raw_rgb[keep] if raw_rgb is not None else None
    save_cloud(a1 / "cloud_roi.ply", roi_xyz, roi_rgb)
    record["roi"] = {"input_points": len(raw_xyz), "kept": int(keep.sum()), "removed": int((~keep).sum())}

    roi = o3d.geometry.PointCloud()
    roi.points = o3d.utility.Vector3dVector(roi_xyz)
    if roi_rgb is not None:
        roi.colors = o3d.utility.Vector3dVector(roi_rgb / 255.0)
    t = time.time()
    sor, ind = roi.remove_statistical_outlier(
        nb_neighbors=int(config["stage_a"]["a1"]["sor_nb_neighbors"]),
        std_ratio=float(config["stage_a"]["a1"]["sor_std_ratio"]),
    )
    removed_indices = np.setdiff1d(np.arange(len(roi_xyz)), np.asarray(ind))
    save_cloud(a1 / "cloud_sor.ply", np.asarray(sor.points),
               roi_rgb[np.asarray(ind)] if roi_rgb is not None else None)
    save_cloud(a1 / "cloud_sor_removed.ply", roi_xyz[removed_indices],
               roi_rgb[removed_indices] if roi_rgb is not None else None)
    record["sor"] = {**_summary(sor), "removed": len(removed_indices), "seconds": time.time() - t}

    voxel_records = {}
    baseline_size = float(config["stage_a"]["a1"]["baseline_voxel_m"])
    baseline = None
    for size in config["stage_a"]["a1"]["voxel_sizes_m"]:
        size = float(size)
        down = sor.voxel_down_sample(size)
        # Voxel output colours are averaged by Open3D; geometry is what matters here.
        path = a1 / f"cloud_voxel_{size*1000:.0f}mm.ply"
        o3d.io.write_point_cloud(str(path), down)
        voxel_records[f"{size:.3f}"] = _summary(down)
        if abs(size - baseline_size) < 1e-9:
            baseline = down
    if baseline is None:
        raise RuntimeError("Baseline voxel size was not generated")
    record["voxel"] = voxel_records
    baseline_points = np.asarray(baseline.points)
    baseline_rgb = np.asarray(baseline.colors)

    # A2: PCL MLS. Use baseline geometry; colours transferred by nearest neighbour afterwards.
    mls_exe = Path("/home/ywj/git/Super-LIVO/.tools/f35_pcl_mls_build/f35_pcl_mls")
    mls_records = {}
    mls_clouds = {}
    mls_size = float(config["stage_a"]["a1"].get("mls_voxel_m", baseline_size))
    mls_input = sor.voxel_down_sample(mls_size)
    mls_points = np.asarray(mls_input.points)
    mls_colors = np.asarray(mls_input.colors)
    record["mls_input"] = {"voxel_m": mls_size, "points": len(mls_points),
                           "reason": "4 mm/1.4M-point first MLS exceeded 900 s; explicit compute-feasibility change"}
    for radius in config["stage_a"]["a2"]["radii_m"]:
        radius = float(radius)
        label = f"r{int(round(radius*1000))}"
        work = a2 / label
        work.mkdir(exist_ok=True)
        input_path = work / "input.ply"
        output_path = work / f"cloud_mls_{label}.ply"
        save_cloud(input_path, mls_points)
        cmd = [str(mls_exe), str(input_path), str(output_path), str(radius),
               str(config["stage_a"]["a2"]["polynomial_order"]), str(config["project"]["threads"])]
        start = time.time()
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True,
                                  timeout=float(config["stage_a"]["a2"].get("timeout_seconds", 600)))
        except subprocess.TimeoutExpired as exc:
            mls_records[label] = {"status": "TIMEOUT", "timeout_seconds": exc.timeout,
                                  "input_points": len(mls_points), "radius_m": radius}
            continue
        (work / "mls.log").write_text(proc.stdout + proc.stderr)
        if proc.returncode != 0:
            mls_records[label] = {"status": "FAILED", "returncode": proc.returncode, "stderr": proc.stderr[-2000:]}
            continue
        xyz, _ = load_cloud(output_path)
        _, nn = cKDTree(mls_points).query(xyz, k=1, workers=4)
        colored_path = work / f"cloud_mls_{label}_color.ply"
        save_cloud(colored_path, xyz, mls_colors[nn])
        tree_original = cKDTree(raw_xyz - translation)
        dist, _ = tree_original.query(xyz - translation, k=1, workers=4)
        from .metrics import distance_percentiles
        mls_records[label] = {
            "status": "COMPLETED", "radius_m": radius, "seconds": time.time() - start,
            **_summary(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))),
            "mls_to_raw_nearest": distance_percentiles(dist),
            "output": str(colored_path),
        }
        mls_clouds[label] = xyz
    record["mls"] = mls_records

    # A3: normals on baseline and MLS candidates; orientation is only locally consistent.
    normal_records = {}
    candidates = [("baseline", baseline_points)] + list(mls_clouds.items())
    for label, xyz in candidates:
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(xyz)
        cloud.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(
            radius=float(config["stage_a"]["a3"]["normal_radius_m"]),
            max_nn=int(config["stage_a"]["a3"]["max_nn"])))
        # Do not claim sensor-view orientation. Orient outward using the vehicle centre
        # only as a consistency prior; regions with concave/interior geometry are flagged.
        normals = np.asarray(cloud.normals)
        center = np.array([4.0, 0.15, 0.45])
        radial = xyz - center
        flip = np.sum(normals * radial, axis=1) < 0
        normals[flip] *= -1
        cloud.normals = o3d.utility.Vector3dVector(normals)
        path = a3 / f"normals_{label}.ply"
        o3d.io.write_point_cloud(str(path), cloud)
        normal_records[label] = {
            "status": "COMPLETED", "points": len(xyz),
            "finite_normals": int(np.isfinite(normals).all(1).sum()),
            "orientation": "radial vehicle-centre prior, not sensor viewpoint; inspect interior/concave regions",
            "flipped_by_radial_prior": int(flip.sum()),
        }
    record["normals"] = normal_records

    # A4: Poisson depth sweep on baseline. Density is retained in NPZ because Open3D
    # does not expose Poisson density through the public mesh object.
    poisson_records = {}
    mesh_results = {}
    for depth in config["stage_a"]["a4"]["depths"]:
        depth = int(depth)
        label = f"d{depth}"
        work = a4 / label
        work.mkdir(exist_ok=True)
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(baseline_points)
        cloud.normals = o3d.utility.Vector3dVector(np.asarray(
            o3d.io.read_point_cloud(str(a3 / "normals_baseline.ply")).normals))
        start = time.time()
        try:
            mesh, density = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
                cloud, depth=depth, width=0, scale=1.08, linear_fit=False,
                n_threads=int(config["project"]["threads"]))
            density = np.asarray(density)
            np.savez_compressed(work / "poisson_density.npz", density=density,
                                vertices=np.asarray(mesh.vertices))
            raw_mesh_path = work / f"mesh_poisson_{label}_raw.ply"
            o3d.io.write_triangle_mesh(str(raw_mesh_path), mesh)
            qs = np.quantile(density, [0.01, 0.02, 0.03])
            crop_records = {}
            for q, threshold in zip([0.01, 0.02, 0.03], qs):
                cropped = o3d.geometry.TriangleMesh(mesh)
                before_v = len(cropped.vertices)
                cropped.remove_vertices_by_mask(density < threshold)
                cropped.remove_degenerate_triangles()
                cropped.remove_duplicated_triangles()
                cropped.remove_unreferenced_vertices()
                cp = work / f"mesh_poisson_{label}_crop{int(q*100)}pct.ply"
                o3d.io.write_triangle_mesh(str(cp), cropped)
                audit = audit_mesh(cp, include_components=False)
                crop_records[f"{q:.2f}"] = {
                    "threshold": float(threshold), "vertices_removed": before_v - len(cropped.vertices),
                    "vertices": audit["vertices"], "triangles": audit["triangles"],
                    "area_m2": audit["surface_area_m2"],
                    "bbox_extent_m": audit["bbox_extent_m"],
                    "boundary_edges": audit["boundary_edges"],
                    "nonmanifold_edges_gt2_faces": audit["nonmanifold_edges_gt2_faces"],
                }
            # Use 1% crop only as the evaluation candidate, not as a claimed final selection.
            candidate_path = work / f"mesh_poisson_{label}_crop1pct.ply"
            candidate = o3d.io.read_triangle_mesh(str(candidate_path))
            candidate.translate(-translation)
            metrics = evaluate_mesh(candidate, raw_centered, raw_tree)
            poisson_records[label] = {
                "status": "COMPLETED", "seconds": time.time() - start,
                "raw": audit_mesh(raw_mesh_path, include_components=False),
                "density_quantiles": {str(q): float(v) for q, v in zip([.01, .02, .03], qs)},
                "crops": crop_records, "candidate_metrics_crop1pct": metrics,
            }
            mesh_results[label] = metrics
        except Exception as exc:
            poisson_records[label] = {"status": "FAILED", "error": repr(exc), "seconds": time.time() - start}
            (work / "FAILED.txt").write_text(repr(exc))
    record["poisson"] = poisson_records
    record["status"] = "COMPLETED_WITH_FAILURES" if any(v["status"] != "COMPLETED" for v in poisson_records.values()) else "COMPLETED"
    (out / "stage_a_metrics.json").write_text(json.dumps(record, ensure_ascii=False, indent=2))
    return record


def run_stage_b(config: dict, run_dir: Path, raw_xyz: np.ndarray) -> dict:
    out = run_dir / "02_stageB"
    clean_dir = out / "mesh_clean"
    out.mkdir(parents=True, exist_ok=True)
    clean_dir.mkdir(exist_ok=True)
    source = Path(config["inputs"]["existing_poisson_ply"])
    mesh = o3d.io.read_triangle_mesh(str(source))
    translation = np.array([4.01736056804657, 0.1688086986541748, -0.4665210247039795])
    raw_centered = raw_xyz - translation
    raw_tree = cKDTree(raw_centered)

    before = audit_mesh(source)
    # Minimal exact cleanup only. Near-degenerate removal threshold is explicit.
    mesh.remove_duplicated_triangles()
    mesh.remove_duplicated_vertices()
    mesh.remove_degenerate_triangles()
    vertices = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.triangles)
    tri = vertices[faces]
    double_area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    threshold = float(config["stage_b"]["degenerate_double_area_threshold_m2"])
    mesh.remove_triangles_by_mask(double_area < threshold)
    mesh.remove_unreferenced_vertices()
    clean_path = clean_dir / "mesh_clean_minimal.ply"
    o3d.io.write_triangle_mesh(str(clean_path), mesh)
    after = audit_mesh(clean_path)
    base_metrics = evaluate_mesh(mesh, raw_centered, raw_tree)

    record: dict[str, Any] = {
        "source": str(source), "source_role": "PREVIOUS_POSTPROCESSED_BASELINE",
        "before_clean": before, "after_clean": after,
        "degenerate_double_area_threshold_m2": threshold,
        "base_metrics": base_metrics, "smoothing": {},
    }
    for iterations in config["stage_b"]["taubin_iterations"]:
        iterations = int(iterations)
        folder = out / f"smooth_{iterations}"
        folder.mkdir(exist_ok=True)
        if iterations == 0:
            smoothed = o3d.geometry.TriangleMesh(mesh)
        else:
            smoothed = mesh.filter_smooth_taubin(
                number_of_iterations=iterations,
                lambda_filter=float(config["stage_b"]["lambda_filter"]),
                mu=float(config["stage_b"]["mu_filter"]),
            )
        smoothed.remove_unreferenced_vertices()
        smoothed.compute_vertex_normals()
        path = folder / f"mesh_smooth_{iterations}.ply"
        o3d.io.write_triangle_mesh(str(path), smoothed)
        audit = audit_mesh(path, include_components=False)
        metrics = evaluate_mesh(smoothed, raw_centered, raw_tree)
        record["smoothing"][str(iterations)] = {
            "audit": audit, "metrics": metrics,
            "change_vs_clean_base": geometry_change(base_metrics, metrics),
        }
    record["status"] = "COMPLETED"
    (out / "stage_b_metrics.json").write_text(json.dumps(record, ensure_ascii=False, indent=2))
    return record
