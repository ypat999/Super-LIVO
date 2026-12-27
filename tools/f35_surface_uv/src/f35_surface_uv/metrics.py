"""Quantitative geometry comparisons used by stages A/B."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def distance_percentiles(values: np.ndarray) -> dict[str, float]:
    values = np.asarray(values, dtype=float)
    if len(values) == 0:
        return {"count": 0}
    qs = [50, 90, 95, 99]
    return {
        "count": int(len(values)),
        "mean_mm": float(values.mean() * 1000),
        "p50_mm": float(np.percentile(values, 50) * 1000),
        "p90_mm": float(np.percentile(values, 90) * 1000),
        "p95_mm": float(np.percentile(values, 95) * 1000),
        "p99_mm": float(np.percentile(values, 99) * 1000),
        "max_mm": float(values.max() * 1000),
    }


def raw_to_mesh_distances(mesh: o3d.geometry.TriangleMesh, points: np.ndarray, batch: int = 50000) -> np.ndarray:
    scene = o3d.t.geometry.RaycastingScene()
    tensor_mesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
    scene.add_triangles(tensor_mesh)
    result = np.empty(len(points), np.float32)
    for start in range(0, len(points), batch):
        chunk = np.ascontiguousarray(points[start:start + batch], dtype=np.float32)
        query = o3d.core.Tensor(chunk)
        result[start:start + len(chunk)] = scene.compute_distance(query).numpy()
    return result.astype(float)


def _roi_masks(points: np.ndarray) -> dict[str, np.ndarray]:
    x, y, z = points.T
    side = x > 0.42
    return {
        "front_door_xplus": side & (y > -0.12) & (y < 0.82) & (z > 0.25) & (z < 1.08),
        "rear_door_xplus": side & (y > -1.10) & (y < -0.12) & (z > 0.25) & (z < 1.08),
        "front_wheel_arch_xplus": (x > 0.55) & (y > 1.12) & (y < 1.94) & (z > 0.08) & (z < 0.78),
        "rear_wheel_arch_xplus": (x > 0.55) & (y > -1.84) & (y < -1.02) & (z > 0.08) & (z < 0.78),
        "beltline_xplus": side & (z > 0.88) & (z < 1.12) & (y > -2.0) & (y < 1.2),
        "hood": (z > 0.78) & (y > 0.85) & (y < 2.25) & (np.abs(x) < 0.9),
    }


def evaluate_mesh(
    mesh: o3d.geometry.TriangleMesh,
    raw_points_centered: np.ndarray,
    raw_tree: cKDTree,
    seed: int = 20261216,
    max_raw_samples: int = 250000,
) -> dict[str, Any]:
    vertices = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.triangles)
    rng = np.random.default_rng(seed)
    sample_count = min(max_raw_samples, len(raw_points_centered))
    idx = rng.choice(len(raw_points_centered), sample_count, replace=False)
    raw_sample = raw_points_centered[idx]
    distances = raw_to_mesh_distances(mesh, raw_sample)

    # Vertex-to-original-point distance is a second, asymmetric check.
    _, vertex_nn = raw_tree.query(vertices, k=1, workers=4)
    vertex_dist = np.linalg.norm(vertices - raw_points_centered[vertex_nn], axis=1)

    # Local normal disagreement is a high-frequency roughness proxy.
    mesh.compute_vertex_normals()
    normals = np.asarray(mesh.vertex_normals)
    vtree = cKDTree(vertices)
    vidx = rng.choice(len(vertices), min(20000, len(vertices)), replace=False)
    _, neighbours = vtree.query(vertices[vidx], k=8, workers=4)
    ref_n = normals[vidx]
    neighbour_n = normals[neighbours]
    dots = np.clip(np.abs(np.einsum("nkj,nj->nk", neighbour_n, ref_n)), 0, 1)
    angles = np.arccos(dots) * 180 / np.pi

    result: dict[str, Any] = {
        "vertices": int(len(vertices)),
        "triangles": int(len(faces)),
        "surface_area_m2": float(mesh.get_surface_area()),
        "bbox_min_m": vertices.min(0).tolist(),
        "bbox_max_m": vertices.max(0).tolist(),
        "bbox_extent_m": np.ptp(vertices, axis=0).tolist(),
        "raw_to_mesh_all": distance_percentiles(distances),
        "mesh_vertex_to_raw_point": distance_percentiles(vertex_dist),
        "normal_disagreement_deg": {
            "mean": float(angles.mean()),
            "p50": float(np.percentile(angles, 50)),
            "p90": float(np.percentile(angles, 90)),
            "p95": float(np.percentile(angles, 95)),
        },
        "rois": {},
    }
    masks = _roi_masks(raw_sample)
    for name, mask in masks.items():
        if int(mask.sum()) >= 30:
            result["rois"][name] = distance_percentiles(distances[mask])
        else:
            result["rois"][name] = {"count": int(mask.sum()), "status": "INSUFFICIENT_POINTS"}
    return result


def geometry_change(base: dict[str, Any], current: dict[str, Any]) -> dict[str, Any]:
    base_area = base["surface_area_m2"]
    cur_area = current["surface_area_m2"]
    base_ext = np.asarray(base["bbox_extent_m"])
    cur_ext = np.asarray(current["bbox_extent_m"])
    return {
        "area_change_percent": float((cur_area / base_area - 1) * 100),
        "bbox_extent_change_percent": ((cur_ext / base_ext - 1) * 100).tolist(),
        "bbox_extent_change_mm": ((cur_ext - base_ext) * 1000).tolist(),
    }
