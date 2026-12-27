"""Topology and geometry audit for reconstructed triangle meshes."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import open3d as o3d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


def audit_mesh(path: str | Path, include_components: bool = True) -> dict[str, Any]:
    path = Path(path)
    mesh = o3d.io.read_triangle_mesh(str(path))
    vertices = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.triangles, dtype=np.int64)
    if len(vertices) == 0 or len(faces) == 0:
        raise ValueError(f"Empty or unreadable mesh: {path}")

    triangles = vertices[faces]
    double_area = np.linalg.norm(
        np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]),
        axis=1,
    )
    sorted_faces = np.sort(faces, axis=1)
    _, face_counts = np.unique(sorted_faces, axis=0, return_counts=True)
    unique_vertices = np.unique(vertices, axis=0)

    edges = np.concatenate([
        faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]],
    ], axis=0)
    sorted_edges = np.sort(edges, axis=1)
    unique_edges, edge_inverse, edge_counts = np.unique(
        sorted_edges, axis=0, return_inverse=True, return_counts=True,
    )
    edge_ids = edge_inverse.reshape(3, -1).T
    incidence = {str(int(k)): int(v) for k, v in zip(*np.unique(edge_counts, return_counts=True))}

    result: dict[str, Any] = {
        "path": str(path),
        "file_bytes": path.stat().st_size,
        "vertices": int(len(vertices)),
        "triangles": int(len(faces)),
        "unique_xyz_vertices": int(len(unique_vertices)),
        "duplicate_xyz_vertices": int(len(vertices) - len(unique_vertices)),
        "surface_area_m2": float(mesh.get_surface_area()),
        "bbox_min_m": vertices.min(axis=0).tolist(),
        "bbox_max_m": vertices.max(axis=0).tolist(),
        "bbox_extent_m": np.ptp(vertices, axis=0).tolist(),
        "watertight": bool(mesh.is_watertight()),
        "edge_manifold": bool(mesh.is_edge_manifold()),
        "vertex_manifold": bool(mesh.is_vertex_manifold()),
        "orientable": bool(mesh.is_orientable()),
        "zero_area_triangles": int(np.sum(double_area == 0)),
        "double_area_below_1e-10_m2": int(np.sum(double_area < 1e-10)),
        "minimum_triangle_area_m2": float(double_area.min() / 2),
        "duplicate_triangle_extra": int(np.sum(face_counts - 1)),
        "max_triangle_multiplicity": int(face_counts.max()),
        "unique_edges": int(len(unique_edges)),
        "edge_incidence_histogram": incidence,
        "boundary_edges": int(np.sum(edge_counts == 1)),
        "nonmanifold_edges_gt2_faces": int(np.sum(edge_counts > 2)),
    }

    if include_components:
        face_ids = np.arange(len(faces), dtype=np.int64)
        flat_edge_ids = edge_ids.ravel()
        order = np.argsort(flat_edge_ids, kind="stable")
        sorted_edge_ids = flat_edge_ids[order]
        sorted_face_ids = np.tile(face_ids, 3)[order]
        starts = np.flatnonzero(np.r_[True, sorted_edge_ids[1:] != sorted_edge_ids[:-1]])
        rows: list[np.ndarray] = []
        cols: list[np.ndarray] = []
        for k, start in enumerate(starts):
            end = starts[k + 1] if k + 1 < len(starts) else len(sorted_edge_ids)
            adjacent = sorted_face_ids[start:end]
            if len(adjacent) < 2:
                continue
            ii, jj = np.meshgrid(adjacent, adjacent, indexing="ij")
            keep = ii != jj
            rows.append(ii[keep])
            cols.append(jj[keep])
        if rows:
            row = np.concatenate(rows)
            col = np.concatenate(cols)
            graph = coo_matrix((np.ones(len(row)), (row, col)), shape=(len(faces), len(faces))).tocsr()
            component_count, labels = connected_components(graph, directed=False)
            _, sizes = np.unique(labels, return_counts=True)
            descending = np.sort(sizes)[::-1]
            result["face_connected_components"] = int(component_count)
            result["largest_component_triangles"] = descending[:20].astype(int).tolist()
            result["small_components_below_100_triangles"] = int(np.sum(sizes < 100))
        else:
            result["face_connected_components"] = int(len(faces))
            result["largest_component_triangles"] = [1]
            result["small_components_below_100_triangles"] = int(len(faces))
    return result
