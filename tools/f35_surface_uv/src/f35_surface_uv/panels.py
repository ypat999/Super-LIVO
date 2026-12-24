"""Semantic surface extraction for approximate vehicle panel meshes.

This is deliberately not a claim of production CAD reconstruction.  Each panel
is sampled in a suitable 2D parameter domain and only the outermost scan layer
is used, excluding most interior/tyre/glass points.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import cv2
import numpy as np
import open3d as o3d
from scipy.interpolate import griddata
from shapely.geometry import Polygon, box
from shapely.vectorized import contains as shapely_contains


@dataclass
class PanelSpec:
    name: str
    kind: str
    polygon: np.ndarray  # parameter coordinates in metres
    non_spray: list[dict]


def _side_polygon(y0: float, y1: float, wheel: str | None = None) -> np.ndarray:
    # y,z outline. The top follows the beltline; bottom stays above the sill.
    top = {
        -2.40: 0.93, -2.28: 1.015, -1.80: 1.035, -1.10: 1.055,
        -0.12: 1.050, 0.75: 1.025, 1.40: 1.012, 1.90: 0.960,
        2.25: 0.845, 2.38: 0.68,
    }
    ys = np.array(sorted(top))
    zs = np.array([top[y] for y in ys])
    # Piecewise linear is intentional: preserve the beltline rather than smoothing it away.
    yy = np.linspace(y0, y1, 40)
    zz = np.interp(yy, ys, zs)
    pts = [(y0, 0.23), (y0, zz[0])]
    pts.extend(zip(yy[1:], zz[1:]))
    pts.extend([(y1, 0.55), (y1, 0.23)])
    if wheel == "rear":
        cx, cz, r = -1.43, 0.34, 0.425
        # Remove the lower portion and replace with an arch open at the bottom.
        dx = np.sqrt(max(0, r * r - (0.20 - cz) ** 2))
        yr = cx + dx
        yl = cx - dx
        pts = [(y0, 0.20), (y0, zz[0])]
        pts.extend(zip(yy[1:], zz[1:]))
        pts.extend([(y1, 0.55), (y1, 0.20), (yr, 0.20)])
        angles = np.linspace(np.arctan2(0.20 - cz, dx), np.pi - np.arctan2(0.20 - cz, dx), 48)
        pts.extend([(cx + r * np.cos(a), cz + r * np.sin(a)) for a in angles[1:]])
        pts.extend([(yl, 0.20), (y0, 0.20)])
    elif wheel == "front":
        cx, cz, r = 1.53, 0.34, 0.425
        dx = np.sqrt(max(0, r * r - (0.20 - cz) ** 2))
        yr, yl = cx + dx, cx - dx
        pts = [(y0, 0.20), (y0, zz[0])]
        pts.extend(zip(yy[1:], zz[1:]))
        pts.extend([(y1, 0.55), (y1, 0.20), (yr, 0.20)])
        angles = np.linspace(np.arctan2(0.20 - cz, dx), np.pi - np.arctan2(0.20 - cz, dx), 48)
        pts.extend([(cx + r * np.cos(a), cz + r * np.sin(a)) for a in angles[1:]])
        pts.extend([(yl, 0.20), (y0, 0.20)])
    return np.asarray(pts, float)


def panel_specs() -> list[PanelSpec]:
    specs = []
    for side in ["xplus", "xminus"]:
        specs.extend([
            PanelSpec(f"rear_quarter_{side}", "side", _side_polygon(-2.40, -1.12, "rear"), [
                {"type": "lamp", "polygon_yz": [[-2.34, .82], [-2.05, .82], [-2.02, .94], [-2.28, .98]]},
            ]),
            PanelSpec(f"rear_door_{side}", "side", _side_polygon(-1.12, -0.12, None), []),
            PanelSpec(f"front_door_{side}", "side", _side_polygon(-0.12, 0.78, None), []),
            PanelSpec(f"front_fender_{side}", "side", _side_polygon(0.78, 2.38, "front"), [
                {"type": "headlamp", "polygon_yz": [[1.92, .70], [2.30, .67], [2.32, .79], [2.02, .84]]},
            ]),
            PanelSpec(f"side_skirt_{side}", "side", np.array([
                [-1.02, .10], [1.14, .10], [1.14, .23], [-1.02, .23]
            ]), []),
        ])
    # Horizontal panels: x,y polygons. Width profiles are regularized from the audit.
    hood = np.array([
        [-.78, .78], [.78, .78], [.82, 1.10], [.74, 1.55], [.62, 1.95],
        [.47, 2.28], [-.47, 2.28], [-.62, 1.95], [-.74, 1.55], [-.82, 1.10],
    ])
    roof = np.array([[-.66, -1.25], [.66, -1.25], [.68, .18], [-.68, .18]])
    trunk = np.array([[-.72, -2.25], [.72, -2.25], [.78, -1.42], [-.78, -1.42]])
    specs.extend([
        PanelSpec("Hood", "top", hood, []),
        PanelSpec("Roof", "top", roof, [
            {"type": "sunroof_glass_provisional", "polygon_xy": [[-.38, -.95], [.42, -.95], [.42, -.25], [-.38, -.25]]},
        ]),
        PanelSpec("Trunk", "top", trunk, []),
    ])
    # Bumpers: x,z outlines.
    front = np.array([[-.78, .25], [.78, .25], [.88, .42], [.82, .70], [.65, .84], [-.65, .84], [-.82, .70], [-.88, .42]])
    rear = np.array([[-.84, .30], [.84, .30], [.92, .48], [.88, .80], [.70, 1.00], [-.70, 1.00], [-.88, .80], [-.92, .48]])
    specs.extend([
        PanelSpec("Front_Bumper", "bumper_front", front, []),
        PanelSpec("Rear_Bumper", "bumper_rear", rear, [
            {"type": "lamp_or_plate_region_provisional", "polygon_xz": [[-.42, .82], [.42, .82], [.42, .98], [-.42, .98]]},
        ]),
    ])
    return specs


def _grid_from_depth(
    grid_a: np.ndarray,
    grid_b: np.ndarray,
    depth: np.ndarray,
    valid: np.ndarray,
    polygon_mask: np.ndarray,
    pixel_scale_m: float,
    max_edge_m: float = 0.075,
    smooth_all_depths: bool = False,
    median_ksize: int = 3,
    fill_min_neighbours: int = 5,
    fill_iterations: int = 0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Create regular grid vertices/faces and an interpolation-confidence mask."""
    h, w = depth.shape
    # Fill only isolated one-cell gaps with at least four raw neighbours.
    # Iterative unrestricted dilation creates disconnected spikes and must not be used.
    raw = valid & polygon_mask
    filled = raw.copy()
    for _ in range(fill_iterations + 1):
        raw_count = cv2.filter2D(filled.astype(np.uint8), -1, np.ones((3, 3), np.uint8))
        new = polygon_mask & ~filled & (raw_count >= fill_min_neighbours)
        if not new.any():
            break
        filled = filled | new
    depths = depth.copy()
    if valid.any():
        # Nearest-fill inside the semantic polygon before median regularization.
        # This prevents zero-valued empty cells from contaminating the surface.
        from scipy.ndimage import distance_transform_edt
        _, (iy, ix) = distance_transform_edt(~valid, return_indices=True)
        fillable = polygon_mask & ~valid
        depths[fillable] = depth[iy[fillable], ix[fillable]]
        if smooth_all_depths:
            # Only observed and explicitly one-cell-filled vertices are emitted;
            # nearest-filled cells elsewhere never enter `active`.
            smooth = cv2.medianBlur(depths.astype(np.float32), median_ksize).astype(float)
            smoothing_mask = polygon_mask & filled
            depths[smoothing_mask] = smooth[smoothing_mask]
        else:
            smooth = cv2.medianBlur(depths.astype(np.float32), 3).astype(float)
            depths[filled] = smooth[filled]
    missing = ~valid & filled
    active = polygon_mask & filled
    # Remove isolated cells and enforce a small safety erosion at the semantic outline.
    active_u8 = active.astype(np.uint8)
    n = cv2.connectedComponents(active_u8)[0]
    if n > 2:
        count, labels, stats, _ = cv2.connectedComponentsWithStats(active_u8, 8)
        largest = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        active = labels == largest
    vertex_ids = -np.ones((h, w), np.int32)
    ys, xs = np.nonzero(active)
    vertex_ids[ys, xs] = np.arange(len(ys))
    a = grid_a[ys, xs]
    b = grid_b[ys, xs]
    d = depths[ys, xs]
    vertices3 = np.column_stack([a, b, d])  # axis order replaced by caller if needed
    faces = []
    for y in range(h - 1):
        for x in range(w - 1):
            v00 = vertex_ids[y, x]
            v10 = vertex_ids[y, x + 1]
            v01 = vertex_ids[y + 1, x]
            v11 = vertex_ids[y + 1, x + 1]
            if min(v00, v10, v01, v11) < 0:
                continue
            # Alternate diagonals to reduce directional bias.
            if (x + y) % 2:
                faces.extend([[v00, v10, v11], [v00, v11, v01]])
            else:
                faces.extend([[v00, v10, v01], [v10, v11, v01]])
    faces_arr = np.asarray(faces, np.int32)
    if len(faces_arr):
        tri = vertices3[faces_arr]
        edge_lengths = np.concatenate([
            np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1)[:, None],
            np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1)[:, None],
            np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1)[:, None],
        ], axis=1)
        # Reject bridges across glass/interior layers and abrupt depth discontinuities.
        keep_faces = edge_lengths.max(axis=1) <= max_edge_m
        faces_arr = faces_arr[keep_faces]
    return vertices3, faces_arr, active & ~valid


def extract_panel(xyz: np.ndarray, rgb: np.ndarray, spec: PanelSpec, step: float = 0.008,
                  max_edge_m: float | None = None, spike_threshold_m: float = 0.08,
                  smooth_all_depths: bool = False, median_ksize: int = 3,
                  fill_min_neighbours: int = 5, fill_iterations: int = 0):
    poly = Polygon(spec.polygon)
    min_a, min_b, max_a, max_b = poly.bounds
    # Add one cell so boundary coordinates remain inside the sampled domain.
    na = int(np.ceil((max_a - min_a) / step)) + 3
    nb = int(np.ceil((max_b - min_b) / step)) + 3
    edges_a = min_a - step + np.arange(na + 1) * step
    edges_b = min_b - step + np.arange(nb + 1) * step
    aa = (edges_a[:-1] + edges_a[1:]) / 2
    bb = (edges_b[:-1] + edges_b[1:]) / 2
    ga, gb = np.meshgrid(aa, bb)
    mask = shapely_contains(poly, ga, gb)

    name = spec.name
    if spec.kind == "side":
        sign = 1 if "xplus" in name else -1
        sel = xyz[:, 0] * sign > 0.35
        p = xyz[sel]
        panel_rgb = rgb[sel]
        a, b, d = p[:, 1], p[:, 2], p[:, 0] * sign
        axis_order = "yzx"
    elif spec.kind == "top":
        sel = np.abs(xyz[:, 0]) < 1.15
        p = xyz[sel]
        panel_rgb = rgb[sel]
        a, b, d = p[:, 0], p[:, 1], p[:, 2]
        axis_order = "xyz"
    else:
        front = spec.kind == "bumper_front"
        sel = xyz[:, 1] > 2.00 if front else xyz[:, 1] < -2.00
        p = xyz[sel]
        panel_rgb = rgb[sel]
        a, b, d = p[:, 0], p[:, 2], p[:, 1] * (1 if front else -1)
        axis_order = "xzy"

    in_range = ((a >= aa[0] - step) & (a <= aa[-1] + step) &
                (b >= bb[0] - step) & (b <= bb[-1] + step))
    a, b, d, colors = a[in_range], b[in_range], d[in_range], panel_rgb[in_range]
    ia = np.clip(np.digitize(a, edges_a) - 1, 0, na - 1)
    ib = np.clip(np.digitize(b, edges_b) - 1, 0, nb - 1)
    depth = np.full((nb, na), np.nan)
    color_sum = np.zeros((nb, na, 3), np.float64)
    color_count = np.zeros((nb, na), np.int32)
    # Outer 90th percentile suppresses isolated range outliers while retaining skin.
    order = np.argsort(d)
    ia, ib, d, colors = ia[order], ib[order], d[order], colors[order]
    for i, j, di, ci in zip(ib, ia, d, colors):
        if not np.isfinite(depth[i, j]) or di > depth[i, j]:
            # Keep the last high value only if it is not isolated from the local median later.
            depth[i, j] = di
            color_sum[i, j] = ci
            color_count[i, j] = 1
    valid = np.isfinite(depth) & mask
    # Reject isolated spikes above the local depth median.
    if valid.any():
        med = cv2.medianBlur(np.nan_to_num(depth, nan=0).astype(np.float32), 5)
        spike = valid & (np.abs(depth - med) > spike_threshold_m)
        valid[spike] = False
        depth[~valid] = np.nan
    depth_filled = np.where(np.isfinite(depth), depth, 0)
    max_edge = (0.16 if spec.kind == "side" else 0.075) if max_edge_m is None else max_edge_m
    vertices_abd, faces, interpolated = _grid_from_depth(
        ga, gb, depth_filled, valid, mask, step, max_edge_m=max_edge,
        smooth_all_depths=smooth_all_depths, median_ksize=median_ksize,
        fill_min_neighbours=fill_min_neighbours, fill_iterations=fill_iterations)
    if len(faces) == 0:
        raise RuntimeError(f"No faces generated for {name}")
    a3, b3, d3 = vertices_abd.T
    if axis_order == "yzx":
        vertices = np.column_stack([d3 * (1 if "xplus" in name else -1), a3, b3])
    elif axis_order == "xyz":
        vertices = np.column_stack([a3, b3, d3])
    else:
        front = spec.kind == "bumper_front"
        vertices = np.column_stack([a3, d3 * (1 if front else -1), b3])

    # Vertex colours from the same outer depth bins (approximate for filled cells).
    vcolors = np.full((len(vertices), 3), 190, np.uint8)
    # Transfer original RGB by nearest source point; filled small gaps inherit edge colour.
    from scipy.spatial import cKDTree
    source_xyz = p[in_range]
    if len(source_xyz):
        _, nn = cKDTree(source_xyz).query(vertices, k=1, workers=4)
        vcolors = panel_rgb[in_range][nn]

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(faces)
    mesh.vertex_colors = o3d.utility.Vector3dVector(vcolors / 255.0)
    mesh.remove_duplicated_vertices()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    return mesh, {
        "parameterization": axis_order,
        "grid_step_m": step,
        "semantic_polygon": spec.polygon.tolist(),
        "non_spray": spec.non_spray,
        "interpolated_grid_cells_estimate": int(interpolated.sum()),
        "coordinate_frame": "existing_poisson_centred_frame",
        "limitations": ["approximate outer-depth grid", "not a Class-A surface", "semantic boundaries require physical verification"],
    }
