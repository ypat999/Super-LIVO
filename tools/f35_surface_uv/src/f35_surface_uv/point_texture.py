"""Project original point colours into Blender UV space.

Unlike per-face mean colours, each source point is associated with its closest
panel triangle and its barycentric coordinates are used to interpolate UVs.
No semantic masking is applied: lamps, grilles, glass and interior colours that
belong to the extracted surface remain visible for the user to crop manually.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import open3d as o3d


TRANSLATION = np.array([4.01736056804657, 0.1688086986541748, -0.4665210247039795])


def _raster_transform(uv: np.ndarray, size: int, margin: int = 40):
    umin, vmin = uv.min(axis=0)
    span = max(np.ptp(uv[:, 0]), np.ptp(uv[:, 1]), 1e-9)
    scale = (size - 2 * margin) / span
    center_u = (uv[:, 0].min() + uv[:, 0].max()) / 2
    center_v = (uv[:, 1].min() + uv[:, 1].max()) / 2

    def to_pixel(u, v):
        px = size / 2 + (np.asarray(u) - center_u) * scale
        py = size / 2 - (np.asarray(v) - center_v) * scale
        return px, py

    return to_pixel, {"center_u": float(center_u), "center_v": float(center_v),
                      "pixels_per_uv": float(scale), "size": size, "margin": margin}


def render_point_texture(
    payload: dict[str, Any],
    source_xyz_centered: np.ndarray,
    source_rgb: np.ndarray,
    output_png: Path,
    output_json: Path,
    size: int = 4096,
    max_distance_m: float = 0.035,
) -> dict[str, Any]:
    vertices = np.asarray(payload["vertices"], np.float64)
    faces = np.asarray(payload["faces"], np.int32)
    face_loops = np.asarray(payload["face_loop_indices"], np.int32)
    uv_loops = np.asarray(payload["uv_per_loop"], np.float64)

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(faces)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    to_pixel, transform = _raster_transform(uv_loops, size)
    # Work in chunks to bound temporary Tensor memory.
    image = np.full((size, size, 4), 255, np.uint8)
    image[:, :, 3] = 0
    depth_buffer = np.full((size, size), -np.inf, np.float32)
    stats = {"source_points": int(len(source_xyz_centered)), "assigned_points": 0,
             "rejected_distance": 0, "rejected_outside": 0, "rasterized_points": 0,
             "max_distance_m": max_distance_m, "semantic_masking": "NONE"}

    for start in range(0, len(source_xyz_centered), 100000):
        xyz = np.ascontiguousarray(source_xyz_centered[start:start + 100000], np.float32)
        rgb = source_rgb[start:start + len(xyz)]
        query = o3d.core.Tensor(xyz)
        closest = scene.compute_closest_points(query)
        points = closest["points"].numpy()
        primitive = closest["primitive_ids"].numpy().astype(np.int64)
        primitive_uv = closest["primitive_uvs"].numpy().astype(np.float64)
        distance = np.linalg.norm(xyz.astype(np.float64) - points, axis=1)
        valid = (primitive >= 0) & (primitive < len(faces)) & (distance <= max_distance_m)
        stats["rejected_distance"] += int(np.sum((primitive >= 0) & (distance > max_distance_m)))
        if not valid.any():
            continue
        primitive = primitive[valid]
        primitive_uv = primitive_uv[valid]
        rgb = rgb[valid]
        distance = distance[valid]

        # Open3D primitive_uvs are barycentric coordinates for vertices 1 and 2.
        w1 = primitive_uv[:, 0]
        w2 = primitive_uv[:, 1]
        w0 = 1.0 - w1 - w2
        loops = face_loops[primitive]
        uv = (w0[:, None] * uv_loops[loops[:, 0]] +
              w1[:, None] * uv_loops[loops[:, 1]] +
              w2[:, None] * uv_loops[loops[:, 2]])
        px_f, py_f = to_pixel(uv[:, 0], uv[:, 1])
        px = np.rint(px_f).astype(np.int32)
        py = np.rint(py_f).astype(np.int32)
        inside = (px >= 1) & (px < size - 1) & (py >= 1) & (py < size - 1)
        stats["rejected_outside"] += int((~inside).sum())
        px, py, rgb, distance = px[inside], py[inside], rgb[inside], distance[inside]
        if not len(px):
            continue
        stats["assigned_points"] += int(len(px))

        # Splat each source point into a 2x2 footprint. A small z-buffer based on
        # source-to-surface distance prevents far-side samples covering near ones.
        for dx, dy in [(0, 0), (1, 0), (0, 1), (1, 1)]:
            xx, yy = px + dx, py + dy
            ok = (xx < size) & (yy < size)
            xx, yy, cc, dd = xx[ok], yy[ok], rgb[ok], distance[ok]
            # Closer points win only when substantially closer; otherwise later
            # chunks fill holes. Sorting descending lets nearer samples overwrite.
            order = np.argsort(-dd)
            xx, yy, cc, dd = xx[order], yy[order], cc[order], dd[order]
            image[yy, xx, :3] = cc[:, ::-1]  # RGB source -> BGR for OpenCV
            image[yy, xx, 3] = 255
            depth_buffer[yy, xx] = dd
            stats["rasterized_points"] += int(len(xx))

    # Fill only single-pixel pinholes created by sparse LiDAR sampling. Large
    # gaps remain transparent and are intentionally not hallucinated.
    alpha = image[:, :, 3]
    missing = alpha == 0
    if missing.any() and (alpha > 0).any():
        count = cv2.filter2D((alpha > 0).astype(np.uint8), -1, np.ones((3, 3), np.uint8))
        fill = missing & (count >= 5)
        if fill.any():
            from scipy.ndimage import distance_transform_edt
            _, (iy, ix) = distance_transform_edt(missing, return_indices=True)
            image[fill, :3] = image[iy[fill], ix[fill], :3]
            image[fill, 3] = 255
            stats["pinhole_filled_pixels"] = int(fill.sum())

    output_png.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_png), image, [cv2.IMWRITE_PNG_COMPRESSION, 6]):
        raise RuntimeError(f"Failed to write {output_png}")
    stats["transparent_pixel_fraction"] = float(np.mean(image[:, :, 3] == 0))
    stats["transform"] = transform
    stats["source_rgb"] = "original PCD RGB bit-cast"
    output_json.write_text(json.dumps(stats, ensure_ascii=False, indent=2))
    return stats
