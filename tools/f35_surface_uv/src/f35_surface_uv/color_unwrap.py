"""Colour-first UV delivery: project original point RGB then rasterize UV faces.

No lamp/glass/grille semantic masks are applied. Each source point is assigned
only to its closest panel triangle when that triangle is within a small geometric
distance. Per-loop colours are accumulated from original samples; unsampled
faces use the mean colour of their own samples or nearest-source fallback.
"""

from __future__ import annotations

import base64
import json
from collections import defaultdict
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .point_texture import TRANSLATION, _raster_transform


def _accumulate_colors(payload, xyz, rgb, max_distance=0.05):
    vertices = np.asarray(payload["vertices"], np.float64)
    faces = np.asarray(payload["faces"], np.int32)
    face_loops = np.asarray(payload["face_loop_indices"], np.int32)
    loop_vertices = np.asarray(payload["loop_vertex_indices"], np.int32)
    n_loops = len(loop_vertices)
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(faces)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    loop_sum = np.zeros((n_loops, 3), np.float64)
    loop_weight = np.zeros(n_loops, np.float64)
    face_sum = np.zeros((len(faces), 3), np.float64)
    face_count = np.zeros(len(faces), np.int64)
    rejected = 0
    assigned = 0

    for start in range(0, len(xyz), 100000):
        qxyz = np.ascontiguousarray(xyz[start:start + 100000], np.float32)
        qrgb = rgb[start:start + len(qxyz)]
        closest = scene.compute_closest_points(o3d.core.Tensor(qxyz))
        points = closest["points"].numpy()
        prim = closest["primitive_ids"].numpy().astype(np.int64)
        buv = closest["primitive_uvs"].numpy().astype(np.float64)
        dist = np.linalg.norm(qxyz.astype(np.float64) - points, axis=1)
        valid = (prim >= 0) & (prim < len(faces)) & (dist <= max_distance)
        rejected += int((~valid).sum())
        if not valid.any():
            continue
        prim, buv, qrgb = prim[valid], buv[valid], qrgb[valid]
        w1, w2 = buv[:, 0], buv[:, 1]
        weights = np.column_stack([1 - w1 - w2, w1, w2])
        loops = face_loops[prim]
        assigned += len(prim)
        for k in range(3):
            np.add.at(loop_sum, loops[:, k], qrgb * weights[:, k, None])
            np.add.at(loop_weight, loops[:, k], weights[:, k])
        np.add.at(face_sum, prim, qrgb)
        np.add.at(face_count, prim, 1)

    face_mean = np.divide(face_sum, face_count[:, None], out=np.zeros_like(face_sum), where=face_count[:, None] > 0)
    valid_loop = loop_weight > 1e-8
    colors = np.zeros((n_loops, 3), np.float64)
    colors[valid_loop] = loop_sum[valid_loop] / loop_weight[valid_loop, None]
    missing = ~valid_loop
    if missing.any():
        face_of_loop = np.repeat(np.arange(len(faces)), 3)
        has_face_sample = face_count[face_of_loop] > 0
        fill = missing & has_face_sample
        colors[fill] = face_mean[face_of_loop[fill]]

    unresolved = missing & ~has_face_sample
    fallback_faces = np.flatnonzero(face_count == 0)
    fallback_count = int(len(fallback_faces))
    if unresolved.any():
        # Only for completely unsampled faces; use nearest original point and mark it.
        centroids = vertices[faces].mean(axis=1)
        _, nn = cKDTree(xyz).query(centroids[fallback_faces], k=1, workers=4)
        for fi, source_idx in zip(fallback_faces, nn):
            colors[face_loops[fi]] = rgb[source_idx]

    # Share colour at each geometric vertex across adjacent face loops. This
    # removes per-face faceting while retaining the original RGB observations.
    n_vertices = int(loop_vertices.max()) + 1
    if n_vertices > len(vertices):
        raise ValueError(f"loop vertex index {n_vertices - 1} exceeds vertex array {len(vertices)}")
    vertex_sum = np.zeros((n_vertices, 3), np.float64)
    vertex_count = np.zeros(n_vertices, np.float64)
    np.add.at(vertex_sum, loop_vertices, colors)
    np.add.at(vertex_count, loop_vertices, 1.0)
    valid_vertices = vertex_count > 0
    vertex_mean = np.zeros((n_vertices, 3), np.float64)
    vertex_mean[valid_vertices] = vertex_sum[valid_vertices] / vertex_count[valid_vertices, None]
    colors = vertex_mean[loop_vertices]

    stats = {
        "candidate_source_points": int(len(xyz)), "assigned_source_points": int(assigned),
        "rejected_by_distance_or_mesh": int(rejected), "max_distance_m": max_distance,
        "faces_total": int(len(faces)), "faces_with_source_samples": int(np.sum(face_count > 0)),
        "faces_nearest_color_fallback": fallback_count,
        "semantic_masking": "NONE_LAMPS_GLASS_GRILLES_RETAINED",
        "colour_method": "original PCD RGB accumulated at UV loops; own-face mean for missing loops; nearest RGB only for unsampled faces",
    }
    return np.clip(colors, 0, 255).astype(np.uint8), stats


def _rasterize(payload, loop_colors, size=4096):
    faces = np.asarray(payload["faces"], np.int32)
    face_loops = np.asarray(payload["face_loop_indices"], np.int32)
    uv = np.asarray(payload["uv_per_loop"], np.float64)
    to_px, transform = _raster_transform(uv, size)
    px_all, py_all = to_px(uv[:, 0], uv[:, 1])
    points_all = np.rint(np.column_stack([px_all, py_all])).astype(np.int32)
    image = np.full((size, size, 4), 255, np.uint8)
    image[:, :, 3] = 0

    for fi, loops in enumerate(face_loops):
        pts = points_all[loops]
        x0 = max(0, int(pts[:, 0].min()))
        x1 = min(size - 1, int(pts[:, 0].max()))
        y0 = max(0, int(pts[:, 1].min()))
        y1 = min(size - 1, int(pts[:, 1].max()))
        if x1 < x0 or y1 < y0:
            continue
        p0, p1, p2 = pts.astype(np.float64)
        den = (p1[1] - p2[1]) * (p0[0] - p2[0]) + (p2[0] - p1[0]) * (p0[1] - p2[1])
        if abs(den) < 1e-8:
            continue
        xs = np.arange(x0, x1 + 1, dtype=np.float64) + 0.5
        ys = np.arange(y0, y1 + 1, dtype=np.float64) + 0.5
        gx, gy = np.meshgrid(xs, ys)
        w0 = ((p1[1] - p2[1]) * (gx - p2[0]) + (p2[0] - p1[0]) * (gy - p2[1])) / den
        w1 = ((p2[1] - p0[1]) * (gx - p2[0]) + (p0[0] - p2[0]) * (gy - p2[1])) / den
        w2 = 1.0 - w0 - w1
        inside = (w0 >= -1e-5) & (w1 >= -1e-5) & (w2 >= -1e-5)
        if not inside.any():
            continue
        colors = loop_colors[loops][:, ::-1].astype(np.float32)  # RGB -> BGR
        region = image[y0:y1 + 1, x0:x1 + 1]
        blended = (w0[..., None] * colors[0] + w1[..., None] * colors[1] + w2[..., None] * colors[2])
        region[inside, :3] = np.clip(blended[inside], 0, 255).astype(np.uint8)
        region[inside, 3] = 255

    # UV boundary segments from unordered UV-edge incidence.
    edge_count = defaultdict(int)
    edge_points = {}
    for loops in face_loops:
        for k in range(3):
            a, b = int(loops[k]), int(loops[(k + 1) % 3])
            ka = tuple(np.round(uv[a], 7)); kb = tuple(np.round(uv[b], 7))
            key = tuple(sorted([ka, kb]))
            edge_count[key] += 1
            edge_points[key] = (a, b)
    boundary = [edge_points[key] for key, count in edge_count.items() if count == 1]
    return image, points_all, boundary, transform


def export_panel_color_uv(name, method, run_dir, source_xyz, source_rgb, size=4096):
    work = run_dir / "04_uv" / name / method
    payload = json.loads((work / "blender_geometry_uv.json").read_text())
    vertices = np.asarray(payload["vertices"])
    # Candidate points only: spatial/temporal bbox restriction, not semantic filtering.
    lo, hi = vertices.min(0) - 0.08, vertices.max(0) + 0.08
    region = np.all((source_xyz >= lo) & (source_xyz <= hi), axis=1)
    xyz = source_xyz[region]
    rgb = source_rgb[region]
    loop_colors, stats = _accumulate_colors(payload, xyz, rgb)
    image, points, boundary, transform = _rasterize(payload, loop_colors, size)

    out = run_dir / "06_design" / "color_unwrapped"
    out.mkdir(parents=True, exist_ok=True)
    stem = f"{name}_{method}_PROVISIONAL"
    png = out / f"{stem}_color_uv.png"
    if not cv2.imwrite(str(png), image, [cv2.IMWRITE_PNG_COMPRESSION, 5]):
        raise RuntimeError(png)
    white = np.full_like(image[:, :, :3], 255)
    alpha = image[:, :, 3:4].astype(np.float32) / 255
    white = (image[:, :, :3] * alpha + white * (1 - alpha)).astype(np.uint8)
    preview = out / f"{stem}_preview.jpg"
    cv2.imwrite(str(preview), white, [cv2.IMWRITE_JPEG_QUALITY, 94])

    # Boundary overlay for visual inspection only.
    edges = white.copy()
    for a, b in boundary:
        cv2.line(edges, tuple(points[a]), tuple(points[b]), (30, 150, 70), 2, cv2.LINE_AA)
    cv2.imwrite(str(out / f"{stem}_edges.jpg"), edges, [cv2.IMWRITE_JPEG_QUALITY, 94])

    # Normalized-UV OBJ/MTL for Blender. uv_per_loop is already normalized.
    obj = out / f"{stem}_textured.obj"
    mtl = out / f"{stem}_textured.mtl"
    faces = np.asarray(payload["faces"])
    face_loops = np.asarray(payload["face_loop_indices"])
    uv = np.asarray(payload["uv_per_loop"])
    with obj.open("w") as f:
        f.write(f"mtllib {mtl.name}\n# Original scanned RGB; provisional UV; no semantic cut masks\n")
        for v in vertices:
            f.write(f"v {v[0]:.9f} {v[1]:.9f} {v[2]:.9f}\n")
        for t in uv:
            f.write(f"vt {t[0]:.9f} {t[1]:.9f}\n")
        f.write("usemtl original_point_colour\n")
        for face, loops in zip(faces, face_loops):
            f.write("f " + " ".join(f"{vi+1}/{li+1}" for vi, li in zip(face, loops)) + "\n")
    mtl.write_text(f"newmtl original_point_colour\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nmap_Kd {png.name}\n")

    # Embedded SVG with the same pixel transform and green UV boundaries.
    import re
    svg_paths = []
    for a, b in boundary:
        p, q = points[a], points[b]
        svg_paths.append(f"M{p[0]},{p[1]}L{q[0]},{q[1]}")
    b64 = base64.b64encode(png.read_bytes()).decode("ascii")
    mm_per_uv = None
    cal_path = run_dir / "05_calibration" / "dimension_calibration.json"
    if cal_path.is_file():
        cal = json.loads(cal_path.read_text())
        rec = next((p for p in cal["panels"] if p["name"] == name), None)
        if rec:
            mm_per_uv = rec.get("mm_per_uv_unit")
    width_mm = size / transform["pixels_per_uv"] * mm_per_uv if mm_per_uv else None
    width_attr = f'{width_mm:.3f}mm' if width_mm else f'{size}px'
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
           f'width="{width_attr}" height="{width_attr}" viewBox="0 0 {size} {size}">'
           f'<rect width="{size}" height="{size}" fill="white"/>'
           f'<image width="{size}" height="{size}" href="data:image/png;base64,{b64}" '
           f'xlink:href="data:image/png;base64,{b64}"/>'
           f'<g fill="none" stroke="#16834a" stroke-width="1.2" opacity="0.9">'
           + "".join(f'<path d="{d}"/>' for d in svg_paths) + '</g></svg>')
    svg_path = out / f"{stem}_color_uv.svg"
    svg_path.write_text(svg)
    stats.update({"name": name, "method": method, "png": str(png), "preview": str(preview),
                  "svg": str(svg_path), "obj": str(obj), "size": size,
                  "transparent_fraction": float(np.mean(image[:, :, 3] == 0)),
                  "uv_boundary_segments": len(boundary), "mm_per_uv": mm_per_uv})
    (out / f"{stem}_stats.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2))
    print(f"COLOR_UV {name:24s} faces={stats['faces_with_source_samples']}/{len(faces)} "
          f"fallback={fallback_count if (fallback_count := stats['faces_nearest_color_fallback']) else 0} "
          f"alpha={1-stats['transparent_fraction']:.3f}", flush=True)
    return stats
