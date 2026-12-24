"""UV geometry metrics and software-rendered layout/checker/heatmap previews."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np


def analyze_uv(payload: dict[str, Any]) -> dict[str, Any]:
    vertices = np.asarray(payload["vertices"], float)
    faces = np.asarray(payload["faces"], np.int64)
    uvs = np.asarray(payload["uv_per_loop"], float)
    face_loops = np.asarray(payload["face_loop_indices"], np.int64)
    loop_vertices = np.asarray(payload["loop_vertex_indices"], np.int64)

    tri3 = vertices[faces]
    area3 = np.linalg.norm(np.cross(tri3[:, 1] - tri3[:, 0], tri3[:, 2] - tri3[:, 0]), axis=1) / 2
    uv3 = uvs[face_loops]
    area2 = np.abs(np.cross(uv3[:, 1] - uv3[:, 0], uv3[:, 2] - uv3[:, 0])) / 2

    # Per-face affine Jacobian mapping 3D triangle edges to UV. Singular values
    # describe local length stretch; normalized UV scale is reported separately.
    stretch = np.ones(len(faces))
    compression = np.ones(len(faces))
    flip = np.zeros(len(faces), bool)
    valid = (area3 > 1e-12) & (area2 > 1e-14)
    ratios = np.sqrt(np.divide(area2, area3, out=np.zeros_like(area2), where=area3 > 1e-12))
    # Edge-based metric is robust to arbitrary global normalization: compare each
    # triangle's three UV/3D edge ratios, divided by its geometric mean scale.
    edge3 = np.stack([
        np.linalg.norm(tri3[:, 1] - tri3[:, 0], axis=1),
        np.linalg.norm(tri3[:, 2] - tri3[:, 1], axis=1),
        np.linalg.norm(tri3[:, 0] - tri3[:, 2], axis=1),
    ], axis=1)
    edge2 = np.stack([
        np.linalg.norm(uv3[:, 1] - uv3[:, 0], axis=1),
        np.linalg.norm(uv3[:, 2] - uv3[:, 1], axis=1),
        np.linalg.norm(uv3[:, 0] - uv3[:, 2], axis=1),
    ], axis=1)
    er = np.divide(edge2, edge3, out=np.zeros_like(edge2), where=edge3 > 1e-10)
    scale = np.exp(np.mean(np.log(np.maximum(er, 1e-12)), axis=1))
    normalized_er = er / np.maximum(scale[:, None], 1e-12)
    max_stretch = normalized_er.max(axis=1)
    min_stretch = normalized_er.min(axis=1)
    signed2 = np.cross(uv3[:, 1] - uv3[:, 0], uv3[:, 2] - uv3[:, 0])
    flip = signed2 < 0

    def stats(x):
        x = np.asarray(x)[np.isfinite(x)]
        if not len(x):
            return {}
        return {f"p{q}": float(np.percentile(x, q)) for q in [50, 90, 95, 99]} | {
            "min": float(x.min()), "max": float(x.max()), "mean": float(x.mean())}

    # UV island count: union faces sharing any UV loop edge with matching UV endpoints.
    # Simpler and conservative: count connected regions by shared exact loop UV coordinates.
    # Blender splits UVs at seams, so face adjacency through identical UV positions is sufficient.
    parent = np.arange(len(faces))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    uv_key = np.round(uvs, 7)
    # Map each geometric edge's two loop UV keys to faces.
    from collections import defaultdict
    edge_map: dict[tuple, list[int]] = defaultdict(list)
    for fi, loops in enumerate(face_loops):
        for k in range(3):
            a = tuple(uv_key[loops[k]])
            b = tuple(uv_key[loops[(k + 1) % 3]])
            key = tuple(sorted([a, b]))
            edge_map[key].append(fi)
    for adjacent in edge_map.values():
        for other in adjacent[1:]:
            union(adjacent[0], other)
    roots = {find(i) for i in range(len(faces))}

    return {
        "status": "COMPLETED",
        "faces": int(len(faces)),
        "vertices_3d": int(len(vertices)),
        "uv_loops": int(len(uvs)),
        "uv_islands_estimate": int(len(roots)),
        "area_3d_m2": float(area3.sum()),
        "area_uv_normalized": float(area2.sum()),
        "uv_area_ratio_median_per_m2": float(np.median(ratios[valid])) if valid.any() else None,
        "zero_3d_area_faces": int(np.sum(area3 <= 1e-12)),
        "zero_uv_area_faces": int(np.sum(area2 <= 1e-14)),
        "flipped_uv_faces": int(flip.sum()),
        "flipped_uv_faces_percent": float(np.mean(flip) * 100),
        "relative_edge_stretch": stats(max_stretch[valid]),
        "relative_edge_compression": stats(min_stretch[valid]),
        "severe_stretch_faces_gt_1p5": int(np.sum(max_stretch > 1.5)),
        "severe_compression_faces_lt_0p67": int(np.sum(min_stretch < 0.67)),
        "normalization_note": "UV coordinates are normalized by Blender; edge metrics are divided by each triangle geometric-mean UV/3D scale. Millimetre calibration is separate.",
        "_arrays": {"max_stretch": max_stretch, "min_stretch": min_stretch, "flip": flip, "area3": area3},
    }


def _uv_to_pixel(uv, size=2048, margin=70):
    uv = np.asarray(uv)
    umin, vmin = uv.min(axis=0)
    umax, vmax = uv.max(axis=0)
    span = max(umax - umin, vmax - vmin, 1e-9)
    scale = (size - 2 * margin) / span
    px = margin + (uv[:, 0] - (umin + umax) / 2) * scale + (size - 2 * margin) / 2
    py = size - margin - ((uv[:, 1] - (vmin + vmax) / 2) * scale + (size - 2 * margin) / 2)
    return np.column_stack([px, py]).astype(np.int32), (umin, vmin, umax, vmax)


def render_uv_assets(payload: dict, metrics: dict, out_dir: Path, name: str) -> None:
    uvs = np.asarray(payload["uv_per_loop"], float)
    faces = np.asarray(payload["face_loop_indices"], np.int64)
    px, bounds = _uv_to_pixel(uvs)
    size = 2048
    layout = np.full((size, size, 3), 255, np.uint8)
    for face in faces:
        pts = px[face].reshape(-1, 1, 2)
        cv2.polylines(layout, [pts], True, (35, 35, 35), 1, cv2.LINE_AA)
    cv2.imwrite(str(out_dir / "uv_layout.png"), layout)

    # SVG uses normalized UV units with mm-independent viewBox; physical mm are exported later.
    paths = []
    for face in faces:
        pts = uvs[face]
        d = "M" + "L".join(f"{x:.7f},{1-y:.7f}" for x, y in pts) + "Z"
        paths.append(d)
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="210mm" viewBox="0 0 1 1">'
           f'<rect width="1" height="1" fill="white"/><g fill="none" stroke="#222" stroke-width="0.0007">'
           + "".join(f'<path d="{d}"/>' for d in paths) + "</g></svg>")
    (out_dir / "uv_layout.svg").write_text(svg)

    # Checkerboard in UV space, clipped to each UV triangle.
    checker = np.full((size, size, 3), 245, np.uint8)
    cell = 64
    yy, xx = np.mgrid[0:size, 0:size]
    pattern = (((xx // cell) + (yy // cell)) % 2 == 0)
    checker[pattern] = (205, 215, 225)
    mask = np.zeros((size, size), np.uint8)
    stretch = metrics["_arrays"]["max_stretch"]
    heat = np.full((size, size, 3), 255, np.uint8)
    for fi, face in enumerate(faces):
        pts = px[face].reshape(-1, 1, 2)
        cv2.fillPoly(mask, [pts], 255)
        value = float(np.clip((stretch[fi] - 0.8) / 1.2, 0, 1))
        color = (int(40 * (1 - value)), int(220 * (1 - value)), int(40 + 200 * value))
        cv2.fillPoly(heat, [pts], color)
    checker[mask == 0] = 255
    cv2.imwrite(str(out_dir / "checker.png"), checker)
    heat[mask == 0] = 255
    cv2.imwrite(str(out_dir / "stretch_heatmap.png"), heat)
    # A compact three-panel diagnostic image.
    small = [cv2.resize(im, (700, 700), interpolation=cv2.INTER_AREA) for im in [layout, checker, heat]]
    sheet = np.hstack(small)
    cv2.putText(sheet, "UV layout", (20, 35), cv2.FONT_HERSHEY_SIMPLEX, .8, (20, 20, 20), 2)
    cv2.putText(sheet, "Checker", (720, 35), cv2.FONT_HERSHEY_SIMPLEX, .8, (20, 20, 20), 2)
    cv2.putText(sheet, "Relative stretch heat", (1420, 35), cv2.FONT_HERSHEY_SIMPLEX, .8, (20, 20, 20), 2)
    cv2.imwrite(str(out_dir / "uv_diagnostic_overview.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 92])
