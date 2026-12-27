"""Cross-section overlays for checking feature shrinkage (not beauty renders)."""

from __future__ import annotations

from pathlib import Path
import cv2
import numpy as np
import open3d as o3d


def draw_sections(run_b: Path, raw_centered: np.ndarray, out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    meshes = {}
    for k in [0, 3, 8]:
        p = run_b / "02_stageB" / f"smooth_{k}" / f"mesh_smooth_{k}.ply"
        if p.is_file():
            m = o3d.io.read_triangle_mesh(str(p))
            meshes[f"Taubin {k}"] = (np.asarray(m.vertices), np.asarray(m.triangles))
    for yc in [-1.43, -0.55, 0.35, 1.53]:
        # Raw outer-side slab, x+ only.
        raw = raw_centered[(np.abs(raw_centered[:, 1] - yc) < 0.012) & (raw_centered[:, 0] > 0.4)]
        W, H = 1200, 800
        y0, y1 = 0.35, 1.15
        z0, z1 = -0.1, 1.6
        img = np.full((H, W, 3), 255, np.uint8)

        def project(y, z):
            px = int(60 + (y - y0) / (y1 - y0) * (W - 120))
            py = int(H - 70 - (z - z0) / (z1 - z0) * (H - 130))
            return px, py

        for z in np.arange(0, 1.61, .2):
            a, b = project(y0, z), project(y1, z)
            cv2.line(img, a, b, (225, 225, 225), 1)
            cv2.putText(img, f"{z:.1f}m", (8, a[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, .45, (90, 90, 90), 1)
        for y in np.arange(0.4, 1.11, .1):
            a, b = project(y, z0), project(y, z1)
            cv2.line(img, a, b, (230, 230, 230), 1)
        if len(raw):
            px = np.array([project(x, z) for x, z in raw[:, [0, 2]]])
            for x, y in px[::2]:
                if 0 <= x < W and 0 <= y < H:
                    img[y, x] = (120, 120, 120)
        colors = {"Taubin 0": (30, 30, 30), "Taubin 3": (40, 150, 60), "Taubin 8": (40, 60, 220)}
        for label, (vertices, faces) in meshes.items():
            # Intersect triangles with plane y=yc approximately by selecting vertices
            # in a very thin slab; this is an overlay diagnostic, not exact section solver.
            sel = np.abs(vertices[:, 1] - yc) < 0.006
            pts = vertices[sel & (vertices[:, 0] > .4)]
            if len(pts):
                px = np.array([project(x, z) for x, z in pts[:, [0, 2]]])
                for x, y in px[::2]:
                    if 0 <= x < W and 0 <= y < H:
                        cv2.circle(img, (x, y), 1, colors[label], -1)
        cv2.putText(img, f"Y={yc:.2f}m X-Z section: raw grey, 0 black, 3 green, 8 red", (45, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (20, 20, 20), 1, cv2.LINE_AA)
        cv2.imwrite(str(out_dir / f"section_y_{yc:+.2f}.png"), img)
