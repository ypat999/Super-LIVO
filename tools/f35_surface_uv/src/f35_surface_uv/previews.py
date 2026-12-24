"""Small deterministic point-cloud projections for data audit only."""

from __future__ import annotations

from pathlib import Path
import numpy as np
import cv2


def render_orthographic_views(
    xyz: np.ndarray,
    rgb: np.ndarray | None,
    output_path: Path,
    translation_m: np.ndarray | None = None,
) -> None:
    points = xyz.copy()
    if translation_m is not None:
        points -= np.asarray(translation_m)
    colors = rgb if rgb is not None else np.full((len(points), 3), 160, np.uint8)
    views = [
        ("X+ side / horizontal +Y, vertical Z", (1, 0, 0), (0, 0, 1)),
        ("X- side / horizontal +Y, vertical Z", (-1, 0, 0), (0, 0, 1)),
        ("Y+ front / horizontal -X, vertical Z", (0, 1, 0), (0, 0, 1)),
        ("Y- rear / horizontal +X, vertical Z", (0, -1, 0), (0, 0, 1)),
        ("Top / horizontal X, vertical Y", (0, 0, 1), (0, 1, 0)),
        ("Isometric diagnostic", (1, -1, 0.65), (0, 0, 1)),
    ]
    tiles = []
    for title, direction, up in views:
        direction = np.asarray(direction, float)
        direction /= np.linalg.norm(direction)
        up = np.asarray(up, float)
        up -= direction * np.dot(up, direction)
        up /= np.linalg.norm(up)
        right = np.cross(up, direction)
        uu, vv, depth = points @ right, points @ up, points @ direction
        umin, umax = np.percentile(uu, [0.02, 99.98])
        vmin, vmax = np.percentile(vv, [0.02, 99.98])
        span_u, span_v = max(umax - umin, 0.1), max(vmax - vmin, 0.1)
        scale = min(1250 / span_u, 620 / span_v)
        width = int(span_u * scale) + 70
        height = int(span_v * scale) + 100
        px = np.rint(35 + (uu - umin) * scale).astype(np.int32)
        py = np.rint(35 + (vmax - vv) * scale).astype(np.int32)
        valid = (px >= 0) & (px < width) & (py >= 0) & (py < height)
        px, py, depth, color = px[valid], py[valid], depth[valid], colors[valid]
        order = np.argsort(depth, kind="stable")
        px, py, color = px[order], py[order], color[order]
        image = np.full((height, width, 3), 242, np.uint8)
        image[py, px] = color[:, ::-1]
        cv2.rectangle(image, (0, 0), (width, 30), (255, 255, 255), -1)
        cv2.putText(image, title, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1, cv2.LINE_AA)
        bar = int(0.5 * scale)
        cv2.line(image, (width - bar - 25, height - 20), (width - 25, height - 20), (20, 20, 20), 2)
        cv2.putText(image, "0.5 m", (width - bar - 25, height - 28), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1, cv2.LINE_AA)
        tile_w, tile_h = 1000, 590
        resized_scale = min((tile_w - 12) / width, (tile_h - 12) / height)
        resized = cv2.resize(image, (max(1, int(width * resized_scale)), max(1, int(height * resized_scale))), interpolation=cv2.INTER_AREA)
        tile = np.full((tile_h, tile_w, 3), 250, np.uint8)
        x = (tile_w - resized.shape[1]) // 2
        y = (tile_h - resized.shape[0]) // 2
        tile[y:y + resized.shape[0], x:x + resized.shape[1]] = resized
        tiles.append(tile)
    while len(tiles) % 2:
        tiles.append(np.full_like(tiles[0], 250))
    rows = [np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)]
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 93])
