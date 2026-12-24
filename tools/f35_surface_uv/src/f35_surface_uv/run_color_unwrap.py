"""Batch entry point for colour-first UV delivery."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from .color_unwrap import export_panel_color_uv
from .io_pcd import read_pcd
from .point_texture import TRANSLATION


def main(run_dir: Path):
    cal = json.loads((run_dir / "05_calibration/dimension_calibration.json").read_text())
    pcd = read_pcd("/home/ywj/F35.pcd")
    xyz = pcd.xyz - TRANSLATION
    manifest = []
    for panel in cal["panels"]:
        if panel.get("status") == "NO_VALID_UV":
            continue
        stats = export_panel_color_uv(
            panel["name"], panel["selected_method"], run_dir, xyz, pcd.rgb, size=4096)
        manifest.append(stats)
    out = run_dir / "06_design/color_unwrapped"
    (out / "color_uv_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2))

    # Contact sheet with white background and panel labels.
    tiles = []
    for item in manifest:
        image = cv2.imread(item["preview"])
        if image is None:
            continue
        image = cv2.resize(image, (640, 640), interpolation=cv2.INTER_AREA)
        cv2.rectangle(image, (0, 0), (640, 34), (255, 255, 255), -1)
        cv2.putText(image, item["name"], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, .62, (20, 20, 20), 1, cv2.LINE_AA)
        tiles.append(image)
    cols = 3
    rows = []
    for i in range(0, len(tiles), cols):
        row = tiles[i:i + cols]
        while len(row) < cols:
            row.append(np.full((640, 640, 3), 255, np.uint8))
        rows.append(np.hstack(row))
    if rows:
        cv2.imwrite(str(out / "ALL_PANELS_color_uv_contact_sheet.jpg"), np.vstack(rows),
                    [cv2.IMWRITE_JPEG_QUALITY, 94])
    print("COLOR_UV_ALL_DONE", len(manifest))


if __name__ == "__main__":
    main(Path("/home/ywj/git/Super-LIVO/output/f35_surface_uv/full_cd_v2_20261216"))
