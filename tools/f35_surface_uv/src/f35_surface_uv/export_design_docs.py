"""Export standard F-stage design sheets from existing calibrated UV artifacts."""

from __future__ import annotations

import base64
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


def export_design_documents(run_dir: Path) -> None:
    design = run_dir / "06_design"
    mm = run_dir / "05_calibration" / "panel_uv_mm"
    cal = json.loads((run_dir / "05_calibration" / "dimension_calibration.json").read_text())
    manifest = json.loads((design / "print_template_manifest.json").read_text())
    entries = {p["name"]: p for p in manifest["panels"]}
    pdf_pages = []

    for panel in cal["panels"]:
        name = panel["name"]
        if panel.get("status") == "NO_VALID_UV":
            continue
        method = panel["selected_method"]
        entry = entries[name]
        payload = json.loads((run_dir / "04_uv" / name / method / "blender_geometry_uv.json").read_text())
        loops = np.asarray(payload["face_loop_indices"])
        uv = np.asarray(payload["uv_per_loop"])
        # Use the same area-equivalent millimetre scale as the OBJ/NPZ.
        uv_mm = uv * panel["mm_per_uv_unit"]
        umin, vmin = uv_mm.min(axis=0)
        uv_mm -= np.array([umin, vmin])
        w, h = panel["uv_bbox_width_mm"], panel["uv_bbox_height_mm"]
        scale = min(285.0 / max(w, 1), 170.0 / max(h, 1))
        page_w, page_h = 420.0, 297.0
        ox = 30.0 + (285.0 - w * scale) / 2
        oy = 105.0 + (170.0 - h * scale) / 2
        paths = []
        for face in loops:
            pts = uv_mm[face] * scale
            coords = []
            for x, y in pts:
                coords.append(f"{ox+x:.3f},{oy+h*scale-y:.3f}")
            paths.append("M" + "L".join(coords) + "Z")
        material = mm / f"{name}_{method}_material_uv.png"
        image_b64 = base64.b64encode(material.read_bytes()).decode("ascii")
        # Material image covers the normalized UV square; fit the actual UV bbox via
        # the same transform as polygons. It is a reference texture, not production art.
        svg = f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink"
 width="420mm" height="297mm" viewBox="0 0 420 297">
<desc>PROVISIONAL design reference. Page is fitted, not 1:1. Use *_uv_mm.svg for metric geometry.</desc>
<rect width="420" height="297" fill="white"/>
<g font-family="Arial, Helvetica, sans-serif">
<text x="25" y="28" font-size="11" font-weight="bold">{name} | {method}</text>
<text x="25" y="45" font-size="7">PROVISIONAL SCAN-SCALE UV / NOT FINAL CUT / direction: xplus/xminus unconfirmed</text>
<text x="25" y="58" font-size="7">UV bbox {w:.0f} x {h:.0f} mm | islands {panel['island_count']} | flips {panel['flipped_faces']} | stretch P95 {panel['stretch_p95']:.3f}</text>
<text x="25" y="71" font-size="7">Page scale 1:{1/scale:.2f}; use separate millimetre SVG/OBJ for numerical 1:1 geometry.</text>
</g>
<g transform="translate({ox:.3f},{oy+h*scale:.3f}) scale({scale:.6f},-{scale:.6f})">
    <image x="{-40/1968*np.ptp(uv[:,0])*panel['mm_per_uv_unit']:.3f}"
      y="{-40/1968*max(np.ptp(uv[:,0]),np.ptp(uv[:,1]))*panel['mm_per_uv_unit']:.3f}"
      width="{max(np.ptp(uv[:,0]),np.ptp(uv[:,1]))*panel['mm_per_uv_unit']:.3f}"
      height="{max(np.ptp(uv[:,0]),np.ptp(uv[:,1]))*panel['mm_per_uv_unit']:.3f}"
      preserveAspectRatio="none"
      href="data:image/png;base64,{image_b64}" xlink:href="data:image/png;base64,{image_b64}" opacity="0.82"/>
</g>
<g fill="none" stroke="#16834a" stroke-width="0.25">
{''.join(f'<path d="{d}"/>' for d in paths)}
</g>
<g stroke="#7b3fb3" fill="#7b3fb3" font-family="Arial" font-size="6">
<line x1="30" y1="270" x2="{30+500*scale:.3f}" y2="270" stroke-width="0.8"/>
<text x="30" y="282">500 mm at this page scale ({500*scale:.1f} mm on paper)</text>
</g>
</svg>'''
        panel_dir = design / name
        panel_dir.mkdir(exist_ok=True)
        (panel_dir / "panel_design_template.svg").write_text(svg)
        # Reuse the raster design sheet already checked visually for the PNG standard name.
        source_png = design / f"{name}_design_reference.png"
        if source_png.is_file():
            image = Image.open(source_png).convert("RGB")
            image.save(panel_dir / "panel_design_template.png")
            pdf_pages.append(image)

    if pdf_pages:
        pdf_path = design / "panel_design_template.pdf"
        first, rest = pdf_pages[0], pdf_pages[1:]
        first.save(pdf_path, "PDF", save_all=True, append_images=rest, resolution=150.0,
                   title="F35 provisional UV design references - not final cut")
        # Root-level standard-name PNG is the existing all-panel contact sheet.
        contact = design / "all_panels_contact_sheet.jpg"
        if contact.is_file():
            Image.open(contact).convert("RGB").save(design / "panel_design_template.png")
        print("DESIGN_DOCS", len(pdf_pages), "pages", pdf_path)


if __name__ == "__main__":
    export_design_documents(Path("/home/ywj/git/Super-LIVO/output/f35_surface_uv/full_cd_v2_20261216"))
