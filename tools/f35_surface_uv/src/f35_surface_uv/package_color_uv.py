"""Validate and package the colour-first UV delivery."""

from __future__ import annotations

import json
import zipfile
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


def main(run_dir: Path):
    out = run_dir / "06_design" / "color_unwrapped"
    manifest = json.loads((out / "color_uv_manifest.json").read_text())
    checks = []
    pdf_pages = []
    for item in manifest:
        name = item["name"]
        png = Path(item["png"])
        svg = Path(item["svg"])
        obj = Path(item["obj"])
        mtl = obj.with_suffix(".mtl")
        for label, path in [("png", png), ("svg", svg), ("obj", obj), ("mtl", mtl),
                            ("preview", Path(item["preview"])), ("edges", out / f"{name}_{item['method']}_PROVISIONAL_edges.jpg")]:
            checks.append({"panel": name, "file": label, "ok": path.is_file() and path.stat().st_size > 100})
        image = cv2.imread(str(png), cv2.IMREAD_UNCHANGED)
        checks.append({"panel": name, "file": "png_4096_rgba",
                       "ok": image is not None and image.shape == (4096, 4096, 4) and int((image[:, :, 3] > 0).sum()) > 10000})
        if image is not None:
            # Every rasterized UV triangle should have opaque colour. Transparent
            # pixels outside triangles are expected and not a semantic mask.
            checks.append({"panel": name, "file": "nonempty_colour",
                           "ok": float(np.mean(image[:, :, 3] > 0)) > 0.01})
        mtl_text = mtl.read_text()
        checks.append({"panel": name, "file": "mtl_texture_reference",
                       "ok": png.name in mtl_text and "map_Kd" in mtl_text})
        preview = Image.open(item["preview"]).convert("RGB")
        preview.thumbnail((1800, 1800), Image.Resampling.LANCZOS)
        page = Image.new("RGB", (1900, 2000), "white")
        page.paste(preview, ((1900 - preview.width) // 2, 130))
        from PIL import ImageDraw, ImageFont
        draw = ImageDraw.Draw(page)
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 38)
        small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 25)
        draw.text((50, 35), f"{name} | {item['method']}", font=font, fill=(20, 20, 20))
        draw.text((50, 88), "Original point colours in UV - no lamp/glass/grille mask - NOT FINAL CUT", font=small, fill=(180, 40, 40))
        pdf_pages.append(page)

    report = {"checks_total": len(checks), "checks_failed": sum(not c["ok"] for c in checks),
              "failed": [c for c in checks if not c["ok"]], "panels": len(manifest),
              "semantic_masking": "NONE", "resolution": "4096x4096 per panel"}
    (out / "color_uv_validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    if pdf_pages:
        pdf = out / "ALL_PANELS_color_uv.pdf"
        pdf_pages[0].save(pdf, "PDF", save_all=True, append_images=pdf_pages[1:], resolution=150)
    zip_path = run_dir.parent / "F35_color_UV_for_manual_crop.zip"
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED, compresslevel=5) as z:
        for f in sorted(out.rglob("*")):
            if f.is_file():
                z.write(f, Path("color_unwrapped") / f.relative_to(out))
    with zipfile.ZipFile(zip_path) as z:
        assert z.testzip() is None
    print(json.dumps({k: v for k, v in report.items() if k != "failed"}, indent=2))
    print("ZIP", zip_path, zip_path.stat().st_size)


if __name__ == "__main__":
    main(Path("/home/ywj/git/Super-LIVO/output/f35_surface_uv/full_cd_v2_20261216"))
