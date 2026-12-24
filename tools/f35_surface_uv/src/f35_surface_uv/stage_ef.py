"""Stage E/F: provisional millimetre calibration and design reference sheets."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import open3d as o3d
import yaml
from scipy.spatial import cKDTree


def _load_uv(work: Path):
    payload = json.loads((work / "blender_geometry_uv.json").read_text())
    metrics = json.loads((work / "uv_metrics.json").read_text())
    return payload, metrics


def run_stage_ef(config: dict, run_dir: Path) -> dict:
    uv_manifest_path = run_dir / "04_uv" / "uv_manifest.json"
    uv_manifest = json.loads(uv_manifest_path.read_text())
    cal_dir = run_dir / "05_calibration"
    mm_dir = cal_dir / "panel_uv_mm"
    design_dir = run_dir / "06_design"
    mm_dir.mkdir(parents=True, exist_ok=True)
    design_dir.mkdir(parents=True, exist_ok=True)
    measured_path = Path(config["stage_e"]["measured_dimensions_file"])
    if not measured_path.is_absolute():
        measured_path = Path(__file__).resolve().parents[2] / measured_path
    measured = yaml.safe_load(measured_path.read_text())
    # Original scanned RGB is transferred to panel vertices only for location reference.
    source_pcd = o3d.io.read_point_cloud("/home/ywj/F35.pcd")
    source_xyz = np.asarray(source_pcd.points) - np.array([4.01736056804657, 0.1688086986541748, -0.4665210247039795])
    source_rgb = np.rint(np.asarray(source_pcd.colors) * 255).astype(np.uint8)
    color_tree = cKDTree(source_xyz)
    measured_available = measured.get(measured.get("orientation", {}).get("first_panel", "front_door_xplus"), {})
    real_door_width = measured_available.get("width_mm") if isinstance(measured_available, dict) else None

    calibration = {
        "status": "PROVISIONAL_NOT_MEASURED" if real_door_width is None else "MEASURED_PARTIAL",
        "warning": "No complete per-panel physical measurements supplied. Area-equivalent scan-scale calibration only; not final production dimensions.",
        "measured_dimensions": measured,
        "panels": [],
    }
    print_template = {"status": "DESIGN_REFERENCE_NOT_FINAL_CUT", "bleed_mm": None,
                      "wrapping_mm": None, "overlap_mm": None, "panels": []}

    for panel in uv_manifest["panels"]:
        name = panel["name"]
        methods = panel.get("methods", {})
        valid = {m: r for m, r in methods.items() if r.get("status") == "COMPLETED"}
        if not valid:
            calibration["panels"].append({"name": name, "status": "NO_VALID_UV"})
            continue
        # Prefer fewer flips, then lower P95 stretch; never hide either metric.
        def score(item):
            m, r = item
            return (r["flipped_uv_faces"], r["relative_edge_stretch"]["p95"])
        method, metrics = min(valid.items(), key=score)
        work = run_dir / "04_uv" / name / method
        payload, metrics_disk = _load_uv(work)
        uvs = np.asarray(payload["uv_per_loop"], float)
        area3 = metrics["area_3d_m2"]
        area_uv = metrics["area_uv_normalized"]
        # Uniform area-equivalent scale. Preserve normalized UV separately in JSON.
        units_per_uv_m = np.sqrt(area_uv / max(area3, 1e-12))
        mm_per_uv = 1000.0 / units_per_uv_m
        uv_mm = uvs * mm_per_uv
        uv_min = uv_mm.min(axis=0)
        uv_max = uv_mm.max(axis=0)
        uv_size = uv_max - uv_min
        face_loops = np.asarray(payload["face_loop_indices"])
        vertices3 = np.asarray(payload["vertices"])
        faces3 = np.asarray(payload["faces"])
        np.savez_compressed(mm_dir / f"{name}_{method}_uv_mm.npz",
                            uv_normalized=uvs, uv_mm=uv_mm,
                            face_loop_indices=face_loops,
                            vertices_3d=vertices3, faces=faces3)
        # Metric OBJ: original 3D coordinates in metres, UV coordinates in millimetres.
        with (mm_dir / f"{name}_{method}_uv_mm.obj").open("w") as f:
            f.write(f"# {name}; 3D coordinates metres; vt millimetres; PROVISIONAL scan-scale calibration\n")
            for v in vertices3:
                f.write(f"v {v[0]:.9f} {v[1]:.9f} {v[2]:.9f}\n")
            for uv in uv_mm:
                f.write(f"vt {uv[0]:.6f} {uv[1]:.6f}\n")
            for face, loops in zip(faces3, face_loops):
                f.write("f " + " ".join(f"{vi+1}/{li+1}" for vi, li in zip(face, loops)) + "\n")
        # Physical-unit SVG: width/height in mm, coordinates translated to positive mm.
        uv2 = uv_mm - uv_min
        paths = []
        for loops in face_loops:
            pts = uv2[loops]
            paths.append("M" + "L".join(f"{x:.3f},{y:.3f}" for x, y in pts) + "Z")
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{uv_size[0]:.2f}mm" height="{uv_size[1]:.2f}mm" '
               f'viewBox="0 0 {uv_size[0]:.2f} {uv_size[1]:.2f}"><desc>PROVISIONAL area-equivalent scan scale; not final cut</desc>'
               f'<rect width="100%" height="100%" fill="white"/><g fill="none" stroke="#16834a" stroke-width="0.35">'
               + "".join(f'<path d="{d}"/>' for d in paths) + '</g></svg>')
        (mm_dir / f"{name}_{method}_uv_mm.svg").write_text(svg)

        # Rasterize original vertex colours into normalized UV space. Each UV triangle
        # is filled with its mean colour; gaps between samples remain visible at 50 DPI.
        _, nearest = color_tree.query(vertices3, k=1, workers=4)
        vertex_rgb = source_rgb[nearest]
        tex_size = 2048
        uv01 = uvs.copy()
        umin, vmin = uv01.min(axis=0)
        uspan = max(np.ptp(uv01[:, 0]), np.ptp(uv01[:, 1]), 1e-9)
        # Preserve the actual normalized UV coordinates; only fit a square viewport.
        px = np.rint(40 + (uv01[:, 0] - umin) / uspan * (tex_size - 80)).astype(int)
        py = np.rint(tex_size - 40 - (uv01[:, 1] - vmin) / uspan * (tex_size - 80)).astype(int)
        material = np.full((tex_size, tex_size, 4), 255, np.uint8)
        material[:, :, 3] = 0
        loop_vertices = np.asarray(payload["loop_vertex_indices"])
        face_colors = vertex_rgb[loop_vertices[face_loops]].mean(axis=1)
        # Quantize only the preview colour; source RGB itself is unchanged.
        color_bins = (face_colors // 8).astype(np.uint8)
        packed = (color_bins[:, 0].astype(np.int32) << 10) | (color_bins[:, 1].astype(np.int32) << 5) | color_bins[:, 2]
        polygons = [np.column_stack([px[loops], py[loops]]).reshape(-1, 1, 2) for loops in face_loops]
        for key in np.unique(packed):
            bgr = face_colors[packed == key].mean(axis=0)
            color = (int(bgr[2]), int(bgr[1]), int(bgr[0]), 255)
            cv2.fillPoly(material, [polygons[i] for i in np.flatnonzero(packed == key)],
                         color, lineType=cv2.LINE_AA)
        material_path = mm_dir / f"{name}_{method}_material_uv.png"
        cv2.imwrite(str(material_path), material)
        panel_cal = {
            "name": name, "selected_method": method,
            "calibration_type": "AREA_EQUIVALENT_SCAN_SCALE_PROVISIONAL",
            "mm_per_uv_unit": float(mm_per_uv),
            "uv_bbox_width_mm": float(uv_size[0]), "uv_bbox_height_mm": float(uv_size[1]),
            "area_3d_m2": area3, "area_uv_normalized": area_uv,
            "island_count": metrics["uv_islands_estimate"],
            "flipped_faces": metrics["flipped_uv_faces"],
            "stretch_p95": metrics["relative_edge_stretch"]["p95"],
            "real_measurement_used": False,
        }
        calibration["panels"].append(panel_cal)
        print_template["panels"].append({**panel_cal,
            "uv_layout_png": str(work / "uv_layout.png"),
            "checker_png": str(work / "checker.png"),
            "stretch_heatmap_png": str(work / "stretch_heatmap.png"),
            "uv_layout_svg": str(work / "uv_layout.svg"),
            "material_uv_png": str(material_path),
            "diagnostic_jpg": str(work / "uv_diagnostic_overview.jpg"),
        })

        # Individual design sheet with actual millimetre scale bar and orientation.
        W, H = 1800, 1300
        sheet = np.full((H, W, 3), 255, np.uint8)
        layout = cv2.imread(str(work / "uv_layout.png"))
        if layout is not None:
            scale = min(1250 / layout.shape[1], 900 / layout.shape[0])
            rs = cv2.resize(layout, (int(layout.shape[1]*scale), int(layout.shape[0]*scale)), interpolation=cv2.INTER_AREA)
            x = (W-rs.shape[1])//2; y = 170
            sheet[y:y+rs.shape[0], x:x+rs.shape[1]] = rs
        cv2.putText(sheet, f"{name} | {method} | PROVISIONAL UV REFERENCE", (50, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, .9, (20, 20, 20), 2, cv2.LINE_AA)
        text = f"UV bbox {uv_size[0]:.0f} x {uv_size[1]:.0f} mm; islands {metrics['uv_islands_estimate']}; flips {metrics['flipped_uv_faces']}"
        cv2.putText(sheet, text, (50, 105), cv2.FONT_HERSHEY_SIMPLEX, .65, (30, 30, 30), 1, cv2.LINE_AA)
        cv2.putText(sheet, "NOT FINAL CUT - scan-scale calibration, verify on vehicle", (50, 140),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (30, 30, 190), 1, cv2.LINE_AA)
        # 500 mm bar in sheet coordinates derived from UV pixel size.
        bar_px = max(30, int(500 / max(uv_size[0], 1) * 1000))
        bar_px = min(bar_px, 500)
        cv2.line(sheet, (60, 1190), (60+bar_px, 1190), (120, 60, 180), 4)
        cv2.putText(sheet, "500 mm REFERENCE (use SVG/NPZ for numerical scale)", (60, 1230),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (90, 40, 140), 1, cv2.LINE_AA)
        cv2.imwrite(str(design_dir / f"{name}_design_reference.png"), sheet)

    (cal_dir / "dimension_calibration.json").write_text(json.dumps(calibration, ensure_ascii=False, indent=2))
    md = ["# 尺寸标定报告", "", f"状态：**{calibration['status']}**", "",
          "未提供完整实车测量值。以下毫米尺寸由扫描网格三维面积与归一化 UV 面积做统一面积等效标定，只用于流程验证和设计定位，不是施工尺寸。", "",
          "| 面板 | 方法 | UV宽 mm | UV高 mm | 3D面积 m² | 岛 | 翻转面 | 拉伸P95 |",
          "|---|---|---:|---:|---:|---:|---:|---:|"]
    for p in calibration["panels"]:
        if p.get("status") == "NO_VALID_UV":
            md.append(f"| {p['name']} | - | - | - | - | - | - | - |")
        else:
            md.append(f"| {p['name']} | {p['selected_method']} | {p['uv_bbox_width_mm']:.0f} | {p['uv_bbox_height_mm']:.0f} | {p['area_3d_m2']:.3f} | {p['island_count']} | {p['flipped_faces']} | {p['stretch_p95']:.3f} |")
    (cal_dir / "dimension_report.md").write_text("\n".join(md))
    (design_dir / "print_template_manifest.json").write_text(json.dumps(print_template, ensure_ascii=False, indent=2))

    # Contact sheet of all generated design references.
    images = []
    for p in print_template["panels"]:
        f = design_dir / f"{p['name']}_design_reference.png"
        if f.is_file():
            im = cv2.imread(str(f)); im = cv2.resize(im, (600, 433), interpolation=cv2.INTER_AREA)
            images.append(im)
    if images:
        cols = 3
        rows = []
        for i in range(0, len(images), cols):
            row = images[i:i+cols]
            while len(row) < cols: row.append(np.full_like(images[0], 255))
            rows.append(np.hstack(row))
        cv2.imwrite(str(design_dir / "all_panels_contact_sheet.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 92])
    return calibration
