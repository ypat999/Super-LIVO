"""Independent output verification and final summary generation."""

from __future__ import annotations

import json
import math
import zipfile
from pathlib import Path

import numpy as np
import trimesh
import xml.etree.ElementTree as ET


def validate_run(run_dir: Path) -> dict:
    checks = []

    def check(name: str, ok: bool, detail: str = ""):
        checks.append({"name": name, "ok": bool(ok), "detail": detail})

    panel_manifest_path = run_dir / "03_panels" / "panel_manifest.json"
    uv_manifest_path = run_dir / "04_uv" / "uv_manifest.json"
    cal_path = run_dir / "05_calibration" / "dimension_calibration.json"
    check("panel_manifest", panel_manifest_path.is_file())
    check("uv_manifest", uv_manifest_path.is_file())
    if not uv_manifest_path.is_file():
        return {"ok": False, "checks": checks}
    uv = json.loads(uv_manifest_path.read_text())
    completed = 0
    for panel in uv["panels"]:
        name = panel["name"]
        methods = panel.get("methods", {})
        for method, result in methods.items():
            if result.get("status") != "COMPLETED":
                continue
            completed += 1
            work = run_dir / "04_uv" / name / method
            for filename in ["blender_geometry_uv.json", "uv_metrics.json", "uv_layout.png",
                             "uv_layout.svg", "checker.png", "stretch_heatmap.png"]:
                check(f"{name}/{method}/{filename}", (work / filename).is_file(), str((work / filename).stat().st_size if (work / filename).exists() else 0))
            if (work / "uv_metrics.json").is_file():
                m = json.loads((work / "uv_metrics.json").read_text())
                check(f"{name}/{method}/no_zero_area_uv", m["zero_uv_area_faces"] == 0,
                      f"zero={m['zero_uv_area_faces']}")
    check("at_least_one_uv_per_panel", all(
        any(r.get("status") == "COMPLETED" for r in p.get("methods", {}).values())
        for p in uv["panels"]), f"panels={len(uv['panels'])}")
    if cal_path.is_file():
        cal = json.loads(cal_path.read_text())
        for p in cal["panels"]:
            if p.get("status") == "NO_VALID_UV":
                continue
            name, method = p["name"], p["selected_method"]
            obj = run_dir / "05_calibration" / "panel_uv_mm" / f"{name}_{method}_uv_mm.obj"
            svg = obj.with_suffix(".svg")
            npz = obj.with_suffix(".npz")
            check(f"mm_obj_{name}", obj.is_file())
            check(f"mm_svg_{name}", svg.is_file())
            check(f"mm_npz_{name}", npz.is_file())
            material = run_dir / "05_calibration" / "panel_uv_mm" / f"{name}_{method}_material_uv.png"
            check(f"material_uv_{name}", material.is_file() and material.stat().st_size > 10000)
            if obj.is_file():
                # Parse raw vt records directly: trimesh normalizes OBJ UVs on import.
                raw_vt = []
                with obj.open() as handle:
                    for line in handle:
                        if line.startswith("vt "):
                            raw_vt.append([float(x) for x in line.split()[1:3]])
                uv_arr = np.asarray(raw_vt)
                data = np.load(npz)
                expected = data["uv_mm"]
                check(f"mm_obj_scale_{name}", np.allclose(uv_arr, expected, rtol=1e-7, atol=2e-5),
                      f"vt_range={np.ptp(uv_arr, axis=0).tolist()} mm")
            if svg.is_file():
                root = ET.parse(svg).getroot()
                check(f"mm_svg_units_{name}", root.attrib.get("width", "").endswith("mm")
                      and root.attrib.get("height", "").endswith("mm"))
    check("calibration_provisional_label", cal_path.is_file() and
          json.loads(cal_path.read_text())["status"] == "PROVISIONAL_NOT_MEASURED")
    failed = [c for c in checks if not c["ok"]]
    result = {"ok": not failed, "checks_total": len(checks), "checks_failed": len(failed),
              "uv_method_runs_completed": completed, "failed": failed}
    (run_dir / "validation_report.json").write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result


def package_run(run_dir: Path) -> Path:
    zip_path = run_dir.parent / f"{run_dir.name}_delivery.zip"
    include_roots = ["00_inventory", "01_stageA", "02_stageB", "03_panels", "04_uv",
                     "05_calibration", "06_design", "environment", "run_manifest.json",
                     "validation_report.json", "FINAL_REPORT.md"]
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED, compresslevel=5) as z:
        for root_name in include_roots:
            path = run_dir / root_name
            if not path.exists():
                continue
            files = [path] if path.is_file() else [p for p in path.rglob("*") if p.is_file()]
            for f in files:
                z.write(f, Path(run_dir.name) / f.relative_to(run_dir))
        code_root = Path(__file__).resolve().parents[2]
        for f in code_root.rglob("*"):
            if f.is_file() and "__pycache__" not in f.parts and f.suffix != ".pyc":
                z.write(f, Path(run_dir.name) / "code" / f.relative_to(code_root))
    with zipfile.ZipFile(zip_path) as z:
        assert z.testzip() is None
    return zip_path
