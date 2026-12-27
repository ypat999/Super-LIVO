"""Command line entry point. Only stage0 is enabled before data approval."""

from __future__ import annotations

import argparse
import json
import platform
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from . import __version__
from .inventory import run_inventory
from .io_pcd import read_pcd
from .stage_ab import run_stage_a, run_stage_b
from .stage_cd import run_stage_cd
from .stage_ef import run_stage_ef
from .resume_a import recover_stage_a


def load_config(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as handle:
        config = yaml.safe_load(handle)
    if not isinstance(config, dict):
        raise ValueError("YAML config must be a mapping")
    return config


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="f35_surface_uv")
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--resume", action="store_true", help="allow adding a later stage to an existing run directory")
    sub = parser.add_subparsers(dest="stage", required=True)
    inv = sub.add_parser("inventory", help="run read-only stage 0 audit")
    inv.add_argument("--run-id", default=None)
    for name in ["ab", "a", "b", "cd", "ef", "recover_a"]:
        stage_parser = sub.add_parser(name, help=f"run stage {name}")
        stage_parser.add_argument("--run-id", required=True)
    args = parser.parse_args(argv)

    config_path = args.config.resolve()
    config = load_config(config_path)
    output_root = Path(config["output"]["root"])
    run_id = args.run_id or config["output"]["run_id"] or datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = output_root / run_id
    if (run_dir.exists() and any(run_dir.iterdir()) and not args.resume
            and not config["output"].get("overwrite", False)):
        raise FileExistsError(f"Run directory is not empty; use a new run_id or --resume: {run_dir}")
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "environment").mkdir(exist_ok=True)
    (run_dir / "logs").mkdir(exist_ok=True)

    snapshot = yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
    (run_dir / "environment" / "config_snapshot.yaml").write_text(snapshot)
    versions = {
        "pipeline_version": __version__,
        "python": sys.version,
        "executable": sys.executable,
        "platform": platform.platform(),
    }
    (run_dir / "environment" / "versions.json").write_text(json.dumps(versions, indent=2))
    (run_dir / "environment" / "system_info.txt").write_text(platform.platform() + "\n")

    if args.stage != "inventory":
        pcd = read_pcd(config["inputs"]["source_pcd"])
    else:
        pcd = None
    manifest = {
        "run_id": run_id,
        "stage": args.stage,
        "resume": bool(args.resume),
        "status": "RUNNING",
        "config": str(config_path),
        "command": sys.argv,
        "started": datetime.now().isoformat(),
    }
    manifest_path = run_dir / "run_manifest.json"
    stage_manifest_path = run_dir / f"stage_{args.stage}_manifest.json"
    stage_manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    try:
        if args.stage == "inventory":
            result = run_inventory(config, run_dir)
            extra = {"inventory_status": result["status"], "next_gate": "USER_CONFIRM_DATA_BEFORE_STAGE_A_B"}
        else:
            extra = {}
            if args.stage in ("ab", "a"):
                stage_a = run_stage_a(config, run_dir, pcd.xyz, pcd.rgb)
                extra["stage_a_status"] = stage_a["status"]
            if args.stage in ("ab", "b"):
                stage_b = run_stage_b(config, run_dir, pcd.xyz)
                extra["stage_b_status"] = stage_b["status"]
            if args.stage == "cd":
                translation = np.array([4.01736056804657, 0.1688086986541748, -0.4665210247039795])
                uv_manifest = run_stage_cd(config, run_dir, pcd.xyz - translation, pcd.rgb)
                extra["stage_cd_panels"] = len(uv_manifest["panels"])
            if args.stage == "ef":
                calibration = run_stage_ef(config, run_dir)
                extra["stage_ef_status"] = calibration["status"]
            if args.stage == "recover_a":
                stage_a = recover_stage_a(config, run_dir, pcd.xyz)
                extra["stage_a_status"] = stage_a["status"]
        manifest.update({
            "status": "COMPLETED",
            "finished": datetime.now().isoformat(),
            **extra,
        })
        stage_manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        if args.stage == "inventory":
            manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    except Exception as exc:
        manifest.update({"status": "FAILED", "error": repr(exc), "finished": datetime.now().isoformat()})
        stage_manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        if args.stage == "inventory":
            manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        raise
    print(f"Stage {args.stage} complete: {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
