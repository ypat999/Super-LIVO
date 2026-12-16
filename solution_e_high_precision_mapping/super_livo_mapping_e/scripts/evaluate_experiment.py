#!/usr/bin/env python3
"""Aggregate E run validity without inventing missing reference metrics."""
import argparse
import hashlib
import json
import platform
import subprocess
from pathlib import Path


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def runtime_info():
    try:
        commit = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except Exception:
        commit = "unknown"
    return {
        "git_commit": commit,
        "compiler": platform.python_compiler(),
        "platform": platform.platform(),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--binary")
    ap.add_argument("--reference-profile", default="unspecified",
                    choices=["unspecified", "retail_fl2_v2"])
    ap.add_argument("--estimation-provenance", default="unclassified")
    args = ap.parse_args()
    run = Path(args.run_dir)
    manifest_path = run / "manifest.json"
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    validation_path = run / "evaluation/pcd_validation.json"
    validation = json.loads(validation_path.read_text()) if validation_path.exists() else None
    result = {
        "run_dir": str(run),
        "status": manifest.get("status", "UNKNOWN"),
        "runtime": runtime_info(),
        "pcd_validation": validation,
        "binary_sha256": sha256(args.binary) if args.binary and Path(args.binary).is_file() else None,
        "reference_profile": args.reference_profile,
        "estimation_provenance": args.estimation_provenance,
        "absolute_ate": "NOT_COMPUTED_BY_THIS_AGGREGATOR",
        "trajectory_metrics": "Run compare_trajectory.py with the same reference profile and provenance",
        "superiority_vs_fastlivo2": None,
        "note": (
            "Retail FL2 v2 is the user-designated working GT. Absolute ATE is valid "
            "for estimates that did not construct/anchor that same v2 trajectory; "
            "same-v2 reconstruction reports are consistency checks only. "
            "Superiority requires multi-dataset repeated evidence."
        ),
    }
    out = run / "evaluation/experiment_summary.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
