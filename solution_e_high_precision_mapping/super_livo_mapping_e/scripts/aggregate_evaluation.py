#!/usr/bin/env python3
"""Aggregate repeated trajectory/map metrics without hiding missing runs."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def flatten_metric(report):
    out = {}
    for family in ("ate_translation_m", "ate_rotation_deg",
                   "rpe_translation_m", "rpe_rotation_deg"):
        values = report.get(family)
        if isinstance(values, dict):
            for statistic in ("mean", "median", "rmse", "p90", "p95", "p99", "max", "std"):
                if statistic in values:
                    out[f"{family}.{statistic}"] = values[statistic]
    for key in ("distance_mean_m", "distance_median_m", "distance_p90_m",
                "distance_p95_m", "distance_p99_m", "distance_gt5cm_fraction",
                "plane_old_mean_mm", "plane_new_mean_mm"):
        if key in report:
            out[key] = report[key]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("reports", nargs="+", help="per-run JSON metric reports")
    ap.add_argument("--output", required=True)
    ap.add_argument("--kind", choices=["trajectory", "map", "mixed"], default="mixed")
    args = ap.parse_args()
    runs = []
    for path in args.reports:
        report = json.loads(Path(path).read_text())
        runs.append({
            "path": str(Path(path).resolve()),
            "repeat_label": report.get("repeat_label", Path(path).stem),
            "reference_profile": report.get("reference_profile"),
            "estimation_provenance": report.get("estimation_provenance"),
            "same_fl2_v2_dependency": report.get("same_fl2_v2_dependency"),
            "metrics": flatten_metric(report),
        })
    keys = sorted({key for run in runs for key in run["metrics"]})
    aggregates = {}
    for key in keys:
        values = [run["metrics"][key] for run in runs
                  if isinstance(run["metrics"].get(key), (int, float))
                  and np.isfinite(run["metrics"][key])]
        if not values:
            continue
        aggregates[key] = {
            "n_runs": len(values),
            "mean": float(np.mean(values)),
            "median": float(np.median(values)),
            "std_population": float(np.std(values)),
            "min": float(np.min(values)),
            "max": float(np.max(values)),
        }
    result = {
        "kind": args.kind,
        "run_count": len(runs),
        "runs": runs,
        "aggregate": aggregates,
        "missing_or_invalid": [run["path"] for run in runs if not run["metrics"]],
        "warning": (
            "Aggregation describes supplied runs only. Same-v2-anchored results "
            "cannot establish independent accuracy. Different sample sets/seeds "
            "must not be pooled as directly comparable absolute map metrics."
        ),
    }
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps({"run_count": len(runs), "output": str(out),
                      "metric_count": len(aggregates)}, indent=2))


if __name__ == "__main__":
    main()
