#!/usr/bin/env python3
"""Aggregate repeated trajectory/map metrics without hiding missing runs.

Legacy flat reports are still supported. NTU paired-prism reports are grouped
only when dataset, window, GT-query protocol, alignment and arm match. Running
different algorithms/windows and averaging their RMSE is explicitly refused
as a comparability group.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np


ALIGNMENT_KEYS = (
    "initial_independent_alignment",
    "optimized_independent_alignment",
    "optimized_shared_initial_alignment",
)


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


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def ntu_group_key(report, path=None):
    window = report.get("window") or {}
    dataset = report.get("dataset") or report.get("dataset_id") or "unspecified_dataset"
    bag = report.get("bag") or report.get("bag_path")
    gt_path = report.get("gt_path")
    protocol = report.get("evaluation_protocol")
    if not protocol:
        protocol = ("official_ntu_zero_shift"
                    if float(report.get("time_shift_applied_s", 0.0)) == 0.0
                    else "fixed_gt_query_sensitivity")
    rotation_protocol = report.get("rotation_protocol")
    if not isinstance(rotation_protocol, dict):
        rotation_protocol = {}
    algorithm_id = report.get("algorithm_id")
    same_algorithm_proven = bool(
        isinstance(algorithm_id, str) and algorithm_id.strip())
    if not same_algorithm_proven:
        run_name = report.get("run") or report.get("run_id") or "unknown_run"
        algorithm_id = f"unidentified:{run_name}:{path}"
    return {
        "dataset": str(dataset),
        "algorithm_id": str(algorithm_id),
        "same_algorithm_proven": same_algorithm_proven,
        "run_context_config_sha256": report.get("run_context_config_sha256"),
        "bag": str(bag) if bag else None,
        "same_bag_proven": bool(bag is not None and str(bag).strip()),
        "gt_path": str(gt_path) if gt_path else None,
        "reference_provenance": report.get("reference_provenance"),
        "window": {
            "t0": window.get("t0"), "t1": window.get("t1"),
            "source": window.get("source"),
        },
        "protocol": str(protocol),
        "gt_query_shift_s": report.get("time_shift_applied_s"),
        "paired_timestamps": report.get("paired_timestamps"),
        "rotation_primary_baseline_s": rotation_protocol.get("primary_baseline_s"),
        "rotation_imu_topic": rotation_protocol.get("imu_topic"),
    }


def _rotation_arms_from_report(report, run_name, run_path):
    rotation_results = report.get("rotation_results")
    if not isinstance(rotation_results, dict):
        return []
    arms = []
    for arm in ("initial", "optimized"):
        entry = rotation_results.get(arm)
        if not isinstance(entry, dict):
            continue
        primary = entry.get("primary")
        if not isinstance(primary, dict):
            primary = {}
        stats_payload = primary.get("stats")
        if not isinstance(stats_payload, dict):
            stats_payload = {}
        stats_deg = stats_payload.get("stats_deg")
        if not isinstance(stats_deg, dict):
            stats_deg = {}
        metrics = {}
        for key in ("median_deg", "rms_deg", "p90_deg",
                    "yaw_median_deg", "yaw_rms_deg", "yaw_p90_deg"):
            value = stats_deg.get(key)
            if _finite(value):
                metrics[key] = value
        arms.append({
            "arm": f"{arm}_rotation_interval_rpe",
            "run": run_name,
            "path": str(Path(run_path).resolve()),
            "valid": bool(metrics),
            "metrics": metrics,
            "n_pairs": stats_payload.get("n_pairs"),
            "reference": stats_payload.get("reference"),
            "state_count_in_window": entry.get("state_count_in_window"),
            "position_associated_count_same_arm": entry.get(
                "position_associated_count_same_arm"),
            "imu_integration": (primary.get("imu_integration") or {}).get(
                "rejected_reason_counts"),
            "reason": entry.get("reason") if not entry.get("available") else None,
        })
    return arms


def extract_ntu_runs(report, path):
    results = report.get("results")
    if not isinstance(results, dict):
        return None
    group = ntu_group_key(report, path)
    run_name = report.get("run") or Path(path).stem
    arms = []
    for arm in ALIGNMENT_KEYS:
        stats = results.get(arm)
        if not isinstance(stats, dict):
            continue
        metrics = {}
        for source, destination in (("rmse_m", "rmse_m"), ("median_m", "median_m"),
                                    ("p95_m", "p95_m"), ("max_m", "max_m"),
                                    ("associated_count", "associated_count")):
            if source in stats and stats[source] is not None:
                metrics[destination] = stats[source]
        arms.append({"arm": arm, "run": run_name, "path": str(Path(path).resolve()),
                     "valid": bool(metrics), "metrics": metrics,
                     "associated_count": stats.get("associated_count")})
    return {"group": group, "run": run_name, "path": str(Path(path).resolve()),
            "arms": arms, "rotation_arms": _rotation_arms_from_report(
                report, run_name, path),
            "schema": report.get("schema")}


def distribution(values):
    values = [float(v) for v in values if _finite(v)]
    if not values:
        return None
    array = np.asarray(values, dtype=float)
    result = {
        "n_runs": len(values),
        "mean": float(array.mean()),
        "median": float(np.median(array)),
        "min": float(array.min()),
        "max": float(array.max()),
        "range": float(array.max()-array.min()),
        "std_population": float(array.std(ddof=0)),
        "std_sample": float(array.std(ddof=1)) if len(values) > 1 else None,
        "p90": float(np.percentile(array, 90)),
        "p95": float(np.percentile(array, 95)),
        "values": values,
        "single_run_is_not_repeatability_pass": len(values) < 2,
        "three_or_more_runs_recommended": len(values) < 3,
    }
    return result


def aggregate_ntu(reports):
    groups = {}
    invalid = []
    for path, report in reports:
        extracted = extract_ntu_runs(report, path)
        if extracted is None:
            invalid.append({"path": str(path), "reason": "no NTU results object"})
            continue
        key = json.dumps(extracted["group"], sort_keys=True)
        group = groups.setdefault(key, {
            "group": extracted["group"], "runs": [], "arms": {},
            "rotation_arms": {}})
        group["runs"].append({"run": extracted["run"], "path": extracted["path"]})
        for arm in extracted["arms"]:
            group["arms"].setdefault(arm["arm"], []).append(arm)
        for arm in extracted["rotation_arms"]:
            group["rotation_arms"].setdefault(arm["arm"], []).append(arm)
    output_groups = []
    for group in groups.values():
        arms = {}
        for arm, runs in group["arms"].items():
            metrics = {}
            for metric in ("rmse_m", "median_m", "p95_m", "max_m"):
                stats = distribution([r["metrics"].get(metric) for r in runs])
                if stats is not None:
                    stats_cm = {}
                    for key, value in stats.items():
                        if key in ("mean", "median", "min", "max", "range",
                                   "std_population", "std_sample", "p90", "p95"):
                            stats_cm[key] = value*100.0 if value is not None else None
                        elif key == "values":
                            stats_cm[key] = [v*100.0 for v in value]
                        else:
                            stats_cm[key] = value
                    metrics[metric] = stats
                    metrics[metric.replace("_m", "_cm")] = stats_cm
            counts = [r.get("associated_count") for r in runs
                      if isinstance(r.get("associated_count"), int)]
            arms[arm] = {
                "run_count": len(runs),
                "runs": runs,
                "metrics": metrics,
                "associated_count_distribution": distribution(counts),
            }
        rotation_arms = {}
        for arm, runs in group["rotation_arms"].items():
            metrics = {}
            for metric in ("median_deg", "rms_deg", "p90_deg",
                           "yaw_median_deg", "yaw_rms_deg", "yaw_p90_deg", "n_pairs"):
                stats = distribution([r["metrics"].get(metric)
                                      if metric != "n_pairs" else r.get("n_pairs")
                                      for r in runs])
                if stats is not None:
                    metrics[metric] = stats
            rotation_arms[arm] = {
                "run_count": len(runs),
                "unit": "deg",
                "runs": runs,
                "metrics": metrics,
                "valid_run_count": sum(bool(r.get("valid")) for r in runs),
            }
        group_key = group["group"]
        missing = []
        if not group_key.get("bag"):
            missing.append("bag")
        if group_key.get("dataset") in (None, "", "unspecified_dataset"):
            missing.append("dataset")
        if not group_key.get("algorithm_id") or not group_key.get("same_algorithm_proven"):
            missing.append("algorithm_id")
        if not group_key.get("run_context_config_sha256"):
            missing.append("run_context_config_sha256")
        if not group_key.get("gt_path"):
            missing.append("gt_path")
        window = group_key.get("window") or {}
        if window.get("t0") is None:
            missing.append("window.t0")
        if window.get("t1") is None:
            missing.append("window.t1")
        same_bag_proven = bool(group_key.get("same_bag_proven"))
        same_algorithm_proven = bool(group_key.get("same_algorithm_proven"))
        critical = ("bag", "dataset", "algorithm_id", "run_context_config_sha256",
                    "gt_path", "window.t0", "window.t1")
        comparable = same_bag_proven and same_algorithm_proven and not any(
            field in missing for field in critical)
        output_groups.append({
            **group, "arms": arms, "rotation_arms": rotation_arms,
            "same_bag_proven": same_bag_proven,
            "same_algorithm_proven": same_algorithm_proven,
            "provenance_missing": missing,
            "comparable_group": comparable,
            "comparability": (
                "same recorded dataset/algorithm/config/bag/window/protocol/alignment/arm only"
                if comparable else
                "limited: missing bag/algorithm/config/dataset/GT/window provenance; "
                "repeat comparability not proven"),
            "pooling_warning": (
                "Do not compare these distributions across windows, algorithms or GT "
                "time shifts as one accuracy number."),
        })
    return {
        "schema": "e_repeated_run_distributions/v1",
        "report_type": "ntu_paired_prism",
        "group_count": len(output_groups),
        "groups": output_groups,
        "invalid_reports": invalid,
        "missing_run_policy": "A missing/invalid report is listed, never replaced by zero or omitted from the run count.",
        "provenance_policy": (
            "A group missing bag/algorithm/config/dataset/GT/window provenance is marked "
            "comparable_group=false; reports lacking algorithm_id are isolated, never pooled "
            "as a same-algorithm same-bag group."),
        "independence_warning": "Local paired scale-1 SE3 RMSE is not origin-independent ATE; shared-initial and independent alignment remain separate.",
        "repeatability_warning": "Repeated runs measure dispersion of supplied reports; they do not establish accuracy, superiority or deterministic reproducibility by themselves.",
    }


def aggregate_legacy(reports, kind):
    runs = []
    for path, report in reports:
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
        stats = distribution([run["metrics"].get(key) for run in runs])
        if stats is not None:
            aggregates[key] = {k: v for k, v in stats.items() if k != "values"}
            aggregates[key]["n_runs"] = stats["n_runs"]
    return {
        "schema": "e_repeated_run_distributions/v1",
        "report_type": "legacy_flat_metrics",
        "kind": kind,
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("reports", nargs="+", help="per-run JSON metric reports")
    ap.add_argument("--output", required=True)
    ap.add_argument("--kind", choices=["trajectory", "map", "mixed"], default="mixed")
    ap.add_argument("--format", choices=["auto", "ntu_prism", "legacy"], default="auto")
    args = ap.parse_args()
    reports = []
    for name in args.reports:
        path = Path(name)
        reports.append((path, json.loads(path.read_text())))
    report_format = args.format
    if report_format == "auto":
        ntu_count = sum(isinstance(report.get("results"), dict) for _, report in reports)
        report_format = "ntu_prism" if ntu_count == len(reports) else "legacy"
    if report_format == "ntu_prism":
        result = aggregate_ntu(reports)
    else:
        result = aggregate_legacy(reports, args.kind)
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps({"report_type": result["report_type"], "output": str(out),
                      "groups": result.get("group_count"),
                      "run_count": result.get("run_count")}, indent=2))


if __name__ == "__main__":
    main()
