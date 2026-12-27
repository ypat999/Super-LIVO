#!/usr/bin/env python3
"""Compare paper-port CSV diagnostics without claiming ground-truth accuracy.

Usage:
  python3 compare_runs.py --out comparison.json run_a run_b [run_c ...]
Each run may be a directory containing paper_dalio.csv / paper_batches.csv /
paper_map.csv, or a root containing one level of such run directories.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
from pathlib import Path
from typing import Dict, Iterable, List, Optional


def read_csv(path: Path) -> tuple[List[dict], Optional[str]]:
    if not path.is_file():
        return [], "missing"
    try:
        with path.open(newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames:
                return [], "header_missing"
            rows = list(reader)
        return rows, None if rows else "empty"
    except (OSError, csv.Error, UnicodeError) as exc:
        return [], f"unreadable:{type(exc).__name__}"


def fnum(row: dict, key: str) -> Optional[float]:
    value = row.get(key, "")
    if value in (None, "", "nan", "NaN", "inf", "-inf"):
        return None
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def stats(values: Iterable[float]) -> dict:
    vals = list(values)
    if not vals:
        return {"n": 0}
    ordered = sorted(vals)

    def q(p: float) -> float:
        # Linear interpolation (same convention as numpy's default quantile).
        pos = p * (len(ordered) - 1)
        lo = int(math.floor(pos))
        hi = int(math.ceil(pos))
        if lo == hi:
            return ordered[lo]
        return ordered[lo] * (hi - pos) + ordered[hi] * (pos - lo)

    return {
        "n": len(vals),
        "mean": statistics.fmean(vals),
        "p50": q(0.50),
        "p95": q(0.95),
        "max": max(vals),
    }


def summarize_fl2(path: Path) -> Optional[dict]:
    files = sorted(path.glob("fl2_rs_frame_*.csv"))
    if not files:
        return None
    # Each process creates one CSV. Merge only same-run files if a directory was
    # intentionally reused, but retain source names for auditability.
    rows: List[dict] = []
    errors = {}
    for file in files:
        part, err = read_csv(file)
        if err:
            errors[file.name] = err
        rows.extend(part)
    if not rows:
        return {"files": len(files), "frames": 0, "errors": errors}

    def total(key: str) -> float:
        return sum(v for r in rows if (v := fnum(r, key)) is not None)

    return {
        "files": len(files),
        "frames": len(rows),
        "errors": errors,
        "knots": stats(v for r in rows if (v := fnum(r, "knots")) is not None),
        "projection_calls": total("projection_calls"),
        "projection_converged": total("projection_converged"),
        "rejected_outside": total("rejected_outside") + total("residual_rejected_outside"),
        "rejected_behind": total("rejected_behind") + total("residual_rejected_behind"),
        "rejected_nonconverged": total("rejected_nonconverged") +
                                  total("residual_rejected_nonconverged"),
        "residual_calls": total("residual_calls"),
        "mean_photo_residual": stats(
            v for r in rows if (v := fnum(r, "mean_photo_residual")) is not None and v > 0),
        "pose_correction_norm": stats(
            v for r in rows if (v := fnum(r, "pose_correction_norm")) is not None),
        "map_created": total("map_created"),
        "map_candidates": total("map_candidates"),
        "map_reused": total("map_reused"),
        "features_created": total("features_created"),
        "query_ms": stats(v for r in rows if (v := fnum(r, "query_ms")) is not None),
        "update_ms": stats(v for r in rows if (v := fnum(r, "update_ms")) is not None),
        "map_ms": stats(v for r in rows if (v := fnum(r, "map_ms")) is not None),
        "color_projected": total("color_projected"),
        "augmented_active_frames": sum(
            fnum(r, "augmented_active") == 1 for r in rows),
        "trajectory_models": sorted({r.get("trajectory_model", "") for r in rows}),
        "statuses": sorted({r.get("status", "") for r in rows}),
    }


def node_health(run_dir: Path) -> dict:
    """Detect abnormal node death independently of the launch command's rc."""
    signatures = []
    node_log = run_dir / "node.log"
    if node_log.exists():
        for line in node_log.read_text(errors="replace").splitlines():
            if "process has died" not in line:
                continue
            match = re.search(r"exit code (-?\d+)", line)
            exit_code = int(match.group(1)) if match else None
            # launch reports deliberate SIGINT/SIGTERM shutdown as -2/-15.
            if exit_code in (-2, -15):
                continue
            signatures.append({
                "exit_code": exit_code,
                "line": line[-500:],
            })
    node_rc = None
    result_file = run_dir / "run_result.txt"
    if result_file.exists():
        match = re.search(r"^node_rc=(-?\d+)$", result_file.read_text(), re.MULTILINE)
        if match:
            node_rc = int(match.group(1))
    # The smoke scripts send SIGINT/SIGTERM during deliberate shutdown.  Any
    # other signal-shaped rc (e.g. 139/134) is a crash, not a clean stop.
    abnormal_rc = node_rc is not None and node_rc != 0 and node_rc not in (130, 143)
    return {
        "node_rc": node_rc,
        "abnormal_deaths": signatures,
        "abnormal_death_count": len(signatures) if signatures else int(abnormal_rc),
    }


def summarize_run(path: Path) -> dict:
    dalio, d_err = read_csv(path / "paper_dalio.csv")
    batches, b_err = read_csv(path / "paper_batches.csv")
    maps, m_err = read_csv(path / "paper_map.csv")
    result: dict = {"path": str(path), "errors": {},
                    "node_health": node_health(path)}
    fl2 = summarize_fl2(path)
    if fl2 is not None:
        result["fl2_rs"] = fl2
    provenance = path / "provenance.txt"
    node_log = path / "node.log"
    fl2_run = bool(list(path.glob("fl2_rs_frame_*.csv")))
    if not fl2_run and provenance.exists():
        fl2_run = "project=fl2" in provenance.read_text(errors="replace").lower()
    if not fl2_run and node_log.exists():
        with node_log.open("r", errors="replace") as f:
            fl2_run = any("[rs_trajectory]" in line for line in f)
    for name, err in (("dalio", d_err), ("batches", b_err), ("map", m_err)):
        # FL2 runs do not emit Super-LIO CSVs. An entirely empty directory is
        # still reported as missing data rather than guessed to be FL2.
        if err and not fl2_run:
            result["errors"][name] = err
    if fl2 is None:
        result["fl2_rs"] = None

    times = [t for t in (fnum(r, "t") for r in dalio) if t is not None]
    result["frames"] = len(dalio)
    result["time_window"] = (
        {"start": min(times), "end": max(times), "span_s": max(times) - min(times)}
        if times else None
    )
    result["valid_frames"] = sum(fnum(r, "valid") == 1 for r in dalio)
    result["early_stop_frames"] = sum(fnum(r, "early_stopped") == 1 for r in dalio)
    result["suppression_frames"] = sum(fnum(r, "suppression_applied") == 1 for r in dalio)
    result["shadow_ok_frames"] = sum(fnum(r, "shadow_ok") == 1 for r in dalio)
    result["prior_rejected"] = sum(
        v for r in dalio if (v := fnum(r, "prior_rejected")) is not None)
    result["lambda_min"] = stats(v for r in dalio if (v := fnum(r, "lambda_min")) is not None)
    result["processed_points"] = stats(
        v for r in dalio if (v := fnum(r, "processed_points")) is not None)
    result["selected_points"] = stats(
        v for r in dalio if (v := fnum(r, "selected_points")) is not None)
    result["observe_ms"] = stats(
        v for r in dalio if (v := fnum(r, "observe_ms")) is not None)
    def shadow_values(key: str):
        # Huge finite norms from ill-conditioned 6D solves are numerically
        # unusable counterfactuals, not meaningful pose corrections.
        return (v for r in dalio if fnum(r, "shadow_ok") == 1 and
                (v := fnum(r, key)) is not None and abs(v) < 1e6)

    result["dx_raw_6d"] = stats(shadow_values("dx_raw_6d"))
    result["dx_project_6d"] = stats(shadow_values("dx_project_6d"))
    result["dx_statistical_6d"] = stats(shadow_values("dx_statistical_6d"))
    result["weak_var_statistical_6d"] = stats(shadow_values("weak_var_statistical_6d"))
    result["shadow_nonfinite_or_huge"] = sum(
        1 for r in dalio if fnum(r, "shadow_ok") == 1 and
        any((v := fnum(r, key)) is None or abs(v) >= 1e6
            for key in ("dx_raw_6d", "dx_project_6d", "dx_statistical_6d")))
    result["cov_trace6"] = stats(
        v for r in dalio if (v := fnum(r, "cov_trace6")) is not None)
    result["_poses"] = {
        r["t"]: [fnum(r, k) for k in ("pose_tx", "pose_ty", "pose_tz",
                                      "pose_qx", "pose_qy", "pose_qz", "pose_qw")]
        for r in dalio if fnum(r, "t") is not None and fnum(r, "pose_tx") is not None
    }

    result["batch_rows"] = len(batches)
    result["batch_threshold_reached"] = sum(
        fnum(r, "threshold_reached") == 1 for r in batches)
    result["map_rows"] = len(maps)
    nonempty_maps = [r for r in maps if (fnum(r, "input_points") or 0.0) > 0]
    result["map_nonempty_rows"] = len(nonempty_maps)
    result["map_empty_rows"] = len(maps) - len(nonempty_maps)
    result["map_input_points"] = stats(
        v for r in nonempty_maps if (v := fnum(r, "input_points")) is not None)
    result["map_update_ms"] = stats(
        v for r in nonempty_maps if (v := fnum(r, "map_update_ms")) is not None)
    if maps:
        # Cumulative adaptive counters remain meaningful on the final empty
        # iteration; use the last row rather than the last nonempty scan.
        last = maps[-1]
        result["adaptive_last"] = {
            key: fnum(last, key) for key in (
                "adaptive_nodes", "adaptive_roots", "adaptive_anchors",
                "adaptive_planar", "adaptive_nonplanar", "adaptive_subdivided",
                "adaptive_split_requests", "adaptive_depth_blocked",
                "adaptive_capacity_blocked", "adaptive_evictions")
        }

    params = {}
    if dalio:
        for key in ("epsilon_d", "rotation_length"):
            vals = {fnum(r, key) for r in dalio}
            vals.discard(None)
            if len(vals) == 1:
                params[key] = next(iter(vals))
    result["params_seen_in_csv"] = params
    return result


def relative_delta(a: dict, b: dict, metric: str) -> Optional[dict]:
    va = a.get(metric, {})
    vb = b.get(metric, {})
    if va.get("n", 0) == 0 or vb.get("n", 0) == 0:
        return None
    out = {}
    for field in ("mean", "p50", "p95"):
        x, y = va.get(field), vb.get(field)
        if x is None or y is None:
            continue
        out[field] = {"baseline": x, "variant": y,
                      "absolute": y - x,
                      "percent": 100.0 * (y - x) / x if abs(x) > 1e-12 else None}
    return out


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+", help="run directories")
    parser.add_argument("--out", required=True, help="JSON output path")
    parser.add_argument("--csv", help="flat run summary CSV (default: OUT with .csv)")
    args = parser.parse_args()
    summaries = [summarize_run(Path(p)) for p in args.runs]
    baseline = summaries[0]
    comparisons = []
    for other in summaries[1:]:
        overlap = None
        if baseline.get("time_window") and other.get("time_window"):
            a, b = baseline["time_window"], other["time_window"]
            start, end = max(a["start"], b["start"]), min(a["end"], b["end"])
            overlap = {"start": start, "end": end, "span_s": max(0.0, end - start),
                       "same_clock": abs(a["start"] - b["start"]) < 86400 * 30}
        pose_deltas = []
        for t, pa in baseline.get("_poses", {}).items():
            pb = other.get("_poses", {}).get(t)
            if pb is None or any(v is None for v in pa + pb):
                continue
            dp = math.sqrt(sum((pa[i] - pb[i]) ** 2 for i in range(3)))
            qa_norm = math.sqrt(sum(v * v for v in pa[3:7]))
            qb_norm = math.sqrt(sum(v * v for v in pb[3:7]))
            if qa_norm <= 1e-12 or qb_norm <= 1e-12:
                continue
            qdot = abs(sum(pa[3 + i] * pb[3 + i] for i in range(4))) / (qa_norm * qb_norm)
            qdot = min(1.0, max(-1.0, qdot))
            da = 2.0 * math.degrees(math.acos(qdot))
            pose_deltas.append({"t": float(t), "translation_m": dp, "rotation_deg": da})
        comparisons.append({
            "baseline": baseline["path"],
            "variant": other["path"],
            "time_overlap": overlap,
            "same_timestamp_pose_delta": {
                "matched_frames": len(pose_deltas),
                "translation_m": stats(x["translation_m"] for x in pose_deltas),
                "rotation_deg": stats(x["rotation_deg"] for x in pose_deltas),
            },
            "warnings": [
                "cross-run comparison; Super-LIO replay nondeterminism may exceed effect size",
                "no ground truth: no absolute ATE or accuracy ranking is computed",
                "6D shadow dx excludes bias/gravity/external factors and is not full-state ATE",
            ],
            "delta": {
                metric: relative_delta(baseline, other, metric)
                for metric in ("observe_ms", "map_update_ms", "processed_points",
                               "selected_points", "lambda_min", "dx_statistical_6d")
            },
        })
    report = {
        "schema": "paper-port-comparison-v1",
        "runs": [{k: v for k, v in s.items() if not k.startswith("_")} for s in summaries],
        "comparisons": comparisons,
        "evidence_limits": [
            "Unit/synthetic tests are reported separately from bag smoke tests.",
            "A global-shutter bag cannot establish rolling-shutter accuracy gains.",
            "Missing/truncated trajectories must not be compared as complete runs.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                   encoding="utf-8")

    import csv
    csv_path = Path(args.csv) if args.csv else out.with_suffix(".csv")
    fields = ["path", "frames", "valid_frames", "early_stop_frames", "suppression_frames",
              "shadow_ok_frames", "prior_rejected", "node_abnormal_death_count",
              "map_rows", "map_nonempty_rows",
              "map_empty_rows", "batch_rows", "batch_threshold_reached"]
    for prefix in ("observe_ms", "map_update_ms", "processed_points", "selected_points",
                   "lambda_min", "dx_raw_6d", "dx_project_6d", "dx_statistical_6d"):
        fields.extend(f"{prefix}_{stat}" for stat in ("n", "mean", "p50", "p95"))
    fl2_fields = ["frames", "projection_calls", "projection_converged", "residual_calls",
                  "map_created", "map_candidates", "features_created",
                  "augmented_active_frames"]
    fields.extend(f"fl2_{key}" for key in fl2_fields)
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for s in summaries:
            row = dict(s)
            row["node_abnormal_death_count"] = s["node_health"]["abnormal_death_count"]
            for prefix in fields:
                if prefix.endswith(("_n", "_mean", "_p50", "_p95")):
                    metric, stat = prefix.rsplit("_", 1)
                    value = s.get(metric, {})
                    if isinstance(value, dict) and stat in value:
                        row[prefix] = value[stat]
            fl2 = s.get("fl2_rs") or {}
            for key in fl2_fields:
                row[f"fl2_{key}"] = fl2.get(key)
            writer.writerow(row)
    print(json.dumps({"out": str(out), "csv": str(csv_path), "runs": len(summaries),
                      "frames": [s["frames"] for s in summaries]}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
