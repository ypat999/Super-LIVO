#!/usr/bin/env python3
"""Audit and summarize the fixed-layout B-02 state-stage ring CSV."""
import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path


def quat_rotation_angle(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(n) or n == 0.0:
        return None
    c = max(-1.0, min(1.0, abs(w) / n))
    return 2.0 * math.acos(c)


def rotation_between_angle(a, b):
    # Relative rotation angle from normalized quaternion dot product.
    dot = abs(sum(x * y for x, y in zip(a, b)))
    na = math.sqrt(sum(x * x for x in a))
    nb = math.sqrt(sum(x * x for x in b))
    if na == 0 or nb == 0 or not math.isfinite(dot):
        return None
    c = max(-1.0, min(1.0, dot / (na * nb)))
    return 2.0 * math.acos(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--json-out", required=True)
    args = ap.parse_args()
    path = Path(args.csv)
    ring_dropped = None
    with path.open(newline="") as f:
        for line in f:
            if line.startswith("# ring_dropped="):
                ring_dropped = int(line.strip().split("=", 1)[1])
    with path.open(newline="") as f:
        data_lines = [x for x in f if not x.startswith("#")]
    reader = csv.DictReader(data_lines)
    samples = list(reader)
    numeric = [
        "wall_time", "event_time", "px", "py", "pz", "qx", "qy", "qz", "qw",
        "vx", "vy", "vz", "bgx", "bgy", "bgz", "bax", "bay", "baz",
        "gx", "gy", "gz", "P00", "P11", "P22", "P33", "P44", "P55",
        "extra",
    ]
    counts = Counter()
    invalid = Counter()
    nonfinite = Counter()
    q_bad = Counter()
    by_stage = defaultdict(list)
    for r in samples:
        stage = r["stage"]
        counts[stage] += 1
        by_stage[stage].append(r)
        try:
            valid = int(r["valid"])
        except (KeyError, TypeError, ValueError):
            valid = 0
            r["valid"] = "0"
        if valid != 3:
            invalid[stage] += 1
        bad = False
        for k in numeric:
            try:
                value = float(r[k])
            except (KeyError, TypeError, ValueError):
                value = math.nan
                r[k] = "nan"
            if not math.isfinite(value):
                bad = True
        if bad:
            nonfinite[stage] += 1
        q = [float(r[k]) for k in ("qx", "qy", "qz", "qw")]
        qn = math.sqrt(sum(x * x for x in q))
        if not math.isfinite(qn) or abs(qn - 1.0) > 1e-4:
            q_bad[stage] += 1

    lio = by_stage.get("lio_posterior", [])
    transitions = []
    for a, b in zip(lio, lio[1:]):
        try:
            ta, tb = float(a["event_time"]), float(b["event_time"])
            pa = [float(a[k]) for k in ("px", "py", "pz")]
            pb = [float(b[k]) for k in ("px", "py", "pz")]
            dp = math.sqrt(sum((x - y) ** 2 for x, y in zip(pa, pb)))
            dt = tb - ta
            dr = rotation_between_angle(
                [float(a[k]) for k in ("qx", "qy", "qz", "qw")],
                [float(b[k]) for k in ("qx", "qy", "qz", "qw")],
            )
            transitions.append({
                "from_sequence": int(a["scan_sequence"]),
                "to_sequence": int(b["scan_sequence"]),
                "from_time": ta,
                "to_time": tb,
                "dt_s": dt,
                "dp_m": dp,
                "dr_deg": None if dr is None else math.degrees(dr),
                "speed_mps": dp / dt if dt > 0 else None,
            })
        except (ValueError, TypeError):
            continue
    largest_dp = sorted(transitions, key=lambda x: x["dp_m"], reverse=True)[:10]
    largest_dt = sorted(transitions, key=lambda x: x["dt_s"], reverse=True)[:10]
    largest_speed = sorted(
        [x for x in transitions if x["speed_mps"] is not None],
        key=lambda x: x["speed_mps"], reverse=True,
    )[:10]

    p_ranges = {}
    for stage, rs in by_stage.items():
        p_ranges[stage] = {}
        for k in ("P00", "P11", "P22", "P33", "P44", "P55"):
            vals = []
            for r in rs:
                try:
                    v = float(r[k])
                    if math.isfinite(v):
                        vals.append(v)
                except (ValueError, TypeError):
                    pass
            if vals:
                p_ranges[stage][k] = {"min": min(vals), "max": max(vals)}

    visual = by_stage.get("visual_iteration", [])
    visual_by_factor = Counter(r["scan_sequence"] for r in visual)
    visual_dx = []
    for r in visual:
        try:
            visual_dx.append({
                "factor_scan_sequence": int(r["scan_sequence"]),
                "factor_time": float(r["event_time"]),
                "iteration": int(r["extra_a"]),
                "first_used": int(r["extra_b"]),
                "rotation_dx_rad": float(r["extra"]),
            })
        except (ValueError, TypeError):
            pass
    max_visual_dx = sorted(visual_dx, key=lambda x: x["rotation_dx_rad"], reverse=True)[:10]

    image = by_stage.get("image_propagated", [])
    image_event_gaps = []
    image_times = sorted(float(r["event_time"]) for r in image if r["event_time"])
    image_event_gaps = [b - a for a, b in zip(image_times, image_times[1:])]

    summary = {
        "source": str(path),
        "rows": len(samples),
        "stage_counts": dict(counts),
        "invalid_valid_flag_counts": dict(invalid),
        "nonfinite_row_counts": dict(nonfinite),
        "bad_quaternion_norm_counts": dict(q_bad),
        "ring_dropped": ring_dropped,
        "event_time_ranges": {
            stage: {
                "min": min(float(r["event_time"]) for r in rs),
                "max": max(float(r["event_time"]) for r in rs),
            }
            for stage, rs in by_stage.items()
            if rs and all(r["event_time"] for r in rs)
        },
        "image_event_gap_s": {
            "max": max(image_event_gaps) if image_event_gaps else None,
            "over_0_25": sum(x > 0.25 for x in image_event_gaps),
            "count": len(image_event_gaps),
        },
        "lio_transition_count": len(transitions),
        "largest_dp": largest_dp,
        "largest_dt": largest_dt,
        "largest_speed": largest_speed,
        "P_diag_ranges": p_ranges,
        "visual_iteration_rows": len(visual),
        "visual_factor_count": len(visual_by_factor),
        "visual_rows_per_factor": {
            str(k): v for k, v in sorted(visual_by_factor.items())
        },
        "max_visual_rotation_dx": max_visual_dx,
        "semantics": (
            "P00..P55 are the first six diagonal entries of the 19-state "
            "covariance. lio_posterior follows the adapter's post-update "
            "observation; image_propagated is read-only at the image cut. "
            "visual_iteration extra=rotation increment norm, not full-state "
            "delta or point-plane residual. Only finite rows with valid=3 "
            "should be used for numerical conclusions."
        ),
        "not_covered": [
            "raw IMU sequence/timestamp/actual dt before and after each propagation",
            "point-plane iteration inlier/residual and full 19-D state increments",
            "map commit scan id and map state version",
            "r6 approximately 5873 s root cause without a reproducible anomaly segment",
        ],
    }
    out = Path(args.json_out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps({
        "rows": len(samples),
        "stages": dict(counts),
        "invalid": dict(invalid),
        "nonfinite": dict(nonfinite),
        "q_bad": dict(q_bad),
        "ring_dropped": ring_dropped,
        "visual_factors": len(visual_by_factor),
        "max_lio_dp_m": largest_dp[0]["dp_m"] if largest_dp else None,
        "max_lio_dt_s": largest_dt[0]["dt_s"] if largest_dt else None,
        "json": str(out),
    }, indent=2))


if __name__ == "__main__":
    main()
