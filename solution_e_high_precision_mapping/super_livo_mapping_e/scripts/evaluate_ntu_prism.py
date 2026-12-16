#!/usr/bin/env python3
"""Paired NTU Leica-prism evaluation for local E trajectory modifications.

Uses the repository protocol: estimated IMU body positions are shifted to the
prism with estimated attitude, GT is interpolated with <=0.1 s brackets, and a
scale-1 SE3 Umeyama alignment is fitted on the evaluation samples. The latter
is an aligned local ATE diagnostic, not an independent surveyed origin/yaw.

For paired initial/optimized runs, both arms are restricted to exactly the same
associated timestamps and the alignment is fitted independently per arm unless
``--shared-alignment-from initial`` is requested. No time shift is estimated.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

TOOLS = Path(__file__).resolve().parents[3] / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))
import odom_vs_gt as ntu  # noqa: E402


def load_tum(path):
    rows = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        fields = line.split()
        if not fields or fields[0].startswith("#"):
            continue
        rows.append([float(v) for v in fields[:8]])
    data = np.asarray(rows, dtype=float)
    if data.ndim != 2 or data.shape[1] != 8:
        raise ValueError(f"invalid TUM: {path}")
    return data[np.argsort(data[:, 0])]


def prism_positions(tum):
    positions = tum[:, 1:4].copy()
    rotations = np.stack([ntu.quat_to_rot(q) for q in tum[:, 4:8]])
    positions += np.einsum("nij,j->ni", rotations, ntu.T_B_PRISM)
    return positions


def evaluate_arm(tum, gt, t0, t1, gt_time_shift_s=0.0, shared_R=None, shared_t=None):
    selected = tum[(tum[:, 0] >= t0) & (tum[:, 0] <= t1)].copy()
    if len(selected) < 3:
        raise ValueError(f"too few trajectory states in [{t0},{t1}]: {len(selected)}")
    positions = prism_positions(selected)
    gt_positions, associated = ntu.interp_gt_at(
        gt, selected[:, 0] + gt_time_shift_s, allow_endpoint_extrapolation=False)
    times = selected[associated, 0]
    est = positions[associated]
    ref = gt_positions[associated]
    if len(times) < 3:
        raise ValueError(f"too few GT-associated states: {len(times)}")
    if shared_R is None:
        R, translation = ntu.umeyama_se3(est, ref)
        alignment_source = "this_arm"
    else:
        R, translation = shared_R, shared_t
        alignment_source = "shared_initial"
    aligned = (R @ est.T).T + translation
    errors = np.linalg.norm(aligned - ref, axis=1)
    return {
        "state_count_in_window": int(len(selected)),
        "gt_query_shift_s": float(gt_time_shift_s),
        "associated_count": int(len(times)),
        "time_start_s": float(times[0]),
        "time_end_s": float(times[-1]),
        "rmse_m": float(np.sqrt(np.mean(errors ** 2))),
        "mean_m": float(np.mean(errors)),
        "median_m": float(np.median(errors)),
        "p95_m": float(np.percentile(errors, 95)),
        "max_m": float(np.max(errors)),
        "alignment": {
            "type": "scale_fixed_1_SE3_Umeyama",
            "source": alignment_source,
            "R_row_major": R.tolist(),
            "t_m": translation.tolist(),
        },
        "timestamps": times,
        "error_vectors_gt_frame": aligned - ref,
    }


def public_result(result):
    return {k: v for k, v in result.items()
            if k not in ("timestamps", "error_vectors_gt_frame")}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--gt", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--padding-s", type=float, default=0.0)
    parser.add_argument("--gt-time-shift-s", type=float, default=0.0,
                        help="query GT at TUM timestamp + this fixed shift; 0 preserves the official protocol")
    parser.add_argument("--t0", type=float, default=None,
                        help="optional absolute evaluation start for frozen replay runs")
    parser.add_argument("--t1", type=float, default=None,
                        help="optional absolute evaluation end for frozen replay runs")
    args = parser.parse_args()
    run = Path(args.run_dir)
    context = json.loads((run / "evaluation/run_context.json").read_text(encoding="utf-8"))
    if args.t0 is not None and args.t1 is not None:
        t0 = args.t0 - args.padding_s
        t1 = args.t1 + args.padding_s
        window_source = "explicit_cli_absolute_window"
    else:
        window = context["window"]
        t0 = float(window["bag_t0"]) - args.padding_s
        t1 = float(window["bag_t1"]) + args.padding_s
        window_source = "run_context_window"
    if not (t1 > t0):
        raise ValueError("--t1 must be greater than --t0")
    gt = ntu.load_gt(args.gt)
    initial = load_tum(run / "trajectory/initial_dense.tum")
    optimized = load_tum(run / "trajectory/optimized_dense.tum")

    first = evaluate_arm(initial, gt, t0, t1, args.gt_time_shift_s)
    second = evaluate_arm(optimized, gt, t0, t1, args.gt_time_shift_s)
    common = np.intersect1d(first["timestamps"], second["timestamps"])
    if len(common) < 3:
        raise ValueError("paired initial/optimized GT timestamps do not intersect")

    # Recompute on exactly the same associated rows.
    initial_selected = initial[np.isin(initial[:, 0], common)]
    optimized_selected = optimized[np.isin(optimized[:, 0], common)]
    if len(initial_selected) != len(common) or len(optimized_selected) != len(common):
        raise ValueError("duplicate or missing paired TUM timestamps")
    pi = prism_positions(initial_selected)
    po = prism_positions(optimized_selected)
    # common is sorted and GT interpolation is deterministic for each time.
    pg, ok = ntu.interp_gt_at(gt, common + args.gt_time_shift_s,
                              allow_endpoint_extrapolation=False)
    assert np.all(ok)
    Ri, ti = ntu.umeyama_se3(pi, pg)
    results = {}
    for name, positions, R, translation, source in (
            ("initial_independent_alignment", pi, Ri, ti, "initial"),
            ("optimized_independent_alignment", po,
             ntu.umeyama_se3(po, pg)[0], ntu.umeyama_se3(po, pg)[1], "optimized"),
            ("optimized_shared_initial_alignment", po, Ri, ti, "shared_initial")):
        aligned = (R @ positions.T).T + translation
        errors = np.linalg.norm(aligned - pg, axis=1)
        results[name] = {
            "associated_count": int(len(common)),
            "time_start_s": float(common[0]),
            "time_end_s": float(common[-1]),
            "rmse_m": float(np.sqrt(np.mean(errors ** 2))),
            "median_m": float(np.median(errors)),
            "p95_m": float(np.percentile(errors, 95)),
            "max_m": float(np.max(errors)),
            "alignment_source": source,
            "R_row_major": R.tolist(),
            "t_m": translation.tolist(),
        }
    summary = {
        "schema": "e_ntu_local_paired_prism/v1",
        "run": run.name,
        "gt_path": str(Path(args.gt).resolve()),
        "estimated_trajectory_source": "E initial/optimized dense TUM; initial is same-bag Super-LIO",
        "time_shift_applied_s": args.gt_time_shift_s,
        "time_shift_semantics": (
            "GT queried at original TUM timestamp + gt_time_shift_s; trajectory, "
            "LiDAR association and estimated timestamps are unchanged. Zero is the "
            "official protocol; nonzero is a fixed sensitivity analysis, not official ATE."),
        "evaluation_protocol": (
            "official_ntu_zero_shift" if args.gt_time_shift_s == 0.0
            else "nonofficial_fixed_gt_query_shift_sensitivity"),
        "gt_association": "strict range; each bracketing GT sample <=0.1 s",
        "body_to_prism_m": ntu.T_B_PRISM.tolist(),
        "paired_timestamps": True,
        "window": {"t0": t0, "t1": t1, "padding_s": args.padding_s,
                    "source": window_source},
        "results": results,
        "delta_optimized_minus_initial_independent_alignment_rmse_m": (
            results["optimized_independent_alignment"]["rmse_m"] -
            results["initial_independent_alignment"]["rmse_m"]),
        "independent_absolute_ate": False,
        "independence_note": (
            "Leica prism positions are independent of the LiDAR/visual estimate, "
            "but SE3 alignment and the Super-LIO initial trajectory mean this is "
            "not an origin-independent ATE or an E-from-scratch result. GT has no attitude."
        ),
        "gate_passed": False,
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
