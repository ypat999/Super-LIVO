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
import hashlib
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


def _rotation_stats_payload(entry):
    stats = (entry.get("imu") or {}).get("stats")
    reference = "imu_integrated_gyro"
    if stats is None:
        stats = (entry.get("gt") or {}).get("stats")
        reference = "gt_attitude"
    if stats is None:
        return None
    return {
        "reference": reference,
        "n_pairs": int(stats["n"]),
        "stats_deg": {
            "median_deg": stats["med"],
            "rms_deg": stats["rms"],
            "p90_deg": stats["p90"],
            "yaw_median_deg": stats["yaw_med"],
            "yaw_rms_deg": stats["yaw_rms"],
            "yaw_p90_deg": stats["yaw_p90"],
        },
        "yaw_component": stats["yaw_component"],
    }


def evaluate_rotation(label, tum, gt, imu, t0, t1, dts):
    """Window-level interval rotation RPE on all in-window dense TUM states."""
    selected = tum[(tum[:, 0] >= t0) & (tum[:, 0] <= t1)].copy()
    out = {
        "available": False,
        "state_count_in_window": int(len(selected)),
        "requested_baselines_s": [float(x) for x in dts],
        "same_evaluation_window_as_position": True,
        "uses_gt_associated_position_timestamps": False,
        "note": ("Rotation RPE uses all in-window dense TUM states directly and is not "
                 "restricted to the GT-position-associated subset; its pair count can "
                 "differ from the position associated_count."),
    }
    if len(selected) < 2:
        out["reason"] = "too few trajectory states in window"
        return out
    if imu is None and not ntu.gt_has_attitude(gt):
        out["reason"] = "imu_unavailable_and_no_gt_attitude"
        return out
    _, report = ntu.rotation_interval_rpe(
        label, selected, gt, imu, dts, return_report=True)
    out["available"] = True
    out["report"] = report
    primary = None
    for entry in report.get("baselines", []):
        if abs(float(entry.get("target_dt_s", -1.0)) - 0.1) < 1e-9:
            primary = entry
            break
    if primary is None and report.get("baselines"):
        primary = report["baselines"][0]
    if primary is None:
        out["primary"] = {"available": False, "reason": "no baseline pairs"}
        return out
    stats = _rotation_stats_payload(primary)
    imu_entry = primary.get("imu") or {}
    out["primary_baseline_s"] = float(primary.get("target_dt_s"))
    out["primary"] = {
        "target_dt_s": float(primary.get("target_dt_s")),
        "available": stats is not None,
        "fit_constant_rotation_angle_deg": imu_entry.get(
            "fit_constant_rotation_angle_deg"),
        "unfitted_rms_deg": imu_entry.get("unfitted_rms_deg"),
        "imu_integration": primary.get("imu_integration"),
        "stats": stats,
    }
    return out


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
    parser.add_argument("--imu-bag", default="",
                        help="IMU bag path; defaults to run_context.json bag")
    parser.add_argument("--imu-topic", default="/imu/imu")
    parser.add_argument("--rot-dt", default="0.1",
                        help="interval rotation RPE baselines in seconds (comma separated)")
    parser.add_argument("--skip-rotation", action="store_true")
    parser.add_argument("--dataset", default="",
                        help="dataset id for repeat grouping; defaults to run_context dataset or GT parent")
    parser.add_argument("--algorithm-id", default="",
                        help="experiment/algorithm variant id for repeat grouping; defaults to run_context or run name")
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
    rotation_results = {}
    rot_dts = [float(v) for v in args.rot_dt.split(",") if v.strip()]
    imu_bag = args.imu_bag or context.get("bag") or ""
    imu = None
    imu_error = None
    if not args.skip_rotation and imu_bag:
        try:
            imu = ntu.load_imu(imu_bag, args.imu_topic)
        except Exception as exc:  # bag missing/unreadable is reported, not hidden
            imu_error = f"{type(exc).__name__}: {exc}"
    if not args.skip_rotation:
        rotation_results["initial"] = evaluate_rotation(
            f"{run.name} initial window rotation RPE",
            initial, gt, imu, t0, t1, rot_dts)
        rotation_results["optimized"] = evaluate_rotation(
            f"{run.name} optimized window rotation RPE",
            optimized, gt, imu, t0, t1, rot_dts)
        for arm_name, arm_key in (("initial", "initial_independent_alignment"),
                                  ("optimized", "optimized_independent_alignment")):
            if arm_name in rotation_results:
                rotation_results[arm_name]["position_associated_count_same_arm"] = (
                    results[arm_key]["associated_count"])
    primary_baseline = None
    if rot_dts:
        primary_baseline = 0.1 if any(abs(v - 0.1) < 1e-9 for v in rot_dts) else rot_dts[0]
    rotation_protocol = {
        "metric": "interval rotation RPE vs integrated gyro at fixed baselines",
        "primary_baseline_s": primary_baseline,
        "baselines_s": rot_dts,
        "pair_selection": "pairs_at_dt relative tolerance 0.3*dt; same as tools/odom_vs_gt.py",
        "imu_bag": imu_bag or None,
        "imu_topic": args.imu_topic,
        "imu_loaded": imu is not None,
        "imu_load_error": imu_error,
        "imu_sample_count": int(len(imu)) if imu is not None else None,
        "imu_integrity": "reject the whole interval if any internal gyro gap exceeds 0.05 s",
        "gt_attitude_available": bool(ntu.gt_has_attitude(gt)),
        "gt_time_shift_applies_to_rotation": False,
        "gt_time_shift_note": (
            "gt_time_shift_s only shifts position GT lookup. NTU GT has no attitude; "
            "rotation RPE does not use the shifted GT query."),
        "required_statistics_deg": [
            "median_deg", "rms_deg", "p90_deg",
            "yaw_median_deg", "yaw_rms_deg", "yaw_p90_deg"],
        "yaw_semantics": (
            "absolute reference-frame z component of the fitted interval "
            "rotation-error log; not world-frame heading"),
        "window_s": {"t0": t0, "t1": t1},
        "skipped": bool(args.skip_rotation),
        "position_vs_rotation_note": (
            "Position metrics use paired GT-associated timestamps; rotation metrics "
            "use all in-window dense TUM states and do not require GT association."),
    }
    dataset = args.dataset or context.get("dataset") or ""
    if dataset:
        dataset_source = "cli" if args.dataset else "run_context"
    else:
        dataset = Path(args.gt).resolve().parent.name or "unspecified_dataset"
        dataset_source = "gt_path_parent"
    algorithm_id = (args.algorithm_id or context.get("algorithm_id")
                    or context.get("variant_id") or run.name)
    if args.algorithm_id:
        algorithm_id_source = "cli"
    elif context.get("algorithm_id"):
        algorithm_id_source = "run_context_algorithm_id"
    elif context.get("variant_id"):
        algorithm_id_source = "run_context_variant_id"
    else:
        algorithm_id_source = "run_name"
    config_payload = {key: context.get(key) for key in
                      ("configuration", "factor_switches",
                       "camera_preprocessing", "frozen_ablation")}
    config_sha256 = hashlib.sha256(json.dumps(
        config_payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    reference = context.get("reference_trajectory")
    if isinstance(reference, dict):
        reference_provenance = {
            "enabled": bool(reference.get("enabled", True)),
            "source_path": reference.get("source_path"),
            "mode": reference.get("mode"),
        }
    else:
        reference_provenance = {
            "enabled": bool(reference),
            "source_path": reference if isinstance(reference, str) else None,
            "mode": None,
        }
    summary = {
        "schema": "e_ntu_local_paired_prism/v1",
        "run": run.name,
        "dataset": dataset,
        "dataset_source": dataset_source,
        "algorithm_id": algorithm_id,
        "algorithm_id_source": algorithm_id_source,
        "run_context_config_sha256": config_sha256,
        "reference_provenance": reference_provenance,
        "bag": context.get("bag"),
        "initial_tum": context.get("initial_tum"),
        "reference_trajectory": reference,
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
        "rotation_protocol": rotation_protocol,
        "rotation_results": rotation_results,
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
