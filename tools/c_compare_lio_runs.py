#!/usr/bin/env python3
"""Compare deterministic C bridge LIO runs and fixed-anchor reprojection.

This is an same-estimator A/B diagnostic, not independent ground truth.  The
projection metric uses one baseline-gated observation set and the SAME pure-LIO
host poses for every trajectory, so only the current camera/IMU pose changes.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

try:  # `python3 tools/c_compare_lio_runs.py`
    from c_evaluate_snapshots import (
        align_est,
        associate_interpolated,
        load_lio_reference,
        rpe_by_time,
        segment_metrics,
        stats,
    )
except ImportError:  # `python3 -m tools.c_compare_lio_runs`
    from tools.c_evaluate_snapshots import (
        align_est,
        associate_interpolated,
        load_lio_reference,
        rpe_by_time,
        segment_metrics,
        stats,
    )


def read_tum(path: Path) -> tuple[np.ndarray, np.ndarray]:
    rows = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = line.split()
        if len(s) < 8 or s[0].startswith("#"):
            continue
        try:
            values = [float(x) for x in s[:8]]
        except ValueError:
            continue
        if np.isfinite(values).all():
            rows.append(values)
    if not rows:
        raise ValueError(f"no TUM rows: {path}")
    a = np.asarray(rows)
    stamps = a[:, 0]
    poses = np.repeat(np.eye(4)[None, :, :], len(a), axis=0)
    poses[:, :3, 3] = a[:, 1:4]
    poses[:, :3, :3] = Rotation.from_quat(a[:, 4:8]).as_matrix()
    order = np.argsort(stamps)
    return stamps[order], poses[order]


def pose_at(stamps: np.ndarray, poses: np.ndarray, t: float) -> np.ndarray | None:
    if not math.isfinite(t) or t < stamps[0] or t > stamps[-1]:
        return None
    j = int(np.searchsorted(stamps, t))
    if j <= 0:
        return poses[0].copy()
    if j >= len(stamps):
        return poses[-1].copy()
    dt = stamps[j] - stamps[j - 1]
    alpha = 0.0 if dt <= 1e-12 else float(np.clip((t - stamps[j - 1]) / dt, 0, 1))
    out = np.eye(4)
    out[:3, 3] = (1 - alpha) * poses[j - 1, :3, 3] + alpha * poses[j, :3, 3]
    q0 = Rotation.from_matrix(poses[j - 1, :3, :3]).as_quat()
    q1 = Rotation.from_matrix(poses[j, :3, :3]).as_quat()
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = (1 - alpha) * q0 + alpha * q1
    out[:3, :3] = Rotation.from_quat(q / max(np.linalg.norm(q), 1e-12)).as_matrix()
    return out


def pose_delta(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    dp = float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
    dr = float(Rotation.from_matrix(a[:3, :3]).inv()
               .__mul__(Rotation.from_matrix(b[:3, :3])).magnitude())
    return dp, math.degrees(dr)


def load_tic(path: Path) -> np.ndarray:
    data = json.loads(path.read_text(encoding="utf-8"))
    t_ic = np.asarray(data["T_ic"], dtype=float).reshape(4, 4)
    return t_ic


def load_observations(path: Path) -> list[dict[str, Any]]:
    rows = []
    with path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                item = {k: float(v) for k, v in row.items()
                        if k not in ("landmark_id",)}
                item["landmark_id"] = int(row["landmark_id"])
            except (TypeError, ValueError):
                continue
            if all(math.isfinite(v) for k, v in item.items() if k != "landmark_id"):
                rows.append(item)
    return rows


def project(pose_wi: np.ndarray, t_ic: np.ndarray, p_w: np.ndarray,
            k: tuple[float, float, float, float]) -> tuple[np.ndarray, float]:
    p_i = pose_wi[:3, :3].T @ (p_w - pose_wi[:3, 3])
    r_ic = t_ic[:3, :3]
    t_icv = t_ic[:3, 3]
    p_c = r_ic.T @ (p_i - t_icv)
    if p_c[2] < 0.2:
        return np.array([np.nan, np.nan]), float(p_c[2])
    fx, fy, cx, cy = k
    uv = np.array([fx * p_c[0] / p_c[2] + cx, fy * p_c[1] / p_c[2] + cy])
    return uv, float(p_c[2])


def parse_factor_log(path: Path) -> dict[str, Any]:
    text = path.read_text(encoding="utf-8", errors="replace")
    matches = re.findall(r"\[C-factor\] mode=([^\n]+)", text)
    result: dict[str, Any] = {"factor_lines": len(matches)}
    if matches:
        line = matches[-1]
        for key, value in re.findall(
                r"(push|consume|overwrite|updates|shadow_updates|reject|empty|"
                r"stale|used|shadow_used|last_candidates|host_ooo|outage|"
                r"recovered|post_recovery_updates)=(\d+)", line):
            result[key] = int(value)
        for key, value in re.findall(
                r"(build_ms\(total|max|update_ms\(total|snapshot_age_last|"
                r"max_abs|residual_rms_pre|post)=([0-9.]+)", line):
            result[key.replace("(", "_")] = float(value)
        reasons = re.search(r"reasons:(.*)$", line)
        if reasons:
            result["reasons"] = {
                k: int(v) for k, v in re.findall(r"([a-z_]+)=(\d+)", reasons.group(1))
            }
    result["lost_enter"] = len(re.findall(r"进入 LOST", text))
    result["lost_exit"] = len(re.findall(r"退出 LOST", text))
    result["trust_reject"] = len(re.findall(r"撤销本次激光修正", text))
    result["check_failed"] = len(re.findall(r"Check failed|Segmentation fault|terminate called", text))
    done = re.findall(r"offline feed done ([^\n]+)", text)
    if done:
        result["offline_feed"] = done[-1]
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", nargs="+", required=True,
                        help="name=TUM path; first run is the reference/delta baseline")
    parser.add_argument("--logs", nargs="+", default=[],
                        help="optional name=log path; otherwise sibling of TUM")
    parser.add_argument("--observations", type=Path, required=True,
                        help="common raw factor dump CSV (baseline visual stream)")
    parser.add_argument("--extrinsics", type=Path, required=True)
    parser.add_argument("--reference-tum", type=Path, required=True,
                        help="external Super-LIO T_wl trajectory, diagnostic only")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-age", type=float, default=0.20)
    parser.add_argument("--max-residual-px", type=float, default=80.0)
    parser.add_argument("--min-depth", type=float, default=0.4)
    parser.add_argument("--max-depth", type=float, default=30.0)
    args = parser.parse_args()

    runs: dict[str, dict[str, Any]] = {}
    for spec in args.runs:
        name, path_text = spec.split("=", 1)
        path = Path(path_text)
        stamps, poses = read_tum(path)
        log_path = path.with_suffix(".log")
        for log_spec in args.logs:
            log_name, log_text = log_spec.split("=", 1)
            if log_name == name:
                log_path = Path(log_text)
        runs[name] = {
            "tum": str(path), "stamps": stamps, "poses": poses,
            "log": parse_factor_log(log_path) if log_path.exists() else {},
        }

    tic = load_tic(args.extrinsics)
    ext = json.loads(args.extrinsics.read_text(encoding="utf-8"))
    t_il = np.asarray(ext.get("T_il", np.eye(4)), dtype=float).reshape(4, 4)
    k = (646.78472, 646.65775, 313.456795, 261.399612)
    ref = load_lio_reference(args.reference_tum, t_il, "lidar")

    base_name = next(iter(runs))
    base = runs[base_name]
    common_times = []
    for t in base["stamps"]:
        if all(pose_at(r["stamps"], r["poses"], t) is not None for r in runs.values()):
            common_times.append(float(t))
    common_times = np.asarray(common_times)

    report: dict[str, Any] = {
        "schema": "c-lio-ab/v1",
        "not_independent_ground_truth": True,
        "baseline": base_name,
        "projection_method": (
            "Common baseline-gated observations; host world points fixed by the "
            "baseline T_wi history; current pose from each run. No Sim3 alignment."
        ),
        "runs": {},
    }

    # Fixed-host projection set: reproduce bridge gating and deterministic
    # per-sequence subsampling using baseline current/host poses.
    observations = load_observations(args.observations)
    candidates_by_seq: dict[int, list[tuple[dict[str, Any], np.ndarray, np.ndarray, float]]] = {}
    gate_counts: dict[str, int] = {}
    for o in observations:
        def reject(reason: str) -> None:
            gate_counts[reason] = gate_counts.get(reason, 0) + 1

        if not (o.get("tracking_valid", 0) > 0 and o.get("scale_valid", 0) > 0):
            reject("tracking_or_scale_invalid")
            continue
        if "depth_valid" in o and o["depth_valid"] <= 0:
            reject("metric_depth_unavailable")
            continue
        if o["quality"] >= 0.0 and o["quality"] < 0.2:
            reject("low_quality")
            continue
        if not (o["rho"] > 1e-9):
            reject("depth")
            continue
        depth = 1.0 / o["rho"]
        if depth < args.min_depth or depth > args.max_depth:
            reject("depth")
            continue
        j = int(np.argmin(np.abs(base["stamps"] - o["stamp"])))
        lio_stamp = float(base["stamps"][j])
        age = lio_stamp - o["stamp"]
        if age > args.max_age:
            reject("stale")
            continue
        if age < -0.02:
            reject("future")
            continue
        t_cur = pose_at(base["stamps"], base["poses"], lio_stamp)
        t_host = pose_at(base["stamps"], base["poses"], o["host_stamp"])
        if t_cur is None or t_host is None:
            reject("host_or_current_missing")
            continue
        p_h = np.asarray([o["bx"], o["by"], o["bz"]])
        p_h = p_h / np.linalg.norm(p_h) / o["rho"]
        p_w = (t_host @ tic) @ np.append(p_h, 1.0)
        uv0, z0 = project(t_cur, tic, p_w[:3], k)
        if not np.isfinite(uv0).all() or z0 < 0.2:
            reject("behind_or_nonfinite")
            continue
        if not (2 <= uv0[0] < 638 and 2 <= uv0[1] < 510):
            reject("outside_image")
            continue
        measured = np.array([o["u"], o["v"]])
        if np.linalg.norm(uv0 - measured) > args.max_residual_px:
            reject("large_residual")
            continue
        seq = int(o["sequence"])
        candidates_by_seq.setdefault(seq, []).append((o, p_w[:3], uv0, lio_stamp))

    fixed_items = []
    for seq, accepted in candidates_by_seq.items():
        if len(accepted) < 20:
            gate_counts["too_few_candidates"] = gate_counts.get("too_few_candidates", 0) + 1
            continue
        if len(accepted) > 120:
            step = len(accepted) / 120
            accepted = [accepted[int(i * step)] for i in range(120)]
        fixed_items.extend(accepted)
    report["projection_gate"] = {
        "raw_rows": len(observations),
        "geometrically_accepted": sum(len(v) for v in candidates_by_seq.values()),
        "selected_common": len(fixed_items),
        "selected_sequences": len({int(item[0]["sequence"]) for item in fixed_items}),
        "rejected": gate_counts,
        "note": "Huber/information scaling does not affect the projected pixel error.",
    }

    for name, run in runs.items():
        # Direct trajectory difference from baseline at common timestamps.
        trans, rot = [], []
        for t in common_times:
            a = pose_at(base["stamps"], base["poses"], t)
            b = pose_at(run["stamps"], run["poses"], t)
            dp, dr = pose_delta(a, b)
            trans.append(dp)
            rot.append(dr)
        trans_a = np.asarray(trans)
        rot_a = np.asarray(rot)

        # Local motion against the same external Super-LIO reference, using
        # interpolated reference poses and no alignment.
        from evo.core import trajectory
        est = trajectory.PoseTrajectory3D(
            run["poses"][:, :3, 3],
            Rotation.from_matrix(run["poses"][:, :3, :3]).as_quat()[:, [3, 0, 1, 2]],
            run["stamps"],
        )
        ref_s, est_s, _ = associate_interpolated(est, ref, 0.06)
        rpe_t, rpe_r, rpe_times = rpe_by_time(est_s, ref_s, 1.0)
        rpe_t05, rpe_r05, rpe_times05 = rpe_by_time(est_s, ref_s, 0.5)
        rpe_t2, rpe_r2, rpe_times2 = rpe_by_time(est_s, ref_s, 2.0)
        est_aligned, _, sim3_scale = align_est(ref_s, est_s, True)
        from evo.core import metrics
        ape = metrics.APE(metrics.PoseRelation.translation_part)
        ape.process_data((ref_s, est_aligned))
        ape_se3_aligned, _, _ = align_est(ref_s, est_s, False)
        ape_se3 = metrics.APE(metrics.PoseRelation.translation_part)
        ape_se3.process_data((ref_s, ape_se3_aligned))
        endpoint_t = float(est_s.timestamps[-1])
        endpoint_ref = ref_s.poses_se3[-1][:3, 3]
        endpoint_est = est_s.poses_se3[-1][:3, 3]

        proj_errors = []
        proj_times = []
        proj_by_time: dict[float, list[float]] = {}
        for o, p_w, uv0, lio_stamp in fixed_items:
            t = pose_at(run["stamps"], run["poses"], lio_stamp)
            if t is None:
                continue
            uv, z = project(t, tic, p_w, k)
            if not np.isfinite(uv).all() or z < 0.2:
                continue
            err = float(np.linalg.norm(uv - np.array([o["u"], o["v"]])))
            proj_errors.append(err)
            proj_times.append(lio_stamp)
            proj_by_time.setdefault(float(o["stamp"]), []).append(err)
        proj_a = np.asarray(proj_errors)
        proj_times_a = np.asarray(proj_times)
        proj_segments = segment_metrics(proj_times_a, proj_a, proj_a * 0.0, 30.0)
        for segment in proj_segments:
            segment["trans"] = segment["trans"]  # same sample distribution stats
            segment["projection_px"] = segment.pop("trans")
            segment.pop("rot_deg", None)

        run_report = {
            "tum_frames": int(len(run["stamps"])),
            "time_range_s": [float(run["stamps"][0]), float(run["stamps"][-1])],
            "difference_from_baseline": {
                "n_common": int(len(common_times)),
                "translation_m": stats(trans_a, "m"),
                "rotation_deg": stats(rot_a, "deg"),
                "max_translation_m": float(trans_a.max()) if trans_a.size else None,
                "max_rotation_deg": float(rot_a.max()) if rot_a.size else None,
                "final_translation_m": float(trans_a[-1]) if trans_a.size else None,
                "final_rotation_deg": float(rot_a[-1]) if rot_a.size else None,
            },
            "ape_vs_external_lio_diagnostic_only": {
                "sim3_rmse_m": float(np.sqrt(np.mean(ape.error * ape.error))),
                "se3_rmse_m": float(np.sqrt(np.mean(ape_se3.error * ape_se3.error))),
                "sim3_scale": float(sim3_scale),
                "n": int(len(ape.error)),
            },
            "rpe_vs_external_lio_no_alignment": {
                "d0.5s": {"translation": stats(rpe_t05, "m"),
                           "rotation_deg": stats(rpe_r05, "deg"),
                           "segments_30s": segment_metrics(rpe_times05, rpe_t05, rpe_r05)},
                "d1.0s": {"translation": stats(rpe_t, "m"),
                           "rotation_deg": stats(rpe_r, "deg"),
                           "segments_30s": segment_metrics(rpe_times, rpe_t, rpe_r)},
                "d2.0s": {"translation": stats(rpe_t2, "m"),
                           "rotation_deg": stats(rpe_r2, "deg"),
                           "segments_30s": segment_metrics(rpe_times2, rpe_t2, rpe_r2)},
            },
            "endpoint_vs_external_lio": {
                "stamp": endpoint_t,
                "translation_error_m": float(np.linalg.norm(endpoint_est - endpoint_ref)),
                "est_p_wi": endpoint_est.tolist(),
                "ref_p_wi": endpoint_ref.tolist(),
            },
            "first_last_displacement_m": float(np.linalg.norm(
                run["poses"][-1, :3, 3] - run["poses"][0, :3, 3])),
            "reprojection_fixed_hosts_px": stats(proj_a, "px"),
            "reprojection_segments_30s": proj_segments,
            "factor_log": run["log"],
        }
        report["runs"][name] = run_report

    if base_name in runs:
        base_proj = report["runs"][base_name]["reprojection_fixed_hosts_px"]
        for name, run in runs.items():
            cur = report["runs"][name]["reprojection_fixed_hosts_px"]
            if base_proj.get("rmse") and cur.get("rmse"):
                report["runs"][name]["projection_rmse_delta_vs_baseline_px"] = (
                    cur["rmse"] - base_proj["rmse"]
                )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n",
                           encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
