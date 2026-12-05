#!/usr/bin/env python3
"""Same-protocol evaluation of C image snapshots against Super-LIO T_wl.

The Super-LIO TUM reference in this repository is LiDAR-frame T_wl.  It is
converted to T_wi=T_wl*T_il before comparison; global Sim3/SE3 alignment is for
diagnostics only and is never written back to a snapshot or used online.

Outputs: JSON summary, per-pair CSV, aligned TUM trajectories, segment metrics,
and a few fixed-time camera projections over a supplied LiDAR point cloud.
"""

from __future__ import annotations

import argparse
import copy
import csv
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

try:
    import cv2
except ImportError:  # Projection evidence can be disabled in minimal environments.
    cv2 = None

from evo.core import lie_algebra as lie
from evo.core import metrics, sync, trajectory
from evo.core.metrics import PoseRelation


def stats(values: np.ndarray | list[float], unit: str = "") -> dict[str, Any]:
    a = np.asarray(values, dtype=np.float64)
    if a.size == 0:
        return {"n": 0, "unit": unit}
    return {
        "n": int(a.size),
        "unit": unit,
        "rmse": float(np.sqrt(np.mean(a * a))),
        "mean": float(np.mean(a)),
        "median": float(np.median(a)),
        "p90": float(np.percentile(a, 90)),
        "max": float(np.max(a)),
    }


def quat_matrix(q: np.ndarray) -> np.ndarray:
    n = float(np.dot(q, q))
    if not math.isfinite(n) or n < 1e-12:
        raise ValueError("invalid quaternion")
    return Rotation.from_quat(q / math.sqrt(n)).as_matrix()


def make_tum(timestamps: np.ndarray, positions: np.ndarray, rotations: np.ndarray) -> trajectory.PoseTrajectory3D:
    q_wxyz = Rotation.from_matrix(rotations).as_quat()[:, [3, 0, 1, 2]]
    return trajectory.PoseTrajectory3D(positions, q_wxyz, timestamps)


def load_lio_reference(path: Path, t_il: np.ndarray,
                       input_frame: str = "imu") -> trajectory.PoseTrajectory3D:
    if input_frame not in ("imu", "lidar"):
        raise ValueError("reference frame must be imu or lidar")
    rows = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = line.split()
        if len(s) < 8 or s[0].startswith("#"):
            continue
        try:
            vals = [float(x) for x in s[:8]]
        except ValueError:
            continue
        if not np.isfinite(vals).all():
            continue
        rows.append(vals)
    if not rows:
        raise ValueError(f"no valid TUM rows in {path}")
    a = np.asarray(rows)
    t_wi = []
    for row in a:
        t_body = np.eye(4)
        t_body[:3, :3] = quat_matrix(row[4:8])
        t_body[:3, 3] = row[1:4]
        t_wi.append(t_body @ t_il if input_frame == "lidar" else t_body)
    t_wi = np.asarray(t_wi)
    return make_tum(a[:, 0], t_wi[:, :3, 3], t_wi[:, :3, :3])


def load_snapshot(path: Path) -> tuple[trajectory.PoseTrajectory3D, list[dict[str, Any]], dict[str, Any]]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema") != "c-image-snapshot/v1":
        raise ValueError(f"{path}: unsupported schema")
    samples = [s for s in data["samples"] if s.get("valid")]
    if not samples:
        raise ValueError(f"{path}: no valid poses")
    stamps = np.asarray([s["stamp"] for s in samples], dtype=float)
    positions = np.asarray([np.asarray(s["T_wi"], dtype=float)[:3, 3] for s in samples])
    rotations = np.asarray([np.asarray(s["T_wi"], dtype=float)[:3, :3] for s in samples])
    traj = make_tum(stamps, positions, rotations)
    return traj, samples, data


def associate_interpolated(
    est: trajectory.PoseTrajectory3D,
    ref: trajectory.PoseTrajectory3D,
    max_diff: float,
) -> tuple[trajectory.PoseTrajectory3D, trajectory.PoseTrajectory3D, np.ndarray]:
    """Associate by nearest time, then linearly/SLERP interpolate reference at est stamps.

    Interpolation is only performed inside the reference time range and within
    max_diff of bracketing samples.  The returned reference has exactly est
    timestamps, avoiding evo's nearest-neighbor 100 ms quantization.
    """
    ref_t = ref.timestamps
    est_t = est.timestamps
    kept = []
    ref_poses = []
    for i, t in enumerate(est_t):
        j = int(np.searchsorted(ref_t, t))
        candidates = [k for k in (j - 1, j) if 0 <= k < len(ref_t)]
        if not candidates:
            continue
        nearest = min(candidates, key=lambda k: abs(ref_t[k] - t))
        if abs(ref_t[nearest] - t) > max_diff:
            continue
        # Never extrapolate or clamp beyond the reference time range.
        if t < ref_t[0] or t > ref_t[-1]:
            continue
        if j <= 0 or j >= len(ref_t):
            T = ref.poses_se3[nearest]
        else:
            k0, k1 = j - 1, j
            dt = ref_t[k1] - ref_t[k0]
            alpha = 0.0 if dt <= 1e-12 else float(np.clip((t - ref_t[k0]) / dt, 0.0, 1.0))
            p = (1.0 - alpha) * ref.positions_xyz[k0] + alpha * ref.positions_xyz[k1]
            q0 = Rotation.from_matrix(ref.poses_se3[k0][:3, :3]).as_quat()
            q1 = Rotation.from_matrix(ref.poses_se3[k1][:3, :3]).as_quat()
            if np.dot(q0, q1) < 0.0:
                q1 = -q1
            q = (1.0 - alpha) * q0 + alpha * q1
            q /= max(np.linalg.norm(q), 1e-12)
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat(q).as_matrix()
            T[:3, 3] = p
        kept.append(i)
        ref_poses.append(T)
    kept_arr = np.asarray(kept, dtype=int)
    est_s = trajectory.PoseTrajectory3D(
        est.positions_xyz[kept_arr], est.orientations_quat_wxyz[kept_arr], est_t[kept_arr]
    )
    ref_arr = np.asarray(ref_poses)
    ref_s = make_tum(est_t[kept_arr], ref_arr[:, :3, 3], ref_arr[:, :3, :3])
    return ref_s, est_s, kept_arr


def rpe_by_time(
    est: trajectory.PoseTrajectory3D,
    ref: trajectory.PoseTrajectory3D,
    delta_s: float,
    tol: float = 0.06,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    ts = est.timestamps
    pe = est.poses_se3
    pr = ref.poses_se3
    trans: list[float] = []
    rot: list[float] = []
    times: list[float] = []
    for i in range(len(ts)):
        target = ts[i] + delta_s
        j = int(np.searchsorted(ts, target))
        candidates = [k for k in (j - 1, j, j + 1) if 0 <= k < len(ts)]
        if not candidates:
            continue
        j = min(candidates, key=lambda k: abs(ts[k] - target))
        if abs(ts[j] - target) > tol:
            continue
        e_est = np.linalg.inv(pe[i]) @ pe[j]
        e_ref = np.linalg.inv(pr[i]) @ pr[j]
        e_diff = np.linalg.inv(e_ref) @ e_est
        trans.append(float(np.linalg.norm(e_diff[:3, 3])))
        rot.append(float(lie.so3_log_angle(e_diff[:3, :3], degrees=True)))
        times.append(ts[i])
    return np.asarray(trans), np.asarray(rot), np.asarray(times)


def align_est(ref: trajectory.PoseTrajectory3D, est: trajectory.PoseTrajectory3D,
              correct_scale: bool) -> tuple[trajectory.PoseTrajectory3D, Any, float]:
    aligned = copy.deepcopy(est)
    result = aligned.align(ref, correct_scale=correct_scale)
    scale = float(result[2]) if correct_scale and result is not None and len(result) > 2 else 1.0
    # evo returns the alignment applied to est; retain rotation/translation for metadata.
    return aligned, result, scale


def segment_metrics(times: np.ndarray, trans: np.ndarray, rot: np.ndarray,
                    duration: float = 30.0) -> list[dict[str, Any]]:
    if times.size == 0:
        return []
    origin = float(times[0])
    segments = []
    start = 0.0
    while start <= times[-1] - origin + 1e-9:
        mask = (times - origin >= start) & (times - origin < start + duration)
        if np.any(mask):
            segments.append({
                "start_s": start,
                "end_s": start + duration,
                "trans": stats(trans[mask], "m"),
                "rot_deg": stats(rot[mask], "deg"),
            })
        start += duration
    return segments


def read_pcd_xyz(path: Path, max_points: int) -> np.ndarray:
    """Read xyz from binary/ascii PCD without requiring open3d."""
    with path.open("rb") as f:
        fields: list[str] = []
        sizes: list[int] = []
        n = 0
        data_type = ""
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"bad PCD header: {path}")
            text = line.decode("ascii", errors="ignore").strip()
            if not text or text.startswith("#"):
                continue
            parts = text.split()
            key = parts[0].upper()
            if key == "FIELDS":
                fields = parts[1:]
            elif key == "SIZE":
                sizes = [int(x) for x in parts[1:]]
            elif key == "POINTS":
                n = int(parts[1])
            elif key == "DATA":
                data_type = parts[1].lower()
                break
        if "x" not in fields or "y" not in fields or "z" not in fields:
            raise ValueError("PCD lacks xyz fields")
        ix, iy, iz = (fields.index(k) for k in ("x", "y", "z"))
        if data_type == "binary":
            if len(sizes) != len(fields):
                raise ValueError("unsupported PCD layout")
            stride = sum(sizes)
            raw = f.read(n * stride)
            if len(raw) < n * stride:
                raise ValueError("truncated binary PCD")
            dtype = np.dtype([(name, "<f4" if size == 4 else "<f8")
                              for name, size in zip(fields, sizes)])
            arr = np.frombuffer(raw, dtype=dtype, count=n)
            xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
        elif data_type == "ascii":
            arr = np.loadtxt(f, max_rows=n)
            xyz = arr[:, [ix, iy, iz]].astype(np.float64)
        else:
            raise ValueError(f"unsupported PCD DATA={data_type}")
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if max_points > 0 and len(xyz) > max_points:
        sel = np.random.default_rng(0).choice(len(xyz), max_points, replace=False)
        xyz = xyz[sel]
    return xyz


def project_points(p_world: np.ndarray, t_wc: np.ndarray, k: np.ndarray,
                   width: int, height: int) -> tuple[np.ndarray, np.ndarray]:
    p_c = (t_wc[:3, :3].T @ (p_world - t_wc[:3, 3]).T).T
    valid = p_c[:, 2] >= 0.5
    uv = np.full((len(p_c), 2), np.nan)
    z = p_c[:, 2]
    uv[:, 0] = k[0, 0] * p_c[:, 0] / np.maximum(z, 1e-9) + k[0, 2]
    uv[:, 1] = k[1, 1] * p_c[:, 1] / np.maximum(z, 1e-9) + k[1, 2]
    valid &= np.isfinite(uv).all(axis=1)
    valid &= (uv[:, 0] >= 2) & (uv[:, 0] < width - 2)
    valid &= (uv[:, 1] >= 2) & (uv[:, 1] < height - 2)
    return uv, valid


def interpolate_pose_at(traj: trajectory.PoseTrajectory3D, t: float) -> np.ndarray | None:
    if t < traj.timestamps[0] or t > traj.timestamps[-1]:
        return None
    j = int(np.searchsorted(traj.timestamps, t))
    if j <= 0:
        return traj.poses_se3[0]
    if j >= len(traj.timestamps):
        return traj.poses_se3[-1]
    dt = traj.timestamps[j] - traj.timestamps[j - 1]
    alpha = float(np.clip((t - traj.timestamps[j - 1]) / max(dt, 1e-12), 0, 1))
    p = (1 - alpha) * traj.positions_xyz[j - 1] + alpha * traj.positions_xyz[j]
    q0 = Rotation.from_matrix(traj.poses_se3[j - 1][:3, :3]).as_quat()
    q1 = Rotation.from_matrix(traj.poses_se3[j][:3, :3]).as_quat()
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = (1 - alpha) * q0 + alpha * q1
    t_wi = np.eye(4)
    t_wi[:3, :3] = Rotation.from_quat(q / max(np.linalg.norm(q), 1e-12)).as_matrix()
    t_wi[:3, 3] = p
    return t_wi


def load_texture_frame(path: Path) -> dict[str, Any]:
    meta: dict[str, Any] = {}
    points: list[list[float]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = line.split()
        if not s:
            continue
        if s[0] in ("t_cloud", "t_img", "points"):
            meta[s[0]] = float(s[1])
        elif s[0] == "fx":
            meta["K"] = np.array([[float(s[1]), 0, float(s[5])],
                                  [0, float(s[3]), float(s[7])], [0, 0, 1]])
        elif s[0] == "T_wc_lio":
            meta["T_wc_lio"] = np.asarray([float(x) for x in s[1:]]).reshape(4, 4)
        elif len(s) == 3:
            points.append([float(x) for x in s])
    meta["xyz"] = np.asarray(points, dtype=float)
    return meta


def projection_evidence(
    aligned_estimates: dict[str, trajectory.PoseTrajectory3D],
    frame_glob: str | None,
    output_dir: Path,
    views: int,
    max_time_diff: float = 0.06,
) -> dict[str, Any]:
    """Project the same frozen world points at fixed texture-bench views.

    aligned_estimates are diagnostics-only Sim3-aligned trajectories.  The
    reference projection comes from T_wc_lio in each frame dump.  The reported
    displacement is geometric reprojection disagreement, not photo ground truth.
    """
    if not frame_glob:
        return {"status": "not_requested"}
    files = sorted(Path().glob(frame_glob)) if not Path(frame_glob).is_absolute() else sorted(Path("/").glob(frame_glob.lstrip("/")))
    # Path.glob cannot handle absolute patterns directly on all Python versions.
    if Path(frame_glob).is_absolute() and not files:
        import glob as glob_module
        files = [Path(p) for p in sorted(glob_module.glob(frame_glob))]
    if not files:
        return {"status": "no_frames", "glob": frame_glob}
    selected = np.linspace(0, len(files) - 1, min(views, len(files))).astype(int)
    result: dict[str, Any] = {
        "glob": frame_glob,
        "type": "fixed_world_points_reprojection_displacement",
        "ground_truth": False,
        "alignment": "each estimator globally Sim3-aligned to LIO for diagnostics only",
        "views": [],
        "aggregate": {},
    }
    for idx in selected:
        frame = load_texture_frame(files[int(idx)])
        t = float(frame["t_cloud"])
        xyz = frame["xyz"]
        k = frame["K"]
        width, height = 640, 512
        uv_ref, z_ref = project_points(xyz, frame["T_wc_lio"], k, width, height)
        valid = np.isfinite(uv_ref).all(axis=1) & (z_ref >= 0.5)
        # 2px z-buffer: retain near points in each cell to limit occluded background.
        keep = np.zeros(len(xyz), dtype=bool)
        grid: dict[tuple[int, int], list[int]] = {}
        for i in np.where(valid)[0]:
            key = (int(uv_ref[i, 0]) // 2, int(uv_ref[i, 1]) // 2)
            grid.setdefault(key, []).append(int(i))
        for ids in grid.values():
            zmin = min(z_ref[i] for i in ids)
            for i in ids:
                if z_ref[i] <= zmin + 0.35:
                    keep[i] = True
        view: dict[str, Any] = {
            "frame": files[int(idx)].name,
            "t_cloud": t,
            "t_img": frame.get("t_img"),
            "points": int(keep.sum()),
        }
        for name, traj in aligned_estimates.items():
            t_wi = interpolate_pose_at(traj, t)
            if t_wi is None:
                view[name] = {"status": "outside_time_range"}
                continue
            # aligned TUM is T_wi; convert to T_wl then T_wc because the frozen
            # world points and T_wc_lio reference are in the LiDAR/world map.
            t_wc = t_wi @ projection_evidence.t_il_inv @ projection_evidence.t_lc
            uv, z = project_points(xyz, t_wc, k, width, height)
            both = keep & np.isfinite(uv).all(axis=1) & (z >= 0.5)
            delta = np.linalg.norm(uv[both] - uv_ref[both], axis=1)
            if delta.size < 30:
                view[name] = {"status": "insufficient_common_points", "n": int(delta.size)}
            else:
                view[name] = {
                    "status": "ok",
                    "n": int(both.sum()),
                    "displacement_px": stats(delta, "px"),
                    "median_delta_px": float(np.median(delta)),
                    "p90_delta_px": float(np.percentile(delta, 90)),
                }
        result["views"].append(view)
    for name in aligned_estimates:
        good = [v[name] for v in result["views"] if v.get(name, {}).get("status") == "ok"]
        result["aggregate"][name] = {
            "views_ok": len(good),
            "views_total": len(result["views"]),
            "median_delta_px_over_views": float(np.median([v["median_delta_px"] for v in good]))
            if good else None,
            "note": "0 valid views means fixed-view projection failed or lacked common points; it must not be interpreted as zero error",
        }
    return result


def evaluate(
    name: str,
    est: trajectory.PoseTrajectory3D,
    ref: trajectory.PoseTrajectory3D,
    max_diff: float,
    output_dir: Path,
    segment_duration: float,
) -> tuple[dict[str, Any], trajectory.PoseTrajectory3D, np.ndarray]:
    ref_s, est_s, kept = associate_interpolated(est, ref, max_diff)
    if len(kept) < 10:
        raise ValueError(f"{name}: only {len(kept)} synchronized poses")
    summary: dict[str, Any] = {
        "n_est": int(len(est.timestamps)),
        "n_ref": int(len(ref.timestamps)),
        "n_sync": int(len(kept)),
        "coverage_of_est": float(len(kept) / len(est.timestamps)),
        "association": "nearest within max_diff; reference position/SLERP interpolated at est stamp",
        "max_diff_s": max_diff,
    }
    for mode, scale in (("align_scale", True), ("align_only", False)):
        est_aligned, transform, fit_scale = align_est(ref_s, est_s, scale)
        ape = metrics.APE(PoseRelation.translation_part)
        ape.process_data((ref_s, est_aligned))
        summary[f"ape_{mode}"] = stats(ape.error, "m")
        if scale:
            summary["sim3_scale_diagnostic_only"] = fit_scale
        else:
            r_a, t_a, _ = transform
            se3 = np.eye(4)
            se3[:3, :3] = r_a
            se3[:3, 3] = t_a
            summary["se3_transform_diagnostic_only"] = se3.tolist()
        if mode == "align_scale":
            est_a = est_aligned
    summary["path_len_est_raw_sync_m"] = float(est_s.path_length)
    summary["path_len_ref_sync_m"] = float(ref_s.path_length)
    summary["path_ratio_est_ref"] = summary["path_len_est_raw_sync_m"] / max(
        summary["path_len_ref_sync_m"], 1e-9
    )
    summary["rpe"] = {}
    all_pairs: list[dict[str, Any]] = []
    for delta in (0.5, 1.0, 2.0):
        te, re, times = rpe_by_time(est_a, ref_s, delta)
        summary["rpe"][f"d{delta:.1f}s"] = {
            "translation": stats(te, "m"),
            "rotation": stats(re, "deg"),
            "segments_30s": segment_metrics(times, te, re, segment_duration),
        }
        if delta == 1.0:
            win = 11
            if len(re) > win:
                padded = np.pad(re, win // 2, mode="edge")
                slow = np.convolve(padded, np.ones(win) / win, mode="valid")
                hf = re - slow[:len(re)]
                summary["rot_hf_delta1s"] = {
                    "std_deg": float(np.std(hf)),
                    "mean_abs_deg": float(np.mean(re)),
                    "n": int(len(re)),
                    "slow_window_samples": win,
                }
            for t, et, er in zip(times, te, re):
                all_pairs.append({"base_stamp": t, "delta_s": delta,
                                  "trans_error_m": et, "rot_error_deg": er})
    with (output_dir / f"{name}_pairs.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["base_stamp", "delta_s", "trans_error_m", "rot_error_deg"])
        writer.writeheader()
        writer.writerows(all_pairs)
    with (output_dir / f"{name}_aligned.tum").open("w", encoding="utf-8") as f:
        q = est_a.orientations_quat_wxyz
        for t, p, qwxyz in zip(est_a.timestamps, est_a.positions_xyz, q):
            f.write(f"{t:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                    f"{qwxyz[1]:.9f} {qwxyz[2]:.9f} {qwxyz[3]:.9f} {qwxyz[0]:.9f}\n")
    return summary, ref_s, kept


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", action="append", required=True,
                        help="name=path; repeat for DM-VIO/visual_c")
    parser.add_argument("--reference-twl", required=True)
    parser.add_argument("--reference-frame", choices=("imu", "lidar"), default="lidar",
                        help="Retail legacy pose file/texture dump is T_wl; use imu only for verified /lio/odom T_wi exports")
    parser.add_argument("--extrinsics", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--max-diff", type=float, default=0.06)
    parser.add_argument("--segment-duration", type=float, default=30.0)
    parser.add_argument("--texture-frames", help="glob of f_*.txt texture-bench frame dumps")
    parser.add_argument("--projection-views", type=int, default=8)
    args = parser.parse_args()

    ext = json.loads(Path(args.extrinsics).read_text(encoding="utf-8"))
    t_il = np.asarray(ext["T_il"], dtype=float)
    t_ic = np.asarray(ext["T_ic"], dtype=float)
    t_lc = np.asarray(ext.get("T_cl", np.linalg.inv(t_ic @ t_il)), dtype=float)
    t_lc = np.linalg.inv(t_lc) if "T_cl" in ext else t_lc
    ref = load_lio_reference(Path(args.reference_twl), t_il, args.reference_frame)
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    snapshots = {}
    aligned_for_projection = {}
    alignment_transforms = {}
    report: dict[str, Any] = {
        "schema": "c-evaluation/v1",
        "reference": {
            "path": str(Path(args.reference_twl).resolve()),
            "input_frame": args.reference_frame,
            "comparison_frame": "T_wi" if args.reference_frame == "imu" else "T_wi=T_wl*T_il",
            "independent_ground_truth": False,
            "limitation": "Super-LIO is the same-estimator family/reference, not independent truth.",
        },
        "alignment": "Umeyama on associated poses; Sim3/SE3 diagnostics only; raw snapshots unchanged",
        "sources": {},
    }
    for item in args.snapshot:
        name, path_text = item.split("=", 1)
        est, samples, raw = load_snapshot(Path(path_text))
        snapshots[name] = (est, samples, raw)
        summary, ref_s, _ = evaluate(name, est, ref, args.max_diff, out, args.segment_duration)
        # Fit Sim3 on associated poses, then apply that same transform to the
        # FULL estimator trajectory so projection views before/after the
        # associated subset remain available.
        ref_assoc, est_assoc, _ = associate_interpolated(est, ref, args.max_diff)
        _, fit_result, fit_scale = align_est(ref_assoc, copy.deepcopy(est_assoc), True)
        fit_r_a, fit_t_a, _ = fit_result
        fit_se3 = np.eye(4)
        fit_se3[:3, :3] = fit_r_a
        fit_se3[:3, 3] = fit_t_a
        aligned_for_projection[name] = copy.deepcopy(est)
        aligned_for_projection[name].scale(fit_scale)
        aligned_for_projection[name].transform(fit_se3)
        alignment_transforms[name] = {"scale": fit_scale, "T_world_est": fit_se3.tolist()}
        summary["scale_declared"] = raw.get("scale")
        summary["source_sha256"] = raw.get("source", {}).get("input_sha256")
        summary["time"] = raw.get("time")
        # Coverage of all image frames is approximated against the reference
        # image-rate TWL stream; initialized/tracking metadata is supplemented
        # by the caller via logs, never inferred from missing TUM rows alone.
        summary["reference_time_coverage"] = {
            "first": float(ref.timestamps[0]), "last": float(ref.timestamps[-1])
        }
        report["sources"][name] = summary
    projection_evidence.t_lc = t_lc
    projection_evidence.t_il_inv = np.linalg.inv(t_il)
    report["projection"] = projection_evidence(
        aligned_for_projection, args.texture_frames, out, args.projection_views
    )
    report["projection"]["alignment_transforms"] = alignment_transforms
    (out / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n",
                                     encoding="utf-8")
    print(json.dumps({name: {
        "n_sync": s["n_sync"],
        "ape_sim3_rmse": s["ape_align_scale"]["rmse"],
        "ape_se3_rmse": s["ape_align_only"]["rmse"],
        "rpe_t1": s["rpe"]["d1.0s"]["translation"],
        "rpe_rot1": s["rpe"]["d1.0s"]["rotation"],
        "hf": s.get("rot_hf_delta1s"),
        "path_ratio": s["path_ratio_est_ref"],
    } for name, s in report["sources"].items()}, indent=2))
    print(f"[eval] wrote {out / 'summary.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
