#!/usr/bin/env python3
"""Evaluation-only map layering diagnostics and trajectory hf_theta.

The PCD readers never modify, filter or rewrite inputs. Sampling is
evaluation-only. ``sep_cm`` reports spacing between significant peaks in a
plane-core normal histogram; ``hf_theta`` is the 3-tap high-frequency rotation
change along a trajectory. Neither is independent per-point truth or an
accuracy acceptance metric.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from audit_colored_pcd import AuditError, iter_chunks, read_validated_header
from trajectory_metrics import quat_to_matrix, read_tum


SCHEMA = "super_livo_mapping_e/map_layer_diagnostics/v1"
COORDINATE_RANGE_M = 1.0e4
LOCAL_BLOCK_POINTS = 50000


def _finite_stats(values):
    values = np.asarray(values, dtype=np.float64)
    if not values.size or not np.any(np.isfinite(values)):
        return None
    values = values[np.isfinite(values)]
    return {
        "count": int(values.size),
        "mean": float(np.mean(values)),
        "median": float(np.median(values)),
        "p90": float(np.percentile(values, 90)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
        "rms": float(np.sqrt(np.mean(values * values))),
    }


def _unique_label(base, existing):
    label = base
    suffix = 1
    while label in existing:
        label = "%s_%d" % (base, suffix)
        suffix += 1
    return label


def load_sampled_xyz(path, sample_size, seed):
    """Read a deterministic evaluation sample from a binary PCD."""
    path, header, file_size = read_validated_header(path)
    if sample_size <= 0:
        raise AuditError("sample_size must be positive")
    total = header.points
    rng = np.random.default_rng(seed)
    if total <= sample_size:
        selected = np.arange(total, dtype=np.int64)
    else:
        selected = np.sort(rng.choice(total, size=sample_size, replace=False))
    pieces = []
    nonfinite = 0
    out_of_range = 0
    for start, chunk in iter_chunks(path, header):
        end = start + len(chunk)
        lo = int(np.searchsorted(selected, start, side="left"))
        hi = int(np.searchsorted(selected, end, side="left"))
        if lo == hi:
            continue
        local = selected[lo:hi] - start
        xyz = np.column_stack([
            chunk[axis][local].reshape(-1).astype(np.float64)
            for axis in ("x", "y", "z")
        ])
        finite = np.isfinite(xyz).all(axis=1)
        nonfinite += int(np.count_nonzero(~finite))
        finite_xyz = xyz[finite]
        if len(finite_xyz):
            in_range = np.abs(finite_xyz).max(axis=1) < COORDINATE_RANGE_M
            out_of_range += int(np.count_nonzero(~in_range))
            if np.any(in_range):
                pieces.append(finite_xyz[in_range])
    points = np.concatenate(pieces, axis=0) if pieces else np.empty((0, 3), dtype=np.float64)
    return points, {
        "path": str(path.resolve()),
        "bytes": int(file_size),
        "header_points": int(total),
        "fields": list(header.fields),
        "sample_size_requested": int(sample_size),
        "sampled_rows": int(len(selected)),
        "finite_in_range_rows": int(len(points)),
        "excluded_nonfinite_rows": int(nonfinite),
        "excluded_out_of_range_rows": int(out_of_range),
        "seed": int(seed),
    }


def local_plane_thickness(points, knn_k):
    """Median/p90 normal residual to each sampled point's local kNN plane."""
    if len(points) < 3:
        return {"status": "skipped", "reason": "too_few_points"}
    try:
        from scipy.spatial import cKDTree
    except ImportError:
        return {"status": "skipped", "reason": "scipy_unavailable"}
    k = min(int(knn_k), len(points))
    if k < 3:
        return {"status": "skipped", "reason": "too_few_neighbors"}
    tree = cKDTree(points)
    distances = np.empty(len(points), dtype=np.float64)
    for start in range(0, len(points), LOCAL_BLOCK_POINTS):
        block = points[start:start + LOCAL_BLOCK_POINTS]
        _, indices = tree.query(block, k=k, workers=1)
        if k == 1:
            indices = indices[:, None]
        neighbors = points[indices]
        center = neighbors.mean(axis=1)
        centered = neighbors - center[:, None, :]
        covariance = np.einsum("nki,nkj->nij", centered, centered) / float(k)
        _, eigenvectors = np.linalg.eigh(covariance)
        normals = eigenvectors[:, :, 0]
        residual = np.abs(np.einsum("ni,ni->n", block - center, normals))
        distances[start:start + len(block)] = residual
    mm = distances * 1000.0
    return {
        "status": "ok",
        "knn_k": int(k),
        "point_count": int(len(points)),
        "distance_mm": _finite_stats(mm),
        "p50_mm": float(np.percentile(mm, 50)),
        "p75_mm": float(np.percentile(mm, 75)),
        "p90_mm": float(np.percentile(mm, 90)),
        "p95_mm": float(np.percentile(mm, 95)),
        "p99_mm": float(np.percentile(mm, 99)),
        "fraction_gt_5cm": float(np.mean(distances > 0.05)),
        "fraction_gt_10cm": float(np.mean(distances > 0.10)),
        "interpretation": (
            "Local kNN plane-thickness diagnostic on a deterministic sample; "
            "edges, vegetation and non-planar clutter raise the tail. Not "
            "per-point accuracy."
        ),
    }


def _peaks(histogram, min_rel, min_sep_bins):
    if histogram.size < 3:
        return []
    smooth = np.convolve(histogram, np.ones(3) / 3.0, mode="same")
    top = float(smooth.max())
    if top <= 0.0:
        return []
    candidates = [
        i for i in range(1, smooth.size - 1)
        if smooth[i] >= smooth[i - 1]
        and smooth[i] >= smooth[i + 1]
        and smooth[i] >= min_rel * top
    ]
    candidates.sort(key=lambda index: -smooth[index])
    keep = []
    for index in candidates:
        if all(abs(index - other) >= min_sep_bins for other in keep):
            keep.append(index)
    return sorted(keep)


def global_plane_layering(points, seed, plane_h, bin_m, want_planes,
                          ransac_iterations, ransac_sample_size,
                          min_inlier_fraction, min_core_points,
                          peak_min_rel, min_sep_m, inlier_threshold_m=0.05):
    """Iterative RANSAC plane cores with significant normal-histogram peaks."""
    if len(points) < max(3, min_core_points):
        return {
            "status": "skipped",
            "reason": "too_few_points",
            "points": int(len(points)),
        }
    try:
        from scipy.spatial import cKDTree  # noqa: F401
    except ImportError:
        return {"status": "skipped", "reason": "scipy_unavailable"}
    rng = np.random.default_rng(seed + 1)
    work = points
    min_sep_bins = max(1, int(round(min_sep_m / bin_m)))
    planes = []
    for plane_index in range(int(want_planes)):
        if len(work) < max(3, min_core_points):
            break
        sub_n = min(int(ransac_sample_size), len(work))
        sub = work[rng.choice(len(work), size=sub_n, replace=False)]
        best_inliers = 0
        best_normal = None
        best_point = None
        for _ in range(int(ransac_iterations)):
            a, b, c = sub[rng.choice(sub_n, size=3, replace=False)]
            normal = np.cross(b - a, c - a)
            norm = float(np.linalg.norm(normal))
            if norm < 1e-9:
                continue
            normal = normal / norm
            distances = np.abs((sub - a) @ normal)
            inliers = int(np.count_nonzero(distances < inlier_threshold_m))
            if inliers > best_inliers:
                best_inliers = inliers
                best_normal = normal
                best_point = a
        if best_normal is None or best_inliers < min_inlier_fraction * sub_n:
            break
        normal = best_normal
        point = best_point
        signed = (work - point) @ normal
        abs_signed = np.abs(signed)
        band = abs_signed < plane_h
        band_points = work[band]
        if len(band_points) < min_core_points:
            work = work[abs_signed > inlier_threshold_m]
            continue
        axis = np.zeros(3, dtype=np.float64)
        axis[int(np.argmin(np.abs(normal)))] = 1.0
        u = np.cross(normal, axis)
        u /= np.linalg.norm(u)
        v = np.cross(normal, u)
        projected = np.column_stack((band_points @ u, band_points @ v))
        low = np.percentile(projected, 5, axis=0)
        high = np.percentile(projected, 95, axis=0)
        core_mask = ((projected >= low) & (projected <= high)).all(axis=1)
        core_offsets = (band_points[core_mask] - point) @ normal
        if len(core_offsets) < min_core_points:
            work = work[abs_signed > inlier_threshold_m]
            continue
        edges = np.arange(-plane_h, plane_h + bin_m / 2.0, bin_m, dtype=np.float64)
        histogram, edges = np.histogram(core_offsets, bins=edges)
        peak_indices = _peaks(histogram.astype(np.float64), peak_min_rel,
                              min_sep_bins)
        peak_cm = [
            float((edges[index] + edges[index + 1]) * 0.5 * 100.0)
            for index in peak_indices
        ]
        sep_cm = [
            round(peak_cm[index + 1] - peak_cm[index], 1)
            for index in range(len(peak_cm) - 1)
        ]
        thickness_mm = np.abs(core_offsets) * 1000.0
        planes.append({
            "plane_index": int(plane_index),
            "normal": [round(float(value), 6) for value in normal],
            "ransac_inlier_count": int(best_inliers),
            "band_point_count": int(len(band_points)),
            "core_point_count": int(len(core_offsets)),
            "core_thickness_p50_mm": float(np.percentile(thickness_mm, 50)),
            "core_thickness_p95_mm": float(np.percentile(thickness_mm, 95)),
            "peak_count": int(len(peak_indices)),
            "peak_positions_cm": [round(value, 1) for value in peak_cm],
            "sep_cm": sep_cm,
        })
        work = work[abs_signed > inlier_threshold_m]

    multi = [plane for plane in planes if plane["peak_count"] >= 2]
    separations = [sep for plane in multi for sep in plane["sep_cm"]]
    summary = {
        "plane_count": len(planes),
        "multi_peak_plane_count": len(multi),
        "multi_peak_sep_cm": separations,
        "min_sep_cm": min(separations) if separations else None,
        "max_sep_cm": max(separations) if separations else None,
    }
    return {
        "status": "ok",
        "plane_count": len(planes),
        "planes": planes,
        "summary": summary,
        "interpretation": (
            "Plane-core 1 cm normal-histogram peaks; sep_cm is spacing between "
            "significant peaks in a RANSAC plane band. Clutter, non-planar "
            "geometry or unrelated parallel surfaces can also create peaks; "
            "this is a geometry consistency diagnostic, not independent truth."
        ),
    }


def _relative_rotation_vectors_deg(quaternions):
    """Axis-angle vectors of R_k^T R_{k+1} from TUM quaternions (x,y,z,w)."""
    q = np.asarray(quaternions, dtype=np.float64)
    norms = np.linalg.norm(q, axis=1, keepdims=True)
    if np.any(norms <= 1e-12):
        raise ValueError("zero quaternion in trajectory")
    q = q / norms
    q0 = q[:-1]
    q1 = q[1:]
    aw, ax, ay, az = q0[:, 3], -q0[:, 0], -q0[:, 1], -q0[:, 2]
    bw, bx, by, bz = q1[:, 3], q1[:, 0], q1[:, 1], q1[:, 2]
    w = aw * bw - ax * bx - ay * by - az * bz
    x = aw * bx + ax * bw + ay * bz - az * by
    y = aw * by - ax * bz + ay * bw + az * bx
    z = aw * bz + ax * by - ay * bx + az * bw
    flip = w < 0.0
    w = np.where(flip, -w, w)
    x = np.where(flip, -x, x)
    y = np.where(flip, -y, y)
    z = np.where(flip, -z, z)
    norm_vec = np.sqrt(x * x + y * y + z * z)
    angle = 2.0 * np.arctan2(norm_vec, w)
    scale = np.where(norm_vec > 1e-12, angle / np.maximum(norm_vec, 1e-12), 2.0)
    vectors = np.column_stack((x * scale, y * scale, z * scale))
    return np.degrees(vectors)


def hf_theta_from_tum(tum, t0=None, t1=None):
    """3-tap hf[k] = 0.5 * ||w[k] - w[k-1]|| in degrees."""
    selected = tum
    if t0 is not None:
        selected = selected[selected[:, 0] >= t0]
    if t1 is not None:
        selected = selected[selected[:, 0] <= t1]
    n = len(selected)
    result = {
        "state_count": int(n),
        "requested_t0": None if t0 is None else float(t0),
        "requested_t1": None if t1 is None else float(t1),
        "time_range_s": [float(selected[0, 0]), float(selected[-1, 0])]
        if n else None,
        "definition": "hf[k]=0.5*||log(R_k^T R_{k+1})-log(R_{k-1}^T R_k)|| deg",
        "interpretation": (
            "High-frequency rotation change along sampled states; depends on "
            "state spacing and includes real curvature, so comparison requires "
            "the same trajectory source and spacing."
        ),
    }
    if n < 3:
        result.update({"status": "skipped", "reason": "too_few_states"})
        return result
    vectors = _relative_rotation_vectors_deg(selected[:, 4:8])
    hf = 0.5 * np.linalg.norm(vectors[1:] - vectors[:-1], axis=1)
    dt = np.diff(selected[:, 0])
    result.update({
        "status": "ok",
        "pair_count": int(len(vectors)),
        "hf_count": int(len(hf)),
        "median_dt_s": float(np.median(dt)),
        "max_dt_s": float(np.max(dt)),
        "median_deg": float(np.median(hf)),
        "p90_deg": float(np.percentile(hf, 90)),
        "rms_deg": float(np.sqrt(np.mean(hf * hf))),
        "max_deg": float(np.max(hf)),
    })
    return result


def _parse_trajectory_arg(text):
    if "=" not in text:
        raise AuditError("--trajectory expects LABEL=PATH, got %r" % text)
    label, raw_path = text.split("=", 1)
    label = label.strip()
    if not label or not raw_path:
        raise AuditError("--trajectory expects nonempty LABEL=PATH, got %r" % text)
    return label, Path(raw_path)


def _write_and_print(report, output):
    text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(text, encoding="utf-8")
    print(text, end="")


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcd", nargs="*", help="binary PCD files to diagnose (read-only)")
    parser.add_argument("--trajectory", action="append", default=[],
                        metavar="LABEL=PATH", help="TUM trajectory for hf_theta")
    parser.add_argument("--output", help="write JSON report here (stdout always emitted)")
    parser.add_argument("--sample-size", type=int, default=100000,
                        help="deterministic PCD sample size (default 100000)")
    parser.add_argument("--seed", type=int, default=524)
    parser.add_argument("--knn-k", type=int, default=16)
    parser.add_argument("--plane-h", type=float, default=0.60)
    parser.add_argument("--bin-m", type=float, default=0.01)
    parser.add_argument("--want-planes", type=int, default=4)
    parser.add_argument("--ransac-iterations", type=int, default=160)
    parser.add_argument("--ransac-sample-size", type=int, default=100000)
    parser.add_argument("--min-inlier-fraction", type=float, default=0.03)
    parser.add_argument("--min-core-points", type=int, default=3000)
    parser.add_argument("--peak-min-rel", type=float, default=0.12)
    parser.add_argument("--min-sep-m", type=float, default=0.04)
    parser.add_argument("--skip-local", action="store_true")
    parser.add_argument("--skip-global", action="store_true")
    parser.add_argument("--t0", type=float, help="optional trajectory window start")
    parser.add_argument("--t1", type=float, help="optional trajectory window end")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not args.pcd and not args.trajectory:
        parser.error("provide at least one PCD or --trajectory")
    if args.sample_size <= 0:
        parser.error("--sample-size must be positive")
    if args.knn_k < 3:
        parser.error("--knn-k must be at least 3")
    if args.plane_h <= 0 or args.bin_m <= 0:
        parser.error("--plane-h and --bin-m must be positive")
    if args.want_planes < 1 or args.ransac_iterations < 1 or args.ransac_sample_size < 3:
        parser.error("RANSAC parameters are too small")
    if args.min_core_points < 3:
        parser.error("--min-core-points must be at least 3")
    if args.min_sep_m <= 0:
        parser.error("--min-sep-m must be positive")
    if args.t0 is not None and args.t1 is not None and args.t0 > args.t1:
        parser.error("--t0 must not exceed --t1")
    try:
        trajectories = [_parse_trajectory_arg(item) for item in args.trajectory]
        inputs = [Path(path) for path in args.pcd] + [path for _, path in trajectories]
        output = Path(args.output) if args.output else None
        if output is not None:
            resolved_output = output.resolve()
            if resolved_output in {path.resolve() for path in inputs}:
                print("diagnostic failed: --output must not overwrite an input", file=sys.stderr)
                return 2
        report = {
            "schema": SCHEMA,
            "inputs_modified": False,
            "evaluation_sampling_only": True,
            "parameters": {
                "sample_size": args.sample_size,
                "seed": args.seed,
                "knn_k": args.knn_k,
                "plane_h_m": args.plane_h,
                "bin_m": args.bin_m,
                "want_planes": args.want_planes,
                "ransac_iterations": args.ransac_iterations,
                "ransac_sample_size": args.ransac_sample_size,
                "min_inlier_fraction": args.min_inlier_fraction,
                "min_core_points": args.min_core_points,
                "peak_min_rel": args.peak_min_rel,
                "min_sep_m": args.min_sep_m,
                "t0": args.t0,
                "t1": args.t1,
            },
            "pcd": {},
            "trajectory_hf_theta": {},
        }
        for path in args.pcd:
            path = Path(path)
            label = _unique_label(path.stem, report["pcd"])
            points, sampling = load_sampled_xyz(path, args.sample_size, args.seed)
            entry = {"sampling": sampling}
            if args.skip_local:
                entry["local_plane_thickness"] = {"status": "skipped", "reason": "requested"}
            else:
                entry["local_plane_thickness"] = local_plane_thickness(points, args.knn_k)
            if args.skip_global:
                entry["global_planes"] = {"status": "skipped", "reason": "requested"}
            else:
                entry["global_planes"] = global_plane_layering(
                    points, args.seed, args.plane_h, args.bin_m, args.want_planes,
                    args.ransac_iterations, args.ransac_sample_size,
                    args.min_inlier_fraction, args.min_core_points,
                    args.peak_min_rel, args.min_sep_m)
            report["pcd"][label] = entry
        used_labels = set()
        for label, path in trajectories:
            if label in used_labels:
                raise AuditError("duplicate trajectory label %r" % label)
            used_labels.add(label)
            tum = read_tum(path)
            entry = hf_theta_from_tum(tum, args.t0, args.t1)
            entry["path"] = str(path.resolve())
            report["trajectory_hf_theta"][label] = entry
        _write_and_print(report, output)
        return 0
    except (AuditError, OSError, ValueError) as exc:
        print("diagnostic failed: %s" % exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
