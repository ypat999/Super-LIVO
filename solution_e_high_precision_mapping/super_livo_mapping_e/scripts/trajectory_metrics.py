#!/usr/bin/env python3
"""Trajectory metrics with explicit reference provenance and no Sim(3).

The Retail FL2 TUM is a user-designated working ground truth. Whether an
estimated trajectory participated in map construction from that same source
is separate metadata: zero ATE after v2 anchoring is not independent evidence.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def read_tum(path):
    rows = []
    for line in Path(path).read_text().splitlines():
        if not line or line.startswith("#"):
            continue
        vals = [float(x) for x in line.split()]
        if len(vals) >= 8 and np.all(np.isfinite(vals[:8])):
            q = np.asarray(vals[4:8], dtype=float)
            if np.linalg.norm(q) <= 1e-12:
                raise ValueError(f"Zero quaternion in {path} at t={vals[0]}")
            rows.append(vals[:8])
    if not rows:
        raise ValueError(f"No valid TUM rows in {path}")
    a = np.asarray(rows)
    a = a[np.argsort(a[:, 0], kind="stable")]
    unique = []
    for row in a:
        if unique and abs(row[0] - unique[-1][0]) <= 1e-9:
            unique[-1] = row
        else:
            unique.append(row)
    return np.asarray(unique)


def quat_to_matrix(q):
    """TUM qx qy qz qw, normalized; accepts (...,4)."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = np.moveaxis(q, -1, 0)
    return np.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
    ], axis=-1).reshape(q.shape[:-1] + (3, 3))


def rotation_angle_deg(a, b):
    """Angle of R_a^T R_b for paired rotation matrices."""
    rel = np.swapaxes(a, -1, -2) @ b
    cosine = (np.trace(rel, axis1=-2, axis2=-1) - 1.0) * 0.5
    return np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))


def match(est, ref, max_dt=0.05):
    idx = np.searchsorted(ref[:, 0], est[:, 0])
    pairs = []
    for i, t in enumerate(est[:, 0]):
        choices = [j for j in (idx[i] - 1, idx[i]) if 0 <= j < len(ref)]
        if not choices:
            continue
        j = min(choices, key=lambda k: abs(ref[k, 0] - t))
        if abs(ref[j, 0] - t) <= max_dt:
            pairs.append((i, j))
    return pairs


def rigid_se3(pe, pr):
    """Return R,t minimizing ||R pe_i + t - pr_i|| with scale exactly 1."""
    me, mr = pe.mean(0), pr.mean(0)
    u, _, vt = np.linalg.svd((pe - me).T @ (pr - mr))
    correction = np.eye(3)
    # Column-vector convention: H=sum p q^T=U S V^T and R=V D U^T.
    if np.linalg.det(vt.T @ u.T) < 0:
        correction[2, 2] = -1
    rot = vt.T @ correction @ u.T
    trans = mr - rot @ me
    return rot, trans


def stats(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return None
    return {
        "mean": float(np.mean(values)),
        "median": float(np.median(values)),
        "rmse": float(np.sqrt(np.mean(values * values))),
        "p90": float(np.percentile(values, 90)),
        "p95": float(np.percentile(values, 95)),
        "p99": float(np.percentile(values, 99)),
        "max": float(np.max(values)),
        "std": float(np.std(values)),
    }


def evaluate_loop_residuals(tum, loops_path):
    """Compare verified loop measurements with trajectory-composed relatives.

    ``from``/``to`` are zero-based row indices in the sorted, deduplicated TUM
    array (the PGO input convention).  E's T_from_to is T_w_from^-1 T_w_to:
    the pose of the ``to`` frame expressed in the ``from`` frame.  This is the
    inverse of ICP's T_to_from matrix.
    """
    raw = json.loads(Path(loops_path).read_text(encoding="utf-8"))
    loops = raw.get("loops", []) if isinstance(raw, dict) else raw
    rotations = quat_to_matrix(tum[:, 4:8])
    positions = tum[:, 1:4]
    records = []
    for index, loop in enumerate(loops):
        if not loop.get("geometrically_verified", True):
            continue
        a, b = int(loop["from"]), int(loop["to"])
        if not (0 <= a < len(tum) and 0 <= b < len(tum)):
            raise ValueError(f"loop {index} endpoint outside TUM state range: {a},{b}")
        measured = np.asarray(loop["T_from_to"], dtype=float)
        if measured.shape != (4, 4) or not np.all(np.isfinite(measured)):
            raise ValueError(f"loop {index} has invalid T_from_to")
        # T_from_to = T_w_from^-1 * T_w_to.
        relative_rotation = rotations[a].T @ rotations[b]
        relative_translation = rotations[a].T @ (positions[b] - positions[a])
        rotation_error = relative_rotation.T @ measured[:3, :3]
        cosine = (np.trace(rotation_error) - 1.0) * 0.5
        angle_deg = float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))
        translation_error_m = float(np.linalg.norm(measured[:3, 3] - relative_translation))
        records.append({
            "from": a,
            "to": b,
            "translation_error_m": translation_error_m,
            "rotation_error_deg": angle_deg,
            "measured_fitness": loop.get("fitness"),
        })
    return {
        "loop_count": len(records),
        "state_index_semantics": "zero-based sorted/deduplicated TUM row order",
        "translation_error_m": stats([r["translation_error_m"] for r in records]),
        "rotation_error_deg": stats([r["rotation_error_deg"] for r in records]),
        "loops": records,
        "interpretation": (
            "Relative loop-edge consistency against ICP measurements; not independent "
            "trajectory truth or proof of absolute accuracy."
        ),
    }


def evaluate(est, ref, max_dt=0.05, allow_se3=False, rpe_delta_s=1.0,
             reference_profile="unspecified", estimation_provenance="unclassified"):
    pairs = match(est, ref, max_dt)
    if not pairs:
        raise ValueError("No timestamp-matched poses; verify clock domain and TUM origin")
    ei, ri = np.asarray(pairs).T
    te, tr = est[ei, 0], ref[ri, 0]
    pe, pr = est[ei, 1:4].copy(), ref[ri, 1:4]
    re_, rr = quat_to_matrix(est[ei, 4:8]), quat_to_matrix(ref[ri, 4:8])
    alignment = "none"
    if allow_se3:
        rot, trans = rigid_se3(pe, pr)
        pe = (rot @ pe.T).T + trans
        re_ = rot[None, :, :] @ re_
        alignment = "SE3_rigid_fixed_scale"
    translation = np.linalg.norm(pe - pr, axis=1)
    rotation_deg = rotation_angle_deg(re_, rr)

    # RPE pairs use estimated-time separation, then independently matched ref
    # indices. No pose interpolation and no free scale are introduced.
    rpe_trans, rpe_rot = [], []
    for k in range(len(ei)):
        target = te[k] + rpe_delta_s
        insertion = np.searchsorted(te, target)
        candidates = [j for j in (insertion - 1, insertion) if 0 <= j < len(te)]
        if not candidates:
            continue
        j = min(candidates, key=lambda index: abs((te[index] - te[k]) - rpe_delta_s))
        if abs((te[j] - te[k]) - rpe_delta_s) > max_dt:
            continue
        de = pe[j] - pe[k]
        dr = pr[j] - pr[k]
        # Express translation errors in the first reference body frame so
        # RPE is not merely a world-frame position difference.
        rpe_trans.append(np.linalg.norm(rr[k].T @ de - rr[k].T @ dr))
        rel_e = re_[k].T @ re_[j]
        rel_r = rr[k].T @ rr[j]
        rpe_rot.append(float(rotation_angle_deg(rel_e[None], rel_r[None])[0]))

    provenance = estimation_provenance.lower()
    same_source = estimation_provenance in {
        "fl2_v2_used_for_reconstruction", "fl2_v2_anchor", "fl2_v2_identical"
    } or ("v2" in provenance and any(token in provenance for token in (
        "same_source", "pgo", "anchor", "reconstruction", "identical", "self")))
    if same_source:
        independence = "NOT_INDEPENDENT: estimate/map uses the designated FL2 v2 reference"
    elif estimation_provenance == "unclassified":
        independence = "UNCLASSIFIED: declare whether FL2 v2 participated before claiming independent accuracy"
    else:
        independence = "NO_DECLARED_V2_DEPENDENCY: still a user-designated FL2 working GT, not mocap/RTK"
    return {
        "reference_profile": reference_profile,
        "reference_kind": "user_designated_FL2_working_ground_truth"
                          if reference_profile == "retail_fl2_v2" else "unspecified_reference",
        "estimation_provenance": estimation_provenance,
        "independence": independence,
        "matched_poses": len(pairs),
        "estimated_poses_total": len(est),
        "reference_poses_total": len(ref),
        "time_coverage_s": [float(te[0]), float(te[-1])],
        "max_match_dt_s": max_dt,
        "alignment": alignment,
        "scale_fitting": False,
        "ate_translation_m": stats(translation),
        "ate_rotation_deg": stats(rotation_deg),
        # Compatibility with the original compare_trajectory JSON keys.
        "ate_rmse_m": float(np.sqrt(np.mean(translation ** 2))),
        "ate_median_m": float(np.median(translation)),
        "ate_p95_m": float(np.percentile(translation, 95)),
        "rpe_delta_s": rpe_delta_s,
        "rpe_pairs": len(rpe_trans),
        "rpe_translation_m": stats(rpe_trans),
        "rpe_rotation_deg": stats(rpe_rot),
        "interpretation": (
            "ATE/RPE compare trajectory values only. If v2 supplied point times, "
            "anchors or camera poses for a map, its cloud NN/plane metrics remain "
            "same-reference consistency, not independent per-point truth."
        ),
    }


def retail_fl2_v2(path="/home/ywj/slam_data/pcd/retail_street_livo_official/"
                       "retail_street_livo_poses_v2.txt"):
    return read_tum(path)
