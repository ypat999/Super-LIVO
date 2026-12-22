#!/usr/bin/env python3
"""Verify trajectory-proposed loop closures against source-preserving PCD.

The input PCD is the E binary cloud with scan_id/point_id. Its world coordinates
are used only to build local submaps; each submap is converted to the candidate
keyframe frame before ICP. Voxel filtering here is computational registration
preprocessing only and never writes or replaces the delivery PCD.

Output loops use e_pose_graph's square-root-information convention.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

try:
    import open3d as o3d
except ImportError as exc:  # pragma: no cover
    raise SystemExit("open3d is required for loop verification") from exc


def load_tum(path):
    a = np.loadtxt(path)
    if a.ndim != 2 or a.shape[1] != 8:
        raise ValueError("TUM must have 8 columns")
    from scipy.spatial.transform import Rotation
    poses = []
    for row in a:
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat(row[4:8]).as_matrix()
        T[:3, 3] = row[1:4]
        poses.append(T)
    return a[:, 0], poses


def read_source_pcd(path):
    with open(path, "rb") as f:
        fields, sizes, types = [], [], []
        header_bytes = 0
        while True:
            line = f.readline()
            header_bytes += len(line)
            parts = line.decode("ascii").strip().split()
            if not parts:
                continue
            if parts[0] == "FIELDS":
                fields = parts[1:]
            elif parts[0] == "SIZE":
                sizes = list(map(int, parts[1:]))
            elif parts[0] == "TYPE":
                types = parts[1:]
            elif parts[0] == "POINTS":
                count = int(parts[1])
            elif parts[0] == "DATA":
                if parts[1] != "binary":
                    raise ValueError("only binary PCD supported")
                break
    import numpy as np
    dtype = np.dtype({
        "names": fields,
        "formats": [{"F": "f", "U": "u", "I": "i"}[t] + str(s)
                    for t, s in zip(types, sizes)],
        "offsets": [sum(sizes[:i]) for i in range(len(sizes))],
        "itemsize": sum(sizes),
    })
    data = np.memmap(path, dtype=dtype, mode="r", offset=header_bytes, shape=count)
    xyz = np.column_stack([data["x"], data["y"], data["z"]]).astype(np.float64)
    scans = data["scan_id"].astype(np.int64)
    return xyz, scans


def information_from_correspondences(source, target, correspondences, T_source_target):
    """Approximate 6x6 point-to-plane information in local frame.

    Rows are [rotation xyz (scaled by point lever arm), translation xyz].
    Returns square-root information and diagnostics.
    """
    if len(correspondences) < 30:
        return None, {"reason": "too_few_correspondences"}
    source_points = np.asarray(source.points)
    target_points = np.asarray(target.points)
    target_normals = np.asarray(target.normals)
    R = T_source_target[:3, :3]
    t = T_source_target[:3, 3]
    H = np.zeros((6, 6))
    used = 0
    for i, j in correspondences:
        p = R @ source_points[i] + t
        n = target_normals[j]
        if not np.all(np.isfinite(n)) or np.linalg.norm(n) < 0.5:
            continue
        # Residual n.(p-q). Rotation Jacobian: -n.[p]x.
        cross = np.cross(p, n)
        J = np.concatenate([cross, n])
        H += np.outer(J, J)
        used += 1
    if used < 30:
        return None, {"reason": "too_few_normals", "used": used}
    eigval, eigvec = np.linalg.eigh(H)
    lo = float(eigval[0])
    hi = float(eigval[-1])
    # A corridor/wall can be strong in translation but weak in yaw. Requiring all
    # six directions prevents fabricating full information for sliding DOF.
    if lo <= 1e-7 or hi / lo > 1e7:
        return None, {"reason": "degenerate_6d_information", "eigenvalues": eigval.tolist()}
    # Scale information conservatively. e_pose_graph interprets matrices as
    # square-root information; L = chol(H) gives L^T L = H.
    # e_pose_graph's CLI schema has separate rotation/translation roots. Use
    # conservative diagonal 3x3 blocks (full cross-correlations are omitted).
    rot_info = H[:3, :3]
    trans_info = H[3:, 3:]
    rot_sqrt = np.linalg.cholesky(rot_info + 1e-9 * np.eye(3))
    trans_sqrt = np.linalg.cholesky(trans_info + 1e-9 * np.eye(3))
    return {"rotation": rot_sqrt, "translation": trans_sqrt}, {
        "eigenvalues": eigval.tolist(), "condition": hi / lo, "used_normals": used,
        "information_order": "rotation_then_translation",
        "note": "separate SPD diagonal-block square roots; cross-correlations omitted"}


def verify_candidate(xyz, scans, poses, index_a, index_b, args):
    # scan_id is the 0-based TUM state index for E full exports.
    def submap(index):
        lo, hi = max(0, index - args.window), min(len(poses), index + args.window + 1)
        mask = (scans >= lo) & (scans < hi)
        points_w = xyz[mask]
        if len(points_w) < 100:
            return None, None
        T_w_a = poses[index]
        points_a = (T_w_a[:3, :3].T @ (points_w - T_w_a[:3, 3]).T).T
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points_a)
        cloud = cloud.voxel_down_sample(args.voxel)
        cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
            radius=args.normal_radius, max_nn=30))
        return cloud, int(mask.sum())

    source, raw_a = submap(index_a)
    target, raw_b = submap(index_b)
    if source is None or target is None:
        return False, {"reason": "insufficient_submap_points"}
    T_wa, T_wb = poses[index_a], poses[index_b]
    initial = np.linalg.inv(T_wb) @ T_wa
    result = o3d.pipelines.registration.registration_icp(
        source, target, args.max_correspondence_distance, initial,
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=args.max_iterations))
    T = result.transformation
    fitness = float(result.fitness)
    rmse = float(result.inlier_rmse)
    correction = np.linalg.inv(initial) @ T
    dt = float(np.linalg.norm(correction[:3, 3]))
    from scipy.spatial.transform import Rotation
    dr = float(np.linalg.norm(Rotation.from_matrix(correction[:3, :3]).as_rotvec()))
    correspondences = result.correspondence_set
    info, info_diag = information_from_correspondences(
        source, target, correspondences, T)
    accepted = (fitness >= args.min_fitness and rmse <= args.max_rmse and
               dt <= args.max_translation_correction and
               dr <= args.max_rotation_correction and info is not None)
    audit = {
        "from": index_a, "to": index_b, "accepted": bool(accepted),
        "raw_source_points": raw_a, "raw_target_points": raw_b,
        "source_points": len(source.points), "target_points": len(target.points),
        "fitness": fitness, "inlier_rmse_m": rmse,
        "translation_correction_m": dt, "rotation_correction_rad": dr,
        "T_to_from_icp": T.tolist(), "information_diagnostics": info_diag,
        "thresholds": {"min_fitness": args.min_fitness, "max_rmse_m": args.max_rmse,
                       "max_translation_correction_m": args.max_translation_correction,
                       "max_rotation_correction_rad": args.max_rotation_correction},
    }
    if not accepted:
        if fitness < args.min_fitness:
            audit["reason"] = "low_fitness"
        elif rmse > args.max_rmse:
            audit["reason"] = "high_rmse"
        elif dt > args.max_translation_correction or dr > args.max_rotation_correction:
            audit["reason"] = "excessive_prior_correction"
        elif info is None:
            audit["reason"] = info_diag.get("reason", "degenerate_information")
        return False, audit
    # ICP maps source/from coordinates into target/to coordinates: T_to_from.
    # e_pose_graph's BetweenFactor expects T_from_to = inv(T_to_from).
    T_from_to = np.linalg.inv(T)
    audit["T_to_from_icp"] = T.tolist()
    audit["T_from_to_pgo"] = T_from_to.tolist()
    loop = {
        "from": index_a, "to": index_b, "geometrically_verified": True,
        "T_from_to": T_from_to.tolist(), "fitness": fitness,
        "rotation_information": info["rotation"].tolist(),
        "translation_information": info["translation"].tolist(),
        "information_interpretation": "square_root",
        "verification": audit,
    }
    return True, {"loop": loop, "audit": audit}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--trajectory", required=True)
    p.add_argument("--pcd", required=True)
    p.add_argument("--candidates", required=True,
                   help="JSON list of [from,to] or {'from','to'} pairs")
    p.add_argument("--out-dir", required=True)
    p.add_argument("--window", type=int, default=2)
    p.add_argument("--voxel", type=float, default=0.20)
    p.add_argument("--normal-radius", type=float, default=0.60)
    p.add_argument("--max-correspondence-distance", type=float, default=1.0)
    p.add_argument("--max-iterations", type=int, default=40)
    p.add_argument("--min-fitness", type=float, default=0.35)
    p.add_argument("--max-rmse", type=float, default=0.20)
    p.add_argument("--max-translation-correction", type=float, default=2.0)
    p.add_argument("--max-rotation-correction", type=float, default=0.35)
    args = p.parse_args()
    times, poses = load_tum(args.trajectory)
    xyz, scans = read_source_pcd(args.pcd)
    raw = json.loads(Path(args.candidates).read_text())
    if isinstance(raw, dict):
        raw = raw.get("candidates", [])
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    loops, audits = [], []
    for item in raw:
        a, b = item if isinstance(item, list) else (item["from"], item["to"])
        ok, result = verify_candidate(xyz, scans, poses, int(a), int(b), args)
        if ok:
            loops.append(result["loop"])
            audits.append(result["audit"])
        else:
            audits.append(result)
        print(a, b, "ACCEPT" if ok else "REJECT",
              result.get("reason", "fitness=" + str(result.get("fitness"))), flush=True)
    (out / "loops.json").write_text(json.dumps({"loops": loops}, indent=2) + "\n")
    (out / "verification_audit.json").write_text(json.dumps({
        "schema": "e_loop_verification/v1", "pcd": str(args.pcd),
        "trajectory": str(args.trajectory), "candidate_count": len(raw),
        "accepted": len(loops), "rejected": len(audits) - len(loops),
        "registration_preprocessing": {"voxel_m": args.voxel,
            "not_delivery_pcd_downsampling": True},
        "audits": audits}, indent=2) + "\n")
    print("accepted", len(loops), "rejected", len(audits) - len(loops), "out", out)


if __name__ == "__main__":
    main()
