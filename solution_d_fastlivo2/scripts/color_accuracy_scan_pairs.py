#!/usr/bin/env python3
"""Pairwise pre/post projection metrics for the same recorded LioPoints.

For each LIO scan, its own deskewed points are projected into nearby raw images.
No cross-scan z-buffer is used: this measures camera-pose/projection error of
the current scan, not occlusion by all historical map points. Colors from
different scans can later be aggregated by world voxel.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import color_accuracy as ca
from color_accuracy_scans import load_images, load_scans, scan_camera_transform


def nearest_image(images, stamp):
    if not images:
        return None
    return min(images, key=lambda im: abs(im[0] - stamp))


def evaluate(run: Path, trajectory: str, poses: ca.PoseSeries,
             image_poses: ca.PoseSeries, images, T_lc, cam,
             offset: float, max_image_dt: float, max_gap: float,
             max_points_per_scan: int, image_model: str):
    rows = []
    all_colors = []
    for scan in load_scans(run):
        entry = scan["entry"]
        scan_t = entry["pose_time"]
        try:
            R_wi, t_wi = poses.pose(scan_t, "interpolate", max_gap)
        except TimeoutError:
            continue
        # World points use the selected scan pose. Image projection uses the
        # selected image-time pose at the nearest raw image to the scan cut.
        for raw_stamp, image_index, image in images:
            image_t = raw_stamp + offset
            if abs(image_t - scan_t) > max_image_dt:
                continue
            try:
                R_cam, t_cam = image_poses.pose(image_t, "interpolate", max_gap)
            except TimeoutError:
                continue
            p_i = scan["p_i"]
            if len(p_i) > max_points_per_scan:
                take = np.random.default_rng(17).choice(
                    len(p_i), max_points_per_scan, replace=False)
                p_i = p_i[take]
            Pw = (R_wi @ p_i.T).T + t_wi
            T_ic = scan_camera_transform(entry, T_lc)
            proj = ca.project_world(Pw, R_cam, t_cam, T_ic, cam["K"], cam["dist"],
                                    cam["width"], cam["height"], image_model)
            valid = proj["in_image"] & (proj["Pc"][:, 2] > 0.3)
            if not valid.any():
                continue
            idx = np.flatnonzero(valid)
            colors = ca.sample_bgr(image, proj["uv"][idx])
            gray = colors @ np.array([0.114, 0.587, 0.299])
            rows.append({
                "sequence": entry["sequence"], "scan_time": scan_t,
                "image_raw_stamp": raw_stamp, "image_time": image_t,
                "image_index": image_index, "image_dt_ms": 1000*(image_t-scan_t),
                "points": int(len(p_i)), "projected": int(valid.sum()),
                "lum_mean": float(gray.mean()),
            })
            all_colors.append(colors)
    return {"rows": rows, "colors": np.concatenate(all_colors) if all_colors else np.empty((0, 3))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--calib", type=Path, required=True)
    ap.add_argument("--fast-calib", type=Path, required=True)
    ap.add_argument("--start-time", type=float, required=True)
    ap.add_argument("--end-time", type=float, required=True)
    ap.add_argument("--image-offset", type=float, default=0.1)
    ap.add_argument("--image-step", type=int, default=1)
    ap.add_argument("--max-images", type=int, default=1000)
    ap.add_argument("--max-image-dt", type=float, default=0.12)
    ap.add_argument("--max-pose-gap", type=float, default=3.0)
    ap.add_argument("--max-points-per-scan", type=int, default=12000)
    ap.add_argument("--image-model", choices=["raw", "undistorted"], default="raw")
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    cam = ca.parse_calibration(args.calib, args.scale)
    T_lc = ca.load_tic(args.fast_calib)
    images = load_images(args.bag, "/left_camera/image", args.start_time,
                         args.end_time, args.image_step, args.max_images,
                         cam, args.image_model)
    results = {}
    for name in ("pre", "post"):
        scan_poses = ca.PoseSeries.from_tum(args.run / f"{name}_visual.tum")
        image_poses = scan_poses
        result = evaluate(args.run, name, scan_poses, image_poses, images,
                          T_lc, cam, args.image_offset, args.max_image_dt,
                          args.max_pose_gap, args.max_points_per_scan,
                          args.image_model)
        colors = result.pop("colors")
        rows = result["rows"]
        summary = {
            "scan_image_pairs": len(rows),
            "projected_points": int(sum(r["projected"] for r in rows)),
            "mean_projected_per_pair": float(np.mean([r["projected"] for r in rows])) if rows else 0,
            "image_dt_median_ms": float(np.median([r["image_dt_ms"] for r in rows])) if rows else None,
            "color_bgr_median": np.median(colors, axis=0).tolist() if len(colors) else None,
        }
        results[name] = {"summary": summary, "pairs": rows}
    # Pair only exact sequence/image matches. Compare projection coordinates,
    # not just color means, in the next revision if point subsets differ.
    pre_map = {(r["sequence"], r["image_index"]): r for r in results["pre"]["pairs"]}
    post_map = {(r["sequence"], r["image_index"]): r for r in results["post"]["pairs"]}
    common = sorted(set(pre_map) & set(post_map))
    deltas = [post_map[k]["projected"] - pre_map[k]["projected"] for k in common]
    results["paired"] = {
        "common_pairs": len(common),
        "projected_count_delta_median": float(np.median(deltas)) if deltas else None,
        "note": "Projection-count change is only a coverage diagnostic; it is not color accuracy.",
    }
    results["inputs"] = vars(args)
    args.out.write_text(json.dumps(results, indent=2, default=str))
    print(json.dumps({"pre": results["pre"]["summary"],
                      "post": results["post"]["summary"],
                      "paired": results["paired"]}, indent=2))


if __name__ == "__main__":
    main()
