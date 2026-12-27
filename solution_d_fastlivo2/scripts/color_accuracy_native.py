#!/usr/bin/env python3
"""Native FL2 same-scan VIO-vs-LIO image pose comparison.

Unlike color_accuracy_scan_multiview.py (LioFrame sequence-keyed NPZ), this
reads record_native_scans.py output. Each body cloud is converted to IMU frame;
pre/post scan and image poses can be selected independently.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import color_accuracy as ca
import color_accuracy_scan_multiview as csm
from color_accuracy_scans import load_images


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
    ap.add_argument("--max-image-dt", type=float, default=0.002)
    ap.add_argument("--max-points", type=int, default=3000)
    ap.add_argument("--max-pose-gap", type=float, default=0.05)
    ap.add_argument("--vio-pose-mode", choices=["exact", "interpolate"], default="exact")
    ap.add_argument("--image-model", choices=["raw", "undistorted"], default="raw")
    ap.add_argument("--image-cache", type=Path)
    ap.add_argument("--legacy-body-is-imu", action="store_true",
                    help="Allow legacy index without extrinsic_il only when its NPZ was "
                         "verified to contain IMU-frame points; otherwise fail closed")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    cam = ca.parse_calibration(args.calib, 0.5)
    T_lc = ca.load_tic(args.fast_calib)
    poses = {name: ca.PoseSeries.from_tum(args.run / f"{name}.tum")
             for name in ("lio", "vio")}
    entries = [json.loads(x) for x in
               (args.run / "native_scans/frames.jsonl").read_text().splitlines() if x.strip()]
    if args.image_cache and args.image_cache.is_file():
        data = np.load(args.image_cache)
        cached_images = data["images"]  # decompress once, not per image
        cached_stamps = data["stamps"]
        keep = (cached_stamps >= args.start_time) & (cached_stamps <= args.end_time)
        images = [(float(cached_stamps[i]), i, cached_images[i])
                  for i in np.flatnonzero(keep)]
    else:
        images = load_images(args.bag, "/left_camera/image", args.start_time,
                             args.end_time, args.image_step, 10000, cam, args.image_model)
    records = {"lio": [], "vio": []}
    pair_rows = []
    result = {"inputs": vars(args), "scans": len(entries), "images": len(images)}
    selected_scans = 0
    if args.image_cache and args.image_cache.is_file():
        cached = np.load(args.image_cache)
        if "image_model" in cached.files and \
                str(cached["image_model"].item()) != args.image_model:
            raise ValueError("image-cache model does not match --image-model")
    for entry in entries:
        t = entry["pose_time"]
        nearby = [im for im in images if abs(im[0] + args.image_offset - t) <= args.max_image_dt]
        if not nearby and args.max_image_dt > 0.05:
            # Multi-view mode: use all cached images in the global time window.
            nearby = images
        if not nearby:
            continue
        body_path = args.run / "native_scans" / entry["file"]
        if not body_path.is_file():
            print(f"skip missing scan file: {body_path.name}", flush=True)
            continue
        with np.load(body_path) as scan_data:
            body = scan_data["body"]
        if len(body) > args.max_points:
            take = np.random.default_rng(17).choice(len(body), args.max_points, replace=False)
            body = body[take]
        try:
            R_wi, p_wi = poses["lio"].pose(t, "interpolate", args.max_pose_gap)
        except TimeoutError:
            continue
        if entry.get("has_extrinsic_il"):
            T_il = np.asarray(entry["extrinsic_il"], dtype=np.float64).reshape(4, 4)
        elif args.legacy_body_is_imu:
            # Explicit opt-in for old recordings after a separate coordinate audit.
            T_il = np.eye(4)
        else:
            raise ValueError(
                f"{body_path}: legacy native index lacks extrinsic_il/point_frame; "
                "refusing to guess whether body is LiDAR or IMU. Re-record or "
                "supply --legacy-body-is-imu only after verification.")
        T_ic = ca.apply_tic_il(T_lc, T_il)
        Pw = (R_wi @ body.T).T + p_wi
        selected_scans += 1
        for raw_stamp, image_index, image in nearby:
            image_t = raw_stamp + args.image_offset
            pair = {}
            for name, series in poses.items():
                try:
                    if name == "vio" and args.vio_pose_mode == "exact":
                        j = int(np.argmin(abs(series.stamps - image_t)))
                        if abs(series.stamps[j] - image_t) > 0.002:
                            raise TimeoutError("no exact VIO image pose")
                        R_cam, t_cam = series.rot[j], series.xyz[j]
                    else:
                        # LIO image pose may be interpolated between 10 Hz
                        # updates; max_pose_gap applies to that bracket.
                        R_cam, t_cam = series.pose(image_t, "interpolate", 3.0)
                except TimeoutError:
                    continue
                proj = ca.project_world(Pw, R_cam, t_cam, T_ic, cam["K"], cam["dist"],
                                        cam["width"], cam["height"], args.image_model)
                visible = ca.visible_surface(proj["Pc"], proj["uv"], proj["in_image"],
                                             cam["width"], cam["height"], 0.10)
                idx = np.flatnonzero(visible)
                if not len(idx):
                    continue
                rgb = ca.sample_bgr(image, proj["uv"][idx])
                uv = proj["uv"][idx]
                records[name].append({
                    "scan": np.full(len(idx), entry["sequence"], np.int64),
                    # idx is relative to the sampled body array. Use its stable
                    # sampled position, not the original cloud index.
                    "point": idx.astype(np.int64),
                    "image": np.full(len(idx), image_index, np.int32),
                    "rgb": rgb.astype(np.float32), "uv": uv.astype(np.float32)})
                pair[name] = (idx, uv, rgb)
            if "lio" in pair and "vio" in pair:
                ia = pair["lio"][0]
                ib = pair["vio"][0]
                common, ka, kb = np.intersect1d(ia, ib, return_indices=True)
                if len(common):
                    duv = np.linalg.norm(pair["lio"][1][ka] - pair["vio"][1][kb], axis=1)
                    pair_rows.append({"sequence": entry["sequence"],
                                      "image_index": image_index,
                                      "common_points": len(common),
                                      "uv_delta_median": float(np.median(duv)),
                                      "uv_delta_p95": float(np.percentile(duv, 95))})
    result["paired_uv"] = pair_rows
    result["selected_scans"] = selected_scans
    print(f"selected_scans={selected_scans} pair_rows={len(pair_rows)}", flush=True)
    for name, chunks in records.items():
        if not chunks:
            result[name] = {"status": "no_observations"}
            continue
        keys = np.concatenate([np.column_stack([c["scan"], c["point"], c["image"]])
                               for c in chunks]).astype(np.int64)
        rgb = np.concatenate([c["rgb"] for c in chunks]).reshape(-1, 3)
        uv = np.concatenate([c["uv"] for c in chunks])
        stats = csm.consistency(keys, rgb)
        stats["uv_median"] = float(np.median(uv))
        result[name] = stats
        np.savez_compressed(args.out.with_suffix(f".{name}.npz"), keys=keys, rgb=rgb, uv=uv)
    if all(name in records for name in ("lio", "vio")) and \
            args.out.with_suffix(".lio.npz").is_file() and args.out.with_suffix(".vio.npz").is_file():
        a = np.load(args.out.with_suffix(".lio.npz"))
        b = np.load(args.out.with_suffix(".vio.npz"))
        # Same scan/point/image keys; preserve A order through a dictionary.
        ka = a["keys"]
        kb = b["keys"]
        pos = {tuple(map(int, k)): i for i, k in enumerate(kb)}
        ia, ib = [], []
        for i, k in enumerate(ka):
            j = pos.get(tuple(map(int, k)))
            if j is not None:
                ia.append(i); ib.append(j)
        if ia:
            ia, ib = np.asarray(ia), np.asarray(ib)
            ref = {"raw": csm.reference_means(ka[ia], a["rgb"][ia])}
            result["paired"] = {
                "common_observations": int(len(ia)),
                "uv_delta_px_median": float(np.median(np.linalg.norm(a["uv"][ia]-b["uv"][ib], axis=1))),
                "lio": csm.consistency(ka[ia], a["rgb"][ia], ref),
                "vio": csm.consistency(ka[ia], b["rgb"][ib], ref),
                "by_scan": csm.paired_sequence_stats(
                    ka[ia], a["rgb"][ia], kb[ib], b["rgb"][ib], ref, ref),
            }
    args.out.write_text(json.dumps(result, indent=2, default=str))
    print(json.dumps({k: v for k, v in result.items() if k != "inputs"},
                     indent=2, default=str))


if __name__ == "__main__":
    main()
