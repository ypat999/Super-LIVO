#!/usr/bin/env python3
"""Recolor identical recorded scans with selectable image-time pose sources.

World geometry for every scan is fixed to its LIO scan pose. Only the camera
pose used for projection changes. Both variants share one valid-point mask,
XYZ array and point order. Cross-scan duplicates are retained; no voxel grid,
spatial deduplication, temporal color fusion or recoloring of the input PCD is
performed. The output is a common-observation diagnostic cloud, not the full
online accumulated map and not an accuracy/ATE result.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np

import color_accuracy as ca


def write_binary_xyzrgb(path: Path, xyz: np.ndarray, rgb: np.ndarray) -> None:
    n = len(xyz)
    if rgb.shape != (n, 3) or xyz.shape != (n, 3):
        raise ValueError("XYZ/RGB shape mismatch")
    packed = (rgb[:, 0].astype(np.uint32) << 16) | \
             (rgb[:, 1].astype(np.uint32) << 8) | \
             rgb[:, 2].astype(np.uint32)
    dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    data = np.empty(n, dtype=dtype)
    data["x"] = xyz[:, 0]
    data["y"] = xyz[:, 1]
    data["z"] = xyz[:, 2]
    data["rgb"] = packed
    header = (
        "# .PCD v0.7 - paired scan-pose recoloring (no voxel/dedup)\n"
        "VERSION 0.7\n"
        "FIELDS x y z rgb\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F U\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {n}\nHEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\nDATA binary\n"
    ).encode("ascii")
    with path.open("wb") as f:
        f.write(header)
        f.write(data.tobytes())


def read_image_stamps(bag: Path, topic: str) -> list[float]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    stamps = []
    while reader.has_next():
        name, raw, _ = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(raw, Image)
        stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
    return sorted(stamps)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture", type=Path, required=True,
                    help="runner directory containing lio_points/ and TUM files")
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--calib", type=Path, required=True,
                    help="YAML containing full-resolution camera K/D")
    ap.add_argument("--extrinsic-calib", type=Path, default=None,
                    help="optional YAML containing Rcl/Pcl when --calib is camera-only")
    ap.add_argument("--tum-lio", default="post.sorted_dedup.tum")
    ap.add_argument("--tum-vio", default="vio.sorted_dedup.tum",
                    help="secondary image pose TUM (may be VIO or native LIO)")
    ap.add_argument("--secondary-label", default="vio",
                    help="label for --tum-vio in PCD filenames and metrics")
    ap.add_argument("--tum-native-vio", default=None,
                    help="optional additional IMU-origin VIO TUM; all variants "
                         "then share one three-way common-observation mask")
    ap.add_argument("--image-topic", default="/left_camera/image")
    ap.add_argument("--image-offset", type=float, default=0.1)
    ap.add_argument("--max-image-dt", type=float, default=0.03)
    ap.add_argument("--max-pose-gap", type=float, default=0.5)
    ap.add_argument("--occlusion-tol", type=float, default=0.10,
                    help="per-scan z-buffer depth tolerance in metres; "
                         "both variants must pass the common visible mask")
    ap.add_argument("--image-model", choices=["undistorted", "raw"],
                    default="undistorted",
                    help="undistorted rectifies once with K/D and projects with K; "
                         "raw samples original images using distorted projection")
    ap.add_argument("--limit-frames", type=int, default=0,
                    help="diagnostic only; zero means all recorded frames")
    ap.add_argument("--metrics-only", action="store_true",
                    help="compute paired UV/RGB metrics and JSON without writing PCDs")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if args.out.exists():
        raise SystemExit(f"refuse existing output: {args.out}")
    args.out.mkdir(parents=True)

    entries = [json.loads(line) for line in
               (args.capture / "lio_points/frames.jsonl").read_text().splitlines()
               if line.strip()]
    entries.sort(key=lambda e: float(e["image_cut_time"]))
    if args.limit_frames:
        entries = entries[:args.limit_frames]
    if not entries:
        raise ValueError("no recorded frames")
    for tum_name in (args.tum_lio, args.tum_vio):
        meta_path = args.capture / (Path(tum_name).stem.replace('.sorted_dedup', '') + '.metadata.json')
        if meta_path.is_file():
            child = json.loads(meta_path.read_text()).get('child_frame_id')
            if child not in (None, 'imu', 'aft_mapped', 'aft_mapped_to_init'):
                raise ValueError(f"{tum_name} child={child!r}; expected IMU-origin TUM")
    lio = ca.PoseSeries.from_tum(args.capture / args.tum_lio)
    vio = ca.PoseSeries.from_tum(args.capture / args.tum_vio)
    native_vio = ca.PoseSeries.from_tum(Path(args.tum_native_vio)) \
        if args.tum_native_vio else None
    cam = ca.parse_calibration(args.calib, 1.0)
    if (cam["width"], cam["height"]) != (1280, 1024):
        raise ValueError(f"unexpected calibration size {cam['width']}x{cam['height']}")
    T_lc = ca.load_tic(args.extrinsic_calib or args.calib)

    raw_stamps = read_image_stamps(args.bag, args.image_topic)
    if not raw_stamps:
        raise ValueError("no bag image stamps")
    # Assign each recorded scan to its nearest raw image. Multiple scans may
    # share an image only if the source scheduling actually did so; retain the
    # list rather than assuming a unique sequence/image mapping.
    by_raw_stamp: dict[float, list[dict]] = {}
    assignments = []
    for entry in entries:
        image_t = float(entry["image_cut_time"])
        target = image_t - args.image_offset
        j = int(np.searchsorted(raw_stamps, target))
        candidates = [k for k in (j - 1, j) if 0 <= k < len(raw_stamps)]
        if not candidates:
            continue
        k = min(candidates, key=lambda i: abs(raw_stamps[i] - target))
        dt = abs(raw_stamps[k] + args.image_offset - image_t)
        row = {"sequence": entry["sequence"], "raw_stamp": raw_stamps[k],
               "image_dt_s": dt, "accepted_image": dt <= args.max_image_dt}
        assignments.append(row)
        if dt <= args.max_image_dt:
            by_raw_stamp.setdefault(raw_stamps[k], []).append(entry)

    K, D = cam["K"], cam["dist"]
    map1 = map2 = None
    if args.image_model == "undistorted" and np.any(D != 0):
        map1, map2 = cv2.initUndistortRectifyMap(
            K, D, None, K, (cam["width"], cam["height"]), cv2.CV_32FC1)

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    wanted = set(by_raw_stamp)
    xyz_chunks = []
    lio_rgb_chunks = []
    vio_rgb_chunks = []
    native_rgb_chunks = []
    scan_rows = []
    total_input = 0
    skipped = {"no_image": 0, "missing_npz": 0, "lio_pose": 0,
               "vio_pose": 0, "native_vio_pose": 0, "empty_body": 0}
    duv_all = []
    duv_native_all = []

    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic != args.image_topic:
            continue
        msg = deserialize_message(raw, Image)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp not in wanted:
            continue
        if msg.encoding not in ("bgr8", "rgb8"):
            raise ValueError(f"unsupported image encoding {msg.encoding}")
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            image = np.ascontiguousarray(image[:, :, ::-1])
        else:
            image = np.ascontiguousarray(image)
        if map1 is not None:
            image = cv2.remap(image, map1, map2, cv2.INTER_LINEAR)

        for entry in by_raw_stamp[stamp]:
            seq = entry["sequence"]
            path = args.capture / "lio_points/points" / f"{seq:08d}.npz"
            if not path.is_file():
                skipped["missing_npz"] += 1
                continue
            with np.load(path) as data:
                if "body_cloud" not in data.files:
                    raise ValueError(f"{path} lacks body_cloud; re-record with current recorder")
                body = data["body_cloud"].astype(np.float64)
            if not len(body):
                skipped["empty_body"] += 1
                continue
            t_geom = float(entry["pose_time"])
            t_img = float(entry["image_cut_time"])
            try:
                R_wl, p_wl = lio.pose(t_geom, "interpolate", args.max_pose_gap)
                R_lc_img, p_lc_img = lio.pose(t_img, "interpolate", args.max_pose_gap)
            except TimeoutError:
                skipped["lio_pose"] += 1
                continue
            try:
                R_wv, p_wv = vio.pose(t_img, "interpolate", args.max_pose_gap)
            except TimeoutError:
                skipped["vio_pose"] += 1
                continue
            R_wn = p_wn = None
            if native_vio is not None:
                try:
                    R_wn, p_wn = native_vio.pose(t_img, "interpolate", args.max_pose_gap)
                except TimeoutError:
                    skipped["native_vio_pose"] += 1
                    continue
            total_input += len(body)
            T_il = np.asarray(entry["extrinsic_il"], dtype=np.float64).reshape(4, 4) \
                if entry.get("has_extrinsic_il") else np.eye(4)
            T_ic = ca.apply_tic_il(T_lc, T_il)
            p_i = (T_il[:3, :3] @ body.T).T + T_il[:3, 3]
            Pw = (R_wl @ p_i.T).T + p_wl
            proj_l = ca.project_world(Pw, R_lc_img, p_lc_img, T_ic, K, D,
                                      cam["width"], cam["height"], args.image_model)
            proj_v = ca.project_world(Pw, R_wv, p_wv, T_ic, K, D,
                                      cam["width"], cam["height"], args.image_model)
            visible_l = ca.visible_surface(
                proj_l["Pc"], proj_l["uv"], proj_l["in_image"],
                cam["width"], cam["height"], args.occlusion_tol)
            visible_v = ca.visible_surface(
                proj_v["Pc"], proj_v["uv"], proj_v["in_image"],
                cam["width"], cam["height"], args.occlusion_tol)
            valid = proj_l["in_image"] & proj_v["in_image"] & visible_l & visible_v
            proj_n = None
            duv_native = None
            valid_duv_native = np.empty(0)
            if native_vio is not None:
                proj_n = ca.project_world(Pw, R_wn, p_wn, T_ic, K, D,
                                          cam["width"], cam["height"], args.image_model)
                visible_n = ca.visible_surface(
                    proj_n["Pc"], proj_n["uv"], proj_n["in_image"],
                    cam["width"], cam["height"], args.occlusion_tol)
                valid &= proj_n["in_image"] & visible_n
                duv_native = np.linalg.norm(proj_l["uv"] - proj_n["uv"], axis=1)
            count = int(valid.sum())
            duv = np.linalg.norm(proj_l["uv"] - proj_v["uv"], axis=1)
            valid_duv = duv[valid & np.isfinite(duv)]
            if duv_native is not None:
                valid_duv_native = duv_native[valid & np.isfinite(duv_native)]
            row = {"sequence": seq, "pose_time": t_geom, "image_time": t_img,
                   "body_points": int(len(body)), "common_points": count,
                   "duv_px_median": float(np.median(valid_duv)) if len(valid_duv) else None,
                   "duv_px_p90": float(np.percentile(valid_duv, 90)) if len(valid_duv) else None,
                   "duv_px_max": float(valid_duv.max()) if len(valid_duv) else None,
                   "duv_native_px_median": float(np.median(valid_duv_native)) if len(valid_duv_native) else None,
                   "duv_native_px_p90": float(np.percentile(valid_duv_native, 90)) if len(valid_duv_native) else None}
            scan_rows.append(row)
            if not count:
                continue
            idx = np.flatnonzero(valid)
            rgb_l = ca.sample_bgr(image, proj_l["uv"][idx])
            rgb_v = ca.sample_bgr(image, proj_v["uv"][idx])
            rgb_n = ca.sample_bgr(image, proj_n["uv"][idx]) if proj_n is not None else None
            xyz_chunks.append(Pw[idx].astype(np.float32))
            lio_rgb_chunks.append(rgb_l[:, ::-1].astype(np.uint8))
            vio_rgb_chunks.append(rgb_v[:, ::-1].astype(np.uint8))
            if rgb_n is not None:
                native_rgb_chunks.append(rgb_n[:, ::-1].astype(np.uint8))
            duv_all.append(valid_duv)
            if len(valid_duv_native):
                duv_native_all.append(valid_duv_native)

    if not xyz_chunks:
        raise RuntimeError(f"no common observations: skipped={skipped}")
    xyz = np.concatenate(xyz_chunks, axis=0)
    rgb_l = np.concatenate(lio_rgb_chunks, axis=0)
    rgb_v = np.concatenate(vio_rgb_chunks, axis=0)
    duv = np.concatenate(duv_all)
    # Confirm the shared world array is finite and both outputs use exactly the
    # same coordinates and order before writing either file.
    if not np.isfinite(xyz).all():
        raise ValueError("non-finite common XYZ")
    paths = {
        "lio": args.out / "same_scans_lio_image_pose.pcd",
        "vio": args.out / f"same_scans_{args.secondary_label}_image_pose.pcd",
    }
    rgb_native = np.concatenate(native_rgb_chunks, axis=0) if native_rgb_chunks else None
    if native_vio is not None and rgb_native is None:
        raise RuntimeError("native VIO was requested but produced no RGB chunks")
    if rgb_native is not None:
        paths["native_vio"] = args.out / "same_scans_native_vio_image_pose.pcd"
    if not args.metrics_only:
        write_binary_xyzrgb(paths["lio"], xyz, rgb_l)
        write_binary_xyzrgb(paths["vio"], xyz, rgb_v)
        if rgb_native is not None:
            write_binary_xyzrgb(paths["native_vio"], xyz, rgb_native)
        # Validate every payload and compare float32 XYZ arrays vectorized.
        xyz_equal = True
        for source, path in paths.items():
            check_xyz, check_rgb, meta = ca.read_pcd(path)
            if len(check_xyz) != len(xyz) or not np.array_equal(check_xyz, xyz.astype(np.float32)):
                raise ValueError(f"{source}: XYZ readback mismatch")
            if not np.any(check_rgb != 0):
                raise ValueError(f"{source}: all RGB black")
            other_xyz, _, _ = ca.read_pcd(path)
            xyz_equal = xyz_equal and np.array_equal(
                other_xyz.astype(np.float32), xyz.astype(np.float32))
    else:
        xyz_equal = True

    def quant(values):
        q = np.percentile(values, [0, 50, 90, 95, 99, 100])
        return {"mean": float(np.mean(values)), "p00": float(q[0]),
                "p50": float(q[1]), "p90": float(q[2]), "p95": float(q[3]),
                "p99": float(q[4]), "max": float(q[5])}

    report = {
        "schema": "paired-scan-pose-recolor-v1",
        "semantics": "Full recorded sequence, but only common points projected "
                     "inside the image under both LIO and VIO poses. World XYZ "
                     "is fixed to each scan's LIO pose; only image projection "
                     "pose changes. Cross-scan duplicates retained; no voxel, "
                     "spatial dedup, smoothing or temporal/color fusion. This "
                     "is a common-observation diagnostic PCD, not full online "
                     "map coverage and not ATE.",
        "capture": str(args.capture),
        "bag": str(args.bag),
        "calib": str(args.calib),
        "image_model": args.image_model,
        "image_offset_s": args.image_offset,
        "max_image_dt_s": args.max_image_dt,
        "max_pose_gap_s": args.max_pose_gap,
        "tum_lio": str(args.capture / args.tum_lio),
        "tum_vio": str(args.capture / args.tum_vio),
        "frames_total": len(entries),
        "frames_with_common_points": len(scan_rows),
        "body_points_in_processed_pose_valid_scans": int(total_input),
        "common_points": int(len(xyz)),
        "common_fraction_of_processed_scan_points": float(len(xyz) / total_input) if total_input else None,
        "skipped": skipped,
        "image_assignments": {
            "total": len(assignments),
            "accepted": sum(bool(r["accepted_image"]) for r in assignments),
            "image_dt_ms_p50": float(np.median([r["image_dt_s"] for r in assignments]) * 1000) if assignments else None,
            "image_dt_ms_p90": float(np.percentile([r["image_dt_s"] for r in assignments], 90) * 1000) if assignments else None,
        },
        "projection_uv_delta_lio_minus_vio_px": quant(duv),
        **({"projection_uv_delta_lio_minus_native_vio_px": quant(np.concatenate(duv_native_all))}
           if duv_native_all else {}),
        "xyz_payload_identical_between_variants": bool(xyz_equal),
        "nonblack_rgb_fraction": {
            "lio": float(np.any(rgb_l != 0, axis=1).mean()),
            "vio": float(np.any(rgb_v != 0, axis=1).mean()),
            **({"native_vio": float(np.any(rgb_native != 0, axis=1).mean())}
               if rgb_native is not None else {})},
        "rgb_mean_abs_difference_lio_vs_vio_0_255": float(
            np.abs(rgb_l.astype(np.float32) - rgb_v.astype(np.float32)).mean()),
        "rgb_exact_equal_fraction": float(np.all(rgb_l == rgb_v, axis=1).mean()),
        **({"rgb_mean_abs_difference_lio_vs_native_vio_0_255": float(
                np.abs(rgb_l.astype(np.float32) - rgb_native.astype(np.float32)).mean()),
            "rgb_mean_abs_difference_dvio_vs_native_vio_0_255": float(
                np.abs(rgb_v.astype(np.float32) - rgb_native.astype(np.float32)).mean())}
           if rgb_native is not None else {}),
        "pcds": {} if args.metrics_only else {k: str(v) for k, v in paths.items()},
        "metrics_only": bool(args.metrics_only),
        "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    }
    (args.out / "metrics.json").write_text(json.dumps(report, indent=2))
    with (args.out / "scan_metrics.jsonl").open("w") as f:
        for row in scan_rows:
            f.write(json.dumps(row) + "\n")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
