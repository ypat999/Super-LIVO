#!/usr/bin/env python3
"""Evaluate recorded FL2 LioPoint scans against raw bag images.

Each point retains its scan-frame association. World coordinates are rebuilt
with the selected scan trajectory (pre/post), never with the image-time pose.
The image-time trajectory is used only for projection, matching FL2's design:
a deskewed LiDAR point has a scan pose while the camera frame has its own time.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import color_accuracy as ca


def load_scans(root: Path, max_scan_gap: float = 0.15):
    entries = [json.loads(line) for line in
               (root / "lio_points/frames.jsonl").read_text().splitlines() if line.strip()]
    entries.sort(key=lambda e: e["pose_time"])
    scans = []
    for entry in entries:
        path = root / "lio_points" / "points" / Path(entry["file"]).name
        data = np.load(path)
        body = data["body"].astype(np.float64)
        if not len(body):
            continue
        T_il = np.asarray(entry["extrinsic_il"], dtype=float).reshape(4, 4) \
            if entry.get("has_extrinsic_il") else np.eye(4)
        p_i = (T_il[:3, :3] @ body.T).T + T_il[:3, 3]
        scans.append({"entry": entry, "body": body, "p_i": p_i})
    return scans


def scan_camera_transform(entry: dict, T_lc: np.ndarray) -> np.ndarray:
    """Return T_ic for IMU-frame body points of this scan.

    load_scans() applies entry.extrinsic_il to LiDAR points; the projection
    chain must therefore use the same T_il, not identity.
    """
    if entry.get("has_extrinsic_il"):
        T_il = np.asarray(entry["extrinsic_il"], dtype=np.float64).reshape(4, 4)
    else:
        T_il = np.eye(4)
    return ca.apply_tic_il(T_lc, T_il)


def build_world_points(scans, scan_poses: ca.PoseSeries, mode: str,
                      max_scan_gap: float):
    all_pw, patch_xy, scan_ids = [], [], []
    for scan_id, scan in enumerate(scans):
        t = scan["entry"]["pose_time"]
        R, p = scan_poses.pose(t, mode, max_scan_gap)
        Pw = (R @ scan["p_i"].T).T + p
        all_pw.append(Pw)
        patch_xy.append(Pw[:, :2])
        scan_ids.append(np.full(len(Pw), scan_id, np.int32))
    return (np.concatenate(all_pw, axis=0), np.concatenate(patch_xy, axis=0),
            np.concatenate(scan_ids, axis=0))


def load_images(bag: Path, topic: str, start: float, end: float,
                stride: int, max_images: int, cam: dict, image_model: str):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    images = []
    seen = 0
    while reader.has_next() and len(images) < max_images:
        topic_name, data, _ = reader.read_next()
        if topic_name != topic:
            continue
        msg = deserialize_message(data, Image)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp < start:
            continue
        if stamp > end:
            break
        if seen % stride:
            seen += 1
            continue
        seen += 1
        if msg.encoding in ("bgr8", "rgb8"):
            image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            if msg.encoding == "rgb8":
                image = image[:, :, ::-1]
            image = np.ascontiguousarray(image)
        elif msg.encoding == "mono8":
            gray = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
            image = ca.cv2.cvtColor(gray, ca.cv2.COLOR_GRAY2BGR)
        else:
            raise ValueError(f"unsupported image encoding {msg.encoding}")
        if image_model == "undistorted" and np.any(cam["dist"] != 0):
            image = ca.cv2.undistort(image, cam["K"], cam["dist"], None, cam["K"])
        if image.shape[1] != cam["width"] or image.shape[0] != cam["height"]:
            image = ca.cv2.resize(image, (cam["width"], cam["height"]),
                                  interpolation=ca.cv2.INTER_AREA)
        images.append((stamp, len(images), image.copy()))
    return images


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--trajectory", choices=["pre", "post"], default="post")
    ap.add_argument("--image-trajectory", choices=["pre", "post"], default="post")
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--calib", type=Path, required=True)
    ap.add_argument("--fast-calib", type=Path, required=True)
    ap.add_argument("--start-time", type=float, required=True)
    ap.add_argument("--end-time", type=float, required=True)
    ap.add_argument("--image-offset", type=float, default=0.1)
    ap.add_argument("--image-step", type=int, default=10)
    ap.add_argument("--max-images", type=int, default=30)
    ap.add_argument("--pose-mode", default="interpolate")
    ap.add_argument("--image-model", choices=["raw", "undistorted"], default="raw")
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--max-points", type=int, default=600000)
    ap.add_argument("--occlusion-tol", type=float, default=0.08)
    ap.add_argument("--max-pose-gap", type=float, default=3.0)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()

    scans = load_scans(args.run)
    scan_tum = args.run / f"{args.trajectory}_visual.tum"
    image_tum = args.run / f"{args.image_trajectory}_visual.tum"
    scan_poses = ca.PoseSeries.from_tum(scan_tum)
    image_poses = ca.PoseSeries.from_tum(image_tum)
    Pw, patch_xy, scan_ids = build_world_points(scans, scan_poses, args.pose_mode,
                                                args.max_pose_gap)
    cam = ca.parse_calibration(args.calib, args.scale)
    T_lc = ca.load_tic(args.fast_calib)
    if not scans:
        raise ValueError("no valid scans")
    T_ic = scan_camera_transform(scans[0]["entry"], T_lc)
    for scan in scans[1:]:
        T_ic_other = scan_camera_transform(scan["entry"], T_lc)
        if not np.allclose(T_ic, T_ic_other, atol=1e-9):
            raise ValueError("mixed per-scan T_il requires scan-local projection")
    images = load_images(args.bag, "/left_camera/image", args.start_time,
                         args.end_time, args.image_step, args.max_images,
                         cam, args.image_model)
    result = ca.evaluate_points(Pw, images, image_poses, T_ic, cam,
                               args.image_offset, args.pose_mode,
                               args.occlusion_tol, args.max_points,
                               image_model=args.image_model,
                               point_patch_xy=patch_xy,
                               pose_max_gap=args.max_pose_gap)
    result["inputs"] = {
        "run": str(args.run), "trajectory": args.trajectory,
        "image_trajectory": args.image_trajectory,
        "scan_count": len(scans), "scan_points": int(len(Pw)),
        "image_count": len(images), "image_step": args.image_step,
        "start_time": args.start_time, "end_time": args.end_time,
        "image_offset": args.image_offset, "image_model": args.image_model,
        "occlusion_tol": args.occlusion_tol, "max_points": args.max_points,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2))
    if result.get("patches"):
        with (args.out.parent / f"patch_metrics_{args.trajectory}_{args.image_trajectory}.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(result["patches"][0]))
            writer.writeheader(); writer.writerows(result["patches"])
    print(json.dumps(result.get("summary"), indent=2))
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
