#!/usr/bin/env python3
"""Same-scan multi-image photometric consistency for pre/post FL2 poses.

Within one LioFrame, local point indices are stable across camera views. There
is no cross-scan z-buffer. Pre and post are evaluated on the exact same
(sequence, local point, image) keys, avoiding different-sample selection bias.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import color_accuracy as ca
from color_accuracy_scans import load_images, load_scans, scan_camera_transform


def variant_observations(run, name, images, T_ic, cam, offset,
                         max_image_dt, max_pose_gap, max_points, image_model,
                         occlusion_tol, image_pose_name=None,
                         required_image_brackets=None,
                         collected_brackets=None, image_pose_mode="interpolate",
                         lio_cut_times=None, pose_time_offset=0.0, T_lc=None):
    poses = ca.PoseSeries.from_tum(run / f"{name}_visual.tum")
    image_poses = poses
    if image_pose_name:
        image_pose_path = run / (image_pose_name if image_pose_name.endswith(".tum")
                                 else f"{image_pose_name}.tum")
        image_poses = ca.PoseSeries.from_tum(image_pose_path)
        if image_pose_name == "imu_propagate":
            # IMU odom is high-rate and uses newest_imu.header.stamp.
            pass
    records = []
    for scan in load_scans(run):
        seq = int(scan["entry"]["sequence"])
        scan_t = scan["entry"]["pose_time"]
        try:
            R_wi, t_wi = poses.pose(scan_t, "interpolate", max_pose_gap)
        except TimeoutError:
            continue
        # Load/sample once per variant is still deterministic only if the
        # original point indices are preserved. Use a fixed index set and do
        # not mutate scan["p_i"]; both variants iterate the same NPZ order.
        p_i = scan["p_i"]
        selection_dir = run / "evaluation"
        selection_dir.mkdir(exist_ok=True)
        selection_path = selection_dir / f"point_selection_{seq}.npy"
        if selection_path.is_file():
            original_index = np.load(selection_path)
            if len(original_index) > max_points:
                # Existing selections are random permutations; taking the
                # first N keeps variants paired while honoring a new cap.
                original_index = original_index[:max_points]
        elif len(p_i) > max_points:
            original_index = np.random.default_rng(17).choice(
                len(p_i), max_points, replace=False)
            np.save(selection_path, original_index)
        else:
            original_index = np.arange(len(p_i))
            np.save(selection_path, original_index)
        p_i = p_i[original_index]
        T_ic_scan = scan_camera_transform(scan["entry"], T_lc) if T_lc is not None else T_ic
        Pw = (R_wi @ p_i.T).T + t_wi
        for raw_stamp, image_index, image in images:
            image_t = raw_stamp + offset
            if abs(image_t - scan_t) > max_image_dt:
                continue
            if lio_cut_times is not None:
                # Only images that produced a recorded LIO update belong to
                # the native FL2 coloring schedule. Other cached bag frames
                # were dropped/never processed and have no valid image pose.
                cut_error = np.min(np.abs(lio_cut_times - image_t))
                if cut_error > 0.002:
                    continue
            bracket_key = (seq, image_index)
            if required_image_brackets is not None and bracket_key not in required_image_brackets:
                continue
            try:
                pose_t = image_t + pose_time_offset
                if image_pose_name != "imu_propagate":
                    j0, j1 = image_poses.bracket(pose_t, max_pose_gap)
                    bracket_times = (float(image_poses.stamps[j0]),
                                      float(image_poses.stamps[j1]))
                    if collected_brackets is not None:
                        collected_brackets[bracket_key] = bracket_times
                    if required_image_brackets is not None and \
                            required_image_brackets.get(bracket_key) != bracket_times:
                        # Both variants must use the same pose-time support;
                        # otherwise an exact endpoint vs long interpolation
                        # difference is not a factor correction.
                        continue
                mode = image_pose_mode
                pose_gap = max_pose_gap
                if image_pose_name == "imu_propagate":
                    pose_gap = 0.15 if mode == "interpolate" else 0.03
                if mode == "exact":
                    j = int(np.argmin(np.abs(image_poses.stamps - pose_t)))
                    if abs(image_poses.stamps[j] - pose_t) > 0.002:
                        raise TimeoutError("no exact image-state pose")
                    R_cam, t_cam = image_poses.rot[j], image_poses.xyz[j]
                else:
                    R_cam, t_cam = image_poses.pose(pose_t, mode, pose_gap)
            except TimeoutError:
                continue
            proj = ca.project_world(Pw, R_cam, t_cam, T_ic_scan, cam["K"], cam["dist"],
                                    cam["width"], cam["height"], image_model)
            visible = ca.visible_surface(proj["Pc"], proj["uv"], proj["in_image"],
                                         cam["width"], cam["height"], occlusion_tol)
            idx = np.flatnonzero(visible)
            if not len(idx):
                continue
            colors = ca.sample_bgr(image, proj["uv"][idx])
            if colors.shape != (len(idx), 3):
                raise RuntimeError(
                    f"sample_bgr shape {colors.shape}, expected {(len(idx), 3)} "
                    f"at seq={seq} image={image_index}")
            records.append({
                "seq": np.full(len(idx), seq, np.int64),
                "point": original_index[idx].astype(np.int64),
                "image": np.full(len(idx), image_index, np.int32),
                "uv": proj["uv"][idx].astype(np.float32),
                "rgb": colors.astype(np.float32),
            })
    if not records:
        return np.empty((0, 3), np.int64), np.empty((0, 2), np.float32), np.empty((0, 3), np.float32)
    keys = np.concatenate([np.stack([r["seq"], r["point"], r["image"]], axis=1)
                           for r in records]).astype(np.int64)
    uv = np.concatenate([r["uv"] for r in records], axis=0)
    rgb = np.concatenate([r["rgb"] for r in records], axis=0).reshape(-1, 3)
    if len(keys) != len(rgb):
        raise RuntimeError(f"observation assembly mismatch: {len(keys)} vs {len(rgb)}")
    return keys, uv, rgb


def normalize_by_image(keys, rgb):
    """Robust per-image/channel exposure normalization, diagnostic only."""
    rgb = np.asarray(rgb, dtype=np.float64).reshape(-1, 3)
    image_ids = np.asarray(keys[:, 2]).reshape(-1)
    if len(image_ids) != len(rgb):
        raise ValueError(f"normalize image/rgb mismatch: {len(image_ids)} != {len(rgb)}")
    med_all = np.median(rgb, axis=0)
    mad_all = np.maximum(12.0, 1.4826 * np.median(np.abs(rgb - med_all), axis=0))
    out = (rgb - med_all) / mad_all
    # Per-image robust offsets/scales are computed with explicit indices to
    # avoid boolean-mask shape ambiguity on large concatenated arrays.
    for image in np.unique(image_ids):
        idx = np.flatnonzero(image_ids == image)
        if not len(idx):
            continue
        values = rgb[idx]
        med = np.median(values, axis=0)
        scale = np.maximum(12.0, 1.4826 * np.median(np.abs(values - med), axis=0))
        out[idx] = (values - med) / scale
    return out


def residual_arrays(keys, rgb, normalize=False, reference=None):
    if rgb.ndim == 1:
        rgb = rgb.reshape(-1, 3)
    if normalize:
        rgb = normalize_by_image(keys, rgb)
    rgb = np.asarray(rgb, dtype=np.float64).reshape(-1, 3)
    if len(keys) != len(rgb):
        raise ValueError(f"keys/rgb length mismatch: {len(keys)} != {len(rgb)}")
    # Sequence and local point index uniquely identify a point within a run.
    point_ids = keys[:, 0].astype(np.int64) * 1_000_000 + keys[:, 1].astype(np.int64)
    unique_points, inverse = np.unique(point_ids, return_inverse=True)
    inverse = np.asarray(inverse, dtype=np.int64).reshape(-1)
    if len(inverse) != len(rgb):
        raise ValueError(f"inverse/rgb length mismatch: {len(inverse)} != {len(rgb)}")
    counts = np.bincount(inverse)
    multi = counts >= 2
    if reference is not None:
        mean_rgb = np.asarray([reference.get(int(pid), [np.nan]*3)
                               for pid in unique_points], dtype=np.float64)
        if not np.isfinite(mean_rgb).all():
            raise ValueError("missing reference point color")
    else:
        mean_rgb = np.zeros((len(unique_points), 3))
        for ch in range(3):
            mean_rgb[:, ch] = np.bincount(inverse, weights=rgb[:, ch],
                                          minlength=len(unique_points)) / counts
    residual = rgb - mean_rgb[inverse]
    abs_res = np.abs(residual)
    lum = np.abs(residual @ np.array([0.114, 0.587, 0.299]))
    return multi[inverse], abs_res, lum


def leave_one_view_residuals(keys, rgb):
    """Residual to the point's observations from *other* images.

    All rows from the same (point, image) group are excluded together. This
    removes the self-view term that otherwise rewards projection/visibility
    changes and makes a one-view point have a zero residual to itself.
    """
    rgb = np.asarray(rgb, dtype=np.float64).reshape(-1, 3)
    point_ids = keys[:, 0].astype(np.int64) * 1_000_000 + keys[:, 1].astype(np.int64)
    unique_points, point_inverse = np.unique(point_ids, return_inverse=True)
    point_inverse = point_inverse.reshape(-1)
    group_ids = point_ids * 1_000_000 + keys[:, 2].astype(np.int64)
    _, group_inverse = np.unique(group_ids, return_inverse=True)
    group_inverse = group_inverse.reshape(-1)
    point_counts = np.bincount(point_inverse, minlength=len(unique_points))
    group_counts = np.bincount(group_inverse)
    other_counts = point_counts[point_inverse] - group_counts[group_inverse]
    valid = other_counts > 0
    if not valid.any():
        return valid, np.zeros((len(keys), 3)), np.zeros(len(keys))
    point_sums = np.zeros((len(unique_points), 3))
    group_sums = np.zeros((len(group_counts), 3))
    for ch in range(3):
        point_sums[:, ch] = np.bincount(
            point_inverse, weights=rgb[:, ch], minlength=len(unique_points))
        group_sums[:, ch] = np.bincount(
            group_inverse, weights=rgb[:, ch], minlength=len(group_counts))
    other_mean = (point_sums[point_inverse] - group_sums[group_inverse]) / \
        np.maximum(other_counts[:, None], 1)
    residual = rgb - other_mean
    abs_res = np.abs(residual)
    lum = np.abs(residual @ np.array([0.114, 0.587, 0.299]))
    return valid, abs_res, lum


def consistency(keys, rgb, reference=None):
    # keys = sequence, local point, image. A point is (sequence, local index).
    out = {}
    # A single uint64 point key avoids np.unique(axis=0)'s O(N*2) sorting
    # temporary memory on multi-million-row native scans.
    point_ids = keys[:, 0].astype(np.uint64) * np.uint64(1_000_000) + \
        keys[:, 1].astype(np.uint64)
    _, point_inverse = np.unique(point_ids, return_inverse=True)
    point_inverse = np.asarray(point_inverse).reshape(-1)
    point_counts = np.bincount(point_inverse)
    out.update({
        "observation_points": int(len(point_counts)),
        "images": int(len(np.unique(keys[:, 2]))),
        "observations_per_point_median": float(np.median(point_counts)),
        "observations_per_point_p90": float(np.percentile(point_counts, 90)),
        "points_with_two_plus_views": int((point_counts >= 2).sum()),
    })
    for prefix, normalize in (("raw", False), ("norm", True)):
        valid, abs_res, lum = residual_arrays(
            keys, rgb, normalize,
            reference=reference.get(prefix) if reference else None)
        if not valid.any():
            return {"status": "insufficient_multi_view", "rows": int(len(keys))}
        selected = abs_res[valid]
        out.update({
            "status": "ok", "observation_rows": int(len(keys)),
            "multi_view_rows": int(valid.sum()),
            f"{prefix}_rgb_mad": float(np.median(selected)),
            f"{prefix}_rgb_mean_abs": float(selected.mean()),
            f"{prefix}_rgb_p90": float(np.percentile(selected, 90)),
            f"{prefix}_lum_mad": float(np.median(lum[valid])),
            f"{prefix}_lum_p90": float(np.percentile(lum[valid], 90)),
        })
    lov_valid, lov_abs, lov_lum = leave_one_view_residuals(keys, rgb)
    if lov_valid.any():
        out.update({
            "leave_one_view_rows": int(lov_valid.sum()),
            "lov_rgb_mad": float(np.median(lov_abs[lov_valid])),
            "lov_rgb_mean_abs": float(lov_abs[lov_valid].mean()),
            "lov_rgb_p90": float(np.percentile(lov_abs[lov_valid], 90)),
            "lov_lum_mad": float(np.median(lov_lum[lov_valid])),
        })
    return out


def reference_means(keys, rgb):
    """Common per-point reference colors, computed once from PRE raw RGB."""
    point_ids = keys[:, 0].astype(np.int64) * 1_000_000 + keys[:, 1].astype(np.int64)
    unique, inverse = np.unique(point_ids, return_inverse=True)
    inverse = inverse.reshape(-1)
    counts = np.bincount(inverse)
    means = np.zeros((len(unique), 3))
    for ch in range(3):
        means[:, ch] = np.bincount(inverse, weights=rgb[:, ch],
                                   minlength=len(unique)) / counts
    return {int(pid): means[i] for i, pid in enumerate(unique)}


def per_sequence(keys, rgb):
    rows = []
    for seq in np.unique(keys[:, 0]):
        sel = keys[:, 0] == seq
        stats = consistency(keys[sel], rgb[sel])
        if stats.get("status") == "ok":
            stats["sequence"] = int(seq)
            rows.append(stats)
    return rows


def paired_sequence_stats(keys_pre, rgb_pre, keys_post, rgb_post,
                          reference_pre=None, reference_post=None):
    """Compute independent per-scan mean absolute residual on common keys."""
    rows = []
    for seq in np.unique(keys_pre[:, 0]):
        sel = keys_pre[:, 0] == seq
        a = consistency(keys_pre[sel], rgb_pre[sel], reference_pre)
        b = consistency(keys_post[sel], rgb_post[sel].reshape(-1, 3), reference_post)
        if a.get("status") == "ok" and b.get("status") == "ok":
            lov_a, lov_abs_a, _ = leave_one_view_residuals(
                keys_pre[sel], rgb_pre[sel])
            lov_b, lov_abs_b, _ = leave_one_view_residuals(
                keys_post[sel], rgb_post[sel].reshape(-1, 3))
            rows.append({"sequence": int(seq),
                         "pre_mean_abs": a["raw_rgb_mean_abs"],
                         "post_mean_abs": b["raw_rgb_mean_abs"],
                         "pre_mad": a["raw_rgb_mad"], "post_mad": b["raw_rgb_mad"],
                         "pre_norm_mean_abs": a["norm_rgb_mean_abs"],
                         "post_norm_mean_abs": b["norm_rgb_mean_abs"],
                         "pre_lov_mean_abs": float(lov_abs_a[lov_a].mean()) if lov_a.any() else None,
                         "post_lov_mean_abs": float(lov_abs_b[lov_b].mean()) if lov_b.any() else None,
                         "lov_rows": int(lov_a.sum()),
                         "rows": int(a["multi_view_rows"])})
    if not rows:
        return {"scans": []}
    output = {"scans": rows, "scan_count": len(rows),
              "note": "Negative delta favors post; resampling unit is LIO scan, not pixel."}
    rng = np.random.default_rng(20261207)
    for prefix, key in (("raw", "mean_abs"), ("norm", "norm_mean_abs"),
                        ("lov", "lov_mean_abs")):
        if prefix == "raw":
            delta = np.asarray([r["post_mean_abs"] - r["pre_mean_abs"] for r in rows])
        elif prefix == "norm":
            delta = np.asarray([r["post_norm_mean_abs"] - r["pre_norm_mean_abs"] for r in rows])
        else:
            rows_lov = [r for r in rows if r["pre_lov_mean_abs"] is not None and
                        r["post_lov_mean_abs"] is not None]
            if not rows_lov:
                continue
            delta = np.asarray([r["post_lov_mean_abs"] - r["pre_lov_mean_abs"]
                                for r in rows_lov])
        boots = []
        for _ in range(2000):
            take = rng.integers(0, len(delta), len(delta))
            boots.append(delta[take].mean())
        output[prefix] = {
            "mean_delta_post_minus_pre": float(delta.mean()),
            "median_delta": float(np.median(delta)),
            "fraction_scans_improved": float((delta < 0).mean()),
            "bootstrap_95ci_mean_delta": [float(np.percentile(boots, 2.5)),
                                           float(np.percentile(boots, 97.5))],
        }
    return output


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--calib", type=Path, required=True)
    ap.add_argument("--fast-calib", type=Path, required=True)
    ap.add_argument("--start-time", type=float, required=True)
    ap.add_argument("--end-time", type=float, required=True)
    ap.add_argument("--image-offset", type=float, default=0.1)
    ap.add_argument("--image-step", type=int, default=2)
    ap.add_argument("--max-image-dt", type=float, default=0.45)
    ap.add_argument("--max-pose-gap", type=float, default=3.0)
    ap.add_argument("--max-points-per-scan", type=int, default=12000)
    ap.add_argument("--occlusion-tol", type=float, default=0.10)
    ap.add_argument("--image-model", choices=["raw", "undistorted"], default="raw")
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--image-pose-name", default=None,
                    help="Optional TUM stem for camera projection poses; scan poses remain pre/post.")
    ap.add_argument("--image-pose-mode", choices=["interpolate", "nearest", "exact"],
                    default="interpolate",
                    help="Pose sampling at image time; exact requires a sample within 2 ms.")
    ap.add_argument("--only-lio-cut-images", action="store_true",
                    help="Keep only image timestamps that exactly match a recorded LIO image cut.")
    ap.add_argument("--pose-time-offset", type=float, default=0.0,
                    help="Additional image-time shift used only for pose lookup, not cut selection.")
    ap.add_argument("--image-cache", type=Path,
                    help="Optional NPZ cache for selected decoded/scaled images.")
    ap.add_argument("--recompute", action="store_true",
                    help="Ignore existing observation NPZ caches for this output stem.")
    ap.add_argument("--scan-variant", choices=["auto", "pre", "post", "both"], default="auto",
                    help="Scan trajectory used to rebuild world points; auto keeps old pre+post behavior")
    args = ap.parse_args()
    cam = ca.parse_calibration(args.calib, args.scale)
    T_lc = ca.load_tic(args.fast_calib)
    # Backward-compatible fallback only. Recorded LioFrame entries normally
    # carry their actual T_il and override this per scan.
    T_ic = ca.apply_tic_il(T_lc, np.eye(4))
    lio_cut_times = None
    if args.only_lio_cut_images:
        frame_path = args.run / "lio_points/frames.jsonl"
        entries = [json.loads(line) for line in frame_path.read_text().splitlines() if line.strip()]
        lio_cut_times = np.asarray(sorted(float(e["image_cut_time"]) for e in entries))
        print(f"lio_cut_times={len(lio_cut_times)}")
    cache_audit = None
    if args.image_cache and args.image_cache.is_file():
        cached = np.load(args.image_cache)
        stamps = cached["stamps"]
        if "image_offset" in cached.files and \
                abs(float(cached["image_offset"].item()) - args.image_offset) > 1e-9:
            raise ValueError("image-cache offset does not match --image-offset")
        if "scale" in cached.files and \
                abs(float(cached["scale"].item()) - args.scale) > 1e-9:
            raise ValueError("image-cache scale does not match --scale")
        raw_first = float(stamps.min()) if len(stamps) else None
        raw_last = float(stamps.max()) if len(stamps) else None
        if "images" in cached.files:
            image_array = cached["images"]  # single decompressed array
            if image_array.ndim != 4 or len(image_array) != len(stamps):
                raise ValueError(f"invalid image cache shape {image_array.shape} "
                                 f"for {len(stamps)} stamps")
            keep = (stamps >= args.start_time) & (stamps <= args.end_time)
            stamps = stamps[keep]
            image_array = image_array[keep]
            if "image_model" in cached.files:
                cached_model = str(cached["image_model"].item())
                if cached_model != args.image_model:
                    raise ValueError(f"image cache model {cached_model} != {args.image_model}")
            images = [(float(stamps[i]), i, image_array[i])
                      for i in range(len(stamps))]
            corrected_first = float(stamps.min()) + args.image_offset if len(stamps) else None
            corrected_last = float(stamps.max()) + args.image_offset if len(stamps) else None
            cache_audit = {
                "path": str(args.image_cache), "raw_first": raw_first, "raw_last": raw_last,
                "corrected_first": corrected_first, "corrected_last": corrected_last,
                "selected_images": len(images),
                "covers_requested_start": corrected_first is not None and
                                           corrected_first <= args.start_time + 0.05,
                "covers_requested_end": corrected_last is not None and
                                         corrected_last >= args.end_time - 0.05,
                "warning": None if corrected_last is not None and
                                  corrected_last >= args.end_time - 0.05 else
                           "cache ends before requested window; results are not a "
                           "complete-window or held-out evaluation"}
            print(f"image_cache_selected={len(images)} "
                  f"corrected_range={corrected_first}..{corrected_last} "
                  f"covers_end={cache_audit['covers_requested_end']}")
        else:
            raise ValueError("legacy per-key image cache is invalid; use a new cache path")
    else:
        images = load_images(args.bag, "/left_camera/image", args.start_time,
                             args.end_time, args.image_step, 10000, cam, args.image_model)
        if args.image_cache:
            args.image_cache.parent.mkdir(parents=True, exist_ok=True)
            image_array = np.stack([im[2] for im in images], axis=0)
            np.savez_compressed(args.image_cache,
                                stamps=np.asarray([im[0] for im in images]),
                                images=image_array,
                                image_model=np.asarray(args.image_model),
                                image_offset=np.asarray(args.image_offset),
                                scale=np.asarray(args.scale))
    variants = {}
    if args.scan_variant == "auto":
        names = ("pre", "post") if (args.run / "pre_visual.tum").is_file() else ("post",)
    elif args.scan_variant == "both":
        names = ("pre", "post")
    else:
        names = (args.scan_variant,)
    common_brackets = {} if len(names) == 2 and not args.image_pose_name else None
    if len(names) == 2 and not args.image_pose_name:
        # First pass: build PRE bracket support. POST observations whose
        # bracket differs are omitted, and PRE must then be recomputed with
        # the intersection below to keep both sample sets identical.
        pre_brackets = {}
        variant_observations(args.run, "pre", images, T_ic, cam, args.image_offset,
                             args.max_image_dt, args.max_pose_gap, args.max_points_per_scan,
                             args.image_model, args.occlusion_tol, args.image_pose_name,
                             None, pre_brackets, args.image_pose_mode, lio_cut_times,
                             args.pose_time_offset, T_lc)
        post_brackets = {}
        variant_observations(args.run, "post", images, T_ic, cam, args.image_offset,
                             args.max_image_dt, args.max_pose_gap, args.max_points_per_scan,
                             args.image_model, args.occlusion_tol, args.image_pose_name,
                             None, post_brackets, args.image_pose_mode, lio_cut_times,
                             args.pose_time_offset, T_lc)
        common_brackets = {k: v for k, v in pre_brackets.items()
                           if k in post_brackets and post_brackets[k] == v}
        print(f"common_image_pose_brackets={len(common_brackets)} "
              f"pre={len(pre_brackets)} post={len(post_brackets)}")
    for name in names:
        cache = args.out.with_suffix(f".{name}.npz")
        if cache.is_file() and not args.recompute:
            data = np.load(cache)
            keys, uv, rgb = data["keys"], data["uv"], data["rgb"]
        else:
            keys, uv, rgb = variant_observations(
                args.run, name, images, T_ic, cam, args.image_offset,
                args.max_image_dt, args.max_pose_gap, args.max_points_per_scan,
                args.image_model, args.occlusion_tol, args.image_pose_name,
                common_brackets, None, args.image_pose_mode, lio_cut_times,
                args.pose_time_offset, T_lc)
            np.savez_compressed(cache, keys=keys, uv=uv, rgb=rgb)
        variants[name] = {"keys": keys, "uv": uv, "rgb": rgb}
    result = {"inputs": vars(args), "image_cache_audit": cache_audit, "variants": {}}
    for name, data in variants.items():
        result["variants"][name] = consistency(data["keys"], data["rgb"])
    if len(variants) == 1:
        args.out.write_text(json.dumps(result, indent=2, default=str))
        print(json.dumps({k: v for k, v in result.items() if k != "inputs"}, indent=2))
        return
    # Exact common observations. Build explicit uint64 keys and preserve the
    # order of A; np.intersect1d's returned indices are not an input-order
    # contract across NumPy versions.
    a, b = variants["pre"], variants["post"]

    def composite_keys(keys):
        return (keys[:, 0].astype(np.uint64) * np.uint64(10_000_000_000) +
                keys[:, 1].astype(np.uint64) * np.uint64(100_000) +
                keys[:, 2].astype(np.uint64))

    ka = composite_keys(a["keys"])
    kb = composite_keys(b["keys"])
    b_positions = {int(k): i for i, k in enumerate(kb)}
    paired_a, paired_b, ib = [], [], []
    for i, k in enumerate(ka):
        j = b_positions.get(int(k))
        if j is not None:
            paired_a.append(i)
            paired_b.append(j)
            ib.append(j)
    ia = np.asarray(paired_a, dtype=np.int64)
    ib = np.asarray(paired_b, dtype=np.int64)
    if len(ia):
        common = ka[ia]
        duv = np.linalg.norm(a["uv"][ia] - b["uv"][ib], axis=1)
        result["paired"] = {
            "common_observations": int(len(common)),
            "uv_delta_px_median": float(np.median(duv)),
            "uv_delta_px_p95": float(np.percentile(duv, 95)),
            "sampled_bgr_mad_between_pre_post": float(np.median(np.abs(a["rgb"][ia]-b["rgb"][ib]))),
        }
        # Same sample keys and same multi-view point set for both variants.
        common_keys = a["keys"][ia]
        common_point_keys = np.unique(common_keys[:, :2], axis=0)
        reference = {"raw": reference_means(a["keys"][ia], a["rgb"][ia])}
        for name, idx in (("pre", ia), ("post", ib)):
            keys = a["keys"][ia] if name == "pre" else b["keys"][ib]
            rgb = a["rgb"][ia] if name == "pre" else b["rgb"][ib]
            result["paired"][f"{name}_common_sample"] = consistency(
                keys, rgb, reference)
        result["paired"]["by_scan"] = paired_sequence_stats(
            a["keys"][ia], a["rgb"][ia], b["keys"][ib], b["rgb"][ib],
            reference, reference)
    else:
        result["paired"] = {"common_observations": 0}
    args.out.write_text(json.dumps(result, indent=2, default=str))
    printable = {k: v for k, v in result.items() if k != "inputs"}
    if "by_scan" in printable.get("paired", {}):
        printable["paired"]["by_scan"] = {
            k: v for k, v in printable["paired"]["by_scan"].items() if k != "scans"}
    print(json.dumps(printable, indent=2))


if __name__ == "__main__":
    main()
