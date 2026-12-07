#!/usr/bin/env python3
"""FL2 color/projection accuracy evaluation.

This tool evaluates whether the same world/body point projects to consistent
image observations under a trajectory. It deliberately ignores the RGB stored
in an input PCD when ``--image-source bag`` is used: colors come from the raw
images, so the measured signal is projection/trajectory consistency rather than
the quality of an existing color-fusion rule.

No ground-truth or cross-world absolute ATE is implied. Missing visibility and
image coverage are counted separately and never become zero-error samples.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

try:
    import cv2
except ImportError:  # Synthetic PCD tests can still run without OpenCV.
    cv2 = None


# ---------------------------------------------------------------------------
# PCD and transforms


def read_pcd(path: Path) -> tuple[np.ndarray, np.ndarray | None, dict]:
    """Read binary/ascii PCD respecting COUNT and packed field sizes."""
    f = path.open("rb")
    try:
        fields: list[str] = []
        sizes: list[int] = []
        types: list[str] = []
        counts: list[int] = []
        n = 0
        data_type = ""
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"truncated PCD header: {path}")
            text = line.decode("ascii", "replace").strip()
            if not text or text.startswith("#"):
                continue
            parts = text.split()
            key = parts[0].upper()
            if key == "FIELDS":
                fields = parts[1:]
            elif key == "SIZE":
                sizes = [int(v) for v in parts[1:]]
            elif key == "TYPE":
                types = parts[1:]
            elif key == "COUNT":
                counts = [int(v) for v in parts[1:]]
            elif key == "POINTS":
                n = int(parts[1])
            elif key == "DATA":
                data_type = parts[1].lower()
                break
        data_offset = f.tell()
    finally:
        f.close()
    if not counts:
        counts = [1] * len(fields)
    if not (len(fields) == len(sizes) == len(types) == len(counts)):
        raise ValueError(f"inconsistent PCD field metadata: {path}")
    if data_type not in ("binary", "ascii"):
        raise ValueError(f"unsupported PCD DATA={data_type!r}; use binary/ascii")

    offsets = {}
    cursor = 0
    dtype_fields = []
    np_type = {("F", 4): "<f4", ("F", 8): "<f8", ("U", 1): "u1",
               ("U", 2): "u2", ("U", 4): "u4", ("I", 1): "i1",
               ("I", 2): "i2", ("I", 4): "i4"}
    for name, size, typ, count in zip(fields, sizes, types, counts):
        offsets[name] = cursor
        cursor += size * count
        fmt = np_type.get((typ, size))
        if fmt is None:
            raise ValueError(f"unsupported PCD field {name}: {typ}{size}")
        if count == 1:
            dtype_fields.append((name, fmt))
        else:
            dtype_fields.append((name, fmt, (count,)))
    step = cursor

    if data_type == "binary":
        with path.open("rb") as data_file:
            data_file.seek(data_offset)
            payload = data_file.read(n * step)
        raw = np.frombuffer(payload, dtype=np.dtype(dtype_fields))
        if len(raw) != n:
            raise ValueError(f"short PCD data: expected {n}, got {len(raw)}")
    else:
        with path.open("r") as data_file:
            data_file.seek(data_offset)
            raw = np.loadtxt(data_file, max_rows=n)
        raw = np.atleast_2d(raw)
        if len(raw) != n or raw.shape[1] != sum(counts):
            raise ValueError("ascii PCD shape mismatch")
        structured = np.zeros(n, dtype=np.dtype(dtype_fields))
        col = 0
        for name, count in zip(fields, counts):
            if count == 1:
                structured[name] = raw[:, col]
            else:
                structured[name] = raw[:, col:col + count]
            col += count
        raw = structured

    xyz = np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(np.float64)
    rgb = None
    if "rgb" in fields:
        values = np.asarray(raw["rgb"])
        if values.dtype.kind == "f":
            # PCL stores packed RGB in the bit pattern of a float32; casting
            # numerically would produce garbage. Reinterpret the bits.
            packed = values.view("<u4")
        elif values.dtype == np.uint32:
            packed = values
        else:
            packed = values.astype(np.uint32)
        rgb = np.stack([(packed >> 16) & 255, (packed >> 8) & 255,
                        packed & 255], axis=1).astype(np.uint8)
    meta = {"fields": fields, "sizes": sizes, "counts": counts,
            "point_step": step, "points": n, "data": data_type}
    return xyz, rgb, meta


def quat_to_matrix(q: Iterable[float]) -> np.ndarray:
    x, y, z, w = map(float, q)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid quaternion")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array([
        [1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1 - 2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x+y*y)]], dtype=np.float64)


@dataclass
class PoseSeries:
    stamps: np.ndarray
    xyz: np.ndarray
    rot: np.ndarray  # world<-IMU

    @classmethod
    def from_tum(cls, path: Path) -> "PoseSeries":
        stamps, xyz, quats = [], [], []
        for line in path.read_text(errors="replace").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            v = np.asarray(line.split(), dtype=float)
            if len(v) != 8 or not np.isfinite(v).all():
                continue
            stamps.append(v[0]); xyz.append(v[1:4]); quats.append(v[4:8])
        if not stamps:
            raise ValueError(f"no valid TUM poses in {path}")
        order = np.argsort(stamps)
        stamps = np.asarray(stamps)[order]
        xyz = np.asarray(xyz)[order]
        rot = np.stack([quat_to_matrix(q) for q in np.asarray(quats)[order]])
        return cls(stamps, xyz, rot)

    def bracket(self, stamp: float, max_gap: float = 0.15) -> tuple[int, int]:
        """Return exact/bracketing indices without extrapolation."""
        if stamp < self.stamps[0] or stamp > self.stamps[-1]:
            raise TimeoutError("stamp outside trajectory")
        idx = int(np.searchsorted(self.stamps, stamp))
        if idx == 0:
            if abs(self.stamps[0] - stamp) <= 1e-9:
                return 0, 0
            raise TimeoutError("before trajectory")
        if idx >= len(self.stamps):
            idx = len(self.stamps) - 1
        if abs(self.stamps[idx] - stamp) <= 1e-9:
            return idx, idx
        j = idx - 1
        if abs(self.stamps[j] - stamp) <= 1e-9:
            return j, j
        if self.stamps[idx] - self.stamps[j] > max_gap:
            raise TimeoutError("pose bracket gap too large")
        return j, idx

    def pose(self, stamp: float, mode: str = "interpolate",
             max_gap: float = 0.15) -> tuple[np.ndarray, np.ndarray]:
        if stamp < self.stamps[0] - max_gap or stamp > self.stamps[-1] + max_gap:
            raise TimeoutError("stamp outside trajectory")
        idx = int(np.searchsorted(self.stamps, stamp))
        if mode == "nearest":
            candidates = [j for j in (max(0, idx-1), min(len(self.stamps)-1, idx))]
            j = min(candidates, key=lambda k: abs(self.stamps[k] - stamp))
            if abs(self.stamps[j] - stamp) > max_gap:
                raise TimeoutError("nearest pose gap too large")
            return self.rot[j], self.xyz[j]
        if idx == 0:
            if abs(self.stamps[0] - stamp) <= max_gap:
                return self.rot[0], self.xyz[0]
            raise TimeoutError("before trajectory")
        if idx >= len(self.stamps):
            idx = len(self.stamps) - 1
        j = idx - 1
        t0, t1 = self.stamps[j], self.stamps[idx]
        # Exact scan stamps remain valid even when other LIO frames were lost.
        if abs(stamp - t0) <= 1e-9:
            return self.rot[j], self.xyz[j]
        if abs(stamp - t1) <= 1e-9:
            return self.rot[idx], self.xyz[idx]
        if t1 - t0 > max_gap or stamp > t1 or stamp < t0:
            raise TimeoutError("pose bracket gap too large")
        alpha = float(np.clip((stamp - t0) / (t1 - t0), 0.0, 1.0))
        R0, R1 = self.rot[j], self.rot[idx]
        # Relative rotation vector via OpenCV/Rodrigues; small per-frame angles.
        if cv2 is not None:
            rvec, _ = cv2.Rodrigues(R0.T @ R1)
            dR, _ = cv2.Rodrigues(rvec * alpha)
        else:
            # Synthetic tests use small rotations; first-order fallback keeps
            # this module usable without OpenCV.
            dR = np.eye(3) + alpha * (R0.T @ R1 - np.eye(3))
        return R0 @ dR, (1-alpha)*self.xyz[j] + alpha*self.xyz[idx]


def invert_transform(R: np.ndarray, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    return R.T, -R.T @ t


def parse_calibration(path: Path, scale: float = 0.5) -> dict:
    """Read the simple key=value/OpenCV FileStorage calibration used by D."""
    text = path.read_text(errors="replace")
    vals = {}
    for key in ("cam_fx", "cam_fy", "cam_cx", "cam_cy", "cam_width", "cam_height",
                "cam_d0", "cam_d1", "cam_d2", "cam_d3",
                "k1", "k2", "p1", "p2"):
        match = __import__("re").search(rf"^\s*{key}\s*:\s*\[?([-+0-9.eE]+)", text,
                                        __import__("re").M)
        if match:
            vals[key] = float(match.group(1))
    # OpenCV YAML fallback: fx/cx or data: [fx,0,cx,...].
    for key in ("fx", "fy", "cx", "cy", "image_width", "image_height"):
        if key not in vals:
            match = __import__("re").search(rf"^\s*{key}\s*:\s*([-+0-9.eE]+)", text,
                                            __import__("re").M)
            if match:
                vals[key] = float(match.group(1))
    if "cam_fx" not in vals and "fx" in vals:
        vals["cam_fx"] = vals["fx"]
    if "cam_fy" not in vals and "fy" in vals:
        vals["cam_fy"] = vals["fy"]
    if "cam_cx" not in vals and "cx" in vals:
        vals["cam_cx"] = vals["cx"]
    if "cam_cy" not in vals and "cy" in vals:
        vals["cam_cy"] = vals["cy"]
    required = ("cam_fx", "cam_fy", "cam_cx", "cam_cy")
    if any(k not in vals for k in required):
        raise ValueError(f"missing camera intrinsics in {path}")
    K = np.array([[vals["cam_fx"]*scale, 0, vals["cam_cx"]*scale],
                  [0, vals["cam_fy"]*scale, vals["cam_cy"]*scale],
                  [0, 0, 1]], dtype=np.float64)
    dist = np.array([vals.get(f"cam_d{i}", vals.get(name, 0.0))
                     for i, name in enumerate(("k1", "k2", "p1", "p2"))],
                    dtype=np.float64)
    return {"K": K, "dist": dist, "scale": scale,
            "width": int(vals.get("cam_width", 1280)*scale),
            "height": int(vals.get("cam_height", 1024)*scale)}


# ---------------------------------------------------------------------------
# Evaluation


@dataclass
class ViewResult:
    stamp: float
    image_index: int
    candidates: int
    in_front: int
    in_image: int
    visible: int
    sampled: int
    pose_status: str


def validate_transform(T: np.ndarray, name: str = "transform") -> np.ndarray:
    """Reject non-finite or non-rigid 4x4 calibration/pose transforms."""
    T = np.asarray(T, dtype=np.float64)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError(f"{name} must be a finite 4x4 transform")
    if not np.allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise ValueError(f"{name} has invalid homogeneous bottom row")
    R = T[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or \
            not np.isclose(np.linalg.det(R), 1.0, atol=1e-6):
        raise ValueError(f"{name} rotation is not orthonormal with det=+1")
    return T


def project_world(Pw: np.ndarray, R_wi: np.ndarray, t_wi: np.ndarray,
                  T_ic: np.ndarray, K: np.ndarray, dist: np.ndarray,
                  width: int, height: int, image_model: str = "undistorted") -> dict:
    """Project world points using T_wi and T_ic (p_i=R_ic p_c+t_ic).

    ``undistorted`` matches FL2 img_cbk: images are remapped with K/D first and
    then projected by the pure pinhole model. ``raw`` applies distortion during
    projection and samples the original image instead.
    """
    R_iw, t_iw = invert_transform(R_wi, t_wi)
    Pi = (R_iw @ Pw.T).T + t_iw
    R_ci, t_ci = invert_transform(T_ic[:3, :3], T_ic[:3, 3])
    Pc = (R_ci @ Pi.T).T + t_ci
    valid = Pc[:, 2] > 0.1
    uv = np.full((len(Pw), 2), np.nan)
    if cv2 is None:
        raise RuntimeError("OpenCV required for projection")
    if valid.any():
        projection_dist = np.zeros(4) if image_model == "undistorted" else dist
        uv_valid, _ = cv2.projectPoints(Pc[valid], np.zeros(3), np.zeros(3),
                                        K, projection_dist)
        uv[valid] = uv_valid.reshape(-1, 2)
    in_image = valid & (uv[:, 0] >= 1) & (uv[:, 0] < width-1) & \
               (uv[:, 1] >= 1) & (uv[:, 1] < height-1)
    return {"Pc": Pc, "uv": uv, "in_front": valid, "in_image": in_image}


def visible_surface(Pc: np.ndarray, uv: np.ndarray, in_image: np.ndarray,
                    width: int, height: int, occlusion_tol: float) -> np.ndarray:
    """Nearest-depth z-buffer; points behind the visible surface are rejected."""
    idx = np.flatnonzero(in_image)
    visible = np.zeros(len(Pc), dtype=bool)
    if not len(idx):
        return visible
    u = np.floor(uv[idx, 0]).astype(np.int64)
    v = np.floor(uv[idx, 1]).astype(np.int64)
    pix = v * width + u
    z = Pc[idx, 2]
    zbuf = np.full(width*height, np.inf)
    np.minimum.at(zbuf, pix, z)
    visible[idx[z <= zbuf[pix] + occlusion_tol]] = True
    return visible


def sample_bgr(image: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """Bilinear BGR sampling; one-column remap avoids OpenCV's SHRT_MAX rows."""
    if cv2 is None:
        raise RuntimeError("OpenCV required for image sampling")
    if not len(uv):
        return np.empty((0, 3), dtype=np.float64)
    chunks = []
    for start in range(0, len(uv), 8192):
        part = uv[start:start+8192]
        map_x = part[:, 0].astype(np.float32).reshape(1, -1)
        map_y = part[:, 1].astype(np.float32).reshape(1, -1)
        sampled = cv2.remap(image, map_x, map_y, cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_CONSTANT,
                            borderValue=(0, 0, 0))
        # Depending on OpenCV's remap layout, a one-row map can return either
        # (1,N,3) or (N,3). Normalize explicitly.
        chunks.append(np.asarray(sampled).reshape(-1, 3))
    return np.concatenate(chunks, axis=0).astype(np.float64)


def evaluate_points(Pw: np.ndarray, images: Iterable[tuple[float, int, np.ndarray]],
                    poses: PoseSeries, T_ic: np.ndarray, cam: dict,
                    image_offset: float, pose_mode: str = "interpolate",
                    occlusion_tol: float = 0.08,
                    max_points: int = 400000, seed: int = 7,
                    patch_size: float = 2.0,
                    image_model: str = "undistorted",
                    point_patch_xy: np.ndarray | None = None,
                    pose_max_gap: float = 0.15) -> dict:
    if len(Pw) > max_points:
        rng = np.random.default_rng(seed)
        take = rng.choice(len(Pw), max_points, replace=False)
        Pw = Pw[take]
        if point_patch_xy is not None:
            point_patch_xy = point_patch_xy[take]
    observations: list[np.ndarray] = []
    view_rows = []
    rejection_counts = {"pose_unavailable": 0, "behind_camera": 0,
                        "outside_image": 0, "occluded": 0}
    for stamp_raw, image_index, image in images:
        stamp = stamp_raw + image_offset
        try:
            R, t = poses.pose(stamp, pose_mode, pose_max_gap)
            status = "ok"
        except TimeoutError:
            rejection_counts["pose_unavailable"] += len(Pw)
            view_rows.append({"stamp": stamp, "image_index": image_index,
                              "pose_status": "out_of_pose_range", "visible": 0,
                              "sampled": 0, "candidates": len(Pw)})
            continue
        proj = project_world(Pw, R, t, T_ic, cam["K"], cam["dist"],
                             cam["width"], cam["height"], image_model)
        visible = visible_surface(proj["Pc"], proj["uv"], proj["in_image"],
                                  cam["width"], cam["height"], occlusion_tol)
        rejection_counts["behind_camera"] += int((~proj["in_front"]).sum())
        rejection_counts["outside_image"] += int(
            (proj["in_front"] & ~proj["in_image"]).sum())
        rejection_counts["occluded"] += int((proj["in_image"] & ~visible).sum())
        idx = np.flatnonzero(visible)
        colors = sample_bgr(image, proj["uv"][idx]) if len(idx) else np.empty((0, 3))
        if len(idx):
            observations.append(np.column_stack([
                np.full(len(idx), image_index), idx,
                np.full(len(idx), stamp), colors, proj["Pc"][idx, 2]]))
        view_rows.append({"stamp": stamp, "image_index": image_index,
                          "pose_status": status, "candidates": len(Pw),
                          "in_front": int(proj["in_front"].sum()),
                          "in_image": int(proj["in_image"].sum()),
                          "visible": int(visible.sum()), "sampled": len(idx)})
    if not observations:
        return {"summary": {"status": "no_observations"}, "views": view_rows,
                "patches": []}
    obs = np.concatenate(observations, axis=0)
    # columns: view, point, stamp, B,G,R, depth
    unique_points, inverse = np.unique(obs[:, 1].astype(np.int64), return_inverse=True)
    counts = np.bincount(inverse)
    multi = counts >= 2
    point_rgb_med = np.zeros((len(unique_points), 3))
    for ch in range(3):
        point_rgb_med[:, ch] = np.bincount(inverse, weights=obs[:, 3+ch],
                                           minlength=len(unique_points)) / counts
    residual = obs[:, 3:6] - point_rgb_med[inverse]
    lum = residual @ np.array([0.114, 0.587, 0.299])  # BGR luminance
    abs_res = np.abs(residual)
    abs_lum = np.abs(lum)
    valid_multi = multi[inverse]
    # Per-view residuals make it possible to reject one bad image/pose later.
    view_metrics = []
    for view in np.unique(obs[:, 0]).astype(int):
        sel = (obs[:, 0] == view) & valid_multi
        if not sel.any():
            continue
        view_metrics.append({"image_index": int(view), "samples": int(sel.sum()),
                             "rgb_mad": float(np.median(abs_res[sel])),
                             "rgb_p90": float(np.percentile(abs_res[sel], 90)),
                             "lum_mad": float(np.median(abs_lum[sel])),
                             "lum_p90": float(np.percentile(abs_lum[sel], 90))})
    # World-XY patches expose spatially localized errors without claiming a
    # universal ROI. Empty/small patches remain visible through sample counts.
    patch_source = Pw[:, :2] if point_patch_xy is None else point_patch_xy
    patch_ids = np.floor(patch_source / patch_size).astype(np.int64)
    patch_keys, point_patch = np.unique(patch_ids, axis=0, return_inverse=True)
    obs_point = obs[:, 1].astype(np.int64)
    patch_inv = point_patch[obs_point]
    patch_rows = []
    for p in np.unique(patch_inv[np.flatnonzero(valid_multi)]):
        sel = valid_multi & (patch_inv == p)
        if not sel.any():
            continue
        patch_rows.append({"patch_x": int(patch_keys[p, 0]),
                           "patch_y": int(patch_keys[p, 1]),
                           "samples": int(sel.sum()),
                           "points": int(len(np.unique(obs[sel, 1]))),
                           "rgb_mad": float(np.median(abs_res[sel])),
                           "lum_mad": float(np.median(abs_lum[sel])),
                           "lum_p90": float(np.percentile(abs_lum[sel], 90))})
    if not valid_multi.any():
        return {"summary": {"status": "insufficient_multi_view_observations",
                            "input_points": int(len(Pw)),
                            "observation_rows": int(len(obs)),
                            "points_with_one_view": int((counts == 1).sum()),
                            "points_with_two_plus_views": int(multi.sum()),
                            "multi_view_observation_rows": 0,
                            "rejection_counts": rejection_counts,
                            "views_with_samples": len(view_metrics)},
                "views": view_rows, "view_metrics": view_metrics, "patches": []}
    summary = {
        "status": "ok", "input_points": int(len(Pw)),
        "observation_rows": int(len(obs)),
        "points_with_one_view": int((counts == 1).sum()),
        "points_with_two_plus_views": int(multi.sum()),
        "multi_view_observation_rows": int(valid_multi.sum()),
        "rgb_mad": float(np.median(abs_res[valid_multi])),
        "rgb_mean_abs": float(abs_res[valid_multi].mean()),
        "rgb_p90": float(np.percentile(abs_res[valid_multi], 90)),
        "lum_mad": float(np.median(abs_lum[valid_multi])),
        "lum_mean_abs": float(abs_lum[valid_multi].mean()),
        "lum_p90": float(np.percentile(abs_lum[valid_multi], 90)),
        "views_with_samples": len(view_metrics),
        "patch_count": len(patch_rows),
        "coverage_definition": "visible z-buffer points / input candidate points per view",
        "multi_view_definition": "same point observed in >=2 selected raw images; residual to its per-point mean BGR",
        "rejection_counts": rejection_counts,
    }
    return {"summary": summary, "views": view_rows, "view_metrics": view_metrics,
            "patches": patch_rows}


def load_tic(path: Path) -> np.ndarray:
    text = path.read_text(errors="replace")
    match = __import__("re").search(r"Rcl\s*:\s*\[([^\]]+)\]", text, __import__("re").S)
    p_match = __import__("re").search(r"Pcl\s*:\s*\[([^\]]+)\]", text, __import__("re").S)
    if not match or not p_match:
        raise ValueError(f"Rcl/Pcl not found in {path}")
    vals = [float(v) for v in match.group(1).replace("\n", " ").split(",")]
    p = [float(v) for v in p_match.group(1).replace("\n", " ").split(",")]
    R_cl = np.asarray(vals).reshape(3, 3)
    t_cl = np.asarray(p)
    # File stores T_cl: p_c=R_cl p_l+t_cl. The projection chain needs T_ci and
    # then T_ic for p_i=R_ic p_c+t_ic. Caller applies T_il separately.
    T_cl = np.eye(4); T_cl[:3, :3] = R_cl; T_cl[:3, 3] = t_cl
    return validate_transform(np.linalg.inv(T_cl), "T_lc")


def apply_tic_il(T_ci: np.ndarray, T_il: np.ndarray) -> np.ndarray:
    # T_ic = T_il * T_lc, with T_lc = T_cl^-1.
    validate_transform(T_ci, "T_lc")
    validate_transform(T_il, "T_il")
    return validate_transform(T_il @ T_ci, "T_ic")


def hash_file(path: Path | None) -> str | None:
    if path is None or not path.is_file():
        return None
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pcd", type=Path, required=True)
    ap.add_argument("--tum", type=Path, required=True)
    ap.add_argument("--calib", type=Path, required=True)
    ap.add_argument("--fast-calib", type=Path, required=True)
    ap.add_argument("--bag", type=Path)
    ap.add_argument("--image-topic", default="/left_camera/image")
    ap.add_argument("--image-step", type=int, default=10)
    ap.add_argument("--max-images", type=int, default=30)
    ap.add_argument("--start-time", type=float)
    ap.add_argument("--end-time", type=float)
    ap.add_argument("--image-offset", type=float, default=0.1)
    ap.add_argument("--pose-mode", choices=["interpolate", "nearest"], default="interpolate")
    ap.add_argument("--pose-max-gap", type=float, default=0.15,
                    help="Maximum TUM bracket gap in seconds; widen only for sparse trajectories")
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--t-il", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    help="IMU<-LiDAR translation already included in world points; "
                         "Retail official/FL2 maps use [0.04165,0.02326,-0.0284]")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--patch-size", type=float, default=2.0,
                    help="World-XY patch size in metres for diagnostic patch metrics")
    ap.add_argument("--occlusion-tol", type=float, default=0.08)
    ap.add_argument("--image-model", choices=["undistorted", "raw"],
                    default="undistorted",
                    help="undistorted: FL2 remaps image with K/D then pinhole; "
                         "raw: distort projection and sample original image")
    ap.add_argument("--max-points", type=int, default=400000)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if args.bag is None:
        ap.error("bag is required for image-based evaluation")
    if cv2 is None:
        raise RuntimeError("OpenCV is required")
    # Imported lazily so --help and pure geometry tests do not require ROS.
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    xyz, _, pcd_meta = read_pcd(args.pcd)
    poses = PoseSeries.from_tum(args.tum)
    cam = parse_calibration(args.calib, args.scale)
    T_il = np.eye(4)
    T_il[:3, 3] = args.t_il
    T_ic = apply_tic_il(load_tic(args.fast_calib), T_il)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    images = []
    seen = 0
    while reader.has_next() and len(images) < args.max_images:
        topic, data, _ = reader.read_next()
        if topic != args.image_topic:
            continue
        msg = deserialize_message(data, Image)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if args.start_time is not None and stamp < args.start_time:
            continue
        if args.end_time is not None and stamp > args.end_time:
            break
        if seen % args.image_step != 0:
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
            image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        else:
            raise ValueError(f"unsupported image encoding {msg.encoding}")
        if args.image_model == "undistorted" and np.any(cam["dist"] != 0):
            # Match LIVMapper::img_cbk: full-resolution K/D maps are initialized
            # from the scaled camera, then the half-size raw image is remapped.
            image = cv2.undistort(image, cam["K"], cam["dist"], None, cam["K"])
        if image.shape[1] != cam["width"] or image.shape[0] != cam["height"]:
            image = cv2.resize(image, (cam["width"], cam["height"]),
                               interpolation=cv2.INTER_AREA)
        images.append((stamp, len(images), image.copy()))
    result = evaluate_points(xyz, images, poses, T_ic, cam, args.image_offset,
                            args.pose_mode, args.occlusion_tol, args.max_points,
                            seed=args.seed, patch_size=args.patch_size,
                            image_model=args.image_model,
                            pose_max_gap=args.pose_max_gap)
    result["inputs"] = {
        "pcd": str(args.pcd), "pcd_sha256": hash_file(args.pcd),
        "pcd_meta": pcd_meta, "tum": str(args.tum), "tum_sha256": hash_file(args.tum),
        "calib": str(args.calib), "calib_sha256": hash_file(args.calib),
        "fast_calib": str(args.fast_calib),
        "fast_calib_sha256": hash_file(args.fast_calib),
        "bag": str(args.bag), "image_topic": args.image_topic,
        "image_step": args.image_step, "max_images": args.max_images,
        "start_time": args.start_time, "end_time": args.end_time,
        "image_offset": args.image_offset, "pose_mode": args.pose_mode,
        "pose_max_gap": args.pose_max_gap, "image_model": args.image_model,
        "occlusion_tol": args.occlusion_tol, "max_points": args.max_points,
        "seed": args.seed, "patch_size": args.patch_size, "scale": args.scale,
        "T_il": T_il.tolist(),
        "point_frame": "world points already transformed with T_il; T_ic includes same T_il",
        "camera": {k: cam[k].tolist() if isinstance(cam[k], np.ndarray) else cam[k]
                   for k in ("K", "dist", "width", "height", "scale")},
        "T_ic": T_ic.tolist(),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2))
    if result["patches"]:
        import csv
        with (args.out.parent / "patch_metrics.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(result["patches"][0]))
            writer.writeheader(); writer.writerows(result["patches"])
    print(json.dumps(result["summary"], indent=2))
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
