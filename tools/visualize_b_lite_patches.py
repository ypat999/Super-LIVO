#!/usr/bin/env python3
"""Offline B-Lite photometric patch audit visualization.

The current audit CSVs contain world points and residual/cost summaries, but
not per-patch before/after uv or sample offsets.  This tool therefore always
writes honest recorded-residual diagnostics.  When states, calibration, a TUM
trajectory and a bag image are available, it can additionally reconstruct an
*approximate* current-image source pose and propagate the fixed host->source
relative motion through the saved before/after host states.  Those markers are
explicitly labelled approximate; they are not presented as saved exact uv.

The tool is read-only with respect to the SLAM run and never reads PCD files.

Example:
  python3 tools/visualize_b_lite_patches.py \
    --run /path/to/run \
    --output /path/to/visualizations/bright_short_segment \
    --dataset-label Bright --max-frames 3
"""

from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import re
import sys
import textwrap
from functools import lru_cache
from pathlib import Path
from typing import Any, Iterable

import numpy as np

SCHEMA_VERSION = "b_lite_patch_visualization_v1"
DEFAULT_SEED = 20261215
PROJECTION_MARGIN_PX = 3.0
GEOMETRIC_VALIDATION_WARN_PX = 5.0

MANIFEST_FIELDS = [
    "schema_version",
    "dataset_label",
    "run_id",
    "lio_frame",
    "image_id",
    "anchor_id",
    "source_frame",
    "map_epoch",
    "observation_kind",
    "update_role",
    "record_category",
    "selection_stratum",
    "selection_reason",
    "fixed_sample",
    "selection_rank",
    "png",
    "image_available",
    "image_topic",
    "image_header_stamp",
    "image_target_header_stamp",
    "image_header_error_s",
    "image_target_time_source",
    "image_width_px",
    "image_height_px",
    "calibration_width_px",
    "calibration_height_px",
    "image_calibration_scale_consistent",
    "image_rectification",
    "exact_sample_file",
    "exact_sample_csv_sha256",
    "exact_sample_count",
    "exact_sample_record_present",
    "exact_before_after_uv",
    "p_w_available",
    "p_w_source",
    "p_w_x",
    "p_w_y",
    "p_w_z",
    "u_before",
    "v_before",
    "u_after",
    "v_after",
    "uv_before_recorded",
    "uv_after_recorded",
    "uv_origin",
    "before_projection_valid",
    "after_projection_valid",
    "before_projection_reason",
    "after_projection_reason",
    "depth_before_m",
    "depth_after_m",
    "projection_provenance",
    "projection_blocked_reason",
    "source_stamp",
    "host_stamp",
    "source_tum_bracket_dt_s",
    "source_tum_query_error_s",
    "projection_validation_n",
    "projection_validation_median_px",
    "projection_validation_p95_px",
    "projection_validation_max_px",
    "projection_validation_status",
    "states_before_available",
    "states_after_available",
    "sample_count",
    "reference_mean",
    "current_mean",
    "training_rms",
    "gradient_mean",
    "sum_innovation_nis",
    "training_accepted",
    "before_valid",
    "after_valid",
    "paired",
    "before_reason",
    "after_reason",
    "before_sse",
    "after_sse",
    "before_weighted_cost",
    "after_weighted_cost",
    "before_rms_from_sse",
    "after_rms_from_sse",
    "before_center_current_gray",
    "after_center_current_gray",
    "before_center_residual",
    "after_center_residual",
    "sse_delta_after_minus_before",
    "sse_improvement_ratio",
    "exposure_gain",
    "exposure_bias",
    "summary_applied",
    "summary_shadow",
    "summary_accepted",
    "summary_rolled_back",
    "after_state",
    "after_state_semantics",
    "summary_reason",
    "summary_photo_candidates",
    "summary_photo_accepted",
    "summary_photo_rejected",
    "initial_photometric_cost",
    "final_photometric_cost",
    "candidate_photometric_cost",
    "final_cost_at_restored_state",
    "runtime_source_stamp",
    "runtime_source_query_error_s",
    "runtime_reason",
    "patch_csv",
    "holdout_csv",
    "summary_csv",
    "states_csv",
    "source_row_key",
    "source_csv_sha256",
    "missing_fr6_fields",
    "warnings",
]


def fnum(row: dict[str, str] | None, key: str) -> float | None:
    if not row or key not in row:
        return None
    text = row.get(key, "")
    if text is None or text == "":
        return None
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def inum(row: dict[str, str] | None, key: str) -> int | None:
    value = fnum(row, key)
    return None if value is None else int(value)


def sval(row: dict[str, str] | None, key: str) -> str:
    return (row or {}).get(key, "") or ""


def bool_int(value: Any) -> int:
    return 1 if value else 0


def stable_hash(*parts: Any, seed: int = DEFAULT_SEED) -> str:
    text = "|".join(str(p) for p in parts)
    return hashlib.sha256(f"{seed}|{text}".encode("utf-8")).hexdigest()


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


@lru_cache(maxsize=64)
def sha256_file(path_string: str) -> str:
    digest = hashlib.sha256()
    with Path(path_string).open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def one_summary(path: Path | None) -> dict[str, str]:
    if not path or not path.is_file():
        return {}
    rows = read_csv(path)
    return rows[-1] if rows else {}


def so3_exp(phi: Iterable[float]) -> np.ndarray:
    v = np.asarray(list(phi), dtype=np.float64)
    theta = float(np.linalg.norm(v))
    if theta < 1e-12:
        return np.eye(3)
    k = np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
        dtype=np.float64,
    )
    return (
        np.eye(3)
        + math.sin(theta) / theta * k
        + (1.0 - math.cos(theta)) / (theta * theta) * (k @ k)
    )


def quaternion_to_matrix(q_xyzw: Iterable[float]) -> np.ndarray | None:
    x, y, z, w = np.asarray(list(q_xyzw), dtype=np.float64)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1e-12:
        return None
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quaternion_slerp(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    q0 = np.asarray(q0, dtype=np.float64)
    q1 = np.asarray(q1, dtype=np.float64)
    q0 /= np.linalg.norm(q0)
    q1 /= np.linalg.norm(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        q = (1.0 - alpha) * q0 + alpha * q1
        return q / np.linalg.norm(q)
    theta0 = math.acos(dot)
    theta = theta0 * alpha
    sin0 = math.sin(theta0)
    return (math.sin(theta0 - theta) / sin0) * q0 + (math.sin(theta) / sin0) * q1


def rotation_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    R = a.T @ b
    cosine = (float(np.trace(R)) - 1.0) * 0.5
    # atan2(norm(vee(R-R^T))/2, cos(theta)) remains accurate near zero,
    # where acos(trace-derived cos(theta)) amplifies roundoff.
    sine = float(np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])) * 0.5
    return math.degrees(math.atan2(sine, cosine))


def project_world(
    pose_R: np.ndarray,
    pose_p: np.ndarray,
    p_w: np.ndarray,
    rcl: np.ndarray,
    pcl: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    width: int,
    height: int,
    margin: float = 0.0,
) -> dict[str, Any]:
    """Same transform as C++ projectWorldPoint: p_c=Rcl R_wb^T(p_w-p_wb)+Pcl."""
    p_c = rcl @ (pose_R.T @ (p_w - pose_p)) + pcl
    z = float(p_c[2])
    result: dict[str, Any] = {
        "uv": None,
        "depth": z if math.isfinite(z) else None,
        "valid": False,
        "reason": "",
    }
    if not np.all(np.isfinite(p_c)) or z <= 1e-3:
        result["reason"] = "BEHIND_CAMERA_OR_INVALID_DEPTH"
        return result
    uv = np.array(
        [fx * p_c[0] / z + cx, fy * p_c[1] / z + cy], dtype=np.float64
    )
    result["uv"] = uv
    if not np.all(np.isfinite(uv)):
        result["reason"] = "NON_FINITE_PROJECTION"
    elif (
        uv[0] < margin
        or uv[1] < margin
        or uv[0] >= width - margin
        or uv[1] >= height - margin
    ):
        result["reason"] = "OUTSIDE_IMAGE"
    else:
        result["valid"] = True
    return result


class TumPoses:
    def __init__(self, path: Path):
        self.path = path
        self.rows: list[tuple[float, np.ndarray, np.ndarray]] = []
        if path.is_file():
            with path.open("r", encoding="utf-8") as handle:
                for line in handle:
                    if not line.strip() or line.startswith("#"):
                        continue
                    parts = line.split()
                    if len(parts) != 8:
                        continue
                    try:
                        values = [float(v) for v in parts]
                    except ValueError:
                        continue
                    q = quaternion_to_matrix(values[4:8])
                    if q is None or not all(math.isfinite(v) for v in values[1:4]):
                        continue
                    self.rows.append((values[0], np.array(values[1:4]), q))
        self.rows.sort(key=lambda row: row[0])
        self.times = [row[0] for row in self.rows]

    def source_at(self, stamp: float) -> dict[str, Any]:
        if not self.rows:
            return {"pose": None, "reason": "TUM_UNAVAILABLE", "error": None}
        if stamp < self.times[0] or stamp > self.times[-1]:
            endpoint = self.times[0] if stamp < self.times[0] else self.times[-1]
            error = abs(stamp - endpoint)
            if error > 0.02:
                return {
                    "pose": None,
                    "reason": "TUM_OUTSIDE_TRAJECTORY",
                    "error": error,
                }
            _, p, R = self.rows[0] if stamp < self.times[0] else self.rows[-1]
            return {
                "pose": (R, p),
                "reason": "TUM_ENDPOINT_SNAP",
                "error": error,
                "bracket_dt_s": 0.0,
            }
        index = bisect.bisect_right(self.times, stamp)
        if index == 0:
            index = 1
        if index >= len(self.rows):
            index = len(self.rows) - 1
        t0, p0, R0 = self.rows[index - 1]
        t1, p1, R1 = self.rows[index]
        dt = t1 - t0
        alpha = 0.0 if dt <= 1e-12 else min(1.0, max(0.0, (stamp - t0) / dt))
        # Slerp quaternions directly for the source orientation.  Convert the
        # matrices back to xyzw only at this offline interpolation boundary.
        q0 = matrix_to_quaternion(R0)
        q1 = matrix_to_quaternion(R1)
        q = quaternion_slerp(q0, q1, alpha)
        return {
            "pose": (quaternion_to_matrix(q), p0 * (1.0 - alpha) + p1 * alpha),
            "reason": "APPROXIMATE_TUM_INTERPOLATION",
            "error": 0.0,
            "bracket_dt_s": dt,
        }


def matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """Return xyzw; robust branch used only for trajectory interpolation."""
    trace = float(np.trace(R))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


class Calibration:
    def __init__(self) -> None:
        self.values: dict[str, Any] = {}
        self.sources: dict[str, str] = {}

    def apply_file(self, path: Path) -> None:
        text = path.read_text(encoding="utf-8", errors="replace")
        scale = 1.0
        for raw in text.splitlines():
            line = raw.strip()
            if line.startswith("#") or ":" not in line:
                continue
            key, value = line.split(":", 1)
            key = key.strip()
            if key.split(".")[-1] in {"cam_scale", "image_scale"}:
                try:
                    scale = float(value.split("#", 1)[0].strip())
                except ValueError:
                    pass
        logical_lines: list[str] = []
        pending = ""
        for raw in text.splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            pending = f"{pending} {line}".strip() if pending else line
            if pending.count("[") <= pending.count("]"):
                logical_lines.append(pending)
                pending = ""
        if pending:
            logical_lines.append(pending)
        for line in logical_lines:
            if ":" not in line:
                continue
            key, raw_value = line.split(":", 1)
            leaf = key.strip().split(".")[-1]
            value = raw_value.strip()
            mapping = {
                "cam_fx": "fx",
                "cam_fy": "fy",
                "cam_cx": "cx",
                "cam_cy": "cy",
                "cam_width": "width",
                "cam_height": "height",
                "cam_d0": "d0",
                "cam_d1": "d1",
                "cam_d2": "d2",
                "cam_d3": "d3",
                "fx": "fx",
                "fy": "fy",
                "cx": "cx",
                "cy": "cy",
                "width": "width",
                "height": "height",
                "Rcl": "Rcl",
                "Pcl": "Pcl",
                "img_time_offset": "image_offset",
                "image_topic": "image_topic",
            }
            if leaf not in mapping or value == "":
                continue
            target = mapping[leaf]
            try:
                if target in {"Rcl", "Pcl"}:
                    values = [float(v) for v in re.findall(r"[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?", value)]
                    if len(values) != (9 if target == "Rcl" else 3):
                        continue
                    parsed: Any = np.asarray(values, dtype=np.float64)
                elif target == "image_topic":
                    parsed = value.strip().strip("'\"")
                else:
                    parsed = float(value)
                    if leaf.startswith("cam_") and target in {"fx", "fy", "cx", "cy", "width", "height"}:
                        parsed *= scale
                    if target in {"width", "height"}:
                        parsed = int(parsed)
            except ValueError:
                continue
            self.values[target] = parsed
            self.sources[target] = str(path)

    def apply_bright_defaults(self) -> None:
        # These are the actual C++ defaults in visual_b_lite_app.cpp.  They
        # are only auto-applied for Bright-labelled runs and never represented
        # as values snapshotted from the run.
        defaults = {
            "Rcl": np.array(
                [
                    0.00610193,
                    -0.999863,
                    -0.0154172,
                    -0.00615449,
                    0.0153796,
                    -0.999863,
                    0.999962,
                    0.00619598,
                    -0.0060598,
                ]
            ),
            "Pcl": np.array([0.0194384, 0.104689, -0.0251952]),
            "image_offset": 0.1,
        }
        for key, value in defaults.items():
            if key not in self.values:
                self.values[key] = value
                self.sources[key] = "C++ source default (not run snapshot)"

    @property
    def projection_ready(self) -> bool:
        keys = {"fx", "fy", "cx", "cy", "width", "height", "Rcl", "Pcl"}
        return keys.issubset(self.values) and self.values["width"] > 0

    def project(self, R: np.ndarray, p: np.ndarray, p_w: np.ndarray, margin: float = 0.0):
        return project_world(
            R,
            p,
            p_w,
            self.values["Rcl"].reshape(3, 3),
            self.values["Pcl"],
            self.values["fx"],
            self.values["fy"],
            self.values["cx"],
            self.values["cy"],
            self.values["width"],
            self.values["height"],
            margin,
        )


def load_calibration(run: Path, dataset_label: str, visual_config: Path | None) -> Calibration:
    calib = Calibration()
    label = dataset_label.lower()
    repo_config = Path(__file__).resolve().parents[1] / "solution_b_lite" / "super_livo_visual_b_lite" / "config"
    layers: list[Path] = []
    if not visual_config and repo_config.is_dir():
        # Repository presets are fallback defaults, never override values
        # snapshotted with the run.  Only auto-apply a preset whose filename
        # shares a dataset-label token.
        tokens = [t for t in re.split(r"[^a-z0-9]+", label) if len(t) >= 3]
        for path in sorted(repo_config.glob("visual_lite_*.yaml")):
            if tokens and any(token in path.name.lower() for token in tokens):
                layers.append(path)
    if not visual_config:
        layers.extend(sorted(run.glob("*visual*.yaml")))
    camera = run / "camera.yaml"
    if camera.is_file():
        layers.append(camera)
    if visual_config:
        layers.append(visual_config)
    for path in layers:
        if path.is_file():
            calib.apply_file(path)
    if "bright" in label:
        calib.apply_bright_defaults()
    # For non-Bright data without an explicit/run-snapshot offset, do not
    # guess the C++ 0.1 default.  Image lookup then reports unavailable.
    return calib


def discover_frames(run: Path) -> dict[int, dict[str, Path]]:
    audit = run / "visual_audit"
    if not audit.is_dir():
        raise ValueError(f"visual_audit directory not found: {audit}")
    frames: dict[int, dict[str, Path]] = {}
    patterns = {
        "patch": "*_photometric_patches.csv",
        "holdout": "*_photometric_holdout.csv",
        "training_samples": "*_photometric_samples.csv",
        "holdout_samples": "*_holdout_samples.csv",
        "summary": "*_summary.csv",
        "states": "*_states.csv",
        "observations": "*_observations.csv",
    }
    for kind, pattern in patterns.items():
        for path in audit.glob(pattern):
            match = re.match(r"f(\d+)_", path.name)
            if match:
                frames.setdefault(int(match.group(1)), {})[kind] = path
    return frames


def outside_reason(reason: str) -> bool:
    return "OUTSIDE_IMAGE" in reason or "OUTSIDE" in reason and "IMAGE" in reason


def classify_record(kind: str, row: dict[str, str]) -> str:
    if kind == "holdout":
        before_reason = sval(row, "before_reason")
        after_reason = sval(row, "after_reason")
        if outside_reason(before_reason) or outside_reason(after_reason):
            return "outside"
        if inum(row, "paired") != 1:
            return "rejected"
        before = fnum(row, "before_sse")
        after = fnum(row, "after_sse")
        if before is None or after is None:
            return "unchanged"
        if after + 1e-12 < before:
            return "improved"
        if before + 1e-12 < after:
            return "worsened"
        return "unchanged"
    reason = sval(row, "rejection_reason")
    if inum(row, "accepted") == 1:
        return "accepted"
    if outside_reason(reason):
        return "outside"
    return "rejected"


def inspect_frame(
    frame: int, paths: dict[str, Path], runtime: dict[str, str]
) -> dict[str, Any]:
    summary = one_summary(paths.get("summary"))
    patch_rows = read_csv(paths["patch"]) if "patch" in paths else []
    holdout_rows = read_csv(paths["holdout"]) if "holdout" in paths else []
    counts: dict[str, int] = {}
    for kind, rows in (("training", patch_rows), ("holdout", holdout_rows)):
        for row in rows:
            category = classify_record(kind, row)
            counts[category] = counts.get(category, 0) + 1
    rolled_back = inum(summary, "rolled_back") == 1 or "ROLLED_BACK" in sval(summary, "reason")
    if rolled_back:
        counts["rollback"] = max(1, counts.get("rollback", 0) + 1)
    return {
        "frame": frame,
        "paths": paths,
        "summary": summary,
        "runtime": runtime,
        "counts": counts,
        "categories": set(counts),
        "rolled_back": rolled_back,
        "n_training": len(patch_rows),
        "n_holdout": len(holdout_rows),
    }


def select_frames(
    frames: dict[int, dict[str, Any]], max_frames: int, seed: int
) -> tuple[list[int], dict[int, str], dict[str, int]]:
    available: dict[str, int] = {}
    for info in frames.values():
        for category, count in info["counts"].items():
            available[category] = available.get(category, 0) + count
    selected: list[int] = []
    reasons: dict[int, str] = {}

    def choose_hash(candidates: Iterable[int], purpose: str) -> None:
        ranked = sorted(
            candidates,
            key=lambda f: stable_hash(f, purpose, seed=seed),
        )
        if ranked:
            frame = ranked[0]
            selected.append(frame)
            reasons[frame] = purpose

    remaining = set(frames)
    if available.get("rollback", 0) and len(selected) < max_frames:
        # Prefer a post-update cost/validation rollback, which has a candidate
        # update to inspect.  A fixed-patch-invalid rollback is still a valid
        # failure case but should not crowd it out when both exist.
        validation_rollbacks = [
            f for f in remaining
            if frames[f]["rolled_back"]
            and "POST_UPDATE_VALIDATION_FAILED" in sval(frames[f]["summary"], "reason")
        ]
        choose_hash(validation_rollbacks, "post_update_validation_rollback")
        if not selected:
            choose_hash([f for f in remaining if frames[f]["rolled_back"]], "rollback")
        remaining.difference_update(selected)

    uncovered = {"improved", "worsened", "outside", "rejected"}
    while len(selected) < max_frames:
        covered: set[str] = set()
        for frame in selected:
            covered.update(frames[frame]["categories"])
        needed = uncovered - covered
        if not needed:
            break
        best_frame = None
        best_key = None
        for frame in remaining:
            new = len(needed & frames[frame]["categories"])
            if new == 0:
                continue
            category_volume = sum(
                min(frames[frame]["counts"].get(c, 0), 1000) for c in needed
            )
            key = (-new, -category_volume, stable_hash(frame, "coverage", seed=seed))
            if best_key is None or key < best_key:
                best_key, best_frame = key, frame
        if best_frame is None:
            break
        selected.append(best_frame)
        reasons[best_frame] = "category_coverage"
        remaining.discard(best_frame)

    while len(selected) < max_frames and remaining:
        # A deterministic frame outside the special-case coverage set acts as
        # the fixed/background sample.  Hash ordering is stable across runs.
        frame = min(remaining, key=lambda f: stable_hash(f, "fixed_frame", seed=seed))
        selected.append(frame)
        reasons[frame] = "fixed_background_frame"
        remaining.discard(frame)

    return selected, reasons, available


def representative_key(kind: str, category: str, row: dict[str, str], seed: int) -> tuple:
    anchor = sval(row, "anchor_id")
    if category in {"improved", "worsened"}:
        before = fnum(row, "before_sse")
        after = fnum(row, "after_sse")
        delta = abs((after - before)) if before is not None and after is not None else -1.0
        return (-delta, stable_hash(kind, anchor, row.get("source_frame"), seed=seed))
    if category in {"outside", "rejected"}:
        return (
            sval(row, "rejection_reason") + sval(row, "before_reason") + sval(row, "after_reason"),
            stable_hash(kind, anchor, row.get("source_frame"), seed=seed),
        )
    return (stable_hash(kind, anchor, row.get("source_frame"), seed=seed),)


def choose_samples(
    info: dict[str, Any], per_frame: int, seed: int, reserved_rollback: bool,
    eligible: Any | None = None,
) -> list[tuple[str, dict[str, str], str, int]]:
    candidates: list[tuple[str, dict[str, str], str]] = []
    for kind, filename in (("training", "patch"), ("holdout", "holdout")):
        path = info["paths"].get(filename)
        if not path:
            continue
        for row in read_csv(path):
            candidates.append((kind, row, classify_record(kind, row)))
    if not candidates:
        return []

    def identity(item: tuple[str, dict[str, str], str]) -> str:
        kind, row, _ = item
        return f"{kind}:{sval(row, 'anchor_id')}:{sval(row, 'source_frame')}"

    fixed = min(candidates, key=lambda item: stable_hash(identity(item), "fixed_sample", seed=seed))
    chosen: list[tuple[str, dict[str, str], str, int]] = []
    chosen_ids: set[str] = set()

    def add(item: tuple[str, dict[str, str], str], stratum: str) -> bool:
        ident = identity(item)
        if ident in chosen_ids or len(chosen) >= per_frame:
            return False
        kind, row, category = item
        if eligible is not None and not eligible(kind, row):
            return False
        chosen.append((kind, row, stratum, 1 if stratum == "fixed_hash" else 0))
        chosen_ids.add(ident)
        return True

    # Reserve one deterministic non-cherry-picked sample. If it lacks complete
    # exact UV under --require-exact-uv, take the next eligible deterministic
    # candidate rather than disabling filtering or looping forever.
    fixed_order = sorted(candidates,
                         key=lambda item: stable_hash(identity(item), "fixed_sample", seed=seed))
    for item in fixed_order:
        if add(item, "fixed_hash"):
            break

    order = ["improved", "worsened", "outside", "rejected", "unchanged", "accepted"]
    if reserved_rollback and info["rolled_back"]:
        # Put one rollback representative first among the category picks.
        rollback_item = min(
            candidates,
            key=lambda item: stable_hash(identity(item), "rollback_sample", seed=seed),
        )
        add(rollback_item, "rollback")

    by_category: dict[str, list[tuple[str, dict[str, str], str]]] = {}
    for item in candidates:
        by_category.setdefault(item[2], []).append(item)
    for category, items in by_category.items():
        items.sort(key=lambda item: representative_key(item[0], category, item[1], seed))

    progress = True
    while len(chosen) < per_frame and progress:
        progress = False
        for category in order:
            if len(chosen) >= per_frame:
                break
            items = by_category.get(category, [])
            for item in items:
                ident = identity(item)
                if ident not in chosen_ids and add(item, category):
                    progress = True
                    break
    if len(chosen) < per_frame:
        for item in sorted(candidates, key=lambda x: stable_hash(identity(x), "fill", seed=seed)):
            if len(chosen) >= per_frame:
                break
            add(item, item[2])
    return chosen


def load_states(path: Path | None) -> dict[str, np.ndarray]:
    if not path or not path.is_file():
        return {}
    states: dict[str, np.ndarray] = {}
    for row in read_csv(path):
        values = sval(row, "x18").split(";")
        if len(values) < 6:
            continue
        try:
            x = np.array([float(v) for v in values[:6]], dtype=np.float64)
        except ValueError:
            continue
        if np.all(np.isfinite(x)):
            states[sval(row, "stage")] = x
    return states


class BagImageReader:
    def __init__(self, bag: Path, topic: str | None):
        from rosbags.rosbag2 import Reader
        from rosbags.typesys import Stores, get_typestore

        self.reader = Reader(str(bag))
        self.reader.open()
        self.typestore = get_typestore(Stores.ROS2_HUMBLE)
        connections = list(self.reader.connections)
        image_connections = [
            c for c in connections if c.msgtype in {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}
        ]
        if topic:
            image_connections = [c for c in image_connections if c.topic == topic]
        elif not any(c.topic == "/left_camera/image" for c in image_connections):
            # Prefer a left-facing raw/image topic when several exist.
            image_connections.sort(key=lambda c: (0 if "left" in c.topic else 1, c.topic))
        else:
            image_connections = [c for c in image_connections if c.topic == "/left_camera/image"]
        if not image_connections:
            raise ValueError(f"no camera image topic found in {bag}")
        self.connections = image_connections[:1]
        self.topic = self.connections[0].topic
        self.msgtype = self.connections[0].msgtype
        # Converted bags may retain wall-clock recording timestamps while
        # sensor headers use a different clock (for example Retail: log=2022,
        # header=2000). Reader.messages(start/stop) filters the former, so a
        # header-time query in that domain would incorrectly return no image.
        # Detect the offset from the first image and fall back to header-space
        # selection only when the domains are materially inconsistent.
        self.log_to_header_offset_s: float | None = None
        self.header_log_index: list[tuple[float, int]] | None = None
        self._detect_timestamp_domain()

    def _detect_timestamp_domain(self) -> None:
        for conn, log_ns, raw in self.reader.messages(connections=self.connections):
            msg = self.typestore.deserialize_cdr(raw, conn.msgtype)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.log_to_header_offset_s = stamp - log_ns * 1e-9
            if abs(self.log_to_header_offset_s) > 2.0:
                self.header_log_index = []
                for c, log_ns, raw_all in self.reader.messages(connections=self.connections):
                    m = self.typestore.deserialize_cdr(raw_all, c.msgtype)
                    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                    self.header_log_index.append((t, log_ns))
            return

    def close(self) -> None:
        self.reader.close()

    def fetch(self, target_header_stamp: float | None) -> dict[str, Any]:
        if target_header_stamp is None:
            return {"available": False, "reason": "IMAGE_TARGET_TIME_UNAVAILABLE"}
        # If log and header clocks agree, translate to log time only by the
        # measured constant offset. Otherwise scan image headers and stop once
        # beyond the query window; do not pass header time as a log-time bound.
        offset = self.log_to_header_offset_s or 0.0
        log_domain_aligned = abs(offset) <= 2.0
        for window_s in (0.25, 2.0):
            best = None
            best_error = None
            best_stamp = None
            if self.header_log_index is not None:
                import bisect
                times = [item[0] for item in self.header_log_index]
                i = bisect.bisect_left(times, target_header_stamp)
                candidates = self.header_log_index[max(0, i-2):min(len(times), i+3)]
                if candidates:
                    log_start = int(min(x[1] for x in candidates) - 1)
                    log_stop = int(max(x[1] for x in candidates) + 1)
                    for conn, _log_ns, raw in self.reader.messages(
                        connections=self.connections, start=log_start, stop=log_stop
                    ):
                        msg = self.typestore.deserialize_cdr(raw, conn.msgtype)
                        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                        error = abs(stamp - target_header_stamp)
                        if error <= window_s and (best_error is None or error < best_error):
                            best, best_error, best_stamp = msg, error, stamp
            else:
                query_center = target_header_stamp - offset
                start = int((query_center - window_s) * 1e9)
                stop = int((query_center + window_s) * 1e9)
                for conn, _timestamp_ns, raw in self.reader.messages(
                    connections=self.connections, start=start, stop=stop
                ):
                    msg = self.typestore.deserialize_cdr(raw, conn.msgtype)
                    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                    error = abs(stamp - target_header_stamp)
                    if best_error is None or error < best_error:
                        best = msg
                        best_error = error
                        best_stamp = stamp
            if best is not None and best_error is not None and best_error <= 0.08:
                image = decode_image(best, self.msgtype)
                if image is None:
                    return {"available": False, "reason": "UNSUPPORTED_IMAGE_ENCODING"}
                return {
                    "available": True,
                    "image": image,
                    "topic": self.topic,
                    "header_stamp": best_stamp,
                    "target_header_stamp": target_header_stamp,
                    "header_error_s": best_error,
                    "reason": "",
                }
        return {"available": False, "reason": "NO_IMAGE_NEAR_TARGET_HEADER_TIME"}


def decode_image(msg: Any, msgtype: str) -> np.ndarray | None:
    import cv2

    if msgtype == "sensor_msgs/msg/CompressedImage":
        buffer = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        image = cv2.imdecode(buffer, cv2.IMREAD_GRAYSCALE)
        return image
    encoding = str(msg.encoding).lower()
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    height, width, step = int(msg.height), int(msg.width), int(msg.step)
    if data.size < height * step:
        return None
    rows = data[: height * step].reshape(height, step)
    if encoding in {"mono8", "8uc1"}:
        return rows[:, :width].copy()
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(encoding)
    if channels is None:
        return None
    color = rows[:, : width * channels].reshape(height, width, channels)
    if encoding == "rgb8":
        return color
    if encoding == "bgr8":
        return color[:, :, ::-1].copy()
    if encoding == "rgba8":
        return color[:, :, :3].copy()
    return color[:, :, 2::-1].copy()


def undistort_image(image: np.ndarray, calib: Calibration) -> tuple[np.ndarray, str]:
    values = calib.values
    if not all(k in values for k in ("fx", "fy", "cx", "cy", "width", "height")):
        return image, "raw_intrinsics_incomplete"
    distortion = np.array(
        [values.get("d0", 0.0), values.get("d1", 0.0), values.get("d2", 0.0), values.get("d3", 0.0)],
        dtype=np.float64,
    )
    if not np.any(distortion):
        return image, "pinhole_no_distortion"
    import cv2

    K = np.array(
        [[values["fx"], 0.0, values["cx"]], [0.0, values["fy"], values["cy"]], [0.0, 0.0, 1.0]]
    )
    map1, map2 = cv2.initUndistortRectifyMap(
        K,
        distortion,
        None,
        K,
        (values["width"], values["height"]),
        cv2.CV_32FC1,
    )
    return cv2.remap(image, map1, map2, cv2.INTER_LINEAR), "undistorted_k1_k2_p1_p2"


def geometric_validation(
    path: Path | None,
    source_pose: tuple[np.ndarray, np.ndarray],
    calib: Calibration,
) -> dict[str, Any]:
    result: dict[str, Any] = {
        "n": 0,
        "median_px": None,
        "p95_px": None,
        "max_px": None,
        "status": "no_geometric_observations",
        "errors": [],
    }
    if not path or not path.is_file() or not calib.projection_ready:
        return result
    R, p = source_pose
    errors: list[float] = []
    for row in read_csv(path):
        p_w = np.array([fnum(row, f"p_w_{axis}") for axis in ("x", "y", "z")])
        u_pred, v_pred = fnum(row, "u_pred"), fnum(row, "v_pred")
        if not np.all(np.isfinite(p_w)) or u_pred is None or v_pred is None:
            continue
        projected = calib.project(R, p, p_w, 0.0)
        if projected["uv"] is None:
            continue
        errors.append(float(np.linalg.norm(projected["uv"] - np.array([u_pred, v_pred]))))
    if not errors:
        return result
    array = np.asarray(errors)
    result.update(
        n=len(errors),
        median_px=float(np.median(array)),
        p95_px=float(np.percentile(array, 95)),
        max_px=float(array.max()),
        errors=errors,
    )
    result["status"] = (
        "passed_fixed_5px_median_check"
        if result["median_px"] <= GEOMETRIC_VALIDATION_WARN_PX
        else "failed_fixed_5px_median_check_markers_disabled"
    )
    return result


def build_frame_geometry(
    info: dict[str, Any],
    calib: Calibration,
    tum: TumPoses | None,
) -> dict[str, Any]:
    geometry: dict[str, Any] = {
        "available": False,
        "host_before": None,
        "host_after": None,
        "relative": None,
        "source": None,
        "source_info": {},
        "validation": geometric_validation(None, (np.eye(3), np.zeros(3)), calib),
        "blocked": [],
    }
    if not calib.projection_ready:
        geometry["blocked"].append("camera_extrinsics_or_intrinsics_incomplete")
        return geometry
    states = load_states(info["paths"].get("states"))
    if "before" not in states or "after" not in states:
        geometry["blocked"].append("before_after_states_not_exported")
        return geometry
    if tum is None:
        geometry["blocked"].append("tum_unavailable")
        return geometry
    runtime = info["runtime"]
    source_stamp = fnum(runtime, "source_stamp")
    if source_stamp is None or source_stamp <= 0.0:
        geometry["blocked"].append("runtime_source_stamp_unavailable")
        return geometry
    source_info = tum.source_at(source_stamp)
    geometry["source_info"] = source_info
    if source_info.get("pose") is None:
        geometry["blocked"].append(source_info.get("reason", "source_pose_unavailable"))
        return geometry

    def host(x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return so3_exp(x[:3]), x[3:6]

    R_hb, p_hb = host(states["before"])
    R_ha, p_ha = host(states["after"])
    R_s, p_s = source_info["pose"]
    R_bs = R_hb.T @ R_s
    t_bs = R_hb.T @ (p_s - p_hb)

    def source_for_host(R_h: np.ndarray, p_h: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return R_h @ R_bs, p_h + R_h @ t_bs

    geometry.update(
        available=True,
        host_before=(R_hb, p_hb),
        host_after=(R_ha, p_ha),
        relative=(R_bs, t_bs),
        source=(R_s, p_s),
        source_for_host=source_for_host,
        source_before=source_for_host(R_hb, p_hb),
        source_after=source_for_host(R_ha, p_ha),
    )
    geometry["validation"] = geometric_validation(
        info["paths"].get("observations"), geometry["source_before"], calib
    )
    if geometry["validation"]["n"] and geometry["validation"]["median_px"] > GEOMETRIC_VALIDATION_WARN_PX:
        geometry["available"] = False
        geometry["blocked"].append("geometric_validation_failed")
    return geometry


def load_exact_sample_groups(
    paths: dict[str, Path], kind: str
) -> dict[tuple[int, int, int], list[dict[str, str]]]:
    path = paths.get("training_samples" if kind == "training" else "holdout_samples")
    if not path or not path.is_file():
        return {}
    groups: dict[tuple[int, int, int], list[dict[str, str]]] = {}
    for row in read_csv(path):
        key = (
            inum(row, "map_epoch") or 0,
            inum(row, "anchor_id") or 0,
            inum(row, "source_frame") or 0,
        )
        groups.setdefault(key, []).append(row)
    for rows in groups.values():
        rows.sort(key=lambda r: (
            inum(r, "observation_index") or 0,
            inum(r, "patch_index") or 0,
            inum(r, "sample_index") or 0,
        ))
    return groups


def exact_sample_center(
    rows: list[dict[str, str]] | None,
) -> tuple[dict[str, str] | None, list[dict[str, str]]]:
    if not rows:
        return None, []
    zero = [
        r for r in rows
        if fnum(r, "offset_u") == 0.0 and fnum(r, "offset_v") == 0.0
    ]
    center = zero[0] if zero else rows[0]
    return center, rows


def exact_saved_uv(row: dict[str, str], stage: str) -> tuple[float | None, float | None]:
    aliases = {
        "before": (("before_u", "before_v"), ("u_before", "v_before")),
        "after": (("after_u", "after_v"), ("u_after", "v_after")),
    }
    for pair in aliases[stage]:
        if pair[0] in row and pair[1] in row:
            return fnum(row, pair[0]), fnum(row, pair[1])
    return None, None


def p_w_from_row(row: dict[str, str]) -> np.ndarray | None:
    # Current patch tables use p_w_x/y/z.  Accept p_w_w_x/y/z as a forward-
    # compatible alias without guessing from anchor IDs.
    prefixes = ("p_w", "p_w_world")
    for prefix in prefixes:
        keys = (f"{prefix}_x", f"{prefix}_y", f"{prefix}_z")
        if all(key in row for key in keys):
            values = [fnum(row, key) for key in keys]
            if any(value is None for value in values):
                return None
            p_w = np.asarray(values, dtype=np.float64)
            return p_w if np.all(np.isfinite(p_w)) else None
    return None


def prepare_output(output: Path, overwrite: bool) -> None:
    manifest = output / "patch_visualization_manifest.json"
    if output.exists() and any(output.iterdir()) and not manifest.is_file() and not overwrite:
        raise SystemExit(f"output directory is non-empty and has no prior manifest: {output}")
    if manifest.is_file() and not overwrite:
        raise SystemExit(f"manifest exists; use --overwrite to regenerate this visualization: {manifest}")
    if overwrite and manifest.is_file():
        try:
            old = json.loads(manifest.read_text(encoding="utf-8"))
            for sample in old.get("samples", []):
                relative = sample.get("png")
                if not relative:
                    continue
                candidate = (output / relative).resolve()
                png_root = (output / "png").resolve()
                if candidate.is_relative_to(png_root) and candidate.is_file():
                    candidate.unlink()
        except (json.JSONDecodeError, OSError):
            pass
    (output / "png").mkdir(parents=True, exist_ok=True)


def fmt(value: Any, digits: int = 4) -> str:
    if value is None or value == "":
        return "n/a"
    if isinstance(value, float):
        if not math.isfinite(value):
            return "non-finite"
        return f"{value:.{digits}g}"
    return str(value)


def render_png(
    path: Path,
    row: dict[str, Any],
    image: np.ndarray | None,
    is_color: bool,
    crop_pixels: int,
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(18, 8.5), dpi=120)
    grid = fig.add_gridspec(2, 3, height_ratios=[2.15, 1.25], width_ratios=[1, 1, 1], hspace=0.28, wspace=0.18)
    axes = [fig.add_subplot(grid[0, 0]), fig.add_subplot(grid[0, 1])]
    overlay_ax = fig.add_subplot(grid[0, 2])
    stats_ax = fig.add_subplot(grid[1, 0])
    text_ax = fig.add_subplot(grid[1, 1:3])

    uv_origin = row.get("uv_origin") or "unavailable"
    approximate = uv_origin.startswith("approximate") or uv_origin == "mixed_recorded_and_approximate"
    for index, (stage, ax) in enumerate(zip(("before", "after"), axes)):
        uv = row.get(f"u_{stage}"), row.get(f"v_{stage}")
        recorded_stage = bool(row.get(f"uv_{stage}_recorded"))
        stage_source = "recorded" if recorded_stage else "approx" if uv[0] is not None else "unavailable"
        valid_flag = row.get(f"before_valid" if stage == "before" else "after_valid")
        if image is not None:
            if is_color:
                ax.imshow(image)
            else:
                ax.imshow(image, cmap="gray", vmin=0, vmax=255)
        else:
            ax.set_facecolor("#202020")
            ax.text(0.5, 0.58, "No source image\n(recorded diagnostics only)", ha="center", va="center", color="white", transform=ax.transAxes)
        can_plot = uv[0] is not None and uv[1] is not None and math.isfinite(uv[0]) and math.isfinite(uv[1])
        if image is not None and row.get("samples"):
            su, sv = [], []
            for sample in row["samples"]:
                u, v = fnum(sample, f"{stage}_u"), fnum(sample, f"{stage}_v")
                if u is not None and v is not None:
                    su.append(u)
                    sv.append(v)
            if su:
                ax.scatter(su, sv, s=10, c="#00e5ff" if stage == "before" else "#ffd400", alpha=0.55, linewidths=0)
        if can_plot and image is not None:
            h, w = image.shape[:2]
            if 0 <= uv[0] < w and 0 <= uv[1] < h:
                color = "#00e5ff" if stage == "before" else "#ffd400"
                ax.plot(uv[0], uv[1], marker="+", markersize=15, markeredgewidth=2.2, color=color)
                ax.plot(uv[0], uv[1], marker="o", markersize=18, markerfacecolor="none", markeredgewidth=1.0, color=color)
                ax.text(uv[0] + 5, uv[1] - 5, f"({uv[0]:.1f},{uv[1]:.1f})", color=color, fontsize=8)
        title = f"{stage.upper()} [{stage_source}]  uv={fmt(uv[0], 7)},{fmt(uv[1], 7)}"
        if row["observation_kind"] == "holdout":
            title += f"  valid={valid_flag}"
        elif stage == "before":
            title += f"  accepted={row['training_accepted']}"
        ax.set_title(title, fontsize=10)
        ax.set_xticks([])
        ax.set_yticks([])
        if image is None or not can_plot:
            reason = row.get(f"before_projection_reason" if stage == "before" else "after_projection_reason")
            blocked = row.get("projection_blocked_reason") or reason or "uv unavailable"
            ax.text(0.5, 0.08, textwrap.fill(str(blocked), 48), ha="center", va="center", color="#ff8a80", fontsize=8, transform=ax.transAxes)

    if image is not None:
        h, w = image.shape[:2]
        if is_color:
            overlay_ax.imshow(image)
        else:
            overlay_ax.imshow(image, cmap="gray", vmin=0, vmax=255)
        centers = []
        for stage, color in (("before", "#00e5ff"), ("after", "#ffd400")):
            if row.get("samples"):
                su, sv = [], []
                for sample in row["samples"]:
                    u, v = fnum(sample, f"{stage}_u"), fnum(sample, f"{stage}_v")
                    if u is not None and v is not None:
                        su.append(u)
                        sv.append(v)
                if su:
                    overlay_ax.scatter(su, sv, s=9, c=color, alpha=0.45, linewidths=0)
            u, v = row.get(f"u_{stage}"), row.get(f"v_{stage}")
            if u is not None and v is not None and math.isfinite(u) and math.isfinite(v) and 0 <= u < w and 0 <= v < h:
                centers.append((u, v))
                overlay_ax.plot(u, v, marker="+", markersize=16, markeredgewidth=2.0, color=color)
                overlay_ax.plot(u, v, marker="o", markersize=20, markerfacecolor="none", markeredgewidth=1.0, color=color)
        overlay_ax.set_title("OVERLAY  before=cyan / after=yellow", fontsize=10)
        overlay_ax.set_xticks([])
        overlay_ax.set_yticks([])
        if len(centers) < 2:
            overlay_ax.text(0.5, 0.08, "before/after uv incomplete; no synthetic marker", ha="center", transform=overlay_ax.transAxes, color="#ff8a80", fontsize=8)
        half = max(20.0, float(crop_pixels) / 2.0)
        if centers:
            cx = float(np.mean([p[0] for p in centers]))
            cy = float(np.mean([p[1] for p in centers]))
        else:
            cx, cy = w / 2.0, h / 2.0
        for ax in [*axes, overlay_ax]:
            ax.set_xlim(cx - half, cx + half)
            ax.set_ylim(cy + half, cy - half)
    else:
        overlay_ax.set_facecolor("#202020")
        overlay_ax.text(0.5, 0.5, "OVERLAY\nNo source image", ha="center", va="center", color="white", transform=overlay_ax.transAxes)
        overlay_ax.set_xticks([])
        overlay_ax.set_yticks([])

    kind = row["observation_kind"]
    if kind == "holdout":
        labels, values, colors = [], [], []
        for stage, color in (("before", "#00acc1"), ("after", "#fdd835")):
            rms = row.get(f"{stage}_rms_from_sse")
            if rms is not None:
                labels.append(stage)
                values.append(rms)
                colors.append(color)
        if values:
            stats_ax.bar(labels, values, color=colors)
            stats_ax.set_ylabel("RMS gray levels")
            stats_ax.set_title("Holdout RMS = sqrt(SSE/sample_count)", fontsize=9)
            for i, value in enumerate(values):
                stats_ax.text(i, value, f"{value:.3f}", ha="center", va="bottom", fontsize=9)
        else:
            stats_ax.text(0.5, 0.5, "No valid before/after RMS", ha="center", va="center", transform=stats_ax.transAxes)
            stats_ax.axis("off")
    else:
        labels, values = [], []
        for key, label in (("reference_mean", "reference"), ("current_mean", "current")):
            if row.get(key) is not None:
                labels.append(label)
                values.append(row[key])
        if values:
            stats_ax.bar(labels, values, color=["#546e7a", "#78909c"])
            stats_ax.set_ylabel("gray level")
            stats_ax.set_title(f"Training patch means; initial RMS={fmt(row.get('training_rms'))}", fontsize=9)
        else:
            stats_ax.axis("off")

    stats_ax.grid(axis="y", alpha=0.25)
    text_ax.axis("off")
    p_w = "missing (not exported)" if not row["p_w_available"] else ",".join(fmt(row[k], 7) for k in ("p_w_x", "p_w_y", "p_w_z"))
    lines = [
        f"frame={row['lio_frame']} image={row['image_id']} anchor={row['anchor_id']} source={row['source_frame']}",
        f"kind={kind}; role={row['update_role']}",
        f"stratum={row['selection_stratum']}; fixed={row['fixed_sample']}; map_epoch={row['map_epoch']}",
        f"p_w: {p_w}",
        f"depth before/after: {fmt(row['depth_before_m'])} / {fmt(row['depth_after_m'])} m",
        f"gain/bias: {fmt(row['exposure_gain'])} / {fmt(row['exposure_bias'])}",
        f"applied={row['summary_applied']} accepted={row['summary_accepted']} rolled_back={row['summary_rolled_back']}",
        f"summary: {row['summary_reason']}",
        f"patch before/after valid: {row['before_valid']}/{row['after_valid']} paired={row['paired']}",
        f"before/after rejection: {row['before_reason'] or row['patch_csv'] and ''} {row['after_reason']}",
        f"SSE delta={fmt(row['sse_delta_after_minus_before'])} ratio={fmt(row['sse_improvement_ratio'])}",
        f"projection: {uv_origin}; validation n={row['projection_validation_n']} median={fmt(row['projection_validation_median_px'])} px",
        f"missing FR-6 fields: {row['missing_fr6_fields'] or 'none'}",
        f"warning: {row['warnings'] or 'none'}",
    ]
    wrapped = []
    for line in lines:
        wrapped.extend(textwrap.wrap(line, width=62, subsequent_indent="  ") or [""])
    text_ax.text(0.0, 1.0, "\n".join(wrapped), va="top", ha="left", fontsize=8.1, family="monospace", transform=text_ax.transAxes)

    title = f"{row['dataset_label']} | f{row['lio_frame']} anchor {row['anchor_id']} source {row['source_frame']}"
    if approximate:
        title += "\nAPPROXIMATE TUM source / fixed relative motion — NOT saved exact before-after uv"
    elif uv_origin in {"recorded_exact", "recorded_sample_audit"}:
        title += "\nRecorded exact before/after uv (invalid/out-of-image points are not drawn)"
    else:
        title += "\nNo complete recorded before/after uv; partial/residual/status diagnostics only"
    fig.suptitle(title, fontsize=12, color="#b26a00" if approximate else "black")
    fig.savefig(path, format="png", bbox_inches="tight")
    plt.close(fig)


def load_runtime(run: Path) -> dict[int, dict[str, str]]:
    path = run / "runtime_frames.csv"
    if not path.is_file():
        return {}
    result = {}
    for row in read_csv(path):
        frame = inum(row, "frame")
        if frame is not None:
            result[frame] = row
    return result


def generate(args: argparse.Namespace) -> int:
    run = Path(args.run).expanduser().resolve()
    output = Path(args.output).expanduser().resolve()
    if not run.is_dir():
        raise SystemExit(f"run directory does not exist: {run}")
    if output == run or output.is_relative_to(run):
        raise SystemExit(f"output must be outside the read-only SLAM run directory: {output}")
    prepare_output(output, args.overwrite)

    runtime_by_frame = load_runtime(run)
    frames = {
        frame: inspect_frame(frame, paths, runtime_by_frame.get(frame, {}))
        for frame, paths in discover_frames(run).items()
    }
    if not frames:
        raise SystemExit("no photometric/holdout audit frames found")
    selected, selection_reasons, available_counts = select_frames(frames, args.max_frames, args.seed)
    calib = load_calibration(run, args.dataset_label, Path(args.visual_config).expanduser() if args.visual_config else None)
    tum = None if args.diagnostics_only else TumPoses(run / "lio.tum")

    bag_path = None
    if not args.no_images and not args.diagnostics_only:
        if args.bag:
            bag_path = Path(args.bag).expanduser()
        else:
            run_info = run / "run_info.txt"
            if run_info.is_file():
                match = re.search(r"^.*?BAG=(\S+)", run_info.read_text(encoding="utf-8", errors="replace"), re.MULTILINE)
                if match:
                    bag_path = Path(match.group(1))
    image_reader = None
    image_error = ""
    if bag_path is not None and bag_path.is_dir():
        try:
            image_reader = BagImageReader(bag_path, args.image_topic or calib.values.get("image_topic"))
        except Exception as exc:  # optional evidence source; diagnostics continue
            image_error = f"bag_image_reader_failed: {type(exc).__name__}: {exc}"
    elif bag_path is not None:
        image_error = f"bag_not_found: {bag_path}"

    samples: list[dict[str, Any]] = []
    frame_reports: list[dict[str, Any]] = []
    selected_candidate_rows = 0
    try:
        for selection_rank, frame in enumerate(selected):
            info = frames[frame]
            exact_groups = load_exact_sample_groups(info["paths"], "training")
            exact_holdout_groups = load_exact_sample_groups(info["paths"], "holdout")

            def has_complete_exact_uv(kind: str, row: dict[str, str]) -> bool:
                groups = exact_holdout_groups if kind == "holdout" else exact_groups
                key = (inum(row, "map_epoch") or 0,
                       inum(row, "anchor_id") or 0,
                       inum(row, "source_frame") or 0)
                center, _ = exact_sample_center(groups.get(key))
                if center is None:
                    return False
                b = exact_saved_uv(center, "before")
                a = exact_saved_uv(center, "after")
                return all(v is not None for pair in (b, a) for v in pair)

            chosen = choose_samples(
                info,
                args.samples_per_frame,
                args.seed,
                selection_reasons.get(frame) in {"rollback", "post_update_validation_rollback"},
                eligible=has_complete_exact_uv if args.require_exact_uv else None,
            )
            geometry = {"blocked": ["diagnostics_only"], "available": False, "validation": {"n": 0, "median_px": None, "p95_px": None, "max_px": None, "status": "not_run"}, "source_info": {}}
            if not args.diagnostics_only:
                geometry = build_frame_geometry(info, calib, tum)
            image_info: dict[str, Any] = {"available": False, "reason": "images_disabled"}
            if image_reader is not None:
                runtime = info["runtime"]
                offset = calib.values.get("image_offset")
                host_stamp = fnum(runtime, "stamp")
                image_age = fnum(runtime, "image_age_s")
                source_stamp = fnum(runtime, "source_stamp")
                if host_stamp is not None and image_age is not None:
                    # C++ writes image_age_s = host_stamp - exposure_stamp;
                    # exposure_stamp = raw_bag_header + img_time_offset.
                    exposure = host_stamp - image_age
                    time_source = "runtime_host_minus_image_age_minus_offset"
                elif source_stamp is not None and source_stamp > 0:
                    # Fallback only: source_stamp can be clamped to the
                    # propagation interval and may not equal exposure_stamp.
                    exposure = source_stamp
                    time_source = "runtime_source_stamp_minus_offset_fallback"
                else:
                    exposure = None
                    time_source = "unavailable"
                target = exposure - offset if exposure is not None and offset is not None else None
                image_info = image_reader.fetch(target)
                image_info["target_time_source"] = time_source
                if image_info.get("available"):
                    image, rectification = undistort_image(image_info["image"], calib)
                    image_info["image"] = image
                    image_info["rectification"] = rectification
                    if calib.projection_ready:
                        h, w = image.shape[:2]
                        scale_consistent = (
                            w == calib.values["width"] and h == calib.values["height"]
                        )
                        image_info["scale_consistent"] = scale_consistent
                        if not scale_consistent:
                            geometry["available"] = False
                            geometry.setdefault("blocked", []).append(
                                "image_dimensions_do_not_match_calibration"
                            )
                            geometry["blocked"] = list(dict.fromkeys(geometry["blocked"]))

            frame_report = {
                "lio_frame": frame,
                "selection_reason": selection_reasons.get(frame),
                "available_counts": info["counts"],
                "chosen_samples": len(chosen),
                "geometry_available": geometry.get("available", False),
                "geometry_blocked": geometry.get("blocked", []),
                "source_info": {k: v for k, v in geometry.get("source_info", {}).items() if k != "pose"},
                "projection_validation": {
                    k: v for k, v in geometry.get("validation", {}).items() if k != "errors"
                },
                "image_available": image_info.get("available", False),
                "image_reason": image_info.get("reason", ""),
            }
            frame_reports.append(frame_report)

            selected_candidate_rows += len(chosen)
            for row_index, (kind, raw, stratum, fixed) in enumerate(chosen):
                record_category = classify_record(kind, raw)
                if len(samples) >= args.max_samples:
                    break
                summary = info["summary"]
                runtime = info["runtime"]
                anchor = inum(raw, "anchor_id") or 0
                source = inum(raw, "source_frame") or 0
                map_epoch = inum(raw, "map_epoch") or 0
                group_key = (map_epoch, anchor, source)
                exact_rows = (
                    exact_holdout_groups.get(group_key) if kind == "holdout"
                    else exact_groups.get(group_key)
                )
                exact_center, exact_rows = exact_sample_center(exact_rows)
                exact_sample_coverage = exact_center is not None
                p_w = p_w_from_row(raw)
                p_w_source = "same_audit_row" if p_w is not None else "not_exported"
                if p_w is None and exact_center is not None:
                    p_w = p_w_from_row(exact_center)
                    if p_w is not None:
                        p_w_source = "exact_sample_row"
                before_exact = exact_saved_uv(raw, "before")
                after_exact = exact_saved_uv(raw, "after")
                if exact_center is not None:
                    before_exact = (fnum(exact_center, "before_u"), fnum(exact_center, "before_v"))
                    after_exact = (fnum(exact_center, "after_u"), fnum(exact_center, "after_v"))
                exact_stage = {
                    "before": all(v is not None for v in before_exact),
                    "after": all(v is not None for v in after_exact),
                }
                has_exact = all(exact_stage.values())
                uv_before = before_exact
                uv_after = after_exact
                depths: dict[str, float | None] = {"before": None, "after": None}
                projection_valid = {"before": None, "after": None}
                projection_reason = {"before": "", "after": ""}
                sample_current = {"before": None, "after": None}
                sample_residual = {"before": None, "after": None}
                if exact_center is not None:
                    for stage in ("before", "after"):
                        depths[stage] = fnum(exact_center, f"{stage}_depth")
                        projection_valid[stage] = inum(exact_center, f"{stage}_valid")
                        projection_reason[stage] = sval(exact_center, f"{stage}_reason")
                        sample_current[stage] = fnum(exact_center, f"{stage}_current_gray")
                        sample_residual[stage] = fnum(exact_center, f"{stage}_residual")
                projection_blocked = list(geometry.get("blocked", []))
                if has_exact and exact_sample_coverage:
                    uv_origin = "recorded_sample_audit"
                elif has_exact:
                    uv_origin = "recorded_exact"
                elif exact_stage["before"] or exact_stage["after"]:
                    uv_origin = "partially_recorded"
                else:
                    uv_origin = "unavailable"
                if p_w is None and not has_exact:
                    projection_blocked.append("p_w_not_exported_for_this_row")
                elif p_w is not None and geometry.get("available") and not exact_sample_coverage:
                    for stage, pose_key in (("before", "source_before"), ("after", "source_after")):
                        R, p = geometry[pose_key]
                        projected = calib.project(R, p, p_w, PROJECTION_MARGIN_PX)
                        exact_here = exact_stage[stage]
                        if not exact_here:
                            depths[stage] = projected["depth"]
                            projection_valid[stage] = bool_int(projected["valid"])
                            projection_reason[stage] = projected["reason"]
                        if not exact_here and projected["uv"] is not None:
                            pair = (float(projected["uv"][0]), float(projected["uv"][1]))
                            if stage == "before":
                                uv_before = pair
                            else:
                                uv_after = pair
                        if not exact_here and projected["uv"] is not None:
                            uv_origin = (
                                "mixed_recorded_and_approximate"
                                if exact_stage["before"] or exact_stage["after"]
                                else "approximate_tum_fixed_relative_motion"
                            )
                before_sse = fnum(raw, "before_sse") if kind == "holdout" else None
                after_sse = fnum(raw, "after_sse") if kind == "holdout" else None
                sample_count = inum(raw, "sample_count")
                before_rms = (
                    math.sqrt(before_sse / sample_count)
                    if before_sse is not None and sample_count and inum(raw, "before_valid") == 1
                    else None
                )
                after_rms = (
                    math.sqrt(after_sse / sample_count)
                    if after_sse is not None and sample_count and inum(raw, "after_valid") == 1
                    else None
                )
                delta = after_sse - before_sse if before_sse is not None and after_sse is not None else None
                ratio = (after_sse - before_sse) / before_sse if before_sse not in (None, 0.0) and after_sse is not None else None
                warnings = []
                if uv_origin.startswith("approximate") or uv_origin == "mixed_recorded_and_approximate":
                    warnings.append("approximate source pose for reconstructed stage; exact saved uv unavailable for that stage")
                if kind == "holdout" and p_w is None:
                    warnings.append("holdout p_w absent; no spatial marker inferred")
                if inum(summary, "rolled_back") == 1 and fnum(summary, "final_cost_at_restored_state") != 1.0:
                    warnings.append("rollback before post-update holdout evaluation; after_valid=0 means not evaluated, not necessarily outside image")
                if geometry.get("validation", {}).get("status") == "no_geometric_observations" and uv_origin.startswith("approximate"):
                    warnings.append("no same-frame geometric u_pred validation")
                if image_reader is not None and not image_info.get("available"):
                    warnings.append(image_info.get("reason", "image unavailable"))
                if image_error:
                    warnings.append(image_error)
                validation = geometry.get("validation", {})
                anchor = inum(raw, "anchor_id") or 0
                source = inum(raw, "source_frame") or 0
                filename = (
                    f"f{frame:06d}_a{anchor}_s{source}_{kind}_{stratum}_"
                    f"{row_index:02d}.png"
                )
                png_relative = f"png/{filename}"
                missing_fr6 = []
                if p_w is None:
                    missing_fr6.append("p_w")
                if not exact_sample_coverage:
                    missing_fr6.append("sample_audit_exact_uv_depth_valid_reason")
                else:
                    for stage in ("before", "after"):
                        if (
                            not exact_stage[stage]
                            and not projection_reason[stage]
                            and projection_valid[stage] is None
                        ):
                            missing_fr6.append(f"{stage}_uv_or_unprojectable_reason")
                        if depths[stage] is None and not projection_reason[stage]:
                            missing_fr6.append(f"depth_{stage}_or_reason")
                if fnum(summary, "exposure_gain") is None:
                    missing_fr6.append("exposure_gain")
                if fnum(summary, "exposure_bias") is None:
                    missing_fr6.append("exposure_bias")
                if kind == "holdout":
                    if before_rms is None and fnum(raw, "before_sse") is None:
                        missing_fr6.append("before_residual_sse")
                    if after_rms is None and fnum(raw, "after_sse") is None:
                        missing_fr6.append("after_residual_sse")
                elif fnum(raw, "rms") is None:
                    missing_fr6.append("training_rms")
                if not summary:
                    missing_fr6.append("update_status")
                if not sval(raw, "rejection_reason" if kind == "training" else "before_reason") and not sval(raw, "after_reason"):
                    # Empty reason is valid for accepted/paired rows; only
                    # require a reason when the row is rejected/invalid.
                    if record_category in {"rejected", "outside"}:
                        missing_fr6.append("rejection_reason")

                row: dict[str, Any] = {
                    "schema_version": SCHEMA_VERSION,
                    "dataset_label": args.dataset_label,
                    "run_id": run.name,
                    "lio_frame": frame,
                    "image_id": inum(summary, "image_id") or inum(raw, "image_id"),
                    "anchor_id": anchor,
                    "source_frame": source,
                    "map_epoch": inum(raw, "map_epoch"),
                    "observation_kind": kind,
                    "update_role": (
                        "holdout_evaluation_excluded_from_ESKF_update"
                        if kind == "holdout"
                        else "training_photometric_candidate"
                    ),
                    "record_category": record_category,
                    "selection_stratum": stratum,
                    "selection_reason": f"{selection_reasons.get(frame, '')};{stratum}",
                    "fixed_sample": fixed,
                    "selection_rank": selection_rank,
                    "png": png_relative,
                    "image_available": bool_int(image_info.get("available", False)),
                    "image_topic": image_info.get("topic", image_reader.topic if image_reader else ""),
                    "image_header_stamp": image_info.get("header_stamp"),
                    "image_target_header_stamp": image_info.get("target_header_stamp"),
                    "image_header_error_s": image_info.get("header_error_s"),
                    "image_target_time_source": image_info.get("target_time_source", ""),
                    "image_width_px": image_info["image"].shape[1] if image_info.get("available") else None,
                    "image_height_px": image_info["image"].shape[0] if image_info.get("available") else None,
                    "calibration_width_px": calib.values.get("width"),
                    "calibration_height_px": calib.values.get("height"),
                    "image_calibration_scale_consistent": (
                        bool_int(image_info.get("scale_consistent"))
                        if "scale_consistent" in image_info else None
                    ),
                    "image_rectification": image_info.get("rectification", ""),
                    "exact_sample_file": str(
                        info["paths"].get("holdout_samples" if kind == "holdout" else "training_samples", "")
                    ) if exact_sample_coverage else "",
                    "exact_sample_csv_sha256": sha256_file(str(
                        info["paths"]["holdout_samples" if kind == "holdout" else "training_samples"]
                    )) if exact_sample_coverage else "",
                    "exact_sample_count": len(exact_rows),
                    "exact_sample_record_present": bool_int(exact_sample_coverage),
                    "exact_before_after_uv": bool_int(has_exact),
                    "p_w_available": bool_int(p_w is not None),
                    "p_w_source": p_w_source,
                    "p_w_x": p_w[0] if p_w is not None else None,
                    "p_w_y": p_w[1] if p_w is not None else None,
                    "p_w_z": p_w[2] if p_w is not None else None,
                    "u_before": uv_before[0] if uv_before and uv_before[0] is not None else None,
                    "v_before": uv_before[1] if uv_before and uv_before[1] is not None else None,
                    "u_after": uv_after[0] if uv_after and uv_after[0] is not None else None,
                    "v_after": uv_after[1] if uv_after and uv_after[1] is not None else None,
                    "uv_before_recorded": bool_int(before_exact[0] is not None and before_exact[1] is not None),
                    "uv_after_recorded": bool_int(after_exact[0] is not None and after_exact[1] is not None),
                    "uv_origin": uv_origin,
                    "before_projection_valid": projection_valid["before"],
                    "after_projection_valid": projection_valid["after"],
                    "before_projection_reason": projection_reason["before"],
                    "after_projection_reason": projection_reason["after"],
                    "depth_before_m": depths["before"],
                    "depth_after_m": depths["after"],
                    "projection_provenance": (
                        "saved_csv_uv" if has_exact else
                        "mixed_saved_and_approximate_TUM_source"
                        if uv_origin == "mixed_recorded_and_approximate" else
                        "approximate_TUM_source_plus_saved_host_before_after_fixed_relative_motion"
                        if uv_origin.startswith("approximate") else "not_available"
                    ),
                    "projection_blocked_reason": ";".join(dict.fromkeys(projection_blocked)),
                    "source_stamp": fnum(runtime, "source_stamp"),
                    "host_stamp": fnum(runtime, "stamp"),
                    "source_tum_bracket_dt_s": geometry.get("source_info", {}).get("bracket_dt_s"),
                    "source_tum_query_error_s": geometry.get("source_info", {}).get("error"),
                    "projection_validation_n": validation.get("n", 0),
                    "projection_validation_median_px": validation.get("median_px"),
                    "projection_validation_p95_px": validation.get("p95_px"),
                    "projection_validation_max_px": validation.get("max_px"),
                    "projection_validation_status": validation.get("status", "not_run"),
                    "states_before_available": bool_int(geometry.get("host_before") is not None),
                    "states_after_available": bool_int(geometry.get("host_after") is not None),
                    "sample_count": sample_count,
                    "reference_mean": fnum(raw, "reference_mean"),
                    "current_mean": fnum(raw, "current_mean"),
                    "training_rms": fnum(raw, "rms"),
                    "gradient_mean": fnum(raw, "gradient_mean"),
                    "sum_innovation_nis": fnum(raw, "sum_innovation_nis"),
                    "training_accepted": inum(raw, "accepted") if kind == "training" else None,
                    "before_valid": inum(raw, "before_valid") if kind == "holdout" else None,
                    "after_valid": inum(raw, "after_valid"),
                    "paired": inum(raw, "paired"),
                    "before_reason": sval(raw, "before_reason") if kind == "holdout" else sval(raw, "rejection_reason"),
                    "after_reason": sval(raw, "after_reason"),
                    "before_sse": before_sse,
                    "after_sse": after_sse,
                    "before_weighted_cost": fnum(raw, "before_weighted_cost"),
                    "after_weighted_cost": fnum(raw, "after_weighted_cost"),
                    "before_rms_from_sse": before_rms,
                    "after_rms_from_sse": after_rms,
                    "before_center_current_gray": sample_current["before"],
                    "after_center_current_gray": sample_current["after"],
                    "before_center_residual": sample_residual["before"],
                    "after_center_residual": sample_residual["after"],
                    "sse_delta_after_minus_before": delta,
                    "sse_improvement_ratio": ratio,
                    "exposure_gain": fnum(summary, "exposure_gain"),
                    "exposure_bias": fnum(summary, "exposure_bias"),
                    "summary_applied": inum(summary, "applied"),
                    "summary_shadow": inum(summary, "shadow"),
                    "summary_accepted": inum(summary, "accepted"),
                    "summary_rolled_back": inum(summary, "rolled_back"),
                    "after_state": sval(exact_center, "after_state"),
                    "after_state_semantics": (
                        "restored_before_state_after_rollback"
                        if inum(summary, "rolled_back") == 1
                        and fnum(summary, "final_cost_at_restored_state") == 1.0 else
                        "restored_before_state_holdout_not_reevaluated"
                        if inum(summary, "rolled_back") == 1 else
                        "candidate_state_not_applied"
                        if inum(summary, "applied") != 1 else
                        "applied_candidate_state"
                    ),
                    "summary_reason": sval(summary, "reason"),
                    "summary_photo_candidates": inum(summary, "photo_candidates"),
                    "summary_photo_accepted": inum(summary, "photo_accepted"),
                    "summary_photo_rejected": inum(summary, "photo_rejected"),
                    "initial_photometric_cost": fnum(summary, "initial_photometric_cost"),
                    "final_photometric_cost": fnum(summary, "final_photometric_cost"),
                    "candidate_photometric_cost": fnum(summary, "candidate_photometric_cost"),
                    "final_cost_at_restored_state": fnum(summary, "final_cost_at_restored_state"),
                    "runtime_source_stamp": fnum(runtime, "source_stamp"),
                    "runtime_source_query_error_s": fnum(runtime, "source_query_error_s"),
                    "runtime_reason": sval(runtime, "reason"),
                    "patch_csv": str(info["paths"].get("patch", "")) if kind == "training" else "",
                    "holdout_csv": str(info["paths"].get("holdout", "")) if kind == "holdout" else "",
                    "summary_csv": str(info["paths"].get("summary", "")),
                    "states_csv": str(info["paths"].get("states", "")),
                    "source_row_key": f"f{frame}:{kind}:{anchor}:s{source}:e{inum(raw, 'map_epoch')}",
                    "source_csv_sha256": sha256_file(
                        str(info["paths"]["patch" if kind == "training" else "holdout"])
                    ),
                    "missing_fr6_fields": ";".join(missing_fr6),
                    "warnings": ";".join(dict.fromkeys(warnings)),
                    "samples": [
                        {
                            key: value
                            for key, value in sample.items()
                            if key in {
                                "observation_index", "patch_index", "sample_index",
                                "patch_sample_index", "offset_u", "offset_v",
                                "before_u", "before_v", "before_depth",
                                "before_center_valid", "before_valid", "before_reason",
                                "before_current_gray", "before_residual",
                                "after_u", "after_v", "after_depth",
                                "after_center_valid", "after_valid", "after_reason",
                                "after_current_gray", "after_residual", "after_state",
                                "before_patch_valid", "after_patch_valid",
                            }
                        }
                        for sample in exact_rows
                    ],
                }
                render_png(
                    output / png_relative,
                    row,
                    image_info.get("image"),
                    bool(image_info.get("image") is not None and image_info["image"].ndim == 3),
                    args.crop_pixels,
                )
                samples.append(row)
    finally:
        if image_reader is not None:
            image_reader.close()

    if not samples:
        raise SystemExit("no samples selected; no manifest written")

    csv_path = output / "patch_visualization_manifest.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=MANIFEST_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for row in samples:
            writer.writerow({key: "" if row.get(key) is None else row.get(key) for key in MANIFEST_FIELDS})
    csv_bytes = csv_path.read_bytes()

    selected_counts: dict[str, int] = {}
    selected_record_counts: dict[str, int] = {}
    for row in samples:
        selected_counts[row["selection_stratum"]] = selected_counts.get(row["selection_stratum"], 0) + 1
        category = row["record_category"]
        selected_record_counts[category] = selected_record_counts.get(category, 0) + 1
        if row["selection_stratum"] == "rollback":
            selected_record_counts["rollback"] = selected_record_counts.get("rollback", 0) + 1
    required = ["improved", "worsened", "outside", "rejected", "rollback"]
    missing_available = [c for c in required if not available_counts.get(c)]
    missing_selected = [c for c in required if c not in selected_record_counts]
    rollback_frames = sorted({r["lio_frame"] for r in samples if r["summary_rolled_back"] == 1})
    missing_fr6_counts: dict[str, int] = {}
    for row in samples:
        for field in filter(None, row["missing_fr6_fields"].split(";")):
            missing_fr6_counts[field] = missing_fr6_counts.get(field, 0) + 1
    exact_uv = all(r["uv_before_recorded"] and r["uv_after_recorded"] for r in samples)
    exact_sample_coverage = all(r["exact_before_after_uv"] == 1 for r in samples)
    report = {
        "schema_version": SCHEMA_VERSION,
        "dataset_label": args.dataset_label,
        "run": str(run),
        "run_id": run.name,
        "status": (
            "partial_exact_projection_blocked" if not exact_uv
            else "exact_sample_audit_visualization" if exact_sample_coverage
            else "recorded_uv_visualization"
        ),
        "ac6_full_pass_claimed": False,
        "require_exact_uv": bool(args.require_exact_uv),
        "exact_sample_record_present_for_selected_samples": exact_sample_coverage,
        "exact_before_after_uv": exact_uv,
        "exact_before_after_uv_complete_for_selected_samples": exact_uv,
        "approximate_projection_not_exact_saved_uv": any(r["uv_origin"].startswith("approximate") for r in samples),
        "pcd_read": False,
        "slam_run_modified": False,
        "holdout_role_note": "Holdout rows are labelled excluded from the ESKF update according to the implemented C++ audit/data semantics; this offline tool does not recompute or independently prove update participation.",
        "shadow_visualization_on_off_tum_pcd_audit_comparison": {
            "status": "not_run_by_offline_task4_tool",
            "tr4_3_claimed": False,
            "detail": "This tool only reads an existing run. An online visualization on/off SHADOW replay and TUM/PCD/audit hash comparison remain separate acceptance evidence.",
        },
        "selection": {
            "seed": args.seed,
            "max_frames": args.max_frames,
            "samples_per_frame": args.samples_per_frame,
            "max_samples": args.max_samples,
            "selected_candidate_rows_before_global_cap": selected_candidate_rows,
            "truncated_by_global_max_samples": max(0, selected_candidate_rows - len(samples)),
            "selected_frames": selected,
            "frame_reasons": selection_reasons,
            "available_category_counts": available_counts,
            "selected_stratum_counts": selected_counts,
            "selected_record_category_counts": selected_record_counts,
            "selected_rollback_frames": rollback_frames,
            "missing_categories_in_run": missing_available,
            "missing_categories_in_selection": missing_selected,
            "fixed_samples": sum(r["fixed_sample"] for r in samples),
        },
        "calibration": {
            "values": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in calib.values.items()},
            "sources": calib.sources,
            "projection_ready": calib.projection_ready,
        },
        "bag": str(bag_path) if bag_path else "",
        "bag_error": image_error,
        "frames": frame_reports,
        "coverage": {
            "samples": len(samples),
            "missing_fr6_field_counts": missing_fr6_counts,
            "rows_with_no_listed_missing_fr6_fields": sum(not r["missing_fr6_fields"] for r in samples),
            "png_files": len(samples),
            "rows_in_csv": len(samples),
            "p_w_available": sum(r["p_w_available"] for r in samples),
            "holdout_samples": sum(r["observation_kind"] == "holdout" for r in samples),
            "training_samples": sum(r["observation_kind"] == "training" for r in samples),
            "image_panels": sum(r["image_available"] for r in samples),
            "approximate_uv_rows": sum(r["uv_origin"].startswith("approximate") for r in samples),
            "exact_uv_rows": sum(r["uv_origin"] in {"recorded_exact", "recorded_sample_audit"}
                                 for r in samples),
            "recorded_exact_origin_rows": sum(r["uv_origin"] == "recorded_exact" for r in samples),
            "recorded_sample_audit_origin_rows": sum(
                r["uv_origin"] == "recorded_sample_audit" for r in samples),
            "rows_with_both_uv_coordinates": sum(
                r.get("u_before") is not None and r.get("v_before") is not None and
                r.get("u_after") is not None and r.get("v_after") is not None
                for r in samples),
        },
        "limitations": build_limitations(samples, frames, available_counts),
        "csv_sha256": hashlib.sha256(csv_bytes).hexdigest(),
        "samples": samples,
    }
    json_path = output / "patch_visualization_manifest.json"
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")

    # Re-open both manifests and assert the one-row/one-PNG contract.
    with csv_path.open("r", newline="", encoding="utf-8") as handle:
        csv_rows = list(csv.DictReader(handle))
    json_data = json.loads(json_path.read_text(encoding="utf-8"))
    assert len(csv_rows) == len(samples) == len(json_data["samples"])
    for row in csv_rows:
        png = output / row["png"]
        if not png.is_file() or png.stat().st_size == 0:
            raise AssertionError(f"manifest PNG missing or empty: {png}")
    print(json.dumps({
        "output": str(output),
        "samples": len(samples),
        "frames": selected,
        "categories": selected_counts,
        "approximate_uv_rows": report["coverage"]["approximate_uv_rows"],
        "image_panels": report["coverage"]["image_panels"],
        "missing_categories_in_run": missing_available,
        "missing_categories_in_selection": missing_selected,
        "status": report["status"],
    }, indent=2, ensure_ascii=False))
    return 0


def build_limitations(
    samples: list[dict[str, Any]],
    frames: dict[int, dict[str, Any]],
    available_counts: dict[str, int],
) -> list[dict[str, str]]:
    limitations: list[dict[str, str]] = []
    if any(r["exact_before_after_uv"] != 1 and (not r["uv_before_recorded"] or not r["uv_after_recorded"]) for r in samples):
        limitations.append({
            "code": "EXACT_BEFORE_AFTER_UV_NOT_IN_CURRENT_CSV",
            "detail": "At least one selected row lacks recorded before/after patch-center uv. Geometric u_pred belongs to separate observations and is not substituted for photometric uv.",
        })
        limitations.append({
            "code": "PATCH_SAMPLE_OFFSETS_NOT_EXPORTED",
            "detail": "Without exact per-sample uv and patch offsets, only a center marker can be reconstructed; the 5x5 or other per-sample footprint cannot be drawn exactly from these CSVs.",
        })
    if any(r["observation_kind"] == "holdout" and not r["p_w_available"] for r in samples):
        limitations.append({
            "code": "HOLDOUT_P_W_OFTEN_ABSENT",
            "detail": "Holdout rows without p_w are shown as SSE/RMS/status panels only; no world point, anchor-index-derived location or image coordinate is guessed.",
        })
    if any(r["uv_origin"].startswith("approximate") or r["uv_origin"] == "mixed_recorded_and_approximate" for r in samples):
        limitations.append({
            "code": "TUM_SOURCE_POSE_IS_APPROXIMATE",
            "detail": "Runtime source poses came from high-rate propagation-state interpolation, which is not saved. TUM is scan-end output at a lower rate. Approximate markers use TUM source interpolation and fixed host->source relative motion, with geometric u_pred validation where available.",
        })
    if not any(r["uv_origin"] in {"recorded_exact", "recorded_sample_audit"} for r in samples):
        limitations.append({
            "code": "AC6_EXACT_PROJECTION_EVIDENCE_BLOCKED_FOR_THIS_RUN",
            "detail": "Exact same-camera before/after overlays require new read-only audit fields (p_w for holdout, before/after uv and validity/reasons, and preferably source relative pose or per-sample uv). Existing data supports only limited diagnostics plus clearly labelled approximate center overlays.",
        })
    for category in ("improved", "worsened", "outside", "rejected", "rollback"):
        if not available_counts.get(category):
            limitations.append({
                "code": f"CATEGORY_UNAVAILABLE_{category.upper()}",
                "detail": f"No {category} category was found in the parsed audit rows; this is not silently omitted.",
            })
    return limitations


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", required=True, help="existing B-Lite run directory")
    parser.add_argument("--output", required=True, help="new visualization output directory")
    parser.add_argument("--dataset-label", required=True, help="Bright/Retail/NTU label for titles and manifest")
    parser.add_argument("--max-frames", type=int, default=3, help="maximum distinct LIO frames (default: 3)")
    parser.add_argument("--samples-per-frame", type=int, default=8, help="selected patches per frame (default: 8)")
    parser.add_argument("--max-samples", type=int, default=200, help="hard output row/PNG cap (default: 200)")
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="fixed deterministic sampling seed")
    parser.add_argument("--crop-pixels", type=int, default=160, help="shared crop width/height around markers")
    parser.add_argument("--bag", help="rosbag2 directory; defaults to BAG= in run_info.txt")
    parser.add_argument("--image-topic", help="override camera image topic")
    parser.add_argument("--visual-config", help="YAML containing visual_lite.Rcl/Pcl and optional image offset")
    parser.add_argument("--no-images", action="store_true", help="do not read bag images; still reconstruct uv if possible")
    parser.add_argument("--require-exact-uv", action="store_true",
                        help="only select samples with finite recorded before/after UV; does not relax category coverage")
    parser.add_argument("--diagnostics-only", action="store_true", help="disable TUM projection and bag reading; only recorded residual/status panels")
    parser.add_argument("--overwrite", action="store_true", help="replace PNGs listed in a previous manifest; unrelated files are left untouched")
    args = parser.parse_args(argv)
    if args.max_frames <= 0 or args.samples_per_frame <= 0 or args.max_samples <= 0 or args.crop_pixels <= 0:
        parser.error("max-frames, samples-per-frame, max-samples and crop-pixels must be positive")
    return args


def main(argv: list[str] | None = None) -> int:
    try:
        return generate(parse_args(argv))
    except (ValueError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
