#!/usr/bin/env python3
"""Unified C image-pose snapshots for DM-VIO and visual_c.

Schema: c-image-snapshot/v1.  Poses are raw estimator output, never Sim3
aligned.  T_AB maps points in frame B into frame A; image timestamps are the
effective exposure/capture time.  The adapter converts DM-VIO T_wc to T_wi and
always emits both T_wi and T_wc using the supplied T_ic.

Usage:
  python3 tools/c_image_snapshot.py --source visual_c --input odom.tum \
      --extrinsics ~/p2_tmp/c_extrinsics_verified.json --output snap.json
  python3 tools/c_image_snapshot.py --source dmvio --input resultScaled.txt \
      --extrinsics ~/p2_tmp/c_extrinsics_verified.json --output dmvio.json \
      --input-time-domain image_header --scale-status invalid \
      # DM-VIO result timestamps stay on its IMU/header timeline
      --scale-reason "metric path-length failure"

Input TUM rows: stamp tx ty tz qx qy qz qw.  visual_c TUM uses effective capture
time. DM-VIO result files carry original image-header timestamps and its IMU
integration uses that same timeline; Retail evaluation therefore keeps them
unchanged (`image_header`). `image_header_plus_offset` is available only for a
source proven to expose true capture time via img_time_offset. `--stamp-offset`
adds any further clock correction. Invalid rows are retained with a reason;
only the first occurrence of a duplicate timestamp is valid.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np

SCHEMA_VERSION = "c-image-snapshot/v1"
ADAPTER_VERSION = 1
SOURCES = ("visual_c", "dmvio")
SCALE_STATUSES = ("unknown", "valid", "invalid", "visual_arbitrary")


class SnapshotError(ValueError):
    """Input cannot be adapted without violating the declared convention."""


def _finite_matrix(value: Any, name: str, shape: tuple[int, ...]) -> np.ndarray:
    arr = np.asarray(value, dtype=np.float64)
    if arr.shape != shape or not np.isfinite(arr).all():
        raise SnapshotError(f"{name} must be finite with shape {shape}")
    return arr


def load_extrinsics_data(data: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, float]:
    if "T_ic" not in data:
        raise SnapshotError("extrinsics JSON lacks T_ic")
    t_ic = _finite_matrix(data["T_ic"], "T_ic", (4, 4))
    rotation = t_ic[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5):
        raise SnapshotError("T_ic rotation is not orthonormal")
    if not np.allclose(t_ic[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
        raise SnapshotError("T_ic last row must be [0,0,0,1]")
    if "T_il" in data:
        t_il = _finite_matrix(data["T_il"], "T_il", (4, 4))
    else:
        t_il = np.eye(4)
    image_offset = float(data.get("img_time_offset", 0.1))
    if not math.isfinite(image_offset):
        raise SnapshotError("img_time_offset must be finite")
    return t_ic, t_il, image_offset


def load_extrinsics(path: str | Path) -> tuple[np.ndarray, np.ndarray, float]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return load_extrinsics_data(data)


def quaternion_to_matrix(q_xyzw: Iterable[float]) -> tuple[np.ndarray, float]:
    q = np.asarray(tuple(q_xyzw), dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise SnapshotError("invalid_quaternion")
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-12:
        raise SnapshotError("invalid_quaternion")
    q = q / norm
    x, y, z, w = q
    rotation = np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    return rotation, norm


def matrix_to_quaternion(rotation: np.ndarray) -> list[float]:
    """Return x,y,z,w; robust branch-free implementation for valid rotations."""
    r = np.asarray(rotation, dtype=np.float64)
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (r[2, 1] - r[1, 2]) / s
        qy = (r[0, 2] - r[2, 0]) / s
        qz = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(max(1.0 + r[0, 0] - r[1, 1] - r[2, 2], 1e-15)) * 2.0
        qw = (r[2, 1] - r[1, 2]) / s
        qx = 0.25 * s
        qy = (r[0, 1] + r[1, 0]) / s
        qz = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(max(1.0 + r[1, 1] - r[0, 0] - r[2, 2], 1e-15)) * 2.0
        qw = (r[0, 2] - r[2, 0]) / s
        qx = (r[0, 1] + r[1, 0]) / s
        qy = 0.25 * s
        qz = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(max(1.0 + r[2, 2] - r[0, 0] - r[1, 1], 1e-15)) * 2.0
        qw = (r[1, 0] - r[0, 1]) / s
        qx = (r[0, 2] + r[2, 0]) / s
        qy = (r[1, 2] + r[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q)
    return q.tolist()


def _pose_record(
    stamp: float | None,
    source_line: int,
    reason: str | None = None,
    t_wi: np.ndarray | None = None,
    t_wc: np.ndarray | None = None,
    quaternion_norm: float | None = None,
) -> dict[str, Any]:
    if reason is not None:
        return {
            "stamp": stamp,
            "valid": False,
            "reason": reason,
            "source_line": source_line,
        }
    assert t_wi is not None and t_wc is not None
    record: dict[str, Any] = {
        "stamp": float(stamp),
        "valid": True,
        "reason": None,
        "source_line": source_line,
        "T_wi": t_wi.tolist(),
        "T_wc": t_wc.tolist(),
        "p_wi": t_wi[:3, 3].tolist(),
        "q_wi_xyzw": matrix_to_quaternion(t_wi[:3, :3]),
    }
    if quaternion_norm is not None and abs(quaternion_norm - 1.0) > 1e-6:
        record["input_quaternion_norm"] = quaternion_norm
    return record


def adapt_tum_rows(
    lines: Iterable[str],
    source: str,
    t_ic: np.ndarray,
    stamp_offset: float = 0.0,
) -> tuple[list[dict[str, Any]], dict[str, int]]:
    """Parse and validate TUM-like lines. DM-VIO input is camera pose; visual_c IMU."""
    if source not in SOURCES:
        raise SnapshotError(f"unsupported source {source}")
    t_ci = np.linalg.inv(t_ic)
    records: list[dict[str, Any]] = []
    stats = {
        "rows_total": 0,
        "valid": 0,
        "invalid": 0,
        "out_of_order_rows": 0,
        "duplicate_timestamps": 0,
        "missing_fields": 0,
        "nonfinite_values": 0,
        "invalid_quaternions": 0,
        "quaternions_normalized": 0,
    }
    previous_input_stamp: float | None = None

    for line_number, raw_line in enumerate(lines, start=1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        stats["rows_total"] += 1
        fields = line.split()
        stamp: float | None = None
        if len(fields) >= 1:
            try:
                candidate = float(fields[0])
                if math.isfinite(candidate):
                    stamp = candidate + stamp_offset
            except ValueError:
                stamp = None
        if stamp is None and len(fields) >= 1:
            stats["nonfinite_values"] += 1
            records.append(_pose_record(None, line_number, "nonfinite_timestamp"))
            continue
        if previous_input_stamp is not None and stamp is not None and stamp < previous_input_stamp:
            stats["out_of_order_rows"] += 1
        if stamp is not None:
            previous_input_stamp = stamp

        if len(fields) < 8:
            stats["missing_fields"] += 1
            records.append(_pose_record(stamp, line_number, "missing_fields"))
            continue
        try:
            values = np.asarray([float(v) for v in fields[1:8]], dtype=np.float64)
        except ValueError:
            stats["missing_fields"] += 1
            records.append(_pose_record(stamp, line_number, "nonnumeric_fields"))
            continue
        if not np.isfinite(values).all():
            stats["nonfinite_values"] += 1
            records.append(_pose_record(stamp, line_number, "nonfinite_pose"))
            continue
        position = values[:3]
        try:
            rotation, qnorm = quaternion_to_matrix(values[3:7])
        except SnapshotError:
            stats["invalid_quaternions"] += 1
            records.append(_pose_record(stamp, line_number, "invalid_quaternion"))
            continue
        if abs(qnorm - 1.0) > 1e-6:
            stats["quaternions_normalized"] += 1

        t_input = np.eye(4, dtype=np.float64)
        t_input[:3, :3] = rotation
        t_input[:3, 3] = position
        if source == "dmvio":
            t_wc = t_input
            t_wi = t_wc @ t_ci
        else:
            t_wi = t_input
            t_wc = t_wi @ t_ic
        records.append(
            _pose_record(stamp, line_number, t_wi=t_wi, t_wc=t_wc, quaternion_norm=qnorm)
        )

    # Stable timestamp ordering; invalid/missing timestamps stay at the end and
    # retain source-line traceability. Duplicate detection happens after sorting.
    records.sort(key=lambda r: (r["stamp"] is None, r["stamp"] if r["stamp"] is not None else 0.0,
                                r["source_line"]))
    seen: set[float] = set()
    for record in records:
        if not record["valid"] or record["stamp"] is None:
            continue
        stamp = float(record["stamp"])
        if stamp in seen:
            record["valid"] = False
            record["reason"] = "duplicate_timestamp"
            record.pop("T_wi", None)
            record.pop("T_wc", None)
            record.pop("p_wi", None)
            record.pop("q_wi_xyzw", None)
            stats["duplicate_timestamps"] += 1
        else:
            seen.add(stamp)
    stats["valid"] = sum(1 for r in records if r["valid"])
    stats["invalid"] = stats["rows_total"] - stats["valid"]
    return records, stats


def build_snapshot(
    source: str,
    input_path: str | Path,
    t_ic: np.ndarray,
    t_il: np.ndarray,
    stamp_offset: float = 0.0,
    scale_status: str = "unknown",
    scale_reason: str | None = None,
    source_version: str | None = None,
    image_offset: float = 0.1,
    input_time_domain: str = "effective_capture",
    input_pose_frame: str | None = None,
) -> dict[str, Any]:
    if scale_status not in SCALE_STATUSES:
        raise SnapshotError(f"invalid scale status {scale_status}")
    if input_time_domain not in ("effective_capture", "image_header", "image_header_plus_offset"):
        raise SnapshotError(
            "input_time_domain must be effective_capture, image_header, or image_header_plus_offset"
        )
    expected_offset = image_offset if input_time_domain == "image_header_plus_offset" else stamp_offset
    if input_time_domain == "image_header_plus_offset":
        stamp_offset = image_offset + stamp_offset
    path = Path(input_path)
    if input_pose_frame is None:
        if source == "dmvio":
            # FullSystem::printResult: resultScaled.txt is metric T_wi because
            # saveMetricPoses=true; result.txt is raw-DSO T_wc.
            input_pose_frame = "imu" if path.name == "resultScaled.txt" else "camera"
        else:
            input_pose_frame = "imu"
    if input_pose_frame not in ("imu", "camera"):
        raise SnapshotError("input_pose_frame must be imu or camera")
    adapter_source = source
    if source == "dmvio" and input_pose_frame == "imu":
        adapter_source = "visual_c"  # TUM contains T_wi; no extrinsic conversion.
    raw = path.read_bytes()
    records, stats = adapt_tum_rows(
        raw.decode("utf-8", errors="replace").splitlines(), adapter_source, t_ic, stamp_offset
    )
    valid_stamps = [r["stamp"] for r in records if r["valid"]]
    if scale_status == "invalid" and not scale_reason:
        raise SnapshotError("--scale-reason is required when marking scale invalid")
    if source == "visual_c" and scale_status == "unknown":
        scale_mode = "vio_or_vo_metric_unconfirmed"
    elif source == "dmvio" and scale_status != "visual_arbitrary":
        scale_mode = "metric_estimate"
    else:
        scale_mode = "visual_arbitrary"
    return {
        "schema": SCHEMA_VERSION,
        "adapter_version": ADAPTER_VERSION,
        "source": {
            "name": source,
            "version": source_version,
            "input_path": str(path.resolve()),
            "input_sha256": hashlib.sha256(raw).hexdigest(),
            "input_pose_frame": input_pose_frame,
            "pose_frame_evidence": (
                "DM-VIO FullSystem::printResult saveMetricPoses=true => T_wi"
                if source == "dmvio" and input_pose_frame == "imu" else
                "DM-VIO raw result => T_wc" if source == "dmvio" else "visual_c PoseSample => T_wi"
            ),
            "original_result_file": path.name,
        },
        "time": {
            "stamp_domain": "estimator_output_timeline",
            "lifetime_pairing_time": "image_header + img_time_offset (LIO pairing convention; physical exposure midpoint unverified)",
            "input_time_domain": input_time_domain,
            "input_offset_added_s": float(stamp_offset),
            "input_extra_offset_s": float(expected_offset if input_time_domain == "effective_capture" else stamp_offset - image_offset),
            "image_header_to_pairing_s": float(image_offset),
            "interpolation_frame": "T_wi at output stamp; never extrapolate for evaluation",
        },
        "frames": {
            "convention": "T_AB maps B points into A",
            "world": "estimator_world_unaligned",
            "imu": "body/IMU",
            "camera": "rectified_camera",
            "T_ic": t_ic.tolist(),
            "T_il": t_il.tolist(),
        },
        "scale": {
            "mode": scale_mode,
            "status": scale_status,
            "reason": scale_reason,
            "sim3_alignment_applied": False,
        },
        "tracking": {
            "quality_available": False,
            "initialized_available": False,
            "note": "TUM/result files contain output poses only; invalid rows and coverage are explicit.",
        },
        "coverage": {
            "first_valid_stamp": min(valid_stamps) if valid_stamps else None,
            "last_valid_stamp": max(valid_stamps) if valid_stamps else None,
            "valid_pose_count": len(valid_stamps),
        },
        "diagnostics": stats,
        "samples": records,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, choices=SOURCES)
    parser.add_argument("--input", required=True)
    parser.add_argument("--extrinsics", required=True, help="JSON with T_ic and optional T_il")
    parser.add_argument("--output", required=True)
    parser.add_argument("--stamp-offset", type=float, default=0.0,
                        help="additional clock correction after --input-time-domain conversion")
    parser.add_argument("--input-time-domain", default="effective_capture",
                        choices=("effective_capture", "image_header", "image_header_plus_offset"),
                        help="image_header keeps DM-VIO timestamps unchanged; "
                             "image_header_plus_offset adds img_time_offset for sensors that truly use exposure time")
    parser.add_argument("--input-pose-frame", default=None, choices=("imu", "camera"),
                        help="default: resultScaled.txt=imu, other DM-VIO result=camera; visual_c=imu")
    parser.add_argument("--scale-status", default="unknown", choices=SCALE_STATUSES)
    parser.add_argument("--scale-reason")
    parser.add_argument("--source-version")
    args = parser.parse_args()
    if not math.isfinite(args.stamp_offset):
        parser.error("--stamp-offset must be finite")
    try:
        t_ic, t_il, image_offset = load_extrinsics(args.extrinsics)
        snapshot = build_snapshot(
            args.source,
            args.input,
            t_ic,
            t_il,
            args.stamp_offset,
            args.scale_status,
            args.scale_reason,
            args.source_version,
            image_offset,
            args.input_time_domain,
            args.input_pose_frame,
        )
    except (OSError, json.JSONDecodeError, SnapshotError) as exc:
        parser.exit(2, f"c_image_snapshot: error: {exc}\n")
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(snapshot, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(
        f"[snapshot] {args.source}: {snapshot['diagnostics']['valid']}/"
        f"{snapshot['diagnostics']['rows_total']} valid -> {output} "
        f"(invalid={snapshot['diagnostics']['invalid']}, "
        f"out_of_order={snapshot['diagnostics']['out_of_order_rows']}, "
        f"duplicates={snapshot['diagnostics']['duplicate_timestamps']})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
