#!/usr/bin/env python3
"""Audit source-preserving binary PCD output without filtering any points.

The audit never voxelizes, spatially deduplicates, reorders or rewrites a PCD.
Source-key duplicates are counted and retained.  Nearest-neighbour statistics
are evaluation-only diagnostics, never independent per-point truth.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Sequence, Tuple

import numpy as np


SCHEMA = "super_livo_mapping_e/colored_pcd_audit/v1"
REQUIRED_HEADER_KEYS = ("FIELDS", "SIZE", "TYPE", "COUNT", "WIDTH", "HEIGHT", "POINTS")
SOURCE_FIELDS = ("scan_id", "point_id", "timestamp")
CHUNK_POINTS = 65536
MAX_HEADER_LINE = 1024 * 1024


class AuditError(ValueError):
    """The PCD or a source-order comparison violates the audit contract."""


class SourceMismatchError(AuditError):
    """Initial and optimized PCD rows do not have identical source identity."""


@dataclass(frozen=True)
class PcdHeader:
    fields: Tuple[str, ...]
    sizes: Tuple[int, ...]
    types: Tuple[str, ...]
    counts: Tuple[int, ...]
    width: int
    height: int
    points: int
    data_offset: int
    point_step: int
    dtype: np.dtype

    def index(self, name: str) -> Optional[int]:
        try:
            return self.fields.index(name)
        except ValueError:
            return None

    def has(self, name: str) -> bool:
        return name in self.fields


def _header_values(line: str, key: str) -> List[str]:
    parts = line.split()
    if len(parts) < 2:
        raise AuditError("empty %s entry in PCD header" % key)
    return parts[1:]


def _nonnegative_int(token: str, key: str) -> int:
    try:
        value = int(token, 10)
    except ValueError as exc:
        raise AuditError("invalid %s value %r" % (key, token)) from exc
    if value < 0:
        raise AuditError("%s must be nonnegative, got %d" % (key, value))
    return value


def _numpy_type(kind: str, size: int) -> str:
    if kind == "F" and size in (4, 8):
        return "<f%d" % size
    if kind in ("U", "I") and size in (1, 2, 4, 8):
        return "<%s%d" % ("u" if kind == "U" else "i", size)
    raise AuditError("unsupported PCD TYPE/SIZE combination %s/%d" % (kind, size))


def parse_header(stream, hash_update=None) -> PcdHeader:
    """Read and validate a PCD header, leaving the stream at the payload."""
    raw_values: Dict[str, List[str]] = {}
    data_offset: Optional[int] = None

    while True:
        line = stream.readline(MAX_HEADER_LINE + 1)
        if not line:
            raise AuditError("truncated PCD header: DATA binary not found")
        if len(line) > MAX_HEADER_LINE or not line.endswith(b"\n"):
            raise AuditError("PCD header line is too long or lacks a newline")
        if hash_update is not None:
            hash_update(line)
        try:
            text = line.decode("ascii").rstrip("\r\n")
        except UnicodeDecodeError as exc:
            raise AuditError("PCD header is not valid ASCII") from exc
        stripped = text.strip()
        if not stripped or stripped.startswith("#"):
            continue
        parts = stripped.split()
        key = parts[0]
        if key == "DATA":
            if len(parts) != 2 or parts[1] != "binary":
                raise AuditError("only exactly 'DATA binary' is supported, got %r" % stripped)
            data_offset = stream.tell()
            break
        if key in REQUIRED_HEADER_KEYS:
            if key in raw_values:
                raise AuditError("duplicate PCD header key %s" % key)
            raw_values[key] = _header_values(stripped, key)

    missing = [key for key in REQUIRED_HEADER_KEYS if key not in raw_values]
    if missing:
        raise AuditError("missing required PCD header entries: %s" % ", ".join(missing))
    assert data_offset is not None

    fields = tuple(raw_values["FIELDS"])
    if not fields or len(set(fields)) != len(fields):
        raise AuditError("FIELDS must be nonempty and unique")
    sizes_text = raw_values["SIZE"]
    types = tuple(raw_values["TYPE"])
    counts_text = raw_values["COUNT"]
    if not (len(fields) == len(sizes_text) == len(types) == len(counts_text)):
        raise AuditError("FIELDS/SIZE/TYPE/COUNT lengths differ: %d/%d/%d/%d" % (
            len(fields), len(sizes_text), len(types), len(counts_text)))

    try:
        sizes = tuple(int(value, 10) for value in sizes_text)
        counts = tuple(int(value, 10) for value in counts_text)
    except ValueError as exc:
        raise AuditError("SIZE and COUNT entries must be integers") from exc
    if any(size <= 0 for size in sizes):
        raise AuditError("all SIZE entries must be positive")
    if any(count <= 0 for count in counts):
        raise AuditError("all COUNT entries must be positive")

    formats = []
    offsets = []
    offset = 0
    for name, size, kind, count in zip(fields, sizes, types, counts):
        base = _numpy_type(kind, size)
        formats.append(base if count == 1 else (base, (count,)))
        offsets.append(offset)
        offset += size * count
    point_step = offset

    width_tokens = raw_values["WIDTH"]
    height_tokens = raw_values["HEIGHT"]
    points_tokens = raw_values["POINTS"]
    if len(width_tokens) != 1 or len(height_tokens) != 1 or len(points_tokens) != 1:
        raise AuditError("WIDTH/HEIGHT/POINTS must each have exactly one value")
    width = _nonnegative_int(width_tokens[0], "WIDTH")
    height = _nonnegative_int(height_tokens[0], "HEIGHT")
    points = _nonnegative_int(points_tokens[0], "POINTS")
    if height < 1:
        raise AuditError("HEIGHT must be at least 1")
    if width * height != points:
        raise AuditError("WIDTH*HEIGHT != POINTS (%d*%d != %d)" % (width, height, points))

    for name in ("x", "y", "z"):
        index = fields.index(name) if name in fields else None
        if index is None:
            raise AuditError("required XYZ field %r is missing" % name)
        if types[index] != "F" or counts[index] != 1:
            raise AuditError("%s must be a scalar floating-point field" % name)
    for name in ("rgb",) + SOURCE_FIELDS:
        index = fields.index(name) if name in fields else None
        if index is not None and counts[index] != 1:
            raise AuditError("%s must have COUNT 1" % name)

    try:
        dtype = np.dtype({
            "names": list(fields),
            "formats": formats,
            "offsets": offsets,
            "itemsize": point_step,
        })
    except (TypeError, ValueError) as exc:
        raise AuditError("cannot build packed PCD point dtype: %s" % exc) from exc

    return PcdHeader(
        fields=fields, sizes=sizes, types=types, counts=counts,
        width=width, height=height, points=points,
        data_offset=data_offset, point_step=point_step, dtype=dtype,
    )


def _check_file_size(file_size: int, header: PcdHeader, path: Path) -> int:
    expected_payload = header.points * header.point_step
    actual_payload = file_size - header.data_offset
    if actual_payload != expected_payload:
        if actual_payload < expected_payload:
            detail = "truncated payload"
        else:
            detail = "trailing bytes or extra payload after the declared points"
        raise AuditError(
            "%s: %s: expected %d payload bytes (%d points x %d B), found %d" % (
                path, detail, expected_payload, header.points,
                header.point_step, actual_payload))
    return expected_payload


def read_validated_header(path: os.PathLike) -> Tuple[Path, PcdHeader, int]:
    path = Path(path)
    with path.open("rb") as stream:
        header = parse_header(stream)
        file_size = os.fstat(stream.fileno()).st_size
    _check_file_size(file_size, header, path)
    return path, header, file_size


def _chunks(stream, header: PcdHeader, hasher=None) -> Iterator[Tuple[int, np.ndarray]]:
    for start in range(0, header.points, CHUNK_POINTS):
        rows = min(CHUNK_POINTS, header.points - start)
        raw = stream.read(rows * header.point_step)
        if len(raw) != rows * header.point_step:
            raise AuditError("truncated PCD payload near point %d" % (start + len(raw) // header.point_step))
        if hasher is not None:
            hasher(raw)
        yield start, np.frombuffer(raw, dtype=header.dtype, count=rows)


def iter_chunks(path: os.PathLike, header: PcdHeader) -> Iterator[Tuple[int, np.ndarray]]:
    with Path(path).open("rb") as stream:
        stream.seek(header.data_offset)
        for start, chunk in _chunks(stream, header):
            yield start, chunk


def _timestamp_key(value):
    if isinstance(value, np.floating):
        # Exact raw-bit identity: no tolerance, and NaN/-0.0 cannot slip through
        # an "exact" initial/optimized source-order comparison.
        unsigned = np.uint32 if value.dtype.itemsize == 4 else np.uint64
        return ("bits%d" % value.dtype.itemsize, int(value.view(unsigned)))
    if isinstance(value, (float, np.floating)):
        return float(value)
    return int(value)


def _source_key(chunk: np.ndarray, row: int) -> Tuple[int, int, object]:
    return (
        int(chunk["scan_id"][row]),
        int(chunk["point_id"][row]),
        _timestamp_key(chunk["timestamp"][row]),
    )


def _timestamp_bits(chunk: np.ndarray) -> np.ndarray:
    values = np.ascontiguousarray(chunk["timestamp"])
    unsigned_dtype = "<u%d" % values.dtype.itemsize
    return values.view(unsigned_dtype).reshape(-1)


def _rgb_raw(values: np.ndarray):
    values = np.ascontiguousarray(values).reshape(-1)
    unsigned_dtype = "<u%d" % values.dtype.itemsize
    return values.view(unsigned_dtype)


def audit_pcd(path: os.PathLike) -> dict:
    """Stream one PCD and return point/source statistics without modifying it."""
    path = Path(path)
    digest = hashlib.sha256()
    scan_ids = set()
    seen_source_keys = set()
    duplicated_source_keys = set()
    duplicate_source_key_rows = 0
    finite_xyz = 0
    rgb_nonzero = 0
    has_rgb = False

    with path.open("rb") as stream:
        header = parse_header(stream, digest.update)
        file_size = os.fstat(stream.fileno()).st_size
        payload_bytes = _check_file_size(file_size, header, path)
        has_rgb = header.has("rgb")
        has_scan = header.has("scan_id")
        source_available = all(header.has(name) for name in SOURCE_FIELDS)

        for _, chunk in _chunks(stream, header, digest.update):
            rows = len(chunk)
            finite_mask = np.ones(rows, dtype=bool)
            for axis in ("x", "y", "z"):
                finite_mask &= np.isfinite(chunk[axis]).reshape(rows)
            finite_xyz += int(np.count_nonzero(finite_mask))

            if has_rgb:
                raw_rgb = _rgb_raw(chunk["rgb"])
                rgb_index = header.index("rgb")
                if header.sizes[rgb_index] == 4:
                    # Ignore the high padding/alpha byte, matching PCL's RGB
                    # 0x00RRGGBB convention.
                    rgb_mask = np.array(0x00FFFFFF, dtype=raw_rgb.dtype)
                    raw_rgb = np.bitwise_and(raw_rgb, rgb_mask)
                rgb_nonzero += int(np.count_nonzero(raw_rgb))

            if has_scan:
                scan_ids.update(int(value) for value in chunk["scan_id"].reshape(-1))

            if source_available:
                for row in range(rows):
                    key = _source_key(chunk, row)
                    if key in seen_source_keys:
                        duplicate_source_key_rows += 1
                        duplicated_source_keys.add(key)
                    else:
                        seen_source_keys.add(key)

        tail = stream.read(1)
        if tail:
            raise AuditError("%s: trailing bytes after declared PCD payload" % path)

    points = header.points
    rgb_all_zero = points - rgb_nonzero if has_rgb else None
    unique_source_keys = len(seen_source_keys) if source_available else None
    duplicated_key_count = len(duplicated_source_keys) if source_available else None
    source_key_duplicate_rows = duplicate_source_key_rows if source_available else None

    source_stats = {
        "available": source_available,
        "key_fields": list(SOURCE_FIELDS),
        "unique_keys": unique_source_keys,
        "duplicate_rows_after_first_occurrence": source_key_duplicate_rows,
        "duplicated_distinct_keys": duplicated_key_count,
        "duplicates_allowed": True,
        "duplicates_removed": 0,
    }
    rgb_stats = {
        "field_present": has_rgb,
        "nonzero_count": rgb_nonzero if has_rgb else None,
        "all_zero_count": rgb_all_zero,
        # For 4-byte RGB, only 0x00FFFFFF is tested; high byte is ignored.
        "nonzero_mask": "0x00FFFFFF" if has_rgb and header.sizes[header.index("rgb")] == 4 else None,
    }

    return {
        "path": str(path.resolve()),
        "sha256": digest.hexdigest(),
        "bytes": file_size,
        "payload_bytes": payload_bytes,
        "header_bytes": header.data_offset,
        "point_count": points,
        "points": points,
        "width": header.width,
        "height": header.height,
        "point_step_bytes": header.point_step,
        "fields": list(header.fields),
        "sizes": list(header.sizes),
        "types": list(header.types),
        "counts": list(header.counts),
        "data": "binary",
        "finite_xyz_count": finite_xyz,
        "nonfinite_xyz_count": points - finite_xyz,
        "rgb_nonzero_count": rgb_nonzero if has_rgb else None,
        "rgb_all_zero_count": rgb_all_zero,
        "rgb": rgb_stats,
        "scan_id_count": len(scan_ids) if has_scan else None,
        "unique_source_key_count": unique_source_keys,
        # The top-level duplicate count is rows after each key's first row.
        "duplicate_source_keys": source_key_duplicate_rows,
        "duplicate_source_key_count": source_key_duplicate_rows,
        "source_key_duplicate_count": source_key_duplicate_rows,
        "duplicate_source_key_rows": source_key_duplicate_rows,
        # Distinct keys occurring at least twice are reported separately.
        "duplicated_distinct_source_keys": duplicated_key_count,
        "distinct_duplicate_source_key_count": duplicated_key_count,
        "source_keys": source_stats,
        "contract": {
            "voxel_downsample": 0,
            "spatial_dedup": False,
            "rgb_voxel_size": 0,
            "keep_duplicate_source_points": True,
            "points_removed_by_audit": 0,
        },
    }


def _require_source_fields(header: PcdHeader, path: Path) -> None:
    missing = [name for name in SOURCE_FIELDS if not header.has(name)]
    if missing:
        raise AuditError("%s: source comparison requires missing fields: %s" % (
            path, ", ".join(missing)))


def compare_source_order(initial_path: os.PathLike, optimized_path: os.PathLike) -> dict:
    """Require equal point counts and row-wise scan_id/point_id/timestamp."""
    initial_path, initial_header, _ = read_validated_header(initial_path)
    optimized_path, optimized_header, _ = read_validated_header(optimized_path)
    _require_source_fields(initial_header, initial_path)
    _require_source_fields(optimized_header, optimized_path)

    if initial_header.points != optimized_header.points:
        raise SourceMismatchError(
            "source point count differs: initial=%d optimized=%d" % (
                initial_header.points, optimized_header.points))

    initial_chunks = iter_chunks(initial_path, initial_header)
    optimized_chunks = iter_chunks(optimized_path, optimized_header)
    compared = 0
    for (start_a, chunk_a), (start_b, chunk_b) in zip(initial_chunks, optimized_chunks):
        if start_a != start_b or len(chunk_a) != len(chunk_b):
            raise SourceMismatchError("source comparison chunk alignment failed")
        mismatch = (
            (chunk_a["scan_id"].reshape(-1) != chunk_b["scan_id"].reshape(-1)) |
            (chunk_a["point_id"].reshape(-1) != chunk_b["point_id"].reshape(-1)) |
            (_timestamp_bits(chunk_a) != _timestamp_bits(chunk_b))
        )
        if np.any(mismatch):
            row = int(np.flatnonzero(mismatch)[0])
            row_number = start_a + row
            key_a = _source_key(chunk_a, row)
            key_b = _source_key(chunk_b, row)
            raise SourceMismatchError(
                "source order/identity mismatch at row %d: initial(scan_id=%r, point_id=%r, timestamp=%r) "
                "!= optimized(scan_id=%r, point_id=%r, timestamp=%r)" % (
                    row_number, key_a[0], key_a[1], key_a[2],
                    key_b[0], key_b[1], key_b[2]))
        compared += len(chunk_a)

    return {
        "match": True,
        "points_compared": compared,
        "source_order_exact": True,
        "scan_id_exact": True,
        "point_id_exact": True,
        "timestamp_exact": True,
        "comparison": "row-by-row; no sorting, key collapsing or tolerance",
        "duplicate_keys_compared_by_position": True,
    }


def compare_xyz_displacements(initial_path: os.PathLike,
                               optimized_path: os.PathLike) -> dict:
    """Measure row-wise world displacement without interpreting it as accuracy.

    The caller must already have established exact source-order equality.
    Distances are accumulated only for evaluation; no point is written, sampled
    for delivery, collapsed or removed.
    """
    initial_path, initial_header, _ = read_validated_header(initial_path)
    optimized_path, optimized_header, _ = read_validated_header(optimized_path)
    if initial_header.points != optimized_header.points:
        raise SourceMismatchError("cannot measure displacement with unequal point counts")
    distances = []
    nonfinite_rows = 0
    squared_sum = 0.0
    for (_, chunk_a), (_, chunk_b) in zip(
            iter_chunks(initial_path, initial_header),
            iter_chunks(optimized_path, optimized_header)):
        xyz_a = np.column_stack([
            chunk_a[axis].reshape(-1).astype(np.float64) for axis in ("x", "y", "z")
        ])
        xyz_b = np.column_stack([
            chunk_b[axis].reshape(-1).astype(np.float64) for axis in ("x", "y", "z")
        ])
        finite = np.isfinite(xyz_a).all(axis=1) & np.isfinite(xyz_b).all(axis=1)
        nonfinite_rows += int(np.count_nonzero(~finite))
        delta = np.linalg.norm(xyz_b[finite] - xyz_a[finite], axis=1)
        if delta.size:
            distances.append(delta)
            squared_sum += float(np.dot(delta, delta))

    values = np.concatenate(distances) if distances else np.empty(0, dtype=np.float64)
    result = {
        "interpretation": (
            "World-position change between two reconstructions. It combines the "
            "supplied trajectory/extrinsic differences and is not point accuracy."
        ),
        "points_compared": initial_header.points,
        "finite_displacement_count": int(values.size),
        "nonfinite_xyz_rows": nonfinite_rows,
        "thresholds_m": {},
    }
    if values.size:
        result.update({
            "mean_m": float(np.mean(values)),
            "rmse_m": float(np.sqrt(squared_sum / values.size)),
            "median_m": float(np.percentile(values, 50)),
            "p90_m": float(np.percentile(values, 90)),
            "p95_m": float(np.percentile(values, 95)),
            "p99_m": float(np.percentile(values, 99)),
            "p999_m": float(np.percentile(values, 99.9)),
            "max_m": float(np.max(values)),
        })
        for threshold in (0.01, 0.05, 0.10, 0.20, 0.50, 1.0):
            count = int(np.count_nonzero(values > threshold))
            result["thresholds_m"][str(threshold)] = {
                "strictly_greater_count": count,
                "fraction_of_finite": float(count / values.size),
            }
    return result


def _read_timestamps_from_tum(path: os.PathLike) -> np.ndarray:
    """Read only TUM timestamps for query-coverage classification."""
    stamps = []
    with Path(path).open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            text = line.strip()
            if not text or text.startswith("#"):
                continue
            fields = text.split()
            try:
                stamp = float(fields[0])
            except (ValueError, IndexError) as exc:
                raise AuditError("invalid TUM timestamp at %s:%d" % (path, line_number)) from exc
            if not np.isfinite(stamp):
                raise AuditError("nonfinite TUM timestamp at %s:%d" % (path, line_number))
            stamps.append(stamp)
    if not stamps:
        raise AuditError("TUM contains no valid timestamps: %s" % path)
    values = np.asarray(stamps, dtype=np.float64)
    values.sort()
    unique = []
    for value in values:
        if not unique or abs(value - unique[-1]) > 1e-9:
            unique.append(value)
    return np.asarray(unique, dtype=np.float64)


def audit_point_time_coverage(pcd_path: os.PathLike, tum_path: os.PathLike,
                              max_interpolation_gap_s: float = 0.25,
                              endpoint_extrapolation_window_s: float = 0.15) -> dict:
    """Classify each exported point's trajectory query at its exact timestamp.

    This mirrors TrajectoryEvaluator's default exact/gap/endpoint semantics for
    diagnostics. It never changes timestamps or point coordinates.
    """
    if max_interpolation_gap_s <= 0.0 or endpoint_extrapolation_window_s < 0.0:
        raise AuditError("invalid trajectory coverage thresholds")
    pcd_path, header, _ = read_validated_header(pcd_path)
    if not header.has("timestamp"):
        raise AuditError("coverage audit requires the point timestamp field")
    tum_path = Path(tum_path)
    stamps = _read_timestamps_from_tum(tum_path)
    counts = {
        "exact": 0,
        "interpolated": 0,
        "endpoint_extrapolated": 0,
        "before_start": 0,
        "after_end": 0,
        "after_end_outside_span_total": 0,
        "gap": 0,
        "nonfinite_timestamp": 0,
    }
    max_bracket_dt_s = 0.0
    with pcd_path.open("rb") as stream:
        stream.seek(header.data_offset)
        for _, chunk in _chunks(stream, header):
            times = np.asarray(chunk["timestamp"]).reshape(-1).astype(np.float64)
            finite = np.isfinite(times)
            counts["nonfinite_timestamp"] += int(np.count_nonzero(~finite))
            valid_times = times[finite]
            if valid_times.size == 0:
                continue
            insertion = np.searchsorted(stamps, valid_times, side="left")
            n = len(stamps)
            at_first = insertion == 0
            first_exact = at_first & (np.abs(stamps[0] - valid_times) <= 1e-9)
            before = at_first & ~first_exact
            after = insertion == n
            exact = np.zeros(valid_times.shape, dtype=bool)
            exact[first_exact] = True
            interior = ~at_first & ~after
            exact[interior] = np.abs(
                stamps[insertion[interior]] - valid_times[interior]) <= 1e-9
            counts["before_start"] += int(np.count_nonzero(before))

            bracket_left = insertion[interior] - 1
            bracket_right = insertion[interior]
            dt = stamps[bracket_right] - stamps[bracket_left]
            if dt.size:
                max_bracket_dt_s = max(max_bracket_dt_s, float(np.max(dt)))
            gap = dt > max_interpolation_gap_s
            exact_interior = exact[interior]
            gap &= ~exact_interior
            counts["gap"] += int(np.count_nonzero(gap))
            counts["exact"] += int(np.count_nonzero(exact_interior))
            counts["exact"] += int(np.count_nonzero(first_exact))
            counts["interpolated"] += int(np.count_nonzero(~gap & ~exact_interior))

            # Points beyond the end were not in the interior set. Count the
            # subset accepted by the same bounded one-interval extrapolation
            # rule as TrajectoryEvaluator. after_end is the rejected remainder,
            # so query-status counts partition all finite rows.
            end_times = valid_times[after]
            if end_times.size:
                previous_dt = stamps[-1] - stamps[-2] if n >= 2 else 0.0
                extrapolated = (
                    (end_times - stamps[-1] <= endpoint_extrapolation_window_s) &
                    (previous_dt > 0.0) &
                    (end_times - stamps[-1] <= previous_dt)
                )
                extrapolated_count = int(np.count_nonzero(extrapolated))
                after_total = int(end_times.size)
                counts["endpoint_extrapolated"] += extrapolated_count
                counts["after_end"] += after_total - extrapolated_count
                counts["after_end_outside_span_total"] += after_total

    total = header.points
    covered = counts["exact"] + counts["interpolated"] + counts["endpoint_extrapolated"]
    return {
        "pcd": str(pcd_path.resolve()),
        "tum": str(tum_path.resolve()),
        "tum_timestamp_count": int(len(stamps)),
        "tum_start_s": float(stamps[0]),
        "tum_end_s": float(stamps[-1]),
        "point_count": total,
        "max_interpolation_gap_s": max_interpolation_gap_s,
        "endpoint_extrapolation_window_s": endpoint_extrapolation_window_s,
        "counts": counts,
        "coverage_fraction_of_all_rows": float(covered / total) if total else None,
        "max_queried_bracket_dt_s": max_bracket_dt_s,
        "semantics": (
            "Query-status diagnostic at each exported point timestamp; "
            "coverage is not trajectory or map accuracy. after_end includes "
            "endpoint_extrapolated rows outside the strict TUM span."
        ),
    }


def load_reference_xyz(path: os.PathLike) -> Tuple[np.ndarray, dict]:
    """Load finite reference XYZ for cKDTree; never writes the reference."""
    path, header, file_size = read_validated_header(path)
    pieces = []
    total = 0
    nonfinite = 0
    for _, chunk in iter_chunks(path, header):
        xyz = np.column_stack([
            chunk["x"].reshape(-1).astype(np.float64),
            chunk["y"].reshape(-1).astype(np.float64),
            chunk["z"].reshape(-1).astype(np.float64),
        ])
        total += len(xyz)
        finite_mask = np.isfinite(xyz).all(axis=1)
        nonfinite += int(np.count_nonzero(~finite_mask))
        if np.any(finite_mask):
            pieces.append(xyz[finite_mask])
    xyz = np.concatenate(pieces, axis=0) if pieces else np.empty((0, 3), dtype=np.float64)
    stats = {
        "path": str(path.resolve()),
        "bytes": file_size,
        "reference_points": total,
        "reference_finite_xyz": len(xyz),
        "reference_nonfinite_xyz": nonfinite,
    }
    return xyz, stats


def _sample_source_xyz(path: Path, header: PcdHeader, selected: np.ndarray) -> Tuple[np.ndarray, int]:
    """Read only preselected source rows; sampling is evaluation-only."""
    pieces = []
    nonfinite = 0
    selected = np.asarray(selected, dtype=np.int64)
    for start, chunk in iter_chunks(path, header):
        end = start + len(chunk)
        lo = int(np.searchsorted(selected, start, side="left"))
        hi = int(np.searchsorted(selected, end, side="left"))
        if lo == hi:
            continue
        local = selected[lo:hi] - start
        xyz = np.column_stack([
            chunk["x"][local].reshape(-1).astype(np.float64),
            chunk["y"][local].reshape(-1).astype(np.float64),
            chunk["z"][local].reshape(-1).astype(np.float64),
        ])
        finite_mask = np.isfinite(xyz).all(axis=1)
        nonfinite += int(np.count_nonzero(~finite_mask))
        if np.any(finite_mask):
            pieces.append(xyz[finite_mask])
    xyz = np.concatenate(pieces, axis=0) if pieces else np.empty((0, 3), dtype=np.float64)
    return xyz, nonfinite


def reference_nearest_neighbors(
    source_path: os.PathLike,
    reference_path: os.PathLike,
    sample_size: int,
    seed: int,
) -> dict:
    source_path, source_header, _ = read_validated_header(source_path)
    base = {
        "evaluation_sampling_only": True,
        "source_points": source_header.points,
        "sample_size_requested": sample_size,
        "seed": seed,
        "independent_truth": False,
        "metric": "nearest-neighbour Euclidean distance in metres",
    }
    try:
        from scipy.spatial import cKDTree
    except ImportError:
        _, reference_header, _ = read_validated_header(reference_path)
        base.update({
            "status": "skipped",
            "reason": "scipy_unavailable",
            "reference_points": reference_header.points,
            "message": "Install SciPy to enable cKDTree nearest-neighbour statistics.",
        })
        return base

    reference_xyz, reference_stats = load_reference_xyz(reference_path)
    base.update(reference_stats)
    if len(reference_xyz) == 0:
        base.update({"status": "skipped", "reason": "reference_has_no_finite_xyz"})
        return base

    if sample_size <= 0:
        raise AuditError("--sample-size must be positive")
    rng = np.random.default_rng(seed)
    if source_header.points <= sample_size:
        selected = np.arange(source_header.points, dtype=np.int64)
    else:
        selected = rng.choice(source_header.points, size=sample_size, replace=False)
        selected.sort()
    sampled_xyz, nonfinite = _sample_source_xyz(source_path, source_header, selected)
    base.update({
        "selected_source_rows": len(selected),
        "sampled_nonfinite_xyz_excluded": nonfinite,
        "evaluated_points": len(sampled_xyz),
    })
    if len(sampled_xyz) == 0:
        base.update({"status": "skipped", "reason": "source_sample_has_no_finite_xyz"})
        return base

    distances, _ = cKDTree(reference_xyz).query(sampled_xyz, k=1, workers=1)
    distances = np.asarray(distances, dtype=np.float64).reshape(-1)
    finite_distances = distances[np.isfinite(distances)]
    base["nonfinite_distances_excluded"] = int(len(distances) - len(finite_distances))
    if len(finite_distances) == 0:
        base.update({"status": "skipped", "reason": "all_nearest_neighbour_distances_nonfinite"})
        return base

    base.update({
        "status": "ok",
        "distance_mean_m": float(np.mean(finite_distances)),
        "distance_median_m": float(np.median(finite_distances)),
        "distance_p90_m": float(np.percentile(finite_distances, 90)),
        "distance_p95_m": float(np.percentile(finite_distances, 95)),
        "distance_p99_m": float(np.percentile(finite_distances, 99)),
        "distance_max_m": float(np.max(finite_distances)),
        "distance_gt_5cm_fraction": float(np.mean(finite_distances > 0.05)),
        "interpretation": (
            "Nearest-neighbour consistency mixes density, coverage, missing surfaces "
            "and tangential slide; it is not independent per-point accuracy."
        ),
    })
    return base


def _parse_bool(value: str) -> bool:
    lowered = value.strip().lower()
    if lowered in ("true", "1", "yes", "y"):
        return True
    if lowered in ("false", "0", "no", "n"):
        return False
    raise argparse.ArgumentTypeError("expected true or false, got %r" % value)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcd", nargs="?", help="primary PCD (or initial PCD for a two-file comparison)")
    parser.add_argument("optimized_positional", nargs="?", help="optional second/optimized PCD")
    parser.add_argument("--initial", "--initial-pcd", dest="initial_option",
                        help="initial PCD for source-order comparison")
    parser.add_argument("--optimized", "--optimized-pcd", dest="optimized",
                        help="optimized PCD for source-order comparison")
    parser.add_argument("--reference-map", help="optional reference PCD for evaluation-only NN statistics")
    parser.add_argument("--trajectory-coverage",
                        help="optional TUM used to classify point-time query coverage")
    parser.add_argument("--coverage-gap-s", type=float, default=0.25,
                        help="maximum interpolated bracket for coverage diagnostics")
    parser.add_argument("--coverage-endpoint-s", type=float, default=0.15,
                        help="maximum endpoint extrapolation window for coverage diagnostics")
    parser.add_argument("--output", help="write JSON audit to this path (stdout is always emitted)")
    parser.add_argument("--same-source", type=_parse_bool, default=True, metavar="{true,false}",
                        help="whether evaluated/reference inputs may share source provenance (default true)")
    parser.add_argument("--sample-size", type=int, default=100000,
                        help="maximum randomly selected source rows for NN evaluation (default 100000)")
    parser.add_argument("--seed", type=int, default=276, help="fixed NN sampling seed (default 276)")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.sample_size <= 0:
        parser.error("--sample-size must be positive")

    if args.initial_option and args.pcd:
        parser.error("use either positional PCD or --initial, not both")
    if args.optimized_positional and args.optimized:
        parser.error("optimized PCD specified both positionally and with --optimized")
    if args.optimized_positional and not (args.initial_option or args.pcd):
        parser.error("two positional PCDs require an initial PCD")
    initial = args.initial_option or args.pcd
    optimized = args.optimized or args.optimized_positional
    if not initial:
        parser.error("a primary PCD or --initial is required")
    if optimized and not initial:
        parser.error("--optimized requires an initial PCD")

    input_paths = [Path(initial)]
    if optimized:
        input_paths.append(Path(optimized))
    if args.reference_map:
        input_paths.append(Path(args.reference_map))
    output = Path(args.output) if args.output else None
    if output is not None:
        output_resolved = output.resolve()
        if output_resolved in {path.resolve() for path in input_paths}:
            print("audit failed: --output must not overwrite an input PCD", file=sys.stderr)
            return 2

    try:
        report = audit_pcd(initial)
        report["schema"] = SCHEMA
        if optimized:
            optimized_report = audit_pcd(optimized)
            comparison = compare_source_order(initial, optimized)
            report["initial_optimized_comparison"] = comparison
            report["xyz_displacement"] = compare_xyz_displacements(initial, optimized)
            report["optimized"] = {
                "path": optimized_report["path"],
                "sha256": optimized_report["sha256"],
                "bytes": optimized_report["bytes"],
                "point_count": optimized_report["point_count"],
                "finite_xyz_count": optimized_report["finite_xyz_count"],
                "rgb_nonzero_count": optimized_report["rgb_nonzero_count"],
                "rgb_all_zero_count": optimized_report["rgb_all_zero_count"],
                "scan_id_count": optimized_report["scan_id_count"],
                "source_key_duplicate_count": optimized_report["source_key_duplicate_count"],
            }
        else:
            report["initial_optimized_comparison"] = None
            report["xyz_displacement"] = None

        if args.trajectory_coverage:
            report["trajectory_coverage"] = audit_point_time_coverage(
                initial, args.trajectory_coverage,
                max_interpolation_gap_s=args.coverage_gap_s,
                endpoint_extrapolation_window_s=args.coverage_endpoint_s)
        else:
            report["trajectory_coverage"] = None

        if args.reference_map:
            report["reference_nn"] = reference_nearest_neighbors(
                initial, args.reference_map, args.sample_size, args.seed)
        else:
            report["reference_nn"] = {"status": "not_requested", "independent_truth": False}

        if args.same_source:
            warning = (
                "same_source=true: evaluated and reference inputs may share the same "
                "source; NN is same-source consistency, not independent truth."
            )
        else:
            warning = (
                "same_source=false is user-declared and not independently verified; "
                "NN remains nearest-neighbour consistency, not independent surveyed truth."
            )
        report["provenance"] = {
            "same_source": args.same_source,
            "same_source_user_declared": True,
            "nn_is_independent_truth": False,
            "warning": warning,
        }

        text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
        if output is not None:
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(text, encoding="utf-8")
        print(text, end="")
        return 0
    except (AuditError, OSError) as exc:
        print("audit failed: %s" % exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
