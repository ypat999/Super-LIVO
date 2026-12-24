"""Strict binary PCD parsing for the F35 audit.

The file in this project stores rgb as a FLOAT whose 32 bits are actually a
packed RGB integer.  Never convert that field through float-to-int rounding.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np


_NP_TYPES = {
    ("F", 4): "<f4",
    ("F", 8): "<f8",
    ("U", 1): "u1",
    ("U", 2): "<u2",
    ("U", 4): "<u4",
    ("I", 1): "i1",
    ("I", 2): "<i2",
    ("I", 4): "<i4",
}


@dataclass
class PCDData:
    path: Path
    header: dict[str, Any]
    records: np.ndarray
    xyz: np.ndarray
    rgb: np.ndarray | None
    rgb_bits: np.ndarray | None
    data_offset: int
    expected_payload_bytes: int
    actual_payload_bytes: int
    trailing_bytes: int
    trailing_all_zero: bool


def _parse_header_line(raw: bytes, line_no: int) -> tuple[str, list[str]]:
    try:
        text = raw.decode("ascii").strip()
    except UnicodeDecodeError as exc:
        raise ValueError(f"Non-ASCII PCD header line {line_no}") from exc
    if not text or text.startswith("#"):
        return "", []
    key, *values = text.split()
    return key.upper(), values


def read_pcd(path: str | Path, require_xyz: bool = True) -> PCDData:
    path = Path(path)
    header: dict[str, Any] = {}
    ordered_fields: list[str] = []
    data_offset = 0
    line_no = 0
    with path.open("rb") as handle:
        while True:
            raw = handle.readline()
            line_no += 1
            if not raw:
                raise ValueError("PCD ended before DATA line")
            key, values = _parse_header_line(raw, line_no)
            if not key:
                continue
            if key == "FIELDS":
                ordered_fields = values
            if key == "DATA":
                header[key] = values[0] if len(values) == 1 else values
                data_offset = handle.tell()
                break
            if len(values) == 1:
                header[key] = values[0]
            else:
                header[key] = values

    if header.get("DATA") != "binary":
        raise ValueError(f"Only binary PCD is supported here, got {header.get('DATA')}")
    for required in ("FIELDS", "SIZE", "TYPE", "COUNT", "POINTS"):
        if required not in header:
            raise ValueError(f"Missing PCD header key {required}")

    fields = ordered_fields
    sizes = [int(v) for v in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(v) for v in header["COUNT"]]
    if not (len(fields) == len(sizes) == len(types) == len(counts)):
        raise ValueError("PCD FIELDS/SIZE/TYPE/COUNT length mismatch")
    if any(c < 1 for c in counts):
        raise ValueError("PCD COUNT must be positive")

    dtype_fields = []
    for name, size, kind, count in zip(fields, sizes, types, counts):
        try:
            np_type = _NP_TYPES[(kind, size)]
        except KeyError as exc:
            raise ValueError(f"Unsupported PCD field {name}: {kind}{size}") from exc
        dtype_fields.append((name, np_type, (count,)) if count > 1 else (name, np_type))
    record_dtype = np.dtype(dtype_fields)
    point_count = int(header["POINTS"])
    expected_payload = point_count * record_dtype.itemsize
    file_size = path.stat().st_size
    actual_payload = file_size - data_offset
    trailing = max(0, actual_payload - expected_payload)

    with path.open("rb") as handle:
        handle.seek(data_offset)
        records = np.fromfile(handle, dtype=record_dtype, count=point_count)
        if len(records) != point_count:
            raise ValueError(f"PCD declared {point_count} records, read {len(records)}")
        handle.seek(data_offset + expected_payload)
        trailing_data = handle.read()

    if require_xyz:
        for axis in ("x", "y", "z"):
            if axis not in fields:
                raise ValueError(f"PCD has no {axis} field")
    xyz = np.column_stack([records[axis].astype(np.float64) for axis in ("x", "y", "z")])

    rgb = None
    rgb_bits = None
    if "rgb" in fields:
        rgb_field = records["rgb"]
        if rgb_field.dtype.kind == "f" and rgb_field.dtype.itemsize == 4:
            rgb_bits = rgb_field.view("<u4")
        elif rgb_field.dtype.kind == "u" and rgb_field.dtype.itemsize == 4:
            rgb_bits = rgb_field
        if rgb_bits is not None:
            rgb = np.column_stack([
                (rgb_bits >> 16) & 255,
                (rgb_bits >> 8) & 255,
                rgb_bits & 255,
            ]).astype(np.uint8)

    return PCDData(
        path=path,
        header=header,
        records=records,
        xyz=xyz,
        rgb=rgb,
        rgb_bits=rgb_bits,
        data_offset=data_offset,
        expected_payload_bytes=expected_payload,
        actual_payload_bytes=actual_payload,
        trailing_bytes=trailing,
        trailing_all_zero=bool(len(trailing_data) == 0 or np.all(np.frombuffer(trailing_data, dtype=np.uint8) == 0)),
    )
