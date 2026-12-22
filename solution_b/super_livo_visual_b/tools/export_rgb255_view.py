#!/usr/bin/env python3
"""Export a record-preserving alpha=255 view of a B-Lite XYZRGBA PCD.

The source PCD is never modified.  This is a per-record visibility filter, not
voxelization, spatial merging, deduplication, recoloring, or coordinate editing.
Only little-endian binary PCD with the exact B-Lite PointXYZRGBA layout is
accepted: fields x y z rgba, four 4-byte fields, POINTSTEP=16.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import struct
import sys
import tempfile
from pathlib import Path
from typing import BinaryIO, Iterator

POINT_STEP = 16
RECORDS_PER_BLOCK = 65536
HEADER_MARKER = b"DATA binary"


class PcdError(RuntimeError):
    pass


def _parse_header(raw: bytes) -> tuple[dict[str, list[str]], int, int]:
    marker_pos = raw.find(HEADER_MARKER)
    if marker_pos < 0:
        raise PcdError("only binary PCD files are supported")
    line_end = raw.find(b"\n", marker_pos)
    if line_end < 0:
        raise PcdError("truncated DATA header")
    header_end = line_end + 1
    try:
        text = raw[:header_end].decode("ascii")
    except UnicodeDecodeError as exc:
        raise PcdError("PCD header is not ASCII") from exc

    fields: dict[str, list[str]] = {}
    for line in text.splitlines():
        parts = line.split()
        if not parts or parts[0].startswith("#"):
            continue
        fields[parts[0]] = parts[1:]

    required = ("FIELDS", "SIZE", "TYPE", "COUNT", "POINTS", "DATA")
    missing = [key for key in required if key not in fields]
    if missing:
        raise PcdError("missing PCD header fields: " + ",".join(missing))
    if fields["DATA"][:1] != ["binary"]:
        raise PcdError("DATA must be binary")
    if fields["FIELDS"][:4] != ["x", "y", "z", "rgba"]:
        raise PcdError("expected leading fields x y z rgba")
    if fields["SIZE"][:4] != ["4", "4", "4", "4"]:
        raise PcdError("expected four 4-byte fields")
    if fields["TYPE"][:4] != ["F", "F", "F", "U"]:
        raise PcdError("expected xyz F and rgba U")
    if fields["COUNT"][:4] != ["1", "1", "1", "1"]:
        raise PcdError("expected scalar x y z rgba fields")
    if "POINTSTEP" in fields and int(fields["POINTSTEP"][0]) != POINT_STEP:
        raise PcdError(f"unsupported POINTSTEP={fields['POINTSTEP'][0]}; expected 16")
    if len(fields["POINTS"]) != 1:
        raise PcdError("invalid POINTS")
    points = int(fields["POINTS"][0])
    if points < 0:
        raise PcdError("negative POINTS")
    return fields, header_end, points


def read_header(path: Path) -> tuple[dict[str, list[str]], int, bytes]:
    with path.open("rb") as f:
        prefix = f.read(65536)
    fields, header_end, _ = _parse_header(prefix)
    return fields, header_end, prefix[:header_end]


def _output_header(original: bytes, retained: int) -> bytes:
    lines = original.decode("ascii").splitlines(keepends=True)
    output: list[str] = []
    replaced = {"WIDTH", "HEIGHT", "POINTS"}
    seen: set[str] = set()
    for line in lines:
        key = line.split(maxsplit=1)[0] if line.strip() else ""
        if key == "WIDTH":
            line = f"WIDTH {retained}\n"
        elif key == "HEIGHT":
            line = "HEIGHT 1\n"
        elif key == "POINTS":
            line = f"POINTS {retained}\n"
        elif key == "ROWSTEP":
            line = f"ROWSTEP {retained * POINT_STEP}\n"
        if key in replaced:
            seen.add(key)
        output.append(line)
    missing = replaced - seen
    if missing:
        raise PcdError("source header lacks: " + ",".join(sorted(missing)))
    return "".join(output).encode("ascii")


def _source_blocks(f: BinaryIO, points: int) -> Iterator[tuple[int, bytes]]:
    remaining = points
    index = 0
    while remaining:
        count = min(remaining, RECORDS_PER_BLOCK)
        payload = f.read(count * POINT_STEP)
        if len(payload) != count * POINT_STEP:
            raise PcdError(f"truncated source payload at point {index}")
        yield index, payload
        index += count
        remaining -= count
    extra = f.read(1)
    if extra:
        raise PcdError("source has trailing bytes beyond POINTS*POINTSTEP")


def _selected(payload: bytes) -> tuple[bytes, int, int, int]:
    kept = bytearray()
    alpha0 = 0
    other = 0
    retained = 0
    for offset in range(0, len(payload), POINT_STEP):
        alpha = payload[offset + 15]
        if alpha == 255:
            kept.extend(payload[offset:offset + POINT_STEP])
            retained += 1
        elif alpha == 0:
            alpha0 += 1
        else:
            other += 1
    return bytes(kept), retained, alpha0, other


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(8 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def verify_selected_records(source: Path, view: Path) -> int:
    """Compare the view byte-for-byte with selected source records."""
    source_fields, source_header_end, _ = read_header(source)
    view_fields, view_header_end, _ = read_header(view)
    source_points = int(source_fields["POINTS"][0])
    view_points = int(view_fields["POINTS"][0])
    if view_fields["FIELDS"] != source_fields["FIELDS"] or \
            view_fields["SIZE"] != source_fields["SIZE"] or \
            view_fields["TYPE"] != source_fields["TYPE"] or \
            view_fields["COUNT"] != source_fields["COUNT"]:
        raise PcdError("view field layout differs from source")

    compared = 0
    with source.open("rb") as src, view.open("rb") as out:
        src.seek(source_header_end)
        out.seek(view_header_end)
        for _, payload in _source_blocks(src, source_points):
            selected, count, _, _ = _selected(payload)
            if out.read(len(selected)) != selected:
                raise PcdError("view record sequence differs from source alpha=255 records")
            compared += count
        if compared != view_points:
            raise PcdError("view POINTS does not match selected source records")
        if out.read(1):
            raise PcdError("view has trailing payload bytes")
    return compared


def export_view(source: Path, output: Path, audit_path: Path,
                overwrite: bool = False) -> dict:
    source = source.resolve()
    output = output.resolve()
    audit_path = audit_path.resolve()
    if source == output:
        raise PcdError("output must differ from source")
    if not source.is_file():
        raise PcdError(f"source does not exist: {source}")
    if not overwrite:
        existing = [str(p) for p in (output, audit_path) if p.exists()]
        if existing:
            raise PcdError("refusing to overwrite existing: " + ", ".join(existing))

    fields, header_end, original_header = read_header(source)
    source_points = int(fields["POINTS"][0])
    output.parent.mkdir(parents=True, exist_ok=True)
    audit_path.parent.mkdir(parents=True, exist_ok=True)

    retained = 0
    alpha0 = 0
    other_alpha = 0
    # First pass: validate the complete payload and determine the final header
    # digit counts before creating the output.  The second pass copies records.
    with source.open("rb") as src:
        src.seek(header_end)
        for _, payload in _source_blocks(src, source_points):
            _, count, zero, other = _selected(payload)
            retained += count
            alpha0 += zero
            other_alpha += other

    temp_name: str | None = None
    try:
        with tempfile.NamedTemporaryFile(
                mode="wb", dir=output.parent, prefix=output.name + ".",
                suffix=".tmp", delete=False) as tmp:
            temp_name = tmp.name
            tmp.write(_output_header(original_header, retained))
            with source.open("rb") as src:
                src.seek(header_end)
                for _, payload in _source_blocks(src, source_points):
                    selected, _, _, _ = _selected(payload)
                    tmp.write(selected)
            tmp.flush()
            os.fsync(tmp.fileno())

        verify_selected_records(source, Path(temp_name))
        os.replace(temp_name, output)
        temp_name = None
    finally:
        if temp_name is not None:
            try:
                os.unlink(temp_name)
            except FileNotFoundError:
                pass

    if not verify_selected_records(source, output) == retained:
        raise PcdError("post-rename verification count mismatch")

    audit = {
        "schema": "b-lite-rgb255-view-v1",
        "source_pcd": str(source),
        "view_pcd": str(output),
        "source_points": source_points,
        "retained_alpha255": retained,
        "excluded_alpha0": alpha0,
        "excluded_other_alpha": other_alpha,
        "source_sha256": _sha256(source),
        "view_sha256": _sha256(output),
        "source_bytes": source.stat().st_size,
        "view_bytes": output.stat().st_size,
        "point_step": POINT_STEP,
        "record_order_preserved": True,
        "source_records_copied_verbatim": True,
        "byte_for_byte_sequence_verified": True,
        "voxel_downsample": False,
        "spatial_merge": False,
        "spatial_dedup": False,
        "cross_frame_duplicates_retained": True,
        "recolored": False,
        "coordinates_modified": False,
        "semantics": (
            "Per-record visibility filter only: view contains source records "
            "with alpha=255. The original full XYZ+alpha PCD is unchanged."
        ),
    }
    audit_path.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
    return audit


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--audit", type=Path)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args(argv)
    audit = args.audit or args.output.parent / "color_view_audit.json"
    try:
        result = export_view(args.input, args.output, audit, args.overwrite)
    except (PcdError, OSError, struct.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(json.dumps({
        "status": "PASS",
        "source_points": result["source_points"],
        "retained_alpha255": result["retained_alpha255"],
        "excluded_alpha0": result["excluded_alpha0"],
        "excluded_other_alpha": result["excluded_other_alpha"],
        "output": result["view_pcd"],
        "audit": str(audit.resolve()),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
