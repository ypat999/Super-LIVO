#!/usr/bin/env python3
"""Read-only XYZRGB PCD colour diagnostics using only Python and numpy.

Text/blue ROIs and G thresholds are inherited from voxel_color_consistency.py.
This evaluates colour consistency, not camera reprojection error.
"""

import argparse
import hashlib
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

SCHEMA_VERSION = 1
# x, y, z in the common LIO world frame used by the Bright wall maps.
REGIONS = {
    "text": ((3.50, 6.50), (-4.25, -3.35), (1.80, 2.20)),
    "blue": ((3.50, 6.50), (-4.25, -3.35), (2.235, 2.325)),
}
REGION_NAMES = {"text": "text", "blue": "blue_control"}
MIN_FRAMES = 3
MIN_DECISIONS = 3
GREEN_LEVELS = (0, 5, 25, 50, 75, 90, 95, 99, 100)


class PcdError(ValueError):
    pass


def parse_roi(text):
    try:
        values = [float(v) for v in text.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected xmin,xmax,ymin,ymax,zmin,zmax") from exc
    if len(values) != 6 or not np.isfinite(values).all():
        raise argparse.ArgumentTypeError("ROI needs six finite numbers")
    box = tuple((values[i], values[i + 1]) for i in (0, 2, 4))
    if any(lo > hi for lo, hi in box):
        raise argparse.ArgumentTypeError("ROI minimum exceeds maximum")
    return box


def box_list(box):
    return [[lo, hi] for lo, hi in box]


def input_metadata(path):
    path = Path(path).resolve()
    if not path.is_file():
        raise PcdError(f"input PCD not found: {path}")
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": str(path), "bytes": path.stat().st_size, "sha256": digest.hexdigest()}


def load_pcd(path):
    """Return float64 Nx3 xyz and raw uint32 PCL rgb bit patterns."""
    path = Path(path)
    header = {}
    with path.open("rb") as stream:
        for raw in stream:
            if len(raw) > 1024 * 1024:
                raise PcdError(f"{path}: header line too long")
            line = raw.decode("ascii").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == "DATA":
                if len(parts) != 2:
                    raise PcdError(f"{path}: malformed DATA line")
                mode = parts[1].lower()
                break
            if key in header:
                raise PcdError(f"{path}: duplicate {key}")
            header[key] = parts[1:]
        else:
            raise PcdError(f"{path}: missing DATA")

        try:
            names = [v.lower() for v in header["FIELDS"]]
            sizes = [int(v) for v in header["SIZE"]]
            types = [v.upper() for v in header["TYPE"]]
            counts = [int(v) for v in header.get("COUNT", ["1"] * len(names))]
            points = int(header["POINTS"][0])
            width = int(header["WIDTH"][0])
            height = int(header["HEIGHT"][0])
        except (KeyError, IndexError, ValueError) as exc:
            raise PcdError(f"{path}: incomplete or invalid PCD header: {exc}") from exc

        if points < 0 or width < 0 or height < 0 or width * height != points:
            raise PcdError(f"{path}: inconsistent WIDTH/HEIGHT/POINTS")
        if len(names) != len(sizes) or len(names) != len(types) or len(names) != len(counts):
            raise PcdError(f"{path}: FIELDS/SIZE/TYPE/COUNT length mismatch")
        if names != ["x", "y", "z", "rgb"] or counts != [1, 1, 1, 1]:
            raise PcdError(f"{path}: only x y z rgb, COUNT 1 1 1 1 is supported; got {names}/{counts}")
        if sizes != [4, 4, 4, 4] or types[:3] != ["F", "F", "F"] or types[3] not in ("U", "F"):
            raise PcdError(
                f"{path}: unsupported layout; need SIZE 4 4 4 4, TYPE F F F U/F, "
                f"got SIZE {sizes}, TYPE {types}"
            )

        if mode == "binary":
            dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
            data = np.fromfile(stream, dtype=dtype, count=points)
            if len(data) != points or stream.read(1):
                raise PcdError(f"{path}: binary payload length does not match POINTS={points}")
            xyz = np.column_stack((data["x"], data["y"], data["z"])).astype(np.float64)
            return xyz, data["rgb"].copy()

        if mode != "ascii":
            raise PcdError(f"{path}: unsupported DATA {mode!r}; need binary or ascii")
        if points == 0:
            return np.empty((0, 3)), np.empty(0, dtype="<u4")
        try:
            rows = np.loadtxt(stream, dtype=np.float64, ndmin=2, comments="#")
        except ValueError as exc:
            raise PcdError(f"{path}: invalid ascii payload: {exc}") from exc
        if points == 0 and rows.size == 0:
            return np.empty((0, 3)), np.empty(0, dtype="<u4")
        if rows.shape != (points, 4):
            raise PcdError(f"{path}: ascii payload shape {rows.shape}, expected {(points, 4)}")
        if types[3] == "F":
            rgb = rows[:, 3].astype("<f4").view("<u4")
        else:
            packed = rows[:, 3]
            if (not np.isfinite(packed).all() or np.any(packed < 0) or
                    np.any(packed > 0xFFFFFFFF) or np.any(packed != np.floor(packed))):
                raise PcdError(f"{path}: ascii rgb must contain finite uint32 integers for TYPE U")
            rgb = packed.astype("<u4")
        return rows[:, :3].copy(), rgb


def roi_mask(xyz, box, strict_x=False):
    mask = np.isfinite(xyz).all(axis=1)
    for axis, (lo, hi) in enumerate(box):
        if axis == 0 and strict_x:
            mask &= (xyz[:, axis] > lo) & (xyz[:, axis] < hi)
        else:
            mask &= (xyz[:, axis] >= lo) & (xyz[:, axis] <= hi)
    return mask


def read_roi(path, box, strict_x=False):
    xyz, rgb = load_pcd(path)
    finite = int(np.isfinite(xyz).all(axis=1).sum())
    mask = roi_mask(xyz, box, strict_x=strict_x)
    counts = {"total_points": int(len(xyz)), "finite_xyz_points": finite,
              "roi_points": int(mask.sum())}
    return counts, xyz[mask], rgb[mask]


def decode_rgb(rgb):
    return np.column_stack(((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255)).astype(np.uint8)


def fraction(numerator, denominator, reason):
    return {"numerator": int(numerator) if numerator is not None else None,
            "denominator": int(denominator),
            "value": float(numerator) / denominator if denominator and numerator is not None else None,
            "reason": None if denominator and numerator is not None else reason}


def distribution(values, reason):
    if not values:
        return {"n": 0, "median": None, "p90": None, "reason": reason}
    values = np.asarray(values, dtype=np.float64)
    return {"n": int(len(values)), "median": float(np.median(values)),
            "p90": float(np.percentile(values, 90)), "reason": None}


def valid_color_summary(valid, roi_points, zero_points, gray_points):
    """Summarize non-black RGB; valid is an Nx3 uint8 array."""
    count = len(valid)
    reason = None if count else ("no_roi_points" if roi_points == 0 else "no_valid_nonblack_rgb_points")
    result = {
        "valid_colored_points": int(count),
        "nonzero_rgb_points": int(count),
        "zero_rgb_points": int(zero_points),
        "gray128_placeholder_points": int(gray_points),
        "valid_color_fraction_of_roi": fraction(count, roi_points, "no_roi_points"),
        "rgb_mean": None,
        "green_quantiles": None,
        "green_quantile_levels_percent": list(GREEN_LEVELS),
        "reason": reason,
    }
    if count:
        result["rgb_mean"] = [float(v) for v in valid.mean(axis=0, dtype=np.float64)]
        green = valid[:, 1].astype(np.float64)
        result["green_quantiles"] = {
            f"p{level:02d}": float(value)
            for level, value in zip(GREEN_LEVELS, np.percentile(green, GREEN_LEVELS))
        }
    return result


def color_summary(rgb):
    color = decode_rgb(rgb)
    valid_mask = np.any(color != 0, axis=1) if len(color) else np.empty(0, dtype=bool)
    gray = np.all(color == 128, axis=1) if len(color) else np.empty(0, dtype=bool)
    valid = color[valid_mask]
    summary = valid_color_summary(valid, len(color), int((~valid_mask).sum()), int(gray.sum()))
    return summary, valid


def run_roi(paths, box):
    files = []
    count_keys = ("total_points", "finite_xyz_points", "roi_points")
    totals = {key: 0 for key in count_keys}
    valid_parts = []
    zero_total = gray_total = 0
    for path in sorted({str(Path(p).resolve()) for p in paths}):
        meta = input_metadata(path)
        counts, _, rgb = read_roi(path, box)
        summary, valid = color_summary(rgb)
        meta.update(counts)
        meta.update(summary)
        meta["roi_coverage"] = fraction(counts["roi_points"], counts["total_points"], "zero_total_points")
        meta["roi_fraction_of_finite_xyz"] = fraction(
            counts["roi_points"], counts["finite_xyz_points"], "zero_finite_xyz_points")
        files.append(meta)
        for key in count_keys:
            totals[key] += counts[key]
        valid_parts.append(valid)
        zero_total += summary["zero_rgb_points"]
        gray_total += summary["gray128_placeholder_points"]

    valid_all = np.concatenate(valid_parts) if valid_parts else np.empty((0, 3), dtype=np.uint8)
    totals.update(valid_color_summary(valid_all, totals["roi_points"], zero_total, gray_total))
    totals["roi_coverage"] = fraction(totals["roi_points"], totals["total_points"], "zero_total_points")
    return {
        "command": "roi",
        "parameters": {
            "roi": box_list(box), "bounds": "inclusive",
            "valid_color_definition": "any RGB channel nonzero; mean/quantiles use valid nonblack points",
        },
        "inputs": files, "totals": totals,
    }


def voxel_keys(xyz, voxel_size):
    integer = np.floor(xyz / voxel_size).astype(np.int64)
    structured = np.ascontiguousarray(integer).view([("x", "<i8"), ("y", "<i8"), ("z", "<i8")]).reshape(-1)
    return integer, structured


def summarize_voxels(observations, roi_points, bright_g, blue_g, empty_reason=None):
    eligible = decisive = mixed = 0
    minority, g_std = [], []
    bright_obs = blue_obs = neutral_obs = 0
    for rows in observations.values():
        # One row per voxel/frame, with G already median-collapsed within that frame.
        if len(rows) < MIN_FRAMES:
            continue
        eligible += 1
        greens = np.asarray([row[1] for row in rows], dtype=np.float64)
        g_std.append(float(np.std(greens)))  # population std, ddof=0, matching old script
        decisions = [row[2] for row in rows if row[2] != 0]
        bright_obs += sum(c == 1 for c in decisions)
        blue_obs += sum(c == -1 for c in decisions)
        neutral_obs += sum(c == 0 for c in rows)
        if len(decisions) < MIN_DECISIONS:
            continue
        decisive += 1
        npos = sum(c == 1 for c in decisions)
        nneg = sum(c == -1 for c in decisions)
        if npos and nneg:
            mixed += 1
            minority.append(min(npos, nneg) / (npos + nneg))

    observed = len(observations)
    if observed == 0:
        no_eligible = empty_reason or ("no_roi_points" if roi_points == 0 else "no_voxel_observations")
    else:
        no_eligible = "no_voxels_ge3_frames"
    no_decisive = "no_decisive_voxels" if eligible else no_eligible
    no_mixed = "no_mixed_voxels" if decisive else no_decisive
    std_stats = distribution(g_std, no_eligible)
    mixed_fraction = fraction(mixed if decisive else None, decisive, no_decisive)
    return {
        "observed_voxels": observed,
        # Observed denominators remain factual counts; unavailable numerators are null.
        "voxels_ge3_frames": eligible,
        "decisive_voxels": decisive,
        "mixed_text_blue_voxels": mixed if decisive else None,
        "mixed_fraction_of_decisive": mixed_fraction["value"],
        "mixed_fraction": mixed_fraction,
        "decisive_fraction_of_ge3": fraction(decisive, eligible, no_eligible),
        "ge3_fraction_of_observed": fraction(eligible, observed, no_eligible),
        "median_minority_fraction": float(np.median(minority)) if minority else None,
        "minority_fraction_distribution": distribution(minority, no_mixed),
        "median_within_voxel_g_std": std_stats["median"],
        "p90_within_voxel_g_std": std_stats["p90"],
        "within_voxel_g_std": std_stats,
        "class_observations_among_ge3": {
            "bright": bright_obs, "blue": blue_obs, "neutral": neutral_obs,
            "bright_rule": f"g>{bright_g}", "blue_rule": f"g<{blue_g}",
        },
        "reason": None if decisive else no_decisive,
    }


def run_voxel(paths, box, voxel_size, bright_g, blue_g, strict_x=False, preset=None,
              blue_only=False):
    if not np.isfinite(voxel_size) or voxel_size <= 0:
        raise PcdError("--voxel-size must be finite and positive")
    if not (0 <= blue_g < bright_g <= 255):
        raise PcdError("thresholds must satisfy 0 <= blue-g < bright-g <= 255")

    paths = sorted({str(Path(p).resolve()) for p in paths})
    inputs = []
    observations = {}
    roi_points_total = candidate_cells = filtered_cells = 0
    for frame_id, path in enumerate(paths):
        meta = input_metadata(path)
        counts, xyz, rgb = read_roi(path, box, strict_x=strict_x)
        summary, _ = color_summary(rgb)
        meta.update(counts)
        meta.update(summary)
        inputs.append(meta)
        roi_points_total += counts["roi_points"]
        if not len(rgb):
            continue

        integer, structured = voxel_keys(xyz, voxel_size)
        _, inverse = np.unique(structured, return_inverse=True)
        inverse = np.asarray(inverse).reshape(-1)
        order = np.argsort(inverse, kind="stable")
        sorted_inverse = inverse[order]
        green = decode_rgb(rgb)[:, 1]
        sorted_green = green[order]
        boundaries = np.r_[0, np.flatnonzero(sorted_inverse[1:] != sorted_inverse[:-1]) + 1, len(order)]
        for start, stop in zip(boundaries[:-1], boundaries[1:]):
            key = tuple(int(v) for v in integer[order[start]])
            # Match the validated legacy diagnostic: collapse all points in a
            # frame/voxel by median G before comparing frames.
            median_g = float(np.median(sorted_green[start:stop]))
            candidate_cells += 1
            if blue_only and median_g >= blue_g:
                filtered_cells += 1
                continue
            category = 1 if median_g > bright_g else (-1 if median_g < blue_g else 0)
            observations.setdefault(key, []).append((frame_id, median_g, category))

    region = preset or "custom"
    empty_reason = "no_blue_observations" if blue_only and candidate_cells == filtered_cells else None
    stats = summarize_voxels(observations, roi_points_total, bright_g, blue_g, empty_reason)
    stats["frame_voxel_observations_before_filter"] = candidate_cells
    stats["frame_voxel_observations_filtered_nonblue"] = filtered_cells
    return {
        "command": "voxel-consistency",
        "parameters": {
            "region": REGION_NAMES.get(region, region), "roi": box_list(box),
            "bounds": "x_open_y_z_inclusive_legacy" if strict_x else "inclusive",
            "voxel_size": voxel_size, "bright_g": bright_g, "blue_g": blue_g,
            "per_frame_voxel_g": "median", "g_std": "population_ddof0",
            "min_frames": MIN_FRAMES, "min_decisive_observations": MIN_DECISIONS,
            "frame_identity": "one resolved input file per frame; duplicate paths collapsed",
            "observation_filter": "blue_only" if blue_only else "all_colors",
            "blue_region_semantics": "--region blue uses all colours by default, matching the legacy spatial control; --blue-only optionally excludes nonblue observations",
        },
        "frames": len(inputs), "inputs": inputs,
        "regions": {REGION_NAMES.get(region, region): stats},
    }


def write_test_pcd(path, xyz, rgb, ascii_mode=False, rgb_type="U"):
    points = len(xyz)
    header = [
        "# generated only by color_quality_eval --self-test", "VERSION 0.7",
        "FIELDS x y z rgb", "SIZE 4 4 4 4", f"TYPE F F F {rgb_type}", "COUNT 1 1 1 1",
        f"WIDTH {points}", "HEIGHT 1", "VIEWPOINT 0 0 0 1 0 0 0", f"POINTS {points}",
        f"DATA {'ascii' if ascii_mode else 'binary'}",
    ]
    with path.open("wb") as stream:
        stream.write(("\n".join(header) + "\n").encode("ascii"))
        if ascii_mode:
            for point, color in zip(xyz, rgb):
                stream.write(f"{point[0]} {point[1]} {point[2]} {int(color)}\n".encode("ascii"))
        else:
            dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
            data = np.empty(points, dtype=dtype)
            data["x"], data["y"], data["z"] = np.asarray(xyz, dtype="<f4").T
            data["rgb"] = np.asarray(rgb, dtype="<u4")
            data.tofile(stream)


def self_test():
    box = ((0.0, 1.0), (0.0, 1.0), (0.0, 1.0))
    bright = (0xFF << 24) | (255 << 16) | (240 << 8) | 255
    blue = (0xFF << 24) | (30 << 16) | (60 << 8) | 200
    outside = (0xFF << 24) | (20 << 16) | (30 << 8) | 40
    with tempfile.TemporaryDirectory(prefix="color_quality_eval_selftest_") as tmp:
        root = Path(tmp)
        paths = []
        for frame in range(3):
            path = root / f"colored_{frame:05d}.pcd"
            xyz = [(0.25, 0.25, 0.25), (0.75, 0.75, 0.75), (2.0, 2.0, 2.0)]
            write_test_pcd(path, xyz, [bright, bright if frame != 1 else blue, outside])
            paths.append(str(path))
        before = Path(paths[0]).read_bytes()

        xyz, rgb = load_pcd(paths[0])
        assert xyz.shape == (3, 3) and rgb.tolist() == [bright, bright, outside]
        assert decode_rgb(rgb)[0].tolist() == [255, 240, 255]
        assert decode_rgb(rgb)[2].tolist() == [20, 30, 40]

        float_rgb_path = root / "float_rgb.pcd"
        write_test_pcd(float_rgb_path, [(0, 0, 0)], [bright], rgb_type="F")
        assert load_pcd(float_rgb_path)[1].tolist() == [bright]

        ascii_path = root / "ascii.pcd"
        write_test_pcd(ascii_path, [(0.1, 0.2, 0.3)], [bright], ascii_mode=True)
        ascii_xyz, ascii_rgb = load_pcd(ascii_path)
        assert np.allclose(ascii_xyz[0], [0.1, 0.2, 0.3], atol=1e-6)
        assert ascii_rgb.tolist() == [bright]

        roi = run_roi(paths[:1], box)["inputs"][0]
        assert roi["total_points"] == 3 and roi["roi_points"] == 2
        assert roi["valid_colored_points"] == 2
        assert roi["roi_coverage"]["numerator"] == 2 and roi["roi_coverage"]["denominator"] == 3
        assert len(roi["sha256"]) == 64 and Path(roi["path"]).is_absolute()
        assert Path(paths[0]).read_bytes() == before
        assert json.dumps(run_roi(paths[:1], box), sort_keys=True) == json.dumps(run_roi(paths[:1], box), sort_keys=True)

        stats = run_voxel(paths, box, 0.1, 118, 92)["regions"]["custom"]
        assert stats["voxels_ge3_frames"] == 2 and stats["decisive_voxels"] == 2
        # One stable-bright voxel and one white/blue/white flipping voxel.
        assert stats["mixed_text_blue_voxels"] == 1
        assert stats["mixed_fraction_of_decisive"] == 0.5
        assert stats["mixed_fraction"]["numerator"] == 1 and stats["mixed_fraction"]["denominator"] == 2
        assert stats["within_voxel_g_std"]["n"] == 2
        assert stats["median_within_voxel_g_std"] is not None and stats["p90_within_voxel_g_std"] is not None

        short = run_voxel(paths[:2], box, 0.1, 118, 92)["regions"]["custom"]
        assert short["mixed_fraction_of_decisive"] is None
        assert short["mixed_fraction"]["numerator"] is None
        assert short["mixed_fraction"]["denominator"] == 0
        assert short["mixed_text_blue_voxels"] is None
        assert short["mixed_fraction"]["reason"] == "no_voxels_ge3_frames"
        assert short["median_within_voxel_g_std"] is None and short["p90_within_voxel_g_std"] is None
        assert short["within_voxel_g_std"]["reason"] == "no_voxels_ge3_frames"

        blue_paths = []
        for frame in range(3):
            path = root / f"blue_{frame}.pcd"
            write_test_pcd(path, [(0.25, 0.25, 0.25)], [blue])
            blue_paths.append(str(path))
        blue_stats = run_voxel(blue_paths, box, 0.1, 118, 92, blue_only=True)["regions"]["custom"]
        assert blue_stats["decisive_voxels"] == 1 and blue_stats["mixed_text_blue_voxels"] == 0
        assert blue_stats["mixed_fraction_of_decisive"] == 0.0

        bad = root / "bad_layout.pcd"
        bad.write_text("VERSION 0.7\nFIELDS x y z intensity rgb\nSIZE 4 4 4 4 4\n"
                       "TYPE F F F F U\nCOUNT 1 1 1 1 1\nWIDTH 0\nHEIGHT 1\n"
                       "POINTS 0\nDATA binary\n", encoding="ascii")
        try:
            load_pcd(bad)
        except PcdError as exc:
            assert "only x y z rgb" in str(exc)
        else:
            raise AssertionError("unsupported PCD layout was silently accepted")

        empty = run_roi(paths[:1], ((5, 6), (5, 6), (5, 6)))["inputs"][0]
        assert empty["rgb_mean"] is None and empty["green_quantiles"] is None
        assert empty["reason"] == "no_roi_points"
        black, _ = color_summary(np.zeros(1, dtype=np.uint32))
        assert black["valid_colored_points"] == 0 and black["rgb_mean"] is None
        assert black["reason"] == "no_valid_nonblack_rgb_points"


def emit(report, output):
    text = json.dumps(report, indent=2, sort_keys=True, ensure_ascii=False, allow_nan=False) + "\n"
    print(text, end="")
    if output:
        output = Path(output).resolve()
        if output in {Path(item["path"]) for item in report.get("inputs", [])}:
            raise PcdError("--output must not overwrite an input PCD")
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(text, encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--self-test", action="store_true", help="run synthetic binary/ascii tests")
    sub = parser.add_subparsers(dest="command")

    roi_parser = sub.add_parser("roi", help="ROI counts and RGB/green summaries")
    roi_parser.add_argument("paths", nargs="+")
    roi_parser.add_argument("--roi", required=True, type=parse_roi, help="xmin,xmax,ymin,ymax,zmin,zmax")
    roi_parser.add_argument("--output", help="optional JSON output path; stdout is always printed")

    voxel_parser = sub.add_parser("voxel-consistency", help="per-frame voxel G/colour consistency")
    voxel_parser.add_argument("paths", nargs="+", help="one PCD per frame")
    voxel_parser.add_argument("--voxel-size", required=True, type=float, help="metres")
    region_group = voxel_parser.add_mutually_exclusive_group(required=True)
    region_group.add_argument("--region", choices=("text", "blue"))
    region_group.add_argument("--roi", type=parse_roi, help="xmin,xmax,ymin,ymax,zmin,zmax")
    voxel_parser.add_argument("--bright-g", type=int, default=118, help="bright if G>value (default 118)")
    voxel_parser.add_argument("--blue-g", type=int, default=92, help="blue if G<value (default 92)")
    voxel_parser.add_argument("--blue-only", action="store_true",
                              help="optionally keep only G<blue-g frame-voxels; default keeps all colors in the spatial ROI")
    voxel_parser.add_argument("--output", help="optional JSON output path; stdout is always printed")

    args = parser.parse_args(argv)
    if args.self_test:
        try:
            self_test()
        except Exception as exc:
            print(f"FAIL: {exc}", file=sys.stderr)
            return 1
        print("PASS: binary/ascii/F-bitfield PCD, xyz/rgb, ROI, stable colour, flip detection, null reasons")
        return 0
    if not args.command:
        parser.error("a subcommand or --self-test is required")

    try:
        if args.command == "roi":
            report = run_roi(args.paths, args.roi)
        else:
            box = REGIONS[args.region] if args.region else args.roi
            blue_only = args.blue_only
            report = run_voxel(args.paths, box, args.voxel_size, args.bright_g, args.blue_g,
                               strict_x=args.region is not None, preset=args.region,
                               blue_only=blue_only)
        report["schema_version"] = SCHEMA_VERSION
        emit(report, args.output)
    except (OSError, PcdError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
