#!/usr/bin/env python3
"""Synthetic binary-PCD tests for the source-preserving audit script."""
import hashlib
import json
import sys
import tempfile
import unittest
from unittest import mock
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts import audit_colored_pcd as audit  # noqa: E402


def make_point(x=1.0, y=2.0, z=3.0, scan_id=7, point_id=11,
               timestamp=100.25, rgb=0):
    return {
        "x": x, "y": y, "z": z, "intensity": 0.5,
        "scan_id": scan_id, "point_id": point_id,
        "timestamp": timestamp, "rgb": rgb,
    }


def write_pcd(path, points, with_rgb=True, extra_trailing=b""):
    fields = ["x", "y", "z", "intensity"]
    sizes = [4, 4, 4, 4]
    types = ["F", "F", "F", "F"]
    if with_rgb:
        fields.append("rgb")
        sizes.append(4)
        types.append("F")
    fields += ["scan_id", "point_id", "timestamp"]
    sizes += [4, 4, 8]
    types += ["U", "U", "F"]

    header = [
        "# synthetic audit fixture",
        "VERSION 0.7",
        "FIELDS " + " ".join(fields),
        "SIZE " + " ".join(str(value) for value in sizes),
        "TYPE " + " ".join(types),
        "COUNT " + " ".join(["1"] * len(fields)),
        "WIDTH %d" % len(points),
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        "POINTS %d" % len(points),
        "DATA binary",
    ]
    dtype = np.dtype([
        ("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
    ] + ([("rgb", "<u4")] if with_rgb else []) + [
        ("scan_id", "<u4"), ("point_id", "<u4"), ("timestamp", "<f8"),
    ])
    records = np.zeros(len(points), dtype=dtype)
    for index, point in enumerate(points):
        for name in dtype.names:
            records[name][index] = point[name]

    path = Path(path)
    with path.open("wb") as stream:
        stream.write(("\n".join(header) + "\n").encode("ascii"))
        stream.write(records.tobytes())
        stream.write(extra_trailing)
    return path


class AuditColoredPcdTest(unittest.TestCase):
    def test_small_binary_roundtrip_rgb_nan_and_duplicate_keys(self):
        nan = float("nan")
        points = [
            make_point(rgb=(255 << 16)),
            make_point(rgb=0),  # Exact duplicate source key and coordinates.
            make_point(point_id=11, timestamp=101.25, rgb=(255 << 16) | (255 << 8) | 255),
            make_point(x=nan, scan_id=8, point_id=12, timestamp=nan, rgb=0),
            make_point(scan_id=8, point_id=12, timestamp=nan, rgb=0),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = write_pcd(Path(tmp) / "colored.pcd", points)
            original = path.read_bytes()
            report = audit.audit_pcd(path)

            self.assertEqual(report["point_count"], 5)
            self.assertEqual(report["point_step_bytes"], 36)
            self.assertEqual(report["finite_xyz_count"], 4)
            self.assertEqual(report["nonfinite_xyz_count"], 1)
            self.assertEqual(report["rgb_nonzero_count"], 2)
            self.assertEqual(report["rgb_all_zero_count"], 3)
            self.assertEqual(report["scan_id_count"], 2)
            self.assertEqual(report["unique_source_key_count"], 3)
            self.assertEqual(report["duplicate_source_keys"], 2)
            self.assertEqual(report["source_key_duplicate_count"], 2)
            self.assertEqual(report["contract"]["voxel_downsample"], 0)
            self.assertIs(report["contract"]["spatial_dedup"], False)
            self.assertEqual(report["contract"]["rgb_voxel_size"], 0)
            self.assertEqual(report["contract"]["points_removed_by_audit"], 0)

            self.assertEqual(report["bytes"], len(original))
            self.assertEqual(report["payload_bytes"], 5 * 36)
            self.assertEqual(report["sha256"], hashlib.sha256(original).hexdigest())
            self.assertEqual(path.read_bytes(), original, "audit must not modify input")

            output = Path(tmp) / "audit.json"
            exit_code = audit.main([
                str(path), "--output", str(output), "--same-source", "false",
            ])
            self.assertEqual(exit_code, 0)
            saved = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(saved["schema"], audit.SCHEMA)
            self.assertFalse(saved["provenance"]["same_source"])
            self.assertFalse(saved["provenance"]["nn_is_independent_truth"])
            self.assertIn("not independent", saved["provenance"]["warning"])
            self.assertEqual(saved["point_count"], 5)

    def test_32_byte_without_rgb_and_exact_source_comparison(self):
        initial_points = [
            make_point(x=1.0, point_id=11),
            make_point(x=4.0, point_id=12, timestamp=100.5),
        ]
        optimized_points = [
            make_point(x=1.25, point_id=11),
            make_point(x=4.5, point_id=12, timestamp=100.5),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            initial = write_pcd(Path(tmp) / "initial.pcd", initial_points, with_rgb=False)
            optimized = write_pcd(Path(tmp) / "optimized.pcd", optimized_points, with_rgb=False)
            report = audit.audit_pcd(initial)
            self.assertEqual(report["point_step_bytes"], 32)
            self.assertFalse(report["rgb"]["field_present"])
            self.assertIsNone(report["rgb_nonzero_count"])
            self.assertIsNone(report["rgb_all_zero_count"])

            comparison = audit.compare_source_order(initial, optimized)
            self.assertTrue(comparison["match"])
            self.assertTrue(comparison["timestamp_exact"])
            self.assertEqual(comparison["points_compared"], 2)

    def test_bad_payload_truncation_and_trailing_bytes_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_pcd(Path(tmp) / "good.pcd", [make_point(), make_point()])
            data = path.read_bytes()
            truncated = Path(tmp) / "truncated.pcd"
            truncated.write_bytes(data[:-1])
            trailing = Path(tmp) / "trailing.pcd"
            trailing.write_bytes(data + b"x")

            for bad, expected in ((truncated, "expected"), (trailing, "trailing")):
                with self.subTest(path=bad.name):
                    with self.assertRaisesRegex(audit.AuditError, expected):
                        audit.audit_pcd(bad)
                    self.assertEqual(audit.main([str(bad)]), 2)

    def test_source_id_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            initial_points = [make_point(point_id=11), make_point(point_id=12)]
            optimized_points = [make_point(point_id=11), make_point(point_id=999)]
            initial = write_pcd(Path(tmp) / "initial.pcd", initial_points)
            optimized = write_pcd(Path(tmp) / "optimized.pcd", optimized_points)

            with self.assertRaisesRegex(audit.SourceMismatchError, "row 1"):
                audit.compare_source_order(initial, optimized)
            exit_code = audit.main([
                "--initial", str(initial), "--optimized", str(optimized),
            ])
            self.assertEqual(exit_code, 2)

    def test_timestamp_comparison_is_exact_including_nan_bits(self):
        nan = float("nan")
        with tempfile.TemporaryDirectory() as tmp:
            initial = write_pcd(Path(tmp) / "initial.pcd", [make_point(timestamp=nan)])
            changed = write_pcd(Path(tmp) / "changed.pcd", [make_point(timestamp=100.25)])
            with self.assertRaisesRegex(audit.SourceMismatchError, "timestamp"):
                audit.compare_source_order(initial, changed)

    def test_xyz_displacements_are_full_row_statistics(self):
        initial_points = [
            make_point(x=1.0, point_id=11),
            make_point(x=4.0, point_id=12, timestamp=100.5),
        ]
        optimized_points = [
            make_point(x=1.25, point_id=11),
            make_point(x=4.5, point_id=12, timestamp=100.5),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            initial = write_pcd(Path(tmp) / "initial.pcd", initial_points, with_rgb=False)
            optimized = write_pcd(Path(tmp) / "optimized.pcd", optimized_points, with_rgb=False)
            result = audit.compare_xyz_displacements(initial, optimized)
            self.assertEqual(result["points_compared"], 2)
            self.assertEqual(result["finite_displacement_count"], 2)
            self.assertAlmostEqual(result["mean_m"], 0.375)
            self.assertAlmostEqual(result["max_m"], 0.5)
            self.assertEqual(result["thresholds_m"]["0.2"]["strictly_greater_count"], 2)
            self.assertEqual(result["thresholds_m"]["0.5"]["strictly_greater_count"], 0)
            self.assertIn("not point accuracy", result["interpretation"])

    def test_point_time_coverage_partitions_query_statuses(self):
        times = [99.0, 100.0, 100.5, 102.0, 103.0, 103.1, 104.0, float("nan")]
        points = [make_point(point_id=index, timestamp=value)
                  for index, value in enumerate(times)]
        with tempfile.TemporaryDirectory() as tmp:
            pcd = write_pcd(Path(tmp) / "timed.pcd", points, with_rgb=False)
            tum = Path(tmp) / "trajectory.tum"
            tum.write_text(
                "# timestamp tx ty tz qx qy qz qw\n"
                + "".join(f"{stamp} 0 0 0 0 0 0 1\n" for stamp in (100.0, 101.0, 103.0)),
                encoding="utf-8")
            result = audit.audit_point_time_coverage(
                pcd, tum, max_interpolation_gap_s=1.0)
            counts = result["counts"]
            self.assertEqual(counts["before_start"], 1)
            self.assertEqual(counts["exact"], 2)
            self.assertEqual(counts["interpolated"], 1)
            self.assertEqual(counts["gap"], 1)
            self.assertEqual(counts["endpoint_extrapolated"], 1)
            self.assertEqual(counts["after_end"], 1)
            self.assertEqual(counts["nonfinite_timestamp"], 1)
            self.assertEqual(counts["after_end_outside_span_total"], 2)
            self.assertEqual(sum(counts[key] for key in (
                "before_start", "exact", "interpolated", "gap",
                "endpoint_extrapolated", "after_end", "nonfinite_timestamp")), len(times))

    def test_reference_without_scipy_reports_skipped(self):
        # Exercise the explicit fallback independently of whether SciPy is
        # installed in the test environment.
        with tempfile.TemporaryDirectory() as tmp:
            source = write_pcd(Path(tmp) / "source.pcd", [make_point()])
            reference = write_pcd(Path(tmp) / "reference.pcd", [make_point()])
            with mock.patch.dict(sys.modules, {"scipy": None, "scipy.spatial": None}):
                result = audit.reference_nearest_neighbors(source, reference, 10, 276)
            self.assertEqual(result["status"], "skipped")
            self.assertEqual(result["reason"], "scipy_unavailable")
            self.assertFalse(result["independent_truth"])


if __name__ == "__main__":
    unittest.main()
