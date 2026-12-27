#!/usr/bin/env python3
import hashlib
import importlib.util
import json
import struct
import tempfile
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[1] / "tools" / "export_rgb255_view.py"
SPEC = importlib.util.spec_from_file_location("export_rgb255_view", TOOL)
module = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(module)


def record(x, rgba):
    return struct.pack("<fffI", float(x), 2.0, 3.0, rgba)


def rgba(r, g, b, a):
    return (a << 24) | (r << 16) | (g << 8) | b


def header(points, step=16, fields=("x", "y", "z", "rgba")):
    sizes = ["4"] * len(fields)
    types = ["F", "F", "F", "U"][:len(fields)]
    counts = ["1"] * len(fields)
    return (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        f"FIELDS {' '.join(fields)}\n"
        f"SIZE {' '.join(sizes)}\n"
        f"TYPE {' '.join(types)}\n"
        f"COUNT {' '.join(counts)}\n"
        f"WIDTH {points}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {points}\n"
        f"POINTSTEP {step}\n"
        "DATA binary\n"
    ).encode("ascii")


class ExportRgb255ViewTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def export(self, records, name="source.pcd", **kwargs):
        source = self.root / name
        source.write_bytes(header(len(records)) + b"".join(records))
        output = self.root / "view.pcd"
        audit = self.root / "audit.json"
        result = module.export_view(source, output, audit, **kwargs)
        return source, output, audit, result

    def test_mixed_alpha_copies_exact_records(self):
        records = [
            record(1, rgba(10, 20, 30, 255)),
            record(2, rgba(40, 50, 60, 0)),
            record(3, rgba(70, 80, 90, 255)),
            record(4, rgba(1, 2, 3, 128)),
        ]
        source, output, audit_path, result = self.export(records)
        source_hash = hashlib.sha256(source.read_bytes()).hexdigest()
        self.assertEqual(result["source_points"], 4)
        self.assertEqual(result["retained_alpha255"], 2)
        self.assertEqual(result["excluded_alpha0"], 1)
        self.assertEqual(result["excluded_other_alpha"], 1)

        _, header_end, _ = module.read_header(output)
        payload = output.read_bytes()[header_end:]
        self.assertEqual(payload, records[0] + records[2])
        self.assertEqual(module.verify_selected_records(source, output), 2)
        audit = json.loads(audit_path.read_text())
        self.assertTrue(audit["byte_for_byte_sequence_verified"])
        self.assertFalse(audit["voxel_downsample"])
        self.assertFalse(audit["spatial_dedup"])
        self.assertEqual(audit["source_sha256"], source_hash)
        self.assertEqual(audit["view_sha256"], hashlib.sha256(output.read_bytes()).hexdigest())

    def test_empty_source_and_all_alpha0(self):
        source, output, _, result = self.export([])
        self.assertEqual(result["retained_alpha255"], 0)
        self.assertEqual(output.stat().st_size, len(header(0)))

        records = [record(1, rgba(1, 2, 3, 0))]
        _, output, _, result = self.export(
            records, name="all_zero.pcd", overwrite=True)
        self.assertEqual(result["retained_alpha255"], 0)
        _, header_end, _ = module.read_header(output)
        self.assertEqual(len(output.read_bytes()[header_end:]), 0)

    def test_refuses_overwrite_by_default(self):
        source, output, audit, _ = self.export(
            [record(1, rgba(1, 2, 3, 255))])
        with self.assertRaises(module.PcdError):
            module.export_view(source, output, audit)
        module.export_view(source, output, audit, overwrite=True)

    def test_rejects_unsupported_point_step(self):
        source = self.root / "bad_step.pcd"
        source.write_bytes(header(1, step=20) + b"\0" * 20)
        with self.assertRaisesRegex(module.PcdError, "POINTSTEP"):
            module.export_view(source, self.root / "out.pcd", self.root / "a.json")

    def test_rejects_xyz_without_rgba(self):
        source = self.root / "xyz.pcd"
        source.write_bytes(header(1, step=12, fields=("x", "y", "z")) + b"\0" * 12)
        with self.assertRaisesRegex(module.PcdError, "x y z rgba"):
            module.export_view(source, self.root / "out.pcd", self.root / "a.json")

    def test_rejects_truncated_payload_without_output(self):
        source = self.root / "truncated.pcd"
        source.write_bytes(header(2) + record(1, rgba(1, 2, 3, 255)))
        output = self.root / "out.pcd"
        audit = self.root / "audit.json"
        with self.assertRaisesRegex(module.PcdError, "truncated"):
            module.export_view(source, output, audit)
        self.assertFalse(output.exists())
        self.assertFalse(audit.exists())

    def test_rejects_trailing_payload_bytes(self):
        source = self.root / "trailing.pcd"
        source.write_bytes(
            header(1) + record(1, rgba(1, 2, 3, 255)) + b"x")
        with self.assertRaisesRegex(module.PcdError, "trailing"):
            module.export_view(source, self.root / "out.pcd", self.root / "a.json")


if __name__ == "__main__":
    unittest.main()
