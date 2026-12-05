#!/usr/bin/env python3
"""Regression tests for tools/c_image_snapshot.py (run with python3 -m unittest)."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

_MODULE_PATH = Path(__file__).with_name("c_image_snapshot.py")
_SPEC = importlib.util.spec_from_file_location("c_image_snapshot", _MODULE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
snapshot = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(snapshot)


def test_t_ic() -> np.ndarray:
    t = np.eye(4)
    c, s = np.cos(np.pi / 2.0), np.sin(np.pi / 2.0)
    t[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    t[:3, 3] = [1.0, 2.0, 3.0]
    return t


class SnapshotAdapterTest(unittest.TestCase):
    def test_frame_direction_and_quaternion_order(self) -> None:
        t_ic = test_t_ic()
        q_z90 = [0.0, 0.0, np.sin(np.pi / 4.0), np.cos(np.pi / 4.0)]
        lines = ["10.0 4 5 6 0 0 0 1", "11.0 1 2 3 0 0 0.7071067811865476 0.7071067811865476"]

        vc, stats = snapshot.adapt_tum_rows(lines, "visual_c", t_ic)
        self.assertEqual(stats["valid"], 2)
        self.assertTrue(np.allclose(vc[0]["T_wi"], np.block([[np.eye(3), np.array([[4], [5], [6]])],
                                                              [np.zeros((1, 3)), np.ones((1, 1))]])))
        self.assertTrue(np.allclose(vc[0]["T_wc"], vc[0]["T_wi"] @ t_ic))
        q = np.asarray(vc[1]["q_wi_xyzw"])
        expected_q = np.asarray(q_z90)
        self.assertLess(min(np.linalg.norm(q - expected_q), np.linalg.norm(q + expected_q)), 1e-8)

        dm, _ = snapshot.adapt_tum_rows(lines, "dmvio", t_ic)
        for record in dm:
            t_wi = np.asarray(record["T_wi"])
            t_wc = np.asarray(record["T_wc"])
            self.assertTrue(np.allclose(t_wi @ t_ic, t_wc))

        # Feed the same physical camera pose through both adapters: DM-VIO
        # receives T_wc directly, visual_c receives T_wi=T_wc*T_ci.
        same_physical_lines = []
        for record in dm:
            t_wi = np.asarray(record["T_wi"])
            q = snapshot.matrix_to_quaternion(t_wi[:3, :3])
            p = t_wi[:3, 3]
            same_physical_lines.append(
                f"{record['stamp']} {p[0]} {p[1]} {p[2]} {q[0]} {q[1]} {q[2]} {q[3]}"
            )
        vc_same, _ = snapshot.adapt_tum_rows(same_physical_lines, "visual_c", t_ic)
        for vc_record, dm_record in zip(vc_same, dm):
            self.assertTrue(np.allclose(vc_record["T_wi"], dm_record["T_wi"]))
            self.assertTrue(np.allclose(vc_record["T_wc"], dm_record["T_wc"]))

    def test_invalid_unordered_duplicate_and_normalization(self) -> None:
        lines = [
            "1.0 0 0 0 0 0 0 1",
            "0.5 0 0 0 0 0 0 1",  # out of order, valid
            "1.0 9 9 9 0 0 0 1",  # duplicate stamp
            "2.0 0 0 0 0 0 0",    # missing field
            "nan 0 0 0 0 0 0 1",
            "3.0 nan 0 0 0 0 0 1",
            "4.0 0 0 0 0 0 0 0",  # zero quaternion
            "5.0 0 0 0 0 0 0 2",  # non-unit but normalizable
        ]
        records, stats = snapshot.adapt_tum_rows(lines, "visual_c", np.eye(4))
        self.assertEqual(stats["rows_total"], 8)
        self.assertEqual(stats["valid"], 3)
        self.assertEqual(stats["invalid"], 5)
        self.assertEqual(stats["out_of_order_rows"], 1)
        self.assertEqual(stats["duplicate_timestamps"], 1)
        self.assertEqual(stats["missing_fields"], 1)
        self.assertEqual(stats["nonfinite_values"], 2)
        self.assertEqual(stats["invalid_quaternions"], 1)
        self.assertEqual(stats["quaternions_normalized"], 1)
        reasons = {r["source_line"]: r["reason"] for r in records if not r["valid"]}
        self.assertEqual(reasons[3], "duplicate_timestamp")
        self.assertEqual(reasons[4], "missing_fields")
        self.assertEqual(reasons[5], "nonfinite_timestamp")
        self.assertEqual(reasons[6], "nonfinite_pose")
        self.assertEqual(reasons[7], "invalid_quaternion")
        self.assertTrue(all(r["stamp"] is None or isinstance(r["stamp"], float) for r in records))
        valid_stamps = [r["stamp"] for r in records if r["valid"]]
        self.assertEqual(valid_stamps, sorted(valid_stamps))

    def test_stamp_offset_and_snapshot_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pose = root / "poses.txt"
            pose.write_text("100 1 2 3 0 0 0 1\n", encoding="utf-8")
            ext = root / "ext.json"
            ext.write_text(json.dumps({"T_ic": np.eye(4).tolist(), "T_il": np.eye(4).tolist(),
                                       "img_time_offset": 0.1}), encoding="utf-8")
            t_ic, t_il, offset = snapshot.load_extrinsics(ext)
            self.assertEqual(offset, 0.1)
            data = snapshot.build_snapshot(
                "visual_c", pose, t_ic, t_il, stamp_offset=0.1,
                scale_status="unknown", source_version="test", image_offset=offset,
            )
            self.assertEqual(data["schema"], "c-image-snapshot/v1")
            self.assertEqual(data["samples"][0]["stamp"], 100.1)
            self.assertFalse(data["scale"]["sim3_alignment_applied"])
            self.assertEqual(len(data["source"]["input_sha256"]), 64)
            self.assertEqual(data["time"]["image_header_to_pairing_s"], 0.1)

    def test_dmvio_header_timeline_and_optional_capture_offset(self) -> None:
        t_ic = test_t_ic()
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp) / "result.txt"
            raw.write_text("946685437.799828 0 0 0 0 0 0 1\n", encoding="utf-8")
            data = snapshot.build_snapshot(
                "dmvio", raw, t_ic, np.eye(4),
                input_time_domain="image_header", image_offset=0.1,
            )
            self.assertEqual(data["source"]["input_pose_frame"], "camera")
            self.assertAlmostEqual(data["samples"][0]["stamp"], 946685437.799828, places=6)
            self.assertEqual(data["time"]["input_offset_added_s"], 0.0)
            self.assertTrue(np.allclose(data["samples"][0]["T_wc"], np.eye(4)))

            shifted = snapshot.build_snapshot(
                "dmvio", raw, t_ic, np.eye(4),
                input_time_domain="image_header_plus_offset", image_offset=0.1,
            )
            self.assertAlmostEqual(shifted["samples"][0]["stamp"], 946685437.899828, places=6)

            scaled = Path(tmp) / "resultScaled.txt"
            scaled.write_text("946685437.799828 1 2 3 0 0 0 1\n", encoding="utf-8")
            data = snapshot.build_snapshot(
                "dmvio", scaled, t_ic, np.eye(4),
                input_time_domain="image_header", image_offset=0.1,
                scale_status="invalid", scale_reason="test",
            )
            self.assertEqual(data["source"]["input_pose_frame"], "imu")
            self.assertTrue(np.allclose(data["samples"][0]["T_wi"],
                                        np.block([[np.eye(3), np.array([[1], [2], [3]])],
                                                  [np.zeros((1, 3)), np.ones((1, 1))]])))
            self.assertTrue(np.allclose(data["samples"][0]["T_wc"],
                                        data["samples"][0]["T_wi"] @ t_ic))

    def test_invalid_extrinsics_and_scale_reason(self) -> None:
        bad = np.eye(4)
        bad[0, 0] = 2.0
        with self.assertRaises(snapshot.SnapshotError):
            snapshot.load_extrinsics_data({"T_ic": bad.tolist()})
        with tempfile.TemporaryDirectory() as tmp:
            pose = Path(tmp) / "p.txt"
            pose.write_text("1 0 0 0 0 0 0 1\n", encoding="utf-8")
            with self.assertRaises(snapshot.SnapshotError):
                snapshot.build_snapshot("dmvio", pose, np.eye(4), np.eye(4),
                                        scale_status="invalid")


if __name__ == "__main__":
    unittest.main()
