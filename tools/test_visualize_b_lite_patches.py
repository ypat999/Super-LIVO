#!/usr/bin/env python3
"""Tests for tools/visualize_b_lite_patches.py.

Run from the repository root:
  python3 -m unittest tools.test_visualize_b_lite_patches -v
or:
  python3 tools/test_visualize_b_lite_patches.py -v
"""

from __future__ import annotations

import csv
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

_MODULE_PATH = Path(__file__).with_name("visualize_b_lite_patches.py")
_SPEC = importlib.util.spec_from_file_location("visualize_b_lite_patches", _MODULE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
viz = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(viz)


def write_csv(path: Path, fieldnames: list[str], rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def vector_semicolon(values) -> str:
    return ";".join(str(v) for v in values)


class BagHeaderClockIndexTest(unittest.TestCase):
    def test_nonaligned_log_and_header_clocks_use_log_index(self) -> None:
        class Stamp:
            sec = 946685437
            nanosec = 500000000

        class Msg:
            header = type("Header", (), {"stamp": Stamp()})()
            height = 1
            width = 1
            encoding = "mono8"
            step = 1
            data = b"\x7f"

        class Conn:
            msgtype = "sensor_msgs/msg/Image"

        class Reader:
            def __init__(self):
                self.messages_calls = []
                self.conn = Conn()

            def messages(self, connections=None, start=None, stop=None):
                self.messages_calls.append((start, stop))
                # A real Reader filters by log_ns. Header-time bounds would
                # therefore exclude every message in this converted bag.
                log_ns = 1664265583000000000
                if start is not None and log_ns < start:
                    return iter(())
                return iter([(self.conn, log_ns, b"raw")])

        class Typestore:
            def deserialize_cdr(self, raw, msgtype):
                return Msg()

        bag = object.__new__(viz.BagImageReader)
        bag.reader = Reader()
        bag.connections = [object()]
        bag.typestore = Typestore()
        bag.msgtype = "sensor_msgs/msg/Image"
        bag.topic = "/left_camera/image"
        bag.log_to_header_offset_s = None
        bag.header_log_index = None
        bag._detect_timestamp_domain()
        self.assertIsNotNone(bag.header_log_index)
        self.assertGreater(abs(bag.log_to_header_offset_s), 2.0)
        result = bag.fetch(946685437.5)
        self.assertTrue(result["available"], result)
        self.assertEqual(result["header_error_s"], 0.0)
        self.assertTrue(any(start is not None for start, _ in bag.reader.messages_calls))


class ProjectionTest(unittest.TestCase):
    def test_project_world_matches_cpp_direction_and_depth(self) -> None:
        R_wb = viz.so3_exp([0.1, -0.05, 0.2])
        p_wb = np.array([1.0, -2.0, 0.5])
        R_bc = viz.so3_exp([0.03, -0.02, 0.08])
        t_bc = np.array([0.04, -0.03, 0.025])
        Rcl = R_bc.T
        Pcl = -Rcl @ t_bc
        p_c = np.array([0.2, -0.1, 5.0])
        p_b = R_bc @ p_c + t_bc
        p_w = R_wb @ p_b + p_wb
        result = viz.project_world(
            R_wb, p_wb, p_w, Rcl, Pcl, 1000.0, 1000.0, 640.0, 360.0, 1280, 720
        )
        self.assertTrue(result["valid"], result["reason"])
        self.assertAlmostEqual(result["depth"], 5.0, places=10)
        np.testing.assert_allclose(result["uv"], [680.0, 340.0], atol=1e-9)

        behind = p_wb + R_wb @ (R_bc @ np.array([0.0, 0.0, -2.0]) + t_bc)
        rejected = viz.project_world(
            R_wb, p_wb, behind, Rcl, Pcl, 1000.0, 1000.0, 640.0, 360.0, 1280, 720
        )
        self.assertFalse(rejected["valid"])
        self.assertEqual(rejected["reason"], "BEHIND_CAMERA_OR_INVALID_DEPTH")

        outside = viz.project_world(
            np.eye(3), np.zeros(3), np.array([20.0, 0.0, 2.0]),
            np.eye(3), np.zeros(3), 1000.0, 1000.0, 640.0, 360.0, 1280, 720
        )
        self.assertFalse(outside["valid"])
        self.assertEqual(outside["reason"], "OUTSIDE_IMAGE")

    def test_so3_exp_round_trip(self) -> None:
        phi = np.array([0.3, -0.2, 0.1])
        R = viz.so3_exp(phi)
        self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
        self.assertLess(viz.rotation_angle_deg(R, R), 1e-9)

    def test_tum_interpolation_and_endpoint_snap(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "lio.tum"
            q = "0 0 0 1"
            path.write_text(
                f"10 0 0 0 {q}\n11 2 0 0 {q}\n", encoding="utf-8"
            )
            poses = viz.TumPoses(path)
            mid = poses.source_at(10.5)
            R, p = mid["pose"]
            np.testing.assert_allclose(p, [1.0, 0.0, 0.0])
            self.assertEqual(mid["bracket_dt_s"], 1.0)
            snap = poses.source_at(9.99)
            self.assertIsNotNone(snap["pose"])
            self.assertEqual(snap["reason"], "TUM_ENDPOINT_SNAP")
            self.assertIsNone(poses.source_at(5.0)["pose"])


class ClassificationAndSelectionTest(unittest.TestCase):
    def test_holdout_categories_and_rms_semantics(self) -> None:
        improved = {
            "paired": "1", "before_valid": "1", "after_valid": "1",
            "before_sse": "100", "after_sse": "64",
        }
        worsened = dict(improved, before_sse="64", after_sse="100")
        outside = dict(improved, before_reason="OUTSIDE_IMAGE", before_valid="0", paired="0")
        unevaluated_rollback = {
            "paired": "0", "before_valid": "1", "after_valid": "0",
            "before_reason": "", "after_reason": "",
        }
        self.assertEqual(viz.classify_record("holdout", improved), "improved")
        self.assertEqual(viz.classify_record("holdout", worsened), "worsened")
        self.assertEqual(viz.classify_record("holdout", outside), "outside")
        self.assertEqual(viz.classify_record("holdout", unevaluated_rollback), "rejected")
        rms = np.sqrt(100 / 25)
        self.assertEqual(rms, 2.0)

    def test_deterministic_frame_selection_prefers_cost_rollback(self) -> None:
        def info(frame: int, reason: str, categories: set[str]) -> dict:
            counts = {c: 1 for c in categories}
            if "rollback" in categories:
                counts["rollback"] = 1
            return {
                "frame": frame,
                "counts": counts,
                "categories": categories,
                "rolled_back": "rollback" in categories,
                "summary": {"reason": reason},
            }

        frames = {
            1: info(1, "FIXED_PHOTOMETRIC_PATCH_BECAME_INVALID:OUTSIDE_IMAGE", {"rollback", "outside"}),
            2: info(2, "POST_UPDATE_VALIDATION_FAILED_ROLLED_BACK", {"rollback", "improved", "worsened"}),
            3: info(3, "APPLIED", {"improved", "worsened", "outside", "rejected"}),
        }
        selected, reasons, available = viz.select_frames(frames, 2, 123)
        self.assertEqual(selected[0], 2)
        self.assertEqual(reasons[2], "post_update_validation_rollback")
        self.assertGreaterEqual(available["improved"], 1)
        again, _, _ = viz.select_frames(frames, 2, 123)
        self.assertEqual(selected, again)

    def test_fixed_sample_preserved_and_cap(self) -> None:
        info = {
            "paths": {},
            "rolled_back": False,
        }
        rows = [
            {"anchor_id": str(i), "source_frame": "1", "accepted": "1", "rejection_reason": "",
             "p_w_x": "1", "p_w_y": "2", "p_w_z": "3", "rms": str(i)}
            for i in range(12)
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "f1_photometric_patches.csv"
            write_csv(path, list(rows[0]), rows)
            info["paths"]["patch"] = path
            first = viz.choose_samples(info, 5, 99, False)
            second = viz.choose_samples(info, 5, 99, False)
            self.assertEqual([x[1]["anchor_id"] for x in first], [x[1]["anchor_id"] for x in second])
            self.assertEqual(sum(x[3] for x in first), 1)
            self.assertLessEqual(len(first), 5)

    def test_p_w_never_inferred_from_anchor_or_bad_nan(self) -> None:
        self.assertIsNone(viz.p_w_from_row({"anchor_id": "123"}))
        self.assertIsNone(viz.p_w_from_row({"p_w_x": "nan", "p_w_y": "1", "p_w_z": "2"}))
        p = viz.p_w_from_row({"p_w_x": "1", "p_w_y": "2", "p_w_z": "3"})
        np.testing.assert_allclose(p, [1, 2, 3])


class CalibrationTest(unittest.TestCase):
    def test_multiline_extrinsics_and_run_snapshot_precedence(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run / "visual_snapshot.yaml").write_text(
                "visual_lite:\n  ros__parameters:\n"
                "    img_time_offset: 0.25\n"
                "    Rcl: [1, 0, 0,\n"
                "          0, 1, 0,\n"
                "          0, 0, 1]\n"
                "    Pcl: [0.1, 0.2, 0.3]\n",
                encoding="utf-8",
            )
            (run / "camera.yaml").write_text(
                "laserMapping:\n  ros__parameters:\n"
                "    cam_scale: 0.5\n"
                "    cam_width: 752\n    cam_height: 480\n"
                "    cam_fx: 400\n    cam_fy: 401\n"
                "    cam_cx: 376\n    cam_cy: 240\n",
                encoding="utf-8",
            )
            calib = viz.load_calibration(run, "NTU", None)
            self.assertEqual(calib.values["image_offset"], 0.25)
            self.assertEqual(calib.values["fx"], 200)
            self.assertEqual(calib.values["fy"], 200.5)
            self.assertEqual(calib.values["cx"], 188)
            self.assertEqual(calib.values["width"], 376)
            self.assertEqual(calib.values["height"], 240)
            np.testing.assert_allclose(calib.values["Rcl"], np.eye(3).reshape(-1))
            np.testing.assert_allclose(calib.values["Pcl"], [0.1, 0.2, 0.3])
            self.assertTrue(calib.projection_ready)


class EndToEndManifestTest(unittest.TestCase):
    def test_synthetic_run_png_csv_json_and_exact_uv(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = root / "run"
            audit = run / "visual_audit"
            output = root / "out"
            audit.mkdir(parents=True)

            patch_fields = [
                "image_id", "lio_frame", "anchor_id", "source_frame", "map_epoch",
                "p_w_x", "p_w_y", "p_w_z", "accepted", "rejection_reason",
                "sample_count", "reference_mean", "current_mean", "rms",
                "gradient_mean", "sum_innovation_nis",
                "before_u", "before_v", "after_u", "after_v",
            ]
            patches = [
                {
                    "image_id": 7, "lio_frame": 10, "anchor_id": 101, "source_frame": 8,
                    "map_epoch": 0, "p_w_x": 0, "p_w_y": 0, "p_w_z": 5,
                    "accepted": 1, "rejection_reason": "", "sample_count": 25,
                    "reference_mean": 100, "current_mean": 102, "rms": 4,
                    "gradient_mean": 8, "sum_innovation_nis": 12,
                    "before_u": 320, "before_v": 240, "after_u": 321, "after_v": 241,
                },
                {
                    "image_id": 7, "lio_frame": 10, "anchor_id": 102, "source_frame": 8,
                    "map_epoch": 0, "p_w_x": 20, "p_w_y": 0, "p_w_z": 5,
                    "accepted": 0, "rejection_reason": "OUTSIDE_IMAGE", "sample_count": 0,
                    "reference_mean": 100, "current_mean": 10, "rms": 45,
                    "gradient_mean": 2, "sum_innovation_nis": 0,
                },
            ]
            write_csv(audit / "f10_photometric_patches.csv", patch_fields, patches)

            holdout_fields = [
                "image_id", "lio_frame", "anchor_id", "source_frame", "map_epoch",
                "before_valid", "after_valid", "paired", "before_reason", "after_reason",
                "sample_count", "before_sse", "after_sse", "before_weighted_cost",
                "after_weighted_cost",
            ]
            holdouts = [
                {
                    "image_id": 7, "lio_frame": 10, "anchor_id": 201, "source_frame": 5,
                    "map_epoch": 0, "before_valid": 1, "after_valid": 1, "paired": 1,
                    "before_reason": "", "after_reason": "", "sample_count": 25,
                    "before_sse": 2500, "after_sse": 1600,
                    "before_weighted_cost": 100, "after_weighted_cost": 64,
                },
                {
                    "image_id": 7, "lio_frame": 10, "anchor_id": 202, "source_frame": 5,
                    "map_epoch": 0, "before_valid": 1, "after_valid": 1, "paired": 1,
                    "before_reason": "", "after_reason": "", "sample_count": 25,
                    "before_sse": 1600, "after_sse": 2500,
                    "before_weighted_cost": 64, "after_weighted_cost": 100,
                },
            ]
            write_csv(audit / "f10_photometric_holdout.csv", holdout_fields, holdouts)

            summary_fields = [
                "image_id", "lio_frame", "attempted", "applied", "shadow", "rolled_back",
                "accepted", "reason", "exposure_gain", "exposure_bias",
                "photo_candidates", "photo_accepted", "photo_rejected",
                "initial_photometric_cost", "final_photometric_cost",
                "candidate_photometric_cost", "final_cost_at_restored_state",
            ]
            summary = {
                "image_id": 7, "lio_frame": 10, "attempted": 1, "applied": 1,
                "shadow": 0, "rolled_back": 0, "accepted": 1, "reason": "APPLIED",
                "exposure_gain": 1.1, "exposure_bias": 2.0,
                "photo_candidates": 4, "photo_accepted": 1, "photo_rejected": 1,
                "initial_photometric_cost": 100, "final_photometric_cost": 80,
                "candidate_photometric_cost": 80, "final_cost_at_restored_state": 0,
            }
            write_csv(audit / "f10_summary.csv", summary_fields, [summary])

            states_fields = ["stage", "x18", "P18_colmajor"]
            states = [
                {"stage": "before", "x18": vector_semicolon([0, 0, 0, 0, 0, 0] + [0] * 12), "P18_colmajor": ""},
                {"stage": "after", "x18": vector_semicolon([0, 0, 0, 0.01, 0, 0] + [0] * 12), "P18_colmajor": ""},
            ]
            write_csv(audit / "f10_states.csv", states_fields, states)
            write_csv(audit / "f10_observations.csv", ["anchor_id", "u_pred", "v_pred", "p_w_x", "p_w_y", "p_w_z"], [])

            runtime_fields = ["frame", "stamp", "source_stamp", "source_query_error_s", "image_age_s", "reason"]
            write_csv(run / "runtime_frames.csv", runtime_fields, [{
                "frame": 10, "stamp": 10.0, "source_stamp": 9.9,
                "source_query_error_s": 0, "image_age_s": 0.1, "reason": "APPLIED",
            }])
            (run / "lio.tum").write_text("# timestamp tx ty tz qx qy qz qw\n10 0 0 0 0 0 0 1\n", encoding="utf-8")
            (run / "camera.yaml").write_text(
                "laserMapping:\n  ros__parameters:\n"
                "    cam_width: 640\n    cam_height: 480\n"
                "    cam_fx: 500\n    cam_fy: 500\n    cam_cx: 320\n    cam_cy: 240\n",
                encoding="utf-8",
            )

            args = viz.parse_args([
                "--run", str(run), "--output", str(output), "--dataset-label", "Synthetic",
                "--max-frames", "1", "--samples-per-frame", "4", "--no-images",
            ])
            self.assertEqual(viz.generate(args), 0)
            csv_path = output / "patch_visualization_manifest.csv"
            json_path = output / "patch_visualization_manifest.json"
            with csv_path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            report = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(len(rows), 4)
            self.assertEqual(len(report["samples"]), 4)
            self.assertEqual(report["coverage"]["png_files"], 4)
            self.assertFalse(report["ac6_full_pass_claimed"])
            self.assertFalse(report["shadow_visualization_on_off_tum_pcd_audit_comparison"]["tr4_3_claimed"])
            for row in rows:
                png = output / row["png"]
                self.assertTrue(png.is_file())
                self.assertGreater(png.stat().st_size, 0)
                self.assertEqual(len(row["source_row_key"].split(":")), 5)
                self.assertEqual(len(row["source_csv_sha256"]), 64)
            exact = next(r for r in report["samples"] if r["anchor_id"] == 101)
            self.assertEqual(exact["uv_origin"], "recorded_exact")
            self.assertAlmostEqual(exact["u_before"], 320)
            self.assertAlmostEqual(exact["u_after"], 321)
            self.assertEqual(exact["p_w_source"], "same_audit_row")
            outside = next(r for r in report["samples"] if r["anchor_id"] == 102)
            self.assertEqual(outside["record_category"], "outside")
            self.assertIn("outside", report["selection"]["selected_record_category_counts"])
            improved = next(r for r in report["samples"] if r["selection_stratum"] == "improved")
            self.assertIsNone(improved["p_w_x"])
            self.assertIsNone(improved["u_before"])
            self.assertAlmostEqual(improved["before_rms_from_sse"], 10.0)
            self.assertAlmostEqual(improved["after_rms_from_sse"], 8.0)

            # Deterministic regeneration into a second directory.
            output2 = root / "out2"
            args2 = viz.parse_args([
                "--run", str(run), "--output", str(output2), "--dataset-label", "Synthetic",
                "--max-frames", "1", "--samples-per-frame", "4", "--no-images",
            ])
            viz.generate(args2)
            with (output2 / "patch_visualization_manifest.csv").open(newline="", encoding="utf-8") as handle:
                rows2 = list(csv.DictReader(handle))
            self.assertEqual(
                [(r["anchor_id"], r["selection_stratum"]) for r in rows],
                [(r["anchor_id"], r["selection_stratum"]) for r in rows2],
            )


class ExactSampleAuditTest(unittest.TestCase):
    def test_incomplete_exact_record_is_not_complete_uv(self) -> None:
        row = {"before_u": "", "before_v": "", "after_u": "", "after_v": ""}
        before = viz.exact_saved_uv(row, "before")
        after = viz.exact_saved_uv(row, "after")
        has_exact = all(v is not None for pair in (before, after) for v in pair)
        self.assertFalse(has_exact)
        self.assertTrue(any(viz.fnum(row, k) is None for k in
                            ("before_u", "before_v", "after_u", "after_v")))

    def test_require_complete_uv_filter_skips_invalid_candidate(self) -> None:
        info = {"paths": {}}
        rows = [
            {"anchor_id": "1", "source_frame": "2", "before_sse": "1", "after_sse": "2"},
            {"anchor_id": "3", "source_frame": "4", "before_sse": "1", "after_sse": "2"},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"patch.csv"
            write_csv(path, list(rows[0]), rows)
            info["paths"]["patch"] = path
            chosen = viz.choose_samples(
                info, 1, 20261215, False,
                eligible=lambda kind, row: row["anchor_id"] == "3")
            self.assertEqual(len(chosen), 1)
            self.assertEqual(chosen[0][1]["anchor_id"], "3")

    def test_eligible_filter_with_no_candidates_terminates(self) -> None:
        info = {"paths": {}}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"patch.csv"
            write_csv(path, ["anchor_id", "source_frame", "before_sse", "after_sse"],
                      [{"anchor_id": "1", "source_frame": "2",
                        "before_sse": "1", "after_sse": "2"}])
            info["paths"]["patch"] = path
            chosen = viz.choose_samples(info, 8, 1, False, eligible=lambda k, r: False)
            self.assertEqual(chosen, [])

    def test_exact_holdout_samples_without_tum_or_calibration(self) -> None:
        sample_fields = [
            "image_id", "lio_frame", "anchor_id", "source_frame", "map_epoch",
            "observation_index", "patch_index", "sample_index", "patch_sample_index",
            "holdout", "offset_u", "offset_v", "p_w_x", "p_w_y", "p_w_z",
            "reference_gray", "before_u", "before_v", "before_depth",
            "before_center_valid", "before_valid", "before_reason",
            "before_current_gray", "before_residual", "after_u", "after_v",
            "after_depth", "after_center_valid", "after_valid", "after_reason",
            "after_current_gray", "after_residual", "after_state",
            "before_patch_valid", "before_patch_rejection_reason",
            "after_patch_valid", "after_patch_rejection_reason",
        ]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = root / "run"
            audit = run / "visual_audit"
            audit.mkdir(parents=True)
            holdout_fields = [
                "image_id", "lio_frame", "anchor_id", "source_frame", "map_epoch",
                "before_valid", "after_valid", "paired", "before_reason", "after_reason",
                "sample_count", "before_sse", "after_sse", "before_weighted_cost",
                "after_weighted_cost",
            ]
            write_csv(audit / "f10_photometric_holdout.csv", holdout_fields, [{
                "image_id": 7, "lio_frame": 10, "anchor_id": 201, "source_frame": 5,
                "map_epoch": 0, "before_valid": 1, "after_valid": 1, "paired": 1,
                "before_reason": "", "after_reason": "", "sample_count": 2,
                "before_sse": 200, "after_sse": 100,
                "before_weighted_cost": 20, "after_weighted_cost": 10,
            }])
            samples = []
            for k, (du, dv) in enumerate([(0, 0), (1, 0)]):
                samples.append({
                    "image_id": 7, "lio_frame": 10, "anchor_id": 201,
                    "source_frame": 5, "map_epoch": 0,
                    "observation_index": 0, "patch_index": 0,
                    "sample_index": k, "patch_sample_index": k, "holdout": 1,
                    "offset_u": du, "offset_v": dv,
                    "p_w_x": 1.0, "p_w_y": 2.0, "p_w_z": 4.0,
                    "reference_gray": 120 + k,
                    "before_u": 320 + du, "before_v": 240 + dv,
                    "before_depth": 4.0, "before_center_valid": 1,
                    "before_valid": 1, "before_reason": "",
                    "before_current_gray": 118 + k, "before_residual": 2 + k,
                    "after_u": 320.25 + du, "after_v": 240.5 + dv,
                    "after_depth": 4.01, "after_center_valid": 1,
                    "after_valid": 1, "after_reason": "",
                    "after_current_gray": 119 + k, "after_residual": 1 + k,
                    "after_state": "restored_host_before",
                    "before_patch_valid": 1, "before_patch_rejection_reason": "",
                    "after_patch_valid": 1, "after_patch_rejection_reason": "",
                })
            write_csv(audit / "f10_holdout_samples.csv", sample_fields, samples)
            summary_fields = [
                "image_id", "lio_frame", "applied", "rolled_back", "accepted",
                "reason", "exposure_gain", "exposure_bias",
                "final_cost_at_restored_state",
            ]
            write_csv(audit / "f10_summary.csv", summary_fields, [{
                "image_id": 7, "lio_frame": 10, "applied": 0, "rolled_back": 1,
                "accepted": 0, "reason": "FINAL_COST_CEILING_EXCEEDED_ROLLED_BACK",
                "exposure_gain": 1.1, "exposure_bias": 2.0,
                "final_cost_at_restored_state": 1,
            }])
            args = viz.parse_args([
                "--run", str(run), "--output", str(root / "out"),
                "--dataset-label", "Synthetic", "--max-frames", "1",
                "--samples-per-frame", "1", "--diagnostics-only",
            ])
            self.assertEqual(viz.generate(args), 0)
            report = json.loads((root / "out" / "patch_visualization_manifest.json").read_text())
            row = report["samples"][0]
            self.assertEqual(report["status"], "exact_sample_audit_visualization")
            self.assertTrue(report["exact_before_after_uv"])
            self.assertEqual(row["uv_origin"], "recorded_sample_audit")
            self.assertEqual(report["coverage"]["exact_uv_rows"], 1)
            self.assertEqual(report["coverage"]["recorded_sample_audit_origin_rows"], 1)
            self.assertEqual(report["coverage"]["rows_with_both_uv_coordinates"], 1)
            self.assertEqual(row["p_w_source"], "exact_sample_row")
            self.assertAlmostEqual(row["u_before"], 320)
            self.assertAlmostEqual(row["v_after"], 240.5)
            self.assertAlmostEqual(row["before_center_residual"], 2)
            self.assertAlmostEqual(row["after_center_residual"], 1)
            self.assertEqual(row["after_state"], "restored_host_before")
            self.assertEqual(row["exact_sample_count"], 2)
            self.assertEqual(len(row["samples"]), 2)
            self.assertNotIn("p_w", row["missing_fr6_fields"].split(";"))
            self.assertNotIn("uv_before_exact", row["missing_fr6_fields"].split(";"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
