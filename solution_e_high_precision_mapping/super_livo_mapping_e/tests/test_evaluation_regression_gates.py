#!/usr/bin/env python3
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
TOOLS = Path(__file__).resolve().parents[3] / "tools"
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(TOOLS))

import aggregate_evaluation as agg  # noqa: E402
import evaluate_ntu_prism as prism  # noqa: E402
import inspect_bag as ib  # noqa: E402
import odom_vs_gt as ntu  # noqa: E402


def load_script(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class RotationGateTest(unittest.TestCase):
    def test_rotation_stats_include_yaw_p90_and_zero_vectors(self):
        e = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 2.0], [0.0, 0.0, 4.0]])
        stats = ntu._rot_stats(e, "unit-test")
        self.assertEqual(stats["n"], 3)
        self.assertAlmostEqual(stats["yaw_med"], np.degrees(2.0))
        self.assertAlmostEqual(stats["yaw_p90"], np.degrees(3.6))
        zero = ntu._rot_stats(np.zeros((2, 3)), "zero")
        self.assertEqual(zero["rms"], 0.0)
        self.assertEqual(zero["p90"], 0.0)
        self.assertEqual(zero["yaw_p90"], 0.0)

    def test_gyro_integration_rejects_internal_gap_instead_of_skipping(self):
        imu = np.array([
            [0.0, 0.0, 0.0, 0.2],
            [0.01, 0.0, 0.0, 0.2],
            [0.20, 0.0, 0.0, 0.2],
            [0.21, 0.0, 0.0, 0.2],
        ])
        R, reason = ntu.integrate_gyro_with_status(imu, 0.0, 0.21)
        self.assertIsNone(R)
        self.assertIn("imu_gap", reason)
        self.assertIsNone(ntu.integrate_gyro(imu, 0.0, 0.21))
        dense = imu.copy()
        dense[2, 0] = 0.02
        R, reason = ntu.integrate_gyro_with_status(dense, 0.0, 0.02)
        self.assertEqual(reason, "ok")
        angle = np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1)))
        self.assertAlmostEqual(angle, 0.2*0.02*180/np.pi, places=8)


class QosAndTimestampTest(unittest.TestCase):
    def test_offered_qos_enum_and_empty_metadata(self):
        raw = ("- history: 1\n  depth: 20\n  reliability: 2\n"
               "  durability: 2\n")
        profiles = ib.parse_offered_qos(raw)
        self.assertEqual(profiles[0]["reliability"], "best_effort")
        self.assertEqual(profiles[0]["durability"], "volatile")
        self.assertEqual(profiles[0]["history"], "keep_last")
        self.assertEqual(ib.parse_offered_qos(""), [])

    def test_qos_requires_specific_request_and_does_not_guess_empty_offer(self):
        requested = {"reliability": "reliable", "durability": "volatile"}
        self.assertEqual(ib.qos_compatibility([], requested)["status"], "unknown")
        best_effort = [{"reliability": "best_effort", "durability": "volatile"}]
        self.assertEqual(ib.qos_compatibility(best_effort, requested)["status"],
                         "incompatible")
        reliable = [{"reliability": "reliable", "durability": "volatile"}]
        self.assertEqual(ib.qos_compatibility(reliable, requested)["status"],
                         "compatible")
        self.assertEqual(ib.qos_compatibility(reliable, None)["status"],
                         "not_checked")

    def test_gap_stats_sort_and_keep_reversal_audit_separate(self):
        stats = ib._dt_stats([2.0, 0.0, 1.0, 4.0], 1.5)
        self.assertEqual(stats["count"], 4)
        self.assertEqual(stats["max_s"], 2.0)
        self.assertEqual(stats["over_threshold_count"], 1)
        self.assertEqual(stats["over_threshold_first_20"][0]["gap_s"], 2.0)


class RepeatAggregationTest(unittest.TestCase):
    def prism_report(self, run, rmse, shift=0.0, t0=60.0, bag="bag-a",
                     algorithm_id="test-algorithm"):
        report = {
            "schema": "e_ntu_local_paired_prism/v1", "run": run,
            "dataset": "test-dataset", "algorithm_id": algorithm_id,
            "run_context_config_sha256": "config-sha",
            "reference_provenance": {"enabled": False, "source_path": None,
                                     "mode": None},
            "gt_path": "gt.csv",
            "evaluation_protocol": "official_ntu_zero_shift" if shift == 0 else "sensitivity",
            "time_shift_applied_s": shift, "paired_timestamps": True,
            "window": {"t0": t0, "t1": t0+8, "source": "test"},
            "results": {
                "optimized_independent_alignment": {
                    "rmse_m": rmse, "median_m": rmse*0.8,
                    "p95_m": rmse*1.2, "max_m": rmse*1.4,
                    "associated_count": 72,
                },
                "optimized_shared_initial_alignment": {
                    "rmse_m": rmse+0.001, "associated_count": 72,
                },
            },
        }
        if bag is not None:
            report["bag"] = bag
        if algorithm_id is None:
            report.pop("algorithm_id", None)
        return report

    @staticmethod
    def rotation_block(median_deg, n_pairs=401):
        return {
            "available": True,
            "state_count_in_window": 401,
            "position_associated_count_same_arm": 72,
            "primary_baseline_s": 0.1,
            "primary": {
                "target_dt_s": 0.1, "available": True,
                "imu_integration": {"max_internal_gap_s": 0.05,
                                    "rejected_reason_counts": {"ok": n_pairs}},
                "stats": {
                    "reference": "imu_integrated_gyro", "n_pairs": n_pairs,
                    "stats_deg": {
                        "median_deg": median_deg, "rms_deg": median_deg*1.5,
                        "p90_deg": median_deg*2.0,
                        "yaw_median_deg": median_deg*0.1,
                        "yaw_rms_deg": median_deg*0.2,
                        "yaw_p90_deg": median_deg*0.3,
                    },
                    "yaw_component": "reference-frame z component",
                },
            },
        }

    def test_groups_separate_protocol_window_and_alignment(self):
        with tempfile.TemporaryDirectory() as tmp:
            paths = []
            for i, (rmse, shift, t0) in enumerate([
                    (0.060, 0.0, 60), (0.062, 0.0, 60),
                    (0.025, -0.08, 60), (0.040, 0.0, 80)]):
                p = Path(tmp)/f"r{i}.json"
                p.write_text(json.dumps(self.prism_report(f"r{i}", rmse, shift, t0)))
                paths.append((p, json.loads(p.read_text())))
            result = agg.aggregate_ntu(paths)
        self.assertEqual(result["group_count"], 3)
        zero60 = next(g for g in result["groups"]
                      if g["group"]["window"]["t0"] == 60
                      and g["group"]["gt_query_shift_s"] == 0.0)
        arm = zero60["arms"]["optimized_independent_alignment"]
        self.assertEqual(arm["run_count"], 2)
        stats = arm["metrics"]["rmse_m"]
        self.assertAlmostEqual(stats["mean"], 0.061)
        self.assertAlmostEqual(stats["std_sample"], np.sqrt(2)*0.001)
        self.assertAlmostEqual(zero60["arms"]["optimized_independent_alignment"]
                               ["metrics"]["rmse_cm"]["median"], 6.1)
        self.assertTrue(zero60["same_bag_proven"])
        self.assertTrue(zero60["comparable_group"])

    def test_missing_bag_is_not_marked_same_bag_comparable(self):
        report = self.prism_report("no-bag", 0.06, bag=None)
        result = agg.aggregate_ntu([(Path("no_bag.json"), report)])
        group = result["groups"][0]
        self.assertFalse(group["same_bag_proven"])
        self.assertFalse(group["comparable_group"])
        self.assertIn("bag", group["provenance_missing"])
        self.assertIn("not proven", group["comparability"])

    def test_different_algorithms_and_missing_algorithm_id_are_not_pooled(self):
        a = self.prism_report("a1", 0.06, algorithm_id="algo-a")
        b = self.prism_report("b1", 0.10, algorithm_id="algo-b")
        result = agg.aggregate_ntu([(Path("a.json"), a), (Path("b.json"), b)])
        self.assertEqual(result["group_count"], 2)
        legacy_a = self.prism_report("legacy-a", 0.06, algorithm_id=None)
        legacy_b = self.prism_report("legacy-b", 0.09, algorithm_id=None)
        result = agg.aggregate_ntu([(Path("la.json"), legacy_a),
                                    (Path("lb.json"), legacy_b)])
        self.assertEqual(result["group_count"], 2)
        for group in result["groups"]:
            self.assertFalse(group["same_algorithm_proven"])
            self.assertFalse(group["comparable_group"])
            self.assertIn("algorithm_id", group["provenance_missing"])

    def test_rotation_primary_statistics_are_aggregated_by_arm(self):
        reports = []
        for run, med in (("r1", 0.2), ("r2", 0.4)):
            report = self.prism_report(run, 0.06)
            report["rotation_protocol"] = {
                "primary_baseline_s": 0.1, "imu_topic": "/imu/imu"}
            report["rotation_results"] = {
                "initial": self.rotation_block(med),
                "optimized": self.rotation_block(med*0.5),
            }
            reports.append((Path(f"{run}.json"), report))
        result = agg.aggregate_ntu(reports)
        self.assertEqual(result["group_count"], 1)
        arms = result["groups"][0]["rotation_arms"]
        initial = arms["initial_rotation_interval_rpe"]
        self.assertEqual(initial["run_count"], 2)
        self.assertEqual(initial["valid_run_count"], 2)
        self.assertEqual(initial["unit"], "deg")
        self.assertAlmostEqual(initial["metrics"]["median_deg"]["median"], 0.3)
        self.assertAlmostEqual(
            initial["metrics"]["median_deg"]["std_sample"], 0.1414213562)
        self.assertEqual(initial["metrics"]["n_pairs"]["n_runs"], 2)
        optimized = arms["optimized_rotation_interval_rpe"]
        self.assertAlmostEqual(optimized["metrics"]["median_deg"]["mean"], 0.15)

    def test_legacy_flat_reports_still_aggregate(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/"flat.json"
            p.write_text(json.dumps({"ate_translation_m": {"rmse": 0.1}}))
            result = agg.aggregate_legacy([(p, json.loads(p.read_text()))], "trajectory")
        self.assertEqual(result["aggregate"]["ate_translation_m.rmse"]["n_runs"], 1)


class NtuReportProvenanceTest(unittest.TestCase):
    def test_window_rotation_rpe_crops_window_and_uses_imu_reference(self):
        t = np.arange(0.0, 4.01, 0.01)
        omega = 0.2
        theta = omega * t
        tum = np.column_stack([
            t, np.zeros_like(t), np.zeros_like(t), np.zeros_like(t),
            np.zeros_like(t), np.zeros_like(t), np.sin(theta/2), np.cos(theta/2)])
        outside = tum[:1].copy()
        outside[0, 0] = -5.0
        tum = np.vstack([outside, tum])
        imu = np.column_stack([
            t, np.zeros_like(t), np.zeros_like(t), np.full_like(t, omega)])
        gt = np.column_stack([
            t, np.zeros_like(t), np.zeros_like(t), np.zeros_like(t),
            np.zeros_like(t), np.zeros_like(t), np.zeros_like(t), np.ones_like(t)])
        res = prism.evaluate_rotation("synthetic", tum, gt, imu, 0.0, 4.0, [0.1])
        self.assertTrue(res["available"])
        self.assertEqual(res["state_count_in_window"], len(t))
        self.assertEqual(res["primary_baseline_s"], 0.1)
        payload = res["primary"]["stats"]
        self.assertGreater(payload["n_pairs"], 300)
        for key in ("median_deg", "rms_deg", "p90_deg",
                    "yaw_median_deg", "yaw_rms_deg", "yaw_p90_deg"):
            self.assertIn(key, payload["stats_deg"])
            self.assertLess(payload["stats_deg"][key], 1e-6)
        rejected = res["primary"]["imu_integration"]["rejected_reason_counts"]
        self.assertEqual(rejected.get("ok"), payload["n_pairs"])
        json.dumps(res)

    def test_evaluator_writes_provenance_and_skips_rotation_cleanly(self):
        from unittest import mock
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)/"run"
            (run/"evaluation").mkdir(parents=True)
            (run/"trajectory").mkdir(parents=True)
            t = np.arange(60.0, 68.0 + 1e-9, 0.02)
            quat = np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1))
            density = np.column_stack([t, np.zeros((len(t), 7))])
            density[:, 7] = 1.0
            for name in ("initial_dense.tum", "optimized_dense.tum"):
                np.savetxt(run/"trajectory"/name, density, fmt="%.9f")
            gt = Path(tmp)/"gt.csv"
            gt.write_text("time_ns,seq,header_stamp_ns,x,y,z,qx,qy,qz,qw\n" +
                          "\n".join(f"{int(round(v*1e9))},0,0,0,0,0,0,0,0,1" for v in t) + "\n")
            context = {
                "bag": None, "initial_tum": str(run/"trajectory/initial_dense.tum"),
                "reference_trajectory": str(run/"trajectory/initial_dense.tum"),
                "window": {"bag_t0": 60.0, "bag_t1": 68.0},
            }
            (run/"evaluation/run_context.json").write_text(json.dumps(context))
            out = Path(tmp)/"out.json"
            argv = ["evaluate_ntu_prism.py", "--run-dir", str(run),
                    "--gt", str(gt), "--output", str(out), "--skip-rotation"]
            import io
            with mock.patch.object(sys, "argv", argv), \
                    mock.patch("sys.stdout", new=io.StringIO()):
                prism.main()
            summary = json.loads(out.read_text())
        self.assertIsNone(summary["bag"])
        self.assertEqual(summary["initial_tum"], context["initial_tum"])
        self.assertEqual(summary["reference_trajectory"],
                         context["reference_trajectory"])
        self.assertTrue(summary["rotation_protocol"]["skipped"])
        self.assertEqual(summary["rotation_results"], {})
        self.assertEqual(summary["evaluation_protocol"], "official_ntu_zero_shift")
        self.assertLess(
            summary["results"]["initial_independent_alignment"]["rmse_m"], 1e-9)


if __name__ == "__main__":
    unittest.main()
