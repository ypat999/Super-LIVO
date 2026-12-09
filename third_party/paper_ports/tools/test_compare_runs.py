#!/usr/bin/env python3
import csv
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("compare_runs", HERE / "compare_runs.py")
mod = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(mod)


class CompareRunsTest(unittest.TestCase):
    def test_missing_and_empty_do_not_crash(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            empty = root / "empty"
            empty.mkdir()
            (empty / "paper_dalio.csv").write_text("t,lambda_min\n", encoding="utf-8")
            result = mod.summarize_run(empty)
            self.assertEqual(result["frames"], 0)
            self.assertEqual(result["errors"]["dalio"], "empty")
            self.assertEqual(result["errors"]["batches"], "missing")
            self.assertIsNone(result["time_window"])

    def test_basic_metrics_and_nonfinite(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            with (root / "paper_dalio.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "valid", "early_stopped", "shadow_ok", "lambda_min",
                            "processed_points", "selected_points", "observe_ms",
                            "dx_raw_6d", "dx_statistical_6d", "weak_var_statistical_6d"])
                w.writerow([10, 1, 1, 1, 20, 100, 90, 5, 0.1, 0.05, 0.2])
                w.writerow([11, 1, 0, 1, "nan", 200, 180, 7, 0.2, 0.1, 0.3])
            result = mod.summarize_run(root)
            self.assertEqual(result["frames"], 2)
            self.assertEqual(result["early_stop_frames"], 1)
            self.assertEqual(result["lambda_min"]["n"], 1)
            self.assertEqual(result["observe_ms"]["p50"], 6.0)
            self.assertEqual(result["time_window"]["span_s"], 1.0)

    def test_node_health_detects_death_independently_of_launch_rc(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "node.log").write_text(
                "[INFO] shutting down\n"
                "[ERROR] process has died [pid 1, exit code -11, cmd 'node'].\n",
                encoding="utf-8")
            (root / "run_result.txt").write_text("bag_rc=124\nnode_rc=139\n", encoding="utf-8")
            health = mod.summarize_run(root)["node_health"]
            self.assertEqual(health["abnormal_death_count"], 1)
            self.assertEqual(health["node_rc"], 139)
            self.assertEqual(health["abnormal_deaths"][0]["exit_code"], -11)

            (root / "run_result.txt").write_text("bag_rc=124\nnode_rc=143\n", encoding="utf-8")
            clean = mod.summarize_run(root)["node_health"]
            self.assertEqual(clean["abnormal_death_count"], 1)
            self.assertEqual(clean["node_rc"], 143)

            (root / "node.log").write_text(
                "[ERROR] process has died [pid 1, exit code -2, cmd 'node'].\n",
                encoding="utf-8")
            (root / "run_result.txt").write_text("node_rc=130\n", encoding="utf-8")
            sigint = mod.summarize_run(root)["node_health"]
            self.assertEqual(sigint["abnormal_death_count"], 0)

            (root / "node.log").write_text("", encoding="utf-8")
            (root / "run_result.txt").write_text("node_rc=1\n", encoding="utf-8")
            nonzero = mod.summarize_run(root)["node_health"]
            self.assertEqual(nonzero["abnormal_death_count"], 1)

    def test_comparison_without_metrics_is_null(self):
        a = {"observe_ms": {"n": 0}}
        b = {"observe_ms": {"n": 2, "mean": 5, "p50": 5, "p95": 6}}
        self.assertIsNone(mod.relative_delta(a, b, "observe_ms"))

    def test_fl2_missing_baseline_and_empty_diagnostic(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "provenance.txt").write_text("project=fl2\nmode=base\n", encoding="utf-8")
            baseline = mod.summarize_run(root)
            self.assertIsNone(baseline["fl2_rs"])
            # An FL2 baseline has no Super-LIO CSV and is not a DALIO error.
            self.assertNotIn("dalio", baseline["errors"])

            (root / "fl2_rs_frame_test.csv").write_text(
                "frame_id,knots,projection_calls\n", encoding="utf-8")
            empty = mod.summarize_run(root)
            self.assertEqual(empty["fl2_rs"]["frames"], 0)
            self.assertEqual(empty["fl2_rs"]["errors"]["fl2_rs_frame_test.csv"], "empty")

    def test_main_writes_json_and_flat_csv(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            run = root / "run"
            run.mkdir()
            with (run / "paper_dalio.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "valid", "observe_ms", "processed_points"])
                w.writerow([1.0, 1, 2.5, 100])
            out = root / "report.json"
            old_argv = __import__("sys").argv
            try:
                __import__("sys").argv = ["compare_runs.py", str(run), "--out", str(out)]
                self.assertEqual(mod.main(), 0)
            finally:
                __import__("sys").argv = old_argv
            self.assertTrue(out.exists())
            with out.with_suffix(".csv").open(newline="", encoding="utf-8") as f:
                table = list(csv.DictReader(f))
            self.assertEqual(len(table), 1)
            self.assertEqual(table[0]["frames"], "1")
            self.assertEqual(table[0]["observe_ms_mean"], "2.5")
            self.assertEqual(table[0]["fl2_projection_calls"], "")

    def test_fl2_diagnostic_totals_and_augmented_gate(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            with (root / "fl2_rs_frame_1.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["frame_id", "knots", "projection_calls", "projection_converged",
                            "residual_calls", "map_created", "augmented_active",
                            "trajectory_model", "status"])
                w.writerow([1, 2, 10, 7, 3, 4, 0, "local_constant_motion_nominal",
                            "no_cross_covariance"])
                w.writerow([2, 3, 20, 12, 5, 6, 0, "local_constant_motion_nominal",
                            "no_cross_covariance"])
            result = mod.summarize_run(root)["fl2_rs"]
            self.assertEqual(result["frames"], 2)
            self.assertEqual(result["projection_calls"], 30)
            self.assertEqual(result["projection_converged"], 19)
            self.assertEqual(result["residual_calls"], 8)
            self.assertEqual(result["map_created"], 10)
            self.assertEqual(result["augmented_active_frames"], 0)
            self.assertEqual(result["knots"]["max"], 3)


if __name__ == "__main__":
    unittest.main()
