#!/usr/bin/env python3
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import diagnose_map_layers as layers  # noqa: E402


def write_pcd(path, xyz):
    xyz = np.asarray(xyz, dtype="<f4")
    header = (
        "# .PCD v0.7 - unit test\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        "WIDTH %d\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS %d\n"
        "DATA binary\n" % (len(xyz), len(xyz))
    ).encode("ascii")
    with open(path, "wb") as stream:
        stream.write(header)
        stream.write(xyz.tobytes())


def write_tum(path, times, positions, yaw_deg):
    with open(path, "w", encoding="utf-8") as stream:
        for t, p, yaw in zip(times, positions, yaw_deg):
            half = math.radians(yaw) * 0.5
            stream.write("%.9f %.9f %.9f %.9f 0 0 %.12f %.12f\n" % (
                t, p[0], p[1], p[2], math.sin(half), math.cos(half)))


class MapLayerDiagnosticsTest(unittest.TestCase):
    def test_two_plane_layers_produce_sep_cm_and_single_plane_does_not(self):
        xs, ys = np.meshgrid(np.linspace(-2.0, 2.0, 80), np.linspace(-2.0, 2.0, 80))
        rng = np.random.default_rng(7)
        noise = rng.normal(0.0, 0.0008, xs.size)
        bottom = np.column_stack((xs.ravel(), ys.ravel(), noise))
        top = np.column_stack((xs.ravel(), ys.ravel(), 0.20 + noise))
        two_layers = layers.global_plane_layering(
            np.vstack((bottom, top)), seed=1, plane_h=0.6, bin_m=0.01,
            want_planes=2, ransac_iterations=80, ransac_sample_size=5000,
            min_inlier_fraction=0.03, min_core_points=500,
            peak_min_rel=0.12, min_sep_m=0.04)
        self.assertEqual(two_layers["status"], "ok")
        self.assertGreaterEqual(two_layers["summary"]["multi_peak_plane_count"], 1)
        separations = two_layers["summary"]["multi_peak_sep_cm"]
        self.assertTrue(any(19.0 <= value <= 21.0 for value in separations),
                        separations)

        single = layers.global_plane_layering(
            bottom, seed=1, plane_h=0.6, bin_m=0.01, want_planes=1,
            ransac_iterations=80, ransac_sample_size=5000,
            min_inlier_fraction=0.03, min_core_points=500,
            peak_min_rel=0.12, min_sep_m=0.04)
        self.assertEqual(single["status"], "ok")
        self.assertGreaterEqual(single["plane_count"], 1)
        self.assertEqual(single["planes"][0]["peak_count"], 1)
        self.assertEqual(single["planes"][0]["sep_cm"], [])
        self.assertEqual(single["summary"]["multi_peak_sep_cm"], [])

    def test_local_plane_thickness_flat_plane_is_small(self):
        xs, ys = np.meshgrid(np.linspace(-2.0, 2.0, 60), np.linspace(-2.0, 2.0, 60))
        rng = np.random.default_rng(11)
        points = np.column_stack((
            xs.ravel(), ys.ravel(), rng.normal(0.0, 0.001, xs.size)))
        stats = layers.local_plane_thickness(points, knn_k=12)
        self.assertEqual(stats["status"], "ok")
        self.assertLess(stats["p50_mm"], 3.0)
        self.assertLess(stats["p90_mm"], 6.0)

    def test_hf_theta_zero_for_constant_angular_rate_and_peaks_on_perturbation(self):
        n = 21
        times = np.arange(n, dtype=float) * 0.01
        angles = np.arange(n, dtype=float)
        angles[10] += 2.0
        positions = np.zeros((n, 3), dtype=float)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "traj.tum"
            write_tum(path, times, positions, angles)
            tum = layers.read_tum(path)
            constant = layers.hf_theta_from_tum(tum[:6])
            self.assertEqual(constant["status"], "ok")
            self.assertEqual(constant["state_count"], 6)
            self.assertLess(constant["max_deg"], 1e-6)
            self.assertLess(constant["median_deg"], 1e-6)

            perturbed = layers.hf_theta_from_tum(tum)
            self.assertEqual(perturbed["status"], "ok")
            self.assertEqual(perturbed["hf_count"], n - 2)
            self.assertAlmostEqual(perturbed["median_deg"], 0.0, places=6)
            self.assertAlmostEqual(perturbed["max_deg"], 2.0, places=4)

    def test_cli_refuses_to_overwrite_input_pcd(self):
        xs, ys = np.meshgrid(np.linspace(-1.0, 1.0, 20), np.linspace(-1.0, 1.0, 20))
        xyz = np.column_stack((xs.ravel(), ys.ravel(), np.zeros(xs.size)))
        with tempfile.TemporaryDirectory() as tmp:
            pcd = Path(tmp) / "map.pcd"
            write_pcd(pcd, xyz)
            before = pcd.read_bytes()
            code = layers.main([str(pcd), "--output", str(pcd)])
            self.assertEqual(code, 2)
            self.assertEqual(pcd.read_bytes(), before)

    def test_cli_writes_json_with_provenance(self):
        xs, ys = np.meshgrid(np.linspace(-1.0, 1.0, 40), np.linspace(-1.0, 1.0, 40))
        xyz = np.column_stack((xs.ravel(), ys.ravel(), np.zeros(xs.size)))
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            pcd = tmp / "map.pcd"
            tum = tmp / "traj.tum"
            output = tmp / "diag.json"
            write_pcd(pcd, xyz)
            n = 12
            write_tum(tum, np.arange(n) * 0.01, np.zeros((n, 3)),
                      np.arange(n, dtype=float))
            code = layers.main([
                str(pcd), "--trajectory", "initial=%s" % tum,
                "--sample-size", "800", "--seed", "5",
                "--ransac-iterations", "30", "--ransac-sample-size", "400",
                "--min-core-points", "100", "--output", str(output),
                "--skip-local",
            ])
            self.assertEqual(code, 0)
            report = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(report["schema"], layers.SCHEMA)
            self.assertFalse(report["inputs_modified"])
            self.assertEqual(
                report["pcd"]["map"]["local_plane_thickness"]["reason"], "requested")
            self.assertEqual(report["trajectory_hf_theta"]["initial"]["status"], "ok")
            self.assertEqual(report["trajectory_hf_theta"]["initial"]["hf_count"], n - 2)
            self.assertEqual(report["pcd"]["map"]["sampling"]["sampled_rows"], 800)


if __name__ == "__main__":
    unittest.main()
