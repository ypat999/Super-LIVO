#!/usr/bin/env python3
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from trajectory_metrics import (evaluate, evaluate_loop_residuals, quat_to_matrix,
                                read_tum, rigid_se3, rotation_angle_deg)


def tum_rows(positions, rotations=None, t0=100.0):
    rows = []
    for i, p in enumerate(positions):
        q = np.array([0.0, 0.0, 0.0, 1.0]) if rotations is None else rotations[i]
        rows.append([t0 + i, *p, *q])
    return np.asarray(rows, dtype=float)


class TrajectoryMetricsTest(unittest.TestCase):
    def test_identical_trajectory_zero_ate_rpe(self):
        ref = tum_rows([[i * 0.2, 0.1 * i, 1.0] for i in range(6)])
        result = evaluate(ref.copy(), ref, rpe_delta_s=1.0,
                          reference_profile="retail_fl2_v2",
                          estimation_provenance="fl2_v2_identical")
        self.assertEqual(result["ate_translation_m"]["max"], 0.0)
        self.assertEqual(result["ate_rotation_deg"]["max"], 0.0)
        self.assertEqual(result["rpe_translation_m"]["max"], 0.0)
        self.assertIn("NOT_INDEPENDENT", result["independence"])
        self.assertFalse(result["scale_fitting"])

    def test_same_source_pgo_label_is_not_misclassified_as_independent(self):
        ref = tum_rows([[i * 0.2, 0.1 * i, 1.0] for i in range(6)])
        result = evaluate(ref.copy(), ref, rpe_delta_s=1.0,
                          reference_profile="retail_fl2_v2",
                          estimation_provenance="same_source_v2_pgo_self_reference")
        self.assertIn("NOT_INDEPENDENT", result["independence"])
        self.assertIn("v2", result["independence"])

    def test_known_translation_and_yaw(self):
        ref = tum_rows([[i * 0.2, 0.0, 0.0] for i in range(5)])
        est = ref.copy()
        est[:, 1:4] += [0.3, -0.4, 0.0]
        angle = np.radians(90.0)
        est[:, 4:8] = [0.0, 0.0, np.sin(angle / 2), np.cos(angle / 2)]
        result = evaluate(est, ref, rpe_delta_s=1.0)
        self.assertAlmostEqual(result["ate_translation_m"]["rmse"], 0.5, places=10)
        self.assertAlmostEqual(result["ate_rotation_deg"]["mean"], 90.0, places=8)
        # Constant world translation cancels in RPE.
        self.assertAlmostEqual(result["rpe_translation_m"]["max"], 0.0, places=10)

    def test_rigid_se3_no_scale_fit(self):
        ref = tum_rows([[i, 0.2 * i, 0.1 * i * i] for i in range(5)])
        rot = quat_to_matrix(np.array([0.0, 0.0, np.sin(np.pi / 8), np.cos(np.pi / 8)]))
        transformed = ref.copy()
        transformed[:, 1:4] = (rot @ ref[:, 1:4].T).T + [2.0, -3.0, 0.5]
        fitted_r, fitted_t = rigid_se3(transformed[:, 1:4], ref[:, 1:4])
        np.testing.assert_allclose(fitted_r, rot.T, atol=1e-10)
        aligned = (fitted_r @ transformed[:, 1:4].T).T + fitted_t
        np.testing.assert_allclose(aligned, ref[:, 1:4], atol=1e-10)
        result = evaluate(transformed, ref, allow_se3=True)
        self.assertAlmostEqual(result["ate_translation_m"]["max"], 0.0, places=9)
        self.assertEqual(result["alignment"], "SE3_rigid_fixed_scale")
        self.assertFalse(result["scale_fitting"])

    def test_tum_uses_qx_qy_qz_qw_and_deduplicates_last(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "poses.txt"
            path.write_text(
                "1 0 0 0 0 0 0 1\n"
                "1 9 9 9 0 0 0 1\n"
                "2 1 0 0 0 0 0 1\n")
            rows = read_tum(path)
        self.assertEqual(len(rows), 2)
        np.testing.assert_array_equal(rows[0, 1:4], [9, 9, 9])

    def test_loop_residual_uses_from_to_convention(self):
        ref = tum_rows([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 1.0, 0.0]])
        with tempfile.TemporaryDirectory() as tmp:
            loops = Path(tmp) / "loops.json"
            loops.write_text(json.dumps({"loops": [{
                "from": 0, "to": 2, "geometrically_verified": True,
                "T_from_to": [[1, 0, 0, -2], [0, 1, 0, 1],
                              [0, 0, 1, 0], [0, 0, 0, 1]],
            }]}), encoding="utf-8")
            # T_w0^-1 T_w2 gives translation [2,1,0]. The deliberately
            # different measurement [-2,1,0] differs by 4 m along x.
            result = evaluate_loop_residuals(ref, loops)
            self.assertEqual(result["loop_count"], 1)
            self.assertAlmostEqual(result["loops"][0]["translation_error_m"], 4.0)
            # Provide the exact composed measurement for a zero-residual check.
            exact = np.eye(4)
            exact[:3, 3] = [2.0, 1.0, 0.0]
            data = json.loads(loops.read_text())
            data["loops"][0]["T_from_to"] = exact.tolist()
            loops.write_text(json.dumps(data), encoding="utf-8")
            result = evaluate_loop_residuals(ref, loops)
            self.assertLess(result["loops"][0]["translation_error_m"], 1e-12)
            self.assertLess(result["loops"][0]["rotation_error_deg"], 1e-9)

    def test_rotation_angle_symmetric(self):
        a = quat_to_matrix(np.array([0.0, 0.0, 0.0, 1.0]))[None]
        q = np.array([0.0, 0.0, np.sin(np.pi / 6), np.cos(np.pi / 6)])
        b = quat_to_matrix(q)[None]
        self.assertAlmostEqual(rotation_angle_deg(a, b)[0], 60.0, places=8)


if __name__ == "__main__":
    unittest.main()
