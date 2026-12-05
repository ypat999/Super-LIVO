#!/usr/bin/env python3
"""Synthetic trajectory checks for C same-protocol evaluation."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

_MODULE_PATH = Path(__file__).with_name("c_evaluate_snapshots.py")
_SPEC = importlib.util.spec_from_file_location("c_evaluate_snapshots", _MODULE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
evaluation = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(evaluation)


class EvaluationTest(unittest.TestCase):
    def test_interpolation_and_known_relative_error(self) -> None:
        t = np.arange(0.0, 5.0 + 0.01, 0.1)
        # Rotation about z at 10 deg/s, translation at 0.5 m/s.
        rot = Rotation.from_euler("z", 10.0 * t, degrees=True).as_matrix()
        pos = np.column_stack([0.5 * t, np.zeros_like(t), np.zeros_like(t)])
        ref = evaluation.make_tum(t, pos, rot)

        te = t + 0.05
        rigid_rot = Rotation.from_euler("z", 1.0, degrees=True).as_matrix()
        est_rot = np.einsum("ij,njk->nik", rigid_rot,
                            Rotation.from_euler("z", 10.0 * te, degrees=True).as_matrix())
        est_pos = (rigid_rot @ np.column_stack([0.5 * te, np.zeros_like(te),
                                                np.zeros_like(te)]).T).T
        est_pos += np.array([0.1, 0.0, 0.0])
        est = evaluation.make_tum(te, est_pos, est_rot)
        ref_s, est_s, kept = evaluation.associate_interpolated(est, ref, 0.06)
        self.assertEqual(len(kept), len(te) - 1)
        np.testing.assert_allclose(ref_s.timestamps, est.timestamps[kept])
        # SLERP and position interpolation recover exact linear motion inside
        # the reference range; the final est sample at t=5.05 is rejected
        # because extrapolation is forbidden.
        expected_ref_pos = 0.5 * ref_s.timestamps[:, None] * np.array([1.0, 0.0, 0.0])
        np.testing.assert_allclose(ref_s.positions_xyz, expected_ref_pos, atol=1e-9)
        rel_t, rel_r, _ = evaluation.rpe_by_time(est_s, ref_s, 1.0, tol=0.06)
        # A fixed left SE3 transform cancels exactly in relative motion.
        self.assertLess(float(np.max(rel_t)), 1e-8)
        self.assertLess(float(np.max(rel_r)), 1e-5)

    def test_reference_frame_conversion(self) -> None:
        q = [0.0, 0.0, 0.0, 1.0]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "ref.txt"
            path.write_text(f"10 1 2 3 {' '.join(map(str, q))}\n", encoding="utf-8")
            t_il = np.eye(4)
            t_il[:3, 3] = [0.1, 0.2, 0.3]
            imu = evaluation.load_lio_reference(path, t_il, "imu")
            lidar = evaluation.load_lio_reference(path, t_il, "lidar")
            np.testing.assert_allclose(imu.positions_xyz[0], [1, 2, 3])
            np.testing.assert_allclose(lidar.positions_xyz[0], [1.1, 2.2, 3.3])

    def test_projection_rejects_behind_camera(self) -> None:
        t_wc = np.eye(4)
        k = np.array([[100.0, 0, 320.0], [0, 100.0, 256.0], [0, 0, 1]])
        points = np.array([[0.0, 0.0, 2.0], [0.0, 0.0, -2.0], [100.0, 0.0, 2.0]])
        uv, valid = evaluation.project_points(points, t_wc, k, 640, 512)
        self.assertTrue(valid[0])
        self.assertFalse(valid[1])
        self.assertFalse(valid[2])
        np.testing.assert_allclose(uv[0], [320, 256])


if __name__ == "__main__":
    unittest.main()
