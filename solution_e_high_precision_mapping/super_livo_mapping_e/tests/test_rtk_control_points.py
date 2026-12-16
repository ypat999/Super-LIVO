#!/usr/bin/env python3
import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'evaluate_rtk_control_points.py'
SPEC = importlib.util.spec_from_file_location('evaluate_rtk_control_points', SCRIPT)
rtk = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(rtk)


class RtkControlPointTest(unittest.TestCase):
    def test_tum_is_sorted_without_changing_values(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'traj.tum'
            p.write_text('# test\n102 2 0 0 0 0 0 1\n101 1 0 0 0 0 0 1\n')
            ts, pos, quat = rtk.read_tum(p)
            self.assertEqual(ts.tolist(), [101.0, 102.0])
            self.assertEqual(pos[:, 0].tolist(), [1.0, 2.0])
            self.assertEqual(quat[0, 3], 1.0)

    def test_duplicate_timestamps_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'traj.tum'
            p.write_text('101 1 0 0 0 0 0 1\n101 2 0 0 0 0 0 1\n')
            with self.assertRaises(ValueError):
                rtk.read_tum(p)

    def test_lever_utm_and_position_delta_are_physical(self):
        origin = [48.86329567985106, 9.326655127084944, 342.7629302665591]
        coords = {'R': np.eye(3).tolist(), 't': np.zeros(3).tolist(), 'origin': origin}
        lever = np.array([-0.073, -0.023, -0.172])
        gt_position = rtk.enu_to_utm(lever.reshape(1, 3), origin)[0]
        gt = {'CP': {'position': gt_position, 'timestamp': 101.0, 'env': 'test'}}
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            initial = d / 'initial.tum'
            optimized = d / 'optimized.tum'
            initial.write_text('101 0 0 0 0 0 0 1\n')
            optimized.write_text('101 0.01 0 0 0 0 0 1\n')
            a = rtk.evaluate(initial, gt, coords)
            b = rtk.evaluate(optimized, gt, coords)
            self.assertEqual(a['associated_count'], 1)
            self.assertLess(a['rmse_3d_m'], 1e-6)
            self.assertGreater(b['rmse_3d_m'], 0.009)
            self.assertLess(b['rmse_3d_m'], 0.011)
            change = np.linalg.norm(np.asarray(b['associations'][0]['estimated_utm']) -
                                    np.asarray(a['associations'][0]['estimated_utm']))
            self.assertGreater(change, 0.009)
            self.assertLess(change, 0.011)


if __name__ == '__main__':
    unittest.main()
