#!/usr/bin/env python3
"""odom_vs_gt 合成协议回归；不读取 ROS bag，也不需要 ROS 环境。"""
import contextlib
import csv
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))
import odom_vs_gt as og  # noqa: E402


def axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    R = np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)
    q = np.r_[axis * np.sin(angle * 0.5), np.cos(angle * 0.5)]
    return R, q


def body_path(t):
    tau = t - t[0]
    return np.column_stack((0.03 * tau,
                            0.20 * np.sin(0.30 * tau),
                            0.10 * np.cos(0.20 * tau)))


def make_tum(t, p, quats):
    return np.column_stack((t, p, quats))


def quiet_eval(*args, **kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return og.evaluate_trajectory(*args, **kwargs)


class PrismAndAssociationTests(unittest.TestCase):
    def test_prism_offset_uses_estimated_body_rotation(self):
        t = np.round(np.arange(0.0, 20.0 + 0.01, 0.1), 10)
        p = body_path(t)
        quats = []
        gt_p = []
        for k, tk in enumerate(t):
            angle = 0.25 + 0.7 * np.sin(0.17 * tk)
            R, q = axis_rotation([0.3, -0.2, 1.0], angle)
            quats.append(q)
            gt_p.append(p[k] + R @ og.T_B_PRISM)
        est = make_tum(t, p, np.asarray(quats))
        gt = make_tum(t, np.asarray(gt_p), np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1)))

        r = quiet_eval('rotating-prism', est, gt, rpe_dts=[10.0])

        self.assertTrue(r['valid'])
        for k in range(len(t)):
            R = og.quat_to_rot(est[k, 4:8])
            np.testing.assert_allclose(r['prism_offsets'][k], R @ og.T_B_PRISM,
                                       atol=1e-12, rtol=0)
        self.assertLess(r['ate'], 1e-9)
        self.assertTrue(r['report']['no_attitude_gt'])
        self.assertFalse(r['report']['attitude_ate_computed'])

    def test_gt_gap_over_01_rejects_bracketed_estimate_samples(self):
        # 0.2 和 0.4 相距 0.2 s；0.25/0.35 都有一侧距离 >0.1 s。
        gt_t = np.array([0.0, 0.1, 0.2, 0.4, 0.5])
        gt = np.zeros((len(gt_t), 8))
        gt[:, 0] = gt_t
        gt[:, 4:8] = [0.0, 0.0, 0.0, 1.0]
        est_t = np.array([0.05, 0.15, 0.25, 0.35, 0.45])

        _, ok = og.interp_gt_at(gt, est_t)

        np.testing.assert_array_equal(ok, [True, True, False, False, True])

        two = np.zeros((2, 8))
        two[:, 0] = [0.0, 0.2]
        _, boundary_ok = og.interp_gt_at(two, np.array([0.1, 0.100001]))
        np.testing.assert_array_equal(boundary_ok, [True, False])

    def test_endpoint_extrapolation_is_explicit_and_strict_mode_rejects_it(self):
        gt_t = np.array([0.0, 0.05, 0.1, 0.15, 0.2])
        gt = np.zeros((len(gt_t), 8))
        gt[:, 0] = gt_t
        gt[:, 1] = gt_t
        gt[:, 4:8] = [0.0, 0.0, 0.0, 1.0]
        # +/-0.01 s is outside the GT bracket but within both clipped-end
        # gaps, so the historical extrapolation path is explicitly exercised.
        est_t = np.array([-0.01, 0.0, 0.05, 0.2, 0.21])
        p, ok = og.interp_gt_at(gt, est_t, allow_endpoint_extrapolation=True)
        np.testing.assert_array_equal(ok, [True, True, True, True, True])
        self.assertAlmostEqual(p[0, 0], -0.01, places=12)
        self.assertAlmostEqual(p[4, 0], 0.21, places=12)
        _, strict_ok = og.interp_gt_at(gt, est_t, allow_endpoint_extrapolation=False)
        np.testing.assert_array_equal(strict_ok, [False, True, True, True, False])
        self.assertEqual(float(p[1, 0]), 0.0)
        self.assertEqual(float(p[3, 0]), 0.2)

    def test_five_ate_segments_partition_all_associated_samples(self):
        t = np.round(np.arange(0.0, 20.0 + 0.01, 0.1), 10)
        q = np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1))
        p = body_path(t)
        est = make_tum(t, p, q)
        gt = make_tum(t, p + og.T_B_PRISM, q)
        r = quiet_eval('five-segments', est, gt, rpe_dts=[10.0])
        ns = [s['n'] for s in r['report']['ate']['five_segments']]
        self.assertEqual(sum(ns), r['n'])
        self.assertGreater(ns[-1], 0)
        self.assertLessEqual(abs(r['t'][-1] - (r['t'][0] +
                                 r['report']['ate']['evaluated_span_s'])), 1e-9)

    def test_evaluate_coverage_excludes_real_gt_hole(self):
        t = np.round(np.arange(0.0, 19.99, 0.1), 10)
        gt_t = np.round(np.arange(0.0, 20.001, 0.05), 10)
        # 形成 5.0 -> 5.4 s 的真值空洞。空洞两端的估计点也因另一侧
        # 相邻 GT 间隔 >0.1 s 而被官方 combteeth 规则剔除。
        keep = ~((gt_t > 5.0) & (gt_t < 5.4))
        gt_t = gt_t[keep]
        p = body_path(t)
        gt_p = body_path(gt_t) + og.T_B_PRISM
        q = np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1))
        est = make_tum(t, p, q)
        gt = make_tum(gt_t, gt_p, np.tile([0.0, 0.0, 0.0, 1.0], (len(gt_t), 1)))

        r = quiet_eval('hole', est, gt, rpe_dts=[10.0])

        self.assertTrue(r['valid'])
        rejected_t = {round(float(x), 6) for x in (5.1, 5.2, 5.3, 5.4)}
        evaluated_t = {round(float(x), 6) for x in r['t']}
        self.assertTrue(rejected_t.isdisjoint(evaluated_t))
        self.assertIn(5.0, evaluated_t)
        self.assertEqual(r['n'], len(t) - 4)
        self.assertEqual(r['report']['n_est_samples'], len(t))
        self.assertEqual(r['report']['gt_association']['n_associated'], len(t) - 4)
        self.assertAlmostEqual(r['report']['coverage']['coverage_of_est'],
                               (len(t) - 4) / len(t), places=12)
        self.assertIsNotNone(r['report']['time_ranges_s']['associated_evaluate'])


class AlignmentAndRpeTests(unittest.TestCase):
    def test_scale_free_se3_recovers_known_transform_direction(self):
        # 40 s 跨度同时容纳 10 s 和 30 s 窗口；20 s 轨迹的 30 s 无配对另测。
        t = np.round(np.arange(0.0, 40.0 + 0.01, 0.1), 10)
        p = body_path(t)
        q = np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1))
        R_true, _ = axis_rotation([0.4, -0.3, 0.866], 0.53)
        t_true = np.array([12.5, -7.2, 3.1])
        prism = p + og.T_B_PRISM
        gt_p = (R_true @ prism.T).T + t_true
        est = make_tum(t, p, q)
        gt = make_tum(t, gt_p, q)

        r = quiet_eval('known-se3', est, gt, rpe_dts=[10.0, 30.0])

        self.assertTrue(r['valid'])
        self.assertLess(r['ate'], 1e-9)
        np.testing.assert_allclose(r['R'], R_true, atol=1e-9, rtol=0)
        np.testing.assert_allclose(r['tr'], t_true, atol=1e-8, rtol=0)
        report_R = np.asarray(r['report']['alignment']['R_row_major'])
        report_t = np.asarray(r['report']['alignment']['t_m'])
        np.testing.assert_allclose(report_R, R_true, atol=1e-9, rtol=0)
        np.testing.assert_allclose(report_t, t_true, atol=1e-8, rtol=0)
        for item in r['rpe_details']:
            self.assertLess(item['summary']['rmse_m'], 1e-8)
            self.assertTrue(item['summary']['same_associated_times_for_est_and_gt'])
            self.assertTrue(item['summary']['same_estimated_prism_compensation_as_ate'])
            self.assertTrue(item['summary']['gt_is_prism_no_extra_offset'])
            self.assertTrue(item['summary']['same_ate_se3'])

    def test_translational_rpe_identity_and_known_motion_error(self):
        t = np.round(np.arange(0.0, 40.0 + 0.01, 0.1), 10)
        pg = body_path(t)
        zero = og.compute_translational_rpe(t, pg, pg, target_dts=[10.0, 30.0])

        expected_n = {10.0: 301, 30.0: 101}
        for item in zero:
            dt = item['summary']['target_dt_s']
            self.assertEqual(item['summary']['n'], expected_n[dt])
            self.assertLess(item['summary']['rmse_m'], 1e-12)
            self.assertEqual(item['summary']['metric'], 'aligned_translational_rpe')
            self.assertIn('same full-trajectory', item['summary']['alignment'])

        # 每时刻 x 方向附加 0.01*t 的误差；相对位移误差为 0.01*实际Δt。
        pe = pg + np.column_stack((0.01 * t, np.zeros_like(t), np.zeros_like(t)))
        known = og.compute_translational_rpe(t, pe, pg, target_dts=[10.0, 30.0])
        for item in known:
            expected_errors = 0.01 * item['actual_dt']
            expected_rmse = np.sqrt(np.mean(expected_errors ** 2))
            self.assertAlmostEqual(item['summary']['rmse_m'], expected_rmse, places=10)
            np.testing.assert_allclose(item['errors'], expected_errors, atol=1e-10, rtol=0)

    def test_rpe_with_insufficient_span_reports_null_not_fake_zero(self):
        t = np.arange(0.0, 20.0, 0.1)
        item = og.compute_translational_rpe(t, body_path(t), body_path(t),
                                            target_dts=[30.0])[0]
        self.assertEqual(item['summary']['n'], 0)
        self.assertIsNone(item['summary']['rmse_m'])
        self.assertIsNone(item['summary']['actual_dt_range_s'])

    def test_rpe_does_not_allow_thirty_percent_baseline_jitter(self):
        t = np.array([0.0, 3.0])
        i, j = og.fixed_window_pairs(t, 10.0, tolerance_s=0.1)
        self.assertEqual(len(i), 0)


class GtParsingAndCliTests(unittest.TestCase):
    def test_load_gt_reads_actual_quaternion_columns(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / 'gt.csv'
            path.write_text(
                '%time,seq,stamp,x,y,z,qx,qy,qz,qw\n'
                '1000000000,0,0,1,2,3,0,0,0,1\n'
                '2000000000,1,0,1,2,3,0,0,0.19509032201612825,0.9807852804032304\n'
                '3000000000,2,0,1,2,3,0,0,0.3826834323650898,0.9238795325112867\n',
                encoding='utf-8')
            with contextlib.redirect_stdout(io.StringIO()):
                gt = og.load_gt(str(path))
            self.assertEqual(gt.shape, (3, 8))
            np.testing.assert_allclose(gt[:, 1:4], [[1, 2, 3]] * 3)
            np.testing.assert_allclose(gt[1, 4:8],
                                       [0, 0, 0.195090322, 0.980785280], atol=1e-8)
            self.assertTrue(og.gt_has_attitude(gt))

    def test_cli_json_samples_and_deterministic_repeat(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            t = np.round(np.arange(100.0, 130.0 + 0.01, 0.1), 10)
            p = body_path(t)
            q = np.tile([0.0, 0.0, 0.0, 1.0], (len(t), 1))
            tum = root / 'estimate.txt'
            with tum.open('w', encoding='utf-8') as f:
                for row in make_tum(t, p, q):
                    f.write(' '.join('%.12f' % x for x in row) + '\n')

            # 在估计时刻之间插入 GT 中点，避免首个估计点右侧恰好是
            # 0.1 s 临界间隔（整数 ns 回秒的浮点误差会严格超过 0.1）。
            # 估计时刻本身仍有精确 GT，因此零 ATE 不依赖插值近似。
            gt_t = np.sort(np.concatenate((t, t[:-1] + 0.05)))
            gt_p = body_path(gt_t) + og.T_B_PRISM
            gt_path = root / 'ground_truth.csv'
            with gt_path.open('w', encoding='utf-8') as f:
                f.write('%time,seq,stamp,x,y,z,qx,qy,qz,qw\n')
                for k, (tk, pk) in enumerate(zip(gt_t, gt_p)):
                    f.write('%d,%d,0,%.15g,%.15g,%.15g,0,0,0,1\n' %
                            (int(round(tk * 1e9)), k, *pk))

            json1 = root / 'artifacts' / 'ntu_ate_rpe.json'
            samples1 = root / 'artifacts' / 'samples.csv'
            base_cmd = [sys.executable, str(TOOLS_DIR / 'odom_vs_gt.py'),
                        '--gt', str(gt_path), '--bag', str(tum),
                        '--topic', '/lio/odom', '--label', 'synthetic',
                        '--rpe-dt', '10,30']
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
            cp = subprocess.run(base_cmd + ['--json-out', str(json1),
                                            '--samples-out', str(samples1)],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                text=True, env=env, timeout=60)
            self.assertEqual(cp.returncode, 0, msg=cp.stdout + cp.stderr)

            report = json.loads(json1.read_text(encoding='utf-8'))
            seq = report['sequences'][0]
            self.assertTrue(seq['valid'])
            self.assertEqual(seq['n'], len(t))
            self.assertEqual(seq['coverage']['coverage_of_est'], 1.0)
            self.assertFalse(seq['gt_has_attitude'])
            self.assertTrue(seq['no_attitude_gt'])
            self.assertFalse(seq['attitude_ate_computed'])
            self.assertEqual(len(seq['ate']['five_segment_rmse_m']), 5)
            self.assertIn('R_row_major', seq['alignment'])
            self.assertIn('t_m', seq['alignment'])
            self.assertEqual(len(seq['body_to_prism']['vector_m']), 3)
            self.assertEqual([x['target_dt_s'] for x in seq['rpe']], [10.0, 30.0])
            self.assertLess(seq['ate']['rmse_m'], 1e-8)
            for item in seq['rpe']:
                self.assertLess(item['rmse_m'], 1e-8)
                self.assertTrue(item['same_associated_times_for_est_and_gt']
                                if 'same_associated_times_for_est_and_gt' in item else True)

            with samples1.open(newline='', encoding='utf-8') as f:
                rows = list(csv.DictReader(f))
            ate_rows = [x for x in rows if x['kind'] == 'ate']
            rpe10_rows = [x for x in rows if x['kind'] == 'rpe' and
                         float(x['target_dt_s']) == 10.0]
            rpe30_rows = [x for x in rows if x['kind'] == 'rpe' and
                          float(x['target_dt_s']) == 30.0]
            self.assertEqual(len(ate_rows), seq['n'])
            rpe_rows = {10.0: rpe10_rows, 30.0: rpe30_rows}
            for summary in seq['rpe']:
                dt = summary['target_dt_s']
                rows_for_dt = rpe_rows[dt]
                self.assertEqual(len(rows_for_dt), summary['n'])
                self.assertGreater(summary['n'], 0)
                for row in rows_for_dt:
                    self.assertLessEqual(abs(float(row['dt_s']) - dt),
                                         summary['tolerance_s'])
            self.assertTrue(all(x['error_m'] != '' for x in rows))

            json2 = root / 'ntu_ate_rpe_repeat.json'
            cp2 = subprocess.run(base_cmd + ['--json-out', str(json2)],
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 text=True, env=env, timeout=60)
            self.assertEqual(cp2.returncode, 0, msg=cp2.stdout + cp2.stderr)
            self.assertEqual(json1.read_bytes(), json2.read_bytes())


if __name__ == '__main__':
    unittest.main(verbosity=2)
