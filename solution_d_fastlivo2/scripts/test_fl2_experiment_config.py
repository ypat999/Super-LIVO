#!/usr/bin/env python3
"""Focused regression tests for FL2 experiment selection and coverage gates."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

SCRIPT = Path(__file__).with_name('fl2_experiment.py')
SPEC = importlib.util.spec_from_file_location('fl2_experiment', SCRIPT)
fl2 = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(fl2)


class HuberModeTest(unittest.TestCase):
    def resolve(self, **kwargs):
        values = dict(mode=None, reuse=False, recompute=False,
                      delta_px=3.0, launch_overrides={})
        values.update(kwargs)
        return fl2.resolve_huber_settings(**values)

    def test_default_reproduces_legacy_double_huber(self):
        settings = self.resolve()
        self.assertEqual(settings['mode'], 'double')
        self.assertFalse(settings['recompute'])
        self.assertFalse(settings['reuse_source'])

    def test_legacy_aliases_and_explicit_double(self):
        source = self.resolve(reuse=True)
        self.assertEqual(source['mode'], 'source')
        self.assertTrue(source['reuse_source'])

        current = self.resolve(recompute=True)
        self.assertEqual(current['mode'], 'current')

        both = self.resolve(reuse=True, recompute=True)
        self.assertEqual(both['mode'], 'current')

        double = self.resolve(
            launch_overrides={'b_recompute_huber': 'false'})
        self.assertEqual(double['mode'], 'double')
        self.assertFalse(double['recompute'])
        self.assertFalse(double['reuse_source'])

        explicit = self.resolve(mode='double', recompute=True)
        self.assertEqual(explicit['mode'], 'double')

    def test_launch_override_delta_and_bool(self):
        settings = self.resolve(launch_overrides={
            'b_recompute_huber': 'false',
            'b_reuse_source_huber': 'true',
            'b_huber_delta_px': '2.5',
        })
        self.assertEqual(settings['mode'], 'source')
        self.assertEqual(settings['delta_px'], 2.5)

    def test_invalid_mode_is_rejected(self):
        with self.assertRaises(ValueError):
            self.resolve(mode='surprise')


class OverlayOrderTest(unittest.TestCase):
    def test_adapter_and_d_node_prefixes_are_explicit(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            d_ws = root / 'd_ws'
            a_ws = root / 'a_ws'
            (a_ws / 'install/visual_factor_adapters').mkdir(parents=True)
            (d_ws / 'install/fast_livo_split').mkdir(parents=True)
            env = fl2.explicit_overlay_env(d_ws, d_ws, a_ws)
            self.assertEqual(
                env['ament_prefix_path'][0],
                str(a_ws / 'install/visual_factor_adapters'))
            self.assertIn(
                str(d_ws / 'install/fast_livo_split'),
                env['ament_prefix_path'])
            self.assertIn(
                str(d_ws / 'install/fast_livo_split/lib/fast_livo_split'),
                env['path'])


class TrajectoryCoverageTest(unittest.TestCase):
    def test_detects_stalled_stream_despite_late_final_pose(self):
        health = {'pre.tum': {'rows': 112, 'max_gap_s': 1.4},
                  'post.tum': {'rows': 112, 'max_gap_s': 1.4}}
        audit = fl2.trajectory_coverage_audit(health, 351, 0.5)
        self.assertEqual(audit['status'], 'fail')
        self.assertEqual(audit['failed_streams'], ['pre.tum', 'post.tum'])
        self.assertEqual(audit['streams']['post.tum']['required_rows'], 176)

    def test_complete_stream_passes(self):
        health = {'post.tum': {'rows': 329, 'max_gap_s': 0.2}}
        audit = fl2.trajectory_coverage_audit(health, 351, 0.5)
        self.assertEqual(audit['status'], 'pass')
        self.assertEqual(audit['failed_streams'], [])

    def test_disabled_and_unknown_input_are_not_failures(self):
        health = {'post.tum': {'rows': 1}}
        self.assertEqual(
            fl2.trajectory_coverage_audit(health, 351, 0.0)['status'],
            'disabled')
        self.assertEqual(
            fl2.trajectory_coverage_audit(health, None, 0.5)['status'],
            'unavailable')


if __name__ == '__main__':
    unittest.main()
