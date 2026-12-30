#!/usr/bin/env python3
"""Focused regression tests for FL2 experiment selection and coverage gates."""
import importlib.util
import json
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

    def test_adapter_local_colorizer_is_used_before_underlay(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            d_ws = root / 'd_ws'
            a_ws = root / 'a_ws'
            for package in ('visual_factor_adapters', 'fast_livo_split'):
                (a_ws / f'install/{package}').mkdir(parents=True)
                (d_ws / f'install/{package}').mkdir(parents=True)
            (a_ws / 'install/setup.bash').write_text('')
            (d_ws / 'install/setup.bash').write_text('')
            colorizer_lib = a_ws / 'install/pointcloud_colorizer/lib'
            colorizer_lib.mkdir(parents=True)
            env = fl2.ros_env(229, d_ws, d_ws, a_ws)
            self.assertIn(
                str(a_ws / 'install/visual_factor_adapters/lib'),
                env['LD_LIBRARY_PATH'])
            self.assertIn(str(colorizer_lib), env['LD_LIBRARY_PATH'])
            self.assertLess(
                env['LD_LIBRARY_PATH'].index(str(colorizer_lib)),
                env['LD_LIBRARY_PATH'].index('/home/ywj/git/Super-LIVO/build/install'))


class CycloneDdsParticipantConfigTest(unittest.TestCase):
    def test_default_preserves_unset_uri(self):
        self.assertEqual(fl2.cyclonedds_participant_uri(0), '')
        self.assertEqual(fl2.cyclonedds_participant_uri(None), '')

    def test_explicit_cap_is_bounded_and_serialized_as_xml(self):
        uri = fl2.cyclonedds_participant_uri(64)
        self.assertIn('<ParticipantIndex>auto</ParticipantIndex>', uri)
        self.assertIn('<MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>', uri)
        for bad in (9, 121, -1):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                fl2.cyclonedds_participant_uri(bad)

    def test_ros_env_exports_only_requested_cap(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ws = root / 'ws'
            (ws / 'install/setup.bash').parent.mkdir(parents=True)
            (ws / 'install/setup.bash').write_text('')
            env = fl2.ros_env(229, ws, ws, ws,
                              cyclonedds_max_auto_participants=64)
            self.assertIn('MaxAutoParticipantIndex>64', env['CYCLONEDDS_URI'])
            default_env = fl2.ros_env(229, ws, ws, ws)
            self.assertNotIn('CYCLONEDDS_URI', default_env)


class PointRecordingAuditTest(unittest.TestCase):
    def make_capture(self, root, **overrides):
        capture = Path(root) / 'lio_points'
        (capture / 'points').mkdir(parents=True)
        (capture / 'points/00000001.npz').write_bytes(b'placeholder')
        (capture / 'frames.jsonl').write_text('{}\n')
        summary = dict(complete=True, write_errors=0,
                       dropped_queue_frames=0, accepted_frames=1)
        summary.update(overrides)
        (capture / 'recording_complete.json').write_text(json.dumps(summary))
        return capture

    def test_complete_recording_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = fl2.audit_point_recording(self.make_capture(tmp))
            self.assertTrue(result['ok'], result)
            self.assertEqual(result['npz_count'], 1)
            self.assertEqual(result['index_rows'], 1)

    def test_queue_drop_write_error_and_count_mismatch_fail(self):
        cases = [
            {'dropped_queue_frames': 1},
            {'write_errors': 1},
            {'complete': False},
            {'accepted_frames': 2},
        ]
        for overrides in cases:
            with self.subTest(**overrides), tempfile.TemporaryDirectory() as tmp:
                result = fl2.audit_point_recording(
                    self.make_capture(tmp, **overrides))
                self.assertFalse(result['ok'])

    def test_missing_completion_manifest_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            capture = self.make_capture(tmp)
            (capture / 'recording_complete.json').unlink()
            self.assertFalse(fl2.audit_point_recording(capture)['ok'])


class VioRecordingPolicyTest(unittest.TestCase):
    def test_dedicated_modes_record_by_default(self):
        for mode in ('d_fl2_vio', 'd_fl2_vio_pose6', 'd_proxy_vio'):
            with self.subTest(mode=mode):
                self.assertTrue(fl2.vio_record_requested(mode, {}))

    def test_b_requires_explicit_vio_opt_in(self):
        self.assertFalse(fl2.vio_record_requested('d_b', {}))
        self.assertFalse(fl2.vio_record_requested(
            'd_b', {'enable_fl2_vio': 'true'}))
        self.assertTrue(fl2.vio_record_requested('d_b', {
            'enable_fl2_vio': 'true', 'allow_b_vio': 'true'}))
        self.assertFalse(fl2.vio_record_requested(
            'd_b', {'enable_fl2_vio': 'false', 'allow_b_vio': 'true'}))


class PointRecordingOptionTest(unittest.TestCase):
    def test_help_lists_managed_point_recording_options(self):
        import subprocess
        import sys
        result = subprocess.run(
            [sys.executable, str(SCRIPT), '--help'],
            text=True, capture_output=True, timeout=20, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('--record-lio-points', result.stdout)
        self.assertIn('--lio-points-stride', result.stdout)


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

    def test_optional_empty_diagnostic_stream_does_not_fail(self):
        health = {'pre.tum': {'rows': 329, 'max_gap_s': 0.2},
                  'vio.tum': {'rows': 320, 'max_gap_s': 0.2},
                  'imu_propagate.tum': {'rows': 0, 'max_gap_s': None}}
        audit = fl2.trajectory_coverage_audit(
            health, 351, 0.5,
            required_streams={'pre.tum', 'vio.tum'})
        self.assertEqual(audit['status'], 'pass')
        self.assertEqual(audit['failed_streams'], [])
        self.assertFalse(audit['streams']['imu_propagate.tum']['required'])
        self.assertFalse(audit['streams']['imu_propagate.tum']['failed'])

    def test_disabled_and_unknown_input_are_not_failures(self):
        health = {'post.tum': {'rows': 1}}
        self.assertEqual(
            fl2.trajectory_coverage_audit(health, 351, 0.0)['status'],
            'disabled')
        self.assertEqual(
            fl2.trajectory_coverage_audit(health, None, 0.5)['status'],
            'unavailable')


class TrajectoryMotionAuditTest(unittest.TestCase):
    @staticmethod
    def health(path=22.0, duration=66.0, step=0.1, step_dt=0.1, end=0.01):
        return {'post.tum': {
            'rows': 660, 'path_m': path, 'duration_s': duration,
            'max_step_m': step, 'max_step_dt_s': step_dt,
            'end_distance_from_start_m': end}}

    def test_normal_bright_motion_passes(self):
        result = fl2.trajectory_motion_audit({'post.tum': self.health()})
        self.assertEqual(result['status'], 'pass')
        self.assertEqual(result['failed_streams'], [])

    def test_metric_scale_divergence_fails_without_claiming_ate(self):
        result = fl2.trajectory_motion_audit(
            self.health(path=669.49, step=8.554, end=654.0))
        self.assertEqual(result['status'], 'fail')
        reasons = result['streams']['post.tum']['reasons']
        self.assertIn('MAX_STEP', reasons)
        self.assertIn('PATH_SPEED', reasons)
        self.assertNotIn('MAX_END_DISTANCE', reasons)
        self.assertIn('not ATE', result['semantics'])

    def test_large_step_across_long_gap_is_not_called_instant_jump(self):
        h = self.health(path=30.0, duration=66.0, step=3.0, step_dt=1.0)
        result = fl2.trajectory_motion_audit(h)
        self.assertEqual(result['status'], 'pass')
        self.assertTrue(result['streams']['post.tum']['max_step_gap_exempt'])

    def test_short_window_speed_and_optional_absolute_limits(self):
        h = self.health(path=200.0, duration=10.0, step=0.2)
        self.assertEqual(fl2.trajectory_motion_audit(h)['status'], 'pass')
        result = fl2.trajectory_motion_audit(
            self.health(), max_path_m=20.0,
            max_end_distance_m=0.005)
        self.assertEqual(result['status'], 'fail')
        self.assertIn('MAX_PATH', result['streams']['post.tum']['reasons'])
        self.assertIn('MAX_END_DISTANCE', result['streams']['post.tum']['reasons'])


class NativeExitClassificationTest(unittest.TestCase):
    @staticmethod
    def death(pid, code):
        return (f'[ERROR] [fl2_lio_node-3]: process has died [pid {pid}, '
                f'exit code {code}, cmd \'fl2_lio_node\']')

    def test_sigint_is_not_a_native_crash(self):
        self.assertEqual(
            fl2.native_abnormal_exit_pids(self.death(10, -2)), ([], []))

    def test_segv_and_abort_are_distinct(self):
        text = '\n'.join((self.death(11, -11), self.death(12, -6)))
        self.assertEqual(
            fl2.native_abnormal_exit_pids(text), (['11'], ['12']))


if __name__ == '__main__':
    unittest.main()
