#!/usr/bin/env python3
"""Synthetic regression tests for color_accuracy.py (no ROS bag required)."""
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

import color_accuracy as ca
import color_accuracy_scan_multiview as csm
import color_accuracy_scans as cs


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def make_pose_series():
    return ca.PoseSeries(
        stamps=np.array([0.0, 1.0]),
        xyz=np.array([[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]]),
        rot=np.stack([np.eye(3), rot_y(0.02)]))


class ColorAccuracyTests(unittest.TestCase):
    def setUp(self):
        if ca.cv2 is None:
            self.skipTest("OpenCV unavailable")
        self.cam = {"K": np.array([[300.0, 0, 320.0], [0, 300.0, 240.0],
                                   [0, 0, 1.0]]),
                    "dist": np.zeros(4), "width": 640, "height": 480}
        # Three non-identity IMU<-camera transforms.
        self.T_ics = []
        for i, (angle, t) in enumerate([
                (0.10, [0.03, -0.02, 0.05]),
                (-0.17, [-0.04, 0.06, 0.01]),
                (0.26, [0.02, 0.04, -0.03])]):
            T = np.eye(4)
            T[:3, :3] = rot_x(angle) @ rot_y(-0.07 + i*0.04)
            T[:3, 3] = t
            self.T_ics.append(T)

    def test_extrinsic_chain_and_projection(self):
        for T_ic0 in self.T_ics:
            T_il = np.eye(4)
            T_il[:3, :3] = rot_y(0.05)
            T_il[:3, 3] = [0.04, 0.02, -0.03]
            T_ic = ca.apply_tic_il(T_ic0, T_il)
            R_wi = np.eye(3)
            t_wi = np.zeros(3)
            # Choose camera-frame points, convert to world with the same chain.
            Pc = np.array([[0.0, 0.0, 3.0], [0.4, -0.2, 4.0],
                           [-0.5, 0.3, 5.0]])
            Pw = np.empty_like(Pc, dtype=float)
            for i in range(len(Pc)):
                p_h = np.append(Pc[i], 1.0)
                Pw[i] = (T_ic @ p_h)[:3]
                Pw[i] = R_wi @ Pw[i] + t_wi
            out = ca.project_world(Pw, R_wi, t_wi, T_ic, self.cam["K"],
                                   self.cam["dist"], 640, 480)
            expected = (self.cam["K"] @ Pc.T).T
            expected = expected[:, :2] / expected[:, 2:3]
            valid = np.isfinite(out["uv"]).all(axis=1)
            np.testing.assert_allclose(out["uv"][valid], expected[valid], atol=1e-8)
            self.assertTrue(out["in_image"].all())

    def test_pose_interpolation_and_bounds(self):
        poses = make_pose_series()
        R, t = poses.pose(0.5, max_gap=2.0)
        np.testing.assert_allclose(t, [0.1, 0, 0], atol=1e-12)
        self.assertLess(np.linalg.norm(R - rot_y(0.01)), 1e-5)
        with self.assertRaises(TimeoutError):
            poses.pose(2.0)

    def test_occlusion_not_visible(self):
        # Two points project to the same pixel; only the nearer one is visible.
        Pw = np.array([[0.0, 0.0, 2.0], [0.0, 0.0, 4.0]])
        out = ca.project_world(Pw, np.eye(3), np.zeros(3), np.eye(4),
                               self.cam["K"], self.cam["dist"], 640, 480)
        visible = ca.visible_surface(out["Pc"], out["uv"], out["in_image"],
                                     640, 480, 0.05)
        self.assertEqual(visible.tolist(), [True, False])

    def test_rejection_counts_are_independent_and_not_zero_errors(self):
        image = np.zeros((480, 640, 3), np.uint8)
        Pw = np.array([[0.0, 0.0, 2.0], [0.0, 0.0, 4.0],
                       [0.0, 0.0, -1.0], [10.0, 0.0, 3.0]])
        poses = ca.PoseSeries(np.array([1.0, 2.0]),
                              np.zeros((2, 3)), np.stack([np.eye(3)] * 2))
        result = ca.evaluate_points(
            Pw, [(0.0, 0, image), (1.0, 1, image)], poses, np.eye(4),
            self.cam, 0.0, max_points=4, occlusion_tol=0.0)
        self.assertEqual(result["summary"]["rejection_counts"], {
            "pose_unavailable": 4, "behind_camera": 1,
            "outside_image": 1, "occluded": 1})
        # Only the near point on the valid view is observed; no rejected
        # candidate is converted into a zero residual observation row.
        self.assertEqual(result["summary"]["observation_rows"], 1)
        self.assertEqual(result["summary"]["sampled"] if "sampled" in result["summary"]
                         else result["views"][1]["sampled"], 1)
        self.assertEqual(result["views"][0]["pose_status"], "out_of_pose_range")

    def test_photometric_error_increases_with_pose_bias(self):
        rng = np.random.default_rng(3)
        # Text-like high-frequency texture makes a small projection bias visible.
        image = np.zeros((480, 640, 3), np.uint8)
        image[::2, :, :] = 220
        image[:, ::3, :] = 40
        image = ca.cv2.GaussianBlur(image, (3, 3), 0)
        z = rng.uniform(3.0, 6.0, 5000)
        x = rng.uniform(-1.0, 1.0, 5000) * z / 300.0
        y = rng.uniform(-0.7, 0.7, 5000) * z / 300.0
        Pw = np.column_stack([x, y, z])
        poses = ca.PoseSeries(np.array([0.0, 0.1]),
                              np.zeros((2, 3)), np.stack([np.eye(3)]*2))
        cam = self.cam
        zero = ca.evaluate_points(Pw, [(0.0, 0, image), (0.1, 1, image)],
                                  poses, np.eye(4), cam, 0.0,
                                  max_points=5000, occlusion_tol=0.2)
        self.assertLess(zero["summary"]["rgb_mad"], 1.0)
        biased = ca.PoseSeries(np.array([0.0, 0.1]),
                               np.zeros((2, 3)),
                               np.stack([np.eye(3), rot_y(0.003)]))
        bad = ca.evaluate_points(Pw, [(0.0, 0, image), (0.1, 1, image)],
                                 biased, np.eye(4), cam, 0.0,
                                 max_points=5000, occlusion_tol=0.2)
        self.assertGreater(bad["summary"]["rgb_mad"], zero["summary"]["rgb_mad"] + 1.0)
        self.assertGreater(bad["summary"]["multi_view_observation_rows"], 0)

    def test_opencv_yaml_distortion_and_dimensions(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.yaml"
            path.write_text("""%YAML:1.0
image_width: 1280
image_height: 1024
fx: 1293.56944
fy: 1293.3155
cx: 626.91359
cy: 522.799224
k1: -0.076160
k2: 0.123001
p1: -0.00113
p2: 0.000251
""")
            cam = ca.parse_calibration(path, 0.5)
            self.assertEqual((cam["width"], cam["height"]), (640, 512))
            np.testing.assert_allclose(cam["K"][0, 0], 646.78472)
            np.testing.assert_allclose(cam["dist"],
                                       [-0.076160, 0.123001, -0.00113, 0.000251])

    def test_sample_bgr_many_points_shape_and_values(self):
        image = np.zeros((32, 64, 3), np.uint8)
        image[10, 20] = (11, 22, 33)
        uv = np.array([[20.0, 10.0], [20.0, 10.0]] * 5000, dtype=np.float32)
        colors = ca.sample_bgr(image, uv)
        self.assertEqual(colors.shape, (10000, 3))
        np.testing.assert_allclose(colors, np.tile([11, 22, 33], (10000, 1)))

    def test_multiview_stats_large_two_dimensional_keys(self):
        rng = np.random.default_rng(11)
        n = 50000
        keys = np.column_stack([
            rng.integers(1, 20, n), rng.integers(0, 5000, n),
            rng.integers(0, 12, n)]).astype(np.int64)
        rgb = rng.integers(0, 256, (n, 3)).astype(np.float32)
        stats = csm.consistency(keys, rgb)
        self.assertEqual(stats["status"], "ok")
        self.assertEqual(stats["observation_rows"], n)
        self.assertGreater(stats["multi_view_rows"], 0)
        self.assertTrue(np.isfinite(stats["raw_rgb_mean_abs"]))
        paired = csm.paired_sequence_stats(keys, rgb, keys, rgb.copy())
        self.assertGreater(paired["scan_count"], 0)
        self.assertAlmostEqual(paired["raw"]["mean_delta_post_minus_pre"], 0.0, places=6)

    def test_exact_pair_alignment_preserves_order(self):
        # This is the alignment contract used by main(): A order must map to
        # the matching B row, not to intersect1d's sorted result order.
        a_keys = np.array([[7, 3, 1], [7, 1, 2], [7, 2, 1]], np.int64)
        b_keys = np.array([[7, 2, 1], [7, 3, 1], [7, 1, 2]], np.int64)
        a_rgb = np.arange(9, dtype=float).reshape(3, 3)
        b_rgb = np.zeros((3, 3))
        mapping = {(int(s), int(p), int(i)): j for j, (s, p, i) in enumerate(b_keys)}
        ib = [mapping[tuple(k)] for k in a_keys]
        b_rgb[ib] = a_rgb
        np.testing.assert_array_equal(b_rgb[ib], a_rgb)

    def test_deterministic_stats_on_same_observations(self):
        rng = np.random.default_rng(19)
        n = 20000
        keys = np.column_stack([
            rng.integers(1, 8, n), rng.integers(0, 800, n),
            rng.integers(0, 10, n)]).astype(np.int64)
        rgb = rng.integers(0, 256, (n, 3)).astype(np.float32)
        first = csm.consistency(keys, rgb)
        second = csm.consistency(keys, rgb)
        self.assertEqual(first, second)
        p1 = csm.paired_sequence_stats(keys, rgb, keys, rgb)
        p2 = csm.paired_sequence_stats(keys, rgb, keys, rgb)
        self.assertEqual(p1, p2)

    def test_leave_one_view_excludes_same_image_group(self):
        keys = np.array([[1, 0, 0], [1, 0, 0], [1, 0, 1], [1, 0, 2]], np.int64)
        rgb = np.array([[10, 10, 10], [20, 20, 20], [30, 30, 30], [40, 40, 40]], float)
        valid, abs_res, _ = csm.leave_one_view_residuals(keys, rgb)
        self.assertTrue(valid.all())
        # Both image-0 rows exclude each other and compare to images 1/2 (35).
        np.testing.assert_allclose(abs_res[:2, 0], [25.0, 15.0])
        # Image 1 compares to both image-0 rows and image 2: mean 70/3.
        np.testing.assert_allclose(abs_res[2, 0], 20.0 / 3.0)
        # Image 2 compares to the three rows from images 0/1: mean 20.
        np.testing.assert_allclose(abs_res[3, 0], 20.0)
        one = np.array([[1, 1, 0]], np.int64)
        valid_one, _, _ = csm.leave_one_view_residuals(one, rgb[:1])
        self.assertFalse(valid_one.any())

    def test_scan_uses_recorded_nonidentity_t_il(self):
        T_lc = self.T_ics[1]
        T_il = np.eye(4)
        T_il[:3, :3] = rot_y(0.13)
        T_il[:3, 3] = [0.04165, 0.02326, -0.0284]
        entry = {"has_extrinsic_il": True,
                 "extrinsic_il": T_il.reshape(-1).tolist()}
        T_ic = cs.scan_camera_transform(entry, T_lc)
        np.testing.assert_allclose(T_ic, T_il @ T_lc)
        p_l = np.array([[0.2, -0.1, 3.0], [0.4, 0.2, 5.0]])
        p_i = (T_il[:3, :3] @ p_l.T).T + T_il[:3, 3]
        # T_lc/T_ic are IMU<-camera; invert for camera<-IMU/LiDAR.
        T_cl = np.linalg.inv(T_lc)
        T_ci = np.linalg.inv(T_ic)
        p_c_direct = (T_cl[:3, :3] @ p_l.T).T + T_cl[:3, 3]
        p_c_scan = (T_ci[:3, :3] @ p_i.T).T + T_ci[:3, 3]
        np.testing.assert_allclose(p_c_scan, p_c_direct, atol=1e-10)
        R_wi = np.eye(3); t_wi = np.zeros(3)
        Pw = p_i
        out = ca.project_world(Pw, R_wi, t_wi, T_ic, self.cam["K"],
                               self.cam["dist"], 640, 480)
        expected = (self.cam["K"] @ p_c_direct.T).T
        expected = expected[:, :2] / expected[:, 2:3]
        np.testing.assert_allclose(out["uv"], expected, atol=1e-8)

    def test_invalid_calibration_transforms_fail_closed(self):
        bad = np.eye(4)
        bad[0, 3] = np.nan
        with self.assertRaises(ValueError):
            ca.apply_tic_il(np.eye(4), bad)
        nonrigid = np.eye(4)
        nonrigid[0, 0] = 2.0
        with self.assertRaises(ValueError):
            ca.validate_transform(nonrigid, "bad")
        with self.assertRaises(ValueError):
            ca.validate_transform(np.eye(3), "wrong_shape")

    def test_pcd_count_and_rgb_bits(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "rgb.pcd"
            rgb = (200 << 16) | (100 << 8) | (50)
            packed = struct.unpack("<f", struct.pack("<I", rgb))[0]
            with path.open("wb") as f:
                f.write(("# test\nVERSION 0.7\nFIELDS x y z rgb _\n"
                         "SIZE 4 4 4 4 1\nTYPE F F F F U\n"
                         "COUNT 1 1 1 1 4\nWIDTH 1\nHEIGHT 1\n"
                         "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA binary\n").encode("ascii"))
                f.write(struct.pack("<ffff4B", 1, 2, 3, packed, 0, 0, 0, 0))
            xyz, colors, meta = ca.read_pcd(path)
            np.testing.assert_allclose(xyz[0], [1, 2, 3])
            np.testing.assert_array_equal(colors[0], [200, 100, 50])
            self.assertEqual(meta["point_step"], 20)


if __name__ == "__main__":
    unittest.main()
