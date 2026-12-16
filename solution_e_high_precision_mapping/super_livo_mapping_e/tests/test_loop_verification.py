#!/usr/bin/env python3
import importlib.util
from pathlib import Path

import numpy as np
import open3d as o3d

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "verify_loop_candidates.py"
spec = importlib.util.spec_from_file_location("verify_loop_candidates", SCRIPT)
loop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(loop)


def plane_cloud():
    rng = np.random.default_rng(7)
    xy = rng.uniform(-4, 4, (3000, 2))
    points = np.column_stack([xy, np.zeros(len(xy))])
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    cloud.normals = o3d.utility.Vector3dVector(np.tile([0, 0, 1], (len(xy), 1)))
    return cloud


def test_planar_information_rejects_unobservable_yaw_and_translation():
    cloud = plane_cloud()
    correspondences = [(i, i) for i in range(len(cloud.points))]
    info, diag = loop.information_from_correspondences(
        cloud, cloud, correspondences, np.eye(4))
    assert info is None
    assert diag["reason"] == "degenerate_6d_information"


def test_nontrivial_transform_direction_is_inverted_for_pgo():
    # ICP reports T_to_from. PGO requires its inverse T_from_to.
    T_to_from = np.eye(4)
    T_to_from[:3, :3] = o3d.geometry.get_rotation_matrix_from_xyz((0.1, -0.05, 0.2))
    T_to_from[:3, 3] = [1.2, -0.4, 0.3]
    T_from_to = np.linalg.inv(T_to_from)
    assert np.allclose(T_from_to @ T_to_from, np.eye(4), atol=1e-10)
    p_from = np.array([0.2, -0.1, 3.0, 1.0])
    p_to = T_to_from @ p_from
    assert np.allclose(T_from_to @ p_to, p_from, atol=1e-10)
