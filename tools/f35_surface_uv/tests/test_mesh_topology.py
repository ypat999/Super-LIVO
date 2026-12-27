import numpy as np
import open3d as o3d

from f35_surface_uv.mesh_audit import audit_mesh


def test_single_triangle_topology(tmp_path):
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector([[0, 0, 0], [1, 0, 0], [0, 1, 0]])
    mesh.triangles = o3d.utility.Vector3iVector([[0, 1, 2]])
    path = tmp_path / "triangle.ply"
    o3d.io.write_triangle_mesh(str(path), mesh)
    result = audit_mesh(path)
    assert result["vertices"] == 3
    assert result["triangles"] == 1
    assert result["boundary_edges"] == 3
    assert result["face_connected_components"] == 1
    assert result["double_area_below_1e-10_m2"] == 0
    np.testing.assert_allclose(result["bbox_extent_m"], [1, 1, 0])
