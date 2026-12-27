import numpy as np

from f35_surface_uv.uv_metrics import analyze_uv


def test_identical_plane_uv_has_unit_edges_and_one_island():
    payload = {
        "vertices": [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
        "faces": [[0, 1, 2]],
        "loop_vertex_indices": [0, 1, 2],
        "uv_per_loop": [[0, 0], [1, 0], [0, 1]],
        "face_loop_indices": [[0, 1, 2]],
    }
    result = analyze_uv(payload)
    assert result["uv_islands_estimate"] == 1
    assert result["flipped_uv_faces"] == 0
    assert result["zero_uv_area_faces"] == 0
    assert abs(result["area_3d_m2"] - 0.5) < 1e-12
    assert abs(result["area_uv_normalized"] - 0.5) < 1e-12
    assert result["relative_edge_stretch"]["min"] > 0.999
    assert result["relative_edge_stretch"]["max"] < 1.001
