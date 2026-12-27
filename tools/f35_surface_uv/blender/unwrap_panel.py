"""Run one panel through Blender unwrap and export geometry/UV JSON.

Usage:
blender --background --python unwrap_panel.py -- \
  --input panel.ply --output-dir /path --method ANGLE_BASED
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import bpy
import numpy as np


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:]
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--method", choices=["ANGLE_BASED", "CONFORMAL", "MINIMUM_STRETCH"], required=True)
    return parser.parse_args(argv)


def main():
    args = parse_args()
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.ply_import(filepath=args.input)
    obj = bpy.context.selected_objects[0]
    obj.name = Path(args.input).stem
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)

    # Apply no object transform: coordinates remain in the original scanned frame.
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.remove_doubles(threshold=1e-6)
    bpy.ops.mesh.select_all(action="SELECT")
    # Mark every topological boundary as a seam. Interior cuts are supplied by
    # panel segmentation; this avoids context-sensitive seams_from_islands.
    bpy.ops.object.mode_set(mode="OBJECT")
    edge_face_counts = np.zeros(len(obj.data.edges), dtype=np.int32)
    loop_edge_indices = np.empty(len(obj.data.loops), dtype=np.int32)
    obj.data.loops.foreach_get("edge_index", loop_edge_indices)
    np.add.at(edge_face_counts, loop_edge_indices, 1)
    for edge, count in zip(obj.data.edges, edge_face_counts):
        if count <= 1:
            edge.use_seam = True
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.uv.unwrap(method=args.method, fill_holes=False, correct_aspect=True,
                      margin=0.002, iterations=10)
    bpy.ops.object.mode_set(mode="OBJECT")

    mesh = obj.data
    uv_layer = mesh.uv_layers.active
    loops = np.empty(len(mesh.loops), dtype=np.int32)
    mesh.loops.foreach_get("vertex_index", loops)
    uvs = np.empty(len(mesh.loops) * 2, dtype=np.float32)
    uv_layer.data.foreach_get("uv", uvs)
    uvs = uvs.reshape(-1, 2)
    vertices = np.empty(len(mesh.vertices) * 3, dtype=np.float64)
    mesh.vertices.foreach_get("co", vertices)
    vertices = vertices.reshape(-1, 3)
    polygons = []
    loop_uv_indices = []
    for poly in mesh.polygons:
        polygons.append(list(poly.vertices))
        loop_uv_indices.append(list(poly.loop_indices))

    # OBJ with per-loop vt indices preserves all UV seams.
    obj_path = out / "panel_uv.obj"
    with obj_path.open("w") as f:
        f.write("# F35 panel, original coordinates in metres, UV normalized\n")
        for v in vertices:
            f.write(f"v {v[0]:.9f} {v[1]:.9f} {v[2]:.9f}\n")
        for uv in uvs:
            f.write(f"vt {uv[0]:.9f} {uv[1]:.9f}\n")
        f.write("usemtl panel_material\ns off\n")
        for face, loop_ids in zip(polygons, loop_uv_indices):
            terms = []
            for vi, li in zip(face, loop_ids):
                terms.append(f"{vi+1}/{li+1}")
            f.write("f " + " ".join(terms) + "\n")

    payload = {
        "method": args.method,
        "blender_version": bpy.app.version_string,
        "object_matrix_world": [list(row) for row in obj.matrix_world],
        "vertices": vertices.tolist(),
        "faces": polygons,
        "loop_vertex_indices": loops.tolist(),
        "uv_per_loop": uvs.tolist(),
        "face_loop_indices": loop_uv_indices,
    }
    (out / "blender_geometry_uv.json").write_text(json.dumps(payload))

    # UV layout PNG (Blender native), with explicit grid/opacity where supported.
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    try:
        bpy.ops.uv.export_layout(
            filepath=str(out / "uv_layout.png"), export_all=True,
            mode="PNG", size=(2048, 2048), opacity=0.35, check_existing=False)
        layout_status = "EXPORTED"
    except Exception as exc:
        layout_status = f"OPTIONAL_GPU_EXPORT_UNAVAILABLE: {type(exc).__name__}"
    bpy.ops.object.mode_set(mode="OBJECT")
    (out / "blender_result.json").write_text(json.dumps({
        "status": "COMPLETED", "uv_layout": layout_status,
        "vertices": len(mesh.vertices), "polygons": len(mesh.polygons),
        "uv_loops": len(uvs),
    }, indent=2))
    print("UNWRAP_OK", obj.name, len(mesh.vertices), len(mesh.polygons), layout_status)


if __name__ == "__main__":
    main()
