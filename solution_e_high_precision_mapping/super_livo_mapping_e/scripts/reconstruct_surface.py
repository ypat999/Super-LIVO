#!/usr/bin/env python3
"""Optional derived surface reconstruction from an E source-preserving PCD.

Voxel downsampling and normal estimation here apply ONLY to the computational
surface reconstruction. The input PCD is never modified or replaced, and the
surface is not a substitute for the full source/color provenance cloud.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pcd", required=True)
    p.add_argument("--out-dir", required=True)
    p.add_argument("--voxel", type=float, default=0.05,
                   help="surface computation only; 0 disables downsampling")
    p.add_argument("--normal-radius", type=float, default=0.20)
    p.add_argument("--normal-max-nn", type=int, default=30)
    p.add_argument("--poisson-depth", type=int, default=10)
    p.add_argument("--poisson-density-quantile", type=float, default=0.02)
    p.add_argument("--min-surface-points", type=int, default=1000)
    args = p.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    source = o3d.io.read_point_cloud(args.pcd)
    if len(source.points) < args.min_surface_points:
        raise SystemExit(f"too few source points: {len(source.points)}")
    cloud = source
    if args.voxel > 0:
        cloud = cloud.voxel_down_sample(args.voxel)
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
        radius=args.normal_radius, max_nn=args.normal_max_nn))
    cloud.orient_normals_consistent_tangent_plane(30)
    if not cloud.has_normals() or not np.all(np.isfinite(np.asarray(cloud.normals))):
        raise SystemExit("normal estimation failed")
    mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        cloud, depth=args.poisson_depth, n_threads=2)
    densities = np.asarray(densities)
    if densities.size:
        threshold = np.quantile(densities, args.poisson_density_quantile)
        vertices_to_remove = densities < threshold
        mesh.remove_vertices_by_mask(vertices_to_remove)
    mesh.compute_vertex_normals()
    mesh_path = out / "surface_poisson.ply"
    if not o3d.io.write_triangle_mesh(str(mesh_path), mesh, write_vertex_colors=True):
        raise SystemExit("failed writing mesh")
    # Surfels retain the computational cloud's color where available.
    surfels = o3d.geometry.PointCloud(cloud)
    surfels_path = out / "surface_surfels.ply"
    if not o3d.io.write_point_cloud(str(surfels_path), surfels, write_ascii=False):
        raise SystemExit("failed writing surfels")
    report = {
        "schema": "e_derived_surface/v1",
        "source_pcd": str(Path(args.pcd).resolve()),
        "source_points": len(source.points),
        "surface_input_points_after_computational_voxel": len(cloud.points),
        "mesh_vertices": len(mesh.vertices),
        "mesh_triangles": len(mesh.triangles),
        "has_vertex_colors": mesh.has_vertex_colors(),
        "surfel_points": len(surfels.points),
        "parameters": vars(args),
        "source_pcd_modified": False,
        "delivery_pcd_replaced": False,
        "downsampling_scope": "surface reconstruction computation only; never applied to source/color PCD export",
        "quality_status": "DERIVED_GEOMETRY_ONLY_NO_INDEPENDENT_ACCURACY_ACCEPTANCE",
        "mesh": str(mesh_path), "surfels": str(surfels_path),
    }
    (out / "surface_report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
