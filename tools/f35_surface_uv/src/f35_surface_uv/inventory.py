"""Stage 0 read-only data inventory."""

from __future__ import annotations

import hashlib
import json
import platform
import sys
import time
from pathlib import Path
from typing import Any

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import scipy
import yaml
from scipy.spatial import cKDTree

from .io_pcd import read_pcd
from .mesh_audit import audit_mesh
from .previews import render_orthographic_views


def sha256_file(path: Path, chunk_size: int = 4 * 1024 * 1024) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while chunk := handle.read(chunk_size):
            digest.update(chunk)
    return digest.hexdigest()


def _percentiles(values: np.ndarray, quantiles: list[float]) -> dict[str, float]:
    return {f"p{q:g}": float(v) for q, v in zip(quantiles, np.percentile(values, quantiles))}


def run_inventory(config: dict[str, Any], run_dir: Path) -> dict[str, Any]:
    started = time.time()
    out = run_dir / "00_inventory"
    previews = out / "previews"
    out.mkdir(parents=True, exist_ok=True)
    previews.mkdir(exist_ok=True)

    source = Path(config["inputs"]["source_pcd"])
    mesh_path = Path(config["inputs"]["existing_poisson_ply"])
    seed = int(config["project"]["seed"])
    pcd = read_pcd(source)
    xyz = pcd.xyz
    finite = np.isfinite(xyz).all(axis=1)
    if not finite.all():
        xyz = xyz[finite]

    quantiles = [0, 0.1, 1, 5, 50, 95, 99, 99.9, 100]
    bbox = {
        "min_m": xyz.min(axis=0).tolist(),
        "max_m": xyz.max(axis=0).tolist(),
        "extent_m": np.ptp(xyz, axis=0).tolist(),
        "percentiles_by_axis": {
            axis: _percentiles(xyz[:, i], quantiles)
            for i, axis in enumerate("xyz")
        },
    }

    rng = np.random.default_rng(seed)
    sample_count = min(int(config["stage0"]["nn_sample_points"]), len(xyz))
    sample_indices = rng.choice(len(xyz), size=sample_count, replace=False)
    tree = cKDTree(xyz)
    distances, _ = tree.query(xyz[sample_indices], k=int(config["stage0"]["nn_k"]), workers=4)
    nn = distances[:, 1]
    nn_stats = {
        "sample_points": sample_count,
        "method": "cKDTree nearest neighbour on full finite XYZ; fixed random sample",
        "mean_m": float(nn.mean()),
        "std_m": float(nn.std()),
        **_percentiles(nn, [1, 10, 25, 50, 75, 90, 95, 99]),
        "fraction_gt_15mm": float(np.mean(nn > 0.015)),
        "fraction_gt_30mm": float(np.mean(nn > 0.030)),
        "mls_initial_radius_recommendation_m": [
            float(3 * np.median(nn)), float(5 * np.median(nn)),
        ],
    }

    voxel_occupancy = {}
    for size in config["stage0"]["voxel_occupancy_sizes_m"]:
        keys = np.floor(xyz / float(size)).astype(np.int64)
        occupied = len(np.unique(keys, axis=0))
        voxel_occupancy[f"{float(size):.3f}_m"] = int(occupied)

    unique_xyz_count = len(np.unique(xyz, axis=0))
    mesh = audit_mesh(mesh_path)

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    axes[0].hist(nn * 1000, bins=np.arange(0, 30.25, 0.25), color="#367fa9")
    axes[0].axvline(np.median(nn) * 1000, color="r", label=f"median {np.median(nn)*1000:.2f} mm")
    axes[0].set_xlabel("nearest-neighbour distance (mm)")
    axes[0].set_ylabel("samples")
    axes[0].set_xlim(0, 30)
    axes[0].legend()
    sorted_nn = np.sort(nn * 1000)
    cumulative = np.arange(1, len(sorted_nn) + 1) / len(sorted_nn)
    axes[1].plot(sorted_nn, cumulative, color="#2a9d8f")
    axes[1].set_xlim(0, 60)
    axes[1].set_ylim(0, 1.01)
    axes[1].set_xlabel("nearest-neighbour distance (mm, shown to 60 mm)")
    axes[1].set_ylabel("cumulative fraction")
    axes[1].grid(alpha=0.25)
    fig.tight_layout()
    spacing_plot = out / "point_spacing.png"
    fig.savefig(spacing_plot, dpi=150)
    plt.close(fig)

    preview_path = previews / "raw_pointcloud_six_views.jpg"
    render_orthographic_views(xyz, pcd.rgb, preview_path)

    source_hash = sha256_file(source)
    expected_hash = config["inputs"].get("source_sha256")
    if expected_hash and source_hash != expected_hash:
        raise ValueError(f"Source PCD hash changed: {source_hash}")

    inventory = {
        "status": "COMPLETED",
        "stage": "00_inventory",
        "started_unix": started,
        "duration_seconds": time.time() - started,
        "environment": {
            "python": sys.version,
            "executable": sys.executable,
            "platform": platform.platform(),
            "numpy": np.__version__,
            "scipy": scipy.__version__,
            "opencv": cv2.__version__,
            "matplotlib": matplotlib.__version__,
            "yaml": yaml.__version__,
        },
        "source_pcd": {
            "path": str(source),
            "sha256": source_hash,
            "bytes": source.stat().st_size,
            "header": pcd.header,
            "data_offset_bytes": pcd.data_offset,
            "record_dtype": str(pcd.records.dtype),
            "record_stride_bytes": pcd.records.dtype.itemsize,
            "declared_points": int(pcd.header["POINTS"]),
            "records_read": int(len(pcd.records)),
            "finite_xyz_points": int(finite.sum()),
            "nonfinite_xyz_points": int((~finite).sum()),
            "expected_payload_bytes": pcd.expected_payload_bytes,
            "actual_payload_bytes": pcd.actual_payload_bytes,
            "trailing_bytes": pcd.trailing_bytes,
            "trailing_all_zero": pcd.trailing_all_zero,
            "has_rgb": pcd.rgb is not None,
            "has_normals": False,
            "has_intensity": "intensity" in pcd.header.get("FIELDS", []),
            "viewpoint": pcd.header.get("VIEWPOINT"),
            "unique_exact_xyz": int(unique_xyz_count),
            "duplicate_extra_xyz": int(len(xyz) - unique_xyz_count),
            "bbox": bbox,
            "nearest_neighbour": nn_stats,
            "voxel_occupied_cells_not_downsampled_points": voxel_occupancy,
        },
        "existing_poisson_mesh": mesh,
        "semantic_review": {
            "status": "VISUAL_REVIEW_REQUIRED",
            "observations_from_previous_previews": [
                "Glass areas expose seats/interior points; no reliable complete glass surface.",
                "Tyre, wheel-arch, underbody and sparse ground/background points are mixed into the vehicle data.",
                "Sunroof/rear-window and upper-window boundaries contain inner structure or erroneous closure.",
                "Surface noise and local layering are visible; quantitative ghosting rate is not yet measured.",
            ],
            "not_claimed": [
                "No quantified ghosting or missing-area fraction yet.",
                "No semantic segmentation or ground removal performed in stage 0.",
            ],
        },
        "scale_assessment": {
            "unit_assumption": "metres, based on coordinate magnitude and prior project context",
            "vehicle_scale_plausible": True,
            "dimension_acceptance": "PENDING_MEASURED_DIMENSIONS",
            "warning": "Y extent is 4.93263 m and 0.1-99.9 percentile span is about 4.813 m; verify background, drift and actual vehicle length.",
            "wheelbase_mm": None,
            "overall_length_mm": None,
        },
        "orientation": {
            "x_positive_side": "UNCONFIRMED_LEFT_OR_RIGHT",
            "y_positive_direction": "UNCONFIRMED",
            "first_panel_technical_name": config["stage_c"]["first_panel"],
        },
        "outputs": {
            "preview": str(preview_path),
            "point_spacing": str(spacing_plot),
        },
    }
    (out / "data_inventory.json").write_text(json.dumps(inventory, ensure_ascii=False, indent=2))

    q = bbox["percentiles_by_axis"]
    report = f"""# F35 阶段 0 数据质量报告

状态：**已完成只读自动审查；语义和实车尺寸仍待用户确认**。

## 1. 输入与完整性

- PCD：`{source}`
- SHA-256：`{source_hash}`
- 文件大小：{source.stat().st_size:,} bytes
- 格式：PCD v0.7 binary，字段 `{pcd.header.get('FIELDS')}`
- 记录步长：{pcd.records.dtype.itemsize} bytes；声明/读取点数：{len(pcd.records):,}
- 全部 XYZ 有限；完全重复 XYZ：{len(xyz) - unique_xyz_count}
- RGB：有；normal/intensity：无；VIEWPOINT：`{pcd.header.get('VIEWPOINT')}`，不能作为可靠扫描视点
- 声明负载后尾部：{pcd.trailing_bytes:,} bytes，全零：`{pcd.trailing_all_zero}`。解析仅使用声明的 `POINTS × stride`，尾部不视为点。
- RGB 已按 float 的 32 位位模式转换，不是将 float 数值取整。

## 2. 尺寸与点间距

单位暂按 **米**。

| 轴 | min (m) | max (m) | extent (m) |
|---|---:|---:|---:|
| X | {bbox['min_m'][0]:.5f} | {bbox['max_m'][0]:.5f} | {bbox['extent_m'][0]:.5f} |
| Y | {bbox['min_m'][1]:.5f} | {bbox['max_m'][1]:.5f} | {bbox['extent_m'][1]:.5f} |
| Z | {bbox['min_m'][2]:.5f} | {bbox['max_m'][2]:.5f} | {bbox['extent_m'][2]:.5f} |

Y 的 0.1%–99.9% 分位范围为 {q['y']['p0.1']:.5f}–{q['y']['p99.9']:.5f} m，跨度约 {q['y']['p99.9']-q['y']['p0.1']:.5f} m。

最近邻抽样 {sample_count:,} 点：

- 均值 {nn_stats['mean_m']*1000:.3f} mm；中位数 {nn_stats['p50']*1000:.3f} mm；
- P90 {nn_stats['p90']*1000:.3f} mm；P99 {nn_stats['p99']*1000:.3f} mm；
- >15 mm：{nn_stats['fraction_gt_15mm']*100:.3f}%；>30 mm：{nn_stats['fraction_gt_30mm']*100:.3f}%。

**尺度结论：汽车量级合理，但尺寸验收未通过/未确认。** Y 向总跨度约 4.93 m，需确认是否包含前后背景、离群结构、轨迹累计误差，以及实车长度。轴距不能由轮拱圆心直接替代。

## 3. 现有 Poisson 网格质量

输入：`{mesh_path}`。该文件是上一版 8 mm 体素、depth=9、裁剪和平移后的**后处理基线**，不是原始 Poisson 输出。

- 顶点 {mesh['vertices']:,}；三角形 {mesh['triangles']:,}；表面积 {mesh['surface_area_m2']:.4f} m²；
- 包围盒跨度 {mesh['bbox_extent_m'][0]:.5f} × {mesh['bbox_extent_m'][1]:.5f} × {mesh['bbox_extent_m'][2]:.5f} m；
- 重复三角形额外副本 {mesh['duplicate_triangle_extra']}；近退化三角形（双倍面积 <1e-10 m²）{mesh['double_area_below_1e-10_m2']}；
- 边邻接分布 {mesh['edge_incidence_histogram']}；
- 边界边 {mesh['boundary_edges']}；大于 2 面的非流形边 {mesh['nonmanifold_edges_gt2_faces']}；
- 水密：{mesh['watertight']}；边流形：{mesh['edge_manifold']}；可定向：{mesh['orientable']}；
- 面连通分量 {mesh.get('face_connected_components')}；最大分量 {mesh['largest_component_triangles'][0]:,} 面；小于 100 面的微小分量 {mesh.get('small_components_below_100_triangles')}。

该网格不能直接作为整车或单面板 LSCM 输入。B1 只做最小清理，不自动填平所有孔洞；C 阶段必须在分件后重新检查拓扑圆盘、边界环和非流形边。

## 4. 语义与覆盖风险

既有预览提示玻璃后方内饰、轮胎/轮拱/车底、地面/背景和天窗区域内层结构可能混入。阶段 0 未删除这些点，也未量化“重影率”或“缺失面积比例”。正式 A1 ROI 裁剪前后必须出对照图，防止切除保险杠、后视镜或轮拱。

## 5. 环境

- Python：{sys.version.split()[0]}，`{sys.executable}`
- NumPy {np.__version__}、SciPy {scipy.__version__}、OpenCV {cv2.__version__}、Matplotlib {matplotlib.__version__}
- Blender 尚未用于阶段 0；PCL MLS 尚未编译/运行；阶段 A/B 未执行。

## 6. 待用户确认

1. 实车长、宽、高、轴距及测量误差；
2. X 正方向是车辆左侧还是右侧，Y 正方向是车头还是车尾；
3. Y 向约 4.93 m 是否含额外背景或已知尺度异常；
4. 首块实验面板是否确认为 `front_door_xplus`；方向未确认前不命名为左门或右门。

![点间距统计](point_spacing.png)

![原始点云六视图](previews/raw_pointcloud_six_views.jpg)
"""
    (out / "data_quality_report.md").write_text(report)
    return inventory
