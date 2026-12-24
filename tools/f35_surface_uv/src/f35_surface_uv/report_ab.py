"""Generate readable stage A/B reports from their metrics JSON."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def _dist(row: dict | None) -> str:
    if not row or "p95_mm" not in row:
        return "-"
    return f"{row['p50_mm']:.2f} / {row['p95_mm']:.2f} / {row['p99_mm']:.2f}"


def write_ab_reports(run_dir: Path) -> None:
    bpath = run_dir / "02_stageB" / "stage_b_metrics.json"
    if bpath.is_file():
        b = json.loads(bpath.read_text())
        lines = [
            "# 阶段 B：现有 Poisson 网格清理与 Taubin 对照", "",
            "输入是上一版 8 mm 体素、depth=9、裁剪并平移后的后处理网格，不是原始 Poisson 输出。", "",
            f"最小清理：{b['before_clean']['triangles']:,} → {b['after_clean']['triangles']:,} 三角形；"
            f"近退化面阈值 {b['degenerate_double_area_threshold_m2']:.1e} m²；"
            f"清理后仍有 {b['after_clean']['nonmanifold_edges_gt2_faces']} 条多面邻接边，未自动填孔。", "",
            "距离列为 P50 / P95 / P99，单位 mm；raw→mesh 是 25 万点抽样到最近三角形的距离。", "",
            "| 迭代 | 面积变化 | X/Y/Z 包围盒变化 | raw→mesh P50/P95/P99 | 前门 P95 | 腰线 P95 | 前轮拱 P95 | 法线夹角P95 |",
            "|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
        for key, r in b["smoothing"].items():
            c = r["change_vs_clean_base"]
            m = r["metrics"]
            ext = " / ".join(f"{v:+.3f}%" for v in c["bbox_extent_change_percent"])
            lines.append(
                f"| {key} | {c['area_change_percent']:+.3f}% | {ext} | {_dist(m['raw_to_mesh_all'])} | "
                f"{m['rois']['front_door_xplus'].get('p95_mm', float('nan')):.2f} | "
                f"{m['rois']['beltline_xplus'].get('p95_mm', float('nan')):.2f} | "
                f"{m['rois']['front_wheel_arch_xplus'].get('p95_mm', float('nan')):.2f} | "
                f"{m['normal_disagreement_deg']['p95']:.2f}° |")
        lines += ["", "## 结论", ""]
        s3 = b["smoothing"]["3"]["change_vs_clean_base"]
        s8 = b["smoothing"]["8"]["change_vs_clean_base"]
        p95_base = b["base_metrics"]["raw_to_mesh_all"]["p95_mm"]
        p95_8 = b["smoothing"]["8"]["metrics"]["raw_to_mesh_all"]["p95_mm"]
        lines += [
            f"- Taubin 3/5/8 的面积变化分别为 "
            f"{b['smoothing']['3']['change_vs_clean_base']['area_change_percent']:.3f}% / "
            f"{b['smoothing']['5']['change_vs_clean_base']['area_change_percent']:.3f}% / "
            f"{s8['area_change_percent']:.3f}%。",
            f"- 8 次后 Z 向尺寸变化 {s8['bbox_extent_change_percent'][2]:.3f}%，"
            f"raw→mesh P95 从 {p95_base:.2f} mm 增至 {p95_8:.2f} mm。",
            "- 在当前参数下，更多次 Taubin 没有降低原始点到网格距离，反而伴随面积/高度收缩。"
            "因此不建议把 5 或 8 次作为最终车身几何；0 次保留为距离基线，3 次仅可作为视觉对照候选。",
            "- 法线夹角指标受原始三角形密度和拓扑影响，只作同网格相对比较，不能单独证明腰线已保留。"
            "最终仍需结合截面图和 C 阶段面板边界检查。",
            "- 全局 P95 约 16 mm 表明现有后处理网格与原始点云存在明显偏差/离群结构，"
            "不能将其解释为 16 mm 的车身制造误差；其中包含背景、内饰、缺失和最近面误匹配。",
        ]
        (run_dir / "02_stageB" / "mesh_smoothing_report.md").write_text("\n".join(lines))

    apath = run_dir / "01_stageA" / "stage_a_metrics.json"
    if apath.is_file():
        a = json.loads(apath.read_text())
        lines = ["# 阶段 A：原始点云重建记录", "", f"状态：**{a['status']}**", "",
                 f"ROI 保留 {a['roi']['kept']:,} / {a['roi']['input_points']:,}；"
                 f"SOR 后 {a['sor']['points']:,}，剔除 {a['sor']['removed']:,}。", "",
                 f"MLS 输入：{a.get('mls_input', {})}", "",
                 "## MLS", "", "| 半径 | 状态 | 点数 | 到原始点 P50/P95/P99 (mm) |", "|---:|---|---:|---:|"]
        for r, v in a["mls"].items():
            if v["status"] == "COMPLETED":
                d = v["mls_to_raw_nearest"]
                lines.append(f"| {r} | COMPLETED | {v['points']:,} | {d['p50_mm']:.2f}/{d['p95_mm']:.2f}/{d['p99_mm']:.2f} |")
            else:
                lines.append(f"| {r} | {v['status']} | - | - |")
        lines += ["", "## Poisson", "", "| 深度 | 状态 | 原始顶点/面 | 1%裁剪后顶点/面 | 面积 m² | 边界边 | 非流形边 | raw→mesh P95 mm |",
                  "|---:|---|---:|---:|---:|---:|---:|---:|"]
        for depth, v in a["poisson"].items():
            if v["status"] in ("COMPLETED", "COMPLETED_RECOVERED"):
                raw = v["raw"]; crop = v["crops"]["0.01"]; met = v["candidate_metrics_crop1pct"]
                status = v["status"]
                lines.append(f"| {depth} | {status} | {raw['vertices']:,}/{raw['triangles']:,} | "
                             f"{crop['vertices']:,}/{crop['triangles']:,} | {crop['area_m2']:.3f} | "
                             f"{crop['boundary_edges']} | {crop['nonmanifold_edges_gt2_faces']} | "
                             f"{met['raw_to_mesh_all']['p95_mm']:.2f} |")
            else:
                lines.append(f"| {depth} | {v['status']} | - | - | - | - | - | - |")
        lines += ["", "## 解释限制", "",
                  "- MLS 的最近原始点距离只衡量偏移，不等于粗糙度下降；还需截面和法线指标。",
                  "- Poisson density 的 1/2/3% 裁剪均独立保存，未自动覆盖原网格。",
                  "- 深度扫描失败或资源不足会保留 FAILED 状态，不视为完成。"]
        (run_dir / "01_stageA" / "reconstruction_report.md").write_text("\n".join(lines))
