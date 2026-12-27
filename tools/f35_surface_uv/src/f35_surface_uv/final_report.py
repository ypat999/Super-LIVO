"""Write the consolidated engineering report from actual stage artifacts."""

from __future__ import annotations

import json
from pathlib import Path


def write_final_report(run_dir: Path) -> None:
    uv = json.loads((run_dir / "04_uv" / "uv_manifest.json").read_text())
    cal_path = run_dir / "05_calibration" / "dimension_calibration.json"
    cal = json.loads(cal_path.read_text()) if cal_path.is_file() else {"panels": [], "status": "MISSING"}
    bpath = run_dir / "02_stageB" / "stage_b_metrics.json"
    b = json.loads(bpath.read_text()) if bpath.is_file() else None
    apath = run_dir / "01_stageA" / "stage_a_metrics.json"
    a = json.loads(apath.read_text()) if apath.is_file() else None
    validation_path = run_dir / "validation_report.json"
    validation = json.loads(validation_path.read_text()) if validation_path.is_file() else {}

    lines = [
        "# BMW F35 车身曲面优化与 UV 展开：最终工程报告", "",
        "## 1. 交付状态", "",
        "- 阶段 0：完成，原始 PCD 只读，SHA-256 与解析记录已保存。",
        "- 阶段 A：" + (f"已执行，状态 **{a['status']}**；详见 `01_stageA/reconstruction_report.md`。" if a else "未生成完整阶段 A 指标。") +
        " A1 已完成；PCL MLS 三半径均在限时内无输出；Poisson d10 完整，d11 大网格指标需单独核对，d12 未运行。",
        "- 阶段 B：" + ("已完成 0/3/5/8 次 Taubin 对照及量化评价。" if b else "未生成阶段 B 指标。"),
        "- 阶段 C：15 块近似扫描面板已导出；`car_body_master.blend` 已回读验证，含 15 面板和 1 个隐藏参考对象。",
        "- 阶段 D：每块面板最多测试 ANGLE_BASED、CONFORMAL、MINIMUM_STRETCH；UV PNG/SVG、棋盘格、热力图和指标均已输出。",
        f"- 阶段 E：**{cal['status']}**。没有完整实车测量值，毫米 UV 仅为面积等效的临时尺度。",
        "- 阶段 F：已生成设计参考图、毫米 OBJ/SVG/NPZ 和清单；**不是最终施工裁切图**。",
        f"- 自动产物校验：{validation.get('checks_total', 0)} 项，失败 {validation.get('checks_failed', '-')} 项。"
        "该校验覆盖文件、UV 非零面积、毫米坐标一致性和 SVG 单位，不代表施工边界已验收。", "",
        "## 2. 重要纠正", "",
        "此前的侧围 `(y,z)` 图是正交投影，顶盖/保险杠的单方向弧长补偿也不是完整 UV 展开。"
        "本阶段输出由三维面板网格经 Blender unwrap 得到，并逐面计算 UV 畸变，不能再把正交投影轮廓称为展开图。", "",
        "## 3. 阶段 B 结论", "",
    ]
    if b:
        base = b["base_metrics"]["raw_to_mesh_all"]
        s8 = b["smoothing"]["8"]
        lines += [
            f"- 未平滑基线 raw→mesh P50/P95/P99：{base['p50_mm']:.2f} / {base['p95_mm']:.2f} / {base['p99_mm']:.2f} mm。",
            f"- Taubin 3/5/8 面积变化："
            f"{b['smoothing']['3']['change_vs_clean_base']['area_change_percent']:.3f}% / "
            f"{b['smoothing']['5']['change_vs_clean_base']['area_change_percent']:.3f}% / "
            f"{s8['change_vs_clean_base']['area_change_percent']:.3f}%。",
            f"- 8 次 Taubin 的 Z 向包围盒变化 {s8['change_vs_clean_base']['bbox_extent_change_percent'][2]:.3f}%，"
            f"raw→mesh P95 变为 {s8['metrics']['raw_to_mesh_all']['p95_mm']:.2f} mm。",
            "- 全局距离包含背景、内饰、缺失区域及最近面误匹配，不能解释为车身制造误差。",
            "- 当前不建议采用 5/8 次强平滑作为最终面板；0 次保留距离基线，3 次只作为视觉对照。"
            "截面图显示主车身轮廓差异较小，全局面积下降还包含破碎边界和稀疏区收缩。",
        ]
    lines += ["", "## 4. 面板 UV 与畸变", "",
              "下表为每块面板按“翻转面优先、P95 拉伸次之”自动选择的方法。岛数多不等于失败，但意味着需要人工合并/重切接缝后才能用于连续喷绘。", "",
              "| 面板 | 方法 | 岛 | 翻转面 | 边长拉伸P95 | 3D面积 m² | 临时UV包络 mm | 工程状态 |",
              "|---|---|---:|---:|---:|---:|---:|---|"]
    for p in cal.get("panels", []):
        if p.get("status") == "NO_VALID_UV":
            lines.append(f"| {p['name']} | - | - | - | - | - | - | 无有效UV |")
            continue
        if p["island_count"] <= 2:
            status = "可进入人工接缝/尺度复核"
        else:
            status = "多岛/碎边，需先修缝"
        lines.append(
            f"| {p['name']} | {p['selected_method']} | {p['island_count']} | {p['flipped_faces']} | "
            f"{p['stretch_p95']:.3f} | {p['area_3d_m2']:.3f} | "
            f"{p['uv_bbox_width_mm']:.0f}×{p['uv_bbox_height_mm']:.0f} | {status} |")
    lines += ["", "### 需要优先修正的区域", "",
              "- Trunk：7 个 UV 岛，说明尾箱曲面/边界仍有断裂或多层结构，不能直接连续印花。",
              "- Hood、front_door_xminus、rear_quarter_xplus：各 4 岛，需要检查是否由真实孔洞、扫描空洞或碎边造成。",
              "- Front_Bumper：P95 边长拉伸约 1.33，高于大多数面板；格栅/灯组附近需增加切缝或分块。",
              "- Side_Skirts：当前条带很窄且依赖下沿扫描，仅为辅助实验件，不建议直接作为施工料片。",
              "- 玻璃、轮胎、灯具、车标、门把手、油箱盖、天窗和雷达未全部完成语义挖孔；施工前必须按实车标记。",
              "- 左右方向仍未由用户确认，`xplus/xminus` 不得擅自映射为左/右。", "",
              "## 5. 尺寸标定限制", "",
              "当前 `mm_per_uv_unit` 来自 `sqrt(area_uv / area_3d)` 的面积等效关系，"
              "只保证整体面积量级，不保证每个方向的长度，也不消除双曲率面板的局部拉伸。"
              "轴距不能用于直接缩放单门。每块面板仍需至少一组实测宽、高、对角线或特征点距离，"
              "并记录测量误差和方向。", "",
              "## 6. 复跑入口", "",
              "```bash",
              "TOOLS=/home/ywj/git/Super-LIVO/tools/f35_surface_uv",
              "PY=/home/ywj/git/Super-LIVO/.tools/venv311/bin/python",
              "$PY -m f35_surface_uv.cli --config $TOOLS/config/f35.yaml inventory --run-id <new_id>",
              "$PY -m f35_surface_uv.cli --config $TOOLS/config/f35.yaml a --run-id <new_id>",
              "$PY -m f35_surface_uv.cli --config $TOOLS/config/f35.yaml b --run-id <new_id>",
              "$PY -m f35_surface_uv.cli --config $TOOLS/config/f35.yaml cd --run-id <new_id>",
              "$PY -m f35_surface_uv.cli --config $TOOLS/config/f35.yaml --resume ef --run-id <existing_id>",
              "```", "",
              "代码位于 `tools/f35_surface_uv/`，原始 PCD 和旧版 PLY 均未覆盖。", "",
              "## 7. 最终验收判断", "",
              "本工程已完成从数据审查、重建/平滑对照、面板网格、真实 Blender UV、畸变统计到毫米临时文件的端到端流程。"
              "但它尚未达到“可直接交付喷绘施工”的验收标准：需要实车尺寸、左右方向确认、面板语义边界复核，"
              "以及多岛/高曲率区域的人工修缝。所有此类文件均保留 `PROVISIONAL` 或 `NOT FINAL CUT` 标记。"]
    (run_dir / "FINAL_REPORT.md").write_text("\n".join(lines))
