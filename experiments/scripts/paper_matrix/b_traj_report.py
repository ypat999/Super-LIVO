#!/usr/bin/env python3
"""汇总 run_b_isolated.sh 的 B/LIO 轨迹、运行元信息与点云规模。

用法：
  python3 b_traj_report.py <run_dir> [<run_dir2> ...] [--json out.json]

口径：
  - 相邻帧 dt <= 0.001 s 的步长跳过；dt > 0.5 s 的步长计入路径和步长统计，
    但不参与速度统计。
  - B/LIO 在共同时间范围内对位置做线性插值；不比较姿态。
  - 多 run 均以各自首帧为相对时间零点，同时给出共同最短时长的 80% 与完整
    共同范围两种窗口。只比较重复运行的一致性，不计算无真值 ATE。
"""

import argparse
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np


TRAJ_FILES = (("b_odom", "B"), ("lio_odom", "LIO"))
ANSI_RE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def _num(value, digits=6):
    """转换为有限的 JSON 数字；缺失或非有限值写 null。"""
    if value is None:
        return None
    value = float(value)
    if not math.isfinite(value):
        return None
    return round(value, digits)


def _xyz(values):
    if values is None:
        return None
    return [_num(v) for v in values]


def _empty_traj_report():
    return {
        "valid": False,
        "reason": None,
        "rows": 0,
        "malformed_rows": 0,
        "nonfinite": False,
        "timestamps_increasing": None,
        "duration_s": None,
        "path_m": None,
        "start_end_m": None,
        "end_xyz": None,
        "z_range": None,
        "max_step_m": None,
        "p95_step_m": None,
        "max_speed_mps": None,
        "step_samples": 0,
        "speed_samples": 0,
        "skipped_small_dt_steps": 0,
        "speed_excluded_gap_steps": 0,
    }


def parse_tum_text(text):
    """解析 TUM 文本，返回 (报告, 内部数组)。内部数组不进入 JSON。"""
    report = _empty_traj_report()
    values = []
    malformed = 0

    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        report["rows"] += 1
        fields = line.split()
        if len(fields) != 8:
            malformed += 1
            continue
        try:
            values.append([float(item) for item in fields])
        except ValueError:
            malformed += 1

    report["malformed_rows"] = malformed
    if report["rows"] == 0:
        report["reason"] = "空 TUM（无数据行，可能只有表头）"
        return report, None
    if not values:
        report["reason"] = "全部 %d 行格式错误（应为 8 列数值）" % malformed
        return report, None

    data = np.asarray(values, dtype=float)
    t = data[:, 0]
    p = data[:, 1:4]
    q = data[:, 4:8]

    all_finite = bool(np.isfinite(data).all())
    increasing = bool(t.size < 2 or np.all(np.diff(t) > 0.0))
    report["nonfinite"] = not all_finite
    report["timestamps_increasing"] = increasing

    reasons = []
    if malformed:
        reasons.append("%d 行格式错误（应为 8 列数值）" % malformed)
    if not all_finite:
        reasons.append("存在非有限 timestamp/xyz/四元数")
    if not increasing:
        reasons.append("时间戳未严格递增（重复或倒退）")
    if reasons:
        report["reason"] = "；".join(reasons)
        return report, None

    dt = np.diff(t)
    steps = np.linalg.norm(np.diff(p, axis=0), axis=1)
    keep = dt > 0.001
    kept_steps = steps[keep]
    speed_mask = keep & (dt <= 0.5)
    speeds = steps[speed_mask] / dt[speed_mask]

    path_m = float(kept_steps.sum())
    duration_s = float(t[-1] - t[0])
    start_end_m = float(np.linalg.norm(p[-1] - p[0]))

    report.update({
        "valid": True,
        "duration_s": _num(duration_s),
        "path_m": _num(path_m),
        "start_end_m": _num(start_end_m),
        "end_xyz": _xyz(p[-1]),
        "z_range": [_num(p[:, 2].min()), _num(p[:, 2].max())],
        "max_step_m": _num(kept_steps.max()) if kept_steps.size else None,
        "p95_step_m": (_num(np.percentile(kept_steps, 95.0))
                       if kept_steps.size else None),
        "max_speed_mps": _num(speeds.max()) if speeds.size else None,
        "step_samples": int(kept_steps.size),
        "speed_samples": int(speeds.size),
        "skipped_small_dt_steps": int((~keep).sum()),
        "speed_excluded_gap_steps": int((keep & (dt > 0.5)).sum()),
    })
    internal = {"t": t, "p": p, "q": q, "path_m": path_m}
    return report, internal


def read_tum(path):
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except FileNotFoundError:
        report = _empty_traj_report()
        report["reason"] = "文件不存在：%s" % path
        return report, None
    except OSError as exc:
        report = _empty_traj_report()
        report["reason"] = "读取失败：%s" % exc
        return report, None
    return parse_tum_text(text)


def _interp_positions(t, p, query_t):
    return np.column_stack([
        np.interp(query_t, t, p[:, axis]) for axis in range(3)
    ])


def compare_b_lio(b_data, lio_data, b_report, lio_report):
    result = {
        "valid": False,
        "reason": None,
        "common_start_s": None,
        "common_end_s": None,
        "samples": 0,
        "mean_m": None,
        "p90_m": None,
        "max_m": None,
        "end_diff_m": None,
        "final_end_diff_m": None,
        "path_ratio": None,
        "rotation_compared": False,
    }

    if b_data is not None and lio_data is not None:
        lio_path = lio_data["path_m"]
        if lio_path > 0.0:
            result["path_ratio"] = _num(b_data["path_m"] / lio_path)

    if b_data is None or lio_data is None:
        result["reason"] = "B/LIO 至少一条轨迹无效，无法进行共同时间比较"
        return result

    bt, bp = b_data["t"], b_data["p"]
    lt, lp = lio_data["t"], lio_data["p"]
    lo = max(float(bt[0]), float(lt[0]))
    hi = min(float(bt[-1]), float(lt[-1]))
    if hi < lo:
        result["reason"] = "共同时间范围为空（B=[%.6f, %.6f], LIO=[%.6f, %.6f]）" % (
            bt[0], bt[-1], lt[0], lt[-1])
        result["final_end_diff_m"] = _num(np.linalg.norm(bp[-1] - lp[-1]))
        return result

    query_parts = [np.asarray([lo, hi], dtype=float)]
    query_parts.append(bt[(bt >= lo) & (bt <= hi)])
    query_parts.append(lt[(lt >= lo) & (lt <= hi)])
    query_t = np.unique(np.concatenate(query_parts))

    b_at = _interp_positions(bt, bp, query_t)
    lio_at = _interp_positions(lt, lp, query_t)
    diffs = np.linalg.norm(b_at - lio_at, axis=1)

    result.update({
        "valid": True,
        "common_start_s": _num(lo),
        "common_end_s": _num(hi),
        "samples": int(query_t.size),
        "mean_m": _num(diffs.mean()),
        "p90_m": _num(np.percentile(diffs, 90.0)),
        "max_m": _num(diffs.max()),
        "end_diff_m": _num(diffs[-1]),
        "final_end_diff_m": _num(np.linalg.norm(bp[-1] - lp[-1])),
    })
    return result


def parse_meta(path):
    meta = {
        "cpus": None,
        "ROS_DOMAIN_ID": None,
        "git_head": None,
        "seq": None,
        "label": None,
    }
    try:
        handle = open(path, "r", encoding="utf-8", errors="replace")
    except OSError:
        return meta

    git_keys = ("git_rev_parse_HEAD", "git_HEAD", "git_head", "HEAD")
    with handle:
        for raw_line in handle:
            match = re.match(r"^\s*([A-Za-z_][A-Za-z0-9_]*)=(.*?)\s*$", raw_line)
            if not match:
                continue
            key, value = match.group(1), match.group(2)
            if key == "cpus":
                meta["cpus"] = value
            elif key == "ROS_DOMAIN_ID":
                meta["ROS_DOMAIN_ID"] = value
            elif key in ("seq", "label"):
                meta[key] = value
            elif key in git_keys and meta["git_head"] is None:
                meta["git_head"] = value
    return meta


def read_last_log_messages(path):
    result = {"visual_factor_last": None, "visual_factor_final": None,
              "color_stats_last": None}
    try:
        handle = open(path, "r", encoding="utf-8", errors="replace")
    except OSError:
        return result

    with handle:
        for raw_line in handle:
            line = ANSI_RE.sub("", raw_line.rstrip("\r\n"))
            if "[视觉因子最终]" in line:
                result["visual_factor_final"] = line
            elif "[视觉因子]" in line:
                result["visual_factor_last"] = line
            if "[彩色统计]" in line:
                result["color_stats_last"] = line
    return result


def read_pcd_stats(run_dir):
    pcd_dir = run_dir / "pcd"
    result = {
        "pcd_dir_exists": pcd_dir.is_dir(),
        "files": 0,
        "points": 0,
        "points_unknown_files": 0,
    }
    if not pcd_dir.is_dir():
        return result

    pcd_files = []
    for root, _dirs, names in os.walk(str(pcd_dir)):
        for name in names:
            if name.lower().endswith(".pcd"):
                pcd_files.append(Path(root) / name)

    result["files"] = len(pcd_files)
    for path in sorted(pcd_files):
        found = False
        try:
            with open(path, "rb") as handle:
                for _line_index in range(256):
                    raw_line = handle.readline()
                    if not raw_line:
                        break
                    line = raw_line.decode("ascii", "ignore").strip()
                    upper = line.upper()
                    if upper.startswith("POINTS"):
                        fields = line.split()
                        if len(fields) >= 2 and fields[1].isdigit():
                            result["points"] += int(fields[1])
                        else:
                            result["points_unknown_files"] += 1
                        found = True
                        break
                    if upper.startswith("DATA"):
                        break
        except OSError:
            result["points_unknown_files"] += 1
            found = True
        if not found:
            result["points_unknown_files"] += 1
    return result


def inspect_run(run_dir):
    run_dir = run_dir.expanduser()
    meta = parse_meta(run_dir / "meta.txt")
    if meta.get("seq") and meta.get("label"):
        name = "%s/%s" % (meta["seq"], meta["label"])
    else:
        name = run_dir.name or str(run_dir)

    b_report, b_data = read_tum(run_dir / "b_odom.tum")
    lio_report, lio_data = read_tum(run_dir / "lio_odom.tum")
    record = {
        "run_dir": str(run_dir),
        "name": name,
        "b_odom": b_report,
        "lio_odom": lio_report,
        "b_lio": compare_b_lio(b_data, lio_data, b_report, lio_report),
        "meta": meta,
        "node_log": read_last_log_messages(run_dir / "node.log"),
        "pcd": read_pcd_stats(run_dir),
    }
    internal = {"b_odom": b_data, "lio_odom": lio_data}
    return record, internal


def _window_summary(entries, end_s, run_records):
    """entries: [(run_index, internal_traj)]；所有 run 使用同一相对时间网格。"""
    grid_parts = [np.asarray([0.0, end_s], dtype=float)]
    relative = {}
    for run_index, data in entries:
        rel_t = data["t"] - data["t"][0]
        relative[run_index] = rel_t
        grid_parts.append(rel_t[(rel_t >= 0.0) & (rel_t <= end_s)])
    grid = np.unique(np.concatenate(grid_parts))

    positions = {}
    for run_index, data in entries:
        positions[run_index] = _interp_positions(
            relative[run_index], data["p"], grid)

    first_index = entries[0][0]
    first_pos = positions[first_index]
    vs_first = []
    for run_index, _data in entries:
        delta = np.linalg.norm(positions[run_index] - first_pos, axis=1)
        vs_first.append({
            "run_index": run_index,
            "name": run_records[run_index]["name"],
            "end_diff_to_first_m": _num(delta[-1]),
            "max_pos_diff_to_first_m": _num(delta.max()),
            "mean_pos_diff_to_first_m": _num(delta.mean()),
        })

    pairwise = []
    for left_pos in range(len(entries)):
        left_index, left_data = entries[left_pos]
        for right_pos in range(left_pos + 1, len(entries)):
            right_index, right_data = entries[right_pos]
            delta = np.linalg.norm(
                positions[left_index] - positions[right_index], axis=1)
            own_final_diff = float(np.linalg.norm(
                left_data["p"][-1] - right_data["p"][-1]))
            pairwise.append({
                "a": left_index,
                "b": right_index,
                "a_name": run_records[left_index]["name"],
                "b_name": run_records[right_index]["name"],
                "end_diff_m": _num(delta[-1]),
                "max_pos_diff_m": _num(delta.max()),
                "mean_pos_diff_m": _num(delta.mean()),
                "own_final_end_diff_m": _num(own_final_diff),
            })

    summary = {
        "max_end_diff_m": None,
        "max_pos_diff_m": None,
        "mean_pairwise_mean_m": None,
    }
    if pairwise:
        summary.update({
            "max_end_diff_m": _num(max(x["end_diff_m"] for x in pairwise)),
            "max_pos_diff_m": _num(max(x["max_pos_diff_m"] for x in pairwise)),
            "mean_pairwise_mean_m": _num(float(np.mean(
                [x["mean_pos_diff_m"] for x in pairwise]))),
        })

    return {
        "valid": True,
        "window_s": [0.0, _num(end_s)],
        "samples": int(grid.size),
        "vs_first": vs_first,
        "pairwise": pairwise,
        "summary": summary,
    }


def cross_run_summary(run_records, internal_runs):
    result = {
        "relative_time_zero": "each_run_first_frame",
        "windows_reported": ["80pct", "full_common"],
        "b_odom": None,
        "lio_odom": None,
    }

    for key in ("b_odom", "lio_odom"):
        entries = [
            (index, internal[key])
            for index, internal in enumerate(internal_runs)
            if internal[key] is not None
        ]
        included = [{
            "run_index": index,
            "name": run_records[index]["name"],
            "run_dir": run_records[index]["run_dir"],
        } for index, _data in entries]

        if len(entries) < 2:
            result[key] = {
                "valid": False,
                "reason": "至少需要 2 条该类型有效轨迹才能比较 run 间一致性",
                "included_runs": included,
            }
            continue

        durations = [float(data["t"][-1] - data["t"][0])
                     for _index, data in entries]
        common_duration = min(durations)
        result[key] = {
            "valid": True,
            "included_runs": included,
            "common_min_duration_s": _num(common_duration),
            "windows": {
                "80pct": _window_summary(
                    entries, 0.8 * common_duration, run_records),
                "full_common": _window_summary(
                    entries, common_duration, run_records),
            },
        }
    return result


def _fmt(value, digits=3):
    if value is None:
        return "-"
    return ("%.*f" % (digits, value))


def _fmt_vec(values):
    if values is None:
        return "-"
    return "(%.3f, %.3f, %.3f)" % tuple(values)


def _log_message(line, marker):
    if not line:
        return None
    index = line.find(marker)
    return line[index:].strip() if index >= 0 else line


def print_run(index, record):
    print("\n[%d] %s  %s" % (index, record["name"], record["run_dir"]))
    for key, label in TRAJ_FILES:
        traj = record[key]
        if not traj["valid"]:
            print("  %s: valid=false rows=%d nonfinite=%s time_increasing=%s "
                  "原因=%s" % (
                      label, traj["rows"], str(traj["nonfinite"]).lower(),
                      traj["timestamps_increasing"], traj["reason"]))
            continue
        print("  %s: valid=true rows=%d dur=%ss path=%sm start_end=%sm "
              "max_step=%sm p95_step=%sm max_speed=%sm/s" % (
                  label, traj["rows"], _fmt(traj["duration_s"], 2),
                  _fmt(traj["path_m"]), _fmt(traj["start_end_m"]),
                  _fmt(traj["max_step_m"]), _fmt(traj["p95_step_m"]),
                  _fmt(traj["max_speed_mps"])))
        print("      end_xyz=%s z_range=[%s, %s] speed_samples=%d" % (
            _fmt_vec(traj["end_xyz"]), _fmt(traj["z_range"][0]),
            _fmt(traj["z_range"][1]), traj["speed_samples"]))

    cmp_result = record["b_lio"]
    if cmp_result["valid"]:
        print("  B-LIO: mean/p90/max=%.1f/%.1f/%.1fmm end=%.1fmm final_end=%.1fmm "
              "path_ratio=%s samples=%d" % (
                  1000.0 * (cmp_result["mean_m"] or 0.0),
                  1000.0 * (cmp_result["p90_m"] or 0.0),
                  1000.0 * (cmp_result["max_m"] or 0.0),
                  1000.0 * (cmp_result["end_diff_m"] or 0.0),
                  1000.0 * (cmp_result["final_end_diff_m"] or 0.0),
                  _fmt(cmp_result["path_ratio"], 4), cmp_result["samples"]))
    else:
        print("  B-LIO: 不可比（%s） path_ratio=%s" % (
            cmp_result["reason"], _fmt(cmp_result["path_ratio"], 4)))

    meta = record["meta"]
    git_head = meta["git_head"] or "-"
    if git_head != "-" and len(git_head) > 12:
        git_head = git_head[:12]
    pcd = record["pcd"]
    print("  meta: cpus=%s ROS_DOMAIN_ID=%s git=%s" % (
        meta["cpus"] or "-", meta["ROS_DOMAIN_ID"] or "-", git_head))
    print("  PCD: files=%d points=%d points_unknown=%d" % (
        pcd["files"], pcd["points"], pcd["points_unknown_files"]))

    logs = record["node_log"]
    visual = (_log_message(logs.get("visual_factor_final"), "[视觉因子最终]")
              or _log_message(logs["visual_factor_last"], "[视觉因子]"))
    color = _log_message(logs["color_stats_last"], "[彩色统计]")
    print("  视觉因子: %s" % (visual or "<未找到>"))
    print("  彩色统计: %s" % (color or "<未找到>"))


def print_cross_run(cross):
    for key, label in TRAJ_FILES:
        result = cross[key]
        if not result["valid"]:
            print("跨 run %s: 不可比（%s）" % (label, result["reason"]))
            continue
        for window_name in ("80pct", "full_common"):
            window = result["windows"][window_name]
            summary = window["summary"]
            print("跨 run %s[%s] 0-%ss samples=%d pairs=%d "
                  "max_end=%sm max_pos=%sm mean_pair_mean=%sm" % (
                      label, window_name, _fmt(window["window_s"][1], 2),
                      window["samples"], len(window["pairwise"]),
                      _fmt(summary["max_end_diff_m"]),
                      _fmt(summary["max_pos_diff_m"]),
                      _fmt(summary["mean_pairwise_mean_m"])))


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="汇总 B/LIO TUM 轨迹及 run 日志、meta、PCD 统计")
    parser.add_argument("run_dirs", nargs="+", help="run 目录（含 b_odom.tum/lio_odom.tum）")
    parser.add_argument("--json", dest="json_path", default=None,
                        metavar="out.json", help="保存完整 JSON 结果")
    args = parser.parse_args(argv)

    run_records = []
    internal_runs = []
    for run_dir_text in args.run_dirs:
        record, internal = inspect_run(Path(run_dir_text))
        run_records.append(record)
        internal_runs.append(internal)

    cross = cross_run_summary(run_records, internal_runs)
    payload = {
        "schema": "b_traj_report/v1",
        "runs": run_records,
        "cross_run": cross,
        "truth_ate": {
            "computed": False,
            "reason": "没有真值，不计算 ATE；跨 run 位置差不是绝对精度",
        },
    }

    for index, record in enumerate(run_records):
        print_run(index, record)
    if len(run_records) > 1:
        print("\n跨 run 一致性（相对各自首帧，不是 ATE）：")
        print_cross_run(cross)

    if args.json_path:
        json_path = Path(args.json_path).expanduser()
        try:
            json_path.parent.mkdir(parents=True, exist_ok=True)
            json_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2,
                           allow_nan=False) + "\n",
                encoding="utf-8")
        except (OSError, ValueError) as exc:
            print("错误：写入 JSON 失败：%s" % exc, file=sys.stderr)
            return 1
        print("\nJSON 已写入: %s" % json_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
