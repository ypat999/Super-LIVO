#!/usr/bin/env python3
"""Summarize one FL2 replay run using only the Python standard library.

The JSON intentionally distinguishes absent last-value observations (null)
from event counters whose observed count is zero. Log patterns are counted
per physical line, independently and without de-duplication.

ATE is raw xyz position difference after nearest-timestamp association. There
is no interpolation and no SE3/Sim3/Umeyama alignment; this is not an
evo-compatible accuracy claim.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import re
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


SCHEMA_VERSION = 1

# CSI, OSC and common two-byte ESC sequences. Color sequences can be directly
# adjacent to the next ROS log record.
ANSI_RE = re.compile(
    r"\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07]*(?:\x07|\x1b\\)|[@-Z\\-_])"
)

COUNTER_KEYS = ("no_pose", "no_points", "bad_image", "out_of_range", "gap")
SUPER_KEYS = ("frames", "factor_received", "applied", "rejected", "stale",
              "empty", "duplicate", "filtered", "future")
FACTOR_ARMS = ("a", "b", "c")
FACTOR_KEYS = (
    "published", "rejected", "no_correction", "invalid_frames", "world_clouds",
    "world_cloud_fail", "images", "frames", "no_history", "no_T_il",
    "T_il_mismatch", "depth_hit", "depth_miss", "future", "invalid_frame",
    "cloud_decode_fail", "resets", "dup_frame", "last_world", "last_obs",
    "mailbox_pushed", "last_dr", "last_dp",
)

SUPER_PATTERNS = {
    "frames": r"frames?",
    "factor_received": r"factor[\s_]+(?:received|recv)",
    "applied": r"applied",
    "rejected": r"rejected",
    "stale": r"stale",
    "empty": r"empty",
    "duplicate": r"(?:duplicate|dup)",
    "filtered": r"filtered",
    "future": r"future",
}

Pose = Tuple[float, float, float, float]  # timestamp, x, y, z


def clean_line(raw: bytes) -> str:
    """Decode a log line and remove ANSI escapes without failing on bad UTF-8."""
    return ANSI_RE.sub("", raw.decode("utf-8", errors="replace"))


def last_integer(line: str, key_pattern: str) -> Optional[int]:
    values = re.findall(r"\b" + key_pattern + r"\s*=\s*(\d+)", line)
    return int(values[-1]) if values else None


def parse_manifest(path: Path) -> Tuple[Dict[str, str], Optional[str]]:
    manifest: Dict[str, str] = {}
    if not path.is_file():
        return manifest, None
    try:
        with path.open("rb") as handle:
            for raw in handle:
                line = clean_line(raw).strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                key = key.strip()
                if key:
                    manifest[key] = value.strip()
    except OSError as exc:
        return manifest, str(exc)
    return manifest, None


def new_log_stats() -> Dict:
    return {
        "lio": {"last_frame": None},
        "vio": {"processed": None, **{key: None for key in COUNTER_KEYS}},
        "super": {key: None for key in SUPER_KEYS},
        "factor": {
            arm: {key: None for key in FACTOR_KEYS} for arm in FACTOR_ARMS
        },
        "errors": {
            "error_lines": 0,
            "fatal_lines": 0,
            "segmentation_lines": 0,
            "camera_model_lines": 0,
            "rosbag_failed_to_publish_lines": 0,
        },
    }


# Accept [a-export], [a-pipeline], [b-export], [c-export], and plain markers.
FACTOR_MARKER_RE = re.compile(
    r"\[(?P<bracket>[abc])(?:-pipeline|-export)?\]"
    r"|(?<![A-Za-z0-9_])(?P<plain>[abc])(?:-pipeline|-export)?\s*[:=]?\s*"
    r"(?=(?:published|rejected)\s*=)",
    re.IGNORECASE,
)
FACTOR_VALUE_RE = re.compile(
    r"\b(published|rejected|no_correction|invalid_frames|world_clouds|"
    r"world_cloud_fail|images|frames|no_history|no_T_il|T_il_mismatch|"
    r"depth_hit|depth_miss|future|invalid_frame|cloud_decode_fail|resets|"
    r"dup_frame|last_world|last_obs|mailbox_pushed)\s*=\s*(\d+)",
    re.IGNORECASE,
)
FACTOR_FLOAT_RE = re.compile(r"\b(last_dr|last_dp)\s*=\s*([0-9.eE+-]+)")
FACTOR_NAMED_RE = re.compile(
    r"(?<![A-Za-z0-9])([abc])[_\-](published|rejected)\s*=\s*(\d+)",
    re.IGNORECASE,
)


def parse_factor_line(line: str, factor: Dict) -> None:
    # Also accept explicit a_published=... / b_rejected=... fields.
    for match in FACTOR_NAMED_RE.finditer(line):
        arm = match.group(1).lower()
        key = match.group(2).lower()
        factor[arm][key] = int(match.group(3))

    markers = list(FACTOR_MARKER_RE.finditer(line))
    if not markers:
        return
    for match in FACTOR_VALUE_RE.finditer(line):
        arm_marker = None
        for marker in markers:
            if marker.start() < match.start():
                arm_marker = marker
            else:
                break
        if arm_marker is None:
            continue
        arm = (arm_marker.group("bracket") or arm_marker.group("plain")).lower()
        key = match.group(1).lower()
        if key == "no_t_il":
            key = "no_T_il"
        elif key == "t_il_mismatch":
            key = "T_il_mismatch"
        elif key == "cloud_decode_fail":
            key = "cloud_decode_fail"
        elif key == "dup_frame":
            key = "dup_frame"
        if key in factor[arm]:
            factor[arm][key] = int(match.group(2))
    for match in FACTOR_FLOAT_RE.finditer(line):
        markers = list(FACTOR_MARKER_RE.finditer(line))
        for marker in markers:
            if marker.start() > match.start():
                break
            arm = (marker.group("bracket") or marker.group("plain")).lower()
            try:
                factor[arm][match.group(1).lower()] = float(match.group(2))
            except ValueError:
                pass


def parse_logs(run_dir: Path) -> Tuple[Dict, List[str], Dict[str, str]]:
    stats = new_log_stats()
    scanned: List[str] = []
    read_errors: Dict[str, str] = {}

    try:
        log_paths = sorted(p for p in run_dir.glob("*.log") if p.is_file())
    except OSError as exc:
        read_errors["*"] = str(exc)
        log_paths = []

    for path in log_paths:
        scanned.append(path.name)
        try:
            with path.open("rb") as handle:
                for raw in handle:
                    line = clean_line(raw)
                    lower = line.lower()

                    # Independent counts: one line may match several categories.
                    if "ERROR" in line:
                        stats["errors"]["error_lines"] += 1
                    if "FATAL" in line:
                        stats["errors"]["fatal_lines"] += 1
                    if "segmentation" in lower:
                        stats["errors"]["segmentation_lines"] += 1
                    if "camera model" in lower:
                        stats["errors"]["camera_model_lines"] += 1
                    if "Failed to publish" in line:
                        stats["errors"]["rosbag_failed_to_publish_lines"] += 1

                    if "split-lio" in line:
                        value = last_integer(line, r"frame")
                        if value is not None:
                            stats["lio"]["last_frame"] = value

                    if "proxy-vio" in line:
                        value = last_integer(line, r"processed")
                        if value is not None:
                            stats["vio"]["processed"] = value
                    counter_values = {
                        key: last_integer(line, key) for key in COUNTER_KEYS
                    }
                    # "gap" also occurs in unrelated LIO guard parameters.
                    # Accept it alone only on a proxy-vio record; a continuation
                    # record containing another VIO counter may carry it too.
                    if "proxy-vio" in line or any(
                        value is not None
                        for key, value in counter_values.items()
                        if key != "gap"
                    ):
                        for key, value in counter_values.items():
                            if value is not None:
                                stats["vio"][key] = value

                    if ("[stats]" in line or "factor received" in lower or
                            "factor recv" in lower or "split-lio" in line):
                        for key, pattern in SUPER_PATTERNS.items():
                            value = last_integer(line, pattern)
                            if value is not None:
                                stats["super"][key] = value

                    if "=" in line and (
                        "published" in lower or "rejected" in lower
                    ):
                        parse_factor_line(line, stats["factor"])
        except OSError as exc:
            read_errors[path.name] = str(exc)

    return stats, scanned, read_errors


def summarize_trace(path: Path) -> Dict:
    """Count per-factor outcomes without treating a missing file as zero."""
    result = {
        "path": str(path),
        "present": path.is_file(),
        "rows": None,
        "results": {},
        "sources": {},
        "depth_sources": {},
        "error": None,
    }
    if not path.is_file():
        return result
    rows = 0
    try:
        with path.open("r", encoding="utf-8", errors="replace", newline="") as handle:
            reader = csv.DictReader(handle)
            for row in reader:
                rows += 1
                outcome = row.get("result") or row.get("status") or "unknown"
                result["results"][outcome] = result["results"].get(outcome, 0) + 1
                source = row.get("source") or "unknown"
                result["sources"][source] = result["sources"].get(source, 0) + 1
                depth = row.get("depth_source") or "unspecified"
                result["depth_sources"][depth] = (
                    result["depth_sources"].get(depth, 0) + 1
                )
        result["rows"] = rows
    except OSError as exc:
        result["error"] = str(exc)
    return result


def read_node_status(path: Path) -> Dict:
    result = {"present": path.is_file(), "rows": [], "error": None}
    if not path.is_file():
        return result
    try:
        with path.open("r", encoding="utf-8", errors="replace", newline="") as handle:
            reader = csv.DictReader(handle, delimiter="\t")
            result["rows"] = list(reader)
    except OSError as exc:
        result["error"] = str(exc)
    return result


def read_tum(path: Path) -> Tuple[Dict, List[Pose]]:
    """Read TUM t x y z qx qy qz qw, retaining finite valid rows."""
    info = {
        "path": str(path),
        "present": path.exists(),
        "readable": False,
        "frames": None,
        "frame_count": None,
        "start_time": None,
        "end_time": None,
        "duration_s": None,
        "path_length_m": None,
        "malformed_lines": 0,
        "error": None,
    }
    poses: List[Pose] = []
    if not path.is_file():
        if path.exists():
            info["error"] = "not a regular file"
        return info, poses

    malformed = 0
    try:
        with path.open("rb") as handle:
            for raw in handle:
                line = clean_line(raw).strip()
                if not line or line.startswith("#"):
                    continue
                fields = line.split()
                if len(fields) < 8:
                    malformed += 1
                    continue
                try:
                    values = [float(field) for field in fields[:8]]
                except ValueError:
                    malformed += 1
                    continue
                if not all(math.isfinite(value) for value in values):
                    malformed += 1
                    continue
                timestamp, x, y, z = values[:4]
                poses.append((timestamp, x, y, z))
    except OSError as exc:
        info["error"] = str(exc)
        info["malformed_lines"] = malformed
        return info, []

    poses.sort(key=lambda pose: pose[0])
    path_length: Optional[float] = None
    if poses:
        path_length = 0.0
        for previous, current in zip(poses, poses[1:]):
            path_length += math.sqrt(
                (current[1] - previous[1]) ** 2
                + (current[2] - previous[2]) ** 2
                + (current[3] - previous[3]) ** 2
            )

    frames = len(poses)
    info.update(
        {
            "readable": True,
            "frames": frames,
            "frame_count": frames,
            "start_time": poses[0][0] if poses else None,
            "end_time": poses[-1][0] if poses else None,
            "duration_s": poses[-1][0] - poses[0][0] if poses else None,
            "path_length_m": path_length,
            "malformed_lines": malformed,
        }
    )
    return info, poses


def percentile_linear(sorted_values: Sequence[float], q: float) -> Optional[float]:
    """NumPy-compatible linear quantile; used on error values, not poses."""
    if not sorted_values:
        return None
    if len(sorted_values) == 1:
        return sorted_values[0]
    position = (len(sorted_values) - 1) * q / 100.0
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    fraction = position - lower
    return sorted_values[lower] + fraction * (
        sorted_values[upper] - sorted_values[lower]
    )


def nearest_match_ate(
    trajectory: Sequence[Pose],
    groundtruth: Sequence[Pose],
    max_match_dt: float,
) -> Dict:
    result = {
        "alignment": "none",
        "ate_alignment": "none",
        "association": "nearest_timestamp",
        "quantile_method": "linear",
        "pose_interpolation": False,
        "max_match_dt_s": max_match_dt,
        "matched_frames": 0,
        "unmatched_estimates": len(trajectory),
        "groundtruth_frames": len(groundtruth),
        "mean_match_dt_s": None,
        "max_observed_match_dt_s": None,
        "rmse_m": None,
        "mean_m": None,
        "median_m": None,
        "p95_m": None,
        "max_m": None,
        "status": "unavailable",
    }
    if not trajectory:
        result["status"] = "no_trajectory_poses"
        return result
    if not groundtruth:
        result["status"] = "no_groundtruth_poses"
        return result

    gt_times = [pose[0] for pose in groundtruth]
    errors: List[float] = []
    match_dts: List[float] = []

    for est in trajectory:
        est_t, est_x, est_y, est_z = est
        insertion = bisect.bisect_left(gt_times, est_t)
        candidates = []
        if insertion < len(groundtruth):
            candidates.append(insertion)
        if insertion > 0:
            candidates.append(insertion - 1)
        if not candidates:
            continue
        gt_index = min(candidates, key=lambda i: abs(gt_times[i] - est_t))
        gt = groundtruth[gt_index]
        dt = abs(est_t - gt[0])
        if dt > max_match_dt:
            continue
        errors.append(
            math.sqrt(
                (est_x - gt[1]) ** 2
                + (est_y - gt[2]) ** 2
                + (est_z - gt[3]) ** 2
            )
        )
        match_dts.append(dt)

    result["matched_frames"] = len(errors)
    result["unmatched_estimates"] = len(trajectory) - len(errors)
    if not errors:
        result["status"] = "no_matches_within_tolerance"
        return result

    ordered = sorted(errors)
    rmse = math.sqrt(sum(error * error for error in errors) / len(errors))
    mean = sum(errors) / len(errors)
    result.update(
        {
            "mean_match_dt_s": sum(match_dts) / len(match_dts),
            "max_observed_match_dt_s": max(match_dts),
            "rmse_m": rmse,
            "mean_m": mean,
            "median_m": percentile_linear(ordered, 50.0),
            "p95_m": percentile_linear(ordered, 95.0),
            "max_m": ordered[-1],
            "status": "computed",
        }
    )
    return result


def rounded(value, digits: int = 6):
    if isinstance(value, float) and math.isfinite(value):
        return round(value, digits)
    return value


def build_flat_fields(summary: Dict) -> Dict:
    """Flatten comparison metrics while preserving grouped JSON objects."""
    lio = summary["lio"]
    vio = summary["vio"]
    super_stats = summary["super"]
    factor = summary["factor"]
    errors = summary["errors"]
    trajectory = summary["trajectory"]
    ate = summary["ate"]

    flat = {
        "lio_last_frame": lio["last_frame"],
        "vio_last_processed": vio["processed"],
        "vio_processed": vio["processed"],
        "vio_no_pose": vio["no_pose"],
        "vio_no_points": vio["no_points"],
        "vio_bad_image": vio["bad_image"],
        "vio_out_of_range": vio["out_of_range"],
        "vio_gap": vio["gap"],
        "super_frames": super_stats["frames"],
        "super_factor_received": super_stats["factor_received"],
        "super_applied": super_stats["applied"],
        "super_rejected": super_stats["rejected"],
        "super_stale": super_stats["stale"],
        "super_empty": super_stats["empty"],
        "super_duplicate": super_stats["duplicate"],
        "super_filtered": super_stats["filtered"],
        "super_future": super_stats["future"],
        "factor_trace_rows": summary["factor_trace"]["rows"],
        "factor_trace_results": dict(summary["factor_trace"]["results"]),
        "factor_trace_depth_sources": dict(
            summary["factor_trace"]["depth_sources"]),
        "export_trace_rows": summary["export_trace"]["rows"],
        "export_trace_results": dict(summary["export_trace"]["results"]),
        "node_status_rows": len(summary["node_status"]["rows"]),
        "error_lines": errors["error_lines"],
        "fatal_lines": errors["fatal_lines"],
        "segmentation_lines": errors["segmentation_lines"],
        "camera_model_lines": errors["camera_model_lines"],
        "rosbag_failed_to_publish_lines": errors[
            "rosbag_failed_to_publish_lines"
        ],
        "trajectory_frames": trajectory["frames"],
        "trajectory_frame_count": trajectory["frames"],
        "trajectory_start_time": trajectory["start_time"],
        "trajectory_end_time": trajectory["end_time"],
        "trajectory_duration_s": trajectory["duration_s"],
        "trajectory_path_length_m": trajectory["path_length_m"],
        "ate_alignment": ate["alignment"],
        "ate_matched_frames": ate["matched_frames"],
        "ate_rmse": ate["rmse_m"],
        "ate_mean": ate["mean_m"],
        "ate_median": ate["median_m"],
        "ate_p95": ate["p95_m"],
        "ate_max": ate["max_m"],
        "ate_rmse_m": ate["rmse_m"],
        "ate_mean_m": ate["mean_m"],
        "ate_median_m": ate["median_m"],
        "ate_p95_m": ate["p95_m"],
        "ate_max_m": ate["max_m"],
    }
    for arm in FACTOR_ARMS:
        for key in FACTOR_KEYS:
            flat[f"factor_{arm}_{key}"] = factor[arm][key]
    return flat


def make_summary(
    run_dir: Path,
    trajectory_paths: Sequence[Path],
    groundtruth_path: Path,
    max_match_dt: float,
) -> Dict:
    manifest, manifest_error = parse_manifest(run_dir / "manifest.txt")
    logs, scanned, read_errors = parse_logs(run_dir)
    trace = summarize_trace(run_dir / "factor_trace.csv")
    export_trace = summarize_trace(run_dir / "export_trace.csv")
    if not export_trace["present"]:
        export_trace = summarize_trace(run_dir / "c_export_trace.csv")
    node_status = read_node_status(run_dir / "node_status.tsv")
    groundtruth, groundtruth_poses = read_tum(groundtruth_path)
    trajectories = []
    for path in trajectory_paths:
        info, poses = read_tum(path)
        info["name"] = path.stem
        info["ate"] = nearest_match_ate(poses, groundtruth_poses, max_match_dt)
        trajectories.append(info)
    trajectory = trajectories[0]
    ate = trajectory["ate"]

    for item in [*trajectories, groundtruth]:
        for key in ("duration_s", "path_length_m"):
            item[key] = rounded(item[key])
    for item in trajectories:
        for key in (
            "mean_match_dt_s", "max_observed_match_dt_s", "rmse_m",
            "mean_m", "median_m", "p95_m", "max_m",
        ):
            item["ate"][key] = rounded(item["ate"][key])

    summary = {
        "schema_version": SCHEMA_VERSION,
        "run_dir": str(run_dir),
        "manifest": manifest,
        "manifest_error": manifest_error,
        **logs,
        "logs": {
            "files": scanned,
            "read_errors": read_errors,
            **logs["errors"],
        },
        "trajectory": trajectory,
        "trajectories": trajectories,
        "groundtruth": groundtruth,
        "ate": ate,
        "factor_trace": trace,
        "export_trace": export_trace,
        "node_status": node_status,
    }
    summary.update(build_flat_fields(summary))
    return summary


def md_escape(value: object) -> str:
    return str(value).replace("|", "\\|").replace("\r", " ").replace("\n", " ")


def md_value(value: object, digits: int = 6) -> str:
    if value is None:
        return "null"
    if isinstance(value, float):
        if not math.isfinite(value):
            return "null"
        text = f"{value:.{digits}f}".rstrip("0").rstrip(".")
        return text or "0"
    if isinstance(value, bool):
        return "true" if value else "false"
    return md_escape(value)


def markdown_table(rows: Iterable[Tuple[str, object]], digits: int = 6) -> List[str]:
    lines = ["| 字段 | 值 |", "|---|---:|"]
    for key, value in rows:
        lines.append(f"| `{key}` | {md_value(value, digits)} |")
    return lines


def render_markdown(summary: Dict) -> str:
    run_name = Path(summary["run_dir"]).name or summary["run_dir"]
    lines = [
        f"# Run 汇总：{md_escape(run_name)}",
        "",
        "> **边界：本报告是日志链路统计，不是精度结论。** "
        "即使存在 ATE，也只是未做任何对齐的原始 xyz 位置最近时间差；"
        "不是 evo 口径，不能据此直接宣称绝对精度或算法优劣。",
        "",
        "缺失的最后累计值记为 `null`（不冒充 0）；日志事件计数在无匹配时为 0。"
        "各错误模式按行独立计数、不去重，因此同一行可计入多个类别；"
        "rosbag `Failed to publish` 仍保留在 ERROR 总数中，并另列一项。",
        "",
        "## Manifest",
        "",
    ]
    if summary["manifest"]:
        lines.extend(markdown_table(summary["manifest"].items(), digits=9))
    else:
        lines.append("`manifest.txt` 缺失、为空或不可读。")
    if summary["manifest_error"]:
        lines.extend(["", f"读取错误：`{md_escape(summary['manifest_error'])}`"])

    lines.extend(["", "## LIO / VIO 最后累计值", ""])
    lio = summary["lio"]
    vio = summary["vio"]
    lines.extend(
        markdown_table(
            [
                ("lio.last_frame", lio["last_frame"]),
                ("vio.processed", vio["processed"]),
                *[(f"vio.{key}", vio[key]) for key in COUNTER_KEYS],
            ]
        )
    )

    lines.extend(["", "## Super bridge 最后 stats", ""])
    lines.extend(
        markdown_table(
            [(f"super.{key}", summary["super"][key]) for key in SUPER_KEYS]
        )
    )

    lines.extend(["", "## 逐因子 trace", ""])
    trace = summary["factor_trace"]
    lines.extend(markdown_table([
        ("factor_trace.present", trace["present"]),
        ("factor_trace.rows", trace["rows"]),
        ("factor_trace.results", json.dumps(trace["results"], sort_keys=True)),
        ("factor_trace.depth_sources",
         json.dumps(trace["depth_sources"], sort_keys=True)),
        ("export_trace.present", summary["export_trace"]["present"]),
        ("export_trace.rows", summary["export_trace"]["rows"]),
        ("export_trace.results",
         json.dumps(summary["export_trace"]["results"], sort_keys=True)),
        ("node_status.present", summary["node_status"]["present"]),
        ("node_status.rows", len(summary["node_status"]["rows"])),
    ]))

    lines.extend(["", "## Factor 发布 / 拒绝最后值", ""])
    factor_rows = []
    for arm in FACTOR_ARMS:
        for key in FACTOR_KEYS:
            value = summary["factor"][arm][key]
            if value is not None:
                factor_rows.append((f"factor.{arm}.{key}", value))
    lines.extend(markdown_table(factor_rows or [("factor", "no exporter stats")]))

    errors = summary["logs"]
    lines.extend(["", "## 日志事件行数", ""])
    lines.extend(
        markdown_table(
            [
                ("ERROR", errors["error_lines"]),
                ("FATAL", errors["fatal_lines"]),
                ("Segmentation", errors["segmentation_lines"]),
                ("Camera model", errors["camera_model_lines"]),
                ("rosbag Failed to publish", errors["rosbag_failed_to_publish_lines"]),
            ]
        )
    )
    lines.extend(
        [
            "",
            "扫描文件："
            + (
                ", ".join(f"`{md_escape(name)}`" for name in errors["files"])
                if errors["files"]
                else "无"
            ),
        ]
    )

    trajectory = summary["trajectory"]
    lines.extend(["", "## 轨迹几何（未对齐、未滤波）", ""])
    lines.extend(
        markdown_table(
            [
                ("trajectory.path", trajectory["path"]),
                ("trajectory.frames", trajectory["frames"]),
                ("trajectory.start_time_s", trajectory["start_time"]),
                ("trajectory.end_time_s", trajectory["end_time"]),
                ("trajectory.duration_s", trajectory["duration_s"]),
                ("trajectory.path_length_m_xyz", trajectory["path_length_m"]),
                ("trajectory.malformed_lines", trajectory["malformed_lines"]),
            ],
            digits=9,
        )
    )
    if trajectory["error"]:
        lines.extend(["", f"轨迹读取说明：{md_escape(trajectory['error'])}"])
    if len(summary["trajectories"]) > 1:
        lines.extend(["", "### 多轨迹（raw/post/VIO 不混源）", ""])
        lines.append("| name | frames | start | end | path_m | ATE status | ATE RMSE |")
        lines.append("|---|---:|---:|---:|---:|---|---:|")
        for item in summary["trajectories"]:
            lines.append("| {} | {} | {} | {} | {} | {} | {} |".format(
                md_value(item["name"]), md_value(item["frames"]),
                md_value(item["start_time"], 9),
                md_value(item["end_time"], 9), md_value(item["path_length_m"]),
                md_value(item["ate"]["status"]),
                md_value(item["ate"]["rmse_m"])))

    groundtruth = summary["groundtruth"]
    lines.extend(["", "## Groundtruth", ""])
    lines.extend(
        markdown_table(
            [
                ("groundtruth.path", groundtruth["path"]),
                ("groundtruth.frames", groundtruth["frames"]),
                ("groundtruth.start_time_s", groundtruth["start_time"]),
                ("groundtruth.end_time_s", groundtruth["end_time"]),
                ("groundtruth.malformed_lines", groundtruth["malformed_lines"]),
            ],
            digits=9,
        )
    )

    ate = summary["ate"]
    lines.extend(["", "## ATE（仅位置，ate_alignment=none）", ""])
    lines.extend(
        markdown_table(
            [
                ("association", ate["association"]),
                ("quantile_method", ate["quantile_method"]),
                ("pose_interpolation", ate["pose_interpolation"]),
                ("max_match_dt_s", ate["max_match_dt_s"]),
                ("matched_frames", ate["matched_frames"]),
                ("unmatched_estimates", ate["unmatched_estimates"]),
                ("mean_match_dt_s", ate["mean_match_dt_s"]),
                ("max_observed_match_dt_s", ate["max_observed_match_dt_s"]),
                ("ATE RMSE m", ate["rmse_m"]),
                ("ATE mean m", ate["mean_m"]),
                ("ATE median m", ate["median_m"]),
                ("ATE p95 m", ate["p95_m"]),
                ("ATE max m", ate["max_m"]),
                ("status", ate["status"]),
            ]
        )
    )
    lines.extend(
        [
            "",
            "最近时间匹配不做插值；超过容差的估计帧不参与 ATE。"
            "`null` 表示无有效数据或无匹配，**不表示误差为 0**。"
            "未做 SE3/Sim3/Umeyama 对齐，也未声称复现 evo 精度指标。",
            "",
        ]
    )
    return "\n".join(lines)


def nonnegative_float(text: str) -> float:
    try:
        value = float(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be a number") from exc
    if not math.isfinite(value) or value < 0.0:
        raise argparse.ArgumentTypeError("must be a finite number >= 0")
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Summarize FL2 run logs and optional TUM trajectories."
    )
    parser.add_argument("run_dir", type=Path, help="directory containing run logs")
    parser.add_argument(
        "--trajectory",
        type=Path,
        default=None,
        help="estimated TUM trajectory; may be repeated for raw/post/VIO arms",
        action="append",
    )
    parser.add_argument(
        "--groundtruth",
        type=Path,
        default=None,
        help="groundtruth TUM trajectory (default: RUN_DIR/groundtruth.tum)",
    )
    parser.add_argument(
        "--max-match-dt",
        type=nonnegative_float,
        default=0.1,
        help="maximum nearest-timestamp difference in seconds (default: 0.1)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="output directory (default: RUN_DIR)",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    run_dir = args.run_dir.expanduser()
    if not run_dir.is_dir():
        parser.error(f"RUN_DIR is not a directory: {run_dir}")

    trajectory_paths = (
        [path.expanduser() for path in args.trajectory]
        if args.trajectory is not None
        else [run_dir / "trajectory.tum"]
    )
    groundtruth_path = (
        args.groundtruth.expanduser()
        if args.groundtruth is not None
        else run_dir / "groundtruth.tum"
    )
    output_dir = args.output_dir.expanduser() if args.output_dir else run_dir
    output_dir.mkdir(parents=True, exist_ok=True)

    summary = make_summary(
        run_dir=run_dir,
        trajectory_paths=trajectory_paths,
        groundtruth_path=groundtruth_path,
        max_match_dt=args.max_match_dt,
    )
    json_path = output_dir / "summary.json"
    markdown_path = output_dir / "summary.md"
    with json_path.open("w", encoding="utf-8", newline="\n") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write("\n")
    with markdown_path.open("w", encoding="utf-8", newline="\n") as handle:
        handle.write(render_markdown(summary))

    print(f"wrote {json_path}")
    print(f"wrote {markdown_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
