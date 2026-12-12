#!/usr/bin/env python3
"""Summarize one C split group without pretending missing counters are zero."""
import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path


def clean(raw):
    return re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", raw.decode("utf-8", "replace"))


def last_int(text, key):
    matches = re.findall(r"\b" + re.escape(key) + r"\s*=\s*(\d+)", text)
    return int(matches[-1]) if matches else None


def read_log(path):
    return clean(path.read_bytes()) if path.exists() else ""


def sha256(path):
    if not path or not Path(path).is_file():
        return None
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def git_head(path):
    try:
        return subprocess.check_output(
            ["git", "-C", str(path), "rev-parse", "HEAD"],
            stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def source_tree_digest(root):
    h = hashlib.sha256()
    package = root / "solution_c_high_precision_vio/super_livo_visual_c_split_bridge"
    for path in sorted(package.rglob("*")):
        if path.is_file() and "__pycache__" not in path.parts:
            h.update(str(path.relative_to(root)).encode())
            h.update(path.read_bytes())
    return h.hexdigest()


ROOT = Path(__file__).resolve().parents[3]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--group", required=True)
    p.add_argument("--rc", type=int, default=0)
    p.add_argument("--bag", default="")
    p.add_argument("--rate", type=float, default=2.0)
    p.add_argument("--offset", type=float, default=0.0)
    p.add_argument("--domain", type=int, default=0)
    p.add_argument("--inject", default="unknown")
    p.add_argument("--config", action="append", default=[],
                   help="actual config/calibration/QoS path to hash (repeatable)")
    args = p.parse_args()

    logs = {path.name: read_log(path) for path in args.out.glob("*.log")}
    all_text = "\n".join(logs.values())
    lio_text = "\n".join(t for name, t in logs.items()
                         if name in ("lio.log", "super_lio.log", "super.log", "d_runner.log"))
    vio_text = "\n".join(t for name, t in logs.items()
                         if name in ("vio.log", "d_runner.log"))
    c_text = "\n".join(t for name, t in logs.items() if name == "c_exporter.log")
    host_text = "\n".join(t for name, t in logs.items()
                          if name in ("lio.log", "super_lio.log", "super.log")
                          and ("fl2-c-host" in t or "[stats]" in t))

    node_status = {}
    status_path = args.out / "node_status.tsv"
    if status_path.exists():
        for line in status_path.read_text().splitlines():
            fields = line.split("\t")
            if len(fields) == 3:
                node_status[fields[0]] = {"pid": int(fields[1]), "exit": fields[2]}
    summary = {
        "group": args.group,
        "returncode": args.rc,
        "node_status": node_status if node_status else None,
        "bag": args.bag,
        "rate": args.rate,
        "img_time_offset": args.offset,
        "ros_domain_id": args.domain,
        "lio_source": "fl2" if args.group.startswith("fl2") else "superlio",
        "visual_source": "fl2-photometric" if args.group.endswith("vio") else "c-host-rays",
        "interface": "ros2",
        "map_mode": "point-vars/cloud-proxy" if args.group.endswith("vio") else "not-used-by-C",
        "body_frame": "imu" if args.group.startswith("fl2") else "lidar",
        "inject": (None if args.inject == "unknown" else args.inject == "true")
                  if args.group in ("fl2_c", "super_c") else None,
        "inject_note": "not-applicable: FL2 photometric VIO does not consume C factors"
                       if args.group.endswith("vio") else "C host factor injection",
        "fl2_state_update": "pose6-only" if args.group == "fl2_c" else None,
        "fl2_timing": "deferred-post-lio" if args.group == "fl2_c" else None,
        "fl2_map_effect": "next-frame-no-map-rewrite" if args.group == "fl2_c" else None,
        "counts": {
            "lio_last_frame": (
                last_int(lio_text, "frame") if args.group.startswith("fl2")
                else last_int(lio_text, "frames")),
            "vio_processed": last_int(vio_text, "processed"),
            "vio_no_pose": last_int(vio_text, "no_pose"),
            "vio_no_points": last_int(vio_text, "no_points"),
            "vio_bad_image": last_int(vio_text, "bad_image"),
            "c_published": last_int(c_text, "published"),
            "c_rejected": last_int(c_text, "rejected"),
            "c_no_history": last_int(c_text, "no_history"),
            "c_future_snapshot": last_int(c_text, "future_snapshot"),
            "c_invalid_frame": last_int(c_text, "invalid_frame"),
            "c_history_resets": last_int(c_text, "resets"),
            "c_duplicate_frame": last_int(c_text, "duplicate_frame"),
            "host_received": last_int(host_text, "received"),
            "host_applied": last_int(host_text, "applied"),
            "host_rejected": last_int(host_text, "rejected"),
            "host_stale": last_int(host_text, "stale"),
            "host_duplicate": last_int(host_text, "duplicate"),
            "host_empty": last_int(host_text, "empty"),
            "host_future": last_int(host_text, "future"),
            "host_external_calls": last_int(host_text, "calls"),
            "host_disabled": last_int(host_text, "disabled"),
        },
        "errors": {
            "error_lines": all_text.count("ERROR"),
            "fatal_lines": all_text.count("FATAL"),
            "segmentation_lines": all_text.lower().count("segmentation"),
        },
        "artifacts": {
            "fl2_corrected_tum": str(args.out / "fl2_corrected.tum")
            if (args.out / "fl2_corrected.tum").exists() else None,
            "fl2_host_trace": str(args.out / "fl2_host_trace.csv")
            if (args.out / "fl2_host_trace.csv").exists() else None,
            "super_host_trace": str(args.out / "super_host_trace.csv")
            if (args.out / "super_host_trace.csv").exists() else None,
            "c_export_trace": str(args.out / "c_export_trace.csv")
            if (args.out / "c_export_trace.csv").exists() else None,
        },
        "hashes": {
            "bag_metadata": sha256(Path(args.bag) / "metadata.yaml") if args.bag else None,
            "configs": {path: sha256(path) for path in args.config},
            "c_split_source_tree": source_tree_digest(ROOT),
            "run_overrides": sha256(args.out / "fl2_lio_overrides.yaml") or
                             sha256(args.out / "super_lio_overrides.yaml") or
                             sha256(args.out / "super_vio_lio_overrides.yaml"),
            "c_exporter_overrides": sha256(args.out / "c_exporter_overrides.yaml"),
        },
        "git_head": {
            "super_livo": git_head(ROOT),
            "fast_livo2_fork": git_head(ROOT / "third_party/FAST-LIVO2-ROS2"),
            "super_lio_submodule": git_head(ROOT / "third_party/Super-LIO"),
            "d_workspace": git_head(ROOT / "solution_d_fastlivo2"),
        },
        "interpretation": "link/smoke evidence only; published or applied factors "
                          "do not establish accuracy improvement",
    }
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2))
    lines = [
        f"# {args.group}", "",
        f"- rc: `{args.rc}`",
        f"- LIO / visual: `{summary['lio_source']}` / `{summary['visual_source']}`",
        f"- body_frame: `{summary['body_frame']}`; inject: `{summary['inject']}`",
        f"- FL2 update: `{summary['fl2_state_update']}`; "
        f"timing: `{summary['fl2_timing']}`; map: `{summary['fl2_map_effect']}`",
        f"- bag rate: `{args.rate}`; image offset: `{args.offset}`; "
        f"ROS_DOMAIN_ID: `{args.domain}`", "",
        "| counter | value |", "|---|---:|",
    ]
    for key, value in summary["counts"].items():
        lines.append(f"| {key} | {value if value is not None else 'null'} |")
    lines += ["", "Counts are last observed log values; null means the marker was absent. "
                  "This is not an ATE or accuracy conclusion.", ""]
    (args.out / "summary.md").write_text("\n".join(lines))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
