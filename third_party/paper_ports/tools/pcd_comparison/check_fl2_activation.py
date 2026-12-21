#!/usr/bin/env python3
"""Check that an FL2 RS diagnostics run contains the requested mode."""
import argparse
import csv
import glob
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True)
    parser.add_argument("--require-active", action="store_true")
    parser.add_argument("--require-inactive", action="store_true")
    args = parser.parse_args()

    files = sorted(glob.glob(str(Path(args.run) / "fl2_rs_frame_*.csv")))
    if not files:
        raise SystemExit(f"no FL2 RS diagnostics CSV under {args.run}")

    rows = []
    for path in files:
        with open(path, newline="") as stream:
            rows.extend(csv.DictReader(stream))
    if not rows:
        raise SystemExit(f"empty FL2 RS diagnostics CSV under {args.run}")

    def total(key):
        return sum(int(float(row.get(key, 0) or 0)) for row in rows)

    active = sum(int(float(row.get("augmented_active", 0) or 0)) for row in rows)
    vio_updates = total("vio_joint_updates")
    lio_updates = total("lio_joint_updates")
    image_times = [float(row["image_time"]) for row in rows if row.get("image_time")]
    result = {
        "run": str(args.run),
        "csv_files": files,
        "diagnostic_rows": len(rows),
        "active_frames": active,
        "vio_joint_updates_accumulated_over_rows": vio_updates,
        "lio_joint_updates_accumulated_over_rows": lio_updates,
        "image_span_s": max(image_times) - min(image_times) if image_times else None,
    }
    print(json.dumps(result, indent=2))

    if args.require_active and not (active > 0 and vio_updates > 0):
        raise SystemExit("augmented mode was requested but no active frame/VIO joint update was observed")
    if args.require_active and lio_updates == 0:
        raise SystemExit("augmented mode was active but no LIO joint update was observed in this segment")
    if args.require_inactive and active != 0:
        raise SystemExit(f"expected inactive augmented mode, observed {active} active frames")


if __name__ == "__main__":
    main()
