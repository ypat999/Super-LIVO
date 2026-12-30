#!/usr/bin/env python3
"""Emit shell assignments for one bag from configs/manifest.json (+ bag duration)."""
import glob
import json
import os
import shlex
import sys

import yaml

ROOT = "/home/ywj/git/Super-LIVO"
MANIFEST = os.path.join(ROOT, "experiments/scripts/pcd_baseline/configs/manifest.json")


def _mcap_path(bag_dir):
    mcaps = sorted(glob.glob(os.path.join(bag_dir, "*.mcap")))
    return mcaps[0] if mcaps else None


def _has_rosbag_metadata(bag_dir):
    md_path = os.path.join(bag_dir, "metadata.yaml")
    try:
        with open(md_path, "r") as f:
            md = yaml.safe_load(f)
        return bool(md and md.get("rosbag2_bagfile_information"))
    except Exception:
        return False


def bag_duration(bag_dir):
    if _has_rosbag_metadata(bag_dir):
        with open(os.path.join(bag_dir, "metadata.yaml"), "r") as f:
            md = yaml.safe_load(f)
        dur = md["rosbag2_bagfile_information"]["duration"]["nanoseconds"]
        return float(dur) / 1e9
    mcap = _mcap_path(bag_dir)
    if mcap:
        from mcap.reader import make_reader
        with open(mcap, "rb") as f:
            s = make_reader(f).get_summary()
        return (s.statistics.message_end_time - s.statistics.message_start_time) / 1e9
    raise RuntimeError("no rosbag2 metadata.yaml and no .mcap in %s" % bag_dir)


def main():
    if len(sys.argv) < 3 or sys.argv[1] != "--shell":
        print("usage: bag_info.py --shell <key>", file=sys.stderr)
        return 2
    key = sys.argv[2]
    with open(MANIFEST) as f:
        manifest = json.load(f)
    bag = next((b for b in manifest if b["key"] == key), None)
    if bag is None:
        print("unknown bag key: %s" % key, file=sys.stderr)
        return 2
    dur = bag_duration(bag["bag_dir"])
    vals = {
        "KEY": bag["key"],
        "BAG_DIR": bag["bag_dir"],
        "IMG_TOPIC": bag["image_topic"],
        "LIDAR_TOPIC": bag["lidar_topic"],
        "IMU_TOPIC": bag["imu_topic"],
        "LIDAR_MSG": bag["lidar_msg"],
        "COMPRESSED_TOPIC": bag["compressed_topic"] or "",
        "LIO_BASE": bag["lio_base"],
        "A_CFG": bag["a_cfg"],
        "B_CFG": bag["b_cfg"],
        "FL2_CFG": bag["fl2_cfg"],
        "FL2_CAM_CFG": bag["fl2_cam_cfg"],
        "FL2_INTERVAL": str(bag["fl2_interval"]),
        "DEGENERATE": "1" if bag["degenerate"] else "0",
        "B_OFFLINE": "1" if bag.get("b_offline") else "0",
        "BAG_DURATION_SEC": "%.3f" % dur,
        "MCAP_FILE": ("" if _has_rosbag_metadata(bag["bag_dir"]) else (_mcap_path(bag["bag_dir"]) or "")),
        "EXPECT_W": str(bag["expect_w"]),
        "EXPECT_H": str(bag["expect_h"]),
    }
    for k, v in vals.items():
        print("%s=%s" % (k, shlex.quote(str(v))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
