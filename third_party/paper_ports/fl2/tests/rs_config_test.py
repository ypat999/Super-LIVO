#!/usr/bin/env python3
"""Validate FL2 RS presets without ROS or a camera."""
import copy
import glob
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(os.path.dirname(HERE), "config")
BASE = os.path.join(CONFIG, "fastlivo2_mid360_hik.yaml")
EXPECTED = {
    "enable", "query_enable", "residual_enable", "map_create_enable",
    "reference_warp_enable", "color_enable", "augmented",
    "readout_time_sec", "base_row_s", "kmax", "theta_tol_deg", "d_tol_m",
    "dt_min_sec", "projection_max_iterations", "projection_tol_px",
    "diagnostic_enable", "diagnostic_dir",
}


def parameters(path):
    with open(path, "r", encoding="utf-8") as stream:
        doc = yaml.safe_load(stream)
    return doc["/**"]["ros__parameters"]


def main():
    base = parameters(BASE)
    assert EXPECTED <= set(base["rs_trajectory"]), "missing baseline RS keys"
    for key in ("enable", "query_enable", "residual_enable",
                "map_create_enable", "reference_warp_enable",
                "color_enable", "augmented"):
        assert base["rs_trajectory"][key] is False, (
            f"experimental RS path must be off by default: {key}")
    assert base["rs_trajectory"]["readout_time_sec"] == 0.0

    for path in sorted(glob.glob(os.path.join(CONFIG, "rs_trajectory_*.yaml"))):
        overlay = parameters(path)
        assert set(overlay) == {"rs_trajectory"}, (path, "overlay changes non-RS keys")
        # Overlays may be partial: ROS/node defaults and the main YAML supply
        # omitted keys. They must not contain misspelled or unknown keys.
        assert set(overlay["rs_trajectory"]) <= EXPECTED, (path, "unknown RS keys")
        merged = copy.deepcopy(base)
        merged["rs_trajectory"].update(overlay["rs_trajectory"])
        for key in base:
            if key != "rs_trajectory":
                assert merged[key] == base[key], (path, key)
        assert merged["rs_trajectory"]["readout_time_sec"] == 0.0, (
            path, "preset must not invent an unmeasured camera readout")
        if overlay["rs_trajectory"].get("augmented", False):
            feasible = (
                merged["rs_trajectory"].get("enable", False)
                and merged["rs_trajectory"].get("residual_enable", False)
                and merged["rs_trajectory"].get("readout_time_sec", 0.0) > 0.0
                and merged["rs_trajectory"].get("kmax", 0) > 0
            )
            if not feasible:
                assert "blocked" in os.path.basename(path), (
                    path, "infeasible augmented preset must be named blocked")

    print("FL2 RS YAML presets valid; non-RS parameters unchanged")
    return 0


if __name__ == "__main__":
    sys.exit(main())
