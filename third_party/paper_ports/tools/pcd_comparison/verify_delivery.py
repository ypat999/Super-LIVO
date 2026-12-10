#!/usr/bin/env python3
"""Read back generated PCD/HTML artifacts and check archived metric consistency."""
import argparse
import json
from pathlib import Path

import open3d as o3d


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", required=True)
    args = parser.parse_args()
    root = Path(args.root)
    report = {"root": str(root), "pcd": [], "html": []}

    # Quarantined invalid runs are intentionally excluded from valid delivery.
    paths = [p for p in sorted(root.rglob("*.pcd"))
             if "invalid_inactive_aug" not in p.parts]
    for path in paths:
        cloud = o3d.io.read_point_cloud(str(path))
        n = len(cloud.points)
        colors = len(cloud.colors)
        assert n > 0, path
        assert colors in (0, n), (path, n, colors)
        report["pcd"].append({
            "file": str(path.relative_to(root)),
            "points": n,
            "colored": colors == n,
        })

    for path in sorted(root.rglob("*.html")):
        if "invalid_inactive_aug" in path.parts:
            continue
        text = path.read_text(encoding="utf-8")
        assert "__DATA__" not in text and "__TITLE__" not in text
        assert "const DATA=" in text and "WebGL" in text
        report["html"].append({
            "file": str(path.relative_to(root)),
            "bytes": path.stat().st_size,
        })

    metrics_path = root / "fl2/distance_metrics.json"
    if metrics_path.is_file():
        metrics = json.loads(metrics_path.read_text())
        assert set(metrics["pairs"]) == {"port_off"}, (
            "current verified FL2 metrics must not include coverage-mismatched aug")
        for variant, pair in metrics["pairs"].items():
            expected = pair["variant_points"]
            actual = next(
                x["points"] for x in report["pcd"]
                if x["file"] == f"fl2/{variant}_map.pcd")
            assert expected == actual, (variant, expected, actual)

    identity_path = root / "superlio/identity_metrics.json"
    if identity_path.is_file():
        identity = json.loads(identity_path.read_text())
        assert all(v["byte_identical"] and v["xyz_exactly_identical"]
                   for v in identity["runs"].values())

    report["status"] = "passed"
    (root / "delivery_verification.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({"status": report["status"],
                      "pcd_count": len(report["pcd"]),
                      "html_count": len(report["html"])}, indent=2))


if __name__ == "__main__":
    main()
