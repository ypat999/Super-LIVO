#!/usr/bin/env python3
"""Compare E PCDs without voxelizing, merging or deduplicating the sources."""
import argparse
import json
from pathlib import Path

import numpy as np

try:
    from pypcd4 import PointCloud
except ImportError:
    PointCloud = None


def read_xyz(path):
    # E writes binary PCD with standard x/y/z fields. Open3D is optional; this
    # small parser also handles the E record layout when pypcd4 is unavailable.
    data = Path(path).read_bytes()
    header_end = 0
    fields = []
    sizes = []
    points = 0
    offset = 0
    while True:
        end = data.index(b"\n", header_end)
        line = data[header_end:end].decode("ascii", "replace").strip()
        header_end = end + 1
        if line.startswith("FIELDS"):
            fields = line.split()[1:]
        elif line.startswith("SIZE"):
            sizes = [int(x) for x in line.split()[1:]]
        elif line.startswith("POINTS"):
            points = int(line.split()[1])
        elif line.startswith("DATA"):
            if line.split()[1] != "binary":
                raise ValueError("Only binary PCD is supported by the fallback parser")
            offset = header_end
            break
    if not points:
        return np.empty((0, 3))
    if PointCloud is not None:
        pc = PointCloud.from_path(path)
        arr = pc.numpy()
        return np.column_stack([arr["x"], arr["y"], arr["z"]])
    stride = sum(sizes)
    dtype = np.dtype({
        "names": fields,
        "formats": [("<f4" if s == 4 else "<f8" if s == 8 else "u1") for s in sizes],
        "offsets": np.cumsum([0] + sizes[:-1]).tolist(),
        "itemsize": stride,
    })
    arr = np.frombuffer(data, dtype=dtype, count=points, offset=offset)
    return np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("source")
    ap.add_argument("reference")
    ap.add_argument("--output")
    ap.add_argument("--max-points", type=int, default=200000,
                    help="Evaluation-only random sample; never modifies exported PCD")
    ap.add_argument("--seed", type=int, default=276,
                    help="Deterministic evaluation sampling seed")
    ap.add_argument("--reference-profile", default="unspecified",
                    choices=["unspecified", "retail_fl2_map"])
    ap.add_argument("--estimation-provenance", default="unclassified",
                    help="e.g. independent_lio, fl2_v2_used_for_reconstruction, fl2_v2_anchor")
    ap.add_argument("--repeat-label", help="optional run identifier for repeated-run aggregation")
    args = ap.parse_args()
    src, ref = read_xyz(args.source), read_xyz(args.reference)
    if not len(src) or not len(ref):
        raise SystemExit("Empty source/reference cloud")
    if len(src) > args.max_points:
        idx = np.random.default_rng(args.seed).choice(len(src), args.max_points, replace=False)
        idx.sort()
    else:
        idx = np.arange(len(src))
    a = src[idx]
    # Evaluation-only nearest-neighbor statistics require scipy or scikit-learn.
    try:
        from scipy.spatial import cKDTree
        d, _ = cKDTree(ref).query(a, workers=1)
    except ImportError:
        raise SystemExit("Install scipy for nearest-neighbor comparison, or use existing rtk_pcdev.py")
    same_source = args.estimation_provenance in {
        "fl2_v2_used_for_reconstruction", "fl2_v2_anchor", "fl2_v2_identical"
    }
    result = {
        "source": str(args.source), "reference": str(args.reference),
        "reference_profile": args.reference_profile,
        "reference_kind": "user_designated_FL2_working_map_truth"
                          if args.reference_profile == "retail_fl2_map" else "unspecified_reference",
        "estimation_provenance": args.estimation_provenance,
        "same_fl2_v2_dependency": same_source,
        "source_points": len(src), "reference_points": len(ref),
        "evaluated_points": len(a), "evaluation_seed": args.seed,
        "source_voxelized_for_export": False,
        "evaluation_sampling_only": True,
        "distance_mean_m": float(np.mean(d)),
        "distance_median_m": float(np.median(d)),
        "distance_p90_m": float(np.percentile(d, 90)),
        "distance_p95_m": float(np.percentile(d, 95)),
        "distance_p99_m": float(np.percentile(d, 99)),
        "distance_gt5cm_fraction": float(np.mean(d > 0.05)),
        "note": (
            "NN mixes density, coverage and missing surfaces and cannot measure "
            "tangential slide. " +
            ("The evaluated map uses FL2 v2; this is same-reference consistency, "
             "not independent per-point truth." if same_source else
             "FL2 is the user-designated working map GT, not an external survey; "
             "this remains nearest-neighbor consistency rather than a complete "
             "six-degree-of-freedom per-point error.")
        ),
    }
    if args.repeat_label:
        result["repeat_label"] = args.repeat_label
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.output:
        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
