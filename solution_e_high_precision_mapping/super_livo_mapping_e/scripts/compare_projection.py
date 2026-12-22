#!/usr/bin/env python3
"""Report fixed-track reprojection errors from a CSV: kf,u,v,pred_u,pred_v,train."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        split = "train" if str(row.get("train", "1")) not in ("0", "false", "False") else "holdout"
        du = float(row["pred_u"]) - float(row["u"])
        dv = float(row["pred_v"]) - float(row["v"])
        if np.isfinite([du, dv]).all():
            groups[split].append(np.hypot(du, dv))
    result = {}
    for split, values in groups.items():
        a = np.asarray(values)
        result[split] = {
            "observations": len(a),
            "rmse_px": float(np.sqrt(np.mean(a * a))),
            "median_px": float(np.median(a)),
            "p90_px": float(np.percentile(a, 90)),
        }
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--output")
    args = ap.parse_args()
    with open(args.csv, newline="") as f:
        result = summarize(list(csv.DictReader(f)))
    text = json.dumps(result, indent=2)
    if args.output:
        Path(args.output).write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
