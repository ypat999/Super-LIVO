#!/usr/bin/env python3
"""Compare TUM trajectories with explicit FL2 truth/provenance semantics."""
import argparse
import json
import sys
from pathlib import Path

from trajectory_metrics import evaluate, evaluate_loop_residuals, read_tum


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("estimated")
    ap.add_argument("reference")
    ap.add_argument("--max-dt", type=float, default=0.05)
    ap.add_argument("--output")
    ap.add_argument("--allow-se3", action="store_true",
                    help="Only rigid SE3 alignment; scale remains fixed")
    ap.add_argument("--rpe-delta", type=float, default=1.0)
    ap.add_argument("--reference-profile", default="unspecified",
                    choices=["unspecified", "retail_fl2_v2"])
    ap.add_argument("--estimation-provenance", default="unclassified",
                    help="e.g. independent_lio, fl2_v2_used_for_reconstruction, fl2_v2_anchor")
    ap.add_argument("--repeat-label", help="optional run identifier for repeated-run aggregation")
    ap.add_argument("--loops", help="optional verified loops JSON for relative residuals")
    args = ap.parse_args()
    est = read_tum(args.estimated)
    ref = read_tum(args.reference)
    result = evaluate(est, ref, max_dt=args.max_dt, allow_se3=args.allow_se3,
                      rpe_delta_s=args.rpe_delta,
                      reference_profile=args.reference_profile,
                      estimation_provenance=args.estimation_provenance)
    if args.loops:
        result["loop_residuals"] = evaluate_loop_residuals(est, args.loops)
    result["estimated"] = str(args.estimated)
    result["reference"] = str(args.reference)
    if args.repeat_label:
        result["repeat_label"] = args.repeat_label
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.output:
        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError) as exc:
        print(f"trajectory evaluation error: {exc}", file=sys.stderr)
        raise SystemExit(2)
