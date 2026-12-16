#!/usr/bin/env python3
"""Run the synthetic BA/PCD chain and audit its known-truth evidence.

This driver does not call ROS or read a bag. The C++ synthetic scene has one
plane and monocular landmarks, so a lower overall RMSE is not required in
unobserved gauge/tangential directions. The gate checks only what this scene
can support: solver execution, exact source retention, finite full PCDs and
valid trajectory evaluation, plus explicit per-axis recovery diagnostics.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import audit_colored_pcd as audit  # noqa: E402
from trajectory_metrics import evaluate, read_tum  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", required=True, help="path to e_mapping")
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--run", default="synthetic_regression")
    parser.add_argument("--keyframes", type=int, default=8)
    parser.add_argument("--perturb-trans", type=float, default=0.03)
    parser.add_argument("--perturb-rot-deg", type=float, default=0.5)
    parser.add_argument("--skip-trajectory-eval", action="store_true",
                        help="reserved for debugging; normal runs must evaluate truth")
    args = parser.parse_args()
    if args.keyframes < 3:
        parser.error("--keyframes must be >= 3")
    root = Path(args.output_root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    run_dir = root / "synthetic" / "e02_pose_recovery" / args.run
    if run_dir.exists():
        print(f"refusing to overwrite existing run: {run_dir}", file=sys.stderr)
        return 2

    command = [
        str(Path(args.binary).resolve()), "synthetic",
        "--output", str(root), "--dataset", "synthetic", "--run", args.run,
        "--keyframes", str(args.keyframes),
        "--perturb-trans", str(args.perturb_trans),
        "--perturb-rot-deg", str(args.perturb_rot_deg),
    ]
    env = os.environ.copy()
    build_dir = str(Path(args.binary).resolve().parent)
    env["LD_LIBRARY_PATH"] = build_dir + os.pathsep + env.get("LD_LIBRARY_PATH", "")
    log_path = root / f"{args.run}_e_mapping.log"
    with log_path.open("w", encoding="utf-8") as log:
        completed = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                                  text=True, env=env, check=False)
    # e_mapping returns 4 when final overall RMSE does not decrease. That is a
    # scientific result for this partially observable scene, not a pipeline
    # failure. Other nonzero statuses still abort the audit chain.
    if completed.returncode not in (0, 4):
        print(f"synthetic command failed rc={completed.returncode}; see {log_path}",
              file=sys.stderr)
        return completed.returncode
    if not run_dir.is_dir():
        print(f"synthetic command produced no run directory: {run_dir}", file=sys.stderr)
        return 2

    maps = run_dir / "maps"
    initial = maps / "initial_geometry.pcd"
    optimized = maps / "optimized_geometry.pcd"
    report = audit.audit_pcd(initial)
    optimized_report = audit.audit_pcd(optimized)
    comparison = audit.compare_source_order(initial, optimized)
    displacement = audit.compare_xyz_displacements(initial, optimized)
    report.update({
        "schema": audit.SCHEMA,
        "initial_optimized_comparison": comparison,
        "optimized": {
            "path": str(optimized.resolve()),
            "sha256": optimized_report["sha256"],
            "point_count": optimized_report["point_count"],
            "finite_xyz_count": optimized_report["finite_xyz_count"],
        },
        "xyz_displacement": displacement,
    })
    audit_path = run_dir / "evaluation" / "pcd_full_source_audit.json"
    audit_path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n",
                          encoding="utf-8")

    truth_path = run_dir / "trajectory" / "truth.tum"
    initial_path = run_dir / "trajectory" / "initial.tum"
    optimized_path = run_dir / "trajectory" / "optimized.tum"
    if not args.skip_trajectory_eval:
        truth = read_tum(truth_path)
        metrics = {}
        for name, path in (("initial", initial_path), ("optimized", optimized_path)):
            result = evaluate(read_tum(path), truth, max_dt=1e-6,
                              reference_profile="synthetic_known_truth",
                              estimation_provenance="synthetic_generated_observations")
            result["estimated"] = str(path)
            result["reference"] = str(truth_path)
            metrics[name] = result
        trajectory_path = run_dir / "evaluation" / "trajectory_vs_truth.json"
        trajectory_path.write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n",
                                   encoding="utf-8")
    else:
        metrics = None
        trajectory_path = None

    recovery_path = run_dir / "evaluation" / "recovery.json"
    recovery = json.loads(recovery_path.read_text(encoding="utf-8"))
    gates = {
        "synthetic_process_completed": True,
        "report_ok": bool(recovery.get("report_ok")),
        "trajectory_files_present": all(p.is_file() for p in
                                        (truth_path, initial_path, optimized_path)),
        "pcd_source_order_exact": bool(comparison["match"]),
        "all_initial_xyz_finite": report["finite_xyz_count"] == report["point_count"],
        "all_optimized_xyz_finite": (
            optimized_report["finite_xyz_count"] == optimized_report["point_count"]),
        "no_delivery_downsampling": (
            report["contract"]["voxel_downsample"] == 0 and
            report["contract"]["rgb_voxel_size"] == 0 and
            report["contract"]["spatial_dedup"] is False),
        "trajectory_truth_evaluated": metrics is not None,
    }
    # Overall RMSE improvement is recorded but deliberately not a global gate:
    # this one-wall/monocular scene has unobservable directions. Per-frame and
    # per-axis values remain in recovery.json for mathematical recovery tests.
    gates["overall_rmse_decreased_observed_not_required"] = (
        recovery["optimized_position_rmse"] < recovery["initial_position_rmse"])
    pipeline_passed = all(value for key, value in gates.items()
                          if key != "overall_rmse_decreased_observed_not_required")
    summary = {
        "schema": "e_synthetic_end_to_end/v1",
        "run": args.run,
        "run_dir": str(run_dir),
        "command_return_code": completed.returncode,
        "gates": gates,
        "pipeline_passed": pipeline_passed,
        "accuracy_acceptance_passed": False,
        "accuracy_note": (
            "Known-truth diagnostics are valid for this synthetic scene, but "
            "pipeline_passed is not full 6-DoF/real-data accuracy acceptance. "
            "Overall RMSE decrease is observed separately because gauge and "
            "tangential directions are not fully observable."
        ),
        "initial_position_rmse_m": recovery["initial_position_rmse"],
        "optimized_position_rmse_m": recovery["optimized_position_rmse"],
        "initial_rotation_rmse_deg": recovery["initial_rotation_rmse_deg"],
        "optimized_rotation_rmse_deg": recovery["optimized_rotation_rmse_deg"],
        "pcd_points_per_cloud": report["point_count"],
        "source_keys_compared": comparison["points_compared"],
        "audit": str(audit_path),
        "trajectory_evaluation": str(trajectory_path) if trajectory_path else None,
        "log": str(log_path),
    }
    summary_path = run_dir / "evaluation" / "end_to_end_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n",
                            encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if pipeline_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
