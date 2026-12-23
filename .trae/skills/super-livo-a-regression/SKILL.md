---
name: super-livo-a-regression
description: Evaluate Super-LIVO factor-A LIVO runs with frozen sweeps, PCD integrity, 4 mm wall metrics and multi-sweep consistency. Use for Bright A/B regression, replay comparison or ghosting diagnosis. Do not use for B/C/D algorithm changes, absolute ATE claims or unvalidated parameter tuning.
---

# Super-LIVO A regression

Keep evaluation separate from estimator changes. A visual score is not an ATE
measurement, and a short window is not a full-sequence result.

## Validity gate

Reject a run from algorithm comparison unless all of the following are recorded:

1. Exact sequence, bag/image timestamps, replay rate, `ROS_DOMAIN_ID <= 230`,
   launch file, parameter overrides, `enable_factors`, `use_factor_pose`,
   `inject`/`evaluate_only`, and FL2/A node ELF SHA-256.
2. `AMENT_PREFIX_PATH`, `CMAKE_PREFIX_PATH`, `PYTHONPATH` and `PATH` select the
   intended workspace. Assert the node executable prefix before launch.
3. No other replay owns the same domain. Never kill another agent's processes.
4. Full sequence completed and `super_livo_visual_a_colored.pcd` passes the
   payload checker: declared=read points, finite XYZ, expected 16-byte XYZRGB
   payload, no unexplained all-black RGB. Black points may be legitimate only
   when the dataset supports them.
5. The same successful sweep set is used for paired comparisons. Match
   `t_cloud` within 30 ms and require at least 100 newly colored points per sweep,
   or explicitly justify different thresholds. Report coverage and point count
   even when a common set is used.

Mark aborted, wrong-binary, wrong-factor-mode and domain-collision directories
as invalid. Do not delete or silently reuse them.

## Commands

Run through WSL from the repository or use absolute Linux paths:

```bash
python3 /home/ywj/slam_data/output/a_current_20261211/validate_stage_pcd.py \
  /path/to/super_livo_visual_a_colored.pcd

python3 /home/ywj/slam_data/output/a_current_20261211/intrawall_drift_evidence/freeze_evaluation_set.py
```

The freeze script currently names the stage24/26/27 comparison runs. For a new
comparison, copy it to the run's evidence directory and update `RUNS`; never
overwrite an existing frozen manifest without recording a new schema/version.

## Wall metrics

Use the same camera model, wall ROI and pixel scale. Existing comparable results
use `bright_wall_render_rgb.py --res 0.004`, not the script default 0.005.
Report `text_coverage`, `strong_edge_fraction`, point count and trajectory/path
statistics together. A lower edge fraction with materially lower coverage is
not an improvement.

For multi-sweep analysis, recover each point range from
`start = map_size_after - colored_points`, `end = map_size_after`. Verify every
range against the PCD count. Keep all repeated cross-frame points; evaluation
must not voxel-sample, spatially merge, deduplicate or hole-fill the source PCD.

## Evidence limits

- Source-image orange-to-orange self-projection is not independent accuracy:
  RGB selection and the target mask share color semantics. Label it constructive
  self-consistency unless correspondences come from independent features.
- Point-to-plane ICP cannot measure unconstrained wall-tangential slide.
- A plane-ray PnP or homography is not full 6-DoF ground truth. Fix extrinsic
  and image offset during local BA unless separately calibrated.
- `pre.tum` is IMU-origin; A `T_cloud` is LiDAR-origin. Apply `T_IL` before
  comparing positions.
- `/LIVO2/imu_propagate` is not automatically the internal per-point trajectory.
- Formal ESKF covariance excludes map bias, timing, extrinsic and association
  errors. Millimetre sigma does not bound centimetre ghosting.
- No absolute ATE claim without independent ground truth. Old monolith and
  cross-replay trajectories are references only.

## Local BA validity gates

Offline pose/feature attribution is invalid unless it records:

- Hessian association by `frame` and `pre.sorted_dedup.tum` timestamp. Do not
  assume `a_lio_input_trace.csv` and Hessian rows differ by exactly one init row.
- ESKF pose convention: right-multiplied local rotation, world translation,
  fixed camera-LiDAR extrinsic. Rotation sigma in degrees is
  `sqrt(Cq_rot)/lever`, where `q=[lever*theta,t]`.
- Target-independent point initialization for M2 and holdout evaluation. An
  all-view median X can leak the target ray even if the target UV is excluded
  from the optimizer.
- Visual-only robust weighting. Do not let a global robust loss downweight LIO
  or point priors. Preserve prior cross-correlation in the 2D whitening.
- One-to-one keypoint/UV use per source-target pair; multiple SIFT orientations
  at one corner must not count as independent observations.
- Both random observation holdout and whole-track holdout. Whole-image holdout
  requires enough linked tracks; otherwise report it as untested.
- Cross-target transfer for any claimed historical-frame correction. A good fit
  to the pair used for estimation, or opposite nearly equivalent A/B updates,
  is not source-pose attribution.
- Homography and plane-ray BA are not 6-DoF truth. Nominal-wall X variables are
  not raw LiDAR points or the actual voxel map; they cannot acquit deskew,
  per-scan deformation or map association.

## Reporting

Separate M0 baseline, M1 weak-pose, M2 feature/surface and M3 joint results.
Report training and held-out tracks/images, median/P90 reprojection error, track
length/inlier count, correction in wall normal/tangent/rotation coordinates,
coverage, points and repeat-replay variance. Do not adopt a correction that
improves training tracks but fails held-out views.

Update `/home/ywj/git/Super-LIVO/debug-intrawall-drift.md` with negative results
and invalid experiments. Keep production changes separate and individually
revertible. After every LIVO debugging round output a complete PCD under
`/home/ywj/slam_data/output`, with `split.rgb_voxel_size=0` and no spatial
dedup for colored/landmark output.
