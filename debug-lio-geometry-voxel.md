# Debug Session: lio-geometry-voxel
- **Status**: [OPEN]
- **progress_status**: collecting
- **Issue**: SuperLIO + FL2 VIO colored point cloud appears geometrically less accurate than the original complete FAST-LIVO2 despite using the same VIO implementation. User suspects SuperLIO voxel smoothing/downsampling; test 0.1 or disable smoothing.
- **Evidence Source**: existing ROS/node logs plus PCD/trajectory comparison; HTTP probe optional
- **Evidence Directory**: /tmp/super-livo-debug/lio-geometry-voxel
- **Debug Server**: not started
- **Log File**: /tmp/super-livo-debug/lio-geometry-voxel (run logs under /home/ywj/slam_data/output)

## Reproduction Steps
1. Use Retail_Street bag and current D composition with SuperLIO LIO and FL2 proxy VIO.
2. Compare against complete FL2 LIO+VIO and official `retail_street_livo_rgb_v2.pcd`.
3. Record LIO filter/voxel settings, per-frame point counts, trajectory and geometry residuals.
4. Change one LIO variable at a time (0.1 m scan voxel, then map smoothing switch if present) and repeat comparable playback.

## Hypotheses & Verification
| ID | Hypothesis | Likelihood | Effort | Evidence |
|----|------------|------------|--------|----------|
| A | SuperLIO scan/map voxel or point cap smooths/removes geometric constraints and causes blur | High | Low | REJECTED as the main VIO divergence; 0.1 m was already current. Disabling it left LIO path/end nearly unchanged and only reduced VIO path 36.8→29.1 m at 39 s. It can still affect local geometry/performance. |
| B | SuperLIO pose/time/external-covariance differences propagate through the shared VIO | High | Medium | CONFIRMED for covariance: `auto P=GetCov().cast<double>()` retained a lazy expression over a dead temporary. Direct GetCov was valid; cached/serialized P was corrupt. Pose/time errors remain unquantified. |
| C | Dense cloud coordinate, extrinsics, or motion distortion causes blur independent of map voxel | Medium | Medium | INCONCLUSIVE; full colored geometry comparison pending after covariance fix. |
| D | Reference PCD uses different filtering/voxelization, making apparent precision incomparable | Medium | Low | INCONCLUSIVE; official PCD is 18,893,454 points/16-byte binary, but its raw-map filtering and coordinate conventions are not yet matched. |
| E | External pose observation/covariance update changes VIO optimization and geometry | Medium | Medium | CONFIRMED as an amplifier before the fix: invalid P forced `0.01I` pose prior; valid Super P is ~1e-7 rot / 1e-6 pos. Post-fix full-run improvement pending. |

## Log Evidence
- `super_voxel01_004720`: at ~39 s, LIO path 18.04 m, VIO path 36.80 m and max step 1.127 m; 22 updates, median dr/dp 0.00958 rad / 0.061 m. Super P rejected (`min_eig=0`), fallback `0.01I`.
- `super_novoxel_004959`: `enable_downsample=false`; LIO end changed only [-6.325,-4.598,1.004] → [-6.321,-4.598,1.002], VIO path 29.07 m. VIO gap/no-pose worsened.
- `fl2_proxy_005311`: FL2 LIO+same proxy VIO, VIO path 17.87 m vs LIO 17.98 m; median dr/dp 0.00265 rad / 0.0156 m.
- `super_voxel01_010953`: direct `GetCov()` valid: float, 18x18, diag ~1.24e-7 / 1.18e-6; cached `.cast<double>()` corrupt: 1e-45 etc.
- `super_voxel01_011234`: explicit owning conversion; `superlio_18x18_pose_mapped` accepted. At 13.3 s LIO path 1.506 m, VIO 1.415 m, max VIO step 0.0723 m; median dr/dp 0.000295 rad / 0.0032 m.
- Fix: `materializeCovarianceDouble()` returns an owned MatrixXd; applied to D and C and B's same pattern. D ESKF test checks all 324 entries.

## Verification Conclusion
The confirmed code defect was the dangling lazy float-to-double covariance expression. After materializing an owned MatrixXd, Super P is accepted by FL2 and the previous VIO runaway disappears in stable runs. A second semantic correction keeps RGB scan geometry in each scan's LIO world pose by default (`rgb_geometry_pose=lio`), matching native FL2; `vio` remains experimental.

The voxel hypothesis was NOT established as the main root cause. Retail already uses `voxel_fliter_size=0.1`, not 0.5. Disabling scan downsample barely changed LIO trajectory and worsened throughput. IVox `rep_mode=1` selects real representative points instead of incremental means, but repeated full runs varied more across playback timing than across rep_mode: mean run `vio_rgb_f3mean_full2_022158` had ATE median 0.0390 m and plane residual median 0.0469 m; representative run `vio_rgb_f3rep_full_021654` had 0.0815 m and 0.0419 m. Super-only plane residual median was 0.0437 m. Local thickness was 0.0353/0.0364/0.0357 m respectively vs official 0.0339 m. No default change to `rep_mode`, `voxel_fliter_size`, `filter_rate`, or `vox_resolution` is justified by this evidence.

Remaining accuracy gap is more likely Super's different LIO trajectory/plane/noise model plus playback drops and residual timing/extrinsic error. These are INCONCLUSIVE and require frame-level plane residual and time-offset experiments.

## Final Evidence Gate
- **Evidence Sources**: `/home/ywj/slam_data/output/lio_geometry_voxel/`, `/home/ywj/slam_data/output/superlio_fl2_rgb/super_raw_slow_000603/`, official PCD/trajectory, D/C tests.
- **progress_status**: analyzed
- **Hypothesis Conclusions**: A REJECTED as primary cause; B CONFIRMED for covariance corruption, residual pose/time INCONCLUSIVE; C INCONCLUSIVE for remaining blur but dense Super-only geometry is close; D CONFIRMED as a comparability issue (point density/voxel/coverage differ), metrics normalized to 10 cm; E CONFIRMED that bad P distorted VIO, but not the remaining LIO-vs-FL2 gap.
