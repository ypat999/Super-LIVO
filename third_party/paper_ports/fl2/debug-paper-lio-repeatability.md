# Debug session: paper-lio-repeatability

- status: investigating
- opened: 2026-12-12
- project root: `/home/ywj/git/Super-LIVO/third_party/paper_ports/fl2`
- evidence dir: `/tmp/paper_ports/debug_evidence_paper-lio-repeatability`
- local evidence: existing node logs and future `[RS-DBG-PAPER-LIO]` structured records in `node.log`.
- paper basis: FAST-LIVO2, arXiv:2408.14035, sections IV-B Scan Recombination, IV-C Propagation, IV-D Sequential Update, V Local Mapping, VI-A Point-to-plane model, VI-B LiDAR noise with beam divergence.
- constraints: instrumentation first; no logic changes before evidence; do not modify original third_party sources, solutions A/B/C/D, colorizer or unrelated user changes.

## Problem and prior evidence

- Guard adjacent-input-gap fix reduced false skips; IMU coverage and effective point counts were normal.
- Two post-fix full runs A/B share 1,339 timestamps but differ by mean 0.0664 m, p95 0.1575 m, max 0.1753 m. This is run-to-run variability, not proven inaccuracy.
- A had slow ICP timing (p95 ~216 ms), B did not (p95 ~38 ms). No controlled thread/scheduling comparison yet.

## Hypotheses

| ID | Hypothesis | Paper anchor | Evidence needed | Status |
|---|---|---|---|---|
| P1 | Actual scan grouping/splitting differs from paper scan recombination and across runs, changing the point set assigned to each image/LIO update. | IV-B, Fig. 4 | Per image/lio time: consumed headers, cur/next point counts, point time extents, overlap and duplicate source ranges; compare A/B at same timestamps. | INCONCLUSIVE; input-driven grouping, scheduling can change init/skips |
| P2 | Point-to-plane residual, Jacobian or variance deviates from paper equations and amplifies small association differences. | VI-A/VI-B, Eq. (19)-(20) | Exact equation-to-code audit; selected point residual/normal/covariance and H columns at same frame/iteration. | INCONCLUSIVE; fixed noise model confirmed, beam term absent in port/upstream |
| P3 | Iterated Kalman update differs from paper prior/current-mean semantics or convergence sequence. | IV-D, Eq. (11), Algorithm 1 | Per iteration: propagated mean, current mean, prior error, dx, H, residual, P and accepted/rejected status on a reproducible frame. | STATIC_MATCH for legacy 19D; no equation discrepancy proven |
| P4 | OpenMP matching or map mutation introduces nondeterministic associations. | V-B and implementation audit | Shared-object audit; deterministic ordered per-point outputs under 1 vs fixed threads; thread-count A/B with same input grouping. | INCONCLUSIVE; per-index writes and ordered final list found, no shared result race proven |
| P5 | Guard evaluates IMU coverage with a stale synchronization timestamp during initialization, causing different first-map updates across runs. | Not a paper mechanism; IV-C propagation interval | Compare pre-process guard window with actual `ImuProcess::prop_beg_time`; rerun same segment twice after using the real propagation origin and disabling only inapplicable init checks. | FIX_VERIFIED_SHORT; full-bag effect pending |

## Progress

- 2026-12-12: session initialized. No business logic changes yet.
- Equation audit: `solution = K_1*HTz + vec - G*vec` implements Eq. (11), with `vec = x_prior - x_kappa`, `G=KH`, fixed prior covariance during iterations and covariance update after convergence. Point-to-plane residual uses unscaled plane normal consistently in `z` and `H`; `J_nq` includes plane center/normal uncertainty. No proven P3 discrepancy.
- Paper VI-B Eq. (20) beam-divergence term `d(cos(phi)/cos(theta+phi) - cos(phi)/cos(theta-phi))` is not present. `calcBodyCov` uses fixed `dept_err^2` along the bearing plus `sin(beam_err)^2` bearing covariance. Current upstream FAST-LIVO2 main and the local original have the same model. This is a paper-completeness gap, not an explanation for A/B run variation because it is common to both runs. Do not change it concurrently with the repeatability fix.
- Earliest A/B divergence was the first common LIO time `946685437.899828`: position difference 0.032500 m. A had already updated the map at `946685437.799984`; B skipped that update. B's guard logged `imu_head_ms=201.463`, but initialization had not run normal propagation and `LidarMeasures.last_lio_update_time` remained at the old initial header. `ImuProcess::last_prop_end_time` is the actual propagation origin and is NaN until initialization finishes.
- Minimal fix in `LIVMapper`: coverage guard applies only when `!p_imu->imu_need_init && p_imu->hasLastPropagationEnd()`, and uses `p_imu->lastPropagationEnd()` captured before `Process2`. Header-gap guard, 200 ms threshold, 30 ms IMU threshold, consecutive-skip safety valve, scan recombination and IEKF are unchanged. Added `lidarImuCoverageGuardApplicable` and three synthetic checks in `rs_imu_propagation_test`.
- Build and FL2 CTest: 6/6 passed. Short runs C/D at 0.25x, 45 s timeout: `node_rc=0`, no guard skips. C vs A over 107 common poses: mean/median/P95/max 0.000588/0.000462/0.001214/0.004723 m. D vs C over 108 common poses: mean/max 0.000339/0.001385 m. This verifies removal of the initial centimetre-level branch on the short segment, not full-bag reproducibility or accuracy.
- Remaining initialization variability: scheduling changes how many IMU samples are accumulated before `MAX_INI_COUNT`; C/D gravity means differ slightly (`0.1291,0.1163,-9.8085` vs `0.1301,0.1193,-9.8084`). Do not alter initialization without full-bag evidence that this branch amplifies into the later divergence.
- Full post-fix C: `/tmp/paper_ports/debug_evidence_paper-lio-repeatability/guard_origin_fix_full/port_off`, play/node rc=0, 1,352 poses/map updates, zero guard skips and zero solve failures/non-finite. Raw PCD 8,732,095 points, SHA256 `c534e8511f37cc6aba10b33a2e21c0b71f3d5b4a21cec4852018266da1b5ce19`.
- Full repeat D: `/tmp/paper_ports/debug_evidence_paper-lio-repeatability/guard_origin_fix_full_repeat/port_off`, play/node rc=0, 1,352 poses/map updates, zero guard skips and zero solve failures/non-finite. Raw PCD SHA256 `551c047bdd3eba9b220de5f9d97a31886537117e83f86b965ce7469316e232a2`.
- Final C/D over all 1,352 common timestamps: mean/median/P95/max position difference 0.008374/0.008160/0.016818/0.036281 m. C vs A: 0.015549/0.010737/0.036472/0.100574 m over 1,340. C vs B: 0.054970/0.044463/0.123046/0.130418 m over 1,351. This is improved repeatability, not deterministic equivalence or accuracy evidence.
- C had 3 IMU loop-back lines; D had none. A had 2 IMU-jump and 221 loop-back lines, so its largest divergence cannot be assigned solely to the guard fix. C/D initialization callback comparison found one extra IMU at `946685437.545941` in C before init completion; both last_imu values were `946685437.795962`, with slightly different gravity means. Controlled same-IMU-set replay or pre-downsample point/prior hashing is the next unresolved test.
- Structured full-run metrics: `/tmp/paper_ports/debug_evidence_paper-lio-repeatability/full_comparison.json`. PCDs and poses copied under `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/guard_origin_fix_full/`.
