# Paper Ports 未完成机制补齐与验证 - 实施计划

## Task 1: 固定基线、复现现状并建立快速验证入口
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 记录当前 FL2/Super-LIO 源码 diff、二进制 SHA、构建命令和现有测试；保存 Retail 139 崩溃的最小复现与日志。
  - 增加或整理仅位于 `/tmp` 或 paper port `tools/` 的一键构建/测试入口，确保 ROS 与消息库运行环境完整。
  - 为后续默认关闭对照保存当前 GS/19D 输出或合成基线；不得覆盖已有实验结果。
- **Acceptance Criteria Addressed**: AC-5, AC-7, AC-9
- **Test Requirements**:
  - `rule` TR-1.1: 两端增量构建和现有 CTest 命令可重复执行，退出码与环境依赖有记录；证据为命令日志。
  - `rule` TR-1.2: Retail 139 至少有一次带节点日志、退出码和复现命令的记录；证据为 `run_result.txt` 与崩溃日志。
  - `rule` TR-1.3: 后续对照使用的源文件、二进制和配置可由 SHA 唯一识别；证据为 provenance JSON。
- **Completion Evidence (2026-12-09)**:
  - `/tmp/paper_ports/completion_20261209/baseline.txt` records root HEAD and both pre-change binary SHA-256 values; `pre_change.diff` was zero for the two paper-port trees.
  - Existing commands: FL2 `ctest --test-dir /home/ywj/git/Super-LIVO/third_party/paper_ports/fl2/port_build --output-on-failure -R '^rs_'` was 3/3; Super-LIO required both ROS and `/tmp/paper_ports/superlio/install/setup.bash`, then 3/3 at baseline.
  - Retail current-binary full bag: 1021 frame diagnostics, 1020 nonzero pose corrections, 4360 outer iterations / 3827 accepted, `augmented_active=0`, `node_rc=139`; original/port/row variants had previously shown 139, so this is not attributed solely to RS row. Root cause remains open under Task 6.
  - Later builds use `/tmp/paper_ports/completion_20261209/fl2_build`; final provenance must be refreshed after all edits.

## Task 2: 实现有界增广状态视图与完整协方差原语
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 `rs_augmented` 模块中定义 19D base + 最多 `6*Kmax` clone 的索引、名义位姿、时间戳、有效性和 Eigen 动态矩阵视图。
  - 将现有 append/propagate/joint update/marginalize 函数统一到同一块顺序和旋转右扰动约定，补充对称化、有限性、正定性/特征检查与失败回退。
  - 提供从联合增量写回 base 与 clone 名义位姿、从旧状态恢复全部块的窄接口；默认关闭时不分配增广矩阵。
- **Acceptance Criteria Addressed**: AC-1, AC-5
- **Test Requirements**:
  - `rule` TR-2.1: 已知小规模 P/F/Q/H/R 的初始化、传播、Joseph 更新和边缘化与独立参考实现一致，测试给出容差和最大误差。
  - `rule` TR-2.2: 覆盖 0 个、1 个、达到上限、重复/非法索引、非有限、奇异和非对称输入；失败返回 false 且不污染输入。
  - `rule` TR-2.3: 增量应用/回滚覆盖 SO(3) 右扰动和位置块，base 的 19D 布局保持不变。
- **Completion Evidence (2026-12-09)**:
  - `rs_augmented.h/.cpp` now define ordered base+6D clones, bounded capacity, prior nominals, append/propagate/MAP update/apply/restore/marginalize and counters.
  - `rs_augmented_runtime_test` checks capacity, duplicate/invalid indices, F/Q cross blocks, clone-only observation coupling into base, independent gain reference, SO(3)/position application, marginalization, asymmetric/NaN/negative covariance and exactly correlated singular clones. It passes with all RS tests: 4/4 CTest, 0.10 s.
  - The update uses positive-range whitening and `n<=115` normal equations, not `P^-1` or an `m x m` measurement matrix. This is a linearized MAP update, not proof of nonlinear consistency.
  - Fixed an actual append-index/out-of-bounds bug and an incorrect reference assumption found by these tests. Online lifecycle evidence remains under Task 3.

## Task 3: 将 clone 接入 IMU 曝光区间与跨帧生命周期
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在 `ImuProcess::UndistortPcl`/前向传播可用的 IMU 位姿序列中按 knot 时间创建或查询 clone，保存真实时间戳和名义 R/p。
  - 每一步用同一个 F/Q 同步传播 `P_II/P_IC`，frozen clone 的 `P_CC` 按既定模型保持；明确 knot 间插值与冻结近似。
  - 在 Process2 新 scan、Reset、IMU 初始化、重定位和帧末按策略清理/边缘化 clone；图像空帧和异常帧不得遗留旧块。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 合成 IMU 序列中 clone 时刻落在曝光区间，R/p 与该时刻传播轨迹一致；越界时间被拒绝或按显式端点规则处理。
  - `rule` TR-3.2: 连续传播后 base/clone 块尺寸、对称性和 cross-covariance 符合 F 传播；Reset/跨帧后无陈旧 clone。
  - `rule` TR-3.3: 真实短袋 CSV 中 clone 数、有效时间戳、传播次数和清理次数可核对，`active` 不再只因参数开启而为 0。
- **Evidence / Known Approximation (2026-12-10)**:
  - Online Retail smoke runs created 4 clones and `augmented_active=1` for most frames; `/tmp/paper_ports/completion_20261209/aug_smoke_002349` had 114/116 active rows and 4 clones on those rows. Empty/invalid frames have explicit abort/fallback paths.
  - Last-sample coverage uses a bounded (<=20 ms) zero-order-hold IMU extension; this is an approximation, not full measured IMU coverage.
  - `rs_imu_propagation_test` passes: constant-rate gyro integration matches analytic rotations at all four knots, timestamps/order and captured priors are checked, zero-length VIO reuse does not integrate twice, and `finishAugmentedFrame` marginalizes/clears clones. TR-3.1 and TR-3.2 therefore have isolated coverage.
  - TR-3.3 online evidence: full Retail run `/tmp/paper_ports/completion_20261209/full_aug_011353` had 725 active frames with 4 clones and no solver/covariance failures. The bounded <=20 ms zero-order-hold extension of the final IMU interval remains an explicit approximation, not measured IMU coverage through exposure end.

## Task 4: 实现 LiDAR 行时刻选择与联合 ESKF 更新
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 审计 `VoxelMapManager::StateEstimation` 的点面残差、迭代状态和协方差更新，确定每个 LiDAR 点的时间/位姿选择方式。
  - 将受影响的 base/clone 位姿块加入观测 Jacobian，使用联合 P 计算 K、状态增量与 Joseph/原 ESKF 协方差更新，并写回全部名义块。
  - 保持原 19D 快速路径；增广失败时回退 base-only 并计数，不得静默宣称完整耦合。
- **Acceptance Criteria Addressed**: AC-3, AC-5
- **Test Requirements**:
  - `rule` TR-4.1: 构造单个点面观测，验证 clone 非零列、K 维度、状态增量及 P 更新与独立小矩阵参考一致。
  - `rule` TR-4.2: 迭代回滚/收敛同时覆盖 base 和 clones；非有限 H 或 P 触发安全回退，状态不被部分写入。
  - `rule` TR-4.3: 真实短袋至少记录一次 LIO 联合更新、clone 修正和更新后协方差；若使用显式 base-only 近似，AC-3 的完整 LIO 耦合不得标记通过，需返回实现或由用户批准缩减。
- **Partial Evidence / Known Gap (2026-12-10, continued)**:
  - Replaced the former purely base-only H with an explicit **mixed row-time model**. `ImuProcess` retains each input point's raw LiDAR/IMU coordinates and absolute acquisition time (`prop_beg_time + curvature_ms/1000` on the LIVO path). Augmented LIO selects one real representative per voxel so coordinates, timestamp and deskewed body point remain aligned.
  - `rs_lidar.cpp` locates times on the adaptive non-uniform knot trajectory and computes point-to-plane endpoint blocks: SLERP right-rotation derivatives plus linear position weights; the terminal endpoint targets base state 0. In-window points match and linearize `p_w=R_row p_imu+p_row`; out-of-window points retain the terminal-base model and are counted separately.
  - `rs_lidar_row_jacobian` passes time segmentation, clone/base layout and central finite differences for both endpoints; max observed analytic/FD error `7.65e-11`. It also tests representative selection and metadata preservation.
  - Online `rollback_fix_smoke_050038`: 108/108 active frames, 658 cumulative VIO updates, 354,850 row-coupled LIO observation updates and 4,330,999 out-of-window/base updates; no solve failure, non-finite state or shutdown error. CSV schema is now 57 columns with separate `lio_row_coupled_rows`, `lio_nonzero_knot_rows` and `lio_out_of_window_rows`.
  - Scan timing logs show a representative 100 ms LiDAR scan but only the final 10 ms exposure window is covered by the current clones; roughly 92% of points are therefore still out-of-window. **Full-scan per-point coupling is not complete.** Extending knots to `scan_start` requires moving IMU clone creation before LIO and remapping VIO's local exposure segments to global state indices; it is not just a wider clamp.
  - Independent review found inconsistent failure rollbacks. LIO now restores the last fully accepted base/clone/P triple and stops instead of adding a current-iteration legacy dx to an entry-state rollback. VIO likewise keeps the last accepted mean/P pair across solve, apply, zero-measurement and residual-rejection rollbacks. No fault-injection test yet forces these rare branches.
  - Augmented mode is restricted to `LIVO`; `ONLY_LIO` is not claimed because its non-continuous header timing can make `prop_beg_time+curvature` differ from the true absolute scan time.
  - AC-3 remains **not passed in full** until scan-wide knots and fault-injection coverage exist. `mixed_row` must not be reported as complete per-point coupling for every LiDAR point.
- **Scan-wide completion snapshot (2026-12-10 later)**:
  - LIO now requests up to `16` clones: the configured `kmax=4` exposure knots plus evenly spaced knots from the earliest current-cloud acquisition time to `exposure_start`. The scan origin uses exactly the same rebased time convention as row metadata: `lastPropagationEnd() + min(curvature_ms)/1000`. `beginAugmentedFrame(..., capacity_limit)` and `RsAugmentedState::raiseCloneCapacity` distinguish the VIO exposure resolution from the LIO hard capacity. If scan-wide preparation fails, LIO retries the original exposure-only request; a smaller request after capacity expansion remains valid.
  - VIO selects only the exposure suffix by timestamp and stores `rs_aug_clone_offset_`. Refresh and H scattering use local exposure segments, while `globalEndpointStateIndices(total, offset, m)` targets the correct global clone pair; the final exposure segment still maps its second block to base 0. All rollback snapshots retain the complete global clone vector.
  - `rs_augmented_runtime_test` now covers the 12+4 global layout, final-to-base mapping, capacity raising to 16 and actual `n=115` storage. `rs_imu_propagation_test` covers a 16-knot request followed by an exposure-only fallback. All six FL2 CTest tests pass after these changes.
  - Short online run `scan_wide_diag_090617`: 67 active frames, all with 16 clones; final cumulative LIO counters were 108,663,007 row-coupled / 0 base-only / 0 out-of-window. Every active frame had nonzero `lio_clone_dx_norm` (maximum 15.585) and nonzero base-clone covariance change (maximum 0.010099). VIO cumulative updates were 783 with zero rejections; no solve/non-finite/shutdown error.
  - Full-bag 1x run `scan_wide_full_084512` exited `play_rc=0,node_rc=0`, but processed only 212 active diagnostic frames spanning about 21.5 s of image time during the 135 s bag. Its 8,248,853 cumulative LIO rows were all row-coupled and no out-of-window rows remained; this is **not** evidence that every bag frame was processed. Median VIO update time was about 63 ms (maximum 233 ms), so half-rate validation is being used to reduce queue drops.
  - Half-rate full-bag attempt `scan_wide_half_091706` also had `play_rc=0,node_rc=0` and no solver/non-finite/shutdown errors. It processed 429 active frames spanning about 75.4 s of image time; all 16 clones, zero LIO base/out-of-window rows, 5,861 cumulative VIO updates and zero VIO rejections were observed. Median VIO update time remained about 63 ms (maximum 293 ms), so even 0.5x playback did not process the entire 135 s bag. This is useful long-run evidence but not complete-bag coverage.
  - Quarter-rate long run `scan_wide_quarter_092718` reached about 115.3 s of image time and 899 active frames with 16 clones, 7,073 cumulative VIO updates and zero rejections. It exited cleanly without solver/non-finite/shutdown errors. However, late in the bag (roughly image times `946685529`–`946685543`) the visual residuals were zero and per-frame LIO clone correction norms reached a maximum of `88.006`; the maximum covariance-field delta over the whole run was `0.854382`. This is an unresolved numerical/observability risk, not evidence of improved or even maintained trajectory accuracy; no ground truth is available.
  - TR-4.2 fault injection was executed through the real online rollback paths. `fail_lio_at2_094012` armed the second LIO solve: log contains exactly one `injected solve failure` / `[RS-AUG-LIO] solve failed`, the node survived and later frames re-enabled augmentation (`node_rc=0`). `fail_vio_at2_094201` did the same for the second VIO solve, with one rejection, subsequent processing and `node_rc=0`. The one-shot seam is disabled unless `RS_AUG_TEST_FAIL_LIO_SOLVE_AT` or `RS_AUG_TEST_FAIL_VIO_SOLVE_AT` is explicitly set. `rs_augmented_runtime_test` also verifies that an injected failure clears dx/P output and leaves P unchanged, and that non-finite H/P are rejected. A diagnostic-staleness issue found after the VIO injection was fixed by clearing `rs_augmented_block_reason` at each new VIO frame.
  - Final smoke `final_aug_smoke_094719`: 66/66 active frames with 16 clones, 470 cumulative VIO updates, zero rejections, 3,129,339 cumulative LIO row-coupled rows and zero base/out-of-window rows; no stale reasons, solve failures or non-finite/shutdown errors. Default-off `final_off_smoke_094822`: 253 rows, zero active frames/clones/joint updates and clean exit. These are not deterministic bitwise off regressions. Final tested binary SHA256: `1b5b09ee56a0c25e0c8a9918c3c17fda8ff44cfcdddef29e0388228fc453c94b`.
  - CSV schema is now 62 columns: the original 57 plus `lio_clone_dx_norm`, `lio_cross_cov_delta`, `vio_td_gradient`, `vio_td_jac_sq`, and `vio_td_step`. `rs_diagnostics_test` checks width and nonzero round-trip values. LIO CSV counters now report the current LIO update (summed over EKF iterations), not process-lifetime totals; manager totals remain available separately. These row counts are iteration-row observations, not unique input points.
- **Focused independent review fixes (2026-12-10)**:
  - Review found no blocking scan-wide index, rollback, or state-layout error. It did find that `J_row_base` was left zero for augmented updates, making TD gradient/Jacobian accumulation identically zero. The reduced base derivative is now always computed for row residuals; clone columns still use the unreduced endpoint Jacobians. In `td_aug_smoke_102319` with TD explicitly enabled, 67 of 68 active frames had `vio_td_jac_sq > 0` and a nonzero computed step; maxima were gradient `3,416,853.447`, jac^2 `658,522,569.285`, and capped step `0.0005 s`. TD remains disabled by default, and these large raw values are not accuracy evidence.
  - `last_prop_end_time` and `time_last_scan` are now NaN until IMU initialization/first real propagation instead of being read uninitialized. Initialization sets a valid stamp; `UndistortPcl` has a lazy fallback using `last_imu`; mapper declines scan extension if no valid propagation origin exists.
  - All six FL2 CTest tests pass after these fixes; the previous binary hash is superseded by the TD/timestamp build. Complete-bag frame coverage/performance and the late large LIO correction behavior remain open. Task 4 and AC-3 stay `in_progress` until those are bounded and final review is recorded.

## Task 5: 实现 VIO 双 knot 联合更新与 RS 光度残差完整接线
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 在现有直接法 patch 残差基础上，将每个像素的行 Jacobian 按 segment/λ 写入相邻两个独立 knot 块；联合 H/z/K 求解并更新 base+clones，保留曝光第 7 列和其他状态列。
  - 统一 row projection、图像采样、灰度光度 `res`、`Jimg/JdR/Jdt`、H_sub/z 和诊断计数；投影、有效 patch、优化 residual 分开统计。
  - 核查正向和逆向两条 VIO 更新路径，避免只修其中一条；不得用 `reduceEndpointJacobiansToBase` 代替完整增广路径。
- **Acceptance Criteria Addressed**: AC-3, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-5.1: 合成已知运动和图像梯度下，两个 knot 块的位置/旋转 Jacobian 与中心差分一致，权重和为 1，曝光列保持原索引。
  - `rule` TR-5.2: 小规模联合 VIO 更新的 H/z、状态增量和协方差与参考实现一致；旧状态恢复覆盖 clones。
  - `rule` TR-5.3: Retail 短袋/全袋中 `photometric_residuals>0`、双 knot 非零块和 `vio_joint_updates>0` 有 CSV 证据；颜色投影不再计入优化残差。
  - `rule` TR-5.4: `rs_augmented=false` 但 `rs_row=true` 时保留明确的 19D 约化降级模式；全关时逐位或按既定容差匹配原路径。
- **Partial Evidence (2026-12-10)**:
  - `/tmp/paper_ports/completion_20261209/aug_smoke_002349` recorded 760 cumulative VIO joint updates, 4,075,813 nonzero-knot rows and 4,172,800 photometric residual rows; no solve rejections in that run. Diagnostics now expose cumulative counters and a schema self-test.
  - Endpoint Jacobians have finite-difference tests; row-pixel back-projection geometry is explicitly tested. `endpointStateIndices` unit checks cover clone-to-clone and final-clone-to-base layout. Fixed base/clone rollback mismatch for zero measurements, solve failures and residual rejection.
  - Fixed the right-perturbation sign for base/clone rotational prior errors and added an analytic sign test. Each pyramid level now commits its incoming base/clone means as the sequential-update prior and keeps them fixed during internal iterations, matching the incoming P; this avoids reusing the pre-LIO propagation nominal with post-LIO covariance.
  - Full Retail `/tmp/paper_ports/completion_20261209/full_aug_011353`: 740 CSV frames, 725 with four active clones, 9,169 cumulative VIO joint updates, 64,551,261 nonzero-knot rows and 3,507 LIO joint updates; no solve/prior/non-finite failure logs.
  - Removed a stale patch-level reduced `JdR/Jdt` assignment; per-pixel image gradients now always recompute those terms, including augmented mode/time-offset diagnostics. Final smoke `final_postreview_smoke_013610` was clean with 681 VIO and 471 LIO cumulative updates.
  - A synthetic smooth-image test now checks the scalar chain `dI/du * du/dknot` against central differences for both endpoints and all six pose columns, in addition to pixel projection geometry. It does **not** execute the complete multi-patch VIO optimization loop, exposure-time column or inverse-composition path, so AC-4 is not fully covered by this test alone.
  - The zero-clone solver is checked against an independent dense 19D Kalman gain/covariance reference with four simultaneous measurements (`dx` and `P_post` tolerance 1e-9). `rs_imu_propagation_test` also verifies that disabled configuration allocates no augmented state and rejects frame activation. These are numerical/allocation regressions, not bitwise equivalence of the full nondeterministic pipeline.
  - `inverse_composition_en=true` with augmented active now deliberately uses the forward joint updater instead of the unrelated legacy inverse/constant-motion model. This is an explicit mode selection, not an augmented inverse-composition Jacobian.
  - Default-off A/B was **not bitwise identical** in uncontrolled real-time bag runs (128 frames both, outer iterations 522 baseline vs 505/500 current). Repeat runs also vary, so scheduling/OpenMP/map nondeterminism is a confound. A deterministic replay or in-process fixture is still required before claiming TR-5.4.
  - 2026-12-10 review remediation: reduced `J_row_base` is now computed for augmented rows as well, restoring nonzero TD accumulation; actual clone H blocks still use unreduced endpoint derivatives. `td_aug_smoke_102319` had nonzero `vio_td_jac_sq` and step in 67/68 active frames. The layout regression in `rs_augmented_runtime_test` explicitly locks base exposure error to column 6, base size 19, and a 12+4 scan/exposure clone layout where the first targeted global column is `19+6*12`, not 19.
  - Current assessment: TR-5.1/TR-5.2/TR-5.3 have direct synthetic and online evidence; TR-5.4 remains open for original-GS-vs-port equivalence. The optional full multi-patch optimizer FD and inverse-composition-specific Jacobian coverage also remain incomplete and must not be described as an augmented inverse-composition implementation.
- **Weak-observation diagnostics and numerical contract (2026-12-10)**:
  - Added `RsAugmentedState::lastInverseCondition()` from the whitened normal solve. LIO large-dx logs now include prior-vs-measurement clone norm decomposition and inverse condition; no rejection/tuning threshold was introduced.
  - `rs_augmented_runtime_test` covers a 16-clone/115D prior with only two scalar observations: finite dx/P, symmetry within `1e-10`, PSD eigenvalues within tolerance, and a valid condition estimate. It also locks the base exposure column/layout. This is a numerical contract only, not physical validation of large weak-observability motion.
  - CSV schema is now **63 columns**, adding scientific-notation `lio_inverse_condition`. `condition_smoke_180349`: 60 active frames, zero VIO rejections, per-frame LIO counters (last example 5 iterations / 50,757 row observations / 0 base-only), inverse-condition range about `4.02e-6`–`4.23e-3`, clean `node_rc=0`.
  - A repeat at 0.25x (`large_dx_trace_173940`) reached only about 52.3 s image time and did **not** enter the prior late anomaly region; no conclusion about the earlier dx=88 event was drawn. A 0.1x attempt (`large_dx_slow01_175032`) still processed only a small prefix and was stopped because it was not a practical full-bag path. Timing parse of the earlier trace found median VIO Jacobian about 11 ms but median update/EKF about 483 ms; a standalone range-update microbenchmark showed only ~1.25–1.66x possible gain from batching, so no floating-point summation-order change was made.
  - Task 4 remains `in_progress`: the late low-feature correction cause and complete-bag coverage are unresolved. Task 5 TR-5.4 and Task 8 final consolidation also remain open.
  - **TR-5.4 reduced-mode half verified (2026-12-10)**: `off_row_reduced2_181127` ran with `augmented=false` and row residuals active: 255 diagnostic rows, zero clones and zero joint updates, 1,037 outer / 881 accepted iterations, 3,132,926,656 accumulated iteration-pixel photometric residuals and zero nonzero-knot rows. The counter was moved outside the augmented-only H block so off-row observations are no longer invisible; `nonzero_knot_rows` remains augmented-only and the CSV width stays 63. This proves the explicit 19D reduced-base row path executed online. The all-disabled original-path bitwise/tolerance equivalence half remains open, so TR-5.4 and Task 5 stay `in_progress`.

## Task 6: 补齐地图轨迹快照、warp 生命周期并修复退出崩溃
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 5
- **Description**:
  - 核查 VisualPoint/Feature 的创建 knot、行位姿快照和参考 patch 所有权；确保帧末状态更新不修改历史快照，跨帧查询/warp/离群剔除使用同一轨迹。
  - 对不支持的参考 warp、图像越界和过期 Feature 增加显式拒绝/计数；用 ASan 或足够的生命周期日志定位 Retail SIGSEGV。
  - 修复由新增 trajectory 容器、Eigen 对齐、OpenMP 共享写入、图像/patch 生命周期或节点析构导致的崩溃；保留第三方根因证据。
- **Acceptance Criteria Addressed**: AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 跨帧合成测试中创建快照 ID/位姿不变，后续帧只更新观测；非法/过期引用被拒绝。
  - `rule` TR-6.2: ASan/UBSan 或等效内存检查未报告本次对象的悬垂、越界、双重释放；若无 ASan，需给出崩溃栈和所有权不变量测试。
  - `rule` TR-6.3: Retail 完整播放后连续两次收尾无 139，或剩余崩溃被独立证实位于未修改第三方且不影响已完成结果；不得只删除退出码记录。
- **Evidence (2026-12-10)**:
  - Independent gdb/core investigation attributed the original SIGSEGV to PCL/Eigen point-buffer ownership rather than RS state or ROS shutdown order. Explicit local `pcl/filters/impl/voxel_grid.hpp` instantiation removed 139 in several later short runs.
  - A global `-DEIGEN_MAX_ALIGN_BYTES=16` experiment still produced 139 and was reverted; it is not claimed as a fix.
  - A second shutdown failure was independently traced to `publish_odometry` rebuilding `tf2_ros::TransformBroadcaster` every frame; after SIGINT invalidated the context, creating `/tf` threw RCLError and aborted. The broadcaster is now a `LIVMapper` member created during initialization, and odometry publishing returns if ROS is no longer OK. Two consecutive 18 s SIGINT smoke runs (`shutdown_fix_a_011030`, `shutdown_fix_b_011100`) both finished with `node_rc=0` and no abort/segfault.
  - Two full natural Retail playbacks finished cleanly: `full_aug_011353` and `full_aug_second_012037`, both `play_rc=0,node_rc=0` with no shutdown/exception logs. This satisfies TR-6.3 for the tested path; PCD saving and long-duration runs remain unverified.
  - Map/warp online smoke `mapwarp_counter_012738` had 11,309 created map features and 14,096 cumulative creation-snapshot reference-warp uses, starting at frame 1, with no crash/exception. Creation geometry stores row time/pose/trajectory and cached GS warps are bypassed for snapshot warps. No ASan run was performed, so TR-6.2's sanitizer alternative is covered only by the actual core/backtrace ownership investigation and clean reruns, not by a zero-report ASan claim.

## Task 7: 补齐 Super-LIO DALIO/MultiMap 验证和明确缺陷修复
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 1
- **Description**:
  - 为 suppression 构造可重复的真实 6D H/观测退化测试，覆盖自然阈值、强制阈值、先验拒绝、投影 H/r 和非有限回退；在真实开阔/退化段统计触发。
  - 对 batch 做同输入 A/B：处理点数、提前停止、地图输入/写入、Observe、轨迹差和最终状态；确认未处理点仍全量入图。
  - 对 MultiMap 分析节点增长、depth-blocked、代表点/anchor、kNN 一致性和 UpdateMap 计时口径；修复可复现的查询/插入/生命周期缺陷并加回归测试。
  - 独占复跑 home3 关键组，保留首次发散、复跑和新结果，不删除不利数据。
- **Acceptance Criteria Addressed**: AC-8, AC-9
- **Test Requirements**:
  - `rule` TR-7.1: suppression 在默认或明确强制条件下的激活/不激活均可重复，单元测试验证 R̃ 和 H/r 数学；自然触发为 0 时如实记录。
  - `rule` TR-7.2: batch 测试证明观测截断与全量地图写入解耦；短袋配对输出点数、耗时和轨迹差。
  - `rule` TR-7.3: MultiMap 的 `MapInsert`、novelty 查询、诊断 flush 和 adaptive 更新分别计时；节点上限/深度/淘汰/回退测试通过。
  - `rule` TR-7.4: 若修复 home3 发散，必须有修复前后同 bag 对照和回归测试；若未定位/未改善，保留负面结论且不宣称已解决。
- **Partial Evidence (2026-12-10)**:
  - Current build and CTest: **4/4 passed** (`test_dalio_info`, `test_adaptive_voxel`, `test_octvox_fallback`, `test_batch_map_write`) in 0.17 s. `test_dalio_info` covers natural/forced suppression thresholds, projected H/r, invalid covariance and 6D solve fallback. `test_batch_map_write` verifies 40/40 map insertion despite `processed_points=5`, `write=false` isolation and 26-column timing CSV.
  - Earlier real-bag DALIO and suppression results remain valid but are not new precision evidence: batch was lossy for trajectory (mean 29.4 mm/max 62.3 mm relative-time difference); default suppression naturally activated 0/383 frames and forced epsilon activated 223/223 with large trajectory change.
  - The adaptive-root/legacy fallback defect is fixed and covered. `UpdateMap` per-stage timings are present in the 26-column CSV and covered by `test_batch_map_write`.
  - **Full home3 rerun completed** in `/tmp/paper_ports/runs/home3_final_20261210/port`: `bag_rc=0,node_rc=0`, 9,406 debug frames / 9,400 odom records over 940.5 s. `zmin=-0.52326 m`, `zmax=6.26913 m`, `max_speed=1.48795 m/s`, no speed >2 m/s or z<-5 m, zero recorded trust/precursor/hard-reanchor events. Endpoint distance from start 7.25949 m; mean iters 2.983, effective points 675.9, fit residual 0.03101 m.
  - This exactly matches the previous `home3_port_repeat_20261209` trajectory statistics (same frame count and all listed values), so the current port is reproducible on this bag. It does **not** prove the earlier historical divergence was diagnosed or fixed: two current full runs did not reproduce it and no controlled before/after root-cause comparison exists.
  - Timing aggregation over 9,406 calls: UpdateMap total 1,189.51 ms, mean 0.12646 ms, max 8.628 ms; MapInsert total 851.18 ms, mean 0.09049 ms, max 8.526 ms; MapTransform total 11.59 ms. Observe total 23,219.36 ms (mean 2.468 ms, max 33.813 ms). UpdateMap is not the dominant cost in this run. The optional `paper_map.csv` was not enabled, so its newer transform/novelty/adaptive stage columns were not measured online; the aggregate `[MapInsert]`/`[MapTransform]` timers were.

## Task 8: 全量回归、真实 bag 验证与最终证据汇总
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 4, Task 5, Task 6, Task 7
- **Description**:
  - 串行完成两端 Release 构建、全部相关 CTest、Python 工具测试和默认关闭回归；按机器负载运行短袋与 Retail 全袋，必要时补 home3 全袋。
  - 生成统一 JSON/CSV：配置、二进制 SHA、帧数、clone 数、联合更新、双 knot/光度计数、回退、耗时、轨迹差、退出码和运行目录。
  - 更新现有 paper port 状态/结果索引和本任务完成证据；明确真实 RS 精度仍缺数据，不做 ATE 排名，不提交大包/core/临时文件。
- **Acceptance Criteria Addressed**: AC-5, AC-8, AC-9, AC-10
- **Test Requirements**:
  - `rule` TR-8.1: 所有声明完成的测试均有本次实际命令、退出码和输出；任何失败/未执行项被明确列出。
  - `rule` TR-8.2: baseline、rs-row-reduced、rs-augmented 三种 FL2 模式至少完成同一短袋，Retail 全袋完成 augmented 验证或记录具体阻断；轨迹只做无对齐相对差。
  - `rule` TR-8.3: 最终报告逐项覆盖 AC-1～AC-9，不以“编译通过”代替在线证据，不把 GS 数据写成 RS 精度提升。
  - `rubric` TR-8.4: 证据可复现性与克制程度；scale 1-5；1 = 只有口头完成，3 = 有日志但口径混乱，5 = 命令/SHA/计数/失败/限制齐全且第三方近似明确；阈值 >=4.

### Final verification snapshot (2026-12-10)

- Final artifacts: FL2 `fastlivo_mapping` SHA256 `151bc3d88c86acc691505a2c05cc9e0fb7b2b82a92a8b92dd35b971b2027192f`; Super-LIO `liblio.so` SHA256 `3fee2367a47d7c2ac591652fe80b4aa568a3e1816e0a5cee9db447b55b2a582b`. The final FL2 binary includes the per-pixel Jacobian cleanup, reference-warp counter, wording and null-check cleanup. The two full bags predate the final review fixes; the final reviewed binary was exercised online by `review_fixes_smoke_015937` (117/117 active, node_rc=0).
- FL2 full build succeeded in `/tmp/paper_ports/completion_20261209/fl2_build`; complete CTest: **5/5 passed** (`rs_trajectory_math`, `rs_diagnostics_csv`, `rs_augmented_runtime`, `rs_imu_propagation`, `rs_config_presets`), 0.10 s.
- Super-LIO CTest: **4/4 passed**, 0.16 s.
- Retail augmented full bag twice: `full_aug_011353` and `full_aug_second_012037`, both `play_rc=0,node_rc=0`. First run: 740 rows / 725 active four-clone frames, 9,169 VIO joint updates, 64,551,261 nonzero-knot rows, 3,507 LIO updates, no solver/non-finite/shutdown errors.
- Map/warp smoke `mapwarp_counter_012738`: 11,309 map features and 14,096 creation-snapshot reference-warp uses; clean shutdown.
- Default-off short-bag A/B directories: `baseline_off_003233`, `current_off_003326`, `current_off_repeat_003436`. All had `augmented_active=0`; baseline/current/repeat had 128/128/126 rows and differing input-dependent residual counts. This is not a deterministic bitwise-equivalence proof.
- `git diff --check` passed for both paper-port trees.
- Not verified: absolute ATE/accuracy (no ground truth), deterministic default-off bitwise equivalence, complete per-point LIO row-time coupling, home3 divergence fix, full Super-LIO home3 rerun, ASan/long-duration/PCD saving, unified JSON/result-index update. Therefore AC-3 and full Task 5/7/8 acceptance remain open; do not report the overall specification as complete.

### Continued verification snapshot (2026-12-10 later)

- FL2 full build succeeded through `/tmp/paper_ports/completion_20261209/build_fl2.sh`; final CTest **6/6 passed** in 0.11 s after adding `rs_lidar_row_jacobian`, the 31D row reference and non-unit-normal scale check. Final online binary SHA256 `b3295bd5597a4b2c07bca9340b6027a7827555c1b5aeaf0da71e3d5ef2b58ccd`. The final normal-scale correction preserves `plane.normal_` exactly rather than renormalizing only H; final online smoke `final_normal_smoke_052004` had 112/112 active frames, 695 VIO updates, 372,326 row-coupled and 4,460,918 base/out-of-window LIO observation updates, node_rc=0 and no solver/non-finite/shutdown errors.
- `rs_lidar_row_test`: endpoint rotation/position FD max error `7.65e-11`; representative selection; and one actual point-to-plane row through a 31D augmented solve matched direct Kalman `dx/P_post` within 1e-9.
- `rs_trajectory_test`: synthetic smooth-image photometric chain (`dI/du * du/dknot`) central-difference checks passed for both endpoints/all six columns.
- `rs_augmented_runtime_test`: zero-clone 19D simultaneous four-row update matched dense Kalman gain and covariance within 1e-9.
- Online augmented runs: `lio_row_second_025911` first exercised real row blocks; `rollback_fix_smoke_050038` after rollback fixes had 108/108 active frames, 658 cumulative VIO updates, 354,850 row-coupled and 4,330,999 base/out-of-window LIO observation updates, node_rc=0 and no solver/non-finite/shutdown errors.
- Default-off `off_after_lio_rows_032441`: 126 rows, zero active frames/clones, `lidar_clone_coupling=none`, node_rc=0 and no solver/shutdown errors. This is an online branch smoke, not bitwise equivalence.
- Super-LIO CTest repeated **4/4 passed** in 0.14 s. Full home3 rerun completed with `bag_rc=0,node_rc=0` and no divergence; see Task 7 for trajectory and timing evidence. This closes the rerun/analysis task, not the historical root-cause claim.
- Independent focused re-review (read-only) confirmed: LIO failure rollback restores the last accepted mean/clones/P and exits consistently; all four VIO rejection/failure exits restore the matching good mean/P; ONLY_LIO cannot create/use clones through production entry points; and unscaled plane normals are consistent between residual and H. No new blocking finding. This remains static review; forced fault injection is still not executed.
- Still open: scan-wide LIO knots (only the final exposure interval is coupled), forced fault-injection for the repaired rollback branches, full patch-loop photometric FD, deterministic whole-pipeline off regression, ASan/long-run/PCD and unified result index.

### Full-bag PCD, guard correction and coverage evidence (2026-12-12)

- FL2 full-bag, non-downsampled maps were generated for original / port_off / active port_aug: 6,605,368 / 6,605,447 / 8,731,066 points. Original received 1,354 images over 135.30 s and exited 139 after saving; port_off at 0.25x spanned 134.80 s and exited 0; active aug at 0.05x spanned 134.90 s with 1,330 active frames and exited 0. Full PCD SHA256 and coverage are recorded in `artifacts/pcd_comparison/fl2/RESULTS.md`. User visual assessment: aug was clearly worse; augmented remains experimental and default-off, and old run scripts now default all RS row/query/residual/color switches off unless explicitly enabled.
- Full-bag nearest-time position differences without alignment (1,023 shared poses at the time) were port_off vs original mean 0.006755 m / max 0.030549 m and aug vs original mean 0.053224 m / max 0.142938 m. These are not ATE and do not establish which trajectory is more accurate.
- Runtime instrumentation confirmed a guard defect inherited from the original grouping semantics: when one LIVO sync group consumed two lidar headers, guard measured previous-group-last to current-group-last (~200 ms) instead of adjacent input headers (~100 ms). Pre-fix short run had 20 gap skips, all with `consumed=2`; input median gap was 99.847 ms. Same-rate original 0.25x full bag still had 331 skips and 1,023 LIO poses.
- Minimal port fix computes the maximum gap between actual adjacent input headers within the group plus the previous-group boundary; the unchanged 200 ms threshold and 30 ms IMU coverage tests still apply. Full post-fix run: 1,355 callbacks / 1,354 groups / 330 two-header groups, 13 guard records and zero gap_over, 1,340 LIO/evo poses, VIO-no-point messages down from 331 to 14, node_rc=0, no solve failure/non-finite and no meter-level jump. Temporary instrumentation was removed; CTest remained 6/6.
- Follow-up coverage audit found no empty or negative IMU propagation windows across 1,351 frames: 19–24 IMU samples/window, head/tail gaps <=5.1 ms; effective LiDAR points mean/median/min 10,051/10,106/7,744 and residual median 0.02166 m. One run had match/total median 19.418/30.708 ms and p95 total 38.251 ms; an earlier p95 total ~215.6 ms was not reproduced, so map-size or restored-frame cost claims are unsupported.
- **Open repeatability issue**: two post-fix runs A/B shared 1,339 exact timestamps but differed mean/median/P95/max by 0.0664/0.0515/0.1575/0.1753 m. B vs old original averaged 0.0195 m while A averaged ~0.071 m. Different frame sets, replay scheduling and run-to-run variation prevent an accuracy or regression claim. Next investigation must be anchored to FAST-LIVO2 arXiv:2408.14035 IV-B/IV-D/V-B/VI: scan recombination, IEKF update semantics, point-to-plane/noise equations and OpenMP association determinism. Do not tune thresholds/noise or enable aug to mask this issue.
- Latest full raw PCD from coverage run B: 8,727,229 points, SHA256 `432abef6c84cfa8c8e897588a84cb6528fb9216e469030ac28930d1df5458a4a`, copied to `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/`.

### Paper-anchored LIO audit and initialization-guard correction (2026-12-12 later)

- Paper basis: FAST-LIVO2 arXiv:2408.14035 IV-B/IV-C/IV-D, V-B and VI-A/VI-B. Legacy 19D Eq.(11) implementation statically matches `dx=-Kz-(I-KH)(x_kappa⊟x_prior)`: `solution=K_1*HTz+vec-G*vec`, with `vec=x_prior-x_kappa`, `G=KH`, fixed prior covariance during iterations and final covariance update after convergence. Point-to-plane `z/H` use the same unscaled normal; `J_nq` propagates plane center/normal covariance. No proven Eq.(11) discrepancy; P3 remains statically checked, not a full per-iteration numerical replay.
- Paper VI-B Eq.(20) beam-divergence ranging term is absent in both port and current upstream/original: `calcBodyCov` uses fixed `dept_err^2` along the bearing plus `sin(beam_err)^2` bearing variance. This is a paper-completeness gap, not a demonstrated cause of A/B run variation because it is common to both. It was intentionally not changed during repeatability debugging.
- Earliest A/B divergence was traced to different first-map updates: A updated at `946685437.799984`, B skipped it with a stale `imu_head_ms=201.463` and first updated at `.899828`; their difference at the common `.899828` pose was 0.032500 m. During IMU initialization no normal propagation occurs and `LidarMeasures.last_lio_update_time` remains the old initial header, while `ImuProcess::last_prop_end_time` is NaN until initialization finishes.
- Minimal port fix: IMU coverage guard applies only when initialization is complete and a real propagation origin exists, and captures `p_imu->lastPropagationEnd()` before `Process2`. Adjacent-header gap check, 200 ms threshold, 30 ms head/tail threshold, consecutive-skip valve, scan recombination, noise and IEKF are unchanged. `lidarImuCoverageGuardApplicable` plus three checks were added to `rs_imu_propagation_test`. FL2 CTest **6/6** and Super-LIO CTest **4/4** pass.
- Two short repeats after the fix had 108 common poses and mean/max position difference **0.000339/0.001385 m**; neither had a guard skip. Full runs C/D at 0.25x both had `play_rc=0,node_rc=0`, **1,352** LIO poses/map updates, zero guard skips, zero solve-failure/non-finite records and only 2 VIO-no-point messages. C/D share all 1,352 timestamps: mean/median/P95/max position difference **0.008374/0.008160/0.016818/0.036281 m**. Original A/B were 0.066448/0.051545/0.157539/0.175340 m over 1,339 common poses. This is reduced run-to-run variation, **not bitwise/tolerance equivalence or accuracy evidence**.
- C vs A mean/P95/max was 0.015549/0.036472/0.100574 m; C vs B 0.054970/0.123046/0.130418 m. A had 2 IMU-jump lines and 221 loop-back lines, B none, C 3 loop-back lines and D none. A's large `946685449.199` divergence coincides with its 0.509 s IMU timeline jump; no claim that the guard fix resolves that separate input/timeline anomaly.
- Earliest observed C/D input difference: C had one extra pre-init IMU callback at `946685437.545941`; both ended initialization with `last_imu=946685437.795962`, but gravity means differed slightly. This may seed later variation but is not proven the sole cause. Remaining work: controlled same-IMU-set initialization or pre-downsample point/prior hashes, then per-frame association/IEKF comparison. Do not claim deterministic default-off equivalence (TR-5.4) yet.
- Full raw PCD: C **8,732,095** points, SHA256 `c534e8511f37cc6aba10b33a2e21c0b71f3d5b4a21cec4852018266da1b5ce19`; D SHA256 `551c047bdd3eba9b220de5f9d97a31886537117e83f86b965ce7469316e232a2`. Copied with poses to `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/guard_origin_fix_full/`. Structured metrics: `/tmp/paper_ports/debug_evidence_paper-lio-repeatability/full_comparison.json`; debug audit: `third_party/paper_ports/fl2/debug-paper-lio-repeatability.md`.
- Task 4/5/8 remain open: no ground-truth ATE, no deterministic original-vs-port-off equivalence, no complete patch-loop photometric FD/exposure/inverse-composition coverage, no ASan/UBSan/final unified result index. Do not mark AC-3 or the overall specification complete from this guard improvement.

### TR-5.4 deterministic parity progress (2026-12-12 night)

- **Predeclared fixture tolerances**: rotation matrix elements `1e-12`, position/velocity/bias/gravity `1e-10`, covariance `1e-9`; map structure exact and plane numeric fields `1e-10`. These are test tolerances, not bag trajectory/ATE tolerances.
- An external `/tmp/paper_ports/tr54_20261212/lio_fixture.cpp` was built separately against `/tmp/paper_ports/original_fl2_src` + `original_fl2_build/liblio.a` and the paper-port include tree + `completion_20261209/fl2_build/liblio.a`. It uses the same deterministic 2,747-point room, initial map and prior, one thread, six LIO `StateEstimation` iterations/frames and the same `UpdateVoxelMap` covariance rewrite. No ROS bag, scheduler or initialization is involved.
- **LIO core result PASS**: six frame effective-point counts and positions agree within `1.0842e-19 m`; final rot max diff `2.1684e-19`, pos `1.0842e-19`, cov `3.3087e-24`; vel/bias/gravity/exposure diffs zero. All 808 root-voxel keys and structural fields match; max plane center/normal/covariance numeric diff `3.6380e-12` (within `1e-10`). Exact whole-map bit hashes differ at LSB level and are diagnostic only. Reports: `fixture_report.json`, `map_report.json`, `original_state.json(.map.txt)`, `port_state.json(.map.txt)`.
- Fixture caveat: the first driver build omitted `-march=native` while the static libraries used it, causing an Eigen/PCL allocation mismatch and abort in both variants. Compile options were aligned to the library (`-O3 -march=native -mtune=native -funroll-loops`); both then exited 0. Failed runs and stale JSON were not used as evidence.
- **19D reduced-row mode PASS for online execution**: `port_row19` enables `rs_trajectory.enable/query_enable/residual_enable` but leaves `augmented=false`, map/warp/color off. 107 diagnostic rows over 10.60 image seconds, node_rc=0, `augmented_active=0`, max clones=0, VIO/LIO joint updates=0, nonzero knot rows=0; cumulative photometric row observations 440,550,464, outer/accepted iterations 386/302. Source audit confirms `J_row_base` feeds the same `H_sub/z` used by the legacy 19D solver; `H_aug` is allocated only for `augmented_update`. Report: `/tmp/paper_ports/tr54_20261212/row19_short/port_row19/row19_report.json`.
- **Uncontrolled bag A/B is not an RS regression result**: 45 s-timeout original vs port_off produced 83 vs 109 map updates and 26 vs 0 guard warnings; original started at `.899828`, port at `.799984`. Over 83 common poses mean position difference was 0.011540 m / max 0.032500 m and mean rotation 0.18755° / max 0.31125°, primarily reflecting different processed frame sets. Original exited 139 after SIGINT and saved PCD; port exited 0. Report: `/tmp/paper_ports/tr54_20261212/short_bag/original_vs_port_report.json`.
- **TR-5.4 remains in_progress/open**, not completed: full IMU propagation, complete multi-patch VIO optimization and original-vs-port deterministic online/same-input parity are not yet covered; no predeclared online trajectory tolerance has been passed. The successful LIO fixture and row19 execution narrow the risk to those remaining stages and do not prove whole-pipeline equivalence or AC-5.
- Runner extension: `run_fl2_pcd_ab.sh` now supports `port_row19`; default off/aug behavior is unchanged.
- IMU fixture attempt must not be cited as a pass: `/tmp/paper_ports/tr54_20261212/imu_fixture.cpp` used two fixed initialization windows and six propagation/deskew frames. State/cov matched exactly in the unwarmed sequence, but 48 first-frame points near the first IMU interval differed (max 4.7541e-4 m in the time-ordered scan); later five frames and all state/cov values were identical. With curvature forced to zero, all points/state/cov were bit-identical, isolating the difference to first-frame deskew/initialization rather than input serialization. Original leaves `last_prop_end_time` uninitialized while port explicitly initializes/resets it, so this boundary is a known intentional initialization fix, not proven RS regression. A warm-up variant produced larger differences (`max_state=9.2646e-4`, `max_cov=0.13616`, point `9.4354e-5`) and its IMU time-chain/fixture semantics were not validated; it is retained as an **invalid/inconclusive experiment**, not evidence of a product defect or parity failure. Full IMU parity requires a real ordered IMU sequence with validated initialization and no duplicate/missing boundary samples.

### Real-bag IMU/VIO loop, sampling-bound defect and full-bag repeatability (2026-12-13)

- Same-input direct replay now has exact bag evidence: every compared run used Retail_Street CDR messages in the same order, with topic/full SHA-256, bag timestamp and byte length. The earlier misleading `identical_bag_cdr_and_timestamps=true` based only on empty `recv` lists is corrected; `recv_cdr_sha_compared=false` when no such events exist. Original comparisons use the frozen upstream copy in `/tmp/paper_ports/tr54_original_direct_src`, never modifications to `third_party/FAST-LIVO2-ROS2`.
- **Identity correction (2026-12-13 later)**: the direct runner initially read `$2` after `shift`, so its second positional `original` was ignored. Every directory named `*_original` before `verified_orig8_a` actually ran the port binary. Consequently the previously recorded 8 s/30 s/full-bag “original/port exact match” statements are **withdrawn as original evidence**; those pairs are port/port comparisons. The CDR/SHA, iteration counts, divergence and port repeatability observations remain valid for the actual port binaries. `run_direct.sh` now reads `$1`, rejects unknown kinds, records `kind_arg`, and the comparator checks distinct original/port provenance and binary paths. `identity_audit.json` enumerates the affected runs.
- The pre-fix full-bag **port/port** run exposed a real divergence at about `seq=730`, first in VIO z/H before trajectory/map differences. Same-port full-bag versus 40 s reruns and true 1-worker versus 4-worker runs also diverged in this region, establishing run-history/thread dependence rather than an original-vs-port-only difference. `OMP_NUM_THREADS=1` alone had not been a true single-worker control because `omp_set_num_threads(MP_PROC_NUM)` overrides it; an explicit `FL2_PARITY_MP_PROC_NUM` CMake override was added for reproducible parity builds.
- Root-cause evidence: direct patch sampling lacked a current-level bounds check. The coarse `border=(patch_half+1)*2^patch_pyrimid_level` projection check does not cover every actual `search_level + level` footprint, and image gradients access `-scale` and `+2*scale` around the final patch base sample. At `seq=730` level 3 one patch was outside by 1 px; `seq=742` reached -33 px. Out-of-bounds reads coincided exactly with the first nondeterministic z/H differences. This is an upstream inherited defect, not an RS residual-threshold or tuning issue.
- Minimal port fix: new `include/vio_sampling.hpp` computes the exact accessed region for bilinear-only inverse sampling or gradient-producing forward sampling. Both forward and inverse update loops reject an out-of-range patch before reading pixels and before contributing measurements; existing H/z rows are already zeroed each iteration. No residual threshold, feature selection threshold or covariance was changed. `vio_sampling_bounds` uses explicit runtime checks (not `assert`, which disappears under Release `NDEBUG`) for left/right/base/gradient and pyramid-scale cases.
- Post-fix 40 s A/B: 3,187 stage keys, 395 frame-input hashes (grayscale pixels plus camera/extrinsic calibration), 394 visual selections and 6,399 forward iterations matched exactly; state, z/H/exposure/solution/state hashes, acceptance and end flags had zero differences. Post-fix full-bag A/B: 30,157 bag messages, 10,827 stage keys, 1,350 frame-input hashes, 1,349 visual selections and **21,732** iterations matched exactly; 18,574 accepted updates, zero `meas=0`; 1,351 nonempty-cloud IMU stages all had IMU samples. `node_rc=0`, `harness_rc=0`, `remaining_lidar=0`, and no solve/non-finite/terminate error grep match in either node log. Residual LSB differences remain informational and do not alter decisions.
- Full-bag post-fix trajectory/PCD repeatability: both runs wrote 1,351 identical `lidar_poses.txt` lines with zero position difference; raw PCD **18,893,899** points, SHA256 `8d720a36098f35b0c4937692a3ccb9adcf9cc228443a81b69ddd3399db49ece4`; downsampled PCD **100,514** points, SHA256 `3f4e0617c3706f72807cd73cb5fb235f3271bcb262c7d21dcb92e50e476d1dec`. Delivered under `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/tr54_vio_bounds_fix/`. Compared with the pre-fix port full bag, position mean/median/P95/max changed by 3.219/2.256/9.242/25.647 mm over 1,351 common timestamp keys and raw count increased by 868. These are not ATE or accuracy measurements and do not prove the corrected trajectory is closer to truth.
- **Verified true-original 8 s result (`verified_orig8_a`)**: provenance and SHA confirm `/tmp/paper_ports/tr54_original_direct_build/fastlivo_mapping` (`414bf61e...`) versus port (`1eee0468...`). It reached `COMPLETE` with 1,802 messages and sequence 159 but exited **139 during SIGINT/shutdown**. It still has the pre-fix guard: 19 skips in 8 s, including the known ~200 ms false gap and an uninitialized-origin first-frame skip; port has none. Its IMU initialization/propagation also differs from the port's explicit NaN/origin fix. On common keys, 608/635 state records differ and VIO iterations are 985 original versus 1,218 port; visual records 57 versus 75. A first z/H difference appears at seq 10, before most guard skips. Therefore this is **not a clean isolated RS comparison**, and post-fix original-vs-port equivalence remains unproven. The temporary original copy now has both sampling guards plus direct diagnostics, but not the port's guard/initialization/other fixes. TR-5.4 and AC-3 remain open; Task 4/5/8 are not completed.
- Reports archived in `artifacts/tr54_parity/realbag_v2/`; raw run directories remain `/tmp/paper_ports/tr54_realbag_v2/`. The sampling fix also needs an ASan/UBSan rerun and full test/build consolidation before final acceptance.

### Paired PCD visualization evidence (2026-12-10)

- Generated same-bag, short-segment original/port maps and self-contained interactive WebGL viewers under `.trae/specs/paper-method-completion-20261209/artifacts/pcd_comparison/`. Eleven archived PCD files were re-read successfully and both HTML viewers were exercised in Chromium/WebGL.
- FL2 Retail_Street: original/off 55 s timeout captures, 407 diagnostic frames per port variant spanning 53.9 image seconds; not full-bag maps. Original/off downsampled maps contain 49,541 / 49,496 points. Raw-world-frame nearest-neighbor `port_off→original` mean/P95/max: 0.006616 / 0.027673 / 0.325112 m. Original exited 139 after saving both maps; port_off exited 0. No alignment, ATE or accuracy claim.
- **Correction (2026-12-11)**: the first `port_aug` PCD was not augmented. The orchestration `sed` changed `rolling_shutter.enable` instead of `rs_trajectory.enable`; all 407 frames were inactive and joint updates were zero. Its earlier 49,538-point map and 0.010149 m mean comparison are invalid and quarantined under `invalid_inactive_aug/`. A corrected run `fl2_aug_valid/port_aug` had 95/96 active frames, 39,190 VIO and 469 LIO joint updates, and an 85,662-point downsampled map, but processed only about 9.5 image seconds in 55 wall-clock seconds. Coverage differs from original/off (~53.9 image seconds), so no benefit or ranking can be inferred from the current PCD set.
- Super-LIO home3: 487 debug frames per variant over 48.6 s. Final `map.pcd`: 7,327,679 points each, identical SHA256 `0c03de7e9f195d120c56c72fda59db8b6162ff4a198b61979cc228df4954d931`; `map_ori.pcd`: 7,514,789 points each, identical SHA256 `4991bf9dcdd322c07ee43e40451755a7182791dde29819de3d7aedaaf50696ab`. XYZ arrays are exactly identical. These are not full-home3 PCD comparisons; full-bag PCD generation remains open.
