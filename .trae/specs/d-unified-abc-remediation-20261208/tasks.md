# D 统一承接 A/B/C 对接整改与精度评估 - 实施计划

> 执行原则：一次只推进一个 ready 项；同一共享文件不并行写入。每个任务完成时记录实际命令、证据路径和残余风险。旧交接与当前代码不一致时，以当前源码、实际二进制和新增复现为准，不盲目重做或回退。

## Task 1: 冻结现状基线、进程/domain 审计与文件所有权

- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Completion Evidence**:
  - `/home/ywj/slam_data/output/d_unified_abc_20261208/baseline/baseline.json` 记录 9 个相关进程、domain、CPU affinity、16 个关键源文件和 8 个 ELF 哈希。
  - `issue_mapping.json` 将 A/C/D 旧问题映射为当前行号与状态；确认 A sign/cap 已变化、C generation/payload/锁序仍需处理、D 统一入口缺失。
  - 采用“串行队列 + 编辑前哈希/重读 + 外部变化暂停核对”的软所有权协议；未终止进程、未修改他人源码。
- **Description**:
  - 记录 A/B/C/D 当前 `git status`、相关文件 diff 摘要、HEAD、现有 install/build 和测试结果；将“旧交接所述问题”逐项标为已存在、已变化、未验证或已解决。
  - 枚举现有 ROS 进程的 PID/PPID/命令行、`ROS_DOMAIN_ID`、RMW、输出目录和 CPU affinity；只记录，不终止非本任务进程。
  - 与并行任务确认 `fast_livo_split`、`visual_factor_adapters` 的写入所有权；若仍有人活动修改，采用串行补齐或明确的补丁边界，禁止覆盖。
  - 在 `/home/ywj/slam_data/output/d_unified_abc_20261208/` 新建本组基线目录，保留机器可读审计摘要。
- **Acceptance Criteria Addressed**: AC-1, AC-3
- **Test Requirements**:
  - `rule` TR-1.1: 基线 JSON 至少覆盖 D LIO、A、B、C、原生 FL2 的源码/二进制路径和运行中 ROS domain；所有 PID 均来自 `/proc` 或进程枚举，不含猜测。
  - `rule` TR-1.2: 形成旧交接问题到当前代码行号/测试/日志的映射；A sign/cap、C generation/payload/锁序等已有变化不得被重复回退。
  - `rubric` TR-1.3: 并行写入边界清晰度；scale 1-5；1 = 共享文件仍可能相互覆盖；3 = 有文件清单和先后顺序；5 = 每个待改共享文件有唯一 owner、锁定/交接方式和验证基线；threshold >= 4；证据为所有权记录与任务顺序。
- **Notes**: 这是只读审计加本组输出，不 commit/stage/revert。

## Task 2: 恢复共享目标可构建并固化测试/二进制基线

- **Status**: `completed`
- **Completion Evidence**:
  - `/tmp/d_unified_ws` 独立构建成功：消息、fast_livo_split、VFA（A/B/C exporter）和 Super 桥；未覆盖其他 agent 正在使用的 `/tmp/unified_abcd_ws`。
  - `/home/ywj/slam_data/output/d_unified_abc_20261208/baseline/task2_build_manifest.json` 记录 9 个 ELF 和源码哈希。
  - D split：depth/rgb/vio_match 通过，`test_split_types` 的 reprojection normal-equation 与 prior commit 两项 FAIL；Super 桥 2/2 通过；VFA `test_visual_adapters` 通过，`test_snapshot_retry` 的 “not-ready snapshot requeued” FAIL。失败分别转交 Task 7/8，未修改测试期望。
  - 为解除既有编译阻塞，仅在 `c_factor_exporter.cpp` 声明 `publish_mutex_`，未改变重试行为。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 只构建受影响的具体 target，避免其他方案半成品导致全量 colcon 失败：`fast_livo_split_types`、`test_split_types`、`test_depth_service`、`fl2_lio_node`、`fl2_vio_node`、`super_lio_split_bridge`、`visual_factor_adapters`、`test_snapshot_retry`、A/C exporter。
  - 若 C 仍有编译错误，仅做使现有设计自洽的最小补齐；若需要选择“完成半成品”或“回到可编译基线再实现”，依据 Task 1 的所有权证据决定，不删除他人代码。
  - 在无本任务活动回放时构建；若需保留旧二进制用于对照，使用新的 workspace/install 输出和哈希标识。
  - 保存 install ELF、build 未 strip ELF、消息库和关键 exporter 的 SHA256。
- **Acceptance Criteria Addressed**: AC-3, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-2.1: 上述实际涉及的 target 构建成功，D split 现有 3 项测试、Super 桥 2 项测试和 C retry 干净环境测试可执行；任何已知失败均单独记录，不以“全量构建被他人阻断”替代目标验证。
  - `rule` TR-2.2: 基线 manifest 记录每个实际 ELF 的路径和 SHA256，并能区分 build/install strip 差异；若源码与二进制不匹配，标记 `SOURCE_BINARY_MISMATCH`。
- **Notes**: 此任务不要求 A/C 新回归通过，只要求可编译、可运行现有测试并明确失败清单。

## Task 3: 提供统一回放入口、自动 domain 与拓扑/污染审计

- **Status**: `in_progress`
- **Completion Evidence (partial)**:
  - `fl2_experiment.py` 支持七种模式、自动/显式 domain、唯一话题、manifest、QoS/launch/ELF/关键源码哈希、进程组停止、拓扑快照、播放与 drain 生命周期。占用 domain 负例在创建输出前拒绝（`fault_probes/isolation_001/evidence.json`，domain 203/PID 94969）；`Run.stop()` 后外部对照 PID 仍存活。
  - 尚未闭环：受控外部 factor/frame 发布者导致 `CONTAMINATED` 的负例；递归后代/话题级发布者归属审计；TR-3.1 两次同配置字段一致性比较。历史 `runner_smoke/d_lio_20s_004` 的 CONTAMINATED 是本 run 的 ros2 CLI daemon 误判，不是外部因子证据，后续版本已排除。
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在 `solution_d_fastlivo2/scripts/` 实现统一 Python 入口（建议 `fl2_experiment.py`，复杂进程管理优先 Python 而非继续扩散 `/tmp` shell），支持 `d_lio_only`、`d_a`、`d_b`、`d_c`、`d_proxy_vio`、`native_lio`、`native_vio`。
  - 支持 `--bag/--start/--window/--rate/--cpus/--domain auto|N/--out/--native-fl2-prefix/--d-workspace/--msg-workspace/--adapter-workspace/--record-topic/--expected-node-sha256/--timeout/--grace/--drain-timeout`。
  - domain 自动选择必须枚举 `/proc/*/environ`、进程命令行和 participant 状态，不得使用固定起点加 run 序号；显式 domain 冲突时拒绝启动。
  - 为每次 run 设置唯一 frame/image-time/factor/visual-odom 话题前缀；FL2 LIO 硬编码轨迹话题则通过独立 domain 和 recorder 拓扑隔离。
  - 启动后审计预期节点、发布者、订阅和话题类型；无法解释的外部 factor/frame/image-time/odom 立即标 `CONTAMINATED` 并停止。
  - 保存 `manifest.json`、`topology.json`、`validity.json`、`nodes.log`、`play.log` 和停止前进程证据。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-8
- **Test Requirements**:
  - `rule` TR-3.1: 在有其他 ROS 进程的环境中连续两次启动同一 dry-run/短回放，所选 domain 均经空闲核验，manifest 中 ROS env、参数文件、QoS、话题 remap、CPU 和版本字段完整。
  - `rule` TR-3.2: 显式选择已占用 domain、模拟外部 factor 或外部 frame 时，入口分别拒绝启动或标记 `CONTAMINATED`，且不会启动第二个同话题 bag player。
  - `rule` TR-3.3: 停止逻辑只终止本 run 记录的进程/进程组；用伪造的“其他任务 PID”做 dry-run 时不会被选中，禁止全局进程名清理。
  - `rubric` TR-3.4: 配置扩展清晰度；scale 1-5；1 = 每种模式复制一套难以比较的脚本；3 = 参数可配置但仍有特殊分支散落；5 = A/B/C/native 共用生命周期和审计，仅模式配置声明差异；threshold >= 4。

## Task 4: 实时 TUM 录制、watchdog 与机器可读有效性状态

- **Status**: `in_progress`
- **Completion Evidence (partial)**:
  - recorder 逐条 flush、5 s 心跳、SIGINT/SIGTERM 正常关闭，保存 QoS/frame/child/行数/last_stamp。`fault_probes/recorder_signals_002/evidence.json`：BEST_EFFORT 与 RELIABLE 两类发布各 100 行，信号前后行数一致、metadata 对账通过。订阅使用 BEST_EFFORT，兼容两种发布可靠性。
  - `fault_probes/recording_failed_002/validity.json` 证明 recorder 启动失败会拒绝播放；`trajectory_health` 输出覆盖/末尾缺失/gap/path/max_step，run 生成排序去重 TUM。新增逐路 VIO 覆盖审计 `audit_required_trajectories.py`，避免 LIO 行数掩盖 `vio.tum` 缺失。
  - 新 runner 已补 `exit_class`、任何节点早期退出 -6/-11 fail-fast、QoS 不匹配检测和异常后的统一停止/退出码落盘。尚未完成：主动杀 recorder、停止图像时钟、停止 odom 的受控故障注入；完整输入/sync/processImu/队列/滞后计数。历史 `native_vio_20s_001` 的无轨迹实际是图像 QoS 配置错误，见其 `postmortem_classification.json`，不是 VIO 算法阻塞。
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 改造 `record_trajectory.py`：逐条 flush、定期 count/last_stamp 心跳、SIGINT/SIGTERM 正常关闭；记录 QoS、topic type、frame/child、remap，并同时输出原始消息时间/位姿元数据。
  - 每个 run 生成原始 TUM 和排序去重 TUM；recorder 退出或无法创建文件时传播 `RECORDING_FAILED`。
  - 在节点日志或独立 monitor 中统计 Lidar/IMU/image-time 输入、sync、processImu、Guard、状态帧、odom、VIO、factor 和队列/滞后；无法从现有日志可靠取得的计数，优先在 D 适配层增加低开销计数，不改主算法。
  - watchdog 分别检测无首帧、长时间无状态帧、odom 停更、DDS participant 错误、播放结束后仍追赶和 drain timeout。
  - 按实际 bag metadata 与 `--start/--window` 计算期望结束时间、末尾缺失、覆盖、最大 gap、路径长度和最大单步跳变。
- **Acceptance Criteria Addressed**: AC-2, AC-8
- **Test Requirements**:
  - `rule` TR-4.1: 回放过程中读取 TUM，最后一行 stamp 随最新消息增长；SIGINT 和 SIGTERM 后文件均保留全部已写行并正常 close。
  - `rule` TR-4.2: 杀掉 recorder 或向无效路径录制时，run 状态为 `RECORDING_FAILED`，不会生成“空轨迹但有效”的摘要。
  - `rule` TR-4.3: 停止图像时钟或停止发布 odom 的故障注入分别产生 `STALLED`/`ODOM_TIMEOUT`；完整 run 的首尾覆盖、gap、行数和排序去重结果与输入 bag 区间可对账。
  - `rule` TR-4.4: `validity.json` 至少区分 `CLEAN_EXIT`、`POST_SIGINT_SEGV`、`EARLY_CRASH`、`PLAYBACK_ERROR`、`STALLED`、`INCOMPLETE`、`DEGRADED`、`CONTAMINATED`，并给出可机器判定的 reasons。

## Task 5: 固化图像时间 relay 与统一 A/B/C 时基审计

- **Status**: `in_progress`
- **Completion Evidence (partial)**:
  - D 与 native wrapper 均启动唯一 image-time relay，拓扑显示 1 publisher/1 subscriber，offset=0.1；native LIO 三次与 native VIO 已完成 run 均有持续 LIO/VIO odom。
  - `unify_factor_audit.py` 汇总 2929 条 A/B/C 关联记录到 `factor_audit/unified_factors.csv`：host/factor/image-pose stamp、age、pose source、H/b、proposed/applied、dx、SSE、reject reason 可按 run+sequence join。默认已评估的 A/B/C 记录均为 `time_mode=image`、`pose_source=1`（history interpolation），未使用 source-image-pose 或 latest-host fallback。
  - 未闭环：旧 run 未记录独立 raw image header/exposure/applied-wall 字段，覆盖率为 0；relay 帧率/最近发布时间未形成机器可读心跳；scan sequence 与 C export 的 join 仅部分覆盖。因此不能宣称 TR-5.2/5.3 全部满足。
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 所有 LIO-only 配置显式启动并校验 `fl2_image_time_relay`，记录实际 image-time 话题、QoS、`img_time_offset`、帧率和最近发布时间；不得以打开 VIO 代替 LIO-only。
  - 分别记录 `split.vio_update_en`、`enable_fl2_vio`、B 注入、A reprojection/evaluate-only、C retry/depth 开关。
  - 统一 raw image stamp、exposure stamp、image cut time、host LIO stamp、scan sequence、factor publish time、pose source 和 lookup status；保留 A 的 `factor_stamp==exposure_stamp` 配对规则，不用 exporter sequence 代替。
  - `use_source_image_pose=true`、放宽 `max_factor_age`、latest-host fallback 等只能作为显式离线降级，并在 manifest/validity 标 `DEGRADED`。
- **Acceptance Criteria Addressed**: AC-2, AC-8
- **Test Requirements**:
  - `rule` TR-5.1: D LIO-only 与 native LIO-only 的 relay 均通过实际话题接收检查；LIO 日志存在持续的 processImu/stateEstimation/odom 证据，而非只有传感器回调。
  - `rule` TR-5.2: 同一图像/factor 的 raw、exposure、host scan 和 applied 时间可由 CSV/日志按键关联；A 按 exposure stamp 配对的既有断言仍通过。
  - `rule` TR-5.3: source pose、age 放宽、latest-host 和 scan reuse 均在 run 摘要中可见；普通在线对照默认使用 host history 插值，不得与源位姿离线组直接比较。

## Task 6: 定位并处置约 40 s 停更、固定位置缺口与退出 SIGSEGV

- **Status**: `in_progress`（未达到完成/根因归因门槛）
- **Current Evidence**:
  - 当前哈希 `531539…e93` 的 D LIO 五次有效完整 run 与当前原生 `355cbf…05c5` 三次完整 run 均收到全部 1355 个 LiDAR 回调，VoxelMap 更新数与轨迹行数一致，无 -11；最大 odom gap 分别为 0.6–1.6 s（D）和 0.3–1.4 s（native），不是旧约 40 s 停更。见 `repeats/run_timelines.{json,csv}`、`repeats/lio_5valid/`、`repeats/native_lio_3valid/`。
  - 没有当前二进制的停更线程栈或 SIGINT 后 SEGV gdb backtrace。其他输出目录的旧 gdb 日志属于不同二进制/Super 节点，不能用于本任务归因。因此只能记录“未复现”，不能声称根因已修复或完成上游最小复现；未修改 FL2/Super 主算法。
- **Priority**: high
- **Depends On**: Task 5
- **Description**:
  - 先复现一次 D LIO-only 和一次 native LIO-only，保存最后 Lidar/IMU/image-time、sync 队列、Guard、process/odom 计数、CPU/affinity、播放速率和处理滞后。
  - 对主线程/worker 做低侵扰栈采样；如崩溃，使用 gdb 获取一次 SIGINT 后 backtrace。不得用 ASAN 全量慢放替代 Release 结论。
  - 优先检查 D 的订阅队列、relay、历史 mailbox、锁、executor 和录制/日志阻塞；只修改适配层可控的生命周期和背压。
  - 按“先停止输入/worker，再销毁 mapper、点云、订阅和 executor”的顺序修复；若证据指向 FL2/Super 主算法，整理最小复现、线程栈和具体行号并标记上游阻塞。
  - 连续 3 次完整 LIO-only 验证；若同一配置连续 2 次无法解释地停更，停止批跑并提交证据。
- **Acceptance Criteria Addressed**: AC-4
- **Test Requirements**:
  - `rule` TR-6.1: 每次复现都有 `stall` 时间线、最后输入/状态/odom 时间、gap 和线程状态；失败 run 保留为 `STALLED`/`INCOMPLETE`，不得从统计中静默删除。
  - `rule` TR-6.2: 至少一次 SIGINT 后 SEGV 有 backtrace 和归属；适配层修复后对应回归或连续退出测试通过；若属上游，明确标记 `POST_SIGINT_SEGV` 且证明轨迹已完整落盘。
  - `rubric` TR-6.3: 根因/归属证据质量；scale 1-5；1 = 只有现象；3 = 有计数和栈但无法定位；5 = 根因修复或可复现上游最小用例，并有连续 3 次覆盖结果和残余风险；threshold >= 4。
- **Notes**: 若需修改主算法，在此停止并等待负责人授权。

## Task 7: 完成 A 重投影数值、非单位外参与真实 dump 回归

- **Status**: `completed`
- **Completion Evidence**:
  - 根因定位为 b 符号与当前 J/r 约定不匹配：`J=d(pred)/dx`、`r=obs-pred`、代价 `0.5||r||²`，下降方程为 `Hdx=+Jᵀr`；`poseInformationUpdate` 同样使用 `information += b6`。已统一实现和测试注释，cap 仍对 H/b/whitened rows 同 scale。
  - `test_split_types.cpp` 增加固定点集/固定权重的数值梯度、真实 FL2 commit 和非单位 `T_bc/T_il/T_lc` 链测试；统一构建后 `test_split_types` 通过，D split 4/4。
  - R0g 6 个、R0i 31 个可重建因子中 36 个进入汇总（R0i 6 个缺 host debug 被跳过），normal/prior 提议后同点集 SSE 均下降。结果在 `/home/ywj/slam_data/output/d_unified_abc_20261208/a_numeric/real_dump_results.csv`；prior 仅使用导出的 6 个对角元，不是完整 19×19 协方差。
  - 真实回放闭环：`runs/a_eval60_reproj_002` 的 314 条 trace 中 271 evaluated_only、43 rejected、0 applied；271/271 的 `b·dx>0` 与 `dxᵀHdx>0`，268/271 同点平均残差下降、261/271 同点 SSE 下降。`runs/a_inject60_001` 的 313 条中 228 applied、85 rejected；228/228 `b·dx`/`dxᵀHdx` 为正，227/228 同点平均残差下降、224/228 SSE 下降。4 个 SSE 微增均为单轮、步长约 1e-5 rad/2–5e-5 m、SSE 仅增 0.00005–0.015 px²（基数约 392–454），诊断 SSE 未加权。汇总：`a_numeric/summarize_live_eval.py` 生成的 `a_live_eval_summary.json`。
  - 结论边界：证明数值方向与 proposed/applied 记账正确，不等于证明 A 的轨迹精度提升；未做权重扫描，也未取得独立真值。
- **Priority**: high
- **Depends On**: Task 2；可与 Task 3–6 串行协调
- **Description**:
  - 核对当前 `factor_adapter.hpp` 的 sign、cap、row-wise whitening 和 `poseInformationUpdate<19>`，将 sign 测试明确区分 uncapped 梯度校验与 capped 求解一致性。
  - 增加非单位 `T_bc/T_il/T_lc` 下的解析 Jacobian 数值差分、图像位姿扰动、host history 位姿和 FL2 世界系平移施加串联测试。
  - 使用 R0g/R0i 的 `a_factor_observations.csv`、`reproj_probe.csv` 和真实相机/外参构建离线回归：同一有效点集、同一二维范数，求解前后残差平方和必须下降。
  - 若离线通过而真实 evaluate-only 不下降，按 cap、线性化步长、prior、时间/外参、点集变化逐项定位；不得通过增大 info scale 或放宽门限掩盖。
  - 修复后串行运行短 evaluate-only，再决定是否进行真实注入；真实注入与 6D 对照必须同 scan、同点、同图像配对、同 pose source/age 门限。
- **Acceptance Criteria Addressed**: AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-7.1: cap 前后 H/b 与 `sqrt_weights` 行满足同一 scale；解析投影 Jacobian 各列数值差分在规定容差内，非单位外参测试通过。
  - `rule` TR-7.2: normal-equation 与 FL2 prior-constrained pose-only commit 均使同一真实 dump 点集的残差平方和下降；输出 before/after、dx、H、b 和有效点数。
  - `rule` TR-7.3: evaluate-only 的 `proposed_dp/dr` 不被记录为 applied；真实注入另行记录 applied、rejected、stale 和提交前后同点残差。
  - `rule` TR-7.4: 若真实回放仍不收敛，任务保持 `in_progress` 或形成明确阻塞证据，不宣称 A 已修复，不进入权重扫描。

## Task 8: 闭环 C 首发/重试/reset 状态机、payload 与锁序

- **Status**: `completed`
- **Completion Evidence**:
  - `snapshot_retry.cpp/.hpp`：terminal 使用 entry.generation；新增精确 claim 校验、duplicate/stale 终态、容量淘汰 key、bounded terminal generation 和完整事件名。
  - `c_factor_exporter.cpp`：首发统一 `beginFirstAttempt`，所有结果经 `completeProcessing`；`RetryPayloadStore` 按 `(key,generation)` 释放/保留载荷；reset/publish 使用 `publish_mutex_ -> history_mutex_` 与 in-flight reservation，实际 ROS publish/trace 不持锁。
  - `test_snapshot_retry.cpp` 覆盖首发重复回调、重复完成、过期/失败、容量淘汰、missing payload、reset 后同 key 新 generation 和旧事件隔离。独立 CTest 1/1 通过；统一 VFA CTest 2/2 通过。
  - 尚未做真实 ROS 慢发布/reset 并发与 TSan；运行时对账列入后续短回放，不作为已完成的并发压力证明。
- **Priority**: high
- **Depends On**: Task 2；与 Task 7 不并行写共享 adapter
- **Description**:
  - 让 `onSnapshot()` 对所有首发统一使用 `beginFirstAttempt()`，随后与 timer claim 一样经 `completeProcessing()` 收敛；核对 `schedule()` 的 attempts 语义，避免首发/重入队 +1 偏移。
  - `terminal()` 使用 `entry.generation`；`recordRetryEvents()` 为 `kScheduled` 等所有枚举提供合法名称。
  - 在 expired、capacity eviction、published、failed、stale、missing payload、reset 和重复终态路径同步释放 `retry_snapshots_`；容量淘汰事件必须携带被淘汰 key。
  - reset 与 publish 统一 `publish_mutex_ -> history_mutex_` 锁序；锁内不做 ROS publish、trace I/O 或深度搜索；旧 generation 的 claim 不得发布或重复计数。
  - 扩展 `test_snapshot_retry.cpp`：queued→ready 后重复 callback、published/failed/expired 后重复 callback、claimed 时重复 callback、reset 与重入队交错、kScheduled、missing payload 和超容量载荷有界。
- **Acceptance Criteria Addressed**: AC-6, AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 状态矩阵中同 generation 同 key 最多一次发布；旧 generation 终态不重复计数/发布，`terminal.generation` 与入队 entry 一致。
  - `rule` TR-8.2: 连续超过 capacity 的过期/重复/reset 输入后，`retry_snapshots_.size()` 与 queue+in-flight 对账且有界；missing claimed payload 会终止并释放 claim。
  - `rule` TR-8.3: 慢 publish/trace 时 history 更新不被阻塞；并发测试或等效审查未发现锁序反转。
  - `rule` TR-8.4: retry trace 中 published/retry_published/scheduled/expired/evicted/reset/duplicate 的数量与队列 counters、export trace 可对账。

## Task 9: 修复 C 真实图像尺寸并重建七组健康汇总

- **Status**: `completed`
- **Completion Evidence**:
  - `c_factor_exporter.cpp` 使用 scaled calibration width/height，并在实际图像到达后以其真实尺寸覆盖；未知时 `nullopt`（不显式设边界），不再使用 `cx*2/cy*2`。
  - `test_depth_service.cpp` 增加 640×512 的 (639,511)、u=640、v=512、负坐标和未知边界测试；重新编译后 CTest 1/1 通过，`c_factor_exporter` 编译通过。
  - 新增 `scripts/analyze_c_run_health.py`，修正为 `pre_visual.tum/post_visual.tum/vio_post.tum`，缺失保持 null。七组重算输出在 `/home/ywj/slam_data/output/d_unified_abc_20261208/c_health/seven_runs/`。
  - 核对 `FCUR_depth90b`：33,306 external queries、1,636 KF-valid、1 metric_rejected；两个 VIO run 各保留 3 个 >1 m 相邻位移，未作精度推断。
- **Priority**: medium
- **Depends On**: Task 8
- **Description**:
  - 从 C 实际 scaled 图像/标定或 D 相机参数传递 width/height；未知时安全回退并记录原因，不再用 `llround(cx*2)/llround(cy*2)` 猜测边界。
  - 增加 640×512、cx≈313.456795、cy≈261.399612 的边缘/越界测试，确保 scale 不重复应用。
  - 修正 `analyze_improvements.py` 的 `pre_visual.tum`、`post_visual.tum`、`vio_post.tum` 读取；缺失保留 null，不写成健康 0。
  - 重算既有七组 comparison，并核对 33,306 完成记录及 D 1,637/C valid 1,636 的单次 stereo-range 差异。
- **Acceptance Criteria Addressed**: AC-7
- **Test Requirements**:
  - `rule` TR-9.1: u=639、v=511 的合法查询不被错误宽度拒绝；u=640、v=512、负坐标仍拒绝；K/scale 断言通过。
  - `rule` TR-9.2: 七组新 JSON/CSV 包含 pre/post/VIO 的行数、覆盖、速度和 >1 m 跳变；缺失文件为 null；已知总数和一次 metric rejection 差异有核对记录。
  - `rule` TR-9.3: 新参数快照记录 scaled width/height 来源，历史 run 不被覆盖。

## Task 10: B 回归与 A/B/C 统一因子审计字段

- **Status**: `in_progress`
- **Completion Evidence (partial)**:
  - B 默认三次完整回放均有效；`b_full_001` 676 applied/324 stale/0 rejected，`b·dx` 与 `dxᵀHdx` 均为 676/676 正。共享 adapter 的符号修复会有意改变 B 的更新方向，因此不能要求与旧符号版本逐位一致。
  - `factor_audit/unified_factors.csv` 汇总 2929 条 A/B/C 记录；source/sequence/host/factor/image-pose stamp、pose source、age、H/b/dx/proposed/applied 可关联。`factor_info_scale` 已核实同时乘 H/b，信息权重等效 s²；B 默认 s=1，`b_info_ratio` 是另一项先验协方差上限。
  - 未完成：同输入、同 blocks 的修复前/后 decision/weights 对照；旧 run 的 raw image/exposure/applied-wall 覆盖为 0。AC-8 不能按满分验收。
- **Priority**: high
- **Depends On**: Task 5；A/C 相关修改完成后合并核对
- **Description**:
  - 保持 B FIFO=1、6D pose-only、prior covariance 提交后恢复和既有协方差生命周期；不重复扫描 prior×10/100、info scale、迭代次数等已诊断参数。
  - 统一 A/B/C 的 source、frame/sequence、exposure/host/applied stamp、pose source/lookup、age/gap、valid/quality、used/outlier、H/b/dx、proposed/applied、提交前后协方差和退出状态。
  - 确认 B 的 `factor_info_scale=s` 同时作用于 H/b，信息矩阵实际为 `s²` 的既有语义在 manifest 明示。
  - 跑一次 B 短/中程回归，确认共享 adapter 修改未改变默认 B 的决策与权重；若有差异，使用同输入 blocks/decision/weights 对比解释。
- **Acceptance Criteria Addressed**: AC-3, AC-8
- **Test Requirements**:
  - `rule` TR-10.1: B 默认配置的既有单元测试和一次真实回放通过，applied/rejected/stale/duplicate 计数可审计，未出现 A/C 共享代码导致的未知 factor source 或 topic 污染。
  - `rule` TR-10.2: 同输入下 B 的 blocks、decision、weights 与基线一致；若不一致，必须定位到有意修复并记录行为变化。
  - `rubric` TR-10.3: 跨方案审计可用性；scale 1-5；1 = 字段各自为政；3 = 可通过人工 join 对账；5 = 统一键和字段可直接生成同窗口配对表并区分 proposed/applied/degraded；threshold >= 4。

## Task 11: 连续完整 run、同配置离散度与失败率实验

- **Status**: `completed`（既定 D LIO/D+B/native LIO/native VIO 重复已完成；A/C 未做全量精度重复，见残余项）
- **Completion Evidence**:
  - D LIO 7 次尝试/5 次有效；D+B 3 次均有效；native LIO 3/3 有效；native VIO 002–004 三次均有效，pre/post 各 1023 行、vio 1022 行，最大 gap 均约 0.201 s。native VIO 001 为相机参数/QoS 配置失败与手动中止，20s_001 为 QoS 失败；D LIO 002/003 为早期 runner 参数错误。所有失败尝试保留原目录，未计入有效样本。
  - 汇总：`repeats/lio_5valid/`、`repeats/b_3valid/`、`repeats/native_lio_3valid/`、`repeats/native_vio_3valid/`、`repeats/required_trajectory_coverage.json`。14 个正式有效候选的 pre/post/vio 已逐流独立审计通过。
  - 限制：D LIO 有效帧 725–956，覆盖/Gap 离散仍明显；这不是完全同帧数的配对实验。A/C 未做全量精度重复，不能用 B/native 结果代替。
- **Priority**: high
- **Depends On**: Task 6, Task 10；A/C 只有在各自解阻后加入
- **Description**:
  - 先做 3 次试点：D LIO-only、D+B 默认配置；确认稳定性、运行成本和 domain/CPU 空闲后，再决定是否扩展到各 5 次。
  - 原生 LIO-only、原生 VIO 各计划 3 次；若上游阻塞，保留 `BLOCKED` 证据，不用 D proxy VIO 替代。
  - 每次使用新输出目录、独立已核实 domain、相同 bag 区间/rate/参数和空闲 CPU；串行执行，不在活动回放时编译。
  - 汇总全部 run 的完整性、末尾缺失、最大 gap、Guard、队列/延迟、路径长度、终点分布、覆盖和失败原因；主精度表只使用预先定义的有效 run。
- **Acceptance Criteria Addressed**: AC-9
- **Test Requirements**:
  - `rule` TR-11.1: 每个配置至少有 3 次连续尝试及完整有效性清单；有效 run 满足实际 bag 区间、末尾 2 s、无 >3 s 空洞等既定门槛，DEGRADED/失败 run 在附录全量列出。
  - `rule` TR-11.2: 汇总给出各配置样本数、均值、标准差或中位数、极差、失败/剔除数量和每次轨迹覆盖；不得只报告最佳 run。
  - `rubric` TR-11.3: 离散度足以支撑后续效应判断；scale 1-5；1 = 单次/混杂 run；3 = 有统计但 CPU/覆盖仍有明显差异；5 = 有效帧/区间基本一致，效应量可与 run-to-run 波动比较并明确是否值得继续调参；threshold >= 4。

## Task 12: 建立可复现的轨迹坐标、对齐、RPE 与独立精度证据链

- **Status**: `in_progress`（独立真值项未满足）
- **Completion Evidence (partial)**:
  - `trajectory_accuracy.py` 通过合成 SE3/Sim3、非单位 `R_il/t_il` 原点往返、短重叠拒绝和 RPE 自测。结果保存输入/脚本 SHA256、完整命令、外参、R/t/s、共同窗口、匹配率、覆盖和逐 run 指标。
  - 重要纠错：D 的 `pre/post_visual_odom` 与 native `/aft_mapped_to_init` 均为 IMU 原点。早期 `evaluate_*_repeats.sh` 错把 D pre/post 当 LiDAR 并再减杆臂，旧 4–6 cm 结果作废；新结果在 `crosscheck_v2/`，使用 `--origin imu`。native `/aft_mapped_lidar_to_init` 与 `/vio/odom_lidar` 才是 LiDAR 原点。
  - 无独立真值：`accuracy/ground_truth_audit.json` 记录本地 bag 只有 IMU/LiDAR/图像，公开论文将 Retail Street 置于自采私有数据部分，未找到公开独立轨迹。官方 FL2 仅作相对参考；不得声称绝对 ATE 提升。脚本只有显式 `--independent-ground-truth --ground-truth-source` 才改变真值标记。
- **Priority**: high
- **Depends On**: Task 4；可与 Task 11 并行开发分析，但不修改正在运行的节点
- **Description**:
  - 确认官方 FL2 轨迹的原始话题、原点、时间戳和生成方式；统一 IMU/LiDAR 原点：`T_wi=T_wl T_il^-1`，相机位姿使用 `T_wc=T_wi T_ic`，不得混用相机系 VIO odom。
  - 固定共同时间区间、最近邻/插值容差、严格递增与去重、SE(3) 或 Sim(3) 选择、是否允许尺度、RPE lag 和 gap 排除规则；保存对齐前后轨迹、R/t/s 和评估命令。
  - 查找并验证 Retail Street 独立真值/控制点/外部定位；若没有，明确官方 FL2 只是相对参考，另用独立闭环/地图指标作诊断并说明其非真值性质。
  - 分析脚本对空 TUM、短轨迹、时间不覆盖和重复时间戳返回显式错误，不得输出误导性的 0 ATE。
- **Acceptance Criteria Addressed**: AC-9, AC-10
- **Test Requirements**:
  - `rule` TR-12.1: 用已知合成刚体变换验证 Kabsch/Umeyama 方向、尺度和杆臂换算；固定测试集上的 ATE/RPE 可重复，空/短/不覆盖轨迹不会生成排名。
  - `rule` TR-12.2: 每个评估 run 保存原始/匹配轨迹、对齐矩阵、样本数、共同窗口、命令和真值/参考来源；第三方可从归档重新生成相同表格。
  - `rubric` TR-12.3: 精度结论证据等级；scale 1-5；1 = 未对齐单次轨迹；3 = 有官方 FL2 相对 ATE 和重复性但无独立真值；5 = 有经验证的独立真值/外部指标、统一区间与完整不确定度说明；threshold >= 4。若独立真值不可得，记录为未满足项并请用户决定是否接受相对评估作为最终验收。

## Task 13: 原生 LIO/VIO 同口径对照与差距分解

- **Status**: `completed`（A/C 全量视觉对照仍未完成，不能宣称 AC-10 全部满足）
- **Completion Evidence**:
  - 原生 wrapper 与 D 共用 Retail bag、`retail_fl2.yaml`、相机标定、img offset=0.1、CPU 4–7 和 0.25× 播放；native ELF 独立重建并校验 SHA256 `355cbf…05c5`。原生 VIO 保持 `split.vio_update_en=true`，录制真实 `/vio/odom_lidar`，未使用 proxy。
  - 运行差异已记录：native VIO 图像订阅要求 RELIABLE，故该模式 bag QoS 使用 reliable；其他模式保持原 best-effort 图像 offer。该差异属于订阅兼容性，不作为视觉模型效应。
  - 固定共同窗口 `946685439.099652–946685572.699341` s、SE3、`max_dt=0.03 s` 的最终相对结果：D LIO 5 次平移 ATE RMSE 3.82±0.93 cm，D+B 3 次 3.47±0.08 cm，native LIO 3 次 3.43±0.38 cm；D+B−D LIO 为 −0.35 cm，小于 D LIO run-to-run 标准差，不能宣称提升。native VIO 三次 `vio.tum` 为 1.28±0.05 cm、姿态 RMSE 0.501±0.102°。见 `crosscheck_v2/common_window/summary.json`、`gap_decomposition.{json,csv}`。
  - 差距分解只作非配对描述：完整光度 patch、视觉地图、联合状态耦合、有效帧/覆盖与 QoS/运行差异没有完全分离，不能把全部差值归因于某一个模型模块。A/C 未加入全量精度表。
- **Priority**: medium
- **Depends On**: Task 11, Task 12
- **Description**:
  - 在相同 FL2 commit/静态库/Eigen flags、bag 区间、offset、内外参、Guard、QoS、CPU/播放策略和评估区间下运行 native LIO、native VIO、D LIO 和已解阻的 D 视觉方案。
  - native VIO 不关闭原生 `split.vio_update_en`；D+B/A/C 明确关闭原生 VIO，仅保留对应顺序因子路径；D proxy VIO 单独归类，不与 B 混称。
  - 分别输出 native LIO↔D LIO、D LIO↔D 视觉、native LIO↔native VIO、D 视觉↔native VIO；共同窗口和完整区间均报告（若不同）。
  - 将运行/输入差异（掉帧、gap、factor age、pose source、覆盖）与模型/状态耦合差异分开；记录完整光度 patch、视觉地图、联合状态与顺序 6D 更新的架构边界。
- **Acceptance Criteria Addressed**: AC-10
- **Test Requirements**:
  - `rule` TR-13.1: 每一行差距表可追溯到至少一个有效 run、manifest、轨迹和评估命令；被阻塞的 native VIO 或某方案以 `BLOCKED` 标记，不用其他方案冒充。
  - `rule` TR-13.2: 对照配置除被研究变量外无未记录差异；二进制、参数、图像 offset、外参和时间窗口经自动 diff 或人工审计确认。
  - `rubric` TR-13.3: 差距归因可信度；scale 1-5；1 = 只比较最终 ATE；3 = 有输入/覆盖统计和分层差值；5 = 能定量区分运行/输入差异与视觉模型/状态耦合差异，并明确无法分离的部分；threshold >= 4。

## Task 14: 最终回归、证据归档与全新独立 Review

- **Status**: `in_progress`
- **Completion Evidence (partial)**:
  - `final_test_logs/`：D split 4/4、VFA 2/2、Super 桥 2/2、轨迹精度自测通过；相关已跟踪文件 `git diff --check` 通过。新 Python 文件另做 py_compile 与两轮只读 review，review 发现的 bag 退出、逐流 watchdog、自定义路径、TUM 排序、Sim3 RPE、ELF 对账和停止边界已修复。
  - 故障证据：domain 占用与进程组隔离 `fault_probes/isolation_001/`；SIGINT/SIGTERM 与两类发布 QoS `recorder_signals_002/`；recorder 死亡、SIGSTOP odom 停更、外部 factor+frame 进程污染、缺失流 `NO_FIRST` 均有 run 记录；dry-run 配置一致性通过；子目录录制和运行 ELF `VERIFIED` 见 `path_elf_001/run/`。
  - 未完成/不满足：独立真值；当前二进制的停更线程栈和 SEGV backtrace；C TSan/真实 reset 并发；话题端点级污染归属；raw/exposure/applied-wall 完整审计；A/C 全量精度重复；Task 10 的同输入 B blocks/decision/weights 基线对比。未 stage/commit，未回滚他人改动。
- **Priority**: high
- **Depends On**: Task 1–13 中所有未取消项
- **Description**:
  - 运行 D split、Super 桥、A 重投影、C retry/depth 和 B adapter 的相关测试，执行 `git diff --check`，保存本任务改动文件清单和未提交状态。
  - 核对所有 AC/TR 证据和 run 分类；未解决的上游问题、独立真值缺失和未完成重复次数必须显式列出，不能标记完成。
  - 队列排空后创建 `review.md`，由全新只读 reviewer 审查代码、测试、manifest、轨迹和统计结论；若 fail，将每个 actionable finding 物化为 Issue 后重新实施和复审。
- **Acceptance Criteria Addressed**: AC-1–AC-10
- **Test Requirements**:
  - `rule` TR-14.1: 所有最终涉及 target 的测试和 `git diff --check` 通过；`git status` 精确列出本任务改动，未 stage/commit，未回滚他人修改。
  - `rule` TR-14.2: 每个 AC 都有可定位的独立证据；每个失败/排除 run 都有原因；所有 review actionable findings 均进入 pending issue 队列。
  - `rubric` TR-14.3: 交付可审计性；scale 1-5；1 = 只有口头结论；3 = 有日志和摘要但部分路径缺失；5 = 入口、命令、二进制/参数哈希、原始轨迹、评估变换、失败分类和架构限制齐全，第三方可复现；threshold >= 4。
