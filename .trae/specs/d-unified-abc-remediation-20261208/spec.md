# D 统一承接 A/B/C 对接整改与精度评估 - 需求规格

## Overview

- **Summary**: 将 D 的实验基础设施、A/B/C 三条视觉因子链路和 FL2 对照评估纳入同一套可隔离、可复现、可审计、可回归的工作流；先恢复实验有效性与共享代码可编译性，再解决算法阻塞，最后进行同口径重复性、相对差距和独立精度评估。
- **Purpose**: 避免多 agent 并行造成的 ROS 串扰、旧二进制误记、半编译状态、失败 run 被静默排除，以及把修正量、轨迹长度或与官方 FL2 轨迹的差异误称为绝对精度提升。
- **Target Users**: 负责 D 集成、A/B/C 各方案调试、原生 FL2 对照和后续精度验收的开发者。

## Goals

- 同一入口支持 D LIO-only、D+A、D+B、D+C、D proxy VIO、原生 LIO-only、原生 VIO 的串行实验。
- 每次运行具备独立 domain/话题、完整版本与参数清单、实时落盘轨迹、进程拓扑、输入/状态计数和机器可读有效性分类。
- 共享适配层和 A/C 当前源码从“未知或半编译”恢复为可验证的一致状态，且不回滚其他 agent 的有效修改。
- A 的重投影方向、非单位外参、cap 标度和真实 dump 数值回归通过；真实 evaluate-only 的同点残差有可解释结论。
- C 的首发/排队/重试/reset/代际/载荷释放满足并发与有界性要求，真实图像边界和健康汇总得到修复。
- B 保持已有的 6D 顺序更新路径，并与 A/C 使用一致的时间、位姿来源、门控和审计口径；不重复扫描已完成的权重参数。
- 在完整有效 run 上量化同配置离散度，并分解运行/输入差异、视觉边际作用和架构差异。
- 明确区分官方 FL2 参考轨迹、独立真值/外部定位指标和同 run 诊断量。

## Non-Goals

- 不在 P0 实验有效性解决前继续扫描 B 权重、A 信息尺度或 C 深度/新鲜度门限。
- 不承诺 D+B、D+A 或 D+C 达到原生完整光度 VIO 的精度。
- 不修改 A/B/C 方案自己的算法目录、`third_party/FAST-LIVO2-ROS2` 或 `third_party/Super-LIO` 主算法；若证据指向这些位置，提交最小复现和阻塞证据，等待授权。
- 不 commit、不 stage、不 push、不回滚其他并行任务的改动。
- 不执行全局 `pkill`、不清理 `/dev/shm`、不删除他人输出或终止未核实归属的进程。
- 不通过复制点、伪造时间戳、放宽门限、挑选最佳 run 或混用不同覆盖区间制造“提升”。
- 本轮不把 Super 代理 VIO 的开环结果等同于闭环 D+B，也不把 Super 速度/零偏转换直接视为完整 19 维状态融合。

## Background & Context

三份交接分别是：

1. `solution_d_fastlivo2/D_REMEDIATION_FOR_ACCURACY_EVAL_20261208.md`：要求先完成 domain 隔离、image-time relay、约 40 s 停更、完整轨迹、实时 TUM、二进制哈希、SIGINT 分类和重复性评估。
2. `/home/ywj/slam_data/output/fl2_lio_a_reprojection_20261208/ISSUES_FOR_D_AGENT.md`：A 的时基和源端几何已修复，但重投影 H/b 符号、cap、非单位外参和真实注入残差仍需闭环。
3. `.trae/specs/fl2-c-vio-improvements-20261208/ISSUES_FOR_D_AGENT.md`：C 的快照重试存在代际、去重、并发锁序、payload 生命周期、真实 scaled 图像尺寸和汇总文件名问题。

2026-12-08 制定本计划时的只读核对表明，磁盘内容已与旧交接部分不同：

- A 的 `accumulateReprojection()` 当前使用 `b -= J^T r`，cap 对 H/b 使用同一标度；`test_split_types` 已含 sign、row-wise whitening 和梯度诊断，且在本会话先前增量构建中通过。仍需单独核对真实 dump、非单位 `T_bc` 和真实 evaluate-only 结果。
- C 已声明 `publish_mutex_`，`processSnapshot()` 已将 ROS publish/trace 移出 history 锁；但 `terminal()` 仍返回 `generation_`，`kScheduled` 未列入 `recordRetryEvents()` 的 switch，`onSnapshot()` 未统一使用 `beginFirstAttempt()`，reset 未按 `publish_mutex_ -> history_mutex_` 加锁，过期/淘汰路径的 payload 释放仍需闭环，深度宽高仍由 `cx_*2/cy_*2` 推断。
- D 的 `record_trajectory.py` 已逐条写文件但没有显式 flush、SIGTERM 处理、心跳和 QoS/frame 元数据；`scripts/` 尚无统一 replay/manifest/watchdog 入口。
- 本会话先前的 Super 几何实验出现过双 bag player 同 Domain 污染、DDS participant 耗尽、雷达/IMU 缺口和后段 LIO 失稳。这些证据进一步说明必须先隔离和分类运行问题，再比较算法。
- Retail Street 可获得的官方 FL2 轨迹不是独立真值。FL2 同时存在 IMU 原点 `/aft_mapped_to_init` 和 LiDAR 原点 `/aft_mapped_lidar_to_init`，Super pre/post 为 LiDAR 原点，评估前必须统一时间、原点、轴向和外参。

## Functional Requirements

- **FR-1 统一配置入口**：提供版本化的 `d_lio_only`、`d_a`、`d_b`、`d_c`、`d_proxy_vio`、`native_lio`、`native_vio` 配置；支持 bag、start、window、rate、cpus、domain、out、workspace/prefix、record-topic、expected SHA256、timeout、grace 和 drain timeout。
- **FR-2 隔离与拓扑审计**：启动前枚举相关 ROS 进程和 domain，自动选择已验证空闲域或接受显式域；运行中记录预期/实际节点、发布者、话题类型和外部输入，发现无法解释的 factor/frame/image-time/odom 时标记 `CONTAMINATED` 并停止该 run。
- **FR-3 一致时间源**：所有 LIO-only 入口显式启动并校验图像时间 relay；记录图像 raw/stamp、offset、QoS、帧率和 LIO 实际使用的时间。A/B/C 的图像曝光、host scan/anchor、factor age、source pose 和 history gap 使用统一审计字段。
- **FR-4 完整运行判定与 watchdog**：分别统计输入 Lidar/IMU、`sync_packages`、`processImu`、Guard pass/skip、状态更新、odom 发布、图像、factor 接收/过期/重复/应用和 VIO 处理；对无状态帧、odom 停更、队列积压、DDS 错误和处理滞后分类为 `STALLED`、`INCOMPLETE`、`DEGRADED` 或 `PLAYBACK_ERROR`。
- **FR-5 实时轨迹与元数据**：录制器逐条 flush，定期输出 count/last stamp 心跳，处理 SIGINT/SIGTERM；保存话题类型、QoS、frame/child、remap、原始消息元数据、原始 TUM 和排序去重 TUM。录制失败必须使 run 失败。
- **FR-6 版本可追溯**：记录实际运行 ELF 的 SHA256、`/proc/<pid>/exe` 哈希、build ELF 哈希、消息库/exporter/静态库/launch/QoS/参数哈希、源码 HEAD/diff/关键文件哈希、完整默认参数快照、环境、CPU affinity、bag offset/rate/window 和起止时间。
- **FR-7 退出分类**：区分 `CLEAN_EXIT`、`POST_SIGINT_SEGV`、`EARLY_CRASH`、`PLAYBACK_ERROR`、`WATCHDOG_ABORT` 和 `CONTAMINATED`；保留可复现 backtrace，并优先在适配层修复生命周期问题。不得用 SIGKILL 或忽略 SIGINT 伪造干净退出。
- **FR-8 A 阻塞闭环**：证明 cap 对 H/b/whitened rows 一致；覆盖非单位外参的投影 Jacobian、host 位姿扰动和状态施加方向；用真实 dump 验证求解后同点残差平方和下降，并区分 evaluate-only 的提议修正与真实 applied。
- **FR-9 C 并发与重试闭环**：同一 generation 的同一 key 最多发布一次；首发、排队、重复回调、claim、完成、过期、容量淘汰、missing payload 和 reset 均走统一终态协议；所有终态释放快照载荷；trace 的 generation/result/attempts/queue size 可对账。
- **FR-10 C 图像与健康汇总**：从真实标定或图像参数取得 scaled 宽高，Retail 期望 640×512；边缘像素和越界像素均有回归。汇总读取实际存在的 `pre_visual.tum`、`post_visual.tum`、`vio_post.tum`，保留缺失值为 null，并核对 33,306 与 1,637/1,636 的已知计数差异。
- **FR-11 B 对接一致性**：保留 FIFO=1、当前 6D 位姿提交和既有协方差生命周期；统一 factor source、sequence、scan/exposure/host 时间、pose source、age/gap、H/b/dx、applied/rejected 和轨迹跳变记录。默认不更新速度/零偏/重力。
- **FR-12 精度评估与差距分解**：固定评估区间、时间匹配阈值、坐标原点、SE(3)/Sim(3) 规则和 RPE 定义；保存原始/对齐轨迹、变换矩阵、评估命令和逐 run 结果。至少分解 LIO 适配差异、各视觉方案边际作用、原生 VIO 边际作用和最终差距。

## Non-Functional Requirements

- **NFR-1 可重复性**：同一配置在隔离条件下连续两次启动，除时间戳/PID/输出路径外，domain 选择规则、节点拓扑、参数、QoS 和版本清单可复现；实验串行执行，不与其他高负载回放绑定同一 CPU。
- **NFR-2 最小改动**：优先修改 `solution_d_fastlivo2` 内适配、脚本、测试、配置和文档；共享文件由本计划统一协调，禁止并行 agent 同时写同一文件。
- **NFR-3 性能与低扰动**：审计和 trace 不得在 history 锁内进行 ROS publish 或文件 I/O；watchdog 采样开销可忽略；不为了诊断引入全量点云复制或同步阻塞。
- **NFR-4 有界资源**：C 的 retry queue、payload map、terminal 去重、history 和 scan cache 均有明确容量；过期/reset 后实际内存载荷同步释放。
- **NFR-5 证据完整**：失败 run 保留目录、日志、manifest 和分类原因，不覆盖历史结果，不静默从统计删除；主精度表只纳入预先定义的有效 run，附录列出全部 run。
- **NFR-6 构建一致性**：活动回放期间不覆盖正在使用的 install；需要新二进制时使用新 workspace/build 输出或在无本任务回放时构建，并重新生成哈希清单。
- **NFR-7 平台与 ABI**：保持既有 Eigen native flags 仅用于指定 FL2 适配目标，不扩散到消息/测试；非 x86_64 不强制 `-march=native`；混链前核对 Eigen 对齐和符号。

## Constraints

- **Technical**: ROS 2 Humble、CycloneDDS/FastDDS 按脚本固定；本机为 Windows + WSL Ubuntu，复杂 shell 逻辑写入 `/tmp/*.sh` 或仓库 Python 入口执行，避免 PowerShell 对 `$`、引号和管道的二次解释。
- **Domain**: 不复用其他任务 domain；优先在经进程与 participant 状态核实的 `201–216` 内自动选择。旧交接中 216 曾有效、218/225 等出现耗尽；不得把这些数字当作永久空闲保证，禁止 `234–243` 的越界风险域。
- **Scope**: 主算法修改必须另行授权；不得通过修改 FL2/Super 主算法掩盖适配、调度或输入问题。
- **Process**: 不 commit/stage/revert；只停止已核实属于本任务的 PID/进程组，停止前记录 PID、命令行、`ROS_DOMAIN_ID` 和输出目录。
- **Outputs**: 新实验只写 `/home/ywj/slam_data/output` 下的新目录；仓库内仅创建本规格、任务队列和明确要求的整改记录，不额外扩散报告文件。
- **Dependencies**: A 真实 dump 位于 `/home/ywj/slam_data/output/fl2_lio_a_reprojection_20261208/`；C 七组比较输入位于 `/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/`；官方 FL2 轨迹为 `/home/ywj/slam_data/pcd/retail_street_livo_official/retail_street_livo_poses_v2.txt`。

## Assumptions

- 当前工作区包含多个并行任务的未提交修改；它们不是本任务的回滚对象，但本任务可以在核对差异后补齐共享文件。
- 官方 FL2 轨迹可用于架构/相对一致性比较，但其生成时的原点、时间偏移和对齐方式必须由原始录制代码或元数据再次确认，不能仅凭文件名判断。
- Retail bag 时长约 135.5 s；旧任务书中的“165 s 播放窗口”包含额外起止/等待时间。完整性判定应以实际 bag metadata 的首尾时间和指定 `--start/--window` 计算，而不是硬编码旧结束时间。
- 若找不到独立真值，本计划可以完成重复性、闭环/地图诊断和官方 FL2 相对差距，但不能给出“绝对精度提高”的结论。

## Acceptance Criteria

### AC-1: 统一入口与隔离可重复

- **Type**: `rule`
- **Given**: 一个新的实验配置、bag 和不存在的输出目录，以及当前存在其他 agent 进程的环境。
- **When**: 连续两次通过统一入口启动同一配置，并分别注入一个模拟外部 factor/frame 或冲突 domain 进行隔离测试。
- **Then**: 两次 manifest 的参数/QoS/拓扑/版本字段完整且一致，domain 均经过空闲核验；外部输入被识别并中止为 `CONTAMINATED`，冲突 domain 不会启动第二个播放源。
- **Pass Condition**: 两次正常启动均无外部节点或无法解释的输入；隔离负例均被自动拦截，输出状态和原因可机器读取。
- **Evidence**: 两次 run 目录、`manifest.json`、`topology.json`、`validity.json`、节点/播放日志和负例测试日志。

### AC-2: 完整 run 判定与实时记录

- **Type**: `rule`
- **Given**: 一次完整 LIO-only 或视觉回放，以及一次人为停止图像时钟/阻塞 odom 的故障注入。
- **When**: 录制器运行并收到轨迹，随后正常 SIGINT/SIGTERM；故障场景中状态帧或 odom 超过 watchdog 阈值。
- **Then**: TUM 在回调后逐条可见且可从文件末尾读取 last stamp，退出时文件完整；故障 run 被标为 `STALLED` 或相应失败状态，正常 run 根据实际 bag 区间计算覆盖、末尾缺失、最大 gap 和 Guard 计数。
- **Pass Condition**: 正常 run 的 trajectory rows、首尾时间、排序去重结果与话题元数据可对账；故障 run 不会被误标完整；录制器死亡会使 run 变为 `RECORDING_FAILED`。
- **Evidence**: 实时文件抽样/心跳日志、SIGINT/SIGTERM 测试、故障注入 run、`validity.json` 和排序去重脚本输出。

### AC-3: 版本与参数可追溯

- **Type**: `rule`
- **Given**: 任意完成或失败的实验 run。
- **When**: 审计者仅凭该 run 的 manifest 与归档哈希。
- **Then**: 可定位实际运行 ELF、`/proc/<pid>/exe`、build ELF、消息库/exporter/关键源文件、launch/QoS/配置和完整参数；若源码与二进制不一致，明确标记 `SOURCE_BINARY_MISMATCH`。
- **Pass Condition**: 抽查至少 D LIO、D 视觉和原生 FL2 三类 run，实际 `/proc/<pid>/exe` 或命令路径哈希与 manifest 一致，无张冠李戴。
- **Evidence**: 三份 manifest、SHA256 校验记录、源码 diff 哈希和 mismatch 负例测试。

### AC-4: 停更与退出问题有明确归属

- **Type**: `rubric`
- **Dimension**: 运行稳定性问题的定位与处置完整度。
- **Scale**: 1-5
- **Anchors**: 1 = 仅观察到停更或 -11，无计数/栈/归属；3 = 有复现日志、最后输入时间和退出分类，能判断位于适配层或上游但未完成修复；5 = 停更根因已修复或形成可复现上游最小用例，SIGSEGV 有 backtrace、归属和生命周期修复/隔离，连续完整 run 的结果与残余风险均明确。
- **Pass Threshold**: >= 4，且所有失败 run 均有独立分类，不得静默删除。
- **Evidence**: sync/process/odom/watchdog 计数、线程栈或 gdb backtrace、退出码、连续 run 覆盖和根因说明。

### AC-5: A 数值与真实数据回归通过

- **Type**: `rule`
- **Given**: 当前 A 因子夹具、非单位 `T_bc`/外参夹具和 R0g/R0i 真实 dump。
- **When**: 运行 cap/row-wise、解析 Jacobian 数值差分、normal-equation、FL2 prior-constrained pose-only commit 和真实 dump 离线求解测试。
- **Then**: H/b 与 whitened rows 同标度，解析与数值梯度一致，非单位外参下扰动/施加方向一致，求解后同点残差平方和下降；真实 evaluate-only 明确区分提议 dx 与实际 applied。
- **Pass Condition**: 所有离线测试 PASS；真实 dump 的前后残差使用同一有效点集和同一二维范数，若真实回放后残差不降，必须给出 cap/线性化/外参/时间中的具体失败证据，不得宣称注入有效。
- **Evidence**: `test_split_types` 与新增真实 dump 回归输出、梯度/前后残差 CSV、evaluate-only 与 applied 分组日志。

### AC-6: C 重试状态机与资源生命周期正确

- **Type**: `rule`
- **Given**: 覆盖首发、重复回调、not-ready、重试成功/失败、过期、容量淘汰、missing payload、reset 与并发发布的确定性测试。
- **When**: 连续执行上述状态交错和超过 capacity 的输入，并在慢 publish/trace 时触发 reset。
- **Then**: 同 generation 同 key 至多一次发布；旧 claim 不能在 reset 后发布或重复计数；每个终态释放 payload；trace 的 generation 来自入队 entry，`kScheduled` 有合法名称；history 更新不被慢 publish/trace 阻塞。
- **Pass Condition**: 新增回归全部通过，payload/queue/in-flight/terminal 对账有界，TSan 或等效并发审查未发现本状态机的数据竞争/锁序反转。
- **Evidence**: `test_snapshot_retry` 扩展矩阵、并发测试、内存/容量断言、retry trace 对账和干净环境 CTest。

### AC-7: C 图像边界与健康汇总正确

- **Type**: `rule`
- **Given**: Retail scaled 相机参数 640×512、cx≈313.456795、cy≈261.399612，以及越界像素和七组既有比较目录。
- **When**: 查询 u=639、v=511、u=640、v=512 和负坐标，并重跑健康汇总。
- **Then**: 合法边缘不被 `cx*2` 错误拒绝，越界仍拒绝，K/scale 不重复缩放；pre/post/VIO TUM 按实际文件名读取，缺失保持 null，已知 33,306 和 1,637/1,636 差异得到核对。
- **Pass Condition**: 图像边界测试和七组汇总重算通过，缺失文件不再被当作健康零值。
- **Evidence**: 深度测试、参数来源快照、七组新 `comparison_improvements.json/.csv` 和计数对账。

### AC-8: 各方案使用统一的对接审计口径

- **Type**: `rubric`
- **Dimension**: A/B/C 时间、位姿、因子和轨迹审计的一致性。
- **Scale**: 1-5
- **Anchors**: 1 = 各方案使用不同时间/位姿字段且无法对账；3 = 关键字段分别有日志，但命名和比较窗口不统一；5 = 统一记录 raw/exposure/scan/host/applied 时间、pose source、age/gap、sequence/source、H/b/dx、applied/rejected 和坐标系，同窗口对照可直接配对，非默认 source-pose/放宽 age 明确标为离线降级。
- **Pass Threshold**: >= 4。
- **Evidence**: 统一字段字典、各方案 manifest/CSV、同窗口配对脚本和降级标记。

### AC-9: 重复性与精度结论有统计边界

- **Type**: `rubric`
- **Dimension**: 精度/重复性评估的统计严谨性与结论克制。
- **Scale**: 1-5
- **Anchors**: 1 = 单次 run 或最佳 run 排名，使用未对齐/不同窗口指标；3 = 有重复 run 和共同窗口，但离散度、失败分类或真值来源不完整；5 = 预先固定指标和有效区间，逐 run 给出覆盖、ATE/RPE 或重复性统计、均值/中位数/极差/失败数，效应量与同配置波动比较，并明确官方 FL2 参考不是独立真值。
- **Pass Threshold**: >= 4；若无独立真值，报告必须明确不能给出绝对精度提升结论。
- **Evidence**: 重复性汇总、逐 run 轨迹/变换矩阵/命令、共同窗口与全区间结果、无效 run 附录。

### AC-10: 差距分解与架构结论可复核

- **Type**: `rule`
- **Given**: D LIO-only、至少一种已解阻的 D 视觉方案和原生 LIO/VIO 的同口径结果；若某方案仍阻塞，则使用明确 `BLOCKED` 状态而非假数据。
- **When**: 按相同 bag 区间、图像 offset、外参、QoS、CPU/播放策略和评估规则比较。
- **Then**: 分别报告 LIO/适配差异、视觉边际作用、原生 VIO 边际作用和最终差距；说明完整光度 patch、视觉地图、速度/零偏/重力耦合与顺序 6D 更新的架构差异。
- **Pass Condition**: 表中每个数字可追溯到有效 run 和评估命令，阻塞项单独列出，不以 proxy VIO 或修正量代替闭环精度。
- **Evidence**: 差距分解表、原始/对齐轨迹、评估配置、有效性清单和架构说明。

## Open Questions

- [ ] 是否能取得 Retail Street 的独立真值、控制点或可信外部定位结果？由精度评估阶段确认；若没有，是否接受“官方 FL2 相对一致性 + 重复性”作为本轮最终证据？
- [ ] 原生 FL2 VIO 在当前机器上的长期阻塞是否属于上游问题，是否需要在另行授权后修改主算法？
- [ ] 连续完整 run 的最低重复次数按旧任务书先做 3 次试点；若波动和成本允许，是否扩展到 D LIO/D+B 各 5 次？
- [ ] 本任务是否允许在共享 `visual_factor_adapters` 和 `fast_livo_split` 中直接完成 A/C 修复？默认按交接由 D 统一协调；若其他 agent 正在写同一文件，需先锁定所有权或改用补丁交接。
