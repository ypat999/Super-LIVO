# FL2 C 导出、VIO 匹配与 C 深度初始化改进 - 实施计划

## Task 1: 固定源码边界、独立构建和当前基线

- **Status**: `completed`
- **进度证据（2026-12-08 12:20）**: 新输出根目录与 build/install 已建立；`fast_livo_split` 构建成功，`test_split_types/test_depth_service/test_vio_match` 3/3 通过。`visual_factor_adapters` 完整编译成功，包含 C 外部深度接口；重试测试最终在 build 环境单独重跑通过。首次 `build_task1.sh` 因 B 组合断言返回 8，已知 B 失败未改写。A 公共头在构建期间变化，使用显式 OpenCV/colorizer/common include 仅修正独立构建环境。实际 source/binary hash 待最终冻结；20 s C 同二进制 baseline 正在运行。
- **最终构建证据（2026-12-08 13:10 左右）**: `build_final_task.sh` 中 C `test_external_depth` 5/5 通过（含非主点光轴 z→`rho=bearing.z/z` 整链测试）；split 3/3 通过。adapters 首次 CTest 及立即重跑均出现 `completeProcessing` undefined symbol；`nm -D -C` 确认新构建库含符号，RUNPATH 指向 build，但 source 共享 workspace 后的 `LD_LIBRARY_PATH` 旧库优先。`run_retry_clean_env.sh` 仅保留 ROS、本任务 msgs 和显式干净库路径后，独立程序与 CTest 均通过。最终 runner 已将本任务 install 三个库目录前置，并从 `/proc/<pid>/maps`/`pmap` 核对 exporter 与本任务库。最终 hash 见 `final_source_binary.sha256`；run manifest 另存 source hash。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 重新读取目标文件及并发修改状态，记录本轮允许触碰的文件清单；不覆盖他人改动。
  - 新建 `/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/` 及独立 build/install、runs、tools 目录；复制并最小适配回放/汇总脚本，禁止覆盖旧 run。
  - 以 Release、低并行度重建受影响的 `fast_livo_split`、`visual_factor_adapters` 和 C 测试目标；保存 source/binary hash、CMake cache、构建与 CTest 日志。
  - 先运行未启用新行为的同二进制 C/VIO 基线短窗，确认 runner、CycloneDDS、domain、CPU 和轨迹/日志采集正常；旧 `FC_cyc_base2`/`FV_vio_cyc4` 只作历史参考，不与新二进制混为同一基线。
- **Acceptance Criteria Addressed**: AC-1, AC-6
- **Test Requirements**:
  - `rule` TR-1.1: 独立构建退出码为 0，`FAST_LIVO_HAS_IMAGE_STATE_HOOK` 保持启用，实际节点和 exporter 的 hash 已记录；若构建被并发源码阻断，保存具体错误并停止受影响部分。
  - `rule` TR-1.2: 输出目录唯一且拒绝覆盖；manifest 包含 source hash、参数、domain、CPU、bag 窗口、速率和进程组；无全局 pkill。
  - `rule` TR-1.3: 相关 C/D 测试分别记录退出码；已知 B 组合失败不得被改写、删除或冒充通过。
- **Notes**: 其他 agent 正在运行的 `/tmp/fl2_legacy_ws/.../fl2_lio_node` 不属于本任务，禁止终止。

## Task 2: 实现 C future_snapshot 有界重试

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 从 `c_factor_exporter.cpp::onSnapshot()` 抽出 ROS 无关的有界待处理队列/控制器，或采用等价的可测试窄类；只缓存生成因子所需的不可变 snapshot，不持有 ROS 消息或大图像。
  - 仅对“当前历史不足/暂时 future”的快照重试；深度失败、外参错误、非有限值等确定性失败不自动反复执行高成本点云搜索。
  - 在新 LioFrame 入历史后触发待处理快照，并用有界 wall timer 处理等待/过期；设置默认较小的队列容量和等待时限（初值可从 8 条、0.5–1.0 s 量级验证，不作为调参承诺），满时淘汰最旧并计数。
  - 以 `(stamp, sequence)` 去重，记录首次 future、重试次数、retry published、retry expired、retry duplicate、reset clear；历史回退/重置和节点析构时安全清空。
  - 增加 `split.snapshot_retry_*` 参数，默认值在规格批准时确定为“启用但容量/时限保守”；提供 `retry_enabled=false` 完整恢复旧丢弃行为。
- **Acceptance Criteria Addressed**: AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-2.1: 单元测试覆盖历史随后追上、永久过期、容量淘汰、重复 seq、历史重置、flush/析构六类行为；重复 seq 最多一次完成导出。
  - `rule` TR-2.2: 锁内不做深度搜索/发布等长操作；队列容量和等待时间参数校验拒绝负值/非法值。
  - `rule` TR-2.3: Retail 候选 run 中首次与重试计数可和 export trace 对账；无同一 seq 重复 published，宿主无异常重复 update。
- **Notes**: 不通过无限等待、无界队列或放宽 `max_age_` 解决；`max_age_` 仍是宿主最终时效门限。
- **Completion Evidence（2026-12-08）**: `test_snapshot_retry` 覆盖 catch-up、重复、过期、12 次上限、容量淘汰、reset/stale claim、非法/禁用参数；最终在干净 `LD_LIBRARY_PATH` 下独立程序和 CTest 均通过。修复了 history 锁内 trace I/O 与 missing payload 可能滞留 in-flight 的边界。`FCUR_retry90`（0.5×、180 墙钟秒、87.90 bag 秒、宿主健康）记录 30 scheduled、5 retry_published、4 completed、21 expired；5 个发布 seq 均唯一、重复发布 seq=0，host factor_debug 重复 sequence 行=0、12 accepted/23 insufficient-observation rejected。全局 C 跟踪与基线差异大，不能把 published/KF 总数差异归因于 retry；结论仅为机制有效、全局收益未证实。

## Task 3: 诊断并修复 VIO 图像/LIO image-cut 匹配

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 用 `FV_vio_cyc4` 的 nodes.log、bag 图像时间、`/lio/fl2/frame`（若旧 run 未录则用新基线）建立逐图对账：raw、offset、corrected image time、最近 frame image/pose time、前后包围差、gap/out-of-range 和处理结果。
  - 检查 `fl2_frame_bridge.cpp` 的 `measures.back().lio_time`、LIO/VIO 两阶段 `measures` 生命周期与 `fl2_vio_node.cpp::lookup()` 的口径；确认是否存在 frame 发布时机、字段选择或 offset 不一致。
  - 先添加能复现已证实问题的最小测试，再修复。若只是 LIO 未生成对应 cut，不把插值当成已修复；可实现带最大间隙、完整包围状态、位姿连续性和协方差来源标记的图像时刻插值/邻近 scan 回退，但必须默认保守并可关闭。
  - 增加匹配方式（exact/interpolated/nearest）及 `image_dt`、左右间隙计数；禁止跨大空洞、越界或乱序钳位，禁止把 scan-end 冒充 image-cut。
- **Acceptance Criteria Addressed**: AC-3, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 离线对账给出至少 30 个真实 gap 样本或全部可用样本的分类；每类有数量、时间差和代表 seq，缺失字段明确标 null。
  - `rule` TR-3.2: 合成测试覆盖精确匹配、小间隙包围插值、大空洞、越界、乱序、重复和非有限时间；非法输入不产生位姿。
  - `rule` TR-3.3: 候选 run 记录 exact/interp/reject 来源及 image_dt；processed 提升或误丢帧下降必须同时报告实际覆盖、VIO 轨迹速度/跳变和 LIO 健康度。若根因是上游缺 cut 且无安全回退，记录 blocked/负结果，不强行称为改善。
- **Notes**: 不直接把 `max_pose_gap_s` 从 0.25 放大到 0.5/1.5 作为唯一修复；不改变其他 agent 正在使用的旧二进制。
- **Completion Evidence（2026-12-08）**: 旧 `FV_vio_cyc4` 的 42 个失败事件中 41 gap、1 no-data；38/41 在 5 ms 内无对应成功 LIO cut，典型差约 99.84 ms，且无整体 +0.1 s offset 证据。新增 `vio_match.hpp` 纯函数及测试，覆盖 exact、bracket、max gap、old/future/empty/NaN、重复/乱序/非有限历史、scan 已用/年龄/dp/dr/future；最终 split CTest 3/3 通过。修复 `scan_reuse=false` 时插值仍可能借用 `left.msg` 的语义漏洞：现在非 exact 必须同时启用 interpolation 与 scan reuse；复用时在锁内复制所选 FrameData，避免索引随裁剪失效，且只有 `makePoints()>10` 后才标记 scan 已用；复用点法线使用所选 scan 自身位姿，计数加锁。`FVIO_matchbase90b` 与 `FVIO_matchcand90` 使用同一 LIO `63391a…`、VIO `74f4762b…`、0.5×/180 s，宿主均健康，覆盖 88.3/89.2 s。按 image stamp 去重（原始 trace 分别 29,801/29,729 行）后，base 687 图：357 exact、318 interpolation_disabled、11 empty、1 waiting；candidate 672 图：378 exact、181 bracket_gap_too_large、101 no_bounded_unused_scan、2 reused_scan、9 empty、1 waiting。2 个复用 scan 间隔约 99.84 ms，dp≤2.332 mm、dr≤3.339e-4 rad、scan sequence 唯一。结论：安全匹配/去重与诊断已生效，但只直接恢复 2 张；主要剩余问题是上游 LIO bracket gap 与合格 scan 不足，不能宣称 processed/gap 或精度改善。无效组 `FVIO_matchbase90` 因 domain 218 participant index 耗尽 `play_rc=1`，未用于比较；新域 216 重跑为 `matchbase90b`。

## Task 4: 将校验后的 LIO 米制深度接入 C 新地标初始化

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1, Task 2（可并行开发，但运行对比时分别启用）
- **Description**:
  - 在 D exporter 内复用现有 `depthFromWorldCloud()`、host history、scan 和外参，建立按图像/host 时刻查询的深度提供器；向 C pipeline 暴露 ROS 无关的窄回调/接口，不引入 D 消息依赖。
  - 在 `VisualCPipeline` 增加仅 `stage_ == kVio` 可用的外部深度开关和来源计数；在新 KF 待建点的初始化循环中，先查询当前候选像素的 LIO 深度，校验成功则把相机 z 深度转为 `rho=1/z`，并继续执行既有投影边界/光度一致性检查。
  - LIO 深度不可用或校验失败时调用原 `searchDepth()`；保留 `ref0` 才进入后端 BA 的现有规则，远参考/mapping-only 语义不因本任务扩大。不得在 bootstrap、VO 或尺度对齐前注入米制 rho。
  - 记录每帧/KF 的 selected、lio hit/accepted/rejected、photometric fallback/success、new backend landmarks、深度分布和拒绝原因；如需要，扩展 factor snapshot 的来源字段，但不得破坏既有 adapter 字段语义。
  - 提供 `c.external_depth_mode=off|init_only`（名称可随现有参数风格调整）和明确的回退路径；默认在验证前保持 off，端到端候选组显式开启。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-4.1: 单元测试证明未对齐阶段不调用外部深度；对齐后有效 `z` 正确转为 `rho`，T_wi/T_ic/T_il 与像素坐标变换正确，非有限/超范围/过期/缺深度均回退且不产生伪命中。
  - `rule` TR-4.2: 光度校验失败的 LIO 深度不得直接进入 BA；原 `searchDepth()` 成功路径在无外部深度时逐位保持（通过既有 C 测试或固定夹具）。
  - `rule` TR-4.3: 端到端日志可按 KF 对账 LIO accepted/rejected/fallback 与新建地标；只在单变量 depth 组启用，retry/VIO 组不得暗中开启。
- **Notes**: 这是 C 数据通路改动，不是放宽 `accept_err`、`min_observations` 或 reprojection gate；若需要改公共 C 头文件，保持独立 C workspace 可编译。
- **Completion Evidence（2026-12-08）**: C `test_external_depth` 5/5 通过，覆盖 disabled/unaligned 不查询、非法 z、主点与非主点光轴 z 整链、同一光度评分、光度失败/无效 z/callback miss 回退。实施澄清：单位 bearing 下 `rho=bearing.z/z`，不是任意像素都用 `1/z`。仅 `stage_==kVio` 的普通新 KF ref0 查询；远参考、mapping、reanchor 未接入；外部假设失败仍走原 `searchDepth`，没有放宽 photometric/reprojection 门限。D 端复用 host history、T_ic、LIO scan 与 `depthFromWorldCloud`，K 与 C 的 scale=0.5 像素一致，不二次缩放；`off|init_only` 默认 off，C 另有 `depth.use_external_metric`，runner 同时设置并写 manifest。新增 `selectInitHostPose` 及 7 类边界测试，split 3/3 通过；它只允许目标略新于最新已接收 host 且 age≤0.5 s 时使用该位姿，不外推，老于历史/大 gap/乱序均拒绝。`FCUR_depth90` 的 40,281 次查询全部因 `host_pose_not_bracketed` miss，暴露同步初始化缺右括号；`FCUR_depth90b` 使用修复后 exporter `8fd9b085…`，最终 33,306 次 C 查询、1,636 次 metric valid、12 次 external_used、1,624 次 photometric reject、1 次 metric reject、31,669 次 callback miss、4,379 次 fallback photo success、5,319 个新 VIO 点。D 侧 33,266 条完成记录中 1,637 成功，z 中位约 9.54 m；失败为 no_fresh_scan 20,222、latest_host_pose_too_old 6,096、no_projection_hit 5,351。宿主 89.20 s 健康，10 accepted/13 rejected、重复 seq=0。严格收益比较受限：同 LIO `63391a…`、同 exporter 的 `FCUR_base90c` 虽宿主健康且覆盖 88.90 s，但 C 600 帧全部 IMU-dominant、仅 1 KF、无导出快照；depth90b 为 64 KF、278 insufficient frame。两者 C 状态路径不可比，不能把 KF/accepted 差异归因于外部深度，也不挑选重跑。TR-4.1/4.2/4.3 的机制与对账通过；相对关闭组的全局改善未证实。

## Task 5: 审计跨 KF landmark 一致性和观测寿命

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 复用 C 的 `track_fail_stats.csv`、nodes.log、factor snapshot/trace 和新增 depth/KF 诊断，必要时增加轻量逐地标 CSV（id、host、host age、rho/depth source、obs 数、最后 uv、失败原因、是否在 backend、退役原因）。
  - 按 host KF 年龄、深度来源、rho 分层、obs 数、projection/photometric/depth/backend 失败和 map rebuild 前后统计；检查 host stamp 缓存、KF 出窗、`lm->bearing`、rho 与 host 位姿是否仍一致。
  - 若发现明确缺陷，先写最小失败测试再修复；否则只交付审计表和精确调用链，不实施未经证据支持的 BA/边缘化重写。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-5.1: 审计结果可由保存脚本从原始日志/CSV 重算；各分层样本数、null 和实际时间覆盖清楚，不能只用总失败数。
  - `rubric` TR-5.2: 一致性归因质量；scale 1–5；1=泛称地标差，3=有 host/rho/obs 分层但未关联深度来源或重建，5=覆盖 host 年龄、深度来源、obs 寿命、失败原因和重建前后，并区分已修复/未证实/未解决；threshold >=4。
  - `rule` TR-5.3: 若修改一致性逻辑，必须有对应回归测试且默认行为可回退；若无修改，明确记录“未发现可安全最小修复项”及证据。
- **Notes**: 审计可以使用历史 run 与新 run，但不得把不同二进制或不同覆盖区间的样本直接合并排名。
- **Completion Evidence（2026-12-08）**: `analyze_improvements.py` 可从去重后的 landmark CSV 重算 host 年龄、scale/depth 交叉层、obs/id、rho 相对范围、same-host rho 范围、track fail reason 和 depth KF 计数；`landmark_examples.py` 输出前 20 个代表 ID 的 host/rho/光轴 z 历史。`FCUR_finalbase90` 覆盖 89.20 bag 秒、3,924 行、1,870 个 ID；年龄中位 0.200 s/P90 1.070/max 4.300；scale 有效 2,842、无效 1,082；obs 单例 1,001、2–3 为 1,491、4+ 为 1,432；869 个重复 rho ID，全体相对变化中位 0、P90 0.497、max 12.0；same-host n=871，中位 0、P90 0.474。失败分类为 projection 22,505、behind 22,854、photometric 7,392、skipped 653、host_patch 196；insufficient frame=104。调用链核查确认 `factor_host_stamps_` 按 host KF ID 缓存，`reanchorLandmark` 更新 `lm->host/bearing/rho` 后查询新 host；`next_lm_id` 从不清零，因此未发现 ID 复用或旧 host stamp 错配。高 rho 跳变与极大 photometric initial cost、9-step optimization、marginalization/先验构建同期出现；这些不是已证实的缓存错误。当前日志没有独立“map rebuild”事件，不能虚构 rebuild 前后对照。`FCUR_depth90` 的 40,281 次外部查询全部 miss，故该 run 没有可分层的外部深度 landmark；其原因是缺少右括号而非外部深度被接受后失败。结论：无证据支持安全的最小一致性修复，未解决瓶颈是投影/behind/光度失败及 BA 逆深度稳定性；不做无依据的 BA、边缘化或门限重写。TR-5.2 自评 **4/5**：host 年龄、scale/深度、obs 寿命、rho 变化、失败原因和代表 ID 调用链均有可重算证据，且明确未发现安全修复；未达 5 是因为日志没有独立 map-rebuild 事件，无法可信地给出 rebuild 前后分层，外部深度最终仅 12 次 used。

## Task 6: 同窗口单变量回放与健康比较

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2, Task 3, Task 4, Task 5
- **Description**:
  - 使用同一新二进制、frozen 参数、Retail 从 0 s 起播、固定窗口和 CycloneDDS，串行执行当前基线、retry-only、depth-only、VIO-match-only；若需组合，只能在单项有正证据后追加一个组合组。
  - 每组保存完整 manifest、参数 diff、节点日志、export/host/debug CSV、pre/post/vio TUM、轨迹健康和进程退出状态；域选择前检查冲突，CPU 避开其他 agent。
  - 对每个候选报告目标机制指标及副作用：retry 发布/重复/过期，VIO processed/gap/匹配误差，C 有效跟踪/IMU 主导/fail/新 KF/新地标、published→accepted、used/outlier/residual/dx、实际覆盖、最大速度和跳变。
  - 若出现宿主轨迹异常、重复更新、严重掉覆盖或资源污染，立即停止该方向并保留失败 run；不通过重跑挑选最好的一次。环境无效组单独标记，可说明原因后重跑一次，但不能覆盖原目录。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 每个有效组相对基线只有一个主要行为变化；参数 diff、source/binary hash 和实际覆盖可核对。
  - `rule` TR-6.2: 生成机器可读 comparison JSON/CSV，缺失值为 null；所有关键数字可追溯到 run_summary、trace、日志或 TUM。
  - `rule` TR-6.3: 至少完成三个候选组的有效运行或记录具体 blocked 原因；不得仅因 applied/PCD 增加宣称精度改善，结论限于机制和轨迹健康。
- **Notes**: 不重跑上一轮完整参数矩阵；不做无真值 ATE。
- **Completion Evidence（2026-12-08）**: 所有有效组统一 Retail START=0、RATE=0.5、PLAY_SECONDS=180、CPUS=4–7、CycloneDDS，实际 LIO 覆盖约 88.3–89.2 s；有效组 `host_trajectory_implausible=false`、`jumps_over_1m=0`，最大速度约 1.11–1.18 m/s。机器可读 `comparison_improvements.json`、`comparison_improvements_flat.csv` 由分析器生成；最终七个机制/终组于 2026-12-08 全量重算，输出覆盖 base、retry、depth 初版/修复版、同版本 depth-off 受限对照及 VIO base/candidate。环境无效组 `FCUR_retry60`（误为 1× 且叠加编译，宿主发散）与 `FVIO_matchbase90`（domain 218 participant index 耗尽）均不参与参数结论；`FCUR_base90h`、`FCUR_base20` 等较短/不同窗口只作机制参考。base/retry 同为 LIO `56a51c…`、exporter `dc02295a…`；depth90b/base90c 同为 LIO `63391a…`、exporter `8fd9b085…`，逐组 manifest 为权威。VIO 两组 binary 相同且形成有效单变量比较。限制：depth 的同版本关闭组 base90c 只有 1 KF、无快照，与 depth90b 状态路径不可比，因此 TR-6.1 的“配置、hash、覆盖可核对”通过，但 depth 全局效果不可由该对照推断；未通过多次重跑挑选结果。`pcd_ok=false` 在 VIO-only/未要求 RGB 保存时是预期配置，不是轨迹失败。无 GT，未计算 ATE，也未将 factor/PCD 数量解释为精度提升。

## Task 7: 文档、最终验证和交付准备

- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 6
- **Description**:
  - 在 `solution_d_fastlivo2/README.md` 现有 2026-12-08 扫描段之后追加本轮实现、参数、运行命令、正/负结果、回退和限制；必要时在 C 的现有迭代日志中追加简短条目，不新建额外报告文件。
  - 复跑受影响 C/D 测试、shell/Python 语法检查、`git diff --check` 和汇总脚本；核对最终改动文件，不暂存/提交，不处理无关改动。
  - 确认无本任务残留节点、bag player、timer 或进程组；保留其他 agent 进程。
  - 队列排空后生成 review.md，并委托一名全新只读审查者核对 AC、代码 diff、测试证据、数字对账、坐标/尺度和并发边界；若有 actionable finding，回到 Task 8 修复后重新审查。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-7.1: README、manifest、comparison 和实际结果一致；所有未运行/blocked/失败项明确列出，没有把旧二进制结果冒充新结果。
  - `rule` TR-7.2: 最终 `git diff --check` 通过；相关测试和独立 Review 有明确退出结果；无本任务残留进程和输出覆盖。
  - `rubric` TR-7.3: 交付可执行性与证据完整性；scale 1–5；1=只有代码或泛化建议，3=有测试和结果但回退/限制不全，5=代码、测试、命令、参数、正负结果、回退、剩余瓶颈和审查证据完整；threshold >=4。
- **Completion Evidence（2026-12-08）**: README 新增第二轮章节，含参数默认值、坐标公式、latest-host 边界、复现命令、回退、版本混淆、全部关键正负结果和剩余瓶颈。终检：C `test_external_depth` 5/5；split `test_split_types/test_depth_service/test_vio_match` 3/3；retry 独立程序与 CTest 在干净库环境均通过。共享环境下 `build_vfa.sh` 的 retry CTest 仍因旧库抢占报 `completeProcessing` undefined symbol，失败原样保留在 `logs/build_vfa_latest.log` 与 `test_retry_final_rerun.log`，未声称该环境全绿。所有 `tools/*.sh` 通过 `bash -n`，所有 `tools/*.py` 通过 `py_compile`；七组 comparison 已从完整落盘 CSV/TUM 重算。任务拥有的已跟踪文件 `git diff --check` 通过；全相关目录检查另发现他人 `ITERATION_LOG.md` 新增段的 space-before-tab 及既有异常控制字符，未修改。已知无关 B `B factor conversion lost point ids/validity` 和 C `test_init_aligner.RecoversScaleGravityBias` 未改写。进程检查无本任务 node/bag/runner；PID 1981717 及其他 agent relay 保留。实验后仅修正外部失败 trace host_stamp 与 init-host 精确端点；新增首帧/末帧/单历史测试后 split 3/3、retry clean pass，最终 hash 存 `logs/final_postreview_source_binary.sha256`。TR-7.3 自评 **4/5**：代码、测试、命令、参数、正负结果、回退和限制完整；独立审查证据待 Review R1，且 depth 缺少可比关闭组、无 GT，故不按满分宣称。

## Issue I-1: 修复排队快照重复回调与 reset 重新入队竞态

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 2
- **Discovered By**: Review R1（F1）
- **Description**:
  - `onSnapshot()` 在历史已 ready 时绕过 retry 队列的 seen/in-flight 状态；已排队 key 的重复回调可能直接首发，旧 claim 随后再次发布。
  - 首次 not-ready 后的 generation 检查与重新 schedule 之间若发生 reset，旧 key 可能进入新 generation。必须把首发、排队、claim、终态和 reset 纳入同一 key/generation 协议。
- **Acceptance Criteria Addressed**: AC-2
- **Test Requirements**:
  - `rule` TR-I-1.1: 回归覆盖 queued→history ready→重复 callback、published/failed/expired 后重复 callback、claimed 时重复 callback，以及 reset 与重新入队交错；同一 generation 的同一 key 最多进入一次发布。
  - `rule` TR-I-1.2: 新 generation 不接受旧 claim/旧快照；reset 后同一物理 key 若确为新快照，必须由明确的新 generation 路径处理，不能复用旧 claim。

## Issue I-2: 所有重试终态同步释放快照载荷

- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Issue I-1
- **Discovered By**: Review R1（F2）
- **Description**:
  - `expire()`、容量 eviction 和 terminal 只更新队列；`retry_snapshots_` 在过期/淘汰后未擦除，导致容量 8 不能约束实际缓存内存。
- **Acceptance Criteria Addressed**: AC-2；NFR-3
- **Test Requirements**:
  - `rule` TR-I-2.1: expired、evicted、published、metric/failed、stale、reset 所有路径均删除对应 payload；连续超过容量的过期/重复输入后，payload 数量与 queue/in-flight/terminal 状态保持有界且可核对。
  - `rule` TR-I-2.2: missing claimed payload 必须终止并释放 claim，不得滞留；相应计数与 trace 不重复。

## Issue I-3: 将 ROS publish 与 trace I/O 移出 history 锁

- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Issue I-1
- **Discovered By**: Review R1（F3）
- **Description**:
  - `processSnapshot()` 在 `history_mutex_` 内调用 `factor_pub_->publish()` 并执行 export trace I/O，阻塞 LIO history/reset；不符合 NFR-3 和 TR-2.2。
  - 改为锁内完成 generation 校验和不可变发布准备，锁外 publish/trace，并用明确的“已领取/正在发布/完成”协议防止 reset 后发布及同 key 并发重复发布。
- **Acceptance Criteria Addressed**: AC-2；NFR-3
- **Test Requirements**:
  - `rule` TR-I-3.1: 锁内不再调用 ROS publish、ofstream 写入/flush 或点云深度搜索；代码审查和并发测试证明 reset 不会与“校验后、发布前”交错产生旧 generation 发布。
  - `rule` TR-I-3.2: 慢发布/阻塞 trace 不阻止 history 更新；同 key 仍最多发布一次，published 计数和 retry trace 对账正确。

## Issue I-4: 从真实相机标定传递 scaled 图像宽高

- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 4
- **Discovered By**: Review R1（F4）
- **Description**:
  - `queryExternalMetricDepth()` 用 `llround(cx*2)`、`llround(cy*2)` 推断边界，得到约 627×523，而实际 scaled 图像为 640×512；u≥627 的合法像素在点云搜索前被拒。depth90b 中审查者识别 114 次此类 `no_projection_hit`。
  - 从 C 实际图像/标定或现有 D 相机参数取得 scale=0.5 后的 width/height；未知时不得用主点猜测并悄悄缩小合法范围。
- **Acceptance Criteria Addressed**: AC-4
- **Test Requirements**:
  - `rule` TR-I-4.1: 使用 640×512、cx≈313.5、cy≈261.5 的回归夹具验证 u=639、v=511 及其他边缘合法查询不被错误宽度拒绝；越界像素仍拒绝，K/scale 不重复缩放。
  - `rule` TR-I-4.2: 参数/manifest 记录实际 scaled width/height 来源；缺失 dimension 时安全回退且明确原因，不能伪造图像边界。

## Issue I-5: 修正健康汇总文件名、VIO 跳变与总数笔误

- **Status**: `pending`
- **Priority**: low
- **Depends On**: Task 6
- **Discovered By**: Review R1（F5）
- **Description**:
  - `analyze_improvements.py` 读取不存在的 `visual_post.tum`、`vio_odom.tum`；实际为 `post_visual.tum`、`vio_post.tum`，导致 comparison 漏掉 post/VIO 健康数据。
  - Task 4 的“D 侧 33,266 条完成记录”应为 33,306。
- **Acceptance Criteria Addressed**: AC-6
- **Test Requirements**:
  - `rule` TR-I-5.1: 重算七组 comparison，确保 pre_visual、post_visual、VIO TUM（文件存在时）均有行数、覆盖、速度和 >1 m 跳变；缺失文件保留 null，不能默认为健康 0。
  - `rule` TR-I-5.2: 更正 tasks/README 中受影响数字，并独立核对 D 成功 1,637 与 C valid 1,636 的 1 次 stereo-range 差异；保留 VIO 两组各 3 个 >1 m 相邻位移，不作精度推断。
