# 方案 B 紧耦合 ESKF 技术基线收尾与冻结 - 实施计划

> 本清单只覆盖冻结、资产、诊断和有限验证。旧 `.trae/specs/b-accuracy-cleanup/tasks.md` 保留为历史精度实验记录，不再作为 B 新功能扩展队列。

## Task 1: 固定 r6/r5/r7 基线与差异包
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 汇总 r5/r6/r7 的 manifest、validity、launch/配置、ELF、TUM、PCD、factor/export/match 诊断和日志状态。
  - 保存 source head、限定路径工作区差异补丁、关键源文件 SHA-256 与 r5→r6 参数/代码差异；不执行 commit/stage。
  - 校验 r6 PCD 全量审计，确认 r7 的 INVALID 标记与自动统计排除规则。
- **Acceptance Criteria Addressed**: AC-1, AC-8
- **Test Requirements**:
  - `rule` TR-1.1: 冻结清单中的每个存在文件均记录大小和 SHA-256，抽样/全量重算一致；缺失字段显式标为 unavailable，不用空文件冒充。
  - `rule` TR-1.2: r5/r6 的 source head、workspace、launch、关键源哈希和 `vio_frame_topic/vio_preserve_scan_geometry/诊断字段` 差异均可机器读取；r7 不出现在有效 run 列表。
  - `rule` TR-1.3: 冻结前后 `git diff --cached` 无新增暂存，未创建 commit；记录实际 `git status --short` 供独立核对。
- **Completion Evidence（2026-12-14）**:
  - 生成 `freeze_artifacts/freeze_manifest.json`：130 个源文件/目录展开记录无缺失；r5/r6/r7 各声明 28 类运行证据，分别可用 20/24/23 项，缺失项均标 `available:false`。
  - `r5_r6_differences.json` 记录 source head、launch、workspace、参数和关键源哈希；r6 的 18 个关键源文件当前哈希与 manifest **全部一致**。当前 HEAD 已外部推进到 `ea5468f9`，r6 原 HEAD 为 `8ffaad78`；另存 `r6_source_baseline.patch` 和 `r6_source_head.txt`，不把 HEAD 差异误记为本轮提交。
  - r6 PCD SHA-256 `696e4f6e...1b982d` 与全量审计已归档；r7 的 validity=RECORDING_FAILED、INVALID 标记和空旁路数据均保留在无效分类。
  - `verification.json`：`no_new_staging_or_commit=true`，冻结前后 staged 均为空，HEAD 未由本任务改变。
- **Notes**: 补丁包含并行工作区修改，只用于精确重建当前源码状态，不表示这些修改全部属于 B；清单必须按路径标注归属。

## Task 2: 形成真实调用关系的模块资产表
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 逐项审计 Persistent Anchor、FeatureTrack、KeyframeManager、MSCKF、PhotometricConstraint、UnifiedEstimator、MapCommitScheduler、Degeneracy Prior、Colorizer、诊断评测工具。
  - 区分独立 B 单体、B VisualPipeline 离线/诊断路径和 D 的 FL2 代理运行时；核对 README 的架构描述。
  - 标注“提取给 A、供 D 参考/迁移、保留原型、B 基线、公共模块、优先提取工具、停止扩展”。
- **Acceptance Criteria Addressed**: AC-2, AC-8
- **Test Requirements**:
  - `rule` TR-2.1: 10 类资产逐项给出绝对路径/行号、实际调用点或“未接入”证据、测试路径和处置；自动搜索的“主链路”标签必须经调用点复核。
  - `rule` TR-2.2: 对 README 与代码冲突给出最小勘误或适用范围说明，至少明确 MSCKF、UnifiedEstimator、MapCommitScheduler 在当前独立 B 与 D 代理链路中的真实状态。
- **Completion Evidence（2026-12-14）**:
  - `module_assets.md` 覆盖全部 10 类资产，并逐项给出路径/行号、调用状态、测试和处置；明确独立 B 与 D/FL2 代理链路。
  - 调用点复核确认：MSCKF/光度项只进入本地质量统计，实际 factor 仅取 `lv_residuals`；UnifiedEstimator/MapCommitScheduler 无当前 pipeline/app 调用；各向异性位置先验仅见 A 调用。
  - 最小勘误：`common/super_livo_common/README.md` 更新旧 B buildLidarPrior/unified_estimator 描述；`lidar_visual_constraint.hpp:17-18` 标注当前实际投递路径。未删除历史实现。
- **Notes**: 只改现有 README 的必要范围或新增本规格下的资产表，不重写 B 的历史实验记录。

## Task 3: B-01 修复并验证诊断录制与无效轮隔离
- **Status**: `completed_for_tum_and_cpp_points_state_exit_open_in_Task4`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 用最小复现定位 r7 Python `record_lio_points.py` 转换异常；优先改为已验证的 C++ 进程内诊断写入或精简消息字段解码，避免继续依赖完整 Python LioFrame 转换。
  - 为 TUM/点/因子/IMU 诊断记录补齐启动、计数、flush/close、异常退出和文件完整性元数据。
  - runner 自动识别录制进程异常、输出目录创建失败、行数/序号覆盖不足和 SIGSEGV，确保无效轮不进入有效统计。
  - 对正常结束、SIGINT/SIGTERM、消息异常和输出失败做故障注入；不改变估计行为。
- **Acceptance Criteria Addressed**: AC-3, AC-8
- **Test Requirements**:
  - `rule` TR-3.1: 自动化测试或受控短窗证明预期消息数、接收数、写入数和索引一致；正常 SIGINT 后所有文件关闭且可解析，metadata 含 rows/bytes/SHA-256/complete。
  - `rule` TR-3.2: 至少三类故障注入（转换/回调异常、输出不可写、异常退出）均产生明确失败原因和非 VALID 状态；无效目录被统计脚本排除。
  - `rule` TR-3.3: 修复后的录制通道在完整 Bright 回放或明确标注的等效全量验证中无未解释录制退出；若完整回放尚未运行，只能关闭短窗测试，不得宣称全段稳定。
- **Completion Evidence（2026-12-14，短窗部分）**:
  - `record_trajectory.py`/`record_lio_points.py` 将 `KeyboardInterrupt` 与 `ExternalShutdownException` 视为正常 signal shutdown；metadata 增加 rows/bytes/complete/exit_kind/close_error。真正的回调/运行时异常仍返回 1，不被吞掉。
  - 新增进程内 C++ `DiagnosticPointRecorder`：直接消费 LIO `raw_frame`，有界异步队列、标准 ZIP-store/NPY NPZ（world/body/body_cloud）、JSONL 索引和 `recording_complete.json`。runner 不再启动 Python 点订阅，改为 `point_record_dir/stride` 参数，并校验 accepted/saved/NPZ/index/write_errors/dropped_queue。
  - 修复 ZIP local header 的 32/16 位字段布局错误；`test_diagnostic_point_recorder` 通过，NumPy 直接读取并核对形状/数值；输出不可写会明确抛出。
  - Python **22/22** 配置与审计测试通过；C++ recorder、`test_vio_match`、`test_split_types` 通过。
  - 在线 `b_freeze_20261214/b01_cpp_recorder20_r1`：20 s 短窗，`DEGRADED/PARTIAL_WINDOW_NOT_FOR_ACCURACY_TABLE`，但 `recording_failed=false`；received/accepted/saved=197/98/98，drop/write error/invalid=0，98 NPZ 与 98 JSONL 一致。抽查 6 个 NPZ 的 world/body/body_cloud 形状和有限值通过；pre/post/vio metadata 的 rows/bytes/complete 全部匹配，exit_kind=`signal_or_external_shutdown`。
  - 队列丢弃、写错误、complete=false、accepted≠NPZ、缺关闭 manifest 的自动无效分类均由 `PointRecordingAuditTest` 覆盖。
  - **TR-3.3 尚不能关闭**：完整 Bright 的录制稳定性留待 Task 4/5/6 共用的一次完整诊断回放验证；当前不得宣称全段稳定。
- **Completion Evidence（2026-12-14 全段关闭常规通道）**:
  - r9/r10/r12 完整 Bright 回放的 C++ 点录制均 complete=true、accepted=saved=NPZ=index、drop/write error=0；r12 为 644 received、322 stride-2 accepted/saved。
  - r12 `VALID/CLEAN_EXIT`，pre/post/vio/image-state TUM metadata 完整，必需轨迹覆盖 pass，PCD 有效。**TR-3.3 对 TUM + C++ 点录制通道关闭。**
  - r9/r10 的 LIO 析构 SEGV 与 state CSV 开启相关，归 Task 4/U1；不把它表述为 TUM/点录制文件不完整，也不把 r9/r10 算作 VALID。
- **Notes**: 不通过降低订阅覆盖、丢弃异常消息后继续记为完整来通过测试。

## Task 4: B-02 实现低开销状态环形诊断并分析异常窗口
- **Status**: `in_progress_stage_scope_complete`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 在 LIO/IMU 现有边界增加固定容量环形记录：IMU 序号/时间/dt、传播前后 R/p/v/bg/ba/g、LIO 先验/后验及 P、点面迭代计数/残差/增量、视觉状态版本、scan ID 和地图提交版本。
  - 增加异常触发和显式请求的异步落盘；默认关闭重诊断，不逐帧同步写大文件。
  - 在无并行重负载时复现/检查 5873 s 附近及重复 run；无法复现时保留证据限制。
- **Acceptance Criteria Addressed**: AC-4, AC-8
- **Test Requirements**:
  - `rule` TR-4.1: 单元/回放测试验证环形缓存容量、淘汰计数、时间戳单调记录和触发落盘完整性；关闭时不产生额外诊断文件。
  - `rule` TR-4.2: 对目标异常段输出统一时间轴的传播增量、LIO 增量、视觉增量和 scan/map 版本；每个缺失字段明确标 unavailable。
  - `rule` TR-4.3: 结论按“已定位阶段/仅相关/未解决”分级；若根因未确定，必须列出已排除阶段和复现限制，不以日志时间相关性冒充因果。
- **Completion Evidence（2026-12-14，阶段级）**:
  - 新增固定 65536 容量 `StateStageRecorder`，退出写 CSV；样本跨库存储改为 `std::array`，移除 Eigen ABI 布局依赖。修复首版 `StateStageSample` 在适配器/native-flags 记录库间的偏移错位；新增 `valid` 位（bit0 全状态/P 有限，bit1 四元数单位化）。`test_state_stage_recorder` 通过，覆盖容量、淘汰、顺序、36 列和 valid。
  - r1 首版无效布局不得用于数值分析；修复后 r3：684 行，image_propagated=182、lio_posterior=180、host_post_visual=180、visual_enter/iteration=71，全部 valid=3、非有限=0、坏四元数=0、ring_dropped=0。`state_stage_summary.json` 与 `stage_chain_audit.json` 位于该 run。
  - 时间语义已纠正：`lio_posterior` 是 native LIO 更新后、视觉因子前；`visual_enter/event_time` 和 iteration 使用 host 时间与 raw scan ID；`host_post_visual` 是发布前状态。`state_version` 仅在 LIO 扫描后递增，不代表异步 IMU 推进或地图提交版本。无视觉进入的主机也有约 `1e-6 deg` 的四元数差，故 LIO→host 全差不能直接归因视觉。
  - r2 曾出现 scan 4→5 的 5.799 s event-time 空洞和 0.912 m/4.232° 跨洞变化；r3 最大 LIO dt=0.300 s，未复现该空洞。只读 bag 审计 `input_audit/raw_imu_summary.json`：13515 条原始 IMU，header dt 最大 10.997 ms，>100 ms 为 0，非正 dt=2；可排除 bag 内 IMU header 长断流，不能排除回放调度、队列或处理阻塞。
  - r2/r3 在 SIGINT 后出现 `fl2_lio_node` 析构期 `-11`；r4 GDB 捕获主线程 `__libc_free -> _Sp_counted_ptr<pcl::PointCloud<PointXYZINormal>> -> LIVMapper::~LIVMapper -> main`，当次 GDB 下未复现 `-11`；r5 关闭 state CSV 后干净退出。该问题是时序相关的退出竞争/所有权缺陷，状态文件均已先 flush；不得据此声称定位了 r6 5873 s 大步长。r1 另有 `free(): invalid pointer` 后 `-6`，旧分类误为 CLEAN；runner 现在同时识别 SEGV/ABORT，索引按日志追溯将 r1 改为 `INVALID_EXIT/POST_SIGINT_ABORT`，不再仅以 DEGRADED+CLEAN 掩盖。
  - **未覆盖/未解决**：内部每次 IMU 传播前后精确状态与实际 dt、点面迭代约束/残差/完整 19 维增量、地图提交 scan/map version、r6 5873 s 根因。现有 image-cut/LIO/visual/host 状态链不等于这些内部量；不以跨 run TUM 或 wall time 冒充。
- **Notes**: 不放宽时间门限、不允许乱序 IMU 预测、不用无界外推掩盖缺口（参见经验 100031554）。

## Task 5: B-04 固定观测集非线性扰动恢复
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 从实际 accepted 因子保存/恢复世界点、像素、外参、质量、方差、Huber 和宿主线性化位姿；先做基线 used/残差/H/b 一致性检查。
  - 对至少 3 个代表帧施加 1/3/5/10 cm 平移和 0.1/0.3/0.5/1° 旋转，固定对应关系与权重口径，重新投影和迭代。
  - 分别运行纯视觉无先验和加入真实 P 的更新；保留所有失败/发散结果。
- **Acceptance Criteria Addressed**: AC-6
- **Test Requirements**:
  - `rule` TR-5.1: 基线复现的残差/权重/H/b 与在线记录差异有明确阈值和报告；若使用固定子集，必须与完整因子分开命名，不能宣称逐位一致。
  - `rule` TR-5.2: 每帧×每轴×每档×两种先验模式均有结果或显式失败原因；输出恢复率、最终位姿误差、像素 RMS、迭代次数和收敛标志。
  - `rule` TR-5.3: 至少一个已知无扰动恒等测试和一个解析/数值 Jacobian 测试通过；测试不依赖跨 run 特征 ID 或跨轨迹地图混用。
- **Completion Evidence（2026-12-14）**:
  - 报告：`nonlinear_perturbation_report.md`；有效结果仅为 `perturbation_host_v2/`，早期未扰动先验中心误设的 `perturbation_visual/`、`perturbation_host/` 明确废弃，不得引用。
  - 固定 r8 前 6 个成功因子；在线 used=6/6 对齐。图像 H/b 经 `T_image_from_host` 映射到 host 后，H 相对差 `8.63e-7–4.93e-5`，b 相对差 `0.0688%–0.5400%`。
  - Jacobian 最大绝对误差 `4.04e-8`，无扰动 b 范数为 0，已知合成 0.01 rad（约 0.573°）旋转和独立 3 cm 平移自检可收敛。每模式 144 条：visual_only 135 收敛/9 达迭代上限；host_P_sensitivity 48 收敛/96 达上限。恢复参考是原记录 host 位姿而非真值；失败和负恢复率全部保留。
  - `host_P_sensitivity` 是先验中心位于扰动 T0 的记录 P 敏感性实验，不是历史图像时刻协方差更新；不据此调整视觉权重。
- **Notes**: 这是局部几何观测能力测试，不是 GT ATE，也不重新评价前端跟踪/外点剔除。

## Task 6: B-05 严格扫描几何完整回归与固定观测 A/B
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 扩展同一扫描在不同当前图像位姿下的 `point_w/point_i/point_crossmat`、法向、`var_nostate`/世界协方差旋转不变量测试。
  - 在 VIO match trace 中记录 image stamp、scan ID、scan pose time、T_wi_image/T_wi_scan、复用原因和协方差来源；校验 scan ID 与图像时间对应。
  - 用固定观测集比较旧/严格几何的投影、H/b 和残差；如跑在线 A/B，只改变该开关并记录覆盖差异。
- **Acceptance Criteria Addressed**: AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 同一旧扫描的世界几何在不同 T_wi_image 下保持不变；精确匹配时严格/旧路径一致；非零杆臂、非单位旋转和协方差测试通过。
  - `rule` TR-6.2: 复用 trace 可逐图区分 exact/interpolated/reused/rejected，并含 scan ID、图像时间、扫描位姿时间和几何模式；不匹配不会静默冒充当前扫描。
  - `rule` TR-6.3: 固定观测集 A/B 的唯一变量是几何模式，输出坐标/协方差/残差差异；r6 的 3 次复用仅归档为执行证据。
- **Completion Evidence（2026-12-14，离线完成、在线复用待触发）**:
  - 新增纯函数 `vioScanGeometry` 和非单位 `T_il`、非零杆臂、非对称协方差、两个不同图像位姿的回归：strict 世界点/法向/无状态协方差不随 `T_wi_image` 改变，扫描局部量不变；legacy 世界量随图像位姿改变。固定合成观测 strict/legacy 投影差 `454.529 px`；另存 8/8 有效观测的 `freeze_artifacts/geometry_ab/fixed_observation_ab.json`，含逐点坐标/UV/残差/3×3 协方差及完整 6×6 H/b/SSE，H 相对差约 1.46673。`test_vio_match` 通过。
  - r8 trace 9134 行：exact=170、reject=8963、no_data=1，全部 geometry_mode=strict_scan，**reused_scan=0**。因此在线复用不变量未被触发；字段存在和 strict 路径执行不等于复用正确。
  - 未增加复用年龄、位移/旋转门限来制造样本。r9 出现 6 次复用，但 trace 补填条件导致字段默认，不能验收；随后改为从 donor `left.msg` 快照统一填充 exact/interpolated/reused 的 scan/time/pose/extrinsic，避免历史索引竞争。
  - r10 的 4 次、r12 的 1 次自然复用经 `reuse_trace_audit.json` 检查全部通过：scan ID、image/scan/pose time、非零 T_wi_scan、extrinsic_il=1、strict_scan、issues=0。**TR-6.1/6.2/6.3 关闭；仅证明坐标语义和执行，不证明质量/精度收益。**
- **Notes**: 不增加复用年龄、平移/旋转门限或复用数量来制造更多样本。

## Task 7: B-03 延迟因子有限对照与 C 可行性裁决
- **Status**: `blocked_B_C_A_complete`
- **Priority**: medium
- **Depends On**: Task 3, Task 4
- **Description**:
  - 保留并汇总 A（当前 `T_image_from_host`）的延迟、状态间隔、P/H/修正和轨迹影响。
  - 检查代表段完整历史状态、IMU、LiDAR、地图和因子快照是否足以做 B：图像时刻更新后完整重放后续 IMU 与 LIO。
  - 只有在相关性和协方差变换可证明正确时才实现 C 的离线原型；否则记录 blocked 和缺失条件。
- **Acceptance Criteria Addressed**: AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-7.1: A/B 对照报告明确同起点、同输入、同地图、同因子和重放边界；B 的验收清单必须证明包含 LIO 更新，而非仅 IMU 传播。
  - `rule` TR-7.2: 若输入不足，任务记为 blocked 并给出 Unblock Condition；若完成 B，则比较当前 host 修正、P 变化和后续轨迹，且有重放一致性测试。
  - `rule` TR-7.3: C 未通过协方差对称性/PSD、相关性和数值一致性检查前不得接入默认链路或调整视觉权重。
- **Completion Evidence（2026-12-14）**:
  - A 对照及 B/C 裁决见 `delayed_update_feasibility.md`。r6 accepted=187：host−factor P50/P90=100.27/199.68 ms，max=199.99 ms；图像时刻−host 位置差 P50/P90/max=4.41/10.05/27.67 cm，旋转差=1.19/2.09/4.64°；图像位姿查询 age 全为 0。r5 accepted=412 的对应统计为 100.12/100.63/200.00 ms、4.13/6.17/14.83 cm、1.08/2.05/3.65°。
  - B blocked：缺少可回滚完整 19 维状态/协方差、后续 IMU+LiDAR 消费顺序、同刻地图/关联快照和确定性异常段 runner。禁止 IMU-only 重放或跨 run TUM 差冒充完整历史基准。
  - C 不实现：缺少历史克隆与当前状态交叉协方差、状态转移和边缘化记录；不得直接克隆位姿套当前 P，也不得在相关性不明时放大视觉权重。Unblock 条件已在报告中逐项列出。
- **Notes**: 用户已批准“有限诊断对照”范围，不要求本轮完整实现三种在线机制。

## Task 8: 冻结技术报告、归档与独立审查
- **Status**: `completed_with_open_technical_limitations`
- **Priority**: high
- **Depends On**: Task 1, Task 2, Task 3, Task 4, Task 5, Task 6, Task 7
- **Description**:
  - 汇总有效/无效实验、模块资产、r5/r6 差异、诊断结论、扰动与扫描回归、未解决问题和冻结后维护规则。
  - 将最终报告和机器可读索引放在本规格目录或既有 output 冻结目录；大 PCD 留在 `/home/ywj/slam_data/output`。
  - 队列清空后进入独立 Review，修复所有 actionable finding。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 每个 AC 都有可点击路径、命令、测试输出或明确 blocked 记录；有效结论均来自 VALID 或明确标注的短窗/离线固定集，r7 等无效轮被排除。
  - `rubric` TR-8.2: 证据可追溯与结论分级；scale 1-5；1=叙述混杂且隐藏无效/未完成项，3=主要证据齐全但少量边界含糊，5=结论可逐项复核且因果/相关/未解决清楚；threshold >=4。
  - `rule` TR-8.3: 冻结声明列出允许的复现缺陷修复、构建维护、独立模块提取和对照实验；无新增 B 功能任务混入。
