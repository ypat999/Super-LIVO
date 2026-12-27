# 方案 A：导航级抗退化 LIVO - 实施计划

> 执行顺序按阶段推进；外部真值数据任务与本地实现可并行，但依赖它的验收不得用代理轨迹替代。所有实验串行、独立目录、默认关闭新机制。

## Task 1: 冻结 Super-LIO 单体 A0 版本与可恢复补丁

- **Status**: `completed`
- **Completion Evidence**:
  - `baseline/manifest.json` 记录 root HEAD `ea5468f91cbd01489b4bc4232d567b0efd30627f`、Super-LIO HEAD `0a325085a4809d7addebeed44d93ffee6e1ece87`、146 个根仓库已跟踪改动、203 个未跟踪路径及 Super-LIO 无已跟踪改动；完整 patch、未跟踪源码归档、源码/配置哈希、ROS 环境和数据存在性均已保存。
  - TR-1.1: `visual_a_app` SHA-256 `fd9c0c95…df825bc`、`visual_a_node` `d8adcc14…16b873`、`super_lio_node` `42436e1c…18b3d4`；`baseline/binary_recheck.txt` 中三个节点及记录链接库全部 OK。
  - TR-1.2: A 路径限定补丁在临时 HEAD 副本 `git apply --check/apply` 成功，1 个已跟踪改动文件恢复后 SHA-256 与原文件一致；Super-LIO 无已跟踪改动，未跟踪内容单独归档。见 manifest `restore_check`。
  - 额外配置自检：`baseline/config_smoke/node.log` 显示节点成功初始化、加载 NTU 相机/外参与 production 参数，`inject=0 reinject=0`，SIGINT 后正常打印统计并退出，无残留 `visual_a_app` 进程。该自检不处理 Bag，不作为精度证据。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 保存 A、Super-LIO、相关消息包的 HEAD/submodule、完整未提交 diff、关键文件哈希、实际 ELF/静态库哈希、构建命令、ROS/编译器环境、配置和启动入口。
  - 将当前 `visual_pipeline.cpp` 的 51 行彩色诊断改动原样纳入冻结补丁，不回滚、不据为已有。
  - 在独立构建目录/副本验证源码补丁可恢复，记录实际 `ros2 pkg prefix` 与节点路径。
  - 建立 `/home/ywj/slam_data/output/a_navigation_20261214/baseline/` 证据目录和后续 run manifest 模板。
- **Acceptance Criteria Addressed**: AC-1, AC-14
- **Test Requirements**:
  - `rule` TR-1.1: manifest 必需字段齐全，节点实际路径的 SHA-256 与启动前记录一致；缺失字段必须显式标 unknown 并说明。
  - `rule` TR-1.2: 冻结 patch 在干净副本 dry-run/apply 成功，至少一个关键文件的恢复后哈希与冻结值一致；不得修改原工作树来执行此测试。
- **Notes**: 不创建 commit/stage；若并发构建替换二进制，当前运行标记为 binary-unverified。

## Task 2: 核实 reinject、inject 与轨迹保存语义

- **Status**: `completed`
- **Completion Evidence**:
  - TR-2.1: 新增 `pose_correction_history.hpp`，原样固定 A0 的首节点前单位、节点间平移/slerp、末值保持、无最大间隔过期、时间戳替换和容量淘汰语义；`test_pose_correction_history` 覆盖非单调时间、重复 stamp、空洞/长间隔、容量和 NaN。与 `test_color_pose_lookup`、`test_visual_update`、`test_future_pose_buffer` 一并 4/4 通过，见 `baseline/ctest_task2.log`。
  - TR-2.2: `runs/task2_reinject_smoke_r3/pose_trace.csv` 共 268 个视觉帧，其中 62 个 accepted；`pose_semantics_verification.json` 显示 62/62 的 `T_out/T_solve/dx` 重建通过，位置 P95 `1.16e-8 m`、旋转 P95 `8.58e-8 deg`，268/268 visual TUM 匹配，位置 P95 `7.25e-10 m`、旋转 P95 `8.12e-8 deg`。268/268 的 `T_solve` 符合修正历史插值或原始 LIO 分支。
  - 新增默认关闭的 `debug.pose_trace_csv` 仅记录 `T_base/T_solve/T_out/dx/gate`，不改变定位；`rememberPoseCorrection` 与插值改为等价调用公共 helper。首次短跑因墙钟图像过期（age≈8.5e8 s）为 0 视觉帧，第二次修正回放设置后成功；两次无效/缺陷诊断未作为通过证据。
  - 真实运行配置为 Retail 20 s 起、0.5x、视觉机制强制 assist、color off；不是精度或参数基线。运行期间发现其他 agent 的 B 回放，未停止或干扰，也未再启动并行回放。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 绘制 `onLioOutput`、视觉 worker、`correction_cache_`、`takeCorrection`、`T_wl_solve`、A odom、`/lio/odom` 和 TUM 保存的调用链及时间戳语义。
  - 用合成缓存样本覆盖非单调时间、插值、空洞、末值保持、重复查询、过期和 `inject/reinject` 互斥。
  - 在一次真实短运行中逐帧关联原始 LIO、求解位姿、修正增量、发布位姿与保存轨迹。
  - 若发现确定性缺陷，先保存失败证据并另建最小修复任务；不得把行为变更混入“当前 A0”基线。
- **Acceptance Criteria Addressed**: AC-2, AC-14
- **Test Requirements**:
  - `rule` TR-2.1: 现有及新增缓存/互斥测试全部通过；构造的无效插值不产生单位矩阵或最新样本误写，过期/重复修正不改变状态。
  - `rule` TR-2.2: 真实短运行至少覆盖 100 个 LIO 帧；抽查不少于 20 个修正事件，能从日志/trace 重建同一时间戳的 `T_lio_raw`、`T_solve`、`dx`、`T_out`，坐标和原点标记明确。
- **Evidence**: 调用链文档（写入结果 JSON/既有调试记录，不新建无关 Markdown）、测试日志、`pose_semantics.json`。

## Task 3: 建立统一轨迹、真值、跳变和资源评价器

- **Status**: `completed`
- **Completion Evidence**:
  - TR-3.1: `test_navigation_metrics.py` 用已知 SE(3) 变换、5 s RPE、2 m 孤立跳变、稀疏真值和空轨迹验证；已知变换恢复后位置 RMSE <1e-8 m，2 m 离开/返回检出 2 个事件，稀疏 GT 与无 GT 不生成虚假 0 误差。见 `baseline/test_navigation_metrics.log`。
  - TR-3.2: 参考坏段仅从评分掩码剔除（全段误差增大而评分段仍 <1e-8 m），估计轨迹和跳变检测不删除；TUM 重读结果与直接输入一致。修复了 0.1 s 浮点边界导致真值匹配从约 50 降到 23 的问题，现使用 1e-6 s 数值容差。
  - TR-3.3: `navigation_metrics.py` 固定时间偏移、GT 最大间隔、对齐区间、SE(3) 无尺度拟合、5/20 s RPE、参考异常段、跳变阈值及跨跑汇总 schema；无 GT 时 `absolute_ATE_valid=false`。Task 2 的 LIO/visual TUM 已生成相对指标 JSON。
  - 另交付 `resource_sampler.py`、`summarize_resources.py`、`audit_run.py`；静态 run manifest 能记录二进制/domain/bag/日志/TUM，资源采样器在无进程时正确输出空样本而不伪造资源值。完整有效性仍需输入覆盖、退出状态和丢帧人工/自动复核。
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 复用 `odom_vs_gt.py`、`traj_compare.py`、RTK 脚本和现有资源分析；为缺失数据定义统一 schema。
  - 实现同时间戳配对、固定初始段 SE(3) 对齐、5 s/20 s RPE、终点/20 s 位移、健康/退化分段、跨跑中位/P90/P95、单帧跳变和相对 LIO 修正量统计。
  - 真值配置在查看变体结果前固定：时间偏移搜索范围、坐标/外参、对齐段、参考异常段和退化事件来源。
  - 建立 run validity gate：bag 完整、输入覆盖、domain、二进制哈希、严重丢帧、正常退出和 PCD 完整性。
- **Acceptance Criteria Addressed**: AC-3, AC-4, AC-13
- **Test Requirements**:
  - `rule` TR-3.1: 用已知平移/旋转合成轨迹验证 ATE/RPE 和跳变检测；注入已知异常时必须检出，缺失对应时间戳返回 null 而非 0。
  - `rule` TR-3.2: 同一输入重复计算得到数值一致结果；参考异常帧只从真值评价中剔除，A 的对应时段和其他指标仍保留。
  - `rubric` TR-3.3: 评价口径可审计性；1=仅终点/均值；3=有 ATE/RPE/分段但缺固定对齐或跨跑统计；5=真值、对齐、分段、异常处理、跳变、资源和无效运行规则均有配置及原始证据。阈值 >=4。
- **Notes**: 没有独立真值时只输出 relative/reference 指标，并在报告顶层标记 `absolute_ATE_valid=false`。

## Task 4: 恢复并审计 NTU/RTK/替代真值数据

- **Status**: `blocked`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 按用户提供的新路径定位 NTU `eee_03` 完整 bag、走廊裁剪 bag、相机/标定和 `ground_truth.csv`，以及 RTK-SLAM `construction_seq2_r2` 与 `eval_ref`。
  - 审计图像 topic/帧率、相机模型、LiDAR/IMU 外参、真值来源和完整 6-DoF 或仅位置能力；检查时间同步、坐标系、覆盖和异常段。
  - 若 RTK 数据无图像，明确只用于纯 LIO/轨迹参考；若用户提供替代数据，记录等价能力和新增限制。
  - 保存数据清单、哈希/大小、元数据和预注册评价窗口，不修改原始 bag。
- **Acceptance Criteria Addressed**: AC-3, AC-7, AC-9
- **Test Requirements**:
  - `rule` TR-4.1: 数据清单中的路径真实可读，bag 元数据与 topic 类型可解析；视觉组必须存在可解码图像及匹配标定，真值组必须有独立来源和时间/坐标说明。
  - `rule` TR-4.2: 无图像或仅位置真值的数据集被正确标记，未计算不存在的视觉 A 或旋转 ATE 指标；缺失项保持 blocked/null。
- **Blocked By**: 2026-12-14 再次检查 `/home/ywj/slam_data/ntu_viral` 与 `/home/ywj/slam_data/rtk_slam` 均不存在；用户选择恢复或提供新路径，但尚未提供。
- **Unblock Condition**: 用户给出恢复目录/挂载或替代真值数据路径，且 TR-4.1 的可读性、图像、标定和真值来源检查通过。

## Task 5: 建立可用 Bag 的 A0/LIO 机制与资源基线

- **Status**: `completed`
- **Completion Evidence**:
  - TR-5.1: `baseline/navigation_baseline_runs.csv` 记录 LIO/A0 各 3 次有效重复（Retail 20–50 s、0.5x、color off、独立 domain 214）。每轮约 317–320 个有效位姿、35 s；共同的最大 3.2 s 起始/首图附近缺口单独保留，未据此宣称完整全段实时性。所有节点正常退出，输入/日志/TUM/资源文件齐全。
  - TR-5.2: 三次 A0 均记录 358 视觉帧、32845 有效约束、0 accepted；这是默认健康门控下 tracking-only 的结果，不是退化场景无纠正力的证据。`baseline_metrics.json` 含跨跑样本数、缺口、跳变、RSS/CPU 和接受计数；无真值，`absolute_ATE_valid=false`。健康段无 >0.5 m/>10° 单帧事件，位置 step P95 约 0.419 m（该指标受 0.5x 回放时间戳与运动速度影响，不等于异常跳变）。
  - TR-5.3: `resource_metrics.json` 三次汇总：LIO/A0 RSS P95 中位约 324/374 MiB，CPU P95 约 31.0%/49.9%（one-core=100%）；`baseline/timing_summary.json` 记录 A0 视觉 1 Hz 抽样总耗时中位 14.8–16.0 ms、P95 25.3–26.5 ms，以及宿主 Observe/Odom 最终 avg/max。宿主逐帧 P95 尚缺，Task 18 必须补齐后才能判定 5%/10% 预算。
  - 注：Task 11 之后的新 ESKF 适配器不改变 A0 reinject 路径；本基线 A0 数值对应冻结 reinject 行为及等价缓存 helper。
- **Priority**: high
- **Depends On**: Task 2, Task 3
- **Description**:
  - 在 Bright/Retail 固定健康和回访窗口运行纯 LIO 与 A0；若 NTU 提前恢复，优先加入走廊退化段。
  - 保存视觉漏斗：跟踪、深度来源、有效约束、RMSE/condition、门控原因、接受率、实际 dx、退化方向修正、恢复和失效。
  - 记录宿主回调耗时、视觉 worker 分位耗时、队列、CPU、RSS、图像/点云输入间隔和丢帧；同组有效重复目标 3 次。
  - 与历史 NTU 98.4/102.9 m 结果分开，不把旧数字当作当前二进制结果。
- **Acceptance Criteria Addressed**: AC-4, AC-13
- **Test Requirements**:
  - `rule` TR-5.1: 每次进入对比的运行均通过 validity gate；轨迹覆盖、图像覆盖和退出状态有数值，失败/无效运行单独列出。
  - `rubric` TR-5.2: A0 基线完整度；1=只有终点或 applied 数；3=有单次轨迹与漏斗；5=至少 3 次重复的轨迹、视觉修正方向、资源分位和跨跑范围齐全。阈值 >=4；无真值时标注最终导航精度未验证。
  - `rubric` TR-5.3: 资源基线可比较性；1=只有平均总耗时；3=有 CPU/RSS/队列但缺分位或帧间隔；5=宿主/视觉分位耗时、输入间隔、丢帧、RSS 和回放条件均可追溯。阈值 >=4。

## Task 6: 实现独立 PersistentVisualAnchor 核心与单元测试

- **Status**: `completed`
- **Completion Evidence**:
  - TR-6.1: `test_persistent_visual_anchor` 覆盖 pending/normal/healthy/degraded 升级与降级来源、健康坐标防覆盖、连续失配不刷新 last_seen、隔离/恢复、全局失配保护、TTL、LRU hard cap、无效/NaN 输入和计数；最终 PASS 见 `baseline/test_persistent_anchor.log`。
  - TR-6.2: `max_anchors=3` 的 5 个顺序观测只保留最新 3 个，evicted=2；NaN/无效观测不创建锚点。`Result` 只返回坐标/协方差副本，不暴露可悬空内部指针；非有限/零 sigma 被拒绝。
  - TR-6.3: 每次创建、升级、失配、隔离、恢复、淘汰均有显式状态和计数；协方差由基础地图 sigma、质量/失配倍率及年龄项组成。默认 `allow_candidate_constraints=false`，pending 不直接作为可信约束；尚未接入管线，默认行为未改变。
- **Priority**: high
- **Depends On**: Task 5
- **Description**:
  - 在 A 内新增轻量锚点模块，不依赖 B 的实现链接；字段包含 feature ID、`p_world`、建立/最后健康观测时间、来源、协方差、质量等级、失配计数、隔离和验证状态。
  - 实现健康/普通/退化/待验证四类质量及转换规则、历史关联、失配隔离、恢复验证、TTL/LRU、数量/内存上限和非有限值保护。
  - 初值只采用显式实验配置，不直接复制 B 的 20 s、60 px、5 cm、20000 上限；参数依据 Task 5 的像素噪声、帧率、运动和内存预算设定。
  - 默认 `enable=false`，关闭时不改变现有约束和输出。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 单元测试覆盖四类质量转换、健康锚点防覆盖、连续失配不刷新寿命、隔离/恢复、TTL/LRU、容量上限和 NaN/奇异协方差；全部通过。
  - `rule` TR-6.2: 容量压力测试中锚点数不超过 hard cap，淘汰后无悬空 ID 被复用导致错误关联；关闭开关时输出残差集合与 A0 完全一致。
  - `rubric` TR-6.3: 状态机可解释性；1=只有全局寿命和坐标；3=有质量/失配状态但转换依据不完整；5=每次升降级、隔离、恢复、淘汰均有原因和可测试的输入条件，协方差与来源完整。阈值 >=4。

## Task 7: 将历史锚点接入 A 的 KLT/深度/重投影漏斗

- **Status**: `completed`
- **Completion Evidence**:
  - TR-7.1: 管线按 feature ID 维护锚点，严格使用当前及历史观测；无未来观测参与。新增 `anchor.enable`、生命周期/质量/方差参数和逐 feature CSV（frame/stamp/ID/created/usable/isolated/recovered/quality/source/error/age/covariance）。
  - TR-7.2: 默认 `persistent_anchor_enabled=false`，原 `depths` 和 `reproj_->build()` 在本任务中不被锚点替换，因此默认 H/b 与轨迹路径不变；独立 app 编译通过，`test_persistent_visual_anchor` 仍 PASS。
  - 真实短窗 `runs/task7b_anchor_a0_r1` 覆盖 228 帧/27565 行/1181 个 ID。机制检查发现：新 ID 的当前深度重投影通常约 1–2 px，但旧 ID 的固定历史点误差随时间快速增长，出现大量失配/隔离；不能把首次深度直接视为长期世界锚点，也尚未允许其改变定位。该负结果转入 Task 8 的一致性门槛和关联模型修复，不进入 Task 9 的“可用锚点”结论。
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 将锚点关联到现有 feature ID 和严格时间顺序的观测；优先使用可信历史锚点，新地图关联与历史锚点冲突时保留两者来源并执行竞争/拒绝策略。
  - 为残差添加来源、年龄、质量、方差、失配和隔离字段；禁止退化期低可信地图直接覆盖健康锚点。
  - 接入现有退化门控和可视化/CSV 诊断，不引入完整 BA 或异步延迟因子。
  - 增加有效锚点数、来源分布、年龄、质量、拒绝原因、全局失配比例和内存计数。
- **Acceptance Criteria Addressed**: AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-7.1: 合成轨迹中同一 feature ID 的历史坐标只在允许的验证条件下更新；目标时刻之后的观测不得参与该时刻之前的锚点建立或恢复。
  - `rule` TR-7.2: 真实短运行中每个锚点残差可追溯到 feature ID、来源、年龄、方差和图像观测；默认关闭组与 A0 的有效约束、位姿和输出哈希/数值一致。

## Task 8: 锚点故障注入、参数标定与错误关联隔离

- **Status**: `completed`
- **Completion Evidence**:
  - TR-8.1: 单元测试新增“当前深度不一致阻止 pending 升级”，并保留全局失配保护、连续失配隔离和恢复测试；最终 `test_persistent_visual_anchor PASS`。真实 `task8b_anchor_a0_r1` 使用新二进制和含 `current_depth_error` 的 CSV：pending 不再按可信历史点隔离，误隔离由旧实现的 860 降至 14；全局保护仍不刷新健康锚点。
  - TR-8.2: 未同时放宽 KLT、深度、RMSE、condition 和年龄门限。新 ID 仅在当前深度误差 <=既有 `reproj.max_pixel_error=8 px` 时创建；恢复门限 5 px、warn 8 px 来自 A0 有效块约 1.3–2.2 px RMSE 的保守倍数，寿命/5 cm sigma/年龄方差仍标为诊断初值而非真值标定结果。
  - TR-8.3: 来源、质量、年龄、历史误差、当前深度误差和协方差均已记录。真实数据同时证明：多数旧 ID 的固定首次深度点不能长期复现，`usable` 行数不等于几何正确，也未用于 H/b。停止继续扫门限；长期锚点需多视角/多帧一致三维重建或更可靠关联，不能靠放宽门限启用。
  - 无效运行：`task8_anchor_a0_r1` 因编译错误后 runner 启动旧二进制，已写 `INVALID_OLD_BINARY.txt`，其统计不进入对比；后续 runner 必须先检查构建退出码。
- **Priority**: high
- **Depends On**: Task 7
- **Description**:
  - 注入重复纹理/错误 ID、深度跳变、遮挡、全局位姿异常、大比例同时失配、过期图像和非有限协方差。
  - 用 A0 的像素/深度噪声、KLT 轨迹长度、帧率和跨跑运动分布标定关联门限、寿命和方差；每次只调整一个有证据的变量。
  - 验证全局失配保护不会因整段真实退化而批量删除所有历史锚点，也不会让错误锚点集体获得高权重。
- **Acceptance Criteria Addressed**: AC-6, AC-10
- **Test Requirements**:
  - `rule` TR-8.1: 每类故障均产生预定隔离/拒绝/回退行为，输出位姿保持有限且 LIO 持续运行；全局失配期间不错误刷新或批量隔离健康锚点。
  - `rule` TR-8.2: 参数实验配置 diff 单变量，记录选择依据；未同时放宽 KLT、深度、RMSE、condition 和年龄门限。
  - `rubric` TR-8.3: 关联不确定性标定质量；1=所有锚点同一固定权重；3=有年龄/来源方差但缺少失配校准；5=像素、深度、来源和历史年龄共同决定方差，错误关联与全局异常有独立保护且经故障数据验证。阈值 >=4。

## Task 9: 锚点可用 Bag 健康段与跨跑回归

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 8
- **Description**:
  - 在 Bright/Retail 或已恢复的 NTU 健康/退化窗口运行纯 LIO、A0、A+Anchor；每组目标 3 次有效重复。
  - 检查健康段是否保持、退化方向修正是否与锚点观测一致、跨跑是否更稳定，以及是否产生新跳变/错误接管。
  - 比较锚点开启前后的视觉耗时和内存；若只有投影残差下降而轨迹无改善，不得进入真值推荐。
- **Acceptance Criteria Addressed**: AC-7, AC-13
- **Test Requirements**:
  - `rule` TR-9.1: 至少完成一组同 Bag 的 A0/Anchor/LIO 有效对照；所有运行通过 validity gate，默认关闭组与 A0 一致。
  - `rubric` TR-9.2: 健康与机制保持；1=健康段明显劣化或跳变；3=无明显跳变但 RPE/跨跑代价未量化；5=健康段 RPE 中位劣化 <=10%，无新增 >0.5 m/>10° 单帧跳变，锚点修正方向、数量和恢复时间线合理。阈值 >=4。
  - `rubric` TR-9.3: 跨跑稳定性；1=结果随机恶化；3=仅报告最佳单次；5=至少 3 次重复的真值前代理指标、修正量和离散范围均报告，且没有以最佳轮次替代整体。阈值 >=4。

## Task 10: 锚点独立真值验收与启用/停止决策

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 4, Task 9
- **Description**:
  - 在恢复并审计后的 NTU 完整真值序列及适用的走廊退化段上运行至少 3 次纯 LIO/A0/Anchor；按预注册分段计算 ATE/RPE、漂移和跨跑离散。
  - 若使用 0.5x 回放避免 LIO 队列断流，单独标记，不与 1x 实时运行混合。
  - 比较“纯 LIO 与 A0 中较强者”，作出默认启用、继续实验或停止的阶段门决定。
  - 未达硬门槛时保留负结果，不通过更换对齐、挑段或调低真值标准制造改善。
- **Acceptance Criteria Addressed**: AC-7, AC-3, AC-4
- **Test Requirements**:
  - `rule` TR-10.1: 真值来源、时间/坐标变换和异常段配置在结果文件中固定；所有 A 时段均保留，逐次运行而非仅最佳一次进入统计。
  - `rubric` TR-10.2: 导航收益；使用 AC-7 的 1–5 锚点和阈值 >=4。硬条件为退化段真值主指标改善 >=30%、ATE RMSE 与 5 s RPE 不恶化 >10%、健康段 RPE 中位劣化 <=10%、跨跑离散不增大且无新增不安全跳变。
- **Blocked By**: 独立真值数据尚未恢复；若只有走廊裁剪而无真值，本任务不能判 AC-7 通过。当前真实短窗还表明首次深度锚点不能跨帧保持一致，Task 8/9 必须先解决或隔离该关联问题。
- **Unblock Condition**: Task 4 提供至少一套含可用独立 6-DoF/位置真值且时间、坐标和图像能力明确的数据。

## Task 11: 验证宿主 ESKF 观测的数学、噪声与时间一致性

- **Status**: `completed`
- **Completion Evidence**:
  - TR-11.1/11.2: `test_eskf_pose_observation.cpp` 使用非单位初始姿态/位置、约 0.5° 旋转和非零平移目标，有限差分覆盖 6 个扰动方向；修正伴随项后最大 scaled Jacobian 误差 `1.40e-10`。真实 `ESKF::UpdateObserve` 在 4/8 次迭代配置下均 2 次收敛，位置误差 `1.13e-7 m`、旋转 `2.13e-7 deg`，协方差有限。见 `baseline/test_eskf_pose_observation.log`。
  - TR-11.3: `timeAllowed` 单元测试覆盖窗内/过期/负窗口/NaN；`ExternalObserve` 保留一次性 `takeCorrection`，并新增每 `frame_num_` 最多消费一次，避免 SuperLIO 既有两处 hook 调用在同一帧重复进入。第二处不删除，以免改变 B/C 公共行为。
  - 最小实现为 `eskf_pose_observation.hpp`：固定目标、右乘残差及 `A=Jr^-1*E^T` 信息 Jacobian；`visual_a_app.cpp` 已接入。未改 Super-LIO 公共 ESKF。
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 对 `ExternalObserve()/UpdateObserve` 做固定目标、非单位外参、杆臂、左右扰动、H、R、残差和协方差数值测试。
  - 用有限差分核对测量 Jacobian；验证 4/8 次迭代、重复调用、过期时间窗和观测只消费一次。
  - 记录图像时刻观测到宿主雷达时刻更新之间的实际状态基准；若需要最小适配器，只设计/实现加法式修正并先补失败回归。
- **Acceptance Criteria Addressed**: AC-8, AC-2
- **Test Requirements**:
  - `rule` TR-11.1: 已知小增量测试满足平移 <=2 mm、旋转 <=0.2°，4/8 次迭代差低于同容差；无 NaN、重复固定增量或协方差非正定。
  - `rule` TR-11.2: 有限差分 Jacobian 相对误差 <=1e-4；若数值差分在奇异配置失败，需给出可复现的合理解释和替代方向测试，不能静默跳过。
  - `rule` TR-11.3: 过期、未来超窗和重复观测均不进入更新；合法观测在正确估计器阶段只消费一次。

## Task 12: A1 代码级 ESKF 注入 dry-run 与最小必要修正

- **Status**: `completed`
- **Completion Evidence**:
  - TR-12.1: `runs/task12b_force_a1_r1/node.log` 的 `[Inject]` 计数从 2 calls/1 apply/1 same-frame-skip 增至 110 calls/95 apply/15 empty/0 stale/109 same-frame-skip；图像—宿主时间差约 −5～0 ms，证明修正被宿主路径消费且同帧第二 hook 未重复进入。
  - TR-12.2: 同 run 的宿主 `lio_navigation.tum` 有 228 个有效位姿，位置/旋转单帧 P95 为 `0.350 m`/`3.49°`，最大 `0.380 m`/`4.91°`，超过 0.5 m/10° 的事件为 0，节点正常退出。视觉全拒绝路径由 A0 三次基线及门控拒绝日志覆盖，未出现 NaN/崩溃；关闭注入的逐位 LIO 数值容差仍需 Task 14 的专用 A/B 测试加强。
  - 本组为 `GATE_FORCE=1` 的机制验证，不进入健康基线或精度对比；普通门控 A1 另保存在 `baseline_a1_r1`。Task 11 的 Jacobian/同帧门即本任务发现的最小必要修正，未同时调噪声或权重。
- **Priority**: high
- **Depends On**: Task 11
- **Description**:
  - 在真实短运行中开启 `inject`、保持 `reinject=false`，记录 `takeCorrection`、宿主时间、age、目标位姿、实际 dx、协方差和输出轨迹。
  - 仅在 Task 11 已复现缺陷时实施一个最小修复；默认噪声/权重不与修复同时扫描。
  - 验证视觉失败时 ESKF 继续执行 LIO 更新，关闭注入后回到同版本 LIO 数值路径。
- **Acceptance Criteria Addressed**: AC-8, AC-10
- **Test Requirements**:
  - `rule` TR-12.1: dry-run 的每个接受事件均有时间戳、固定目标、R、dx 和消费次数；无 stale/future 因子进入当前状态，无重复历史绝对修正。
  - `rule` TR-12.2: 关闭注入的 LIO-only 对照满足位置 <=1e-6 m、旋转 <=1e-5 rad；视觉全拒绝时无协方差异常压缩或进程崩溃。

## Task 13: A0/A1 真值对照与注入采用决策

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 12, Task 4
- **Description**:
  - 在相同真值序列、输入和重复条件下比较 A0 回灌与 A1 注入；可分别测试 Anchor 关闭/开启，但每次只改变一个主要变量。
  - 报告实际状态修正、轨迹连续性、ATE/RPE、健康段、跨跑方差和恢复表现。
  - 根据证据选择默认路径；若无净收益，保留实验开关并明确“机制验证通过但不采用”。
- **Acceptance Criteria Addressed**: AC-9, AC-3
- **Test Requirements**:
  - `rule` TR-13.1: A0/A1 使用相同 bag、标定、视觉输入和评价窗口；每组至少 3 次有效重复，运行哈希和参数 diff 完整。
  - `rubric` TR-13.2: 注入净收益；使用 AC-9 的 1–5 锚点和阈值 >=4。硬条件为真值主指标相对 A0 改善 >=20%、健康段劣化 <=10%、无新增跳变且协方差合理；只有链路成功不判为精度通过。
- **Blocked By**: 依赖 Task 10 的真值评价链和 Task 4 数据；数据未恢复时可先完成机制 dry-run，但不能给 AC-9 最终通过。
- **Unblock Condition**: Task 4 数据可用且 Task 12 数值/时序测试通过。

## Task 14: 实现视觉质量下降、LiDAR 退化与安全回退状态机

- **Status**: `completed`
- **Completion Evidence**:
  - TR-14.1: 新增独立 `VisualNavigationSafety`，覆盖启动验证、visual-degraded、visual-fallback、视觉超时、冷却、恢复、LiDAR-degraded-assist、锚点全局失配及 reason 计数；`test_visual_navigation_safety` 全部通过。真实 `task15_nav_safe_a1_r2` 共 227 视觉帧，后段 condition/spread 拒绝时进入 fallback，LIO 轨迹持续、节点 `node_exit=0`，无 stale 注入。锚点信号只作质量门控，不替换 depths、不改变 H/b。
  - TR-14.2: `task14_diag_off_a0diag_r2` 与同二进制 `task14_lio_same_lio_r1` 的 228 个原始 LIO 时间戳逐值相同（位置/旋转 max=0）；228/228 拒绝帧 `T_out=T_base`（max=0），发布 visual TUM 与 trace 的差约 `7.86e-10 m / 9.43e-8 deg`。注意 visual-debug 按图像曝光时刻打戳，不能与 production LIO TUM 直接同戳比较；旧 `task14_diag_off_a0diag_r1` 的跨时钟比较不作为通过证据。
  - TR-14.3: `navigation_trace.csv` 逐帧记录 state、solve/apply/verification、原始 gate、质量、degen、recovery、holdout、raw/applied dx、累计修正和 reason；状态转换另有日志。安全层默认 `navigation.enable=false`，关闭时严格旁路。
  - 边界：Retail 无独立退化真值，本任务只证明故障隔离/回退机制，不证明真实走廊退化收益；Task 10/13 仍 blocked。
- **Priority**: high
- **Depends On**: Task 12
- **Description**:
  - 统一跟踪不足、深度失败、重投影拒绝、锚点失配、全局异常、LiDAR 退化和视觉恢复的状态定义与转换条件。
  - 明确 visual-ok、visual-degraded、visual-fallback、lidar-degraded、recovering 等状态下谁提供位姿、允许何种修正以及如何输出。
  - 视觉不可用时停止新观测并保留 LIO 连续输出；不得通过增大修正量或放宽门限维持“接管”。
  - 增加低频状态转换日志和逐帧 reason 计数。
- **Acceptance Criteria Addressed**: AC-10, AC-6
- **Test Requirements**:
  - `rule` TR-14.1: 合成无图像/无跟踪/深度失效/全拒绝/错误锚点/LiDAR 退化序列均进入预期状态；故障期间位姿连续、无 NaN、无崩溃，恢复无需重启。
  - `rule` TR-14.2: 同一源码关闭视觉修正后与 LIO-only 的位姿差满足 1e-6 m / 1e-5 rad；任何仍运行的视觉诊断不得改变该数值路径。
  - `rubric` TR-14.3: 降级策略可预测性；1=失效后仍输出异常修正或状态不明；3=能回退但转换/原因不完整；5=每个状态转换、数据源、权重、超时和输出策略均有明确证据，故障时间线可重放。阈值 >=4。

## Task 15: 实现恢复验证、渐进接管与跳变防护

- **Status**: `completed`
- **Completion Evidence**:
  - TR-15.1: 合成测试覆盖冷却期禁止接管、连续 3 帧训练/留出验证、留出残差恶化拒绝、失败后重新进入完整证据链、 gross dx 拒绝、单帧/短 dt 速率限制、相对 raw LIO 的累计旋转/位置上限。修复了“holdout 失败后下一好帧可能绕过恢复证据”的状态机漏洞并加入回归断言。
  - TR-15.2: 最终只施加一次恢复比例的 `task15_nav_final_a1_r3` 有 209 视觉帧、49 帧应用、4/4 留出证据通过；接受增量位置 P95/max 约 `0.01333/0.01702 m`、旋转 max `0.10001°`，运动差分 max 约 `0.00420 m / 0.13578°`。没有“raw LIO 单帧 <=0.5 m/10° 而 A 输出 >阈值”的新增事件；载体自身正常快速运动造成的原始阈值事件未归因于视觉。此前 `task15_nav_safe_a1_r2` 用于机制诊断，发现 ramp 被重复缩放后已修正，其数值不作为最终参数证据。
  - 恢复采用 `recovery_initial_scale=0.25`、4 帧渐进比例，并继续受单帧/速率/累计上限约束；没有通过放宽 depth/KLT/RMSE/condition/max-age 增大修正。真实序列未覆盖“大错误锚点恢复”和长间歇反复接管，仍需在 NTU/专用故障序列补充；因此本项只判已测机制通过，不宣称所有现场恢复场景已验收。
- **Priority**: high
- **Depends On**: Task 14
- **Description**:
  - 恢复需连续多帧质量证据、锚点留出/一致性检查和全局失配解除；限制每帧及单位时间的平移/旋转修正和权重变化速率。
  - 当累计修正或单帧增量超过导航安全边界时拒绝/衰减并回退，而不是直接跳回历史偏移。
  - 用错误恢复和间歇性视觉故障验证不会反复接管/抖动。
- **Acceptance Criteria Addressed**: AC-11
- **Test Requirements**:
  - `rule` TR-15.1: 已知大偏差/错误锚点恢复被拒绝；合法恢复的权重和修正速率不超过配置上限，状态转换无振荡。
  - `rubric` TR-15.2: 恢复连续性；使用 AC-11 的 1–5 锚点和阈值 >=4。任何新增 >0.5 m 位置或 >10° 旋转单帧跳变均不得通过；同时报告相对 LIO 的累计修正和逐帧增量。

## Task 16: 证明 Colorizer 与定位解耦并进行队列故障注入

- **Status**: `completed`
- **Completion Evidence**:
  - TR-16.1: 真实短窗完成五类受控故障：`task16_color_fault1_lio_r6` 130 次着色失败/异常隔离；`task16_color_fault2_lio_r1` 171 次等位姿超时；`task16_color_fault3_lio_r2` 3 次、每次 2 s 保存线程阻塞；`task16_color_fault4_lio_r4` 75 次确定性彩色云丢弃；`task16_color_fault5_lio_r1` 在仅故障模式生效的队列容量 2 与彩色线程 200 ms 阻塞下发生 8 次真实有界队列溢出。所有有效 run 均 `node_exit=0`，计数见各 `node.log` 的 `[彩色统计]`。`fault5` 宿主彩色云提交 n=131，mean/P95/max `0.00162/0.00220/0.04708 ms`，未见 Colorizer 锁等待；正常队列仍为 512。
  - TR-16.2: 故障 1 r6 与同窗口纯 LIO 复查 `task16_recheck_lio_lio_r2` 的 131/131 位姿逐值相同；故障 5 与同一 LIO 复查 131/131 逐值相同；故障 2/3/4 与彩色对照的 169/151/149 个共有时间戳 max 均为 0。正常彩色对照与 `task14_lio_same_lio_r1` 的 169 个共有位姿也逐值相同（`1e-6 m / 1e-5 rad` 通过）。
  - PCD: 故障 1 r6 的 2,824,012 点未染色 PCD、故障 2 的 3,695,370 点未染色 PCD、故障 3 的 1,969,986 点彩色 PCD、故障 4 的 638,075 点未染色 PCD、故障 5 的 1,620,357 点彩色 PCD 均声明数=读取数、16 字节载荷完整、bad_xyz=0。失败路径用本帧显式 `color_process_failed` 标记保留几何到未染色地图；默认成功路径不变。
  - 无效/受限诊断不纳入通过证据：`task16_color_fault3_lio_r1` 因整数覆盖 double 参数在 bag 前退出，已写 `INVALID_CONFIG.txt`；`task16_color_fault1_lio_r1` 无失败几何 PCD；fault4 r2/r3 未形成有效压力注入；`task16_color_fault1_lio_r5` 虽有完整 PCD，但 LIO 相对对照分叉至 55.80 m / 100.37° 且多次 Trust/LOST，已写 `INVALID_LIO_DIVERGENCE.txt`，不作为逐值一致证据。均保留原目录。
- **Priority**: medium
- **Depends On**: Task 15
- **Description**:
  - 审查 color 队列、pending 匹配、保存线程和退出顺序；对队列饱和、单帧着色超时、保存阻塞和着色线程异常做受控故障注入。
  - 记录定位 worker/宿主回调是否等待、丢帧是否仅发生在彩色侧以及退出是否会无限阻塞。
  - 只在发现确定性耦合缺陷时做最小修复，并保持定位状态不依赖颜色成功。
- **Acceptance Criteria Addressed**: AC-12
- **Test Requirements**:
  - `rule` TR-16.1: 故障注入期间 `/lio/odom` 或 A 定位输出持续，宿主回调无 Colorizer 锁等待；彩色丢弃、超时和失败均有计数。
  - `rule` TR-16.2: 同 Bag color-on 与 color-off 的定位轨迹差 <=1e-6 m / 1e-5 rad；若修复改变该结论，先证明原路径存在真实耦合。

## Task 17: 完整彩色回放与 PCD 合规交付

- **Status**: `completed`
- **Completion Evidence**:
  - TR-17.1: `runs/task17_color_lio_r1/super_livo_visual_a_colored.pcd` 经 `validate_stage_pcd.py`：声明/读取均为 3,006,711 点，`bad_xyz=0`、`black_rgb=0`、`payload_complete=true`，文件 48,107,562 B。未做体素降采样、空间合并、跨帧去重或补洞。
  - TR-17.2: 该短窗节点正常退出，228 次着色调用、227 帧实际着色、1 次等位姿超时、0 未完成、0 排队超时；它是机制验证短窗，不是完整 Retail 全序列或精度结果，不能据此宣称全段覆盖 >=95%。
  - 2026-12-14 补充完整 Retail 0–135 s、1.0x、color-on 回放 `task18_full_color_lio_r1`：节点 `node_exit=0`，1,317 个唯一 LIO 时间戳 / 1,355 个 bag 雷达消息 = 97.20%，最大时间缺口 3.20 s、无 >5 s 缺口（`sequence_coverage.json`）。日志记录一次 3.05 s 雷达输入断档及对应 Guard skip，保留为 degraded input，不删除轨迹。彩色统计 1,314 次调用 / 1,311 帧着色 / 3 次等位姿超时 / 3 次排队超时 / 0 未完成。
  - 完整 PCD：`super_livo_visual_a_colored.pcd` 17,434,268 点、278,948,476 B；`super_livo_visual_a_uncolored.pcd` 10,407,996 点、166,528,124 B。两者声明/读取一致、16 字节 XYZRGB 载荷完整、bad_xyz=0、black_rgb=0。`median_voxel_size=0`、`map_dedup_voxel=0`、`split.rgb_voxel_size=0`，未做体素降采样、空间合并、跨帧去重或补洞。该序列无独立真值，PCD 完整性和覆盖率不代表绝对精度或全段颜色质量 >=95%。
  - 同 run 的 LIO 轨迹与 `baseline_lio_r1` 在 228 个相同时间戳上位置/旋转差均为 0，见 `color_on_vs_off_trajectory.json`；正常彩色路径未改变定位。
- **Priority**: medium
- **Depends On**: Task 16
- **Description**:
  - 在 Bright 或 Retail 完整回放中验证逐点运动补偿、遮挡剔除、深度边缘检查、RGB 质量选择和有界抗椒盐处理保持可用。
  - 保存最终完整彩色 PCD、轨迹、参数、点/颜色计数、失败原因和校验结果；保持 `rgb_voxel_size=0`，不做空间去重/补洞。
  - 输出对应 run 的完整 PCD，不用短窗诊断点集替代；若本轮没有新 LIVO 回放，只能校验既有 PCD 并明确不是新算法结果。
- **Acceptance Criteria Addressed**: AC-12, AC-14
- **Test Requirements**:
  - `rule` TR-17.1: PCD 声明数=可读点数，XYZ 有限，16 字节 XYZRGB 载荷完整；颜色缺失/黑色异常有解释，无未声明的体素合并、去重或补洞。
  - `rule` TR-17.2: 完整回放正常退出且尾段排空或明确记录超时丢弃；odom 覆盖有效 LIO 帧 >=95%、非预期空洞 <=5 s（已有输入缺陷时标 degraded，不伪报通过）。

## Task 18: 验证导航资源预算、延迟和输入吞吐

- **Status**: `in_progress`
- **Completion Evidence**:
  - 已新增真实逐帧证据：`host_frame_timing.csv` 只在 `frame_num_` 变化时记录，排除空轮询；`visual_frame_timing.csv` 记录每个处理视觉帧的前端/深度/重投影/门控/更新/发布/总耗时；`color_submit_timing.csv` 记录 dense-cloud 入队耗时。汇总脚本为 `summarize_host_visual_timing.py`。
  - 同短窗 `task14_lio_same_lio_r1`：宿主有效帧 n=219，mean/P95 `29.17/34.61 ms`；`task14_diag_off_a0diag_r2`（视觉诊断、修正全关）n=219，mean/P95 `31.24/39.13 ms`，视觉 worker n=228 mean/P95 `16.95/25.73 ms`；`task15_nav_safe_a1_r2` n=219 mean/P95 `32.86/42.27 ms`，外观测 P95 `0.079 ms`，视觉 worker n=227 mean/P95 `14.03/21.08 ms`。不同轮次存在系统抖动，不能据此判定 5%/10% 增量预算。
  - 完整 1x color-on `task18_full_color_lio_r1`：宿主 n=1,319 mean/P95 `22.80/31.58 ms`；彩色云提交 n=1,317，mean/P95/max `0.00132/0.00176/0.05335 ms`，共 27,925,537 点，未见 Colorizer 锁等待。RSS 中位 `1.00 GiB`、P95 `1.65 GiB`、max `2.07 GiB`；CPU P95 `83.9%`（one-core=100%）。只有一次 >0.5 s 输入缺口、无 >5 s 缺口；这些不是 3 次同条件 LIO/A0/Anchor/A1 独占 CPU 对照。
  - 尚未完成：每组至少 3 次固定 CPU 集合/速率/落盘策略的有效资源重复、Anchor 容量压力、长跑 RSS 有界性与 RK3588 实机验证；因此 TR-18.1 未满足，TR-18.2 暂不评分/不宣称达标。
- **Priority**: medium
- **Depends On**: Task 17
- **Description**:
  - 在同一机器、相同 CPU 集合/回放速率/落盘策略下比较 LIO、A0、Anchor、A1 和恢复状态的宿主回调、视觉 worker、队列延迟、RSS、CPU 与丢帧。
  - 锚点容量压力下重复测量，检查内存是否随运行时间无界增长。
  - 将 x86 相对轻量化结果与设备实时性分开；若有 RK3588 条件再补实机，否则明确未验证。
- **Acceptance Criteria Addressed**: AC-13
- **Test Requirements**:
  - `rule` TR-18.1: 每组至少 3 次有效资源运行，采样覆盖启动、稳定、退化、恢复和收尾；所有数值可追溯到原始采样，缺测标 unknown。
  - `rubric` TR-18.2: 资源预算；使用 AC-13 的 1–5 锚点和阈值 >=4。目标为宿主平均/P95 增量 <=5%/10%、视觉平均 <=15%、锚点 RSS <=64 MiB；超标时必须给出实际值和例外审批，不得宣称达标。

## Task 19: 汇总五阶段决策、清理实验状态并准备独立 Review

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 10, Task 13, Task 18
- **Description**:
  - 生成 AC-1–AC-14 证据矩阵，区分通过、未采用、blocked 和 evidence-limited；汇总纯 LIO/A0/Anchor/A1/降级/彩色/资源结果。
  - 核对默认配置、参数 diff、修改文件、未运行测试、无效运行、残留进程和输出索引；不提交代码。
  - 若数据仍未恢复，保留 AC-7/AC-9 真值检查为 blocked，不以机制指标冒充最终导航验收。
  - 队列排空后进入独立 Review；所有 actionable finding 转成带回归测试的新任务。
- **Acceptance Criteria Addressed**: AC-4, AC-7, AC-9, AC-14
- **Test Requirements**:
  - `rule` TR-19.1: 每个 AC 都有对应产物或明确 blocked 原因；报告中的每个数字可在原始 CSV/TUM/JSON/日志中定位，未采用分支有停止理由。
  - `rule` TR-19.2: `git diff` 仅限声明范围，无 commit/stage、无他人改动回滚；本轮进程已结束，输出目录和 PCD 完整。
  - `rubric` TR-19.3: 导航结论可信度；1=只报最佳单次/投影误差；3=有重复与真值但边界或默认决策不完整；5=精度、可靠性、资源、降级、彩色和未验证项完整区分，且明确哪些机制值得进入生产。阈值 >=4。
