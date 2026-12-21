# FL2 C 导出、VIO 匹配与 C 深度初始化改进 - 需求规格

## Overview

- **Summary**: 落实上一轮归因后的全部后续项：先重建并确认源码/二进制一致；为 C `future_snapshot` 增加有界重试；修复并验证 FL2 proxy VIO 的图像/LIO 时刻匹配；把经过校验的 LIO 米制深度接入 C 已对齐阶段的新地标初始化；审计 C 跨关键帧地标一致性；最后用 Retail_Street 同窗口单变量实验和回归测试判断各环节是否改善。
- **Purpose**: 把“只在导出时补深度”“图像匹配失败即丢帧”“快照早于 LIO 历史即永久丢弃”等已证实的损耗点变成可测试、可回退的实现，同时避免把 applied、点数或轨迹外观误当成精度提升。
- **Target Users**: FL2 拆分宿主、方案 C 视觉前端、视觉因子适配与回放评估人员。

## Goals

1. 固定本轮源码、依赖、实际二进制、参数和运行边界，避免再次使用与当前源码不一致的旧构建。
2. 对 C 早到快照实施有界、可过期、可去重、可随历史重置清空的重试，并验证不会重复发布同一 seq。
3. 对 FL2 同源图像的 image-cut 匹配建立离线时间差证据，修复已证实的时间域或匹配缺陷；保留严格模式，禁止无依据钳位到最新帧。
4. 让 LIO 深度在 C 单目尺度对齐后参与新关键帧地标初始化，而不是只在因子导出阶段使用；深度失败时回退既有光度三角化，不放宽现有残差门限。
5. 审计 host KF、地标深度、观测数、失败原因和重建之间的关系；若发现有直接证据的一致性缺陷，做最小修复并加回归测试，否则保留量化审计结论，不重写完整 C 后端。
6. 用同 bag、同起点、同速率、同标定和可比 CPU 条件的基线/单变量组验证机制指标、实际覆盖和轨迹健康度，并完成独立审查。

## Non-Goals

- 不做无真值 ATE、跨世界系轨迹排名或绝对精度提升声明；不把 applied、PCD 点数、深度命中率或截图直接等同于精度。
- 不重写 C 的完整 VIO 后端、FL2 VIO 的 19D 状态模型或 proxy 的八叉树平面地图。
- 不通过同时放宽深度、重投影、光度、协方差、新鲜度或 update 安全门限制造因子增长。
- 不修改 A/B 主算法、其并发测试或无关文件；不回滚、暂存、提交其他 agent 的改动。
- 不覆盖既有实验目录和共享 install，不做全局 `pkill`，不清理其他 agent 的进程。
- 不承诺本轮解决 Retail 全序列泛化问题；短窗机制改善不等于全序列或所有数据集有效。

## Background & Context

- 上一轮 35 个运行汇总确认：C 基线 `FC_cyc_base2` 的 68 个快照中 23 个 `future_snapshot`、21 个无可用米制深度、24 个 published；宿主 9 applied、10 rejected、1 stale。成功位移修正中位数约 1.70 mm。
- 深度半径 8 px 将命中/未命中从约 62% 提升到 834/171，但只有 2 applied，26 个 rejected 均为 `insufficient_valid_observations`。这说明“导出时深度可见”没有转化为可用的 C 几何。
- C 当前在 `visual_c_pipeline.cpp` 的新 KF 路径中调用 `searchDepth()`，用参考 KF 光度搜索决定 `rho`；LIO 深度只在 `c_factor_exporter.cpp::onSnapshot()` 中查询。`applyAlignment()` 前的地标是单目任意尺度，不能直接解释为米制。
- `FV_vio_cyc4` 有 `processed=397`、`no_pose=207`、`gap=200`、`out_of_range=0`。同源 FL2 的 `lookup()` 只接受与 `frame.image_time` 相差不超过 5 ms 的状态，否则在前后历史范围内返回 `gap_too_large` 并丢图；该策略是否因 image-cut 字段、丢帧或时基偏差导致，需要先用时间戳证据区分。
- 上一轮实际运行的 `fl2_lio_node`/`fl2_vio_node` 构建于 2026-12-08 01:08–01:09，而 `fl2_lio_node.cpp` 后续在 02:20 后发生变化。当前源码和报告所用二进制不能默认等同。
- `visual_factor_adapters` 的 B 组合测试曾在 `B factor conversion lost point ids/validity` 失败；不得把该失败声称为本轮 C 修改造成，也不得在未协调时改写 B 测试。

## Functional Requirements

- **FR-1 版本与基线可对账**: 在新的独立构建目录重建受影响目标，记录 source hash、编译器/构建类型、二进制 hash、测试退出码和当前并发修改边界。先用当前二进制运行未启用新行为的 Retail 基线；若旧结果与当前源码不同，分别标记，不混用。
- **FR-2 C 快照有界重试**: 将因宿主历史暂时不足而失败的快照进入有界等待队列；后续 LioFrame 到达或定时处理时重试。重试必须有容量、最大等待时间/次数、过期丢弃、seq 去重和历史重置清理；终态与首次结果分别计数，避免重复深度计数和重复发布。提供运行参数、CSV 结果和周期日志。
- **FR-3 VIO 时刻匹配修复**: 从 bag 原图、image-time relay、LioFrame 和现有日志重建 image_time 最近邻/包围区间误差，区分“LIO 未生成该 cut”“字段时基不一致”“图像过旧”“处理延迟”。对已证实的缺陷实施最小修复；若采用插值或邻近 cut 回退，必须限制在有包围状态、间隙和位姿连续性校验的区间，并记录匹配方式与误差，不得跨大空洞或越界钳位。
- **FR-4 C 新地标米制深度通道**: 在 C 已完成 VIO 尺度对齐后，为待初始化点查询同一图像时刻的 LIO 深度；仅接受时间、外参、有限性、范围、深度/遮挡及必要的光度一致性检查通过的样本。深度只用于当前相机坐标下的 `rho`，不得把 C 独立 VIO 世界坐标与 LIO 世界坐标直接混合。失败时保留原 `searchDepth()` 路径并记录原因；对齐前不得启用。
- **FR-5 跨 KF 一致性审计**: 将新点来源（LIO/光度）、深度接受/回退/拒绝、host KF 年龄、观测数、跟踪失败和地图重建关联起来，形成可重算的汇总。若审计定位到具体实现缺陷，修复须限定在该缺陷并有独立回归测试；不借审计之名重写 BA、边缘化或完整跟踪器。
- **FR-6 同窗口验证**: 至少完成 C retry、C LIO-depth、VIO matching 三个单变量候选组及必要的同二进制基线；每组只启用一个主要变化，其他参数、bag 起点/窗口/速率、标定和 CPU 资源尽量一致。若某路径在短窗无法产生足够样本，保留 blocked/evidence-limited，不用零样本推断有效。
- **FR-7 回退与交付**: 每项新行为都有明确参数或代码路径可恢复旧行为，并写入 manifest。更新 D README 的实际用法、结果和限制；汇总 JSON/CSV 能由保存的脚本重算。不新建与交付无关的文档。

## Non-Functional Requirements

- **NFR-1 隔离**: 新 build/install、run root、ROS domain 和输出目录均唯一；启动前检查 domain、CPU、磁盘和现存进程。只终止本任务启动的进程组，绝不使用全局 `pkill`。
- **NFR-2 最小改动**: 优先修改 `c_factor_exporter`、`fl2_vio_node`/其时基工具、C pipeline 的窄接口及对应测试；不改无关 A/B 文件。公共消息 schema 若非必要不变更。
- **NFR-3 线程与生命周期安全**: 重试队列、深度提供器和 LIO 历史可能跨线程访问；锁内不执行点云解码或长时间搜索，回调不得无限阻塞。节点 flush/析构时不得访问已释放资源。
- **NFR-4 统计诚实**: 首次/重试、命中/回退、缺失值和 null 语义明确；小样本给出数量，不把缺失当 0，不把不同实际覆盖区间直接当同窗口结果。
- **NFR-5 资源可行**: 使用 CPU 0–7 中经检查空闲的集合，限制并行编译；不影响其他 agent 在 8–13 或其他域上的任务。长时间实验后台运行且不得重复启动同一命令。
- **NFR-6 可验证**: 核心时序、去重、过期、重置、深度坐标/尺度、回退和匹配边界均有不依赖 ROS bag 的单元测试；端到端结果只作为机制验证。

## Constraints

- ROS 2 Humble、C++20、Eigen/OpenCV/Ceres；C 可被 `c_factor_exporter` 直接编译，也可能被独立 C workspace 使用，新增接口不得引入对 D/ROS 消息的循环依赖。
- Retail bag 从 0 s 起播以满足 C 初始化；沿用上一轮正确的 `T_il`、相机 K/D、scale=0.5 和 `img_time_offset=0.1`，除非新证据证明 offset 本身错误。
- 当前工作树有并发修改；编辑每个目标前重新读取并记录 diff。若同一文件出现他人新改动，先协调或采用补丁级隔离，不覆盖其修改。
- FL2 LIO SIGINT 后段错误是已知问题，必须与实验处理失败分开记录。
- 无真值；轨迹速度/跳变和覆盖只用于健康检查，不能用于 ATE 或精度排名。

## Assumptions

- Retail bag、标定、上一轮 frozen launch/参数和分析脚本仍可读取；新实验可复用其 runner，但会复制到新输出根目录，避免运行期间编辑旧脚本。
- 当前 LioFrame 中的 image/pose 时间、世界点、逐帧 `T_il` 和协方差足以支持诊断；若关键字段缺失，先补只读诊断而不是猜测。
- C 的 `kVio` 阶段已完成尺度对齐，此时米制深度与 C 的米制逆深度语义一致；若某条路径未对齐，则禁用 LIO 深度。
- 短窗回放可能受调度和 DDS 影响；只有 CycloneDDS、固定速率且无明显 IMU 回退/资源阻塞的运行才进入机制对比。

## Acceptance Criteria

### AC-1: 版本、构建和回归基线可审计

- **Type**: `rule`
- **Given**: 当前并发工作树和独立构建目录。
- **When**: 重建 `fast_livo_split`、`visual_factor_adapters` 及受影响的 C 测试目标并运行 CTest。
- **Then**: manifest/version evidence 记录实际 source 与 binary hash、构建类型、依赖、测试退出码；C 新增测试通过，已知无关 B 失败单独列出且不被掩盖。
- **Pass Condition**: 本轮使用的二进制可由记录的源码识别；相关目标构建成功，新增/受影响测试退出码为 0，或因明确的并发 B 阻塞不能全套通过但 C/D 相关测试有独立通过证据。
- **Evidence**: build log、sha256、CTest log、manifest、git diff/status。

### AC-2: future_snapshot 重试正确且不重复

- **Type**: `rule`
- **Given**: 早于 LIO 历史、随后历史追上、永久过期、重复 seq、历史重置和节点 flush 六类场景。
- **When**: 运行重试队列单元测试及至少一个 Retail C 候选组。
- **Then**: 可重试快照在历史追上后最多发布一次；过期/重置/重复均有明确终态；队列容量、等待时限和线程安全行为可验证。
- **Pass Condition**: 单元测试覆盖并通过上述六类场景；端到端 trace 能区分 first-future、retry-published、retry-expired、duplicate/reset，且同一 seq 没有重复 published。
- **Evidence**: CTest、重试队列测试日志、export trace、周期计数。

### AC-3: VIO 图像/LIO 时间匹配有根因证据且安全改善

- **Type**: `rule`
- **Given**: VIO `gap/no_pose` 图像及对应 LioFrame、原图和 relay 时间戳。
- **When**: 离线计算每张图的最近 image-cut、包围区间、前后间隙和实际处理结果，再运行修复后的候选组。
- **Then**: 明确主要失败类别及数量；修复只作用于已证实的时间域/匹配缺陷，任何插值或回退均有最大间隙和连续性边界。
- **Pass Condition**: 合成测试覆盖精确匹配、可插值小间隙、大空洞、越界、乱序和重复；候选组在不增加 host 轨迹跳变/异常速度的前提下提高 processed 或降低误丢帧，若未改善则给出证据化负结果，不得仅放宽 `max_gap`。
- **Evidence**: 时间差 CSV/JSON、匹配单元测试、VIO counters、pre/post/vio TUM。

### AC-4: C 深度通道保持尺度与坐标正确

- **Type**: `rule`
- **Given**: C 未对齐/已对齐、有效 LIO 深度、缺失深度、过期位姿、错误外参、非有限值和光度不一致样本。
- **When**: 运行深度提供器与初始化回归测试，并执行至少一个 Retail C-depth 候选组。
- **Then**: 未对齐时绝不查询/注入米制 rho；有效深度按当前相机光轴 z 转为 `1/z`，不混用世界系；失败安全回退原路径且不降低既有检查。
- **Pass Condition**: 合成测试验证尺度门控、坐标/外参、范围/时效、缺失回退和拒绝计数；端到端日志能区分 LIO 接受、LIO 校验拒绝、光度回退及其新建 KF/地标结果。
- **实施澄清（2026-12-08）**: `Pinhole::unprojectNormalized()` 返回单位射线，且后端使用 `p_c=bearing/rho`。因此光轴深度 z 的一般换算为 `rho=bearing.z/z`；`1/z` 仅在主点/`bearing.z=1` 时成立。此澄清修正坐标公式但不改变“米制、同相机、同像素、原光度门限”的验收意图，非主点回归测试必须覆盖。
- **Evidence**: C/C++ 测试、深度诊断 CSV、C 日志、export/host trace。

### AC-5: 跨 KF 一致性审计能解释后续瓶颈

- **Type**: `rubric`
- **Dimension**: 地标 host、深度来源、观测寿命与跟踪/重建失败的归因深度。
- **Scale**: 1–5；1=只列 fail 总数并猜测；3=有按原因/ KF 的汇总但未关联深度来源或 host 年龄；5=能按 host 年龄、rho/深度来源、obs 数、reproj/photometric/projection 失败及重建前后分层，指出具体一致性缺陷是否修复，并给出未解决项。
- **Pass Threshold**: >= 4。
- **Evidence**: 可重算审计表、代表性地标/ KF 证据、必要的最小修复回归测试。

### AC-6: 单变量复验、健康守门和交付完整

- **Type**: `rule`
- **Given**: 同窗口基线与各候选组。
- **When**: 比较首次/重试损耗、VIO processed/gap、C 有效跟踪/新地标/KF、published→accepted、残差/used、轨迹覆盖与速度/跳变。
- **Then**: 每组配置差异可机器核对，样本量和实际覆盖明确；没有因新增路径导致的发散、覆盖大幅下降或重复因子；所有结果可追溯到原始日志。
- **Pass Condition**: 至少完成 retry、depth、VIO matching 三组有效候选运行；无法完成的组有具体阻塞和未运行原因。README/汇总记录正结果、负结果、回退方法和剩余优先级，独立 Review 无遗留 actionable finding。
- **Evidence**: comparison JSON/CSV、manifest、TUM 健康指标、测试日志、README、review.md。

## Open Questions

- VIO 的 200 个 gap 中，有多少是 LIO 根本未生成对应 image cut、多少是 `image_time` 字段/offset 不一致、多少是代理处理延迟？由 FR-3 的离线对账回答，不预设必须插值。
- LIO 深度在 Retail 街景远处、遮挡边缘和动态区域的有效率与光度一致率是多少？若校验后接受率极低，应停止扩大深度通道，而不是放宽门限。
- 跨 KF 一致性缺陷是否能在不大改后端的前提下修复？若不能，本轮交付审计和精确到数据结构/调用链的后续方案，不实施高风险重写。
