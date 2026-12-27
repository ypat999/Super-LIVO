# FL2 拆分版与原版严格处理等价 - 需求规格

## Overview
- **Summary**: 将“ATE 接近即可”的对照标准改为逐输入、逐同步包、逐状态更新和逐输出等价。以同一份 FL2 源码与匹配构建为参考，使独立 LIO/VIO 进程在允许慢放、等待和完整上下文传输的条件下，复现原生 LIVO 的处理序列与数值结果。
- **Purpose**: 为后续 D 及 A/B/C 单变量实验提供可信基线。当前异步查历史位姿、代理点云地图和 VIO 状态不回写，会把调度差异、信息缺失和算法差异混在一起。
- **Target Users**: 进行 FAST-LIVO2 拆分、Super-LIO/A/B/C 组合及对照实验的研发人员。

## Goals
- 固定唯一的“原版”源码、参数、标定、QoS 与编译基线。
- 纯 LIO 对照使用相同的 LIVO 图像切包路径和 `split.vio_update_en=false`，逐包核对输入、Guard、IMU 传播、LIO 更新、状态和输出。
- 完整 LIVO 对照在原版 `handleVIO()` 的同一时序位置执行同一 VIO 更新；VIO 后的状态、协方差、TD/exposure 及后续 LIO 输入与原版一致。
- 允许通过低速回放、逐包门闸、同步 barrier/ack、增加传输数据和延长超时消除实时性影响；不得丢帧、跳帧、插值代替或重排输入。
- 提供机器可读的 parity 报告，明确每个不一致首次出现的位置，而不是只比较轨迹 ATE。

## Non-Goals
- 不在本任务中调整 LIO/VIO/Guard、时间偏移、曝光、外参、噪声或 A/B/C 算法参数来“追上”原版轨迹。
- 不以官方参考轨迹或 ATE 作为拆分等价判据；它们只用于后续精度评估。
- 不要求本轮实现零拷贝、低延迟、实时运行或优化网络带宽。
- 不把 Super-LIO、A/B/C 外部后端纳入 FL2 原生状态等价承诺；它们仍使用显式标记的适配/降级路径。
- 不提交、暂存、回滚或覆盖其他 Agent 的改动，不清理他人进程、共享内存或输出。

## Background & Context
- 用户明确要求拆分版与原版处理逻辑完全相同；性能不足可以慢放。
- 当前主循环为 `run()` → `spin_some()` → `sync_packages()` → `handleFirstFrame()` → `processImu()` → Guard 判定 → `stateEstimationAndMapping()`。LIO/VIO 标志依次决定 `handleLIO()` 或 `handleVIO()`。
- 原版 `handleVIO()` 直接使用同一 mapper 的 `_state`、`state_propagat`、`_pv_list`、`voxelmap_manager->voxel_map_`、图像、`img_time_offset`、`latest_ekf_state/time` 和视觉地图。`VIOManager::processFrame()` 会更新状态与 19×19 协方差、视觉特征点、观测、参考 patch 和地图，并通过 `td_step_pending` 影响后续图像同步。
- 当前 D LIO 设置 `vio_update_en=false`，通过图像时间戳 relay 维持切包；当前 D VIO 是独立节点，按图像时间查找/插值历史 LIO 位姿，重建代理点云，维护自己的 VIO 状态与地图。其 VIO 修正不回写 LIO，因而不是原版同一次状态更新。
- 当前 `LioFrame` schema=4 含状态、点和可选协方差，但不含完整 `_pv_list`、体素八叉树/平面上下文、VIO 视觉地图及所有调度簿记，无法仅凭该消息复现原版 `handleVIO()`。
- 当前 D 构建缓存 `FAST_LIVO_HAS_IMAGE_STATE_HOOK` 为空；其 `fast_livo_DIR` 指向 `solution_d_fastlivo2/ws/install/fast_livo`，该安装头文件没有 `image_state_hook`。native_ws 头文件与当前 third_party 均有此成员。必须先修正基线混用，不能把该构建的行为当成当前源码行为。
- 既有 Retail 结果中 D LIO 008 为 725 行、native LIO 004 为 901 行；共同官方时间戳上误差中位数接近，但覆盖和少数大误差不同。该现象尚未完成逐包归因，不能据此宣称等价。
- 既有 D/VIO 的 pre/post TUM 相同，说明该次运行中独立 VIO 没有改变 LIO 输出；这正是缺少完整回写的表现，而不是 parity 证据。

## Functional Requirements
- **FR-1 基线冻结**: 每次 parity 运行记录 FL2 Git HEAD、工作树差异、实际头文件/库/ELF SHA-256、编译选项、依赖版本、参数、标定、QoS、bag 与 ROS 环境。原版和拆分版必须链接同一份冻结 FL2 核心实现；适配层只能增加边界和观测，不得复制或改写数值算法。
- **FR-2 确定性输入**: 提供 parity 专用回放/投递控制，保证原始 LiDAR、IMU、图像消息的内容和顺序一致。消息内容比较使用原始时间戳、frame_id、数据字节/等价哈希；任何队列溢出、重复、回退、丢弃均使本次 parity 失败。
- **FR-3 同一同步与 Guard**: 拆分 LIO 必须执行原版 `img_cbk`/`imageTimeCbk` 的同一套首帧、重复/回退/间隔过滤和入队逻辑，并产生与原版一致的 LIO/VIO 包序列。Guard 的窗口、计数、连续跳过和安全阀在同一包序号上一致。
- **FR-4 同一 IMU 与 LIO 更新**: 每个同步包的 IMU 区间、传播初末态、`state_propagat`、去畸变点、LIO 迭代输入/输出、协方差、`_pv_list` 和体素地图更新必须一致。允许记录诊断快照，但诊断代码不得改变随机数、浮点运算顺序或并行调度结果。
- **FR-5 同步 VIO 调用点**: 在原版 `handleVIO()` 调用 `processFrame()` 的位置建立锁步边界。LIO 未收到与当前 VIO 包一一对应的 VIO 完成结果前，不得推进下一个同步包；VIO 不得使用异步最新帧、历史插值或另一帧图像代替。
- **FR-6 完整 VIO 输入等价**: VIO 执行前必须具备与原版相同的图像及预处理结果、`_state`/`state_propagat`、`_pv_list`、体素平面查询上下文、相机/外参/曝光/TD 配置和视觉地图历史。若采用按需查询而非全量地图，必须证明所查节点、路径和返回字段与原生指针遍历完全一致。
- **FR-7 完整 VIO 结果回写**: VIO 完成后，LIO 必须恢复原版 `processFrame()` 返回后的全部可变状态，至少包括 19 维状态及协方差、`td_step_pending`/图像时间偏移、`latest_ekf_state/time/state_update_flg`，以及后续 LIO/着色/同步会读取的视觉和发布上下文。回写后继续执行原版 TD、latest-EKF、odom 和日志顺序。
- **FR-8 输出与记录同源**: 对每个 LIO、VIO、图像时刻和发布时刻记录统一 sequence、包类型、源/有效时间戳、状态摘要和输出。pre/post/vio TUM 必须保留原生坐标系、origin、stamp 与语义；不得通过离线最近邻匹配补齐缺失输出。
- **FR-9 失配定位与显式降级**: 首个失配发生时保存 sequence、阶段、字段、两侧值/哈希、队列计数和地图摘要，并停止或标记本次运行失败。任何超时、缺图、缺地图、反序列化失败、版本不兼容或回写缺失必须显式报告 `PARITY_BLOCKED`/`PARITY_FAILED`，禁止退化为代理模式后仍声称等价。
- **FR-10 实验入口隔离**: parity 模式与现有吞吐/异步模式显式区分，默认不改变现有 A/B/C 行为。所有产物写入 `/home/ywj/slam_data/output/d_unified_abc_20261208/parity/` 下的新 run 目录；源码和脚本只做本规格批准的最小修改。

## Non-Functional Requirements
- **NFR-1 可复现**: 同一冻结输入和二进制可重复执行；回放速率、门闸超时、domain、进程组、输出目录和清理行为均写入 manifest。
- **NFR-2 有界且可诊断**: 锁步队列不丢弃数据；允许等待和增大内存/传输开销，但必须有 heartbeat、超时和资源用量记录。不得无限等待而不产生可诊断状态。
- **NFR-3 ABI/数值一致性**: 原版与拆分核心使用相同 Eigen 分配选项、优化级别、OpenMP 定义和依赖。跨进程序列化采用无损 double/float/int 表示，不经过文本十进制截断、float 降精或协方差重建。
- **NFR-4 最小侵入**: 原生算法函数默认路径保持不变；新增序列化、锁步和摘要代码位于明确适配边界。共享源码修改逐文件、逐 hunk 记录，不格式化整文件。
- **NFR-5 安全运行**: 每次回放重新核验 ROS domain；只停止本任务记录的 PID/PGID；复杂 WSL 操作使用持久脚本；禁止全局 `pkill`、清理 `/dev/shm` 或删除他人输出。
- **NFR-6 证据独立复核**: 实现者自测后，由未参与实现的只读审查核对调用链、差异清单和原始证据；不能仅凭最终轨迹或单次 exit 0 判定通过。

## Constraints
- **Technical**: ROS 2 Humble、Eigen 19 维 `StatesGroup`、PCL、OpenCV、Sophus、vikit、Livox CustomMsg；WSL Ubuntu 22.04，内存约 23 GiB。大点云、体素八叉树和视觉特征金字塔可能使完整快照很大，因此必须允许低速和短窗验证。
- **Architecture**: 保持两个独立 OS 进程是默认方案；不得以直接启动原生单体并把其轨迹重命名为“拆分版”满足验收。若评审改为同进程对象级拆分，仍必须证明 LIO/VIO 对象、调用边界和回写顺序与原版一致。
- **Git**: 主仓与 FL2 工作树均有其他未提交修改；`third_party/FAST-LIVO2-ROS2` 在主仓状态中显示为未跟踪目录。编辑前必须重新读取并记录目标文件哈希，不回滚他人改动。
- **实验产物**: 不写仓库 `output/`；保留失败和 DEGRADED run，不覆盖旧结果。官方 FL2 轨迹仅用于相对精度参考。
- **审批**: 本规格与任务计划经用户确认后才进入实现；若改变“独立进程”或数值容差，需重新确认。

## Assumptions
- “完全相同”解释为同一确定性输入和编译环境下的处理序列、状态及输出一致；不承诺不同线程调度、不同优化选项或跨机器浮点结果逐位一致。
- 原版参考是当前 `third_party/FAST-LIVO2-ROS2` 源码及其冻结构建，而不是旧的 `/home/ywj/fastlivo2_ws` 或旧 D install；若当前工作树含未提交改动，这些改动也必须显式计入基线。
- 原始 bag 的消息可按录制顺序逐条读取；如播放器无法提供可靠的全输入握手，则增加受控输入桥或确定性 bag 投递器，而不是牺牲完整性。
- Retail_Street 可用于完整验证；先用短窗定位首个分歧，再运行全量。短窗必须包含初始化、首个 VIO、多个 LIO/VIO 交替和至少一次 Guard 跳过。

## Acceptance Criteria

### AC-1: 基线和配置契约唯一
- **Type**: `rule`
- **Given**: 原版、D LIO 和 D VIO 的实际启动产物
- **When**: 检查 manifest、链接依赖、参数与标定
- **Then**: 三者使用同一冻结 FL2 核心版本和一致数值编译选项；所有影响同步/更新的参数、QoS、外参和图像预处理均来自同一契约，旧 install 混用已消除
- **Pass Condition**: 源码 diff、头/库/ELF 哈希、编译命令和有效参数可追溯；不存在未声明的配置差异或 `SOURCE_BINARY_MISMATCH`
- **Evidence**: `baseline.json`、`config.resolved.yaml`、依赖链接清单、编译日志和哈希表

### AC-2: 输入与同步包序列一致
- **Type**: `rule`
- **Given**: 同一 bag、同一初始状态和 parity 门闸
- **When**: 原版与拆分版分别处理相同输入
- **Then**: 每条原始消息及每个 sync 结果按同一 sequence 对账，LIO/VIO/WAIT/丢弃原因、图像时刻、扫描区间和 IMU 区间一致
- **Pass Condition**: 验证窗口内输入哈希序列和 sync 包序列无缺失、无重排、无额外包；若原版主动丢弃重复/回退图像，两侧必须在同一序号以同一原因丢弃
- **Evidence**: 输入清单、`sync_trace.jsonl`、逐包比较报告

### AC-3: 纯 LIO 数值严格等价
- **Type**: `rule`
- **Given**: `vio_update_en=false` 的原生 LIO 与拆分 LIO，使用相同 LIVO 图像切包路径
- **When**: 逐包执行至通过初始化并覆盖 Guard 行为的验证窗口
- **Then**: Guard 判定、IMU 传播、去畸变、LIO 迭代、状态、19×19 协方差、`_pv_list` 摘要、体素地图摘要及 odom 输出一致
- **Pass Condition**: sequence/时间戳集合完全一致；双精度字段最大绝对差不超过 `1e-10`（位置/速度/重力）、`1e-12`（旋转/姿态量）、协方差 `1e-9`，点/平面字段按其精度使用对应容差；地图结构和更新计数一致。若要求逐位模式，则额外报告 bit-identical 比例，但不以轨迹 ATE 代替本项
- **Evidence**: `lio_state_diff.csv`、协方差/点方差/地图摘要、odom 原始消息哈希或字段差异

### AC-4: VIO 输入与调用时序一致
- **Type**: `rule`
- **Given**: 同一 LIO 后状态和第 n 个 VIO 包
- **When**: 原版与拆分版进入各自 `VIOManager::processFrame()`
- **Then**: 图像内容、图像时间、`_pv_list`、体素平面查询结果、状态/协方差和视觉地图历史的摘要一致，调用均发生在对应 LIO 更新之后且下一个 LIO 包之前
- **Pass Condition**: 每个 VIO sequence 的输入对账通过，无历史位姿插值、代理点云替代、跳图或异步乱序；地图查询路径和返回数据一致
- **Evidence**: `vio_input_diff.jsonl`、图像哈希、平面/点方差/视觉地图摘要、锁步时间线

### AC-5: VIO 更新和回写严格等价
- **Type**: `rule`
- **Given**: AC-4 通过的 VIO 包
- **When**: `processFrame()` 返回并完成原版 TD/latest-EKF 后处理
- **Then**: VIO 后状态、协方差、视觉地图变更、`td_step_pending`、曝光、`latest_ekf_*` 和输出与原版一致，且这些差异不会带入下一 LIO/VIO 包
- **Pass Condition**: 每个字段满足 AC-3 的同维容差；视觉点/观测/patch 的新增、更新、删除计数及确定性摘要一致；下一 LIO 包的 IMU 起点、状态先验和地图输入继续一致。任一时刻出现未回写的必需状态即失败
- **Evidence**: `vio_state_diff.csv`、视觉地图变更日志、回写确认、后续包链式比较

### AC-6: 全量 Retail 输出与覆盖一致
- **Type**: `rule`
- **Given**: 短窗 parity 已通过的同一二进制和配置
- **When**: 以足够慢速率或逐包门闸完整回放 Retail_Street
- **Then**: 所有应处理的 LIO/VIO 包和轨迹输出均一一对应，无因 CPU/队列导致的丢帧或 coverage 差异；进程正常完成，退出/段错误按原生已知问题单独记录
- **Pass Condition**: 全量 sequence、时间戳、行数、gap、状态和地图摘要满足 AC-2 至 AC-5；允许因长序列资源限制分段执行，但分段边界必须保留完整进程状态且经等价验证，不能重置或插值
- **Evidence**: 全量 manifest、逐包报告、TUM 比较、资源/heartbeat 日志、有效性与退出记录

### AC-7: 失配可定位且不被指标掩盖
- **Type**: `rule`
- **Given**: 人为引入一个可观测差异，例如丢失一条图像时间消息、改变一个协方差字节或延迟 VIO ack
- **When**: 运行 parity 检查
- **Then**: 系统在首个受影响 sequence 报告失败或明确阻塞，不会继续输出“等价”结论
- **Pass Condition**: 三类故障注入均有对应负例；报告能指出输入、sync、LIO、VIO 输入、VIO 更新、回写或输出中的具体阶段
- **Evidence**: 故障注入报告及保存的最小复现 run

### AC-8: 对照用途与改动隔离
- **Type**: `rubric`
- **Dimension**: 对照实验可信度与改动边界
- **Scale**: 1–5
- **Anchors**: 1 = 仍以 ATE/异步轨迹近似宣称等价，且改动混入算法调参；3 = 有逐包日志但回写范围或文件所有权仍不完整；5 = 原版/LIO/VIO 共用冻结实现，差异可在首个字段定位，parity 与异步模式隔离，文件/hunk 和输出均可审计
- **Pass Threshold**: >= 4
- **Evidence**: 最终差异清单、独立审查、复现说明、parity 报告和后续 A/B/C 使用限制

## Open Questions
- [ ] 是否确认“两个独立 OS 进程”为硬约束？默认保留；若允许同进程 LIO/VIO 对象锁步，可显著减少完整视觉/体素上下文的传输与序列化风险。
- [ ] 数值验收采用 AC-3 的近零容差，还是要求同二进制、同输入下逐位一致？默认先要求近零容差并报告 bit-level 差异，再根据并行归约和 Eigen 行为决定是否启用逐位模式。
- [ ] 全量 Retail 是否允许分段执行？默认优先一次慢放；若内存/时长不可行，需先批准带完整状态检查点的分段方案。
