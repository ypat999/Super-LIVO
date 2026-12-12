# FAST-LIVO2 LIO/VIO 拆分与 Super-LIVO 方案拼接 - 需求规格

## Overview
- **Summary**: 将私有 fork 中的 FAST-LIVO2 保留为可运行基线，并在 `solution_d_fastlivo2` 内构建可选择的 LIO/VIO 拆分版本；先统一数据与因子接口，再适配 Super-LIO 及方案 A/B/C，支持同 bag、同标定、可诊断的对比实验。
- **Purpose**: 允许替换 LIO 或视觉前端，比较“FL2 LIO + FL2 VIO”“Super-LIO + FL2 VIO”“Super-LIO + A/B/C”等组合，同时明确数据级拼接与真正紧耦合的差别，避免把 odom 话题回环误称为原算法等价拆分。
- **Target Users**: 本仓库从事 LIVO、点云着色和对比实验的研发人员。

## Goals
- 原有 `fastlivo_mapping` 单体入口、参数和输出保留为数值/稳定性基线。
- D 的本机配置、启动、构建与时钟标定入口归入 fork 原生 `config/`、`launch/`、`scripts/`、`patches/`；原 `solution_d_fastlivo2` 保留为拆分版本、组合 launch 和实验适配入口。
- 定义带版本的统一 LIO 帧、位姿、点云、可选平面/点方差、退化信息和视觉因子接口。
- 支持同进程低延迟通道与 ROS 2 话题通道；时间戳、坐标系、外参和状态语义显式记录。
- Super-LIO 与 A/B/C 可通过明确适配器接入；无有效视觉因子时不改变 LIO 主链路。
- 提供编译、单元/回归测试、短 bag 冒烟和组合实验记录，区分“接口已连通”和“算法精度有收益”。

## Non-Goals
- 不在第一阶段重写 FL2 的体素地图、视觉前端或 ESKF，不承诺外部 LIO 与 FL2 VIO 的逐位数值等价。
- 不把 C 的独立 VIO 轨迹经全局 Sim3 对齐后当作在线绝对位姿注入；不默认启用未经精度验证的视觉修正。
- 不在本任务中调参追求 A/B/C 指标改善，不修改颜色融合、回环检测或评测算法。
- 不提交其他工作树中 A/B/C/Super-LIO 的既有未提交改动，不创建提交，不推送 fork。
- 不要求本轮完成长序列精度、实时性或多跑统计结论；这些属于后续实验。

## Background & Context
- `solution_d_fastlivo2` 当前只有外围部署文件，算法位于 `third_party/FAST-LIVO2-ROS2`。该 fork 相对 U-AMC ROS 2 分支已有 8 个定制提交，不是未修改的官方版本。
- 用户选择：分阶段实现“数据接口 + 因子接口”；配置合并进 fork 原生目录；在 D 目录重新构建拆分版本；首轮覆盖 FL2 拆分及 Super-LIO、A/B/C 适配。
- FL2 当前 `LIVMapper` 同时负责传感器同步、IMU 传播、LIO 体素更新、VIO 光度更新和输出。`VIOManager::processFrame` 不只接收 odom，还消费 `pointWithVar`、`voxel_map_` 中的平面中心/法向/方差，以及共享 `StatesGroup` 的速度、bias、重力、曝光和 19 维协方差。
- Super-LIO 提供 `onLioOutput`、`onDenseCloud`、`degeneracySnapshot`、`ExternalObserve`、`UpdateObserveFull`，B 另有迭代内 6 维位姿因子钩子；其主状态为 18 维 `R,p,v,bg,ba,g`，与 FL2 的 19 维状态不能直接互换。
- A/B 的视觉流水线已经可接收位姿、世界点云、body 点云和退化快照。A 输出位姿增量/绝对修正，B 输出带固定三维地标和像素观测的快照，C 已有独立 VIO、重投影因子及 Super-LIO 桥。
- 当前工作树存在其他实验的未提交修改。本任务必须按文件精确隔离；复用现有接口，不覆盖、不格式化、不回滚这些修改。

## Functional Requirements
- **FR-1 配置归位与旧引用更新**: 本机相机/主参数、launch、构建和时钟标定脚本在 fork 原生目录有唯一来源；D 中保留拆分版构建与组合入口。现有 `tools/run_fl2_banner4.sh` 等引用同步更新，不依赖已移动的旧路径。
- **FR-2 可选择的运行拓扑**: 至少提供 `standalone`（原 FL2 单体）、`split`（LIO 与 VIO 可独立运行）和 `external-lio`（Super-LIO 或其他 LIO 替代 FL2 LIO）配置。默认仍为原单体或等价的内存内串联，不改变原启动方式的基本行为。
- **FR-3 统一 LIO 数据面**: 定义带 header/stamp、序列号、帧类型和来源的 LIO 帧快照，至少包含：T_wi 与 T_wl、图像/扫描有效时刻、去畸变 LiDAR body 点、可选世界点、速度、bias、重力、状态协方差及退化质量。平面、pointWithVar 和体素地图作为可选扩展，不得伪装成外部 LIO 已提供。
- **FR-4 统一视觉因子面**: 定义图像时刻、T_wb/T_bc、相机 K/D、像素观测、固定世界点或 host 观测、残差/Jacobian 或可重线性化观测、质量、新鲜度和坐标系。区分：6 维位姿因子、m 维重投影因子、FL2 专有 19 维光度更新。
- **FR-5 时间与坐标约定**: 明确 `T_AB` 将 B 坐标点变换到 A；`T_wc=T_wi*T_ic=T_wl*T_lc`，`T_wl=T_wi*T_il`。所有消息记录有效时间域及 `img_time_offset`、`lidar_time_offset`；插值不得跨越可配置的最大时间间隔，禁止隐式外推。
- **FR-6 FL2 内部适配**: 将 `LIVMapper` 的 LIO 输出和 VIO 输入收口到明确接口；FL2↔FL2 同进程路径可传递完整状态、点方差和地图只读视图，ROS 2 路径先实现可序列化子集。视觉更新回写必须保持原有顺序：LIO 更新后、地图/着色输出前，并保留 `state_propagat` 与协方差语义。
- **FR-7 Super-LIO 适配**: 复用现有钩子，将 Super-LIO 的位姿、body/world 点云和退化信息转换为统一 LIO 帧；将通用 6 维/m 维因子转换为其 ESKF 接口。外部地图缺失时，FL2 VIO 只能使用明确标记的点云代理或自身视觉地图，并报告降级，不得静默声称等价。
- **FR-8 A/B/C 适配**: A/B 复用各自 pipeline 的输入与修正/因子输出；C 同时保留独立 VIO 和已有 Super-LIO 因子桥。适配器不得要求 A/B/C 链接 FL2 核心，也不得让 visual_c 反向依赖 Super-LIO 或 FL2。
- **FR-9 故障隔离与可观测性**: 输入过期、乱序、坐标不一致、相机参数缺失、因子数量不足、地图能力缺失或队列溢出均有计数和日志。VIO 不可用时 LIO 继续输出；视觉因子被拒绝时不修改宿主状态。
- **FR-10 对比实验入口**: 提供固定配置选择、输出目录、话题/域隔离、时钟偏移、同 bag 回放和轨迹/因子统计。每份结果记录 LIO/VIO/视觉来源、接口类型（intra/ros）、地图能力、代码版本和参数文件哈希。

## Non-Functional Requirements
- **NFR-1 最小侵入与可回退**: 原 FL2 算法路径默认保留；新增接口不得在无订阅者/无因子时改变数值更新。迁移不得无差别重写或格式化既有源码。
- **NFR-2 有界与实时性**: 跨线程快照采用有界最新帧/队列，禁止无界缓存和阻塞 LIO；大点云避免不必要复制，进程内通道优先共享 const 快照。
- **NFR-3 类型与 ABI 边界**: 不把 Eigen 内部类型直接放入 ROS 消息；C++ 进程内接口明确所有权、线程和状态约定。Super-LIO 适配沿用 C++20，FL2 核心保持 C++17，避免强行合并 ABI。
- **NFR-4 可测试性**: 坐标变换、时间配对、消息转换、因子门控和回退可在无传感器条件下测试；真实 bag 冒烟只证明链路运行，不替代数值正确性测试。
- **NFR-5 改动隔离与许可**: 只修改本任务相关文件；不吸收 GPL 第三方实现，不提交 `.deps/`、`ws/build/`、`ws/install/`、日志、PCD 或 bag。

## Constraints
- **Technical**: ROS 2 Humble、Eigen、PCL、OpenCV、Sophus、vikit、Livox CustomMsg；Super-LIO C++20 与 FL2 C++17 的兼容边界；当前环境可使用 WSL Ubuntu 22.04、ROS Humble 和 14 核/22 GiB 内存，但真机路径 `/home/ztl/...` 与当前 `/home/ywj/...` 不同，脚本不得写死单一用户路径。
- **Architecture**: 仅 odom+cloud 的外部 LIO 无法提供 FL2 全部平面/方差；跨后端因子状态维数和误差扰动定义不同，必须显式转换或拒绝。
- **Dependencies**: A/B/C 和 Super-LIO 已有未提交接口可能继续变化；适配层优先使用已存在公共接口。若必须修改这些子模块/方案包，独立列出最小差异，不将既有改动计入本任务。
- **资源**: 编译使用受限并行，避免与其他跑批/编译同时占用内存；不使用全局 `pkill`，只管理本任务启动的进程。
- **Git**: `third_party/FAST-LIVO2-ROS2` 当前 HEAD 为 `c9ecb19`，是用户私有 fork；主仓库将其显示为未跟踪子模块状态，提交/指针处理需单独核实。

## Assumptions
- “拆分”首先指可选择的数据/因子边界和可替换适配器，不要求第一版把所有共享状态都通过 DDS 传输。
- 第一版 ROS 2 数据面以标准 `nav_msgs/Odometry`、`sensor_msgs/PointCloud2` 和必要的自定义消息承载；是否新增接口包由实施时根据字段和依赖决定。
- Super-LIO 的 `/lio/odom` 按现有实现为 LiDAR 系位姿 T_wl；其内部 `NavState`/ESKF 的具体语义在适配器中以当前源码和回归测试再次确认，不凭话题名推断。
- 外部 LIO 的世界点云可作为视觉点源，但不等价于 FL2 的平面中心、法向和状态方差；代理模式需在结果中标记 `map_mode=cloud-proxy`。
- 无真实硬件时可用已有 bag 做冒烟；若缺少匹配数据或依赖，无法完成的真机/长序列验证记为 blocked 或遗留，不伪造通过。

## Acceptance Criteria

### AC-1: 配置迁移与旧入口可用
- **Type**: `rule`
- **Given**: 当前 D 目录和 fork 原生目录
- **When**: 完成迁移并检查所有引用
- **Then**: 配置/脚本在 fork 内有唯一来源，D 的新构建入口可用，旧路径引用已更新或给出明确转发；构建产物不进入 Git
- **Pass Condition**: 在当前 WSL 路径下至少完成配置校验和一次目标构建；grep 无失效的旧配置路径，`git status` 不含构建产物
- **Evidence**: 文件清单、引用检查、构建命令与日志、`git status`

### AC-2: 原 FL2 基线可回退
- **Type**: `rule`
- **Given**: 未开启拆分和外部 LIO 的默认配置
- **When**: 编译并对短 bag 或合成输入运行冒烟
- **Then**: 原 `fastlivo_mapping` 路径仍能初始化、接收传感器并输出位姿/点云；关闭外部因子时不改变既有更新顺序
- **Pass Condition**: 可执行文件启动无参数/链接错误，短 bag 有有效 LIO 输出；若无法跑 bag，至少由单元级回归和构建证明，并明确缺少的运行证据
- **Evidence**: 启动/回放日志、输出 topic/轨迹计数、与基线代码路径差异审查

### AC-3: 数据接口语义正确
- **Type**: `rule`
- **Given**: 已知 T_wi、T_il、T_ic、时间戳和一组合成点
- **When**: 在 intra/ROS 适配器之间转换并执行坐标与时间配对
- **Then**: T_wl/T_wc、body/world 点和有效时间可无损往返；超时、乱序和重复时间被明确处理
- **Pass Condition**: 数值测试覆盖外参正反变换、四元数 xyzw、帧 ID、图像偏移、边界时间和禁止外推，误差不超过测试容差；消息 schema 带版本和能力位
- **Evidence**: C++/Python 单元测试、转换前后数值报告

### AC-4: 拆分链路可运行且可降级
- **Type**: `rule`
- **Given**: FL2 LIO 与 VIO 的 split 配置，以及 VIO 断流/地图能力不足场景
- **When**: 回放同一短 bag 并停止或延迟 VIO
- **Then**: LIO 持续输出，VIO 消费匹配帧；缺地图/协方差时显式降级或拒绝，不崩溃、不静默切换坐标系
- **Pass Condition**: 两种拓扑均有帧序号、时间差、丢弃和 map_mode 统计；故障注入后 LIO 不中断，恢复后只接受新鲜数据
- **Evidence**: 节点日志、topic/帧计数、故障注入测试

### AC-5: 通用因子接口与宿主接入安全
- **Type**: `rule`
- **Given**: A/B/C 的有效视觉样本、过期/NaN/外点样本及 Super-LIO ESKF
- **When**: 经通用因子适配器提交并在关闭/开启/超时条件下运行
- **Then**: 坐标、残差符号、状态列和噪声转换正确；无效或过期因子不更新状态，关闭时宿主路径不变
- **Pass Condition**: 至少一个 6 维位姿因子和一个 m 维重投影因子通过数值/门控测试；Super-LIO 适配编译通过，关闭时无因子副作用，异常时自动回退
- **Evidence**: Jacobian/残差测试、ESKF 回调测试、接受/拒绝/超时统计

### AC-6: Super-LIO 与 A/B/C 至少完成可运行适配
- **Type**: `rule`
- **Given**: 当前 Super-LIO 与 A/B/C 代码及可用依赖
- **When**: 分别构建并运行适配器的单元测试或短 bag 冒烟
- **Then**: 每种来源都有明确的输入输出路径和支持等级；不能接入的能力被显式标记，而不是留下空接口
- **Pass Condition**: Super-LIO+FL2 VIO 的数据转换可运行；A/B/C 至少各自完成编译级接入和一项接口测试，其中已有独立入口的 C 保持可独立运行；若某方案因现有未提交代码无法构建，记录精确阻塞和最小复现
- **Evidence**: 四个适配目标的构建/测试结果、支持矩阵、阻塞说明

### AC-7: 对比实验可复现且口径诚实
- **Type**: `rubric`
- **Dimension**: 组合支持矩阵、时间/标定/来源记录和结果可解释性
- **Scale**: 1–5
- **Anchors**: 1 = 只有零散 launch，无法知道实际使用哪个 LIO/VIO/地图；3 = 能跑组合但缺少统一统计或降级说明；5 = 每次运行记录拓扑、接口、map_mode、标定/时间版本、帧统计和输出，明确区分等价 FL2、cloud-proxy 和独立 VIO 轨迹，不把连通性当精度提升
- **Pass Threshold**: >= 4
- **Evidence**: 一次示例组合的 manifest、轨迹/因子统计、支持矩阵和使用说明

### AC-8: 改动隔离与交付完整
- **Type**: `rule`
- **Given**: 当前含其他实验修改的工作树
- **When**: 审查本任务最终差异
- **Then**: 只包含本任务文件和明确必要的最小接口改动；无其他实验代码回滚、无构建产物/数据文件、无意外子模块指针或提交
- **Pass Condition**: 逐文件 diff 清单与本任务一致，构建测试完成；所有新增公共接口有注释，已知限制写入 D 的说明
- **Evidence**: `git diff --stat`、状态清单、审查记录

## Open Questions
- [ ] ROS 2 自定义接口包命名为 `fast_livo_msgs` 还是复用 `super_lio/msg`；实施时以最少依赖和不污染其他方案为原则确定。
- [ ] 第一版 Super-LIO→FL2 VIO 的代理点云使用当前扫描、世界点云还是局部地图快照；根据现有可导出数据和短 bag 深度覆盖测试确定。
- [ ] FL2 专有 19 维状态是否在首轮通过进程内完整快照传递；若实施成本过高，可先保留 FL2 内部紧耦合路径，跨进程仅支持通用 6 维/m 维接口，但必须在支持矩阵中明确。
- [ ] 哪些短 bag 同时包含可用图像、IMU、Livox 点云和有效时钟标定；优先复用本机已有数据，不下载大型数据集。
