# DALIO / FAST-LIVO-RS 双实验移植 - 需求规格

## Overview
- **Summary**: 以当前 `third_party/Super-LIO` 和 `third_party/FAST-LIVO2-ROS2` 为基线，建立两个相互隔离的实验副本，分别引入 DALIO 与 FAST-LIVO-RS 的主要算法机制，并加入可开关、可落盘、可配对分析的调试埋点。
- **Purpose**: 在不污染现有生产代码和实验工作树的前提下，验证两篇论文的方法在当前传感器、地图结构和 ESKF 实现上是否有效，同时避免把跨 run 的非确定性误认为算法收益。
- **Target Users**: 需要继续进行 LIO/LIVO 退化、算力、滚动快门、错色与重影实验的研发人员。

## Goals
- 新建并固定两个独立基线：`third_party/paper_ports/superlio` 与 `third_party/paper_ports/fl2`。
- Super-LIO 侧实现或显式模拟 DALIO 的分批选择、弱方向统计抑制、非平面自适应 MultiMap，并保留现有 LRU 与全 scan 入图语义。
- FL2 侧实现自适应曝光内 knot/clone、行一致投影、双 knot 雅可比分配、视觉地图创建几何与着色一致性；在状态/协方差允许的范围内实现 clone 增广、传播、联合更新和边缘化。
- 两端输出统一的帧级诊断数据，提供 baseline、单方法、组合配置及配对比较脚本。
- 用数学单测、Release 编译、合成数据和本机 bag 冒烟/回放验证，明确哪些结论有证据、哪些没有。

## Non-Goals
- 不修改 `third_party/Super-LIO`、`third_party/FAST-LIVO2-ROS2` 或方案 A/B/C/D 的现有源码。
- 不提交 commit、不回滚用户改动、不覆盖现有 `build/install` 或实验结果。
- 不把论文中的 `epsilon_d=20`、`tau_pln=0.1`、`K_max=4` 等数值宣称为本项目的最优标定。
- 不实现回环检测、长期 yaw 修正、3DGUT/3DGS 后端，也不把 RS 改造当作错色、重影或视觉跟踪失败的通用解决方案。
- 不在无真值、回放不完整或轨迹时间窗不一致时宣称绝对 ATE 提升或精度排名。
- 不下载完整大型数据集，不进行长时间无人值守的全量跑批；除非用户后续明确要求。

## Background & Context
- DALIO 的核心不是简单丢弃弱方向 H：论文在全部批次处理后仍退化时，以特征向量划分健康/弱约束空间，使用 `Hbar=H Vf Vf^T`，并把被移除灵敏度的不确定性以 `Rtilde=R+Htilde Phat Htilde^T` 并入观测噪声。
- DALIO 的 batch selector 是“达到最小特征值阈值即停止处理后续配准点”，但整帧点仍必须参与地图更新；KNN/平面拟合结果需要复用。
- 现有 Super-LIO 已有相对条件数退化检测、`H'=PHP+λI` 截断、信息量门、固定 `2×2×2` OctVox 槽位和 LRU，不能重复建设或误称为全新机制。
- 现有 FL2 已有按投影行、恒定 `rs_omega_b`、速度/加速度移动单点相机位姿的简化 RS 补偿，但没有动态 clone、协方差耦合、固定点行投影、双 knot 雅可比或创建帧完整轨迹。
- 当前相机资料倾向全局快门，且 `tr_readout=0`；因此真实 GS bag 不能证明 RS 收益，只能用于回归、开销和非 RS 行为验证。
- Super-LIO 同 bag 跨 run 的非确定性可能大于算法效应；定量比较优先使用同一预测状态下的影子量、同帧计数、同 run 配对指标和重复 run 的区间，不使用单次绝对 ATE 排名。

## Functional Requirements
- **FR-1 基线隔离**: 两个副本须保留基线版本、关键未跟踪配置和依赖入口，并生成可审计的 commit/diff/文件哈希清单。
- **FR-2 开关与配置**: 所有论文机制均有独立参数和配置预设；默认关闭时保持原算法路径，允许 baseline、batch、suppression、multimap、RS-row、RS-augmented 及组合分别启用。
- **FR-3 DALIO 批选择**: 支持将当前 scan 划分为可配置批数，逐批累加实际点面信息并检查归一化最弱特征值；达到阈值后停止后续配准处理，未处理点不影响本轮更新但仍可全量入图。
- **FR-4 分批诊断**: 即使不提前停止，也能记录每批点数、KNN/平面/残差失败数、累计与分批特征值、处理前缀及 `all_batches_processed`。
- **FR-5 DALIO 抑制**: 在全部批次仍不足时，按当前 H 的特征空间划分健康/弱方向，实现 `Hbar` 与逐观测 `Rtilde` 权重膨胀；不得用固定特征方向或全局硬编码轴代替。
- **FR-6 影子对比**: 在不改变在线状态的诊断模式下，尽可能对同一线性化点比较原始更新、现有截断、纯投影与统计抑制的位姿修正、弱方向协方差和有效权重；若完整 18 维反事实求解代价过高，可明确降级为 6D 位姿增量并标注口径。
- **FR-7 MultiMap**: 在现有粗 voxel/LRU 上增加基于累计点 PCA 的平面/非平面判定与自适应子体素表达；至少四个子槽有点且累计点足够时才判定，支持最大深度、最小点数和独立统计，不恢复全局 `sub_div=4`。
- **FR-8 地图语义与锚点**: 自适应地图的代表点/anchor 必须能被现有 kNN 查询使用，保留整 scan 写图、容量淘汰和清空/重置路径；记录平面候选、细分、深度、代表点与淘汰计数。
- **FR-9 RS knot 轨迹**: 根据曝光区间、角速度/线加速度插值误差界、`Δt_min` 和 `K_max` 生成时间归一化 knot；支持首尾 knot、SLERP 旋转与线性位置插值，clone 数量有硬上限。
- **FR-10 协方差增广**: 在启用完整 augmented 模式时，实现 clone 选择矩阵初始化、base/clone 交叉协方差、传播时 frozen nominal 与 cross-covariance 更新、LiDAR 先验对 clone 的耦合以及更新后边缘化；数学维度和正定性须有测试。若因现有 19D 结构无法安全接入，必须保留可独立验证的模块并明确记录集成阻塞，不得伪造“完整 RS”。
- **FR-11 行一致投影与更新**: 使用最多可配置次数的固定点迭代求解 `u*=π(T(u*) p_w)`；视觉残差按命中行在相邻 knot 间分配旋转/位置雅可比，支持每外层迭代重新确定行和 segment。
- **FR-12 视觉地图一致性**: 新地图点保存创建帧 knot 轨迹或等效快照及创建行相机位姿；可见 voxel 查询、离群剔除、新点插入、参考 patch warp 和后续投影在 RS 模式下使用行一致几何。
- **FR-13 下游着色/调试**: 点云着色与可选 RS 图像去畸变复用同一行投影和 knot 轨迹；输出每帧 knot 数、行迭代次数/失败率、segment、重投影残差、双端点雅可比、耗时和地图创建几何统计。
- **FR-14 对比工具**: 提供脚本读取两端 CSV/日志/TUM，生成 baseline 与各变体的点数、特征值、修正量、协方差、耗时、跟踪/投影健康度和轨迹差异；无真值时只输出相对量和有效窗口。
- **FR-15 可复现运行**: 提供独立构建与回放说明入口，使用副本自己的 build/install 和输出目录，记录实际参数、二进制时间戳/哈希、bag、时长和退出状态。

## Non-Functional Requirements
- **NFR-1 最小侵入**: 优先新增独立模块和窄接口；默认关闭路径不得增加无界缓存、额外线程或改变地图写入语义。
- **NFR-2 有界资源**: batch 记录、clone、knot、地图累计点和调试 CSV 缓冲均有明确上限；图像/特征生命周期沿用现有删除机制，避免额外长期保存全尺寸图像。
- **NFR-3 数值安全**: 对特征分解失败、非有限值、空有效点、奇异协方差、越界行和 knot 区间提供回退与计数，不得让 NaN 进入状态更新。
- **NFR-4 实时可观测**: 高成本影子矩阵、逐批特征值和详细逐点日志只在 debug/shadow 开启时执行；常规诊断采用周期统计和 flush。
- **NFR-5 跨平台**: 保持 x86_64 可编译，避免 x86-only 指令；参数单位、时间戳和图像宽高使用运行时实际值。
- **NFR-6 证据边界**: 结果记录必须区分单元/合成证据、真实 GS bag 回归和真实 RS 精度证据；缺少真实 RS 数据时明确标为未验证。

## Constraints
- **Technical**: ROS 2 Humble、C++17、Eigen、PCL、OpenCV、Sophus/vikit；Super-LIO 与 FL2 是两个独立 colcon 包，不能假设可共用同一 install 环境中的同名包。
- **Environment**: 构建和回放位于 WSL Ubuntu-22.04；内存有限，编译须限制并行，禁止同时跑两个大型编译。
- **Dependencies**: FL2 可复用现有 `solution_d_fastlivo2/.deps` 和 vikit，但不修改其源码；Livox 消息依赖需在构建时可见。
- **Data**: 本机可用数据包括 `livox_record_drone_1f`、`Bright_Screen_Wall`、`Retail_Street` 等；它们不构成 RS 硬件有效性的充分证据。
- **User Preferences**: 中文交流、最小改动、不过度限制参数、无真值不做绝对 ATE 排名、未经明确要求不 commit。

## Assumptions
- 默认目录 `third_party/paper_ports/superlio` 与 `third_party/paper_ports/fl2` 可由本次任务创建；若目标已存在，则先核查并停止覆盖，而不是删除重建。
- 复制范围包含当前 HEAD 源码和 FL2 已有未跟踪 HIK 配置/启动脚本，不复制旧 `build/install/log`、大体量实验结果和 `.git` 大对象；另存基线补丁与来源信息。
- 首轮真实验证以短时长冒烟为主；是否执行完整长 bag 由用户后续指定，避免长时间占用机器。
- 论文未提供的实现细节按可测试的显式公式补齐，并在代码/结果中标注“工程近似”，不声称逐行复现官方实现。

## Acceptance Criteria

### AC-1: 双副本与来源可审计
- **Type**: `rule`
- **Given**: 当前两个原始仓库和根工作树均可能含用户改动
- **When**: 副本创建和基线记录完成
- **Then**: 两个指定目录存在且可独立构建，来源 commit、复制时 diff/未跟踪文件、参数和源码哈希有记录，原仓库源码未被本任务编辑
- **Pass Condition**: 清单可定位每个副本的来源；目标目录无覆盖既有文件；原始路径没有本任务产生的修改；没有 commit
- **Evidence**: `provenance.json`/`SHA256SUMS`、`git status` 前后记录、目录清单

### AC-2: 默认关闭与独立开关有效
- **Type**: `rule`
- **Given**: 编译后的两个实验节点
- **When**: 使用默认配置及逐项开关启动
- **Then**: baseline 不启用提前停批、统计抑制、地图细分或 augmented clones；每个机制可独立配置，且非法参数有安全回退
- **Pass Condition**: 参数回显与启动日志一致；默认路径不改变状态维度和地图写入口径；关闭项不产生对应新增处理计数
- **Evidence**: 参数测试、启动日志、单元测试和源码差异检查

### AC-3: DALIO 数学与批选择正确
- **Type**: `rule`
- **Given**: 构造的良约束、单方向退化、全退化点集和不同批顺序
- **When**: 运行批累加、特征分区、投影与 `Rtilde` 计算
- **Then**: 达到阈值即停止且前缀可复现；未达阈值使用全部批；健康/弱方向正交；噪声膨胀非负且协方差保持对称/有限；失败分解可回退
- **Pass Condition**: 覆盖上述分支的 C++ 或等效数值测试全部通过，并有明确数值断言
- **Evidence**: 测试源码、CTest/测试程序输出、边界用例结果

### AC-4: Super-LIO 在线链路与全 scan 入图保持一致
- **Type**: `rule`
- **Given**: 至少一个可完整回放的本机 LiDAR bag 或确定性帧夹具
- **When**: 分别运行 batch-only、suppression-only、multimap-only 和组合模式
- **Then**: 被跳过的配准点不会导致越界/陈旧 mask，整 scan 仍进入地图，后续迭代只复用选中点，地图清空/重置和 LRU 正常
- **Pass Condition**: 无崩溃、NaN、迭代索引越界或地图点数异常；日志同时给出 selected/registered 与 map-updated 计数；地图更新不依赖 selected prefix
- **Evidence**: 冒烟日志、逐帧计数、地图/PCD 或单元集成测试

### AC-5: MultiMap 自适应判定有明确边界
- **Type**: `rule`
- **Given**: 平面、非平面、点不足和达到容量上限的体素
- **When**: 执行 PCA 与更新/查询
- **Then**: 只有满足子槽数和累计点数条件的体素才进入平面判定；非平面才可细分；最大深度和容量生效，代表点可被 kNN 检索
- **Pass Condition**: 单元测试覆盖四类输入，统计与实际地图节点一致，无全局 `sub_div=4` 开关恢复
- **Evidence**: PCA/地图测试输出、参数与代码检查

### AC-6: FL2 行投影、knot 与雅可比数学正确
- **Type**: `rule`
- **Given**: 合成旋转/平移轨迹、不同行坐标、knot 边界和不可收敛投影
- **When**: 计算自适应 knot、插值、固定点投影和双 knot 雅可比
- **Then**: knot 数不超过 `K_max+1`，首尾覆盖曝光区间；行时间单调；投影在有限迭代内收敛或安全拒绝；两端权重和为 1；有限差分验证雅可比符号和落点
- **Pass Condition**: 数值容差内通过测试，越界/不收敛不会产生有效观测，调试计数可区分原因
- **Evidence**: C++/Python 数值测试、有限差分误差报告、合成行投影结果

### AC-7: FL2 视觉地图与状态更新口径一致
- **Type**: `rule`
- **Given**: 启用 RS-row 的 FL2 和合成/真实图像帧
- **When**: 执行地图点检索、参考 patch warp、新点插入、视觉更新和着色
- **Then**: 所有 RS 路径使用同一 row-time 投影；地图点保留创建 knot/行位姿；每次残差最多分配给相邻两个 pose knot；关闭 RS 时保留原单 pose 路径
- **Pass Condition**: 代码路径检查和集成测试证明查询、插入、更新、着色没有混用单一位姿与行位姿；统计能追踪创建 geometry 和 segment
- **Evidence**: 测试、帧级 CSV、投影/着色对比图或合成像素验证

### AC-8: 完整 clone 协方差路径真实存在或被明确阻塞
- **Type**: `rule`
- **Given**: `rs_augmented=true` 且 `K_max>0`
- **When**: 图像间隔传播、视觉联合更新和帧末边缘化执行
- **Then**: clone 维数受上限约束，初始化协方差为 base 选择块，frozen clone 自身协方差不随积分膨胀，cross-covariance 按 F 传播，LiDAR/视觉更新后对称有限，帧末恢复 19D base
- **Pass Condition**: 若完成集成，则端到端测试和协方差检查通过；若无法安全完成，则不得开启该配置作为可用功能，必须保留独立数学测试、明确 `blocked` 原因和未集成清单，且本 AC 不能被标记为通过
- **Evidence**: 增广状态测试、维度/协方差日志、边缘化前后状态或阻塞记录

### AC-9: 调试数据与配对对比可复现
- **Type**: `rule`
- **Given**: baseline 与至少一个变体的有效输出目录
- **When**: 运行统一对比脚本
- **Then**: 生成含来源、参数、有效帧/时间窗、缺失字段和指标定义的 CSV/JSON；可计算逐帧 batch/特征值/修正量/耗时和轨迹相对差异
- **Pass Condition**: 对缺失 bag、空 CSV、不同时间基准和不同帧数有显式提示；不会把跨 run 单次 ATE 当成同 run 配对结果；同一输入重复分析结果一致
- **Evidence**: 分析脚本测试、示例报告、字段字典和输出文件

### AC-10: 构建、回归与证据分级达到交付要求
- **Type**: `rubric`
- **Dimension**: 可交付性与结论可信度
- **Scale**: 1-5
- **Anchors**: 1 = 仅复制代码且无法构建或没有有效验证；3 = 两端可构建、主要数学测试通过、完成短 bag 冒烟但证据零散；5 = 两端 Release 构建和测试通过，baseline/变体可重复运行，报告明确区分同状态影子、跨 run 配对、GS 回归和未验证的 RS 收益
- **Pass Threshold**: >= 4
- **Evidence**: 构建日志、测试清单、冒烟/回放输出、对比报告、最终来源与参数清单

## Open Questions
- 无阻塞问题。默认采用上述目录和本机已有短 bag；若用户希望使用其他序列、完整跑包或指定不同目录，应在批准实施前提出。
