# Paper Ports 未完成机制补齐与验证 - 需求规格

## Overview
- **Summary**: 补齐 FL2 rolling-shutter 在线增广状态、双 knot 视觉更新和颜色/光度残差的未完成接线，修复验证阻断项，并对 Super-LIO 已实现但证据不足的 DALIO/MultiMap 路径做补充验证与必要修复。
- **Purpose**: 使“已实现”必须对应可运行的在线状态/观测路径，“已测试”必须对应实际执行的测试与 bag 证据；不再把协方差独立函数、投影计数或 19D 约化更新称为完整论文方法。
- **Target Users**: 继续使用 `third_party/paper_ports` 做 LIO/LIVO 退化、滚动快门和光度实验的研发人员。

## Goals
- FL2 在 `rs_augmented=true` 时使用真实、有上限的曝光内 clone 名义状态及 base/clone 交叉协方差；clone 来自 IMU 传播区间，参与视觉和 LiDAR 可用的联合更新，并在帧末按明确策略边缘化或保留到下一帧。
- 视觉 patch 光度残差按命中行在相邻 knot 间分配非零雅可比；颜色/光度投影、残差和优化计数使用同一几何与时间模型。
- `rs_augmented=false`、`rs_row_enable=false` 和默认配置保持原状态维度与原更新路径。
- Super-LIO 的 batch、suppression、shadow、MultiMap 均有可复现的在线激活、数值安全和回归证据；发现明确实现缺陷时做最小修复。
- 修复或准确定位 FL2 收尾 `139/SIGSEGV`，至少保证正常 SIGINT/完整播放后不再由本次新增对象的生命周期导致崩溃。

## Non-Goals
- 不修改原 `third_party/Super-LIO`、`third_party/FAST-LIVO2-ROS2`、`third_party/DALIO`，不改动无关的方案 A/B/C/D 或用户现有未提交工作。
- 不默认开启实验功能，不把论文参数宣称为本数据集最优值。
- 不实现回环、长期 yaw 修正、3DGS/3DGUT 或新的 RGB-D 传感器驱动。
- 不在缺少真实 RS 标定/数据和真值时声称精度提升、绝对 ATE 改善或达到论文复现精度。
- 不承诺通过调参消除 MultiMap 在 home3 的发散；若未发现可证实缺陷，则保留失败结果并默认关闭。
- 不自动提交或推送；完成后由用户另行决定。

## Background & Context
- 已实际验证：Super-LIO CTest 3/3、FL2 RS CTest 3/3 和完整增量构建通过。
- DALIO batch 在 drone 短袋 223/223 帧提前停止，平均处理点 428.4→54.1，Observe 1.723→0.408 ms；相对 base 的最近时刻轨迹差均值 29.4 mm。
- 强制 `epsilon_d=200000.0` 时 suppression 223/223 帧替换 H/r；默认 `epsilon_d=20.0` 的 383 帧均满秩、自然触发 0 次，因此没有真实退化收益证据。
- MultiMap 仅完成一次有效 home3 全袋：正常退出但约 594 s 后速度异常，终点 z=-76.7 m；adaptive 节点峰值 816,545、depth-blocked 峰值 10,734、evictions=0。
- FL2 Retail row 全袋 1021 帧、1020 帧有非零几何修正；但 `augmented_requested=0/active=0`，颜色仅投影诊断。另一次旧 augmented 短袋为 `requested=1/active=0`。
- 当前 `StatesGroup` 固定 19D，`cov` 为 19×19；LIO `VoxelMapManager::StateEstimation` 与 VIO 均直接构造 19×19 H/K/G，IMU 每步重写 19×19 协方差。不能只调用 `appendPoseCloneCovariance()` 就宣称完成增广。
- FL2 原有直接法已经使用灰度 patch 残差、曝光时间和逆曝光参考值；本任务优先补齐其 RS 行一致几何与双 knot 接线，不重复新增无关的 RGB 因子。若审计发现论文另需独立 RGB 三通道颜色残差，则作为实现前需明确的开放项，不得悄悄替换定义。
- 本机 Retail_Street 等数据倾向全局快门且无可靠真值，只能用于功能激活、回归、稳定性和开销验证，不能证明真实 RS 精度收益。

## Functional Requirements
- **FR-1 统一增广状态视图**: 定义 base 19D 与最多 `6*Kmax` 个 pose clone 的连续误差块、名义位姿块、协方差块和索引；旋转采用与 base 一致的右扰动约定，所有矩阵尺寸由同一视图推导。
- **FR-2 真实 clone 生命周期**: clone 在图像曝光/knot 对应时刻由 IMU 传播轨迹创建，有时间戳和有效标志；支持初始化、帧间查询、更新、失效重置和帧末边缘化。不得在 VIO 结束后用当前位姿伪造历史 clone。
- **FR-3 传播与交叉协方差**: IMU 传播更新 base F/Q 时同步更新 `P_II`、`P_IC`，clone 自身 frozen 时 `P_CC` 不注入 IMU 过程噪声；clone 名义位姿按对应时刻的 IMU 轨迹保持或更新，并明确冻结/重传播口径。
- **FR-4 LiDAR 联合更新**: LIO 观测雅可比除 base 外，还需包含其使用的行时刻/clone 位姿块；联合卡尔曼增益和协方差更新作用于 base 与 clones。若某帧 LiDAR 观测模型只支持 base，必须显式记录 `lidar_clone_coupling=base_only`，不得虚报已耦合。
- **FR-5 视觉联合更新**: 每个 patch/像素残差按当前行、segment 和 λ 写入相邻两个 knot 的旋转/位置块；曝光列保留原位置。联合求解更新 base 与 active clones，旧状态回滚同时覆盖全部名义块。
- **FR-6 边缘化与数值安全**: 帧末按时间窗/上限边缘化不再需要的 clone，恢复可独立使用的 19D base 或保留有界 clone 到下一帧；重置、重定位、初始化和空帧清除旧 clone。非有限、非对称、非正定或维度不一致时拒绝该次增广更新并回退到明确的安全模式。
- **FR-7 颜色/光度残差完整接线**: 复用现有灰度 patch 直接法及曝光模型，使 RS row 的投影、采样、`res`、`JdR/Jdt`、`H_sub/z` 与残差计数来自同一 row pose；投影诊断与优化残差分别计数。若启用独立颜色项，则必须有真实颜色图像/通道、权重、雅可比和测试，不能只做颜色投影。
- **FR-8 地图创建与 warp 审计**: 核查并补齐新点创建、参考 patch warp、后续观测和离群剔除使用同一轨迹快照；创建帧结束后快照不得被后续状态覆盖。无法支持的 warp 降级必须有明确计数，不能静默声称完全一致。
- **FR-9 退出生命周期**: 排查 FL2 完整播放/SIGINT 后的 SIGSEGV，保留 core/日志/复现步骤；修复由本次对象所有权、OpenMP、Eigen 对齐或数据源生命周期引起的问题。第三方既有问题若无法安全修复，需给出可复现根因或最小隔离证据。
- **FR-10 Super-LIO 验证补齐**: 用合成退化输入和至少一个真实含退化/开阔段的序列验证 suppression 自然或受控触发；验证 batch 后全量入图、轨迹和耗时；分析 MultiMap 节点增长、深度阻塞、查询邻域和更新时序，修复可复现缺陷。
- **FR-11 可复现证据**: 保存构建命令、测试目标、bag/配置/二进制 SHA、每帧 clone 数、joint 更新次数、双 knot 非零块、光度残差数、边缘化次数、回退原因和退出码；结果只提交小型 JSON/CSV，不提交大包、core、build 或临时日志。

## Non-Functional Requirements
- **NFR-1 最小侵入**: 默认关闭时不分配动态 clone 大矩阵、不启动额外线程、不改变原有 19D 求解和地图写入；优先在 paper port 内增加窄接口。
- **NFR-2 有界资源**: `Kmax`、clone 数、迭代次数、CSV 行数和缓存均有硬上限；单帧协方差运算规模不超过 19+6×16=115 维，避免无界增长。
- **NFR-3 数值一致性**: 增广/边缘化满足块矩阵恒等式，更新后对称有限；测试覆盖非有限输入、奇异 P、空 clone、达到上限和重复边缘化。
- **NFR-4 可审计近似**: 论文未明确的历史 IMU 插值、frozen clone、LiDAR 行时间分配和边缘化策略必须标注为工程实现，不声称逐行复现官方代码。
- **NFR-5 构建约束**: WSL Ubuntu 22.04、ROS 2 Humble、C++17；串行或 `JOBS=2` 编译，不同时运行大型回放/编译；不修改原第三方源码。
- **NFR-6 证据边界**: 单元/合成、真实 GS 袋回归、真实 RS 功能、真实 RS 精度和绝对 ATE 分开报告。测试失败、崩溃、回退和未执行项必须保留。

## Constraints
- **Technical**: 现有 `StatesGroup`/`VoxelMapManager`/`VIOManager` 直接依赖固定 `DIM_STATE=19`；可采用独立增广工作区联合求解后写回 base/clone，但不得破坏既有 GS 路径。
- **Scope**: 只修改 `third_party/paper_ports/fl2`、`third_party/paper_ports/superlio`、对应 `_meta`、本规格目录及必要的 `/tmp` 验证脚本；不动用户其他改动。
- **Dependencies**: 复用现有 Eigen、Sophus/vikit、OpenCV、PCL、ROS 2 与 `fastlivo2_ws` 依赖；不下载大型数据集。
- **Git**: 不 amend 已推送提交，不 force push，不擅自 commit/push。
- **Data**: 现有数据足以做 GS 回归和在线功能验证，不足以证明真实 RS 精度或论文排名。

## Assumptions
- “把未实现或不完整的都实现”指上一轮审计确认的在线 augmented、双 knot 独立块、颜色/光度接线、地图/warp 生命周期和验证缺口；不包括所有可能的论文扩展或性能调优。
- 若完整 LiDAR 行时刻 clone 耦合受现有点面模型限制，可实现与实际 LiDAR 时间模型一致的 clone 选择/雅可比；只有确实不使用 clone 时才允许显式 `base_only`，且该子项不能标为“完整 LIO 耦合”。
- 测试可使用合成 IMU、合成路标点、已知投影和小规模增广矩阵；真实 bag 用于确认对象生命周期和在线路径，不替代数值真值测试。
- 若发现新的、与本任务无关的既有缺陷，记录为 advisory；只有影响本功能验收或退出健康时才纳入修复。

## Acceptance Criteria

### AC-1: 增广状态与协方差数学正确
- **Type**: `rule`
- **Given**: 给定 19D 正定 P、若干带时间戳的 6D clone、F/Q/H/R 和边缘化选择
- **When**: 执行初始化、传播、联合更新和边缘化
- **Then**: 维度、块顺序、旋转约定、交叉协方差和边缘化结果符合显式公式，P 保持对称有限，frozen clone 的 P_CC 不自行膨胀
- **Pass Condition**: 新增测试全部通过并覆盖上限、空 clone、非有限/奇异输入；记录最大数值误差和容差
- **Evidence**: CTest 输出、测试源码、协方差日志

### AC-2: clone 真实接入 IMU 生命周期
- **Type**: `rule`
- **Given**: 启用 `rs_augmented` 和已知 IMU 区间的合成/真实帧
- **When**: IMU 前向传播到曝光内 knot 时刻并处理图像帧
- **Then**: clone 时间戳、名义位姿、P_IC/P_CC 来自该传播区间，重置/空帧后无旧 clone
- **Pass Condition**: 在线日志中 clone 数与有效 knot 对应，跨帧无陈旧块；合成时刻/位姿误差在测试容差内
- **Evidence**: 生命周期测试、逐帧 CSV、IMU 时间戳断言

### AC-3: LIO/VIO 联合更新真实生效
- **Type**: `rule`
- **Given**: 至少一个视觉观测和一个 LiDAR 更新帧，构造对两个相邻 knot 有非零雅可比的输入
- **When**: 执行 LIO 和 VIO 更新
- **Then**: H 中对应 clone 块非零，K/状态增量更新 base 与 clone，P 的交叉块随后更新；RS 几何残差确实进入 H_sub/z
- **Pass Condition**: 有限差分/稀疏块测试通过，真实或合成在线诊断记录 `joint_updates>0`、双 knot 非零块和 clone 修正；若 LiDAR 为 base_only，必须明确标记且 AC-3 的完整 LIO 耦合部分不通过
- **Evidence**: 雅可比测试、H/K 维度日志、clone 修正与协方差统计

### AC-4: 光度/颜色残差与几何一致
- **Type**: `rule`
- **Given**: RS row 模式下的有效 patch、参考曝光和图像梯度
- **When**: 计算投影、残差和雅可比
- **Then**: `res` 与 `JdR/Jdt` 来自同一 row pose，最多分配到相邻两个 knot，曝光列不被覆盖；优化残差计数独立于投影计数
- **Pass Condition**: 合成图像有限差分通过，真实 bag 中 photometric residual 和双 knot 块非零；颜色仅投影不再被记为颜色优化残差
- **Evidence**: 测试、残差/H/z 统计、CSV 字段定义

### AC-5: 默认关闭零回归
- **Type**: `rule`
- **Given**: 相同输入、标定和二进制，分别使用原始 GS 路径与所有新增开关关闭的 port
- **When**: 运行确定性单元/合成更新及短 bag
- **Then**: 不创建 clone 矩阵，不改变 19D H/K 布局和原有残差；合成逐位或在明确浮点容差内一致，bag 无新增异常退出
- **Pass Condition**: 回归测试通过，参数/矩阵分配计数为 0，短 bag 完成且轨迹差异在预先记录的容差内；跨 run 非确定性单独标注
- **Evidence**: 对照测试、分配计数、bag 汇总

### AC-6: 地图快照、warp 与对象生命周期可审计
- **Type**: `rule`
- **Given**: 跨多帧被观测的 VisualPoint/Feature 和 RS 轨迹快照
- **When**: 创建、warp、后续投影、更新和删除发生
- **Then**: 创建轨迹/行位姿不被后续状态覆盖，引用图像/patch 按既有所有权释放；降级 warp 有计数
- **Pass Condition**: 生命周期测试或 ASan/长期运行证据通过，无悬垂访问/重复释放，快照 ID 与创建帧一致
- **Evidence**: 测试、ASan 或等效运行日志、快照/warp 统计

### AC-7: 退出与运行健康
- **Type**: `rule`
- **Given**: Retail 完整播放后 SIGINT/正常收尾，以及至少一次短 bag 提前结束
- **When**: 节点停止并销毁 mapper、图像、轨迹和诊断对象
- **Then**: 返回码和信号被准确记录，不出现本次改动引入的 SIGSEGV/abort
- **Pass Condition**: 目标退出场景连续两次无 139，或有独立证据证明剩余崩溃来自未修改的第三方且与本功能无关；不得再把 139 一概视为可接受
- **Evidence**: 两次运行结果、崩溃栈/ASan、复现脚本

### AC-8: Super-LIO 方法验证与缺陷处置
- **Type**: `rule`
- **Given**: batch、suppression、shadow、MultiMap 的测试和真实序列结果
- **When**: 完成受控退化测试、短袋 A/B 和至少一次 home3 全袋复跑
- **Then**: 每项都有激活计数、数值安全、地图完整性和耗时；发现的可复现实现缺陷被修复并加回归测试，未发现缺陷的负面结果被保留
- **Pass Condition**: 不再以“测试文件存在”代替通过；自然/受控触发条件明确，MultiMap 的节点/计时口径可解释，失败不被隐藏
- **Evidence**: CTest、配置/二进制 SHA、逐帧 CSV、全袋退出与轨迹摘要

### AC-9: 验证证据与结论边界
- **Type**: `rule`
- **Given**: 所有构建、测试、合成和 bag 结果
- **When**: 生成最终对比报告
- **Then**: 明确区分已实现/仅数学模块/在线激活/精度未验证，所有未完成或阻塞项有具体原因；不把 GS 数据当 RS 精度证据
- **Pass Condition**: 报告中的每个“完成”均链接到命令输出或代码证据，未执行项标为未执行；无绝对 ATE 排名
- **Evidence**: 小型 JSON/CSV、最终汇报、本规格任务完成证据

### AC-10: 实现质量与可维护性
- **Type**: `rubric`
- **Dimension**: 接口清晰度、最小侵入、测试可复现性和近似说明
- **Scale**: 1-5
- **Anchors**: 1 = 大量复制 H/K 逻辑、开关互相污染、证据不可复现；3 = 功能可运行但存在明显重复或近似未说明；5 = 增广视图/更新/边缘化职责清晰，默认路径窄侵入，公式、近似、回退和运行命令均可审计
- **Pass Threshold**: >= 4
- **Evidence**: 独立只读审查、diff、测试与运行手册
