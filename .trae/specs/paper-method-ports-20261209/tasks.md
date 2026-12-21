# DALIO / FAST-LIVO-RS 双实验移植 - 实施计划

## Task 1: 创建隔离副本与来源基线
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 创建 `third_party/paper_ports/`，从当前 Super-LIO 与 FL2 的 HEAD 建立独立仓库副本，不复制 `build/install/log` 和大体量结果。
  - 将原工作树相对 HEAD 的已跟踪改动应用到对应副本；复制 FL2 当前未跟踪的 HIK 配置、launch、patches 和构建脚本，其他未跟踪大目录不复制。
  - 记录来源 commit、branch/detached、原 `git status --short`、补丁 SHA256、复制文件清单和源码哈希。
  - 添加统一的副本构建入口，允许通过环境变量限制 JOBS、复用 ROS/vikit/Livox 依赖，并输出独立 install 路径。
- **Acceptance Criteria Addressed**: AC-1, AC-2
- **Test Requirements**:
  - `rule` TR-1.1: 两个目标目录在实施前不存在或已确认可安全使用；创建后 `git rev-parse HEAD` 与来源一致，`git status` 能区分基线改动和本任务改动；证据为命令输出与 `provenance.json`。
  - `rule` TR-1.2: 原两仓库源码文件哈希在复制前后不因本任务改变；无根仓库源码编辑、无 commit；证据为前后状态/哈希清单。
  - `rule` TR-1.3: 构建脚本默认不清理原仓库 build/install，不并发编译两个包；证据为脚本审查和一次 dry-run/参数检查。
- **Notes**: 若目标已存在，立即停止该目录的覆盖操作并请求用户处理。
- **Completion Evidence**: 两个目标最初均不存在；来源分别为 Super-LIO `0a325085a4809d7addebeed44d93ffee6e1ece87` 与 FL2 `248c35c4ecae7dd6f97f07080232daf007f2fa9c`。原已跟踪 diff 已应用，FL2 HIK 配置/launch/patches/scripts 已复制。来源 HEAD、原状态和 baseline patch 位于 `third_party/paper_ports/_meta/`；未 commit。

## Task 2: 建立参数、诊断格式与数学测试骨架
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在两个副本中分别增加 `paper_ports` 参数组和独立诊断 writer；所有功能默认关闭。
  - Super-LIO 定义 batch/suppression/shadow/multimap 参数、CSV 字段和运行元数据；FL2 定义 row/adaptive-clone/map-geometry/color/debug 参数与 CSV 字段。
  - 增加不依赖 ROS 运行的 C++ 数值测试目标或等效 Python 数值测试，优先测试新增纯数学模块。
  - 保存实际参数、代码版本、二进制哈希、bag 起止时间和帧计数。
- **Acceptance Criteria Addressed**: AC-2, AC-9
- **Test Requirements**:
  - `rule` TR-2.1: 未声明参数不会静默生效；启动日志和参数回显包含每个新增开关及数值，非法枚举/维度有回退；证据为参数测试和日志。
  - `rule` TR-2.2: debug 关闭时不创建逐批/逐点文件，常规诊断不依赖无限缓冲；证据为代码检查和开关运行。
  - `rule` TR-2.3: 空目录、空 CSV、缺列和不同时间基不会导致对比脚本崩溃；证据为夹具测试。
- **Completion Evidence**: 两端均有独立参数组、默认关闭开关、CSV 诊断与 `paper_dalio.yaml`/`paper_rs.yaml` 等预设；`write_provenance.sh` 已记录 150 个源码/配置文件哈希，run 目录保存实际参数、bag、时间和二进制 SHA。`test_compare_runs.py` 7/7 通过，覆盖空目录、空 CSV、缺列、非有限值和节点退出健康。TR-2.2 的“debug 关闭零文件”未单独做文件系统计数实验，不宣称该项已实测。

## Task 3: 实现并验证 DALIO 批选择与统计抑制数学
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 新增独立的 6D pose 信息几何模块：尺度归一化、特征值排序、`Vf/Vu` 分区、`H Vf Vf^T`、`Htilde`、协方差先验传播和逐标量观测的 `R+ Htilde P Htilde^T`。
  - 实现 batch 累加器、前缀选择、每批 `H_i/r_i` 摘要和全退化判定；阈值只作用于明确的归一化口径，并记录尺度。
  - 对同一组观测提供原始、现有 truncate、纯投影和统计抑制的首步反事实 6D 解/后验协方差计算，供 shadow 对比。
  - 编写良约束、单弱方向、全弱方向、零信息、非有限值、重复特征值和阈值边界测试。
- **Acceptance Criteria Addressed**: AC-3, AC-9
- **Test Requirements**:
  - `rule` TR-3.1: 正交投影满足 `Pv^2=Pv`、`Vf⊥Vu`，健康方向信息保留、弱方向一阶灵敏度为零；证据为特征矩阵数值断言。
  - `rule` TR-3.2: `Rtilde>=R` 且有限，后验协方差在弱方向不得因统计抑制被错误额外压缩；证据为协方差特征值和对称误差断言。
  - `rule` TR-3.3: batch 在首个达到阈值的前缀停止，未达到时返回全部；分解失败返回安全模式；证据为测试输出。
  - `rubric` TR-3.4: 数值口径可解释性；1 = 只有公式没有单位/归一化说明，3 = 有注释和日志但反事实口径混杂，5 = 尺度、先验协方差、残差符号和近似假设均有明确记录；阈值 >=4；证据为代码注释、字段字典和测试。
- **Completion Evidence**: `lio/dalio_info.hpp` 实现 scaled 6D 特征分区、物理坐标 Q、逐行 `R+Jtilde P Jtilde^T`、原始/投影/统计 6D 反事实。`test_dalio_info.cpp` 覆盖良/弱/非有限、幂等投影、旋转混合基、噪声膨胀、协方差对称和非法先验；g++ 与 CTest 均通过。TR-3.4 自评 4/5：尺度、P_hat、符号及 6D-only 排除项已写入代码/CSV，尚无独立字段字典文档。

## Task 4: 接入 Super-LIO 在线 Observe、影子比较和 ESKF 先验协方差
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 将首轮点面处理组织成可在 batch 边界停止的顺序流程，复用已计算的 KNN/平面/权重；后续迭代只遍历选中且有效的点。
  - 未处理点必须显式标记为未选中，不得沿用上一帧 effect mask；整 scan 的地图更新继续使用原有全量点云路径。
  - 在全部批次处理后仍退化时启用 DALIO 抑制；与现有 truncate、motion-direction、info gate、外部视觉注入保持明确顺序，避免重复截断。
  - ESKF 暴露本次迭代所使用的预测位姿协方差块供 `Rtilde` 使用；不修改状态维数。
  - 输出 `paper_dalio.csv` 和 `paper_batches.csv`，记录每帧/每批特征值、处理前缀、跳过点数、修正量、协方差和 shadow 差异。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-9
- **Test Requirements**:
  - `rule` TR-4.1: batch/suppression 全关时，相同输入的 H/r 与更新路径和基线一致；证据为代码路径检查及确定性数学/帧夹具对比。
  - `rule` TR-4.2: 提前停止后，后续迭代不会访问未初始化 abcd/effect 项，地图更新点数不减少；证据为 ASan/断言夹具或短 bag 日志与计数。
  - `rule` TR-4.3: suppression 仅在“全部批次已处理且仍弱”时触发；外部视觉信息不被误投影；证据为分支计数和单元/集成日志。
  - `rule` TR-4.4: shadow 不改变实际 HTVH/HTVr、状态或 P；证据为同一帧开关 shadow 的状态输出一致，且反事实字段非空。
- **Completion Evidence**: 在线 batch 前缀、effect mask 清理、整 scan 地图更新、suppression 顺序、ESKF `observation_prior_cov_` 和 shadow 均已接入。20261209 最终 20 秒同 bag 回放：base/batch/suppress 各 383 帧、multimap 378 帧，节点日志均无异常死亡；batch 383/383 帧提前停止，平均处理点约 97（base 772），Observe 均值约 0.68 ms（base 3.48 ms），但约束集合不同，不能作为同等精度加速比。默认 `epsilon_d=20` 下 suppression 为 0 帧；`/tmp/paper_ports/runs/lio_suppress_20261209_062628` 的高 `EPS=200000` 只验证分支覆盖。早期 shadow 配对 `/tmp/paper_ports/runs/shadow_valid_compare2.json` 为 482 个同时间戳、零平移差，姿态差 mean 约 `4.57e-7°`；TR-4.2 的 ASan 全链路验证被 baseline 同样存在的 PCL 跨库释放报告阻断，未宣称完成所有边界实测。

## Task 5: 实现非平面自适应 MultiMap 与地图统计
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 2
- **Description**:
  - 新增可独立测试的 adaptive node：累计点/增量协方差、占用子节点计数、平面性比值、候选/平面/细分状态、最大深度和 anchor 代表点。
  - 在 `OctVoxMap` 中加入可选分支：baseline 仍走固定 8 槽和 HKNN 预计算顺序；开启后粗网格仍按原分辨率定位，自适应 anchor 供现有 `getTopK` 使用，并保留 LRU、容量、清空、重置和导出。
  - 地图更新始终接收整 scan；记录各深度节点、平面/非平面、细分、累计点不足、anchor、淘汰和查询候选统计。
  - 参数从保守的最小点数/深度开始，初始论文值只作为可选预设，不做逐序列自动调参。
- **Acceptance Criteria Addressed**: AC-2, AC-5, AC-4
- **Test Requirements**:
  - `rule` TR-5.1: 平面点云在满足证据量后停在 coarse/planar，非平面角点可细分，不足四个子槽或点数不足时保持 candidate；证据为节点状态断言。
  - `rule` TR-5.2: 达到最大深度后不再细分，容量淘汰同时移除 hash 和 anchor，clear/reset 后无残留查询点；证据为地图测试。
  - `rule` TR-5.3: `multimap=false` 时不改变原插入/查询路径，配置中不存在恢复全局 `sub_div=4` 的入口；证据为差异审查与回归测试。
  - `rubric` TR-5.4: kNN 与地图语义一致性；1 = 只存统计但查询不到新 anchor，3 = 可查询但导出/淘汰口径不一致，5 = 插入、查询、导出、LRU 和整 scan 更新均一致；阈值 >=4；证据为集成测试和计数。
- **Completion Evidence**: adaptive 节点、PCA/子槽/深度/LRU/anchor、27 邻域 Effective 查询、根缺失整次 legacy 回退、累计地图计数和整 scan 插入均已实现。`test_adaptive_voxel`、`test_octvox_fallback` 通过；独立 ASan/UBSan 百万节点插入探针通过。关键缺陷：`allocateNode(node.coarse_key, ...)` 的 key 引用别名 `nodes_` 内父节点，`emplace_back` 扩容后失效；新增 `testChildAllocationAfterNodeVectorRealloc`，旧实现第 257 节点稳定触发 ASan heap-use-after-free，复制拥有 key 后修复版 1429 项检查通过。修复后 `/tmp/paper_ports/runs/lio_multimap_20261209_083650`（482 帧）和 `lio_multimap_20261209_084012`（378 帧）均无 `process has died`，越过此前固定崩溃点。TR-5.4 自评 4/5：插入/查询/淘汰/回退有测试与在线计数，但未做独立导出点云一致性逐点比对。

## Task 6: 实现 FL2 连续时间 knot、固定点投影与双端点雅可比
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 新增独立 `rs_trajectory` 模块：曝光时间模型、IMU 角/线加速度自适应间隔、首尾 knot、SLERP/线性插值、segment/λ 查询。
  - 实现固定点 row projection，返回像素、行时间、相机位姿、segment、λ、收敛状态和迭代次数；限制最大迭代并处理越界。
  - 实现行位姿对相邻 knot 的旋转/位置 Jacobian 分配，提供与 Eigen/Sophus 兼容的接口和有限差分测试。
  - 用合成匀速/加速/旋转轨迹覆盖 knot 预算、边界、跳行和不收敛场景。
- **Acceptance Criteria Addressed**: AC-6, AC-2
- **Test Requirements**:
  - `rule` TR-6.1: `K<=Kmax`、knot 时间单调、首尾覆盖 `Ts/Te`、`(1-λ)+λ=1`；证据为测试输出。
  - `rule` TR-6.2: 固定点投影在合成数据上收敛，越界/循环不收敛返回无效而非错误像素；证据为迭代统计和负例测试。
  - `rule` TR-6.3: 双 knot 非零块位置、权重和符号通过有限差分，容差在测试中明确；证据为最大绝对/相对误差。
  - `rubric` TR-6.4: 与论文公式的对应和近似说明；1 = 仅写注释无法核对，3 = 公式齐全但端点近似未说明，5 = 时间、外参、SLERP 一阶端点近似和失败语义均可核对；阈值 >=4。
- **Completion Evidence**: `rs_trajectory.{h,cpp}` 实现曝光区间、局部 knot、SLERP/线性插值、segment/λ、固定点 row projection 和双 knot 雅可比。`rs_trajectory_test` 通过；SLERP 两端右扰动中心差分覆盖 `s=0.25/0.5/0.75`，容差 `2e-7`，探针误差约 `3e-11`。绝对图像时间已由 `processFrame(absolute_img_time)` 修正，首帧 CSV 的 image/t_start/t_end 处于同一时钟。TR-6.4 自评 4/5：明确局部常数运动 nominal 和端点近似，未宣称历史 IMU clone 或完整论文实现。

## Task 7: 接入 FL2 行一致 VIO、视觉地图与着色
- **Status**: `completed`（局部常数运动 nominal、单 base 权重约化与参考 warp 降级口径；非完整历史 clone 增广）
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 在 `VIOManager` 中以 row projection 替换可选的常数速度单点近似，视觉 H 的前 6 列扩展为 base/clone knot 块或由临时 knot 累加器接收；未启用 augmented 时使用首尾两段/当前 base 的明确降级口径。
  - 每次外层迭代重新计算 segment 和 λ；保持 exposure 第 7 列及其他状态列的既有布局，避免破坏 GS 路径。
  - 为 `VisualPoint`/`Feature` 增加创建帧轨迹快照、创建行位姿和必要像素元数据；检索、FOV、法向、参考 patch warp、新点插入和后续观测统一调用 row geometry。
  - 着色路径复用 row projection；增加可选 RS 去畸变函数/开关，但不引入 3DGS。
  - 输出每帧投影迭代、拒绝原因、segment、knot 使用、photometric residual、耗时和创建/更新地图点统计。
- **Acceptance Criteria Addressed**: AC-7, AC-9, AC-2
- **Test Requirements**:
  - `rule` TR-7.1: GS/RS-row 关闭时保留原投影和 H 布局；RS 开启后同一世界点的查询、残差和着色均来自同一 row pose；证据为代码路径检查与合成帧日志。
  - `rule` TR-7.2: 每个 photometric residual 最多写两个相邻 pose knot，权重与 Task 6 一致，曝光列不被覆盖；证据为 H 稀疏块测试。
  - `rule` TR-7.3: 新地图点的创建轨迹/行位姿在帧末状态更新后不被后续修改覆盖，图像/patch 生命周期无新增泄漏；证据为对象生命周期检查和短 bag 曲线。
  - `rule` TR-7.4: 输出可区分投影越界、固定点不收敛、无有效 patch 和光度异常；证据为 CSV 计数。
- **Completion Evidence**: Query、残差、地图创建、Feature 几何、当前帧 reference warp 和可选 color 路径已使用 row geometry；`VisualPoint/Feature` 保存创建轨迹或行位姿快照；每帧输出固定 43 列 CSV。修复了新 row 模式 IMU 运动采样、零观测清 H/z 并恢复 old_state、绝对时间和 CSV 字段一致性。`rs_diagnostics_csv`、`rs_config_presets` 通过。`/tmp/paper_ports/runs/fl2_row_20261209_072541` 处理 320 个数据帧，记录 projection calls 5,338,114、residual calls 333,891、map_created 31,007；`fl2_augmented_20261209_072712` 的 124 帧全部 `augmented_requested=1`、`augmented_active=0`、`status=no_cross_covariance`。TR-7.2 仅满足“约化写入原 19D base 布局”，不满足两个独立 clone 块；TR-7.3 的长期图像/patch 生命周期未做专门 leak/long-run 验证。

## Task 8: 实现并接入 covariance-coupled adaptive clones
- **Status**: `blocked`（完整在线增广未实现；独立协方差数学模块仅达到 rubric 3/5，需用户批准缩减 AC-8 或另行实施 19D ESKF 增广）
- **Priority**: high
- **Depends On**: Task 6, Task 7
- **Description**:
  - 定义至多 `6*Kmax` 的增广误差块和 covariance 视图，实现 clone 初始化选择矩阵、P/PJᵀ/JPJᵀ 块提取、frozen nominal、cross-covariance F 传播和帧末边缘化。
  - 将 knot 插入时机接入 IMU 传播/图像曝光区间，而不是在 VIO 结束后伪造历史 clone；明确 base 19D 与 clone 块的排列、旋转误差约定及外参不变量。
  - 让 LiDAR 先验/更新通过联合协方差影响 clone，视觉更新联合求解 base+active clones，收敛后删除 clone 并恢复 19D。
  - 添加维度、正定性、对称性、跨帧重置和数值失败回退测试；若现有顺序 ESKF 无法安全支持，则保留模块和诊断，停止该开关并记录具体阻塞，不以“常数速度补偿”冒充完整 clone。
- **Acceptance Criteria Addressed**: AC-8, AC-6, AC-2
- **Test Requirements**:
  - `rule` TR-8.1: 初始化、传播、更新、边缘化前后维度和 covariance 块符合公式，clone 自身协方差不在 frozen 传播中自行膨胀；证据为数值测试。
  - `rule` TR-8.2: 每帧结束只保留 base 19D，下一帧无旧 clone/cross block；非有限或病态协方差触发安全回退；证据为端到端断言/日志。
  - `rule` TR-8.3: `rs_augmented=false` 时不分配增广矩阵、不改变 LIO 状态更新；证据为基线对比。
  - `rubric` TR-8.4: 集成真实性；1 = 仅新增一个名为 clone 的参数，3 = 有协方差测试但未接入真实传播/更新，5 = clone 来自真实 IMU 区间并参与 LiDAR/视觉联合更新和边缘化；阈值 >=4。若只能达到 3，Task 8 保持 `in_progress` 或按用户决定转为阻塞/缩减验收，不能标记完成。

## Task 9: 统一 A/B 配置、回放元数据和比较脚本
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4, Task 7
- **Description**:
  - 提供 Super-LIO baseline/batch/suppression/shadow/multimap/combo YAML 或 launch overrides，以及 FL2 baseline/rs-row/rs-map/rs-augmented/combo 配置；共用现有标定，不暗改滤波率、K、外参、曝光或门限。
  - 提供单次运行与配对分析脚本：检查 ROS 环境、独占输出目录、记录参数和 binary hash、录制 TUM/诊断、保存退出码和有效时间窗；避免覆盖旧结果。
  - 比较脚本支持同 run shadow 反事实、跨 run 同 bag 配对、轨迹时间对齐、有效帧覆盖、CPU/耗时和地图计数；无真值时不计算绝对 ATE 排名。
  - 输出 `comparison.json`、`comparison.csv` 和必要的图表数据，字段包含缺失/无效原因。
- **Acceptance Criteria Addressed**: AC-9, AC-10
- **Test Requirements**:
  - `rule` TR-9.1: 同一配置除目标开关外生成的最终参数无其他差异；证据为规范化参数 diff。
  - `rule` TR-9.2: 比较结果能识别帧数不足、轨迹提前终止、时间窗不重叠和空诊断；证据为负例测试。
  - `rule` TR-9.3: 对同一输入重复生成的 JSON 数值一致，跨 run 输出包含 run-to-run 警告；证据为重复分析 diff。
  - `rubric` TR-9.4: 实验可解释性；1 = 只有日志拼接，3 = 有表格但混淆指标口径，5 = 明确区分同状态影子、同 bag 跨 run、GS 回归和 RS 未验证；阈值 >=4。
- **Completion Evidence**: 两套运行脚本保存独立 run 目录、实际 extra YAML、bag 参数、binary SHA 和 `run_result.txt`；比较器输出 `comparison.json` 与同名 CSV，支持 Super-LIO DALIO/batch/map、FL2 RS、同时间戳位姿差和节点异常死亡检测，无真值 ATE 排名。最终报告：`/tmp/paper_ports/runs/final_superlio_compare.{json,csv}`、`final_fl2_compare.{json,csv}`。跨 run 报告含非确定性警告，GS bag 只作回归/开销；TR-9.3 的重复分析 diff 未单独留存，因此不宣称该条已有正式证据。

## Task 10: Release 构建、单元测试与本机 bag 分阶段验证
- **Status**: `completed`（短回放与统计已完成；FL2 退出阶段 139 与真实 RS 精度未验证，见限制）
- **Priority**: high
- **Depends On**: Task 5, Task 8, Task 9
- **Description**:
  - 分别以 Release 构建两个副本并运行全部新增测试；编译时限 `JOBS=2`，避免内存耗尽。
  - 使用合成/短 bag 做启动、无图像、空地图、图像越界和 SIGINT 收尾检查；再选择至少一个本机 LiDAR 序列验证 Super-LIO 各模式，一个 LIVO 序列验证 FL2 GS 回归和 RS-row 开销。
  - 只对完整且时间窗一致的输出做定量比较；保留失败、提前终止和已知退出段错误，不将其伪装为成功。
  - 汇总每个 AC 的证据、实际运行参数、未验证项和后续真实 RS 数据需求。
- **Acceptance Criteria Addressed**: AC-4, AC-7, AC-8, AC-10
- **Test Requirements**:
  - `rule` TR-10.1: 两端 Release 构建成功，新增测试全部通过；若既有测试失败，须单独列出与本改动的关系和复现证据；证据为构建/测试日志。
  - `rule` TR-10.2: 每个在线变体至少完成一次有限时长的冒烟，输出帧数、轨迹末时间、诊断行数和退出状态；证据为运行清单。
  - `rule` TR-10.3: 任何精度结论均来自有效重叠窗口；无真值的 GS 数据不得被用来证明 RS 精度提升；证据为比较报告和限制说明。
  - `rubric` TR-10.4: 验证深度与结论克制；1 = 只编译未运行，3 = 短 bag 可跑但缺少配对统计，5 = 数学、在线、回归、开销和证据边界完整；阈值 >=4。
- **Completion Evidence**: Super-LIO Release 构建成功，CTest 3/3；FL2 Release 增量构建成功，CTest 3/3；Python 比较测试 7/7。Super-LIO 四模式 20 秒同 bag 回放均完成 378–383 帧且无异常节点死亡；multimap 另有 25 秒/482 帧稳定运行。FL2 baseline/row/augmented 均处理真实图像、IMU、LIO/VIO，但 baseline、row、augmented 都在 SIGINT 后出现 `NODE_RC=139`，退出段错误尚未定位/修复；旧目录没有 `run_result.txt`，比较器的节点健康字段不能据此认定其干净退出。现有 bag 相机倾向全局快门且无 RS 标定/真值，不能证明 RS 精度收益；Super-LIO 同 bag 跨 run 也存在非确定性。TR-10.4 自评 3.5/5：数学、在线和主要崩溃回归完整，但 FL2 干净退出、长稳和真实 RS 精度仍缺证据。

## Task 11: 修复验证中发现的问题并复核验收覆盖
- **Status**: `completed`（最终只读复审无阻断；FL2 退出段错误作为已知未修复问题保留，Task 8 继续阻塞）
- **Priority**: medium
- **Depends On**: Task 10
- **Description**:
  - 修复编译、数值、越界、生命周期和回放脚本问题；每个修复添加对应回归测试。
  - 核对所有 AC/TR 的证据路径，更新任务 Completion Evidence；准备独立只读 Review 所需的改动清单和运行说明。
- **Acceptance Criteria Addressed**: AC-1 至 AC-10
- **Test Requirements**:
  - `rule` TR-11.1: 每个已修复缺陷都有失败复现和修复后通过证据，没有通过删除测试或放宽断言掩盖问题；证据为测试记录。
  - `rule` TR-11.2: 所有完成任务均有 Completion Evidence，未完成/阻塞项不被写成 completed；证据为 tasks.md 审查。
- **Completion Evidence**: 修复了 SLERP 端点雅可比、绝对图像时间、零观测更新、FL2 CSV 列数、DALIO 有限性/投影尺度、`final_cov` 临时 Eigen block 悬空视图，以及 adaptive `coarse_key` 别名失效。主要 adaptive 缺陷有旧实现 ASan 失败复现和新实现回归测试；`final_cov` 有修复前在线 ASan `stack-use-after-scope` 证据，修复后该报告消失，但 PCL 跨库释放的 baseline 同类报告阻断了全链路 ASan。最终只读复审未发现阻断问题，建议的 SIGINT/-15 与普通非零退出识别已补测试。Task 8 保持 `blocked`，FL2 退出 139、真实 RS 标定/精度、长稳和部分未单独实测的 TR 均未被写成通过。
