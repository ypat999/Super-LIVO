# FL2 LIO + A 与 FL2 VIO 差距分析及参数实验 - 需求规格

## Overview

- **Summary**: 基于 2026-12-07 之后的当前 D 代码，重新打通并测量 `FL2 LIO + A VisualPipeline`，在 Retail_Street 上进行少量有诊断依据的参数组；以同窗口的 `FL2 LIO + FL2 VIO` 为参照，解释两者在观测、深度、因子语义、图像时刻状态、轨迹修正和投影一致性上的差距。
- **Purpose**: 不把 `published/applied` 数量或最终 PCD 平均 RGB 当成画质/精度结论；找出 A 未形成有效视觉修正的具体环节，并给出可执行、可验证的改进优先级。
- **Target Users**: 从事 FL2/Super-LIO 组合、视觉因子、彩色建图和离线评价的研究者。

## Goals

1. 核对当前 D 的 `factor_time_mode=image`、图像时刻位姿历史、factor debug/trace 与最新 launch，不沿用旧版“0 因子/重复计数”结论。
2. 在同一 Retail Street 起播窗口、速率、标定、QoS 和 CPU 隔离条件下，取得 FL2 VIO 与 A 各组的可复现运行数据。
3. 建立 A 的完整漏斗：图像/位姿支持、KLT 跟踪、深度关联、有效约束、视觉接受、因子发布、FL2 图像时刻查找、接收/应用/拒绝和实际状态增量。
4. 对同一批 LioFrame 的本地点、同一批图像和同一相机模型做配对重投影/颜色一致性比较；区分轨迹变化、覆盖变化和点云地图变化。
5. 每次只根据上一组的主要拒绝原因调整一个变量，形成“现象—证据—参数/代码改进建议—停止条件”的结论。

## Non-Goals

- 不修改 FL2/Super-LIO 定位算法、A/B/C 主算法、共享消息 schema 或统一 factor 定义；若发现确定 bug，先保存证据并另请授权修复。
- 不做大规模网格搜索、跨窗口挑最优、无真值 ATE 排名或跨世界系直接比较绝对轨迹。
- 不通过同时放宽跟踪、深度、RMSE、条件数和新鲜度门限制造“accepted/applied 增长”。
- 不把 D 的 proxy VIO 称为与原生单体 FL2 VIO 完全等价；若引用原生结果必须单独标记。
- 不并行运行竞争同一 bag、CPU、ROS domain 或输出目录的实验，不清理其他 agent 的进程。

## Background & Context

- 2026-12-07 的 FL2 LIO + A 测试中，默认 `use_exposure_pose=true` 出现 0 因子；诊断配置 `use_exposure_pose=false`、`assist_degeneracy=0`、`high_degeneracy=1e-6` 后有 150 published、110 applied，但最终非配对 PCD 投影代理未改善。
- 更新的 `/tmp/unified_retail_fl2_fa_closed2/FA` 已有 227 published、177 applied，trace 全为 `rows=6/depth_source=none`；pre/post 路径长度约 30.3656/30.3660 m。该结果提示“位姿增量很小”可能比“完全没有因子”更关键，但仍需用当前代码复核。
- FL2 VIO 直接在其体素地图和光度 patch 上更新；A 使用 KLT 跟踪、LiDAR/世界云深度关联和自身视觉更新，再导出 6D pose delta。两者不是同一观测模型、地图或状态更新语义。
- D 当前默认 `split.factor_time_mode=image`、`max_pose_gap_s=0.25`，并有图像时刻位姿历史和 `factor_information_debug.csv`；这与旧版在 host 时刻直接评估因子的路径不同。
- 既有评价器支持逐帧 body 点、每帧 `T_il`、原图、pre/post/VIO 轨迹、共同 `(sequence, local_point_index, image_index)` 配对、留一视角残差和时间块 bootstrap。

## Functional Requirements

- **FR-1 当前基线与构建一致性**: 记录 source/构建时间或 hash、实际 launch 参数、overlay 和测试；若旧 overlay 不包含当前源码，先在独立输出构建目录重建相关包，不覆盖其他 agent 正在使用的安装。
- **FR-2 可复现实验执行**: 每组独立输出目录、ROS_DOMAIN_ID（≤232）、进程组、bag 窗口、速率、CPU 集合、QoS、manifest、节点日志和退出状态；启动前检查现存节点与资源。
- **FR-3 轨迹与逐帧观测录制**: 至少保存 A 组 pre/post TUM、FL2 VIO 组 pre/post/vio TUM、`/lio/fl2/frame` 紧凑点记录、factor trace/debug；VIO 组另存 `/vio/odom_lidar` 或明确标记实际话题语义。
- **FR-4 机制漏斗**: 从日志/CSV 量化视觉帧、接受/拒绝、约束数、published、host lookup 状态、used/rejected/outliers、信息矩阵/残差、applied/stale/future/dup 和实际 dx；缺失字段标 null。
- **FR-5 配对评价**: 对同一 scan 的相同本地点和图像分别替换轨迹，报告共同观测、覆盖、LOV/光度或 RGB 指标、逐 scan 差值和时间块置信区间；最终 PCD 只作补充。
- **FR-6 单变量参数实验**: 首轮比较当前图像时刻路径与 A 最新位姿兼容路径；后续仅针对首要瓶颈选择曝光/历史支持、特征跟踪、深度关联、重投影门控或因子信息权重中的一个变量。
- **FR-7 改进建议分级**: 将建议分为“参数可立即复核”“需改 D 因子/时基”“需改 A 深度/地图/观测模型”“需改 FL2 VIO 等价性”，每项附证据、预期作用、风险和最小验证实验。

## Non-Functional Requirements

- **NFR-1 证据可追溯**: 所有汇总数字可追溯到现存日志、CSV、TUM、NPZ/JSON 和输入 hash；历史 `/tmp` 结果若已消失，不得继续当作本轮证据。
- **NFR-2 安全与隔离**: 串行实验，只停止本轮 setsid 进程组；不使用全局 `pkill`，不触碰其他 FL2 节点，不覆盖已有输出。
- **NFR-3 不造假改善**: 无观测、无轨迹、位姿查询失败和空样本不得记为 0 误差；参数组若发散、覆盖显著下降或数据不完整，应标 blocked/failed 并停止该方向。
- **NFR-4 可复跑**: 运行和分析脚本随输出保存，包含命令、参数差异、评价口径与停止原因；仓库代码变更仅限必要的新增实验/分析脚本。
- **NFR-5 资源有界**: 控制 bag 窗口、点数采样、图像缓存和并行构建；不得为跑全量而导致 WSL 内存压力或影响其他长任务。

## Constraints

- **Runtime**: ROS 2 Humble；当前已有其他路径的 FL2 长任务，必须使用独立 domain 和 CPU，不保证独占整机。
- **Data**: `/home/ywj/slam_data/livo_bag/Retail_Street`；历史上从 bag 20 s 起播较稳定，后段存在发散记录，因此首轮固定前 20–50 s 的同一窗口。
- **Output**: `/home/ywj/slam_data/output/fl2_lio_a_vio_gap_20261208/`；大 PCD/NPZ/图像不写入 Git。
- **Workspace**: 根仓库和 D/A/FL2 均有其他未提交改动；不得回滚、暂存或提交他人代码。
- **Evaluation**: 无真值，不做未对齐 ATE 排名；路径长度、trajectory 行数和 applied 数只作健康/机制指标。

## Assumptions

- 本轮“FL2 VIO”指当前 D 的 `lio_source:=fl2 enable_fl2_vio:=true` 组合；它使用统一 LioFrame 和 cloud-proxy，不等同于完整原生 FL2 体素地图 VIO。若需要原生单体结论，另跑单独标记的基线。
- 现有 `record_lio_points.py`、`record_trajectory.py` 和 `color_accuracy_scan_multiview.py` 可复用；若路径或 schema 不兼容，只在输出目录的分析副本中做最小适配。
- A 的 `rows=6` pose delta 与 FL2 VIO 的直接光度更新是首要结构性差异假设，但需由当前 trace/debug 和配对指标验证，不能预设为唯一根因。

## Acceptance Criteria

### AC-1: 当前基线真实可比
- **Type**: `rule`
- **Given**: 当前工作树、构建产物和 Retail bag。
- **When**: 完成构建一致性检查并运行至少一组 FL2 VIO 与一组 FL2 LIO + A。
- **Then**: 两组使用相同 bag 窗口、速率、图像 offset、相机/外参和评价时间窗；保存参数、source/构建证据、节点状态和输出路径。
- **Pass Condition**: 至少一组 VIO 和一组 A 均有有效轨迹、逐帧记录与完整 manifest；若任一 blocked，明确缺失及解除条件，不伪造对照。
- **Evidence**: `manifest.json`、组目录、构建/测试日志、source hashes。

### AC-2: A 的失效/微弱环节可定位
- **Type**: `rule`
- **Given**: A 图像、LioFrame、视觉统计和 FL2 factor debug/trace。
- **When**: 汇总每个阶段的计数与拒绝原因。
- **Then**: 能区分“没有有效位姿”“跟踪不足”“深度不足”“RMSE/条件数/退化门控拒绝”“A 接受但未导出”“FL2 图像时刻 lookup 失败/stale/future/dup”“已应用但 dx 很小”。
- **Pass Condition**: 每个结论有具体日志/CSV 字段和样本数；缺失诊断标 null，不用 applied 数替代原因分析。
- **Evidence**: A stats、factor trace/debug、逐组 funnel JSON。

### AC-3: 参数实验有单变量因果边界
- **Type**: `rule`
- **Given**: 首轮基线暴露的主要瓶颈。
- **When**: 运行不超过 3 个有针对性的后续参数组。
- **Then**: 每组相对基线只改变一个主要变量，并记录是否达到预期阶段；不同时叠加多个放宽项。
- **Pass Condition**: 每组有独立配置 diff、结果和停止/继续决定；无依据的扫描项被取消并记录原因。
- **Evidence**: 参数 diff、运行日志、experiment matrix。

### AC-4: 同观测配对评价有效
- **Type**: `rule`
- **Given**: 相同 scan 的 body 点、每帧外参、原图和各轨迹。
- **When**: 对 A pre/post、VIO LIO/VIO 或明确指定的轨迹源运行共同键评价。
- **Then**: 样本以 `(sequence, local_point_index, image_index)` 精确配对，报告共同观测数、覆盖、拒绝计数、逐 scan 差和时间块不确定性。
- **Pass Condition**: 至少完成一组真实 A pre/post 或 A/VIO 同点集比较；若记录不满足共同键条件，则降级为机制/最终地图代理并明确不可排名。
- **Evidence**: 配对 NPZ/JSON、脚本命令、覆盖和 CI。

### AC-5: 差距解释与改进建议可信
- **Type**: `rubric`
- **Dimension**: 从现象到根因层级及改进建议的可验证性。
- **Scale**: 1–5；1=只比较 applied/PCD 或泛泛建议调权重；3=有分阶段计数和轨迹/颜色指标，能指出主要瓶颈但缺少配对或重复；5=机制漏斗、同观测配对、参数消融、覆盖/稳定性和结构差异共同支持结论，建议带最小验证实验与风险。
- **Pass Threshold**: >=4；若数据不足，标 evidence limited，不强行达到 4。
- **Evidence**: 最终结果报告、矩阵、配对统计、代表证据和独立 Review。

### AC-6: 运行边界与回归可审计
- **Type**: `rule`
- **Given**: 本轮所有实验和脚本。
- **When**: 核对进程清理、输出目录、代码 diff 和测试。
- **Then**: 未干扰其他进程，未覆盖旧结果，未提交/回滚他人改动；复用测试通过或明确列出未运行项。
- **Pass Condition**: 无未说明的算法源码修改；本轮新增/修改文件清单和退出状态完整，FL2 已知 SIGINT 问题单独记录。
- **Evidence**: 进程组日志、`git status`、测试日志、独立审查。

## Open Questions

- [x] 本轮参照使用 D proxy VIO 还是必须同时运行原生单体 FL2 VIO？已跑 D proxy；因 LIO 稀疏和覆盖不足标 degraded，未将其作为健康原生 VIO 精度基线，原生 FL2 留待健康输入下补测。
- [x] 当前 `factor_time_mode=image` 与 A 的图像时间戳是否已经正确对齐？A2 有 13 次 lookup 失败；A3 接受项 image-pose age 为 0 ms、仅 1 次失败。说明对齐可在可用历史点上工作，但稀疏区间仍是限制。
- [x] A 的 6D pose delta 信息权重和实际 dx 是否是主要限制？A2 修正过小；A3 放大 100 倍后修正可测但 LOV 轻微变差。结论：先验收缩是尺度因素之一，但不是唯一根因，应优先验证直接重投影观测。

---

# 阶段二：时基/诊断修复、A 重投影因子与复测 - 需求规格

## 阶段二 Overview

- **Summary**: 用户以“都做”批准继续执行第一阶段报告中的 P0/P1/P2 建议。本阶段在不改变默认行为的前提下，修复 A 纯因子路径的历史位姿与诊断参数接线，增加可选的 `KIND_REPROJECTION_M` 发布模式，完成“只发布不注入—图像时刻核验—小范围注入—同 scan 配对评价”，并在重投影仍无收益时依据逐帧证据检查深度/地图稳定性。
- **Purpose**: 验证“6D pose-delta 先验收缩不是唯一瓶颈，A 的真实像素—世界点观测能否被 FL2 接收并产生更合理修正”，同时补齐可量化的前端/深度/门控漏斗。
- **Target Users**: 同上一阶段；后续需要复现、审查或继续修改组合因子的研究者。

## 阶段二 Goals

1. 让 `a_export.pose_history_max_gap_s` 在 body-color 与普通因子路径都生效，让 `debug.enable/debug.visual` 在精简参数加载器中生效。
2. 对图像缺 pose、跟踪/深度不足、重投影块不足、质量门控拒绝、更新接受/拒绝和因子发布形成逐帧结构化记录。
3. 复用 `FactorSnapshot.observations` 与 `fromWorldObservations()`，以显式 `a_export.factor_mode=reprojection` 发布 A 世界点重投影因子；默认 `pose6d` 不变。
4. 固定并核验 `T_wl_raw/T_wl/T_lc`、曝光 stamp、观测 anchor、像素畸变模型、方差/权重、source、sequence 和 `only_source`，先 dry-run 再注入。
5. 在独立 overlay、domain、CPU 和新输出目录中串行复测，记录实际 LIO 健康度；若输入仍稀疏，明确标 degraded，不伪造“健康基线”。
6. 若重投影注入无收益或失败，按证据检查深度来源/冲突、地图点生命周期、KLT 锚点、外参和时间；只对已定位的确定性缺陷做最小修复，不做多阈值联合放宽。

## 阶段二 Non-Goals

- 不替换 FL2 VIO 的光度地图/19 维状态更新，不把 A 重投影称为与 FL2 VIO 等价。
- 不默认启用重投影、不默认修改 `factor_info_scale`、不把 A3 的 100 倍权重带入新基线。
- 不修改统一消息 schema，不移动世界点坐标系，不把 `T_wl` 与 `T_wi` 混用，不编造逐观测深度来源或 anchor 时间。
- 不进行无边界的权重/KLT/RMSE/condition/depth 网格搜索，不以 applied 数或路径长度宣称精度提升。
- 不停止、清理或覆盖其他 agent 正在运行的 B/FL2 实验，不回滚、提交或暂存其改动。
- 原生完整单体 FL2 VIO 只在现有未修改入口可直接运行时作为单独标记的补充基线；不为本阶段重写或集成第三套 VIO。

## 阶段二 Functional Requirements

- **FR2-1 版本与构建隔离**: 记录本次将修改文件的初始 hash、当前并发改动、编译器/依赖和 source/binary hash；在 `/tmp` 下新建独立 colcon overlay，只构建必要包，不覆盖 `/tmp/unified_abcd_ws` 或共享 `D/ws/install`。
- **FR2-2 时基与诊断**: 两种 exporter 分支读取同一 history gap；普通路径加载 debug 开关。诊断 CSV 至少包含 raw/exposure stamp、sequence、pose 是否可用、tracked/detected、valid depth 及来源、blocks/constraints、spread、RMSE、bias、condition、degeneracy、gate mode/reason、update accepted、snapshot obs 和发布结果。缺失字段留空并在 schema 中说明，不能把“未统计”写成 0。
- **FR2-3 重投影转换**: 每个有效观测保留 feature id、固定 `p_world`、原始 `uv`、variance、weight、valid；因子使用曝光时刻、LiDAR-body 约定、真实 `T_wl_raw/T_lc` 和 A 实际 K。source 使用独立 `a-world-points`，sequence 单调，factor header/image stamp/host stamp/lio sequence 语义与现有接收端一致。
- **FR2-4 安全发布与选择**: `pose6d` 为默认；`reprojection` 不发布 6D 因子。支持 `inject=false` 时仍可只发布/记录消息；launch 或运行脚本必须把 `split.only_source` 显式设为当前 source，避免被旧的 `a-pipeline-correction` 过滤。
- **FR2-5 在线核验与评价**: 先运行不注入组检查 obs、坐标重建、stamp 和 image lookup；再运行注入组记录 used/rejected/outliers、H/b/dx、applied 和轨迹稳定性。使用相同精确键 `(sequence, local_point_index, image_index)` 做 pre/post 配对 LOV/RGB、UV、逐 scan 与时间块 CI，并报告覆盖差异。
- **FR2-6 深度/地图后续**: 若重投影方向仍无统计可辨收益或出现大量 depth/reproj/outlier 拒绝，按诊断CSV和已有深度实现定位首要环节；只有发现可复现的确定性实现错误才修改 A，并先添加回归测试。若证据只支持参数/地图限制，则记录限制与下一步，不强行改算法。
- **FR2-7 文档**: 新输出目录保存 `stage2_results.md`、机器汇总、配置 diff、命令、测试与原始数据索引；在旧 `results.md` 末尾追加阶段二摘要和链接，保留第一阶段结论及历史边界。

## 阶段二 Constraints & Dependencies

- 原 Retail bag、相机 ROS/OpenCV YAML、FAST-Calib 外参、图像 offset 0.1 和评价器继续复用；新输出根目录为 `/home/ywj/slam_data/output/fl2_lio_a_reprojection_20261208/`，不得写入旧 runs 或覆盖旧分析。
- 工作区已有其他未提交修改；只允许编辑本任务明确涉及的 A `FactorSnapshot`/管线诊断、D A exporter/适配器测试、运行/分析脚本和本 spec。若必须修改 FL2 接收端，先证明现有接口无法实现并记录具体原因，保持默认行为不变。
- 实验串行，独立 ROS_DOMAIN_ID（≤232）和输出目录，只回收本轮进程组；启动前记录其他高负载进程。CPU 隔离不能保证独占，必须以实际 scan/image 间隔判断数据是否健康。
- 依赖现有 ROS 2 Humble、A/B/C 头文件和库、`/tmp/unified_abcd_ws` 中可用依赖；若并发构建导致依赖变化，使用冻结的 overlay 或明确 blocked，不覆盖他人安装。

## 阶段二 Acceptance Criteria

### AC-7: 时基与诊断接线可验证
- **Type**: `rule`
- **Given**: 普通因子路径与 body-color 路径的参数覆盖。
- **When**: 分别设置非默认 `a_export.pose_history_max_gap_s` 和 `debug.enable/debug.visual` 并运行配置级测试或短在线组。
- **Then**: 两条路径实际使用该 gap，debug 开关进入 A options；诊断 CSV 对 pose missing、质量门控和 update 结果有可解析记录。
- **Pass Condition**: 自动化测试或日志证明非默认值生效；至少一个真实 A 组生成逐帧 CSV，字段缺失有明确标记，A1 类拒绝可按 reason 计数。
- **Evidence**: 单元测试日志、启动参数/effective options、诊断 CSV 与 funnel JSON。

### AC-8: A 重投影消息语义正确且默认不回归
- **Type**: `rule`
- **Given**: 含非单位外参、非零 anchor/host stamp、不同 feature id 和无效观测的 A snapshot。
- **When**: 运行转换测试并检查至少一个真实 dry-run 因子。
- **Then**: kind/source/sequence/stamp/K/T_wl/T_lc/obs 字段逐项一致，世界点不被转换到错误坐标系，无效观测不变成有效约束；默认仍只发 `a-pipeline-correction` 6D。
- **Pass Condition**: 合成测试覆盖字段映射、无效/非有限值和默认模式；真实消息的观测数、曝光 stamp、`T_wl*T_lc` 投影与 A 快照一致，无 source 过滤错误。
- **Evidence**: `test_visual_adapters`/新增测试、dry-run factor dump 或 trace、坐标残差检查。

### AC-9: 在线实验能判断重投影是否值得继续
- **Type**: `rubric`
- **Dimension**: 从消息可用到宿主更新再到同观测收益的证据链与结论边界。
- **Scale**: 1–5；1=只报告 published/applied；3=有真实因子、宿主计数和 pre/post 轨迹但配对/覆盖不完整；5=有 dry-run 坐标核验、图像时刻/used/dx、稳定性、同点同图配对、块 CI、覆盖和与 6D 的单变量比较，并明确稀疏输入限制。
- **Pass Threshold**: >=4；若 LIO 输入仍稀疏或有效组样本不足，必须降级结论并标出未验证项，不能宣称精度提升或原生 VIO 优劣。
- **Evidence**: 新 runs、factor debug、诊断 CSV、配对 NPZ/JSON、`stage2_results.md` 和独立 Review。

### AC-10: 深度/地图后续由证据决定且不无界扫参
- **Type**: `rule`
- **Given**: 重投影组的逐帧 depth/reproj/outlier 统计。
- **When**: 判定其无收益、无法形成足够观测或存在确定性几何错误。
- **Then**: 输出各深度来源、有效深度、像素门限剔除、anchor/recent 缓存和地图新鲜度中可获得的证据；只实施一个已定位的最小修复，或记录“未发现可安全修改的确定性缺陷”的原因。
- **Pass Condition**: 没有同时放宽多个门限；若修改深度/地图代码，有失败回归测试、修复后测试和配对复测；若不修改，有明确证据和后续最小实验。
- **Evidence**: 诊断汇总、相关源码行、测试 diff、复测结果或 stop decision。

### AC-11: 回归、隔离和交付完整
- **Type**: `rule`
- **Given**: 阶段二代码、构建、实验和文档。
- **When**: 核对测试、进程、Git diff、source/binary hash 和结果数字。
- **Then**: 既有 A snapshot/VFA/split/color accuracy 测试按受影响范围通过；无残留本轮进程、无旧结果覆盖、无他人代码被回滚/提交；报告数字可追溯到现存文件。
- **Pass Condition**: 所有修改文件和未运行测试明确列出；独立 Review 的 actionable finding 已修复并复审，或因环境 blocked 如实记录。
- **Evidence**: 测试日志、manifest、`git diff --stat`、进程检查、结果 JSON、Review R2。

## 阶段二 Open Questions

- [ ] 当前其他 B/FL2 任务结束后，Retail 输入能否恢复到足以支持健康基线的 scan/image 帧率？以实际间隔为准，不预设能达到。
- [ ] A 的 `p_world` 在曝光时刻是否与接收端图像位姿、`T_lc` 和实际 K 完全一致？dry-run 必须先回答，不能由“消息字段齐全”推定。
- [ ] A 的观测 weight/Huber 与 FL2 接收端通用权重语义是否重复计算？先记录实际公式和 median weight；若需调整，单独作为一个变量，不与观测模型切换同时扫描。
- [ ] 重投影无改善时，主要问题是深度/地图、外参/时间还是 FL2 状态更新？若证据不足，保留为未决，不强行归因。

---

# 阶段三：复用 FL2 状态与几何信息、提升 A 有效更新覆盖 - 需求规格

## 阶段三 Overview

- **Summary**: 在不改 D 通用源码、launch、脚本和统一消息的前提下，盘点并复用 FL2 已经提供但 A 尚未消费的信息，优先解决图像时刻位姿覆盖与排队时效，其次解释“accepted 但 dx 极小”，再按来源检验深度/地图质量，最后形成 LIO-only、A6D、A reprojection 与可获得的 FL2 VIO/native parity 的同条件机制对照。
- **Purpose**: 把“FL2 LIO 比 Super-LIO 多出的状态与几何信息”转化为可审计的 A 输入或宿主更新依据，而不是盲目放大权重、放宽门限或直接照搬完整 VIO。
- **Target Users**: 继续维护 FL2 + A 组合、视觉深度关联、因子注入和彩色建图评价的研究者。

## 阶段三 Goals

1. 逐项区分“已有且可直接消费”“已有但语义/时间戳需核验”“仅 FL2 VIO 进程私有，必须 D 协调”的信息，禁止把未支持字段写成有效零值。
2. 核验并按需接入现有 `/LIVO2/imu_propagate` 高频 IMU 传播位姿及 `LioState.propagated_pose`，降低图像等待和 `future_pose_gap/interpolation_gap`，同时保持 T_wi/T_wl、外参、时间戳与回退语义正确。
3. 分别统计图像到达、A 排队/处理、快照发布、宿主接收、lookup、接受和提交延迟，判断覆盖损失来自位姿供给、A 计算、队列积压还是因子时效。
4. 利用 A 的 H/b/特征几何、FL2 已记录的 P0/H/b/dx 以及现有 `split.full_state_cross_coupling`，区分几何弱方向、先验过紧、信息 cap、状态耦合和实际求解/提交不一致。
5. 按 `local_map/sweep/recent_anchor` 分解深度缺失、外点、协方差/法向/地图新鲜度；只有定位到可复现的确定性缺陷时才实施一个最小修复。
6. 在同一 bag 段、速率、标定、评价键和资源约束下给出可比较的覆盖率、残差、dx、LOV、延迟和稳定性结果；明确是否值得进入 FL2 自身视觉地图/完整光度更新的下一架构阶段。

## 阶段三 Non-Goals

- 不修改 D 通用算法、源码、launch、脚本、parity 文件或统一消息 schema；只允许在实验 override 中使用 D 已有参数。确需 D 改动时，先提交独立协调项，不擅自实施。
- 不修改 B/C 方案、Super-LIO 通用 ESKF、共享深度/颜色评价器；A 专用 exporter、adapter、A pipeline 及其测试可以修改。
- 不默认开启 IMU 传播、全状态耦合、协方差加权或新的门限；只有对应假设通过回归和同窗口验证后才考虑更改推荐配置。
- 不增大 `factor_info_scale`，不同时放宽 depth/search/KLT/RMSE/condition/max age，不做无界参数网格。
- 不把高频传播位姿当作新的真值或精度来源，不把 `published/accepted`、轨迹长度、单次轨迹差当作 ATE/颜色精度。
- 不重写或集成第三套完整 VIO；原生单体 FL2 VIO 只有在现有入口可运行时才作为单独标记的补充基线。

## 阶段三 Functional Requirements

- **FR3-1 信息清单与来源**: 对速度、bias、重力、完整/位姿协方差、传播位姿、曝光/扫描时间、点法向/点协方差/body covariance、退化签名、VIO 特征/地图/光度残差和 HTVH 等逐项记录 producer、topic/字段、时间语义、当前是否被 A 消费及使用风险；进程内私有信息必须标明 D 协调边界。
- **FR3-2 位姿来源与顺序**: 新位姿源必须明确 T_wi 或 T_wl、时间戳、原始/传播/更新后语义和有效性；LIO 后验与 IMU 传播样本不得因乱序覆盖最新水位，不得用旧样本冒充曝光时刻后验。缺失或失效时回退原 LIO 历史路径并记录原因。
- **FR3-3 时效漏斗**: 至少分别记录输入图像数、去抽帧/排队丢弃数、获得有效曝光位姿数、跟踪/深度/门控通过数、A 发布数、宿主 received/lookup/accepted/stale/future/duplicate 和实际提交数；能按曝光 stamp 关联端到端延迟。未测量字段留空。
- **FR3-4 更新可观测性**: 对同一批因子保留 A 侧 H 特征值/范数或秩代理、b、有效观测分布和 dx，以及宿主已有 P0、H_host/b_host、预测 delta、实际 dx、迭代和协方差证据；按时间戳而非序号关联。
- **FR3-5 点元数据与深度来源**: 在不改变默认深度关联结果的前提下，尽量把 `LioPoint` 的 normal/covariance/body covariance、帧序号/时间与 A 的深度来源关联；点数组与 cloud 顺序或数量不一致时不得强行配对。地图年龄不可得时明确标 null，不编造。
- **FR3-6 受控实验与停止**: 每个代码变化先有合成/单元回归，再串行在线验证；每轮只改变一个主要变量。若样本稀疏、节点异常或输入不健康，结果标 degraded/blocked，不用更多调参掩盖。

## 阶段三 Constraints & Dependencies

- 沿用 Retail_Street start=20 s、40 s 窗口、相同图像 offset/相机/外参、rate=0.5 和既有 CPU 隔离；若机器上其他任务导致输入稀疏，如实记录，不清理其他 Agent 进程。
- 新输出根为 `/home/ywj/slam_data/output/fl2_a_stage3_20261210/`，不得覆盖阶段一/二结果；实验串行、独立 domain（≤232）和输出目录。
- 当前 D generic parity overlay 与 A/VFA 独立 overlay 继续作为构建基础；每次重建记录 source/binary hash，禁止复用旧冻结头/库后推断当前行为。
- `/LIVO2/imu_propagate` 依赖 `uav.imu_rate_odom` 等现有开关和实际 IMU 输出；`state.propagated_pose` 与 `image_cut_time` 的同刻/前后验语义必须先核验，不能仅凭字段名插入同一条历史。
- 现有 `split.full_state_cross_coupling` 只在其测试和状态语义允许时作为实验变量；若需要修改 D 才能导出宿主 H 特征值或视觉地图，则单列为协调需求。
- 无真值时继续禁止跨世界系 ATE 排名和跨 run 绝对 LOV 排名。

## 阶段三 Acceptance Criteria

### AC-12: FL2 信息清单与实际消费边界可追溯
- **Type**: `rule`
- **Given**: 当前 FL2 消息、frame bridge、原生 VIO/LIO 实现和 A 输入代码。
- **When**: 形成阶段三信息清单并抽查运行时话题/字段。
- **Then**: 每类信息都有准确源码位置或实际 topic、时间/坐标系/前后验语义、当前消费状态和可使用方式；D proxy 与原生 VIO 私有数据分开，未知项标 unknown。
- **Pass Condition**: 至少覆盖传播位姿、速度/bias/重力、协方差、点法向/方差、退化、VIO 视觉地图/残差六类；不得把不可用字段当成有效零值，D 协调项有明确接口缺口。
- **Evidence**: 阶段三结果文档的信息矩阵、源码行号、topic/参数日志或 null 标记。

### AC-13: 图像位姿与端到端覆盖瓶颈得到验证
- **Type**: `rule`
- **Given**: 相同 bag 段的原 LIO 位姿路径与可选 IMU 传播路径。
- **When**: 完成单元测试和至少一组可解析的在线 A/B；若输入允许，再验证宿主 lookup/注入。
- **Then**: 能按同一曝光 stamp 比较位姿来源、覆盖、等待/处理/因子年龄和拒绝原因；T_wi→T_wl、乱序/重复/陈旧样本及回退均正确。
- **Pass Condition**: 新路径有非单位 T_il、乱序/陈旧/缺失测试；在线数据能判断传播信息是否降低 pose-gap 和端到端丢失，且未把回退/空样本记成成功。若高频 topic 不存在，明确 blocked/degraded 并保留可用的 `propagated_pose` 语义核验结果，不伪造改善。
- **Evidence**: 测试日志、位姿/延迟 CSV、A/B manifest、coverage 与残差对比。

### AC-14: 小 dx 的主要原因可被证据区分
- **Type**: `rule`
- **Given**: 已发布并由宿主处理的重投影/6D 因子。
- **When**: 关联 A 几何信息与宿主 P0/H/b/dx/迭代/协方差诊断，并在证据支持时试验现有全状态耦合开关。
- **Then**: 能区分观测几何弱/退化、像素残差或权重小、P0 先验过紧、信息 cap、pose-only 截断、线性化/求解异常和实际提交限幅；每项结论有样本数和数值依据。
- **Pass Condition**: 至少对有效 accepted 帧给出 H 尺度/特征或秩代理、P0、预测与实际 dx、b·dx/dxᵀHdx 的可获得统计；缺失项标 null。未通过证据不得归因于“权重太小”，也不得增大 info scale。若测试 full-state，仅改变该变量并报告速度/bias/重力 dx 与稳定性。
- **Evidence**: 关联分析 JSON/CSV、宿主 factor debug、测试和可选 A/B 结果。

### AC-15: 深度/地图元数据或确定性修复有明确结论
- **Type**: `rule`
- **Given**: 同一批 tracked/depth/candidate/outlier/block 及 LioPoint 元数据。
- **When**: 分来源统计深度缺失、外点、协方差/法向和缓存年龄，并审查对应关联实现。
- **Then**: 能说明损失主要来自无几何、前后景/深度不一致、陈旧锚点、错误关联还是像素外点；元数据数量/顺序不一致时安全降级。
- **Pass Condition**: 来源分层计数可追溯且未知年龄/方差不写 0；最多实施一个有失败回归的最小确定性修复，并做同窗口复测，或明确“未发现可安全修改的确定性缺陷”及理由。不得联合放宽多个门限。
- **Evidence**: 分来源统计、相关测试 diff 或 stop decision、复测结果。

### AC-16: 同条件对照能支持后续架构决策
- **Type**: `rubric`
- **Dimension**: 对照完整性、结论边界与架构建议可执行性。
- **Scale**: 1–5；1=只比较 accepted/轨迹长度并直接宣称 VIO 优劣；3=有同窗口 pre/post、覆盖率和配对 LOV，但跨 run 比较口径仍混乱；5=同 bag/速率/标定/评价键，清楚区分 run 内 pre/post、跨组覆盖与状态分叉，包含 LIO-only/A6D/A-reproj 和可获得的 FL2 VIO/native parity，并据此给出复用现有信息、修 FL2 接口或进入完整视觉地图/光度更新的 go/no-go 条件。
- **Pass Threshold**: >=4；若 VIO 或健康输入不可用，可标 evidence-limited，但必须明确缺失对照，不得给原生 VIO 精度排名。
- **Evidence**: 配对 JSON、逐 scan/块 CI、覆盖率/延迟/稳定性表、阶段三结果文档和独立 Review。

### AC-17: 阶段三回归、隔离与交付可审计
- **Type**: `rule`
- **Given**: 阶段三代码、实验、结果和工作区 diff。
- **When**: 构建受影响包、运行相关 A/VFA/D 只读测试并核对进程、输出与 hash。
- **Then**: 默认行为有回归保护；未修改 D 通用文件、统一消息、他人代码，未回滚/暂存/提交；实验串行且只回收本轮进程；所有关键数字可追溯到现存文件。
- **Pass Condition**: 相关测试通过或明确列出 blocked/未运行项；新输出未覆盖旧结果；D 协调需求（如有）单独保存并包含证据、接口建议、风险和最小验收；独立 Review R4 无遗留 actionable finding。
- **Evidence**: 测试日志、source/binary hash、git status/diff、manifest、进程检查、结果 JSON 和 review.md。

## 阶段三 Open Questions

- [ ] `/LIVO2/imu_propagate` 在当前 Retail 回放中的实际频率、覆盖、坐标系和时间戳是否满足曝光时刻插值？若不满足，是否只能由 D 在图像时刻直接导出 IMU 传播状态？
- [ ] `state.propagated_pose` 是否确为 `image_cut_time` 的 pre-LIO 状态，能否与 post-LIO 同 timestamp 共存而不污染历史？未核实前不得直接替换后验。
- [ ] 当前小 dx 主要由 P0/信息尺度、弱几何还是 pose-only 截断造成？现有 `full_state_cross_coupling` 是否会产生可测且安全的速度/bias/重力修正？
- [ ] `frame.points` 与 `world_cloud` 是否逐点同序，normal/covariance 的有效比例和实际量级如何？不能假定每个点都有有效元数据。
- [ ] FL2 VIO 的特征点、视觉地图、patch 光度残差和 H 是否有稳定的进程内钩子或消息可复用？若没有，D 协调的最小只读导出是什么？

