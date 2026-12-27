# B-Lite 彩色点云地图光度/几何 ESKF - 需求与验收

## Overview
- **Summary**: 按用户原始架构实现：Super-LIO 是唯一主干和导航状态；彩色点云地图是视觉观测载体；当前图像与固定地图进行光度/几何匹配；残差、Jacobian 和噪声直接进入同一个 Super-LIO ESKF。
- **Purpose**: 纠正“当前只有 KLT-最近点重投影，却把 RGB 仅用于 PCD 上色”的实现偏差，补齐跨帧局部归位所需的光度观测链路。
- **Target Users**: Super-LIVO 算法调试与彩色地图重建人员。

## Goals
- 从已经完成的历史扫描建立有界、固定世界坐标的彩色/灰度 Patch 地图；当前帧只观测此前帧建立的地图，避免自拟合。
- 同时支持几何 2D–3D 重投影约束和直接灰度 Patch 光度约束，统一构造 `r/H/R` 并更新同一 ESKF。
- 明确图像时刻 source pose、host pose、固定相对运动和 map epoch；地图重置后代际不匹配必须失效。
- 保留完整彩色 PCD 输出规则：不体素降采样、不空间合并、不去重；视觉内部选点不得伪装成 PCD 后处理。
- 用训练/留出、跨帧和完整序列证据判断机制是否有效，不能把训练 cost 下降直接写成精度提升。

## Non-Goals
- 不做回环检测、全局 PGO、全局 BA、历史状态克隆、滑窗或 MSCKF。
- 不做照片级 mesh/surfel/纹理烘焙，不删除 PCD 中的跨帧重复源点。
- 不把颜色均值、多帧 medoid 或在线 KNN 颜色融合引入本次状态估计。
- 不修改 A/C/旧 B 估计器、FL2 主算法或无关 E 模块。
- 不在无真值、无同口径对照时宣称 ATE/RPE 改善或超越 FL2。

## Background & Context
- 用户明确提出：“以 Super-LIO 为主干，以彩色点云地图为视觉观测载体，通过图像与地图的光度/几何匹配产生约束，再将约束直接更新到 ESKF。”
- 原 B-Lite 规划已有固定地图观测与 B3 Patch 光度约束，但当前代码只实现 KLT 像素到当前扫描最近点的 2D–3D 重投影；RGB 仅在 `addDense()` 中用于 PCD。
- 2026-12-15 的双线性采样和同扫描深度检查只改变 PCD 颜色，不是光度 ESKF。逐帧 6D 几何位姿探针的留出误差恶化，不能替代彩色地图光度模型。
- E Task 8 的多帧光度 BA 是另一项 pending 工作；本需求只做 B-Lite 当前状态的直接 ESKF 观测，不借道 BA。

## Functional Requirements
- **FR-1 彩色地图载体**: 每个地图项包含固定 `p_w`、map epoch、来源帧、参考 RGB 和灰度 Patch；只从已经结束的 LIO 帧添加，当前帧添加的项不得被同帧观测。
- **FR-2 光度匹配**: 将地图 Patch 中心及邻域投影到当前已去畸变灰度图，使用双线性灰度和空间导数；首版采用小平移 Patch，不声称完整透视/平面 warp。
- **FR-3 曝光处理**: 可在首帧线性化时估计并冻结每帧 gain/bias，后续 ESKF 迭代使用同一组参数；gain/bias 不是 ESKF 状态，不参与轨迹更新。
- **FR-4 几何并行**: 保留现有 KLT–LiDAR 几何重投影观测；光度与几何块在同一更新器中组装，允许其中一种模态因有效块不足而缺席，但不得让光度失败静默破坏既有几何路径。
- **FR-5 ESKF 数学**: 统一采用 `r=z-h(x)`、`H=∂h/∂δx`，右乘 body 旋转误差和世界平移；光度像素导数经投影 Jacobian、相对运动变换映射到 18 维状态。
- **FR-6 安全与审计**: 检查深度、图像边界、Patch 完整覆盖、有限值、噪声协方差、Patch RMS、map epoch 和状态时间；输出光度地图项数、有效/拒绝数、gain/bias、初始/最终 cost 与逐 Patch 审计。
- **FR-7 可回退**: `visual_lite.photometric_enabled` 可关闭并恢复原几何行为；地图容量、距离、Patch 半径、噪声和 RMS 上限均有显式配置。关闭时不改变原观测、轨迹或 PCD 几何。
- **FR-8 输出**: 每次完整 LIVO 实验仍输出全量 XYZRGBA PCD、alpha=255 视图、配置、哈希、轨迹 gap、点数和颜色审计。

## Non-Functional Requirements
- **NFR-1 数值正确性**: 光度 `H` 与固定 gain/bias 下的数值差分一致；投影、相对运动、18 维列序和残差符号有回归测试。
- **NFR-2 可复现性**: 离线 SHADOW 与对应纯几何基线的 TUM/XYZ 一致；ON 必须能从审计区分几何与光度贡献，失败时回滚本帧更新。
- **NFR-3 有界资源**: 地图点数和单帧候选数有界，淘汰只影响视觉内部地图，不影响已输出的全量 PCD。
- **NFR-4 范围控制**: 不改 Super-LIO 主更新、地图插入顺序或 ESKF 状态维度；仅使用现有钩子和只读接口。

## Constraints
- **Technical**: C++17、Eigen、OpenCV、ROS 2 Humble；沿用 `PostDeltaExternalObserve()` 和 `UpdateObserveFull()`。
- **Coordinates**: `p_c=R_bc^T(p_b-t_bc)`；`p_w` 在插入后固定；source pose 与 host pose 通过首帧固定相对运动联动。
- **Data**: Bright 使用 1280×1024、K 不缩放；Retail 使用 640×512、K 缩放 0.5，并保留第 436 帧 offset 窄修复记录。
- **Process**: 不终止并行 A/relay；不 clean/revert、不 commit/stage；不覆盖旧 run；复杂命令经 `/tmp` 脚本执行。
- **Evidence**: 20/40 秒只能作为短窗；完整结论必须来自完整序列。训练 cost 下降不等于留出泛化或 ATE 改善。

## Assumptions
- 第一版假设局部 Patch 在相邻视角下可用平移近似；大视角、强透视、遮挡和曝光变化可能导致拒绝，不预先声称已解决。
- 历史轨迹产生的地图可能存在局部不一致；固定地图和 map epoch 只能隔离重置，不能自动证明地图颜色/几何正确。
- 地图点的 `Σ_world` 使用现有显式保守模型；跨帧重复点的相关性未完整建模，因此 NIS 不是严格全局联合 NIS。

## Acceptance Criteria

### AC-1: 地图来源与代际契约
- **Type**: `rule`
- **Given**: 连续两帧图像和当前扫描。
- **When**: 第 N 帧完成观测后建立地图，第 N+1 帧使用地图，并模拟 map epoch 改变。
- **Then**: 第 N 帧不能观测自己新建的地图项；第 N+1 帧可使用固定 `p_w` 和参考 Patch；epoch 改变后旧项全部失效。
- **Pass Condition**: 单元/集成测试与在线审计的 `source_frame < observed_frame`、`map_epoch` 一致；重置后地图清空。
- **Evidence**: `test_photometric`、地图存储测试、运行 `photometric_observations.csv` 和计数。

### AC-2: 光度 Jacobian 与更新符号
- **Type**: `rule`
- **Given**: 非恒定灰度图、固定三维地图点、gain/bias 和合法 source/host 位姿。
- **When**: 对旋转和平移误差做中心数值差分。
- **Then**: 解析光度残差/Jacobian 与有限差分一致，小扰动一次 ESKF 更新后光度残差下降。
- **Pass Condition**: 6 个位姿方向及至少一个完整 Patch 的最大相对误差 < 1e-5（近零分量使用绝对误差 < 1e-5 灰度/状态单位）；真实 ESKF 合成扰动测试通过且无协方差异常。
- **Evidence**: CTest 输出、有限差分结果和 ESKF 更新前后审计。

### AC-3: 几何与光度统一更新及回退
- **Type**: `rule`
- **Given**: 同时存在几何和光度有效块、仅光度块、关闭光度三种配置。
- **When**: 调用更新器。
- **Then**: 所有块进入同一 `H/r/R` 和 ESKF 回调；关闭光度后与原几何结果一致；仅光度块可独立更新；非有限/越界/高 RMS Patch 被计数并拒绝。
- **Pass Condition**: 块维度、接受/拒绝计数和更新结果符合测试；关闭光度的既有 CTest 全部通过。
- **Evidence**: `test_eskf_update`、`test_photometric`、CTest 和帧审计。

### AC-4: SHADOW/ON 与轨迹安全
- **Type**: `rule`
- **Given**: Bright 同一段离线数据、同一二进制和配置。
- **When**: 分别运行 SHADOW 与 ON，并在 ON 中注入失败或代价上升。
- **Then**: SHADOW 不修改 ESKF/TUM/XYZ；ON 的实际更新、回滚和光度 cost 可追溯，失败帧不留下部分状态。
- **Pass Condition**: SHADOW 与基线 TUM/XYZ 逐位一致；ON 有 `APPLIED` 或明确拒绝/回滚记录；故障注入通过。
- **Evidence**: `geometry_comparison.json`、TUM 哈希、summary/states CSV、故障测试。

### AC-5: 完整数据与 PCD 契约
- **Type**: `rule`
- **Given**: Bright 和 Retail 完整 bag。
- **When**: 运行完整 SHADOW（若 ON 稳定，再补完整 ON）并导出 alpha=255 视图。
- **Then**: 轨迹覆盖、扫描数、点数、PCD 载荷、alpha 计数和颜色审计完整；无体素化、空间合并/去重。
- **Pass Condition**: 两袋 `run_audit.json=PASS`，最大轨迹 gap 有解释，源 PCD 点数等于 dense 点数，视图记录与源中 alpha=255 序列逐字节一致。
- **Evidence**: 新 run 目录、`recording_complete.json`、`color_view_audit.json`、SHA-256 和汇总 JSON。

### AC-6: 效果表述与跨帧局限
- **Type**: `rubric`
- **Dimension**: 证据与结论边界
- **Scale**: 1-5
- **Anchors**: 1 = 以训练 cost 下降宣称轨迹/颜色精度提升；3 = 报告机制结果但缺少留出或失败分类；5 = 分开报告训练/留出、跨帧覆盖、拒绝原因、轨迹变化和无真值限制，不做无依据精度宣称。
- **Pass Threshold**: >= 4
- **Evidence**: 汇总报告、固定留出帧/像素评价（如可执行）、完整序列结果和独立审查。

## Open Questions
- 第一版不估计相机外参、图像时间偏移、rolling shutter 或三维地图点颜色不确定度的完整相关性；若这些是主要误差，RMS/留出结果会显示局限，但不在本次暗中扩参。
- 是否需要透视 warp、局部平面或曝光空间模型，由第一版失败分类和留出结果决定，不预先实现。
