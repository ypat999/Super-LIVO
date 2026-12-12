# A 图像链路与 Super-LIO / FL2 LIO 分组组合测试 - 需求规格

## Overview
- **Summary**: 在 `solution_a_lightweight/super_livo_visual_a` 内新增独立适配与实验启动能力，使 A 的 KLT、LiDAR 深度关联、重投影约束和可选彩色链路能够分别消费 Super-LIO 与 FAST-LIVO2（FL2）的统一 `LioFrame`，并把视觉观测/6D 修正接入对应宿主做分组测试。
- **Purpose**: 区分“LIO 位姿/点云供给”“A 图像前端”“视觉因子回注”三层变量，形成可复现的组合矩阵，避免继续用单一单体结果猜测重影和视觉收益。
- **Target Users**: 本仓库算法实验与评测人员。

## Goals
- 同一 A 图像宿主可切换 `lio_source=superlio|fl2`，不修改 D 的拆分包、消息、launch 或 FL2 算法源码。
- 支持原始 LIO 与 A 视觉修正后的输出对照；记录时间域、外参、frame 约定、队列丢弃、深度关联和有效观测。
- Super-LIO 回注复用 D 现有 `super_lio_split_bridge`，A 侧提供符合其 schema 的视觉因子。
- FL2 回注在 A 文件夹内通过独立“修正帧桥”实现：缓存原始 `LioFrame`，消费 A 的 6D 位姿修正，发布同时间戳的修正帧给未修改的 `fl2_vio_node`。
- 用 Retail 短窗完成四组 LIO×图像冒烟及可行的回注验证，输出可比较的 manifest、日志和统计。

## Non-Goals
- 不修改 Super-LIO/ESKF、FL2 LIO/VIO、D 的 `ws_src`、消息定义或现有 `run_isolated.sh`。
- 不实现 FL2 完整 19 维 ESKF 视觉更新，不把 6D 修正帧桥宣称为与原 FL2 光度紧耦合等价。
- 不做回环、位姿图、全局 BA、跨时刻关键帧地图或 Super-LIVO 轨迹默认行为变更。
- 不在本轮承诺改善重影、定位精度或实时性能；冒烟通过不等于精度结论。
- 不并行启动多个会竞争同一 bag、ROS domain、CPU 或输出目录的实验。

## Background & Context
- D 已提供 `fast_livo_split_msgs/LioFrame`、`VisualFactor`、Super-LIO 进程内桥和 FL2 split VIO。
- D 的 `a_odom_factor_exporter` 只把 A 的修正 odom 转成 6D delta，未复用 A 图像前端；B 已有独立 pipeline exporter 可借鉴输入转换。
- 当前 `fl2_vio_node` 没有 `VisualFactor` 订阅；Super-LIO 桥有因子订阅、schema/body_frame/时效检查和注入路径。
- A `VisualPipeline` 的 `submitOdom/submitWorldCloud/submitBodyCloud/submitImage` 可复用，但缺少逐帧视觉观测快照回调。
- Retail 标定：640×512，fx=646.78472，fy=646.65775，cx=313.456795，cy=261.399612；既有 A `Rcl/Pcl` 语义为 `p_cam=Rcl*p_l+p_cl`。
- FL2 原生 `_state` 为 T_wi，`state.lidar_pose` 为 T_wl；Super-LIO 桥默认 `split.super_state_pose_is=lidar`，其 `state.odom` 为 T_wi、`lidar_pose` 为 T_wl。

## Functional Requirements
- **FR-1 独立 A 图像宿主**: 新增可执行节点，订阅原始图像、`LioFrame` 和可选 body/world cloud；调用 A 现有算法库。默认不启动彩色地图落盘，避免冒烟产生大图。
- **FR-2 显式坐标与时间**: 按 `state.lidar_pose` 读取 T_wl，按 `state.extrinsic_il` 仅处理 T_wi/T_wl 转换；图像时间使用原始 header + 可配置 offset。不得把 `scan_end` 无条件当作图像曝光时刻。
- **FR-3 视觉观测导出**: 增加默认关闭的 A 逐帧观测回调/快照，至少包含图像时间、T_wl/T_lc、内参、feature id、固定世界点、uv、weight、variance、valid 和质量；发布符合 `VisualFactor` schema v2 的 m 维因子。
- **FR-4 6D 修正兼容**: 保留 A 现有 `takeCorrection`/odom 输出路径；可选择发布 6D delta，供现有 Super-LIO 桥消费。m 维观测与 6D delta 的 sequence、stamp、body_frame 不得混用。
- **FR-5 Super-LIO 组合**: A 侧 launch/脚本能启动或连接 Super-LIO 桥、A 图像宿主和可选因子导出；`split.inject` 默认 false，只有显式开启才回注。
- **FR-6 FL2 修正帧桥**: A 内新增独立节点，订阅原始 FL2 帧和 A 6D 因子；仅在时间匹配、body_frame 正确、数值有限、信息矩阵/限幅合格时，对目标帧施加世界左乘修正并重算 `lidar_pose/propagated_pose/odom` 位姿字段。速度、bias、重力、协方差、点云和图像时间保持来源值，禁止伪造 full-state。
- **FR-7 分组运行与隔离**: A 内提供矩阵运行入口，至少支持 `superlio|fl2` × `image=none|a`，并可选择 `inject=false|true`；每组独立 ROS domain、输出目录和 PID 清理，不使用全局 pkill。
- **FR-8 可观测性**: 每组记录 frames、images、pose lookup 成败、world/body points、tracked/depth/valid observations、factor published/rejected/stale、桥 applied/rejected、退出码和关键外参/时间参数。
- **FR-9 默认行为不变**: 原 `visual_a_app`、默认 YAML 和 production 输出路径不启用新导出/回注；普通构建不依赖 `fast_livo_split_msgs`，只有显式打开组合适配选项时才编译。

## Non-Functional Requirements
- **NFR-1 隔离性**: 所有新增适配源码、配置、launch、脚本和测试位于 `solution_a_lightweight` 与本 spec 目录；不得编辑 D 的 `ws_src`。
- **NFR-2 可复现性**: 每次运行保存 manifest（bag、rate、窗口、domain、LIO/image/inject 组合、参数文件 SHA、构建版本）和日志路径。
- **NFR-3 失败安全**: 无有效位姿、错误 body_frame、过期/未来因子、非有限数值或超限时跳过并计数，不得回退为单位矩阵或把旧因子钳到新帧。
- **NFR-4 构建安全**: 普通系统 OpenCV 构建保持可用；组合适配作为可选 ament 组件，D 消息缺失时明确关闭而非使原 A 构建失败。
- **NFR-5 性能可测**: 记录 A 图像 worker 排队/丢弃和处理耗时；不为冒烟默认开启 SURF、彩色 PCD 或额外全量复制。

## Constraints
- **Technical**: ROS 2 Humble、C++17、Eigen、OpenCV、PCL、现有 Super-LIO 冻结库；D 工作区需提供 `fast_livo_split_msgs` 和 `fast_livo_split_types`。
- **Business**: 其他 agent 可能正在修改 D，禁止覆盖、格式化或回滚其改动；只读取已安装接口。
- **Dependencies**: `solution_d_fastlivo2/ws/install`、Super-LIO install、系统 OpenCV、Retail bag 与既有 QoS override。
- **Runtime**: WSL、CPU 8–13、独立 ROS domain ≤232；回放可能延迟，需以首帧和日志为准，不能用播放进程退出码替代算法验证。

## Assumptions
- 首轮使用 Retail 已标定数据和约 30–45 s 的短窗，具体起止时间在实施时选在已有点位/轨迹覆盖的正常段。
- `LioFrame.world_cloud` 是可用的世界系当前扫描/局部点云；若为空，A 可退回 `points` 或 body cloud，但必须在 manifest 标明实际深度来源。
- A 的 m 维因子采用 `body_frame=lidar`、T_bc=T_lc，与 Super-LIO 桥默认口径一致。
- FL2 原始帧与 A 因子处于同一 `camera_init/world` 坐标和时间域；若发现存在固定 Sim3/时钟差，先停止回注并做离线标定，不隐式对齐。

## Acceptance Criteria

### AC-1: 本方案内适配与构建隔离
- **Type**: `rule`
- **Given**: 未 source D 工作区的普通 A 构建，以及 source D 工作区后的组合构建
- **When**: 分别配置和编译
- **Then**: 原 `visual_a_app` 成功构建且不链接 split messages；启用适配后生成 A 图像宿主和 FL2 修正帧桥
- **Pass Condition**: 两种构建均成功；`git diff` 证明 D `ws_src` 未被本任务修改；新文件均在 A 或本 spec 目录
- **Evidence**: CMake 配置/构建日志、链接依赖、变更文件清单

### AC-2: 四种 LIO×图像组合的数据匹配
- **Type**: `rule`
- **Given**: 同一 Retail 短窗、相同相机标定和 QoS
- **When**: 运行 `superlio/fl2 × image=none/a` 四组
- **Then**: LIO-only 基线正常出帧；A 组收到非空图像、位姿和点云，位姿查询失败被计数而非伪造
- **Pass Condition**: 每组进程正常退出或按窗口 SIGINT 收尾；至少 1 个有效 A 图像帧完成 KLT+深度+重投影；无 NaN/单位矩阵回退；输出 manifest 完整
- **Evidence**: 各组节点日志、帧/观测计数、manifest、轨迹文件（若开启）

### AC-3: A 视觉因子 schema 与几何正确性
- **Type**: `rule`
- **Given**: 至少 8 个有效固定世界点和非单位 T_wl/T_lc
- **When**: 导出 m 维因子并由独立测试/桥接收
- **Then**: `schema_version=2`、`body_frame=lidar`、K 与 T_bc 正确，point_w/uv/stamp/weight/variance 一一对应；6D delta 的约定和时间戳明确
- **Pass Condition**: 合成数据投影误差 <1e-6 px，非有限/错误 frame/过期因子被拒绝；真实短窗有非零 published 和 valid observations
- **Evidence**: 单元测试、因子 trace/抽样消息、真实运行统计

### AC-4: Super-LIO 回注闭环
- **Type**: `rule`
- **Given**: Super-LIO 桥、A 因子和显式 `inject=true`
- **When**: 播放同一短窗
- **Then**: 桥按 sequence 去重，接受 body_frame/时效正确的因子；默认 `inject=false` 时 applied=0 且轨迹不被视觉修改
- **Pass Condition**: 开关两组均完成；开启时至少 1 个 `applied` 或给出可复现的拒绝原因；无 NaN、崩溃和重复注入
- **Evidence**: 桥 factor trace、applied/rejected/stale/duplicate 统计、LIO/visual TUM 对照

### AC-5: FL2 修正帧桥的安全接线
- **Type**: `rule`
- **Given**: 原始 FL2 帧、A 6D 因子和未修改的 `fl2_vio_node`
- **When**: 分别运行修正关闭和开启组，并注入错误 frame/过期/非有限/超限因子
- **Then**: 关闭时原样转发；开启时仅修正匹配帧的 T_wl/T_wi，其他字段保持不变；异常因子被拒绝且不会应用到错误时间
- **Pass Condition**: 单元测试验证字段/坐标/限幅；集成日志显示修正帧被 FL2 VIO 消费，或明确记录未消费的阻塞原因
- **Evidence**: 桥测试、消息前后快照、`[a-fl2-bridge]` 与 `[proxy-vio]` 日志

### AC-6: 组合结果可解释且不夸大
- **Type**: `rubric`
- **Dimension**: 实验记录与结论边界
- **Scale**: 1–5
- **Anchors**: 1 = 只有“跑通/没跑通”且口径不明；3 = 有日志和计数但缺少坐标/时间/等价性说明；5 = 矩阵、manifest、失败原因、因子口径、轨迹/画质边界和未验证项均可复现
- **Pass Threshold**: >=4
- **Evidence**: 分组结果汇总、manifest、同窗口指标、README/任务记录

## Open Questions
- [ ] 真实 FL2 Retail 配置是否能直接复用现有 `fastlivo2_mid360_hik.yaml` 的话题和外参；实施时以 bag 实际话题核对，不匹配则在 A 的 launch 中覆盖。
- [ ] 短窗内 A 有效观测是否足以通过桥的 freshness/min-observations 门限；若不足，先保留“图像链路成功、因子被拒绝”的真实结果，不放宽到伪造接受。
- [ ] 是否有其他 agent 正在写 D 的同一 launch/config；实施前重新检查，若冲突则只使用 A 自己的 launch 和参数副本。
