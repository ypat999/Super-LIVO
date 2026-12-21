# A/B/C/D 统一 LIO–视觉因子交叉实验架构 - 需求规格

## Overview

- **Summary**: 在不回滚 A/B/C/D 既有未提交工作的前提下，统一 LioFrame、VisualFactor、
  深度、时间、外参、注入等级、轨迹和运行证据，使 Super-LIO 与 FL2 LIO 能分别同
  A/B/C 视觉前端及 FL2 VIO 组合，并明确每种组合实际达到的更新等级。
- **Purpose**: 消除四份交接中重复出现的时间戳混用、body/杆臂不确定、C 深度不可信、
  重复消费、轨迹双发布和“published/applied 被误称精度”问题，为后续可复现交叉实验
  提供共同底座。
- **Target Users**: 在同一仓库进行 A/B/C/D 算法对比、回放和独立审查的研究者与 agent。

## Goals

1. 一条 LIO 输出链路同时携带明确的 `pose_time`、`image_cut_time`、扫描区间、
   T_wi/T_wl、实际 T_il/T_ic、状态维度与地图/深度能力。
2. 一条视觉因子链路同时携带当前图像时刻、逐观测 `host_stamp`、固定世界点或米制深度、
   body/外参、质量、sequence/source 和更新等级；支持 latest 与按帧配对两种邮箱策略。
3. A/B/C 可以通过同一适配层接入 Super-LIO 与 FL2；保留各自已有算法和实验入口，
   不要求把 post-update-pose6 伪装成原生 19D 或同迭代联合优化。
4. C 默认使用宿主 LIO 米制深度；深度无效时显式 `metric_depth_unavailable`，
   不静默使用未验证的 C VIO 逆深度。
5. 每组实验有唯一 raw/pre-visual/post-visual 轨迹 topic 和逐帧 trace，可把图像、
   LIO 帧、因子 sequence、接受/拒绝原因、更新量和实际参数关联起来。
6. 运行器默认原子新建输出目录，记录节点退出状态、配置/源码证据、QoS、时钟偏移、
   CPU/domain、输入 bag 和 manifest；不使用全局 pkill，不覆盖其他 agent 结果。

## Non-Goals

- 不追求所有组合达到同迭代、完整状态/协方差的严格联合优化；用户已选择保留等级并先跑通组合。
- 不在本任务中宣称或保证 A/B/C 精度、ATE 优劣、实时性、重影或视觉收益。
- 不重写 A/B/C 主 pipeline，不回滚其他 agent 的修改，不提交 Git。
- 不自动下载数据集，不伪造缺失真值或历史运行的退出码。
- 不把 C 独立 VIO 世界坐标与宿主世界做 Sim3 对齐后冒充同一固定世界。
- 不修复与统一接口无关的全部 FL2 关闭段错误；若阻塞实验，单独记录并做最小定位。

## Background & Context

四份交接的共同事实：

- A 已有 raw frame 独立供给、6D/m 维共序号、FL2 有界左乘桥和 Super-LIO 注入；
  真实短窗有 applied 证据，但早期组的 `image_time` 口径不一致。
- B 的 `snapshot.stamp=t_pose=raw_image_header+img_time_offset`，观测为固定世界点；
  D 侧已修复重复 offset，并在 Super-LIO 上取得真实重投影 applied 证据；大量 stale
  说明异步处理与宿主当前时刻仍需按 frame id/观测时刻配对。
- C 的 host-ray 转换依赖 `tracking_valid/scale_valid/rho`，真实 bag 曾因
  `future_snapshot`、历史不足和米制深度不可信而没有有效因子；C 的独立世界不能直接
  当作宿主世界。`fl2_c` 首帧 StateEstimation 崩溃与 D `fl2_lio_node` 后段/退出崩溃
  必须分开处理。
- D 已有版本化消息、FL2/Super-LIO 桥、A/B/C exporter、FL2 pose-6 更新、组合 launch、
  故障探针和汇总脚本；也有其他任务新增的 A pipeline exporter 和 ABC 运行器，必须保留。
- Super-LIO `OutputData::NavState` 在 A/B 现有代码中按 T_wl 使用，但源码注释同时出现
  “IMU 系后验”。必须以实际配置、外参和逐帧数值证据确定，不得只凭字段名改标签。
- FL2 `last_lio_update_time`、`lidar_frame_end_time`、`measures.back().lio_time`
  可能不同；图像切刻状态与扫描尾状态不能隐式互换。

## Functional Requirements

- **FR-1 状态时刻契约**: LioFrame 增加显式 `pose_time` 与统一时间质量字段；
  FL2 分别填图像切刻传播时刻、扫描尾和 header，Super-LIO 填 NavState timestamp，
  ROS 适配器声明 `pose_time_source`。旧字段保留兼容，但消费者不得继续用隐式优先级猜测。
- **FR-2 坐标/外参契约**: 每帧携带 T_wi、T_wl、T_il 及来源；因子携带 body_frame、
  T_bc 和 `world_delta`/`body_delta` 约定。启动时校验旋转正交性、平移有限性、
  配置一致性和 body 匹配；世界左乘 delta 不做身体杆臂转换。
- **FR-3 因子时间/配对契约**: VisualFactor 增加 `image_header_stamp`、
  `image_capture_time`、`pose_time`/`host_pose_time`、`factor_create_wall_time`、
  `update_level` 和 `depth_source`。同一 `(source, sequence)` 幂等；未来因子等待，
  过期/非法因子终态只消费一次；支持 latest-only 与有界按 LIO frame/image id 配对。
- **FR-4 统一深度**: 定义深度请求/观测扩展或等价的逐点深度字段，支持
  `depth_source=lio_scan|lio_map|world_cloud|vio_unverified|none`、depth stamp、
  range/variance/valid。C 默认使用 LIO 扫描/世界云深度；缺失、被遮挡或超出范围时
  输出具体拒绝原因，不得回退到未验证 VIO 深度。
- **FR-5 宿主适配**: Super-LIO 保持 18D 索引和现有 ESKF 更新方向，明确
  `post-update-pose6` 与 `iterative-reproj-6`；FL2 支持通用 6D 和 m 维顺序更新，
  保持 19D 曝光槽/协方差索引，不复制外部速度/bias/重力 unless explicitly supported。
  原始状态与修正状态分开保存/发布。
- **FR-6 视觉前端适配**: A 保留现有 6D delta 与 m 维输出；B 保留固定世界点和迭代重线性化；
  C 使用统一 host history 与深度转换。三者共用 sequence 命名空间规则、图像 offset
  只应用一次、QoS 和拒绝原因；不改各自主 pipeline 的数值算法。
- **FR-7 轨迹与地图能力**: 为 `lio_pre_visual`、`host_post`、`visual_post` 提供独立
  topic 或明确命名空间；禁止 FL2 LIO/VIO 共用 `/aft_mapped_to_init` 造成混合轨迹。
  `map_mode=none|cloud-proxy|point-vars|full-voxel` 必须真实反映可用能力。
- **FR-8 组合入口**: compose/矩阵入口支持宿主 `fl2|superlio`、视觉 `none|a|a_pipeline|b|c`、
  FL2 原生/代理 VIO、注入开关和更新等级；非法组合在启动前失败，默认不开启未经回归的注入。
- **FR-9 可观测性**: 每帧/每因子记录 sequence、图像原始/修正时刻、pose_time、host_stamp、
  age、source、body、深度统计、观测/残差行、结果、拒绝原因、dr/dp、更新前后位姿、
  协方差有限性、队列深度和处理时延；汇总脚本区分 published/received/applied。
- **FR-10 可复现运行**: 输出目录原子新建；记录 manifest、实际参数、bag 哈希/路径、
  代码版本与工作树 source hash、QoS、环境、domain/CPU、节点 PID/退出码/信号；
  保留现有结果，不覆盖。

## Non-Functional Requirements

- **NFR-1 兼容性**: schema 升级提供迁移/默认值与版本检查；旧消息录制或旧测试有明确错误，
  不静默误解释。A/B/C 可独立构建；缺少某一宿主或算法依赖时只禁用对应目标。
- **NFR-2 最小侵入**: 优先修改 D 的公共消息/适配层和 A/B/C 已有 combo/export 边界；
  不整文件格式化，不回滚其他 agent 修改；若必须改 Super-LIO/FL2，仅增加只读 getter、
  显式时间/状态字段或默认空钩子。
- **NFR-3 数值安全**: NaN/Inf、错误 body/ convention、非法外参、超龄、未来、重复、
  观测不足、后方点、深度无效、非正定协方差均不得导致错误更新或崩溃。
- **NFR-4 可验证性**: 数学、时间、外参、深度、去重和状态索引有合成测试；真实 bag 冒烟
  与精度结论分表记录，缺失计数用 `null`，不能伪填 0。
- **NFR-5 并发与所有权**: ROS 订阅回调与 LIO/输出线程之间用有界队列/锁和值快照；
  不把消息指针、地图指针或 Eigen 引用带出回调生命周期。

## Constraints

- **Technical**: ROS 2 Humble；Super-LIO C++20/18D ESKF；FL2 19D；A/B/C 各有未提交改动；
  同一工作区可能有其他 agent 正在构建。colcon 必须使用独立 build/install 或明确 overlay，
  不覆盖正在运行的实验。
- **Business**: 用户要求直接在 A/B/C/D 源码完成统一对接；同时不得回滚或删除其他 agent 工作。
- **Dependencies**: `fast_livo_split_msgs`、`fast_livo_split`、`visual_factor_adapters`、
  `super_livo_split_bridge`、A/B/C combo 包、FL2 fork、Super-LIO；真实 bag、标定和
  已安装依赖位于当前 WSL 环境。
- **Evidence Limits**: 历史运行没有完整退出码、统一时间字段和同窗口轨迹，不能回溯伪造；
  D ws_src 未跟踪时不能用空 `git diff` 证明历史未修改。

## Assumptions

- 对比实验首先需要可复现的数据流和明确的更新等级，而不是一次性全部联合优化。
- C 的米制深度可由当前宿主扫描/世界云近似生成；遮挡、逐点时间和外参误差仍会影响结果，
  必须在 trace 中暴露，不能把“有深度”视为“深度正确”。
- 无真值时只做轨迹几何/自一致性分析；官方 FL2 轨迹若用作参考，必须标为参考而非真值。
- `img_time_offset` 按各方案现有定义分别配置；FL2 banner4 的跨时钟大偏移不能复用到 Retail。

## Acceptance Criteria

### AC-1: 统一状态与坐标契约可验证
- **Type**: `rule`
- **Given**: FL2、Super-LIO 和 ROS LIO 三种帧源及非单位外参。
- **When**: 生成 LioFrame 并转换为 T_wi/T_wl、因子 T_bc。
- **Then**: `pose_time` 与位姿来源一致，图像切刻/扫描尾可区分，外参链满足
  `T_wl=T_wi*T_il`、`T_ic=T_il*T_lc`，错误 body/非有限值被拒绝。
- **Pass Condition**: 至少三组非单位外参/姿态测试和逐帧 trace 通过；Super-LIO 实际
  T_wi/T_wl 口径由配置与数值证据确认，不接受只改标签。
- **Evidence**: 单元测试、三种帧源样本、manifest 外参 dump 和审查记录。

### AC-2: 因子时间、配对和幂等行为一致
- **Type**: `rule`
- **Given**: 新鲜、未来、过期、乱序、重复、不同 source/sequence 和暂不匹配当前帧的因子。
- **When**: Super-LIO/FL2 宿主通过统一邮箱消费。
- **Then**: 未来等待、过期/非法终态一次消费、重复不二次更新，帧配对不会把旧因子钳制到新状态；
  latest 与按 id 模式的行为有明确统计。
- **Pass Condition**: 两种宿主的状态机测试通过；真实 trace 中 received/consumed/applied/
  rejected/stale/future/duplicate 可对账。
- **Evidence**: 合成测试、逐因子 CSV 和至少一组真实 bag 冒烟。

### AC-3: C 使用可追溯的 LIO 米制深度并 fail-closed
- **Type**: `rule`
- **Given**: C host-ray 观测、宿主历史和 LIO 点云；分别覆盖有效深度、深度 miss、
  遮挡/越界和历史缺口。
- **When**: 转换为统一 VisualFactor。
- **Then**: 有效点带 `depth_source`、depth stamp/range/variance；无效点被剔除并给出
  `metric_depth_unavailable`/历史原因，不使用未验证 VIO rho 静默兜底。
- **Pass Condition**: 投影/深度单元测试通过；真实或录制帧证明有效/无效路径均有计数；
  若真实 bag 无有效 C 因子，必须保留具体阻塞证据而不是伪造 applied。
- **Evidence**: 测试、深度 trace、点云时间/外参和 C exporter 统计。

### AC-4: A/B/C/D 与两种宿主的组合矩阵可启动且等级真实
- **Type**: `rule`
- **Given**: `S/F × none/A/A-pipeline/B/C/FL2-VIO` 的受支持组合。
- **When**: 通过统一 launch/runner 做语法检查和短 bag 冒烟。
- **Then**: 每个组合使用正确 frame/factor topic、QoS、外参、图像 offset 和注入开关；
  manifest 标明 `update_level`，非法组合启动前失败。
- **Pass Condition**: 所有受支持组合至少完成启动/接线检查；要求闭环的组合有真实
  applied 或明确阻塞原因；不得把 observation-only/pose6 标成 joint-full-state。
- **Evidence**: launch 校验、节点日志、factor trace、支持矩阵和结果表。

### AC-5: 轨迹唯一且实验可复现
- **Type**: `rule`
- **Given**: 同一运行中的 LIO、视觉和宿主后验。
- **When**: 录制轨迹并结束运行。
- **Then**: raw/pre/post topic 不混源，T_wi/T_wl 明确，输出目录不覆盖，节点退出码和
  实际参数/source hash 被保存。
- **Pass Condition**: 每类轨迹可按 source/pose_time 区分；已有目录拒绝创建；
  一次示例运行生成完整 manifest 和 `node_status.tsv`。
- **Evidence**: 话题信息、TUM 首末行、manifest、退出状态和测试日志。

### AC-6: 交叉实验结果可解释且不夸大
- **Type**: `rubric`
- **Dimension**: 数据/接口/结果的可审计性与等价边界表达。
- **Scale**: 1–5
- **Anchors**: 1 = 只有 applied 数字，无时间/深度/等级证据且混用轨迹；
  3 = 有统一 trace 和 manifest，但部分组合或字段缺失；
  5 = 每组合可从 manifest→逐帧 trace→TUM 对账，明确更新等级、深度来源、拒绝原因、
  实际覆盖窗口和未验证项，无精度夸大。
- **Pass Threshold**: >= 4
- **Evidence**: 汇总 JSON/Markdown、支持矩阵、结果表和独立审查。

## Open Questions

- [x] Super-LIO 当前 `NavState`/ESKF 已由源码确认为 `T_wi`，`/lio/odom` 才应用
      `odom_robo`。默认 `super_state_pose_is=imu`；A/B 的 lidar 因子由公共桥按
      实际 `T_il` 转换，旧 `lidar` 配置仅作显式兼容。
- [x] C 的 LIO 深度采用宿主世界云 + 最近扫描时间 + 像素半径内最近 z 的近似查询；
      非完整遮挡重建。默认 `lio_scan`，缺失即剔除，不足 `min_observations` 不发布，
      只有显式 `vio_unverified` 才允许旧 rho 诊断回退。
- [x] FL2 首帧疑点已定位为实验启动参数：首次手工冒烟只给视觉 exporter 传了
      大偏移，图像时间中继却使用 0，导致 Data Cut 丢图且未出首帧。给
      `compose.launch.py` 同时传 `img_time_offset`（中继/LIO）和
      `visual_img_time_offset`（A/B/C）后，FL2 正常出帧并消费 B 因子。
      后续仍需观察退出阶段段错误，且这不等于 FL2 × A/B/C 全矩阵通过。
