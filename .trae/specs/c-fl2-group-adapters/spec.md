# 方案 C 独立适配与 FL2/Super-LIO 分组组合 - 需求规格

## Overview
- **Summary**: 在 `solution_c_high_precision_vio` 内新增 C 专属的 D 消息适配包，把 C 图像 VIO/因子接入 FL2 LIO 和 Super-LIO，并用同一短 bag 做四组组合冒烟。
- **Purpose**: 让 C 的适配代码与 A/B 并行开发隔离；统一 LioFrame、图像时间、外参和因子统计，明确“数据匹配”“因子导出”“真实状态回注”和“闭环精度”之间的区别。
- **Target Users**: 负责方案 C、FL2/Super-LIO 组合实验和对比评测的研发人员。

## Goals
- C 适配实现、启动、配置、测试和分组脚本均放在 `solution_c_high_precision_vio` 内。
- 复用 D 已有的 `fast_livo_split_msgs`、`fast_livo_split` 通用转换和 `super_livo_split_bridge`，但不修改 D 的共享 launch、A/B exporter、Super-LIO 桥或 fork。
- FL2 与 Super-LIO 两种 LIO 都能向 C 提供匹配的位姿/时间历史；C 能导出统一 VisualFactor。
- C 因子能实际进入 FL2 和 Super-LIO 的宿主更新路径，而不是只发布话题或只记录日志。
- 四组实验使用同一数据、标定、QoS 和时间偏移，输出可比较的 manifest 与计数。

## Non-Goals
- 不修改 A/B 方案目录、D 的 `visual_factor_adapters` 或其他 agent 正在维护的共享文件。
- 不修改 Super-LIO 子模块、ESKF 主传播、FL2 fork 的算法/地图/协方差实现。
- 不把 C 的独立 VIO 世界经 Sim3 对齐后冒充宿主世界位姿，不把 C 轨迹直接替换 LIO 轨迹。
- 不承诺本轮完成完整序列精度、ATE 排名、实时性、多跑统计或长序列稳定性结论。
- 不把“因子已发布/已接收”写成“精度改善”；不通过放宽门限、放大权重或删点制造有效注入。
- 不提交构建产物、PCD、bag、日志或其他 agent 的未提交改动；本轮不主动创建提交。

## Background & Context
- D 已有 `LioFrame`（schema 1）和 `VisualFactor`（schema 2），以及通用坐标、插值、重投影和门控函数。
- 现有 `visual_factor_adapters/src/c_factor_exporter.cpp` 位于共享包中；本轮不继续扩展该文件，也不删除它，避免影响其他组件。
- Super-LIO 桥已能发布 `/lio/superlio/frame`、订阅因子并调用 `UpdateObserve/UpdateObserveFull`；默认 `split.super_state_pose_is=lidar`，而 C host-ray 因子为 `body_frame=imu`。组合时必须显式统一为 `imu` 或完成经外参验证的转换，不能让桥因坐标系不一致静默拒绝。
- FL2 `_state` 是 T_wi，误差状态前 6 维依次为旋转和世界系位置；`LIVMapper::lio_update_hook` 在 `handleLIO()` 末尾、地图更新和原始里程计发布之后调用。
- 因此，在不改 fork 的约束下，C→FL2 首版只能实现 deferred post-LIO 的 pose-6 更新：更新 `_state.rot_end/pos_end` 及其 6×6 协方差块，下一次 IMU 传播生效；不重写当前已更新的体素地图，也不更新速度、bias、重力和曝光。
- C 当前 Retail/banner 数据上存在跟踪失败和有效快照稀少的问题。短 bag 中可能出现 `published=0` 或 `applied=0`；这必须作为实验结果记录，不能伪称闭环成功。

## Functional Requirements
- **FR-1 C 独立适配包**: 新增 `super_livo_visual_c_split_bridge`（名称可在实施时微调），包含 C→VisualFactor 导出器、FL2+C 专属 LIO 宿主、纯数学/时间测试和分组脚本。C 算法库保持独立，不反向依赖 FL2 或 Super-LIO。
- **FR-2 输入匹配**: 订阅所选 LIO 的 `LioFrame`、原始图像和 IMU；按 C 的 `img_time_offset` 与 header stamp 计算图像时刻，使用宿主 T_wi/T_ic 和 host_stamp 插值。禁止超出位姿历史边界的钳制外推；乱序、重复、NaN、过期和历史清空均有计数。
- **FR-3 C 因子转换**: 复用 C `FactorSnapshot` 的 host 射线、逆深度、像素、质量和 host_stamp，将有效观测转为固定世界点；保留 `quality<0` 为未评估的中性权重、显式 0 拒绝、scale/depth_valid 门控、点 ID 和时间戳。消息 `source=c-host-rays`、`body_frame=imu`、`kind=KIND_REPROJECTION_M`。
- **FR-4 Super-LIO 组合**: 复用现有 `super_livo_split_bridge`，通过 C 导出器向其提供因子。启动配置必须保证 `split.super_state_pose_is` 与因子 body 帧一致；保留原有 sequence 去重、新鲜度和拒绝统计。
- **FR-5 FL2 实际回注**: C 专属 FL2 节点复用 `LIVMapper`、原传感器同步和 `lio_update_hook`，订阅 C 因子并去重。至少支持 m 维重投影因子；若实现 6D 位姿因子，必须使用消息中的信息矩阵和明确的残差符号。非 imu 帧、过期、超前、NaN、观测不足、残差超限或更新量超限时拒绝且不改状态。
- **FR-6 有界安全更新**: FL2 更新仅作用于 pose-6；使用当前姿态重线性化和 6×6 协方差，采用 Joseph 形式或等价稳定协方差更新。默认限制单次平移/旋转修正量，限制可配置但不得为追求有效率而放宽到非物理范围；记录 raw/corrected 位姿和 applied/rejected/stale/duplicate 计数。
- **FR-7 LIO 帧与轨迹可诊断**: C 专属 FL2 节点继续发布 LioFrame，并额外写 raw/corrected 位姿记录或明确的 corrected odom。manifest 必须注明 `state_update=pose6-only`、`timing=deferred-post-lio`、`map_effect=next-frame-no-map-rewrite`。
- **FR-8 四组分组矩阵**: 提供顺序执行入口，至少覆盖：
  1. `fl2_vio`: FL2 LIO + FL2 光度 VIO；
  2. `fl2_c`: FL2 LIO + C 图像因子，默认注入开启并保留关闭对照参数；
  3. `super_vio`: Super-LIO + FL2 光度 VIO/cloud-proxy；
  4. `super_c`: Super-LIO + C 图像因子，默认注入开启并保留关闭对照参数。
  每组使用独立 ROS_DOMAIN_ID、输出目录和 PID 清理；禁止全局 pkill，不在运行中编辑脚本。
- **FR-9 统一结果汇总**: 收集 LIO 帧数、VIO processed/no_pose/no_points、C published/rejected/no_history、宿主 received/applied/rejected/stale/duplicate、错误行、轨迹文件和退出状态；记录 bag、速率、标定/参数哈希、时间偏移、代码版本和实际拓扑。
- **FR-10 失败隔离**: C/VIO 停止或无有效因子时，LIO 继续运行；单个坏因子不得导致 NaN、崩溃或轨迹中断。缺少可选 FL2/Ceres 依赖时给出明确构建开关和阻塞，不生成空壳“成功”目标。

## Non-Functional Requirements
- **NFR-1 改动隔离**: 新增/修改的适配实现、测试、配置和脚本只位于 `solution_c_high_precision_vio` 与本轮 spec 目录；对 D 仅读取/链接，不编辑其共享源码。若发现必须修改 D/fork 才能完成的问题，停止并单独请求批准。
- **NFR-2 构建兼容**: C 算法保持 C++17；FL2 节点使用与 FL2 一致的 C++17；Super-LIO 既有桥仍为 C++20。不得把 Eigen 类型跨 ROS 消息边界传递。
- **NFR-3 资源约束**: 编译和跑批限制并行，避免与其他 agent 的编译/跑批争用；默认使用限定 CPU 核和独立 ROS_DOMAIN_ID。
- **NFR-4 可复现与可回退**: 所有开关默认关闭视觉注入；原有 C 独立 app、Super-LIO 桥和 FL2 原入口不被改写。实验脚本不得依赖当前 shell 的临时状态。
- **NFR-5 测试诚实**: 单元测试证明数学/门控，bag 冒烟只证明链路和实际事件计数；没有有效 C 快照时不得宣称真实视觉闭环已验证。

## Constraints
- **Technical**: ROS 2 Humble、Eigen、OpenCV、Ceres、PCL、Sophus、Livox CustomMsg；D 工作区为 `solution_d_fastlivo2/ws`，C 算法工作区为 `solution_c_high_precision_vio` 或根 `install`。
- **Data**: 首轮使用本机已有 banner4/Retail 中已验证时钟与外参的短 bag；具体 bag、`IMG_TIME_OFFSET`、相机参数在运行 manifest 中固定。QoS 必须显式配置，避免“LIO 有帧但 VIO/C 无图像”的假故障。
- **Architecture**: 不拥有 FL2 完整 19 维状态，不伪造速度/bias/重力/协方差；C 与宿主的世界坐标系和时间域必须一致。
- **Git/并发**: 主仓库和子模块存在其他 agent 的未提交改动；不得回退、覆盖、格式化或暂存这些文件。

## Assumptions
- D 的消息包和通用库已构建；若其当前源码被其他 agent 修改，本轮只按现有 ABI 链接并记录版本，不接手修复 A/B 功能。
- `fast_livo_split::accumulateReprojection` 的 J 为 body 右旋转/世界位置平移口径，可直接用于 FL2 的 T_wi 姿态更新；实施时必须用数值测试再次验证。
- Super-LIO 的 `state_pose_is=imu` 与当前桥的 T_wi 字段语义一致；若实测配置仍是 T_wl，则改为显式 `lidar` 并使用经过验证的 T_lc，不允许悄悄混用。
- 短 bag 可能因 DDS/首包延迟在固定播放窗口内没有有效输出；以日志、播放状态和 manifest 综合判定，必要时延长启动等待，而不是把零帧当成数学失败。

## Acceptance Criteria

### AC-1: C 专属隔离与可构建
- **Type**: `rule`
- **Given**: 当前含其他组件并行改动的工作树
- **When**: 构建新 C 适配包并审查最终文件清单
- **Then**: C exporter、FL2+C 节点、配置和矩阵脚本均在 C 目录；D 共享源码、A/B 目录、Super-LIO 子模块和 FL2 fork 无本轮差异
- **Pass Condition**: 目标 Release 构建成功；`git diff --name-only` 与未跟踪清单证明没有越界修改；原有 C 独立库不新增对 FL2/Super-LIO 的依赖
- **Evidence**: 构建日志、依赖检查、逐文件 diff/status

### AC-2: 时间/坐标转换正确
- **Type**: `rule`
- **Given**: 已知 T_wi、T_ic、host_stamp、图像 stamp、quality 和一组合成 C 观测
- **When**: 执行 C host-ray→固定世界点、消息生成和历史插值
- **Then**: 点坐标、像素、ID、质量、body_frame 和时间戳保持正确；超时/越界/重复/NaN/未评估质量按约定处理
- **Pass Condition**: 至少 3 组非单位外参的数值测试通过；边界时间可接受、超出历史不外推；`quality=-1` 为中性权重、0 被拒绝；现有 C 因子桥测试不回归
- **Evidence**: 新测试输出与转换数值

### AC-3: FL2 回注数学和安全门控通过
- **Type**: `rule`
- **Given**: 合成位姿/重投影因子、FL2 姿态与协方差
- **When**: 调用 C 专属 pose-6 更新器
- **Then**: 零残差不改变状态；已知非零残差沿减小残差方向更新；协方差保持对称有限；错误 body 帧、过期、NaN、不足观测和超限修正被拒绝
- **Pass Condition**: 方向、数值容差和拒绝路径均有自动化测试；关闭/空因子路径逐位保持姿态；manifest 明确 deferred/pose6-only 语义
- **Evidence**: 单元测试、trace CSV、状态前后数值

### AC-4: 四组短 bag 冒烟可复现
- **Type**: `rule`
- **Given**: 同一短 bag、标定、QoS、CPU 限制和时间偏移
- **When**: 顺序运行 `fl2_vio`、`fl2_c`、`super_vio`、`super_c`
- **Then**: 每组有独立输出、退出状态和帧/因子统计；LIO 在 VIO/C 无因子时不中断；无崩溃、NaN 或坐标系静默切换
- **Pass Condition**: 四组均完成启动与回放流程并生成 manifest；若某组没有有效 C 因子，必须显示 `published=0`/`applied=0` 及原因，不能记为“视觉闭环通过”；至少通过一次合成/探针因子证明 FL2 节点真实消费路径
- **Evidence**: 四组日志、summary、轨迹计数、探针/注入 trace

### AC-5: 回归与交付口径完整
- **Type**: `rubric`
- **Dimension**: 组合矩阵、限制说明和结果可解释性
- **Scale**: 1–5
- **Anchors**: 1 = 只有零散命令且无法区分是否闭环；3 = 四组能跑但缺少时间/地图/注入语义；5 = 每组记录 LIO/VIO/视觉来源、body 帧、map_mode、注入开关、deferred/pose6 限制、帧与因子统计、代码/参数版本，并明确连通性不等于精度提升
- **Pass Threshold**: >= 4
- **Evidence**: 矩阵 summary、C README 使用说明、现有 C 测试结果和最终审查记录

## Open Questions
- 无需要在实施前阻塞的产品选择：用户已确认 FL2 也做因子回注，并选择短 bag 四组冒烟。
- 若实施中发现 `super_state_pose_is=imu` 与实际 Super-LIO 状态语义不一致，是否允许改为 lidar+T_lc 由实现按已验证源码决定，并在 manifest 明示；若两种口径都无法验证，则将该组标为 blocked，而不是猜测。
