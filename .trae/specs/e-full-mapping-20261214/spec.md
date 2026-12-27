# Super-LIVO 方案 E 全路线建设 - 需求规格

> **状态（2026-12-18）：ABANDONED（已放弃并封存）。** R3 保持 `blocked`，方案 E 停止推进；本规格仅保留为历史需求与验收口径记录。最终摘要、放弃原因、交付物与复现入口见 [`solution_e_high_precision_mapping/CLOSURE_20261218.md`](../../../solution_e_high_precision_mapping/CLOSURE_20261218.md)。

## Overview
- **Summary**: 在 `solution_e_high_precision_mapping/` 内建立独立的 `super_livo_mapping_e` 离线高精度 LIVO 系统，贯通原始 Bag 审计、连续时间轨迹、IMU/LiDAR/视觉/光度因子、局部与全局优化、标定精化、优化后重新去畸变、多视角颜色与表面重建、实验评价。
- **Purpose**: 使历史关键帧和地图能够被联合优化，所有最终地图均可从原始观测和优化轨迹重新生成，而不是把前端位姿或旧世界坐标点云视为真值。
- **Target Users**: 本仓库算法研发、回放评测和高精度点云重建人员。

## Goals
- 保持原始观测、优化状态和最终地图三层独立。
- 以统一的 IMU 世界系位姿、外参和时间口径支持逐点去畸变、投影和多帧优化。
- 提供 Ceres 局部 Batch BA，并逐步增加视觉、光度、标定、回环和全局优化能力。
- 使用优化轨迹重新处理全部相关原始扫描，输出无体素降采样、无空间合并、无跨帧去重的几何/彩色 PCD。
- 保存配置、输入审计、轨迹、优化统计、二进制/Git 版本和评价结果，保证实验可复现。
- 在可用真实 Bag 上完成端到端冒烟和局部实验；缺少的数据集明确标记未运行。

## Non-Goals
- 不修改 A/B/D 的生产算法或运行基线，不把 C 的弃用状态当作禁止参考其数学实现。
- 不在本轮承诺 RK3588 实时性能、无延迟在线 odometry 或替代 A 的导航职责。
- 不把“代码具备全部模块”等同于“已经超越 FAST-LIVO2”。后者仍需多数据集、独立参考、留出数据和重复性证据。
- 不通过颜色平滑、体素合并、空间去重、Sim(3) 自由尺度对齐或大量拒绝困难帧制造表面改善。
- 不伪造缺失的 RTK/NTU/自采数据实验结果，也不把稀疏全站仪点称为稠密真值。

## Background & Context
- 总体方案已存在于 `solution_e_high_precision_mapping/README.md`，本规格将其转化为本次可实施和验收的工程范围。
- Bright_Screen_Wall 与 Retail_Street 原始 Bag 位于 `/home/ywj/slam_data/livo_bag/`；前者 66.68 s、667 帧 Livox、668 帧图像、13515 条 IMU。
- 已有 Super-LIO/FL2 轨迹可作为初值。`pre.tum` 通常是 IMU 原点轨迹，不能直接当作 LiDAR 原点轨迹。
- C 包中的 SE3、IMU 预积分、Ceres 兼容层和测试可参考，但必须纳入 E 的统一约定并重新验证。
- 工作区已有大量用户未提交修改；E 只能新增/修改 E 目录、本规格目录及必要的根 `.gitignore`，不得回滚或覆盖他人改动。
- 工作区规则要求每轮 LIVO 调试后在 `/home/ywj/slam_data/output` 对应位置输出 PCD；彩色/地标 PCD 的 `split.rgb_voxel_size=0`，禁止体素降采样、空间合并或去重。

## Functional Requirements
- **FR-1 工程骨架**: 建立一个主要 ROS 2/C++17 算法包、配置、测试、launch/scripts 和 CLI；算法核心不依赖 rclcpp 消息类型，ROS Bag 仅存在于数据适配层。
- **FR-2 数据读取与审计**: 确定性读取 rosbag2 的 Livox CustomMsg、PointCloud2、IMU、Image；保留序列号、原始 header、point `offset_time`、原始时钟域和标定版本；生成 manifest、传感器统计、时间戳审计和帧关联。
- **FR-3 时间与坐标**: 显式配置相机/IMU/LiDAR 外参、图像时间偏移和点时间参考；区分扫描 header、逐点测量时间、图像曝光中点和消息到达时间。禁止用到达时间静默替代传感器时间。
- **FR-4 轨迹与 SE3**: 提供统一 SE3 扰动、插值/连续时间查询、TUM 读写和 `T_wi/T_wl/T_wc` 转换；支持优化后轨迹替换并重新查询任意点时刻。
- **FR-5 IMU 预积分**: 保存原始样本、积分量、协方差、bias 线性化点及 Jacobian；支持一阶 bias 修正、必要时重积分和缺样检查。
- **FR-6 LiDAR 几何**: 从原始扫描和独立参考子地图提取/关联局部平面，执行法向、特征值、深度和协方差质量门控；实现带鲁棒核和测量不确定度的点面因子，避免把当前扫描自身贡献的参考面当作独立约束。
- **FR-7 局部 Batch 优化**: 联合多个历史关键帧位姿、速度、bias、视觉地标和平面地标；固定首帧或施加等效规范先验；输出每次迭代 cost、因子统计、收敛状态和协方差信息。
- **FR-8 视觉几何**: 支持图像金字塔、KLT/特征 track、多帧观测、地标初始化/深度和外点管理；允许多个历史关键帧与地标共同参与重投影 BA，并保留训练/留出观测划分。
- **FR-9 直接光度**: 实现参考 Patch、双线性采样、图像金字塔、平面/深度辅助 warp、Gain+Bias、遮挡/边界/有效性检查和多像素残差；按固定观测集验证后再联合优化。
- **FR-10 标定精化**: 支持固定全部标定、仅时间偏移、仅 Camera-IMU 外参、仅 LiDAR-IMU 外参及激励充分时的组合模式；输出参数前后变化、信息量/相关性和留出评价，不允许默认全部自由。
- **FR-11 全局优化**: 支持子地图划分、几何验证的回环候选、回环因子、全局位姿图和必要的全局 BA；优化后使受影响扫描和地标可重建，而非只修改轨迹。
- **FR-12 最终重建**: 用最终轨迹逐点重新去畸变；保留原始点序、时间、scan/point/source ID；输出无色几何 PCD、优化几何 PCD、多视角彩色 PCD 和可选 Surfel/网格。颜色选择考虑遮挡、视角、距离、清晰度、曝光、深度边缘和有效性，不跨越几何边缘抹平。
- **FR-13 实验与评价**: 提供实验配置矩阵、运行目录、run manifest、轨迹/几何/纹理/完整性指标和与 Super-LIO/FAST-LIVO2 的比较入口。无独立真值时不得生成绝对 ATE 或“超越”结论。
- **FR-14 可运行入口**: 提供 `e_audit`、`e_optimize`、`e_reconstruct` 或统一 `e_mapping` 子命令；支持合成数据集、固定观测集和真实 Bag；缺少输入时返回明确错误或 SKIPPED 状态，不生成伪结果。

## Non-Functional Requirements
- **NFR-1 正确性**: 所有新增解析、投影、SE3、IMU、点面、重投影、光度和标定因子具备可重复的单元测试；解析 Jacobian 用有限差分校验。
- **NFR-2 确定性**: 同一 Bag、配置、标定和初值产生相同观测序列、顺序和时间关联；实验禁用线程调度相关的隐式数据选择。
- **NFR-3 可追溯性**: 每个输出 run 保存输入路径/哈希（可行时）、配置副本、标定来源、代码版本、编译器/Ceres 版本和二进制哈希。
- **NFR-4 独立性**: E 的构建不要求链接 `super_lio`；外部轨迹/回放只通过适配器进入。不得修改 D 来迁就 E。
- **NFR-5 资源与安全**: WSL 当前约 22 GiB 内存，编译限制并行度；不全量缓存所有图像或无界保存中间体积数据。
- **NFR-6 点云口径**: 默认 `output.rgb_voxel_size=0`、`output.voxel_downsample=0`、`output.spatial_dedup=false`；PCD 字段、点数、有限 XYZ 和 RGB 可审计。
- **NFR-7 兼容性**: Ubuntu 22.04、ROS 2 Humble、C++17、Eigen3、OpenCV4、Ceres 2.0、PCL 1.12、yaml-cpp；Ceres API 需兼容 LocalParameterization。

## Constraints
- **Technical**: 不引入 GTSAM 作为首版依赖；不同时启用全部标定自由度；不把前端 LIO 轨迹作为独立高置信度测量与同源 IMU/LiDAR 因子重复计入。
- **Business**: 不影响用户现有 A/B/D 未提交工作；不提交 Git commit；不下载全部大数据集；不删除用户已有实验产物。
- **Dependencies**: ROS 2 Humble、livox_ros_driver2 消息、现有 `super_livo_common`、Ceres/PCL/OpenCV/yaml-cpp 已安装。RTK/NTU 数据是否可用需运行时核查。

## Assumptions
- 初始轨迹可来自现有 Super-LIO/FL2 TUM 或同 Bag 回放；必须显式声明位姿所在坐标系和时间偏移。
- Bright/Retail 的 Camera-LiDAR 外参可复用 `Rcl/Pcl`，LiDAR-IMU 可复用 `extrinsic_R/T`；E 配置需明确 `T_ic = T_il * T_lc` 的推导，不混淆 `Rcl/Pcl` 方向。
- 对缺失的图像曝光时长，只能记录 `unknown` 并使用配置的曝光中点修正，不能声称测得真实曝光中点。
- 合成测试可以覆盖回环、标定和网格等算法路径；真实数据的精度收益仍受数据覆盖和独立参考限制。

## Acceptance Criteria

### AC-1: 独立包与无回归构建
- **Type**: `rule`
- **Given**: 当前工作区和已安装依赖。
- **When**: 以 Release、`BUILD_TESTING=ON` 单独构建 `super_livo_mapping_e` 并运行 ctest。
- **Then**: 配置、编译、安装和全部 E 测试成功；可执行入口存在；A/B/D 源文件和构建目标未被 E 修改。
- **Pass Condition**: 构建返回 0，ctest 无失败，E 文件变更清单不含 A/B/C/D 源码。
- **Evidence**: 构建日志、ctest XML/控制台、变更文件清单。

### AC-2: 原始 Bag 确定性与审计
- **Type**: `rule`
- **Given**: 同一 Bag 读取两次，以及含乱序/重复/缺失时间戳的合成消息序列。
- **When**: 运行数据审计和读取测试。
- **Then**: 消息序号、原始 header、点时间、topic 统计、缺失/重复/非有限时间均被保留或报告；两次序列化 manifest 的观测摘要完全一致；不会用接收时间替代缺失的传感器时间而不标记。
- **Pass Condition**: 真实 Bright Bag 的 topic 计数与 metadata 一致；确定性测试和异常时间测试通过。
- **Evidence**: 两次 manifest/哈希、timestamp_audit.csv、gtest。

### AC-3: 时间、外参与连续轨迹正确
- **Type**: `rule`
- **Given**: 已知匀速/旋转轨迹、逐点时间和外参。
- **When**: 在任意扫描点时刻和相机时刻查询 `T_wi`，并执行点变换与投影。
- **Then**: 结果与解析真值一致；IMU/LiDAR/Camera 坐标系和 TUM 原点转换有明确测试；旧扫描不会因查询新轨迹而被静默改写。
- **Pass Condition**: 插值/外推边界、时间偏移和外参合成测试通过，误差在测试规定的数值容差内。
- **Evidence**: gtest、轨迹查询误差报告。

### AC-4: IMU 预积分数学正确
- **Type**: `rule`
- **Given**: 合成 IMU、已知运动、bias 和扰动。
- **When**: 比较积分、bias 修正、协方差和因子 Jacobian 与解析/有限差分结果。
- **Then**: 已知运动恢复符合预期，Jacobian 通过数值差分，偏置超阈值触发重积分。
- **Pass Condition**: 普通条件下相对误差目标 `1e-5` 或测试规定的绝对容差通过，无 NaN。
- **Evidence**: `test_imu_preintegration`、Jacobian 差分报告。

### AC-5: LiDAR 因子与局部平面关联正确
- **Type**: `rule`
- **Given**: 已知平面、已知位姿扰动、噪声和外点。
- **When**: 构建留一扫描参考平面并优化位姿。
- **Then**: 点面残差/Jacobian、协方差和鲁棒核正确，扰动收敛回真值；当前扫描不会作为自身独立参考重复计分。
- **Pass Condition**: 数值 Jacobian 测试和人工位姿恢复通过，异常平面被统计/拒绝。
- **Evidence**: gtest、位姿误差、平面关联和因子统计。

### AC-6: 局部 Batch BA 可联合修正历史状态
- **Type**: `rule`
- **Given**: 5–15 个合成关键帧或固定真实观测集，首帧规范固定。
- **When**: 分别加入 IMU、LiDAR、视觉因子并执行 Ceres Batch BA。
- **Then**: 多个历史位姿共同变化，cost 下降且收敛；规范自由度被消除；输出 initial/perturbed/optimized 轨迹和 cost 记录。
- **Pass Condition**: 人工扰动恢复到预定容差，无未初始化参数块、重复残差或规范奇异导致的失败。
- **Evidence**: 优化报告、轨迹误差、cost_history、factor_stats。

### AC-7: 多帧视觉几何与留出验证
- **Type**: `rule`
- **Given**: 具有多帧观测的合成特征和可用真实图像序列。
- **When**: 固定训练观测集进行三角化和重投影 BA，并在留出观测上评价。
- **Then**: 历史关键帧和三维地标可联合优化，训练/留出误差分别报告，外点不会被静默删除后伪装成改善。
- **Pass Condition**: 合成扰动恢复通过；真实数据若图像可用则生成训练/留出统计，若跟踪失败则如实标记实验无效而非宣称收益。
- **Evidence**: reprojection gtest、track/holdout CSV、真实运行摘要或 NOT_RUN 原因。

### AC-8: 光度 Patch 链可验证且不过度宣称
- **Type**: `rule`
- **Given**: 已知几何、纹理、相机运动、增益/偏置及遮挡边界的合成图像。
- **When**: 依次执行 Patch warp、采样 Jacobian、单帧位姿优化和多关键帧光度 BA。
- **Then**: 边界/遮挡/无效深度被识别，光度 Jacobian 与有限差分一致，合成位姿和光度参数可恢复；训练与留出误差分开输出。
- **Pass Condition**: 合成测试通过；真实数据只作为实验报告，不以训练灰度下降单独证明几何精度。
- **Evidence**: photometric gtest、warp 测试、留出光度报告。

### AC-9: 标定精化模式受控且可审计
- **Type**: `rule`
- **Given**: 固定标定或已知小扰动的合成数据。
- **When**: 按配置分别只开放时间、Camera-IMU、LiDAR-IMU 或组合参数。
- **Then**: 未开放参数保持不变，输出变化量、信息量/相关性和留出结果；默认模式所有标定固定。
- **Pass Condition**: 参数块开关和 Jacobian 测试通过，无默认全自由优化；不可观测组合被报告。
- **Evidence**: calibration gtest、参数前后报告、Hessian/相关性统计。

### AC-10: 回环与全局优化保持地图可重建
- **Type**: `rule`
- **Given**: 含重复经过区域的合成位姿图和经几何验证的回环约束。
- **When**: 执行子地图划分、回环验证、PGO/全局 BA 和受影响轨迹更新。
- **Then**: 全局位姿图误差下降，错误相似回环被几何验证拒绝；优化后的轨迹版本传递到重建层，旧地图不会被误用为最终世界坐标。
- **Pass Condition**: 合成闭环与误回环测试通过；真实数据缺少回环候选时输出零回环而非伪造闭环。
- **Evidence**: pose-graph gtest、回环候选/拒绝统计、地图版本和重建清单。

### AC-11: 优化后重建与 PCD 完整性
- **Type**: `rule`
- **Given**: 原始扫描、逐点时间、标定和优化前后两条轨迹。
- **When**: 分别执行 initial/optimized 重新去畸变和导出。
- **Then**: 每点使用其测量时刻的轨迹；source scan/point ID 可追踪；优化结果不残留旧轨迹世界坐标；默认无体素降采样、空间合并或跨帧去重；PCD 可重新读取。
- **Pass Condition**: 合成运动点恢复误差通过；PCD 声明点数等于读取点数、XYZ 全有限、RGB 布局正确且导出前后源点计数一致。
- **Evidence**: deskew gtest、PCD 校验 JSON、点数/哈希和轨迹版本。

### AC-12: 多视角颜色和表面输出质量
- **Type**: `rubric`
- **Dimension**: 颜色观测选择、几何边缘保护和导出完整性。
- **Scale**: 1-5
- **Anchors**: 1 = 简单覆盖/平均且无遮挡检查；3 = 有遮挡、视角和质量评分，能输出完整彩色 PCD；5 = 多视角鲁棒融合、深度边缘/清晰度/曝光处理、观测来源可追踪，并在留出投影上有可解释改善。
- **Pass Threshold**: >= 3（本轮工程交付），真实场景达到 5 分才允许宣称纹理质量优势。
- **Evidence**: 合成遮挡/边缘测试、颜色观测统计、彩色 PCD 和留出投影报告。

### AC-13: 实验可复现与评价口径
- **Type**: `rule`
- **Given**: 一个实验配置和输入数据集。
- **When**: 创建 run 并执行审计、优化、重建和评价。
- **Then**: run 目录包含 manifest、配置/标定副本、initial/optimized 轨迹、优化统计、地图、PCD 校验、运行时/Git/二进制信息和 validity；缺失真值/参考时对应指标为 null 并说明原因。
- **Pass Condition**: 同一固定输入重复运行的观测与数值轨迹可复现；不存在把无真值 ATE、Sim(3) 尺度对齐或旧 PCD 作为 E 结果的路径。
- **Evidence**: run manifest、评价 JSON、重复运行对比。

### AC-14: 可用真实数据端到端与缺失数据透明性
- **Type**: `rule`
- **Given**: 本机 Bright/Retail Bag 与可用初值；运行时检查 RTK/NTU/自采数据。
- **When**: 执行数据审计、合成回归及至少一个真实数据窗口/完整序列的优化与重建尝试。
- **Then**: 成功时输出对应 `/home/ywj/slam_data/output/e_*` PCD 和报告；失败时保留明确错误、失败阶段和有效性标记；缺失数据集在实验矩阵中为 `NOT_RUN/MISSING_INPUT`，不得生成虚假指标。
- **Pass Condition**: Bright 审计与至少一个真实窗口的“成功结果或可复现失败证据”存在；所有缺失输入均被明确列出；不宣称 E10 多数据集 superiority 已完成。
- **Evidence**: 真实 run 目录、PCD 链接/校验、实验矩阵状态、缺失输入清单。

## Open Questions
- [ ] RTK-SLAM、NTU VIRAL 和新增自采场景在本机的具体路径与参考几何需后续提供；这不阻塞代码和 Bright/Retail 适配建设。
- [ ] 各公开 Bag 的真实相机曝光中点和硬件时间偏移需独立标定；未知时保留配置来源与不确定标记。
- [ ] 真实数据上的精度收益和“超越 FAST-LIVO2”结论留待 E03–E10 实验闸门，不由本轮代码完成自动保证。
