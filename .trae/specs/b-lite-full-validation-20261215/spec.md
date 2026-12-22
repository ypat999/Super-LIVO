# B-Lite 完整对照、真值评估、退化分析与重建验证 - 需求与验收

## Overview
- **Summary**: 对已实现的 B-Lite 光度/几何 ESKF 更新补齐早期总体设计中的完整三臂重复实验、NTU VIRAL 真值评估、当前光度路径 B4 信息分析、B5 最终轨迹重建验证、后验建图口径契约和更新前后可视化。
- **Purpose**: 回答“到底做了哪些实验、光度是否在独立真值和弱方向上有收益、输出地图是否改善、还有哪些结论不能成立”，而不是继续凭 Patch 计数或轨迹差暗示精度。
- **Target Users**: Super-LIVO/B-Lite 算法调试、彩色地图重建和实验评估人员。

## Goals
- 在 Bright、Retail、NTU `eee_03` 上建立同版本、同标定/时间/点云处理的纯 LIO、LIO+几何、LIO+几何+光度三臂结果，并做完整序列重复与完整性审计。
- 使用 NTU Leica 棱镜位置真值，按既定协议计算位置 ATE、明确口径的相对位移误差和 IMU 参照区间旋转误差；不伪造姿态真值。
- 对当前几何/光度信息分别做 LiDAR 强、弱方向投影，形成 B4 可观测性和是否允许退化门控/权重策略的证据化裁决。
- 区分“更新前 host 固定世界点建图”和“最终轨迹重建”，修正 Task 4 的文字/实现不一致，并提供不二次变换的回归证据。
- 对 Bright/Retail/NTU 代表序列执行最终轨迹重建及墙面、重复扫描、重影、覆盖率和全量 PCD 审计；若没有稳定收益，保留否定结论，不替换在线输出。
- 生成更新前后同视角 Patch 投影/残差可视化，使人能直接看见光度修正在哪里、方向如何、是否恶化。
- 所有完整回放均保留未体素降采样、未空间合并、未去重的 PCD，并输出可追溯配置、哈希和汇总。

## Non-Goals
- 不加入回环、PGO、全局 BA、历史状态克隆、滑窗、MSCKF、多帧颜色融合或在线 KNN 颜色融合。
- 不自动估计相机外参、图像时间偏移、rolling shutter、透视 warp、局部平面或完整地图点相关性；这些仍需独立缺陷证据和新的批准。
- 不修改 A/C、旧 B 估计器、FL2 主算法或无关 E 模块；不终止并行 A/relay，不 clean/revert、不 stage/commit/push。
- 不为得到“更好看”的结果扫描光度权重、RMS/NIS 门限、曝光参数、NTU 时间偏移或对齐方式；不根据测试集结果反复调参。
- 不把 ON/SHADOW 同时间戳轨迹差、训练/留出 SSE、PCD 哈希变化或点数变化称为 ATE/RPE、绝对精度或彩色精度提升。
- 不删除既有 run/PCD，不覆盖旧结果；不把 B5 实验性重建自动替换为在线 SLAM 输出。
- 不把另一项 E Task 8 多帧光度 BA 并入本次工作。

## Background & Context
- 原 `.trae/specs/b-lite-colored-map-esfk-20261215/tasks.md` Task 1–6 已完成；当前光度确实进入同一 ESKF，首次贡献和实际状态增量非零。
- 已完成 Bright/Retail 完整 SHADOW 和完整光度 ON，但最终版本缺少同口径完整三臂重复；Retail 未见同版本纯 LIO/几何-only 基线。
- Bright 旧几何 ON 曾做两次，但其观测步长、图像去畸变、标定和审计版本与当前光度版不同，不能直接充当最终三臂。
- NTU `eee_03` bag、Leica GT、官方标定说明和 `tools/odom_vs_gt.py` 已存在；B-Lite 尚未完成该序列回放和真值评估。
- B2.5 只分析过旧几何路径的 Lambda_L/Lambda_V；当前 `H_pose` 是几何+光度合计，尚不能分别回答光度的弱方向贡献。
- 当前在线顺序是“历史地图观测→ESKF→使用更新前保存的 host 和已去畸变 body cloud 建图”，并非“使用后验 host 重新变换当前扫描”。原 Task 4 描述与实现存在口径差异。
- 当前 `scan_undistort_full_` 已含帧内去畸变和 LIO delta 修正，不能把它当原始扫描再次完整去畸变。
- 输出盘 2026-12-15 仅剩约 3.4 GB；C 盘约 186 GB 可用。为容纳完整实验矩阵，批准后将在 `/home/ywj/slam_data/output/b_lite_20261214/full_validation_20261215/runs` 保留逻辑入口，实际大文件放在 C 盘新实验目录的目录联接/符号链接目标中；不得影响其他任务文件。

## Functional Requirements

### FR-1 实验矩阵与可复现运行
- 三个数据集均使用同一最终 B-Lite 源码/ELF 和各自已核验的标定、时间偏移、图像缩放、观测 stride、雷达时间修复。
- 每袋定义三臂：`off`（视觉更新和前端观测关闭）、`geometry`（保留几何 KLT–LiDAR 更新，`photometric_enabled=false`）、`photo`（几何+光度，预注册来源帧留出继续用于评价）。
- Bright/Retail 每臂至少两次有效完整序列重复；NTU 至少一次完整三臂，若出现异常或不可复现，再补第二次而不是只保留较好的一次。
- 每次运行保存 run_info、实际 ROS 参数、源码/ELF/核心库哈希、bag 信息、开始/结束时间、退出状态、消息计数、TUM、逐帧审计和 PCD。
- 任何提前终止、覆盖不足、轨迹发散、异常退出或磁盘写失败均标为无效，不得进入收益统计。

### FR-2 NTU 接入与独立位置真值
- 复用 NTU 已转换 ROS2 bag、`/os1_cloud_node1/points`、`/imu/imu`、`/left/image_raw` 和官方相机/LiDAR-IMU/LiDAR-camera 标定；接入前记录话题类型、分辨率、时间域和外参方向核验。
- 所有臂使用同一 NTU LIO 配置和时间约定；若发现缺少必需的既定 `lidar_time_offset`，只允许按官方配置恢复，不做偏移扫描。
- 估计 body 原点先变换到 Leica 棱镜：`p_prism=p_body+R_body*t_body_prism`，`t_body_prism=[-0.293656,-0.012288,-0.273095] m`。
- 使用 0.1 s 真值关联阈值、无尺度 SE(3) Umeyama 对齐，报告有效样本数、覆盖率、总时长、ATE RMSE/中位/P95/max 和五段误差。
- 另报告不做尺度估计的固定 10 s/30 s 相对位移误差，明确其为 translational RPE 指标及对齐坐标系；旋转只报告 IMU 参照的 0.1 s 区间 RPE、常值外参旋转拟合和时间偏移处理，不声称存在姿态 GT。

### FR-3 当前光度 B4 信息分解
- 在不改变 H/r/R、更新、地图选择和轨迹的前提下，额外导出同一首次线性化时刻的 `Lambda_V_geom6`、`Lambda_V_photo6`、合计 `Lambda_V6` 和既有 `Lambda_L6/P18`。
- 校验 `Lambda_V_total=Lambda_V_geom+Lambda_V_photo`，且与既有 `H_pose` 在数值容差内一致；光度关闭时 photo 块为零。
- 沿用 B2.5 的 6 维位姿布局 `[right-body rotation, world translation]`、L=1 m 尺度和最弱/最强各三维子空间；分别统计几何、光度、合计信息落入 LiDAR 弱子空间的能量比例、弱/强信息比、P18 方差变化和帧间分布。
- 报告 Bright/Retail/NTU 按场景、运动、退化状态和帧的覆盖，不只报告聚合中位数；明确子空间投影不等于统计独立性或严格联合协方差。
- 形成退化门控/权重策略的 go/no-go 裁决。只有在弱方向贡献可信、覆盖足够且不依赖权重扫描时才允许提出最小门控实现；否则保持现状并记录 no-go 原因。

### FR-4 后验建图契约与防二次变换
- 将 Task 4 和设计文档修正为：“历史地图先观测、ESKF 后更新；当前扫描随后使用更新前保存的 host 与已去畸变 body cloud 建图，`p_w` 插入后固定”。
- 增加回归测试或可执行数值验证：同一 body 点不会同时应用 post-update host 和第二次 delta 变换；当前帧新地图项不能被同帧观测。
- 若另设“后验 host 建图”实验开关，必须使用未变换 body/raw 点的明确坐标契约并单独验收；默认行为不变，不得把该实验开关冒充原 Task 4 已完成内容。

### FR-5 B5 最终轨迹重建与地图代理指标
- 为 Bright/Retail/NTU 至少一组可比较的 `off`、`geometry`、`photo` 完整轨迹保存/恢复每帧 body 点、原始逐点时间及必要的传播/修正记录，或直接从原始 bag 与轨迹重建；不得对已 world 化的 PCD 再乘轨迹。
- 区分两种产品：
  1. `final-host reconstruction`：只把已确认坐标语义的 body cloud 用指定最终 scan-end 轨迹变换到世界；
  2. `per-point re-deskew`：使用原始点时间和帧内运动重新去畸变，再应用最终轨迹。
- 若实现 per-point re-deskew，必须通过合成匀速旋转/平移和已知扰动测试，证明没有重复应用旧 delta；若数据不足以支持，则只能交付 final-host reconstruction，并把完整重去畸变标为受数据限制，不得混称。
- 对同一输入扫描、同一体素/平面拟合尺度（仅用于地图评价，不用于 PCD 输出后处理）比较墙面平面芯区多峰间距、去曲率/法向厚度、重复扫描分离、文字边缘重影、覆盖率和点数。
- 前视墙面与侧墙均需覆盖；指标常量在看结果前固定。另注入已知 0.05°/0.1°/0.2° 旋转扰动验证指标单调性。
- 报告每个数据集和每种重建的结果；没有独立几何/颜色真值时，只称“地图代理指标”，不称绝对精度或彩色精度提升。

### FR-6 更新前后 Patch 可视化
- 对 Bright/Retail 各至少一个短段和 NTU 代表段，输出同一相机、同一尺度的 before/after 灰度或 RGB 投影叠加。
- 每个可见样本记录 anchor/source frame、`p_w`、更新前后 uv、深度、gain/bias、残差/RMS、接受/留出/回滚状态；留出样本不得被用于更新。
- 至少覆盖典型改善、恶化、越界/拒绝和回滚案例；图像与 CSV 可按 frame/anchor 对照。
- 可视化只是诊断，不改变图像、状态、PCD 或观测选择；默认关闭，避免完整序列产生大量图像。

### FR-7 最终报告与独立复核
- 生成机器可读总汇总，列出每个 run 的有效性、数据规模、重复性、三臂轨迹差、NTU ATE/RPE、B4 指标、B5 地图指标、PCD 哈希和结论限制。
- 明确区分：机制生效、端到端轨迹差异、独立位置精度、地图代理改善、颜色真值精度。
- 所有新增诊断/评估代码通过既有 CTest 和新增回归；最终进行一次独立只读审查，所有可执行发现修复后再审。

## Non-Functional Requirements
- **NFR-1 不改变默认估计**: B4 分解、可视化、评估和文档修正不得改变默认 H/r/R、随机/KLT 顺序、ESKF 状态或 PCD；诊断版 SHADOW 的 TUM/PCD 必须与基线一致。
- **NFR-2 可复现**: 离线顺序喂包，固定 domain≤230、CPU、线程、ROS 环境和配置；保存所有参数和哈希，重复 run 可逐位或按已声明的四元数舍入容差比较。
- **NFR-3 有界存储**: 诊断 CSV/图像和原始重建缓存采用明确上限；大文件放批准的 C 盘实验区，WSL output 下保留逻辑入口和哈希清单，不复制不必要的完整 PCD。
- **NFR-4 全量 PCD**: 主 PCD 禁止体素降采样、空间合并/去重；评价用体素/平面处理必须只读且输出到单独指标缓存，不得覆盖主 PCD。`split.rgb_voxel_size=0`。
- **NFR-5 证据完整**: 不用短窗代替完整序列，不用单次最好结果代表重复性，不隐藏失败 run；缺失真值/标定/逐点时间时明确标 blocked 或有限口径。
- **NFR-6 范围控制**: 优先复用现有工具和最小只读钩子，不改 Super-LIO 主更新、状态维度、地图插入顺序或并行 A 任务。

## Constraints
- **Technical**: C++17/Eigen/OpenCV/ROS 2 Humble；Python 评估使用 numpy/rosbags；沿用 `PostDeltaExternalObserve()` 和 `UpdateObserveFull()`。
- **Coordinates**: `r=z-h`、`H=∂h/∂δx`；ESKF 顺序 rot 0–2、world p 3–5、v 6–8、bg 9–11、ba 12–14、g 15–17；NTU 棱镜杆臂必须用估计姿态旋转。
- **Data**: Bright/Retail 完整序列参数沿最终光度 ON；NTU 使用 `eee_03` 和官方标定，不与 Bright 的相机/时间参数混用。
- **Process**: 复杂命令写 `/tmp/*.py` 或 `/tmp/*.sh` 经 WSL 执行；不覆盖旧 run；不主动创建无关文档，本规格/任务/审查文件除外。
- **Disk approval**: 实际大文件写入 C 盘新实验目录并从 WSL output 建立目录联接，是本次规格批准的一部分；不得写入其他用户目录或删除旧数据。

## Assumptions
- NTU 已转换 bag 的图像、点云和 IMU 可被现有离线 reader 读取；若消息类型或 QoS 不兼容，只做必要适配，不更换传感器子集。
- `tools/odom_vs_gt.py` 的 NTU 协议实现与官方说明一致，但仍需用小样例验证杆臂、时间和 SE(3) 方向后才能批量引用。
- Bright/Retail 无独立姿态/位置真值，因此只能做重复性、相对轨迹和地图代理评价。
- B4 的弱方向子空间和 P18 诊断是线性化信息分析，不能证明跨 Patch/跨帧统计独立。
- B5 的地图指标可能仍受点云稀疏性、动态物、平面拟合和轨迹之外的传感器误差影响；负结果是有效实验结论。

## Acceptance Criteria

### AC-1: 完整三臂矩阵与重复性
- **Type**: `rule`
- **Given**: 最终源码、固定配置和完整 Bright/Retail/NTU bag。
- **When**: 按 FR-1 运行 off/geometry/photo 及规定重复。
- **Then**: 每个有效 run 有完整收包/覆盖、退出状态、TUM、计数和全量 PCD 审计；无效 run 单独列出且不进入统计。
- **Pass Condition**: Bright/Retail 每臂至少两个 PASS；NTU 三臂各至少一个 PASS；重复轨迹差异有数值报告，所有主 PCD 点数与 dense 记录一致且无体素化/去重。
- **Evidence**: run 目录、`run_audit.json`、`experiment_matrix.json`、重复轨迹/PCD 比较和哈希。

### AC-2: NTU 真值 ATE/RPE 协议正确
- **Type**: `rule`
- **Given**: NTU `eee_03` 估计轨迹、Leica GT、棱镜外参和 IMU。
- **When**: 执行时间关联、杆臂补偿、SE(3) 位置对齐和 RPE 计算。
- **Then**: 输出可复现的样本数、覆盖、位置 ATE、10 s/30 s 相对位移误差和 IMU 参照区间旋转误差；明确无姿态 GT。
- **Pass Condition**: 合成样例验证杆臂旋转、0.1 s 缺测剔除和 Umeyama 方向；三臂结果使用同一协议且 JSON 可重算；不得把 SE(3) 对齐 ATE 称为无对齐漂移或姿态 ATE。
- **Evidence**: 评估单元测试、`ntu_ate_rpe.json`、逐样本误差、对齐变换、时间偏移和轨迹/误差图。

### AC-3: 光度信息可分离且 B4 裁决完整
- **Type**: `rule`
- **Given**: 同一首次线性化的 LIO、几何、光度信息块。
- **When**: 分别投影到 LiDAR 强/弱子空间并汇总 P18。
- **Then**: 几何/光度/合计矩阵闭合，弱方向覆盖、能量比例、信息比和方差变化可按帧追溯，并形成 go/no-go 结论。
- **Pass Condition**: 数值闭合测试通过，photo-off 时为零；三数据集均有结果或明确的数据不足原因；若 no-go，不通过调权重制造门控收益。
- **Evidence**: `information_frames.csv`、测试日志、`b4_observability.json` 和分场景报告。

### AC-4: 后验建图语义一致且无二次变换
- **Type**: `rule`
- **Given**: 更新前后 host、去畸变 body cloud 和新建地图项。
- **When**: 检查建图与 PCD 坐标变换路径并执行数值回归。
- **Then**: 文档准确说明使用哪个 host 和哪种 body cloud，当前帧不能观测自己的新地图项，同一 delta 不会重复应用。
- **Pass Condition**: 文档、代码和测试三者一致；默认轨迹/PCD 与最终基线一致，或任何差异被证明仅来自明确的新实验开关且默认关闭。
- **Evidence**: 更新后的 tasks/design、回归测试、坐标变换数值用例和 SHADOW 一致性比较。

### AC-5: B5 重建口径与地图代理结论可复核
- **Type**: `rule`
- **Given**: 同一原始/body 扫描、参考轨迹、比较轨迹和固定地图评价参数。
- **When**: 执行声明口径的最终 host 或逐点重去畸变重建、已知扰动和地图指标计算。
- **Then**: 输出 off/geometry/photo 的墙面、重复扫描、覆盖率等指标及扰动单调性，并明确是否真正完成 per-point re-deskew。
- **Pass Condition**: 不存在 world 点二次乘轨迹；合成运动测试通过；前视/侧墙和失败/缺数据案例均报告；没有真值时不宣称绝对精度提升。
- **Evidence**: 重建清单、坐标语义、测试、`b5_map_metrics.json`、扰动实验、PCD/视图和代表性截图。

### AC-6: 可视化能定位 before/after 修正
- **Type**: `rule`
- **Given**: 选定的 Bright/Retail/NTU 代表帧及 Patch 审计。
- **When**: 生成更新前后同视角叠加和配套 CSV。
- **Then**: 可按 frame/anchor 找到 uv、残差、增益、状态和失败原因，并覆盖改善/恶化/越界/回滚。
- **Pass Condition**: 图像数量与清单一致，坐标/投影经测试或抽点核验；可视化开启不改变 TUM/PCD。
- **Evidence**: PNG 图集、`patch_visualization_manifest.csv/json` 和 SHADOW 对照。

### AC-7: 结论与证据边界
- **Type**: `rubric`
- **Dimension**: 实验结论的可追溯性和诚实性
- **Scale**: 1-5
- **Anchors**: 1 = 只报最好结果或把轨迹差当 ATE；3 = 有完整表格但混淆对齐、真值、重复性和地图代理；5 = 每类结论分开，失败/无效/缺失数据完整，三臂和重复可重算，明确 no-go 与未解决模型限制。
- **Pass Threshold**: >= 4
- **Evidence**: 总汇总、独立审查、run 清单和最终报告。

### AC-8: 独立审查与回归
- **Type**: `rule`
- **Given**: 全部代码、测试、任务证据和实验汇总。
- **When**: 队列排空后由全新只读审查者复核。
- **Then**: 所有 AC 均有独立证据，可执行 finding 被修复并复审。
- **Pass Condition**: 最新 Review 为 pass，无 actionable finding；既有及新增 CTest/评估测试通过。
- **Evidence**: `review.md`、审查报告、测试日志和修复记录。

## Open Questions
- 无阻止启动的产品问题。C 盘实验目录和 output 下符号链接需在批准本规格时一并确认。
- 若 NTU 官方既有时间配置与当前代码默认值不一致，按已核验官方配置恢复属于 FR-2，不属于调参；仍不一致时记录 blocked，不扫描偏移。
- 若原始逐点时间/帧内运动数据不足以支持 per-point re-deskew，允许交付明确标识的 final-host reconstruction；是否还需为完整重去畸变增加原始数据录制，由实施证据和依赖决定，不能静默降低验收口径。
