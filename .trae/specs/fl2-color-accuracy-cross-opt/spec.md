# FL2 点云着色精度交叉对比与方案内部优化 - 需求规格

## Overview

- **Summary**: 以 FL2 最终彩色点云的投影/颜色准确度为目标，复用 D 已统一的
  LIO/VIO 分拆端口、消息、深度服务和轨迹记录，对 F0/FV/FA/FB/FC 及必要的
  原生 FL2 基线做可对账的交叉实验；把位姿、时间/外参、几何和取色融合四个
  因素分开测量，再对 FL2/D 侧做单变量、可回退的内部优化。
- **Purpose**: 现有矩阵主要证明因子通路和轨迹存在，不能回答“哪种组合着色更准、
  错色来自哪里、应该优化什么”。本任务建立同数据、同窗口、同点集/同图像的
  对比方法，避免把 applied 数量、轨迹差异或点云密度当成着色精度。
- **Target Users**: 负责 FL2、D 组合层、A/B/C 视觉方案及点云着色质量的研发人员。

## Goals

1. 复用现有 Retail_Street/banner4 轨迹、因子 trace、PCD 和标定，先盘点哪些
   比较可直接做、哪些必须补录逐帧点云/图像或重新回放。
2. 建立可复现的 FL2 着色评价：同一物理点/ surfels 在多视角下的投影光度一致性、
   可见表面栅格颜色污染、几何分层与覆盖率，并输出逐帧/逐 patch 数据。
3. 将交叉结果按“轨迹修正、图像时间/滚动快门、外参、点云几何、取色/融合策略”
   归因，而不是笼统归结为 LIO 精度。
4. 在 FL2 与 D 适配/着色边界内实施有证据支持的最小优化；每次只改变一个主要
   变量，保留开关、原始轨迹和回退路径。
5. 在未参与参数选择的时间窗/视角及第二个数据集上验证；无真值时只报告相对
   精度和自一致性，不做绝对 ATE 或“已接近真值”的宣称。

## Non-Goals

- 不重写 A/B/C 视觉主 pipeline，不为某一组放宽残差、深度、质量或更新门限来
  制造更高 applied 数。
- 不把 C 独立 VIO 世界经 Sim3 对齐后冒充宿主世界，不混用 raw/pre/post/VIO 轨迹。
- 不把点域 RGB 标准差、全图椒盐率、最近邻距离或点数单独作为着色精度结论；
  这些只能作为已注明混淆的诊断。
- 不在本任务中承诺完整序列 ATE 排名、实时性提升、全场景泛化或跨数据集绝对精度。
- 不回滚、格式化、暂存或提交其他 agent 的未提交改动，不覆盖正在使用的安装/输出目录。

## Background & Context

- D 的 `unified-abcd-cross-experiment` 已完成统一消息 schema v3、pose/image/host
  时间、T_il/T_ic、因子去重、深度服务、pre/post 轨迹和 ABC runner。
  其 Retail 记录中 F0/FV/FA/FB/FC 均有轨迹和因子统计，例如 FA 227 published/
  177 applied、FB 445/91、FC 27/1；这些数字不是颜色或精度指标。
- 当前统一 Super-LIO 状态已确认按 T_wi；A/B 的 lidar 因子由公共桥转换，C 使用
  imu/T_ic 与宿主米制深度。上一轮 C 独立桥的 `scale_valid`/future 结论不能直接
  套用到 D 当前 exporter。
- FL2 原生 `LIVMapper::publish_frame_world()` 只在 `lio_vio_flg == VIO` 时使用
  `vio_manager->new_frame_` 和 `img_rgb` 给 `pcl_wait_pub` 中的世界点取色；
  LIO-only 分支发布强度点。分拆 LIO 节点的 hook 本身不会自动生成等价彩色地图。
- FL2 图像切刻、`last_lio_update_time` 和扫描尾可能不同；原始图像 header、
  `img_time_offset`、曝光时刻、滚动快门与轨迹插值都可能影响投影。
- `docs/POINTCLOUD_QUALITY_METRICS.md` 已证明点域颜色指标无效，栅格颜色指标
  也受前后层投影碰撞和空洞填充影响；Q4 只能诊断，必须做深度分层和 patch 统计。
- 现有 `tools/render_sharpness.py`、`pointcloud_ghost_eval.py`、`ghost_vs_ref.py`、
  `color_consistency.py`、`lio_color_factorial.py` 可复用部分实现，但它们的相机
  模型、PCD 布局、轨迹坐标系和采样假设并不完全统一，使用前必须校验。
- `/home/ywj/slam_data/pcd/retail_street_livo_official/` 的官方彩色地图与轨迹可作
  参考数据，但不是独立真值；现有 FA/FB/FC 目录主要是 TUM、日志和 trace，并无
  足够逐帧彩色点云支持直接重算最终地图颜色。

## Functional Requirements

- **FR-1 证据清单与窗口对齐**: 对每个已有运行记录 bag、起止时刻、配置哈希、
  轨迹 topic/类型、factor sequence、节点退出状态和可用点云；建立统一时间窗。
  无法对齐或缺少必要输入的组标记为 `not_comparable`，不得用 null 伪造 0。
- **FR-2 共同着色输入**: 支持从录制的逐帧 body/world 点云、图像、相机模型和
  T_wi/T_il/T_ic 重放着色；同一实验固定点集、图像集合、投影模型、遮挡规则和
  像素采样。分别保留“同一点集换轨迹”和“各组自身点云”两种实验。
- **FR-3 多视角光度评价**: 对可见 surfels/三维点，在留一视角或独立参考视角下
  计算投影误差；同时保存原始 RGB 误差与曝光/亮度归一化误差、梯度/边缘误差、
  有效观测数、深度一致性和覆盖率。被遮挡、越界、后方点和深度无效样本必须剔除
  并计数，不能按颜色误差 0 处理。
- **FR-4 栅格与几何诊断**: 在共同 ROI 内按 patch、表面深度层和高/低纹理区域
  输出可见表面颜色不一致、椒盐/边缘指标；同时输出点到面法向/切向偏离、局部
  厚度和点数/覆盖率，用于区分几何错位与纯取色问题。
- **FR-5 单变量交叉实验**: 至少覆盖 F0（无视觉因子）、一种真实重投影/位姿因子
  组和 FV（FL2 proxy VIO）或原生 FL2 基线；按需要增加 FA/FB/FC。先跑轨迹/时间/
  外参/颜色规则的离线 Factorial，再决定在线补跑，不反复选择性重跑。
- **FR-6 方案内部优化**: 允许在 FL2 算法/着色路径或 D 的 FL2 适配层实现由证据
  支持的最小修改，例如图像时间/曝光中心、滚动快门插值、因子与图像帧配对、
  IMU 前向/锚点同步、可见性筛选或多视角颜色融合。不得同时混合多个未验证改动。
- **FR-7 安全与回退**: 新参数有明确默认值、物理单位和生效日志；关闭新路径后
  能恢复原行为。错误外参、非有限值、时间越界、深度缺失和因子异常必须 fail-closed。
  不通过放大更新限幅或放宽门限换取短期颜色指标。
- **FR-8 验证与交付**: 保存配置、源码 hash、命令、逐帧/逐 patch 结果、图像证据、
  测试和节点退出码；更新 D README 的 FL2 着色支持矩阵与结论。最终差异仅限本任务
  白名单，不包含构建产物、bag、PCD 或其他 agent 的无关修改。

## Non-Functional Requirements

- **NFR-1 可复现**: 所有评价脚本可从命令行重跑，输入路径、时间窗、相机参数、
  轨迹类型、采样种子和指标参数写入 JSON；中间大文件放输出目录，不入仓库。
- **NFR-2 数值正确**: PCD 字段按 `SIZE×COUNT` 解析，RGB 按位重解释；T_wi/T_wl、
  光学/IMU/LiDAR 坐标轴、畸变/rectify 和 scale 必须有合成数值测试。
- **NFR-3 统计诚实**: 以帧或 patch 为独立样本给配对差值、bootstrap/区间和方向
  一致率；点数、密度、覆盖率、纹理强弱和曝光变化单独报告，避免全图单一均值。
- **NFR-4 资源隔离**: 编译/回放限制并行与 CPU，使用独立 domain 和原子新输出目录；
  只清理本脚本记录的 PID，不进行全局 pkill，不覆盖其他 agent 的构建或结果。
- **NFR-5 最小侵入与兼容性**: 优先离线评价和 D 适配层修改；若必须修改 FL2 fork，
  保持原入口和默认行为可回退，不改变消息 ABI 的隐式含义，不重排无关代码。

## Constraints

- **Technical**: ROS 2 Humble；FL2 19D 状态与体素地图；Super-LIO 18D；OpenCV/PCL/
  Eigen/Sophus；现有 D 工作区和未提交改动；WSL CPU 0–13；FastDDS domain <=200。
- **Data**: 主数据集为 `/home/ywj/slam_data/livo_bag/Retail_Street`，复核集为
  `/home/ywj/slam_data/livo_bag/banner4_one_ros2`。Retail 的 C 组需从 bag 起点
  初始化，不能默认从第 20 s 起播仍有足够地标。
- **Calibration**: Retail 使用 D 新增的
  `config/retail_camera_intrinsic.yaml` 与 `config/retail_fastcalib.txt`，scale=0.5
  只应用一次；banner4 使用 FL2 `camera_hik_pinhole.yaml` 和对应外参。两个序列的
  `img_time_offset` 不得互相复用。
- **Evidence Limits**: 官方地图/轨迹不是真值；历史 summary 缺少彩色点云时不能
  回溯计算不存在的指标；不同窗口、点集、图像集合或曝光处理的结果不能直接排名。
- **Concurrency**: 主工作树和 D/FL2 可能有其他 agent 的新改动。每次构建和实验前
  记录实际 source hash；若接口已变化，先重新核对，不凭旧行号修改。

## Assumptions

- 同一 bag 的原始图像、LiDAR 和标定足以支持离线重投影评价；若图像未录制到运行
  输出中，可直接只读访问原 bag，不需要重新录制整份图像 bag。
- 现有 pre/post TUM 与 LioFrame 具有可对齐的 pose_time；若只有 ROS header 或
  录制墙钟而没有统一 pose_time，需先通过日志/消息轨迹验证，不能盲目按行号配对。
- 短窗可以用于定位机制和相对比较，但不能证明完整序列漂移、闭环或精度收益。
- 颜色一致性并非唯一目标：过强平滑、只保留近视角或丢弃高误差点也可能降低表观
  误差，因此必须同时报告有效覆盖率、几何误差和纹理/边缘保真。

## Acceptance Criteria

### AC-1: 现有数据可比较性有明确审计

- **Type**: `rule`
- **Given**: 现有 Retail/banner4 运行目录、轨迹、trace、PCD 和 README 结论。
- **When**: 按统一时间窗和输入清单审计 F0/FV/FA/FB/FC/原生 FL2。
- **Then**: 每组标记为“可直接评价 / 需补录 / 不可比较”，并列出缺失字段、轨迹类型、
  实际覆盖区间和节点状态；不存在把不同窗口或不同点集直接排名的表格。
- **Pass Condition**: 生成机器可读 evidence manifest，至少核对一个现有 FA/FB/FC
  目录的 TUM 时间范围和 factor trace；缺失数据不被填成 0。
- **Evidence**: `evidence_manifest.json`、窗口对照表和复跑清单。

### AC-2: 着色评价器数值与坐标口径通过验证

- **Type**: `rule`
- **Given**: 合成非单位 T_wi/T_il/T_ic、已知像素投影、已知时间偏移和人工颜色/
  几何扰动，以及至少一份真实 PCD/轨迹样本。
- **When**: 运行 PCD 解析、投影、遮挡、多视角光度和栅格评价。
- **Then**: 点/像素/坐标轴/外参/时间对应正确；注入已知像素偏移、旋转或颜色错误
  时指标按预期单调变化；被遮挡和越界样本不计为零误差；密度/覆盖率有单独统计。
- **Pass Condition**: 自动化测试全部通过，真实样本可重跑；同输入两次结果一致。
- **Evidence**: 测试日志、合成基线、配置快照和指标 JSON。

### AC-3: 完成同口径交叉对比与归因

- **Type**: `rule`
- **Given**: 同一数据窗口内的基线与至少一个视觉因子组，以及可用的 FV/原生 FL2
  参考；若历史数据不足则只补跑必要组。
- **When**: 分别在相同点集替换轨迹、在各组自身点云重放，并运行时间/外参/取色
  单变量对照。
- **Then**: 输出每组的多视角光度误差、颜色一致性、覆盖率、几何诊断和逐因子
  轨迹变化；明确主要误差来自轨迹、时间、几何还是取色/融合，不能只报告 applied。
- **Pass Condition**: 至少形成 F0 与一个视觉组的可配对结果，以及一个颜色规则或
  时间假设的对照；不可用组有明确 blocked/not-run 原因。
- **Evidence**: 对比表、逐帧/patch CSV、代表性渲染图和归因结论。

### AC-4: 内部优化经过单变量接受/拒绝验证

- **Type**: `rule`
- **Given**: AC-3 指向的首要可修改原因和至少一个可回退候选实现。
- **When**: 每次只改变一个主要变量，在独立调参段选择参数，并在未参与选择的
  时间窗/视角及第二个数据集复核。
- **Then**: 保留原行为开关和原始轨迹；记录候选的接受或拒绝及原因。若声称改善，
  必须在相同有效样本规则下满足：主光度/颜色指标配对差值的 95% bootstrap 区间
  低于 0，且覆盖率下降不超过 5 个百分点、几何诊断没有超过噪声范围的恶化。
- **Pass Condition**: 至少完成一个候选的完整验证；若所有候选被拒绝，也必须给出
  负结果、数据和不再继续盲目调参的依据，不得把“代码已修改”写成“精度已提升”。
- **Evidence**: 消融表、验证集/第二数据集结果、回归测试、开关和回退命令。

### AC-5: 实验可复现且改动隔离

- **Type**: `rule`
- **Given**: 本任务的脚本、配置、FL2/D 修改和所有实验输出。
- **When**: 从记录的命令重跑评价/测试，并检查工作树差异。
- **Then**: 输出目录原子新建，参数/source hash/节点退出码齐全；修改仅位于本任务
  白名单，未触碰 A/B/C 主算法或其他 agent 的无关文件，无构建产物/PCD/bag 入库。
- **Pass Condition**: 语法/单元测试/必要 Release 构建退出码 0；逐文件状态清单与
  白名单一致；未提交 Git。
- **Evidence**: 构建测试日志、`git status/diff --name-only`、manifest。

### AC-6: 结论边界与可解释性

- **Type**: `rubric`
- **Dimension**: 着色精度结论的证据链和可复现解释。
- **Scale**: 1–5
- **Anchors**: 1 = 只给主观截图或 applied 数，混用轨迹/点集且无覆盖率；
  3 = 有同窗口指标和基本对照，但缺少留出验证或几何/颜色拆分；
  5 = 能从 manifest→逐帧/因子→点云/图像→patch 指标对账，明确主指标、样本选择、
  密度/曝光/遮挡限制、更新等级和未验证场景，不用自一致性冒充真值精度。
- **Pass Threshold**: >= 4
- **Evidence**: 最终报告、README 更新、代表图像和独立 Review。

## Open Questions

- 若现有 bag 缺少评价所需的某些图像/点云字段，优先从原 bag 只读补算；只有无法
  离线恢复时才补跑在线组合。
- 若 F0 与视觉组的轨迹差小于时间/外参引起的投影误差，优先优化时间/外参，
  不继续加大视觉因子权重。
- 若第二个数据集无法完成初始化或缺少共同 ROI，保留该限制，不用跨数据集绝对
  数值强行排名。
