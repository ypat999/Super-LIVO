# FL2 点云着色精度交叉对比与优化 - 实施计划

## Task 1: 审计现有运行、轨迹与彩色点云可用性

- **Status**: `completed`
- **Review R1 补充**: 审计结论仍成立；历史 scan 颜色数值因 I-1 外参 bug 全部降级为旧口径，不能用于精度结论。
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 读取 D 统一契约后的 README、summary、manifest、factor/export trace、TUM 和节点状态，锁定 Retail/banner4 的候选组与时间窗。
  - 盘点现有 PCD、逐帧 body/world 云、原图、相机标定、轨迹 topic 类型及时间字段；确认哪些结果能支持最终地图颜色评价。
  - 记录当前 D/FL2/消息 source hash 和工作树边界；不修改其他 agent 文件。
  - 输出 evidence manifest，将每组分为 `ready_offline`、`needs_replay`、`not_comparable` 或 `blocked`。
- **Acceptance Criteria Addressed**: AC-1, AC-5
- **Test Requirements**:
  - `rule` TR-1.1: 至少核对 F0、FA/FB/FC 中一个真实因子组、FV 或原生 FL2 的 TUM 行数、首末时间和 trace 行数；数值来自文件而非推测，缺失为 null。
  - `rule` TR-1.2: 对每组明确点集来源、轨迹类型（raw/pre/post/VIO）、图像时间域、窗口和节点退出状态；无法对齐的组禁止进入同表排名。
  - `rule` TR-1.3: 形成本任务允许修改的路径白名单和初始 `git status` 证据，不回退/暂存/提交已有改动。
- **Notes**: 优先检查 `/tmp/unified_retail_fl2_023639`、`/tmp/unified_abcd_fl2_014149` 及 `/home/ywj/slam_data/pcd/retail_street_livo_official`；若 `/tmp` 已清理，以仍存在的 summary/归档为准并标记缺口。
- **Completion Evidence**:
  - 机器可读清单：`/home/ywj/slam_data/output/fl2_color_accuracy_20261207/evidence/evidence_manifest.json`；初始工作树：同目录 `initial_git_status.txt`。
  - 核对 11 个运行目录。`unified_retail_fl2_023639/FA/FB/FC` 分别有 pre/post TUM 434/434、412/412、427/427 行；FB trace 有真实 applied 记录，FC 有 export trace。F0/FV 位于 `unified_retail_fl2_022913`，pre/post 各 99/373 行，FV 另有 270 行 `vio_post.tum`。
  - 所有目录均缺逐帧 body/world 点和可关联的图像观测，统一标为 `needs_replay`，不能直接计算最终地图颜色。`unified_abcd_fl2_014149` 无 TUM，标为 `blocked`。
  - Retail bag 的 image/lidar 首 header 均为 `946685437.499511`，与 TUM 同钟域；`img_time_offset=0.1`。跨组轨迹因独立初始化不能直接做绝对比较，同组 pre/post 可在同一世界系比较。
  - 本任务允许修改：`.trae/specs/fl2-color-accuracy-cross-opt/`、`solution_d_fastlivo2/` 中本任务新增的评价/录制/运行文件及必要 FL2 适配、`third_party/FAST-LIVO2-ROS2/` 中经证据确认的最小开关路径；A/B/C 主算法、Super-LIO 和其他 agent 文件不触碰。

## Task 2: 建立并验证统一着色/投影评价器

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 D 的 `solution_d_fastlivo2` 现有工具边界或 `tools/` 中选择最小新增入口，复用 PCD、相机、位姿插值和 patch 统计实现；具体位置在实施前根据当前 D 结构确定。
  - 支持 binary PCD 的字段步长/COUNT/RGB 位解析、T_wi/T_wl/T_ic 和光学相机轴变换、图像去畸变模型及 scale。
  - 实现固定点集的多视角投影：深度/z-buffer 可见性、图像边界、遮挡、有效观测和留一视角；保存逐帧残差、颜色、深度和覆盖计数。
  - 输出共同 ROI/patch 的曝光归一化光度误差、RGB 误差、边缘/梯度诊断、栅格颜色污染和几何法向/切向指标；不将点域 RGB 标准差作为主指标。
- **Acceptance Criteria Addressed**: AC-2, AC-6
- **Test Requirements**:
  - `rule` TR-2.1: 合成至少三组非单位 T_wi/T_il/T_ic，验证 `T_wl=T_wi*T_il`、`T_lc=T_il^-1*T_ic`、像素投影和时间插值；已知像素偏移/颜色扰动与误差指标呈预期关系。
  - `rule` TR-2.2: 遮挡、后方、越界、无深度和未覆盖像素有独立计数且不按零误差进入均值；相同输入重复运行的 JSON 主指标一致。
  - `rule` TR-2.3: 在至少一份真实 Retail 或 banner4 PCD/图像上跑通，记录点数、有效投影率、视角数、patch 数和耗时；若官方 PCD 与轨迹不匹配，明确拒绝而非输出虚假分数。
  - `rubric` TR-2.4: 指标可解释性；scale 1–5；1=只有单一颜色均值，3=有投影误差和覆盖但缺几何/深度分层，5=光度、边缘、几何、遮挡、密度与 patch 区间可对账且限制清楚；threshold >=4。
- **Completion Evidence**:
  - **Review R1 修复**：`color_accuracy_scan_multiview.py`、`color_accuracy_scan_pairs.py`、`color_accuracy_scans.py` 通过 `scan_camera_transform()` 对每帧使用 `entry.extrinsic_il`；native 缺字段时使用显式 `--t-il`，新录制写入该字段；PCD CLI 增加 `--t-il`。`verify_scan_frames.py` 对 F0_holdout1/F0_imagestate1/FB_fb1/B4_one2 的 188 个 entries 对账：同刻 `T_wi` 与 pre TUM 一致，world 重建 P99 误差最大 3.13e-6 m（float32 量化）。新增非单位 T_il 合成测试，最终 **14/14 OK**，日志 `evidence/color_accuracy_tests_tilfix.log`。
  - 新增 `solution_d_fastlivo2/scripts/color_accuracy.py`、`test_color_accuracy.py`、`color_accuracy_scans.py`、`color_accuracy_scan_pairs.py`、`color_accuracy_scan_multiview.py`、`record_lio_points.py`、`record_native_scans.py`、`color_accuracy_native.py`；测试覆盖 PCD COUNT/RGB 位、三组非单位外参、非单位 T_il、时间插值、遮挡、独立拒绝计数、非法变换 fail-closed、相机 YAML、已知扰动单调性、大点数采样、留一视角整组排除和确定性。早期日志保留为历史。
  - **官方 PCD sanity 已按正确 T_il 重算**（`evidence/tilfix/official/`，`--t-il 0.04165 0.02326 -0.0284`）：offset 0.1 raw 观测 288899、多视图 276396、MAD=6.0、mean abs=10.552830；undistorted 观测 286080、多视图 273617、MAD=5.8333、mean abs=10.101585。raw 拒绝：pose=0、behind=3508、outside=904017、occluded=3576。offset 0.0/0.2 raw MAD=14.5714/14.0、mean=20.998605/20.393867，0.1 仍最优。旧缺 T_il 的官方数值只保留为历史，不作当前依据。
  - 同输入两个独立进程 `tilfix/official/repeat_a/b.json` 的 SHA256 均为 `2ebacb517f8667f95cf0c711bd2fcf3263855e781cffea58d389f99262df7218`，`cmp` 退出 0。最终参数、相机 K/D、T_il/T_ic 和输入 hash 均写入 JSON。
  - 发现 D 主 `ws/install` 的 Python 消息仍是旧 schema；统一 v3 overlay 位于 `/tmp/unified_abcd_ws/install`。录制脚本/source 已改用该 overlay，轨迹订阅改为 best-effort。
  - 新增 `--only-lio-cut-images`、`--image-pose-mode exact|nearest|interpolate`、`--pose-time-offset` 和按“点×图像整组排除”的留一视角残差。复用图像缓存时按请求时间窗过滤并校验图像模型。
  - `tools/geometry_texture_layers.py` 已补 K=20 PCA 平面厚度、查询点法向绝对距离和切向偏离，并有 Sobel 梯度/留一梯度向量误差与方向角；按厚度、纹理分层保留样本数，不剔除高误差层。当前有效分层为 `evidence/tilfix/*_paired_layers_window.json`；R1 前的旧分层仅作历史。
  - **Rubric TR-2.4 自评 4/5**：具备投影/遮挡/覆盖、共同观测配对、LOV、曝光归一化、几何法向/切向、纹理/边缘、patch 与拒绝计数；限制是没有独立真值、遮挡仍为单帧 z-buffer 近似，patch 为世界 XY 诊断而非完整表面参数化。

## Task 3: 同点集轨迹 Factorial 与交叉组对比

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 用同一批带时间和来源的 body/world 点、同一图像集合与相机模型，分别替换 F0/pre/post/FA/FB/FC/VIO 轨迹，分离“轨迹变化”与“点云/地图变化”。
  - 对各组自身点云再做一次端到端重放，区分纯位姿收益与点云密度/几何/地图更新差异。
  - 做图像时间偏移、外参小扰动和取色规则的单变量敏感性对照；参数范围依据已有时间标定和投影残差，不通过大范围搜索挑选最优测试集。
  - 以帧/patch 为独立样本输出配对差值、方向一致率、bootstrap 区间、覆盖率和几何诊断；保留失败/不可比组。
- **Acceptance Criteria Addressed**: AC-3, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 至少完成 F0 与一个真实视觉因子组在相同点集、相同图像/视角下的配对比较，并给出轨迹差值与投影误差的逐帧关联。
  - `rule` TR-3.2: 至少完成一个时间/外参/取色规则对照；每个实验只改变一个主要变量，配置和输入 hash 可复现。
  - `rule` TR-3.3: 输出哪些组可做端到端比较、哪些只能做轨迹重投影比较、哪些必须补跑；样本数和缺失原因明确，不把不同窗口的数字直接排名。
- **Notes**: 若现有 TUM 无足够时间分辨率或缺少 body 点来源，先补录/回放必要的 F0 与候选组；不一开始重跑全部矩阵。
- **Completion Evidence（含 Review R1 tilfix；旧数值仅作历史）**:
  - FB 固定同一 `post_visual` 相机位姿源后，pre/post 扫描修正差异≈0（当前 tilfix 数值见下文）。此前未固定相机源时的 -0.433 等“改善”来自 pre 缺帧导致的图像时刻 bracket/插值支持不对称，不能归因于视觉因子。
  - F0 `F0_imagestate1` 录制 48 个 LioFrame、94/98 条 pre/post TUM、193 条 `/lio/fl2/image_state_odom`、1251 条 IMU propagate。图像状态无重复时间戳，正常 LIO 切刻上与 pre 状态完全一致；VIO 分支的 `m.imu` 为空，不能把该话题当作已积分到 `vio_time` 的真实曝光位姿。
  - 早期“仅真实 LIO 切刻图 + 每扫描 ±0.45 s 近邻”实验（F0，15 张图、约 195.5 万观测、192 万留一观测）：post exact raw mean abs=4.449、LOV=8.897；IMU nearest raw=6.399、LOV=12.797；IMU interp ±50 ms 更差；post ±100 ms 也更差且覆盖显著下降。该设置只有近邻图、留一样本主要来自同一扫描，不能用来否定后续全窗多视角高频位姿结论；它只是否定统一 ±50/100 ms 时间偏移。
  - 原生单体 FL2 VIO 已跑通（`FV_native6`，362 条 `/vio/odom_lidar`、339 个同刻 body scans）。相对同刻 LIO 的 dp/dr 统计不依赖相机外参，仍为中位 0.0557 m/0.185°。曾按 `T_il` 平移假设算出 95 图、715 万共同观测的 LOV 改善，但 **R2 发现旧 native 索引没有 `extrinsic_il/point_frame`，无法从现存文件证明当时 NPZ 是 LiDAR 还是 IMU 坐标**；因此该颜色结果只保留为历史假设，不作为 AC 验收证据。新 recorder 写入显式外参，新 evaluator 对旧格式默认 fail-closed，只有另行审计后才允许 `--legacy-body-is-imu`。这不影响有逐帧外参的 F0/FB/B4 结论。
  - 拆分 F0 的 image_state/IMU-gate/offset 消融属于 R1 前旧外参口径，**具体数值作废**；只保留“统一 ±50/100 ms 无收益、IMU gate 的图像时刻 UV 差为 0”的方向性记录，若需引用数值必须用 T_il 修复版重跑。
  - `F0_holdout1` 的 45–65 s 前段旧数值同样作废；图像缓存只到 65 s，不能称 45–90 s。
  - **真正后段 tilfix（bag 65–98 s）**：328 张图、42 scans、5,500,355 共同观测、38,337 点；LOV=28.239106→21.650650，mean scan delta=-6.505913，iid CI [-6.670669,-6.339215]，5-scan 块 CI [-6.733108,-6.267546]，**42/42 改善**。按时间过滤的总观测 post/IMU=5,711,862/5,705,377（-0.113%），LOV 行=5,711,594/5,705,181；共同 LOV 行均为 5,500,109。见 `tilfix/compare_f0late_blocks.json`。
  - **tilfix 调参窗（实际 29 scans）**：833,618 共同观测的 LOV=21.167→17.241，scan 差 -3.983，5-scan 块 CI [-4.216,-3.721]，29/29。共同键分层（`tilfix/f0tune_paired_layers_window.json`）：all 21.167→17.241；厚度低/中/高改善 -3.124735/-4.101605/-4.872192；高纹理 P90 改善约 -6.403（窗口版）。各层使用相同 LOV 行。
  - 在线 B 取色位姿接口已存在：`split.cam_pose_topic` 写 `cam_pose_cache_`，`camPoseAtStamp()` 用它计算图像时刻 `T_wc`；扫描点的世界坐标仍由 `color_poses` 在 `t_cloud` 重建。`color.cam_pose_for_map=false` 时地图累积走宿主 LIO，不改变因子/定位轨迹。**注意：扫描时刻 LIO 与图像时刻 IMU 是有意的跨时刻分工，不能仅因两条缓存不同就判定为 bug。**
  - 在线覆盖守门结果：正常基线 `baseline_085639` 为 20 个彩色帧、color_valid=344125、最终 PCD 357936 点；`imupose_090004` 轨迹正常（84 行、max step speed 1.286 m/s），但 27 个彩色帧、color_valid=298619、PCD 298619 点，较基线 **−16.6%**，且显式记录的 4 个 `0/N` 帧全部为 0 有效点。`imupose_084612` color_valid=273991，`imupose_085222` 曾轨迹发散且 PCD 仅 40684 点。故在线候选未通过“覆盖下降≤5pp/点数不降低”守门，不得默认开启；`online/coverage_comparison.json`、`pcd_comparison.json` 保留证据。该下降不能单独归因于位姿公式，也不能否定离线同点集结果。
  - FA 补录两次均 blocked：`FA_fa1`（默认 exposure_pose=1）始终 `published=0`，早期无曝光位姿且后续 LIO 卡顿；`FA_fa2` 显式 `visual.use_exposure_pose=false`，有 18558 条有效约束但 `accepted=0/published=0/factor_trace.csv` 为空，LIO 仅约 102 帧。两次均无真实修正，不能写成“FA 着色无效”。FB_fb1 的 factor trace 有 3 条真实 applied（seq=4/8/18，rows=150/220/168），足以作为本轮真实视觉因子负结果。
  - **tilfix 重算**：`FB_fb1` 固定 `--image-pose-name post_visual` 后 25 scans、976.7 万共同观测（`max_points=12000`），LOV pre/post=23.447650/23.447655，平均差 `post-pre=+9.566e-6`，95% CI `[0,+2.870e-5]`，0/25 scans 改善。结论仍为无可测颜色收益；观测数与早期 75 万不同主要来自 T_il 修正后可见点增多，不能把两者绝对值混用。
  - 全新后段尝试 `F0_late1`（从 bag 85 s 起播）在约 13 s 内位置发散到数百米；`F0_repeat_long1`（从 20 s 起播至 115 s）在 corrected t≈946685521.4（bag 约 84 s）后出现 >5 m/s 跳变，最大 208 m/s。两段均不能作为留出精度证据；长跑 65–80 s 的稳定部分只能算重复运行复核。
  - banner4_one 官方 PCD sanity 的旧外参数值作废；已用 `--t-il 0.011 0.02329 -0.04412` 重算：8 视角、505,518 观测/502,504 多视图，raw MAD=0.5、mean=1.739790，见 `tilfix/banner4/banner4_fl2_raw.json`。它只证明第二数据集评价链路可运行，不与 Retail 横向排名。
  - **TR-3.1 满足（窄口径）**：F0 与真实视觉因子 FB 在各自同点集、同图像、固定相机位姿源下完成配对；FB 有 3 条 applied。`tilfix/fb_traj_color.csv/.json` 给出 25 scans 的 dp/dr—LOV 明细：只有 **scan sequence=40** 有非零 dp=2.795e-5 m、颜色差 +2.39e-4（真实 factor trace 的 applied 序号则为 factor seq=4/8/18，两者不是同一编号），其余 24 scans 全为 0；因此不能声称“视觉修正量与颜色改善相关”。F0 后段 `f0late_traj_color_scan.json` 的 42 scan 关联为 dp Pearson/Spearman=0.222/0.107、dr=0.014/0.023，仅弱相关。两组是**各自点集的组内 pre/post 或 LIO/IMU 配对**，不是跨世界系的 F0-vs-FB 绝对颜色排名。**TR-3.2 满足**：完成图像时间 offset、pose query offset、exact/nearest/interpolate、IMU gate 和位姿源单变量对照；没有跨窗口挑最优。**TR-3.3 满足**：FA/FC、从 85 s 起播的 Retail 后段及任何缺失 body 点的历史组均标为 blocked/not comparable；不同世界系不做绝对 ATE 或原始 MAD 排名。端到端“各组自身点云”比较未完成，因为历史组没有逐帧 body 点，且在线 PCD 世界系/运行稳定性不满足配对条件，不能用最终 PCD 点数代替颜色精度。

## Task 4: 针对首要误差源实施 FL2/D 内部优化

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 根据 Task 3 的证据选择一个首要候选：图像/曝光时刻与轨迹配对、滚动快门投影、因子帧匹配与 IMU 重锚、可见性/遮挡筛选、颜色融合或其他被数据支持的 FL2/D 环节。
  - 在 FL2 fork 或 D 的 FL2 适配/着色边界做最小修改，保留默认原行为或明确开关、参数 dump 和回退路径；不改 A/B/C 主 pipeline。
  - 添加必要的单元测试和运行日志，记录每个点/因子/图像的拒绝原因，不放宽安全门限制造有效更新。
  - 先在调参窗口做单变量消融；若候选无效，记录负结果并停止该方向，不连续叠加未经验证的修改。
- **Acceptance Criteria Addressed**: AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-4.1: 候选有开关、物理单位、默认值和生效日志；关闭后行为与基线一致，非法时间/外参/深度/NaN 输入被拒绝。
  - `rule` TR-4.2: 相关新增/既有测试通过，受影响 Release 目标构建成功；FL2 首帧 StateEstimation、图像 Data Cut 和退出段错误分别记录，不混为一谈。
  - `rule` TR-4.3: 每个候选保留独立输出和原始 pre/post 轨迹；没有把 applied 增加或截图主观变化作为精度改善证据。
- **Completion Evidence**:
  - 首要可修改环节选为“图像时刻的轨迹采样”，不是 LIO/ESKF/地图几何。D 侧新增 `/lio/fl2/image_state_odom` 只读诊断及 `image_state_hook`：hook 默认空，原生 `vio_update_en=true` 时仍走原 `handleVIO()`，仅 split 的 `vio_update_en=false` 分支发布传播状态；没有改变状态更新、因子权重或点云地图。源码与 overlay 时间戳证明构建新于改动（06:47–07:09）。
  - 候选 A（离线评价）：同一 LioFrame 点集、同一图像和投影模型，仅把图像位姿从稀疏 post 插值换成高频 `/LIVO2/imu_propagate`。T_il 修复后的调参窗、真正后段与 banner4 均为总体 LOV 改善；后段块 CI<0 且 42/42，覆盖仅 -0.11%。原生 VIO 旧 scan 颜色结果因坐标标记缺失，不作为本项验收证据。接受其作为**离线投影/颜色一致性分析选项**，不把它等同于绝对精度或完整原生 VIO。banner4 高纹理 P90 平均变差，不能宣称所有层均改善。
  - 候选 B（在线 B 取色）：通过现有 `color_cam_pose_topic=/LIVO2/imu_propagate` 单变量接入，`color.cam_pose_for_map=false`，不开启地图几何替换。正常轨迹轮次的最终 PCD/有效点较基线下降 16.6%，多帧 `0/N`，未通过覆盖守门；另有一次轨迹发散。**拒绝默认开启**，保留显式实验接口，默认空话题即回退原 LIO 图像位姿。没有为改善数字放宽 quality、深度、遮挡或位姿门限。
  - 候选 C（IMU 跳变门控）：审计 1244 样本有 24 个 >3 m/s 或 >180°/s 候选，但门限消融只替换 30 个样本，图像时刻 UV 差为 0，无收益，明确不增加。统一图像时间 ±50/100 ms 也为负结果，不修改默认 0.1 s。
  - **TR-4.1**：离线参数有物理单位、默认 `interpolate`、2 ms exact 门限和 `pose_max_gap`；在线开关默认空，关闭即原行为。非法/缺失位姿计入 `pose_unavailable` 或跳过，不产生零误差观测。**TR-4.2**：Python 14 项测试、D C++ `test_split_types/test_depth_service` 2/2、`test_visual_adapters` 1/1 通过，FL2/split Release overlay 构建成功；LIO-only SIGINT -11 是单独记录的已知退出问题，不当作颜色验证。**TR-4.3**：各候选独立输出、原始 pre/post/IMU TUM 保留，applied 数和 PCD 点数未冒充精度。

## Task 5: 留出窗口与第二数据集验证

- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 在未用于选择参数的 Retail 时间窗/视角复核候选，再在 banner4 上验证跨时钟域配置；没有足够共同 ROI 时明确限制。
  - 按 AC-4 的接受条件比较主指标、覆盖率和几何诊断；必要时用多段/多次运行评估稳定性，避免只选最好的一次。
  - 对拒绝的候选保留结果和回退；对接受的候选给出适用边界、计算开销和未解决问题。
- **Acceptance Criteria Addressed**: AC-4, AC-6
- **Test Requirements**:
  - `rule` TR-5.1: 至少一个候选完成独立验证集检查；报告配对样本数、95% bootstrap 区间、覆盖率变化和几何变化，不能只给均值。
  - `rule` TR-5.2: 第二数据集若可运行则完成同评价器复核；若初始化、时间偏移或数据缺失导致 blocked，保存日志和具体解除条件，不编造结果。
  - `rubric` TR-5.3: 优化结论可信度；scale 1–5；1=只在调参集选最优并宣称通用，3=有留出集但缺第二数据集/稳定性，5=留出与第二数据、覆盖/几何代价、失败候选和适用边界均清楚；threshold >=4。
- **Completion Evidence**:
  - **TR-5.1 满足（tilfix）**：Retail 后段 42 scans、550.0 万共同观测，LOV 28.239→21.651，5-scan 块 CI [-6.733,-6.268]，42/42；共同 LOV 行相同，过滤后总观测仅减少 0.11%。严格共同键几何/纹理分层均改善；这里的“几何分层”是按固定 post scan 点云的 PCA 厚度分组，两变体 scan 几何相同，不是几何误差或地图变化量。
  - **TR-5.2 满足（有保留）**：banner4_one `B4_one2` 轨迹正常（81 post、max step speed 1.879 m/s），36 个有效 body scans。图像缓存 corrected 末端为 1590195532.922，比请求的 533.1 s 少约 0.18 s，因此结论只覆盖到 532.92 s，不称完整 53.1 s。tilfix 共同观测 3,349,643、24,007 点、437 张共同评价图像；LOV=29.471607→28.608296，scan 差 -0.739797，iid CI [-0.905837,-0.573222]、5-scan 块 CI [-1.057396,-0.418554]，**32/36（88.9%）改善**。过滤后总观测 post/IMU=3,492,583/3,788,959；IMU 覆盖更大但图像数不同（437/512），因此只能报告各自总体覆盖与共同样本指标，不能把新增观测当作同口径精度样本。第一次从 20 s 起播 `B4_one1` 仅 7 帧，blocked。
  - banner4 共同键分层（`tilfix/b4_paired_layers_window.json`）：厚度低/中/高 delta=-1.106/-0.816/-0.461；低/高纹理两半 -0.412/-1.314；但**高纹理前 10% 平均 LOV +0.343**（32.488→32.831），中位数下降。第二数据集不是各层一致改善。
  - **TR-5.3 自评 4/5**：有真正后段、第二数据集、共同样本 iid/时间块 CI、覆盖、几何/纹理分层、失败在线候选和发散段边界；扣分项是第二数据集仅一个短窗且高纹理 P90 平均变差、无独立真值、在线覆盖机制未完全归因，且未完成各组自身点云的端到端颜色排名。
  - 接受范围：高频 IMU 图像位姿仅作为离线评价/显式诊断候选；在线 B 默认不启用。计算开销主要是图像解码和多视角投影，不在 SLAM 主线程新增 IMU 积分；本轮没有测量到可宣称的在线实时收益。

## Task 6: 回归、文档与差异交付

- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 5
- **Description**:
  - 重跑受影响的 D `fast_livo_split`、`visual_factor_adapters`、消息和新增评价器测试；记录未运行的已知失败，不把历史通过当作最终版本证据。
  - 更新 D README 的 FL2 着色/交叉对比说明和本轮结果；大段实验数据、渲染图和 PCD 放输出目录，仓库只保留必要脚本、配置和结论。
  - 逐文件核对 `git status/diff --name-only`、子模块状态和 source hash，确保无构建产物、bag、PCD、临时诊断或其他 agent 的无关改动。
- **Acceptance Criteria Addressed**: AC-1, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 所有要求的语法、单元测试和必要构建有退出码；失败/未运行项明确列出，最终 source hash 与实验 manifest 一致。
  - `rule` TR-6.2: 改动全部位于批准白名单；未提交 Git、未暂存、未回滚其他 agent 工作。
  - `rubric` TR-6.3: 交付可复现性；scale 1–5；1=无法复现实验，3=有命令和结果但输入/版本不完整，5=命令、配置、输入 hash、轨迹语义、指标、输出位置和限制齐全；threshold >=4。
- **Completion Evidence**:
  - 最终回归：`test_color_accuracy.py` **14/14 OK**（`color_accuracy_tests_tilfix_final.log`）；`fast_livo_split` CTest **2/2**；`visual_factor_adapters` 的 `test_visual_adapters` **1/1**（`visual_adapters_ctest_final.log`）；`fast_livo_split_msgs` **未注册 CTest**，日志明确 `No tests were found`，没有记作通过。9 个相关 Python 文件 `py_compile` 全部成功（`py_compile_final.log`）。FL2/split Release overlay 已构建，源码时间戳早于对应库/可执行文件。
  - 文档已更新：D README 增加 FB 真实因子负结果、F0 后段/banner4 数字、在线覆盖拒绝、LOV/拒绝计数/配对统计定义、缓存时间窗审计、raw/undistorted 与 scale 语义及可运行命令。所有大 JSON/NPZ/PCD/图像/日志均在 `/home/ywj/slam_data/output/fl2_color_accuracy_20261207/`，未写入仓库。
  - `final_source_status.txt` 记录 super HEAD `bda3cb4b6b5a8cbb63191aa906de69a3ab52264b`、FL2 HEAD `c9ecb1924ec53875aacdd0e346dd092b44629091`、工作树状态及 D/FL2/spec 文件 SHA256；`final_diff_check.txt` 记录 tracked `git diff --check rc=0`、新增 Python/spec/D 节点无行尾空白。
  - 初始与最终 `git status` 对照显示 A/B/C 既有修改仍在，未回滚、未暂存、未提交。本轮实际编辑集中在批准的 D 评价/录制/文档、spec 和 FL2 最小 hook；全树 status 还包含其他 agent/既有 dirty 与 untracked 文件，不能仅凭 status 对并发修改作时间归因。曾试改 B 的一行并立即恢复，最终没有留下该试改。误生成的仓库根 `.json.pre/post.npz` 已删除；`__pycache__` 被 D `.gitignore` 忽略，构建产物在 slam_data 输出目录。
  - **TR-6.3 自评 4/5**：关键实验有脚本、配置、输入/源码 hash、轨迹语义、命令和 JSON；不足是部分历史运行只有日志而无逐帧点云，不能重算，且在线覆盖失败的逐点拒绝计数尚未完全拆解。
